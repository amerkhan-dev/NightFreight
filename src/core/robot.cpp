#include "robot.hpp"

namespace nf {

void Robot::place(Vec2 p, float h) {
    *this = Robot{};
    pos_ = lookahead_ = p;
    heading_ = h;
}

void Robot::follow(Route r, bool keepProgress) {
    route_ = std::move(r);
    stalled_ = 0;
    progress_ = keepProgress ? std::min(progress_, std::max(0, int(route_.points.size()) - 1)) : 0;
}

void Robot::setPayload(int crates) {
    // Every crate makes the robot slower to stop and wider in the corners.
    const DriveLimits empty;
    const float k = 1.0f / (1.0f + 0.14f * crates);
    limits_ = empty;
    limits_.accel *= k;
    limits_.brake *= k;
    limits_.lateral *= k;
}

void Robot::updateProgress() {
    // Only look a short way ahead, so a route that crosses itself is driven in
    // order and not short-circuited at the crossing.
    const int window = 12, n = int(route_.points.size());
    int best = progress_;
    float bestDist = distance(pos_, route_.points[progress_]);
    for (int i = progress_ + 1; i < std::min(n, progress_ + window); ++i) {
        float d = distance(pos_, route_.points[i]);
        if (d <= bestDist) { bestDist = d; best = i; }
    }
    progress_ = best;
    error_ = bestDist;
}

// Top speed that still stops short of anything now blocking the route. Routes
// are drawn through open floor, so this only finds closed shutters and pallets.
float Robot::clearSpeed(const Grid& grid) {
    const int n = int(route_.points.size());
    const int range = int(kLookout / Route::kSpacing);
    obstructed_ = false;
    bool leaving = true;  // a pallet dropped right behind us isn't in the way
    for (int i = progress_; i < std::min(n, progress_ + range); ++i) {
        if (grid.circleFree(route_.points[i], kRadius * 0.7f)) { leaving = false; continue; }
        if (leaving) continue;
        obstructed_ = true;
        const float room = (i - progress_) * Route::kSpacing - 0.35f;
        return room <= 0 ? 0 : std::sqrt(2 * limits_.brake * 0.8f * room);
    }
    return limits_.maxSpeed;
}

float Robot::step(float dt, const Grid& grid, Vec2 drift) {
    float v = 0, w = 0;
    if (!route_.empty()) {
        const int before = progress_;
        updateProgress();
        stalled_ = progress_ > before || obstructed_ ? 0 : stalled_ + dt;
        const int n = int(route_.points.size());
        const float reach = std::clamp(0.30f + 0.13f * std::abs(speed()), 0.35f, 1.15f);
        const int target = std::min(n - 1, progress_ + int(reach / Route::kSpacing));
        lookahead_ = route_.points[target];

        const Vec2 to = lookahead_ - pos_;
        const float dist = length(to);
        if (progress_ >= n - 2 && dist < 0.15f) {
            route_ = {};
            error_ = 0;
            obstructed_ = false;
        } else {
            // Aim for the speed a wheel-lag ahead, or braking always starts late.
            const int ahead = std::min(n - 1, progress_ + 1 + int(std::abs(speed()) * 0.05f / Route::kSpacing));
            const float ground = std::min(std::max(route_.speed[ahead], 0.6f), clearSpeed(grid));

            // Steer like a pilot in a crosswind: point where wheel motion plus
            // belt motion adds up to the direction we actually want to go.
            const Vec2 want = to * (ground / std::max(dist, 1e-3f)) - drift;
            const float bearing = length(want) > 0.05f ? wrapAngle(angleOf(want) - heading_) : 0;
            if (std::abs(bearing) > 1.2f) {
                v = 0;
                // Facing away: brake, turning only as hard as the tyres hold.
                w = std::copysign(std::min(9.0f, limits_.lateral / std::max(std::abs(speed()), 0.1f)), bearing);
            } else {
                const float curve = 2 * std::sin(bearing) / std::max(dist, 0.2f);
                v = std::min(length(want), limits_.maxSpeed);
                v = std::min(v, std::sqrt(limits_.lateral / std::max(std::abs(curve), 1e-3f)));
                // Integral action: if the plan's speed isn't getting us anywhere,
                // a belt is winning. Lean on it harder until we move.
                v += std::clamp((stalled_ - 0.5f) * 2, 0.f, 2.5f);
                w = v * curve;
            }
        }
    } else {
        lookahead_ = pos_;
    }

    // Limit forward acceleration at the chassis, then differential at the wheel.
    const float limit = v > speed() ? limits_.accel : limits_.brake * 1.3f;
    v = approach(speed(), v, limit * dt);
    left_ = approach(left_, v - w * kTrack / 2, kWheelAccel * dt);
    right_ = approach(right_, v + w * kTrack / 2, kWheelAccel * dt);

    heading_ = wrapAngle(heading_ + yawRate() * dt);
    const Vec2 velocity = nf::heading(heading_) * speed() + drift;
    pos_ += velocity * dt;

    const Vec2 push = grid.resolveCircle(pos_, kRadius);
    const float depth = length(push);
    if (depth < 1e-6f) return 0;
    const float impact = std::max(0.f, -dot(velocity, push * (1 / depth)));
    // A graze slides along the wall. Only a real hit costs wheel speed: scrubbing
    // on every touch let a belt hold the robot against a rack for good.
    if (impact > kBumpSpeed) {
        left_ *= 0.35f;
        right_ *= 0.35f;
    }
    return impact;
}

}  // namespace nf
