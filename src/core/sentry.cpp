#include "sentry.hpp"

namespace nf {

Sentry::Sentry(const Grid* walk, std::vector<Cell> patrol)
    : patrol_(std::move(patrol)), planner_(walk) {
    pos_ = centre(patrol_[0]);
    leg_ = patrol_.size() > 1 ? 1 : 0;
    heading_ = angleOf(centre(patrol_[leg_]) - pos_);
    planner_.reset(patrol_[0], patrol_[leg_]);
}

bool Sentry::sees(const Grid& sight, Vec2 p, float radius) const {
    const Vec2 to = p - pos_;
    const float d = length(to);
    if (d > kSight + radius) return false;
    if (d > radius && std::abs(wrapAngle(angleOf(to) - heading_)) > kHalfAngle) return false;
    return sight.lineOfSight(pos_, p);
}

void Sentry::goTo(Cell goal) {
    if (goal == planner_.goal()) return;
    planner_.reset(cellAt(pos_), goal);
    dirty_ = true;
}

void Sentry::mapChanged(Cell c) {
    planner_.moveStart(cellAt(pos_));
    planner_.cellChanged(c);
    dirty_ = true;
    ++repairs_;
}

void Sentry::hearNoise(Vec2 at) {
    if (state_ == State::Chase) return;
    state_ = State::Investigate;
    lastSeen_ = at;
}

void Sentry::turnTowards(float dt, float angle, float rate) {
    float err = wrapAngle(angle - heading_);
    heading_ = wrapAngle(heading_ + std::clamp(err, -rate * dt, rate * dt));
}

void Sentry::travel(float dt, const Grid& walk, float speed) {
    const Cell here = cellAt(pos_);
    planner_.moveStart(here);
    int n = planner_.replan();
    if (dirty_) { lastExpansions_ = n; dirty_ = false; }
    if (!planner_.reachable()) return;

    const Cell step = planner_.next(here);
    const Vec2 target = centre(step);
    const Vec2 to = target - pos_;
    const float d = length(to);
    if (d < 0.02f) return;
    turnTowards(dt, angleOf(to), 6.0f);
    // Slow down until it faces the way it's going, so corners look driven.
    const float facing = std::max(0.25f, std::cos(wrapAngle(angleOf(to) - heading_)));
    pos_ += to * (std::min(speed * facing * dt, d) / d);
    walk.resolveCircle(pos_, kRadius);
}

bool Sentry::step(float dt, const Grid& walk, const Grid& sight, Vec2 quarry, float quarryRadius) {
    const bool visible = sees(sight, quarry, quarryRadius);
    if (visible) {
        // Closer is noticed faster.
        const float d = distance(pos_, quarry);
        suspicion_ = std::min(1.f, suspicion_ + dt / (kNoticeTime * (0.35f + 0.9f * d / kSight)));
    } else {
        suspicion_ = std::max(0.f, suspicion_ - dt / 1.4f);
    }

    bool spotted = false;
    if (suspicion_ >= 1 && state_ != State::Chase) {
        state_ = State::Chase;
        spotted = true;
    }

    switch (state_) {
    case State::Patrol: {
        goTo(patrol_[leg_]);
        travel(dt, walk, suspicion_ > 0 ? kPatrolSpeed * 0.5f : kPatrolSpeed);
        if (suspicion_ > 0.15f && visible) turnTowards(dt, angleOf(quarry - pos_), 3.0f);
        if (distance(pos_, centre(patrol_[leg_])) < 0.05f) leg_ = (leg_ + 1) % patrol_.size();
        break;
    }
    case State::Chase:
        if (visible) { lastSeen_ = quarry; timer_ = 0; suspicion_ = 1; }
        else timer_ += dt;
        if (visible && walk.sweepFree(pos_, quarry, kRadius * 0.9f)) {
            const Vec2 to = quarry - pos_;
            turnTowards(dt, angleOf(to), 7.0f);
            pos_ += to * (std::min(kChaseSpeed * dt, length(to)) / std::max(length(to), 1e-4f));
            walk.resolveCircle(pos_, kRadius);
        } else {
            goTo(cellAt(lastSeen_));
            travel(dt, walk, kChaseSpeed);
            if (timer_ > 4 || (timer_ > 0.3f && cellAt(pos_) == cellAt(lastSeen_))) {
                state_ = State::Search;
                timer_ = 0;
            }
        }
        break;
    case State::Investigate:
        goTo(cellAt(lastSeen_));
        travel(dt, walk, kPatrolSpeed * 1.35f);
        if (cellAt(pos_) == cellAt(lastSeen_) || !planner_.reachable()) {
            state_ = State::Search;
            timer_ = 0;
        }
        break;
    case State::Search:
        timer_ += dt;
        if (!visible) heading_ = wrapAngle(heading_ + std::cos(timer_ * 2.4f) * 2.6f * dt);
        if (timer_ > 2.6f) state_ = State::Patrol;
        break;
    }
    return spotted;
}

}  // namespace nf
