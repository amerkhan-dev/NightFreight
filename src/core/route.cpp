#include "route.hpp"

#include "astar.hpp"

namespace nf {
namespace {

std::vector<Vec2> resample(const std::vector<Vec2>& in, float spacing) {
    std::vector<Vec2> out;
    if (in.empty()) return out;
    out.push_back(in.front());
    float need = spacing;
    for (size_t i = 1; i < in.size(); ++i) {
        Vec2 a = in[i - 1];
        float left = distance(a, in[i]);
        while (left >= need) {
            a = lerp(a, in[i], need / left);
            out.push_back(a);
            left = distance(a, in[i]);
            need = spacing;
        }
        need -= left;
    }
    return out;
}

// Takes the hand tremor out of a stroke. A point that would be smoothed into a
// rack keeps its original position.
std::vector<Vec2> smooth(const std::vector<Vec2>& in, const Grid& grid, float radius) {
    constexpr int kHalf = 6;
    std::vector<Vec2> out = in;
    const int n = int(in.size());
    for (int i = 1; i < n - 1; ++i) {
        int half = std::min({kHalf, i, n - 1 - i});
        Vec2 sum;
        float total = 0;
        for (int k = -half; k <= half; ++k) {
            float w = float(half + 1 - std::abs(k));
            sum += in[i + k] * w;
            total += w;
        }
        Vec2 p = sum * (1 / total);
        if (grid.circleFree(p, radius)) out[i] = p;
    }
    return out;
}

// Curvature of the circle through three points (Menger curvature).
float curvature(Vec2 a, Vec2 b, Vec2 c) {
    float d = distance(a, b) * distance(b, c) * distance(a, c);
    return d < 1e-6f ? 0 : 2 * std::abs(cross(b - a, c - a)) / d;
}

}  // namespace

Route buildRoute(const std::vector<Vec2>& stroke, const Grid& grid, float radius,
                 const DriveLimits& lim, float entrySpeed) {
    Route r;
    auto even = resample(stroke, Route::kSpacing);
    if (even.size() < 2) return r;
    r.points = smooth(smooth(even, grid, radius), grid, radius);

    const int n = int(r.points.size());
    constexpr int kArm = 3;
    r.speed.assign(n, lim.maxSpeed);
    for (int i = 0; i < n; ++i) {
        int arm = std::min({kArm, i, n - 1 - i});
        if (arm == 0) continue;
        float k = curvature(r.points[i - arm], r.points[i], r.points[i + arm]);
        if (k > 1e-3f) r.speed[i] = std::min(lim.maxSpeed, std::sqrt(lim.lateral / k));
    }

    // Time-optimal profile: sweep forwards for acceleration, back for braking.
    r.speed[0] = std::min(r.speed[0], std::max(entrySpeed, 1.0f));
    r.speed[n - 1] = 0;
    for (int i = 1; i < n; ++i)
        r.speed[i] = std::min(r.speed[i], std::sqrt(r.speed[i - 1] * r.speed[i - 1] + 2 * lim.accel * Route::kSpacing));
    for (int i = n - 2; i >= 0; --i)
        r.speed[i] = std::min(r.speed[i], std::sqrt(r.speed[i + 1] * r.speed[i + 1] + 2 * lim.brake * Route::kSpacing));
    return r;
}

std::vector<Vec2> autoRoute(const Grid& grid, Vec2 from, Vec2 to, float radius) {
    if (grid.sweepFree(from, to, radius)) return {from, to};
    auto cells = astar(grid, cellAt(from), cellAt(to)).path;
    if (cells.empty()) return {};

    std::vector<Vec2> pts{from};
    for (Cell c : cells) pts.push_back(centre(c));
    pts.push_back(to);

    std::vector<Vec2> out{from};
    size_t at = 0;
    while (at + 1 < pts.size()) {
        size_t far = at + 1;
        for (size_t j = pts.size() - 1; j > far; --j)
            if (grid.sweepFree(pts[at], pts[j], radius)) { far = j; break; }
        out.push_back(pts[far]);
        at = far;
    }
    return out;
}

bool Sketch::extendTo(const Grid& grid, Vec2 pointer, float radius) {
    if (stroke_.empty()) return false;
    // A line drawn slightly into a rack slides along its face; one drawn deep
    // inside is ignored until the pointer comes out again.
    Vec2 p = pointer;
    grid.resolveCircle(p, radius);
    if (distance(p, pointer) > 0.9f || !grid.circleFree(p, radius - 0.01f)) return false;

    Vec2 last = stroke_.back();
    if (distance(last, p) < 0.12f) return false;
    if (grid.sweepFree(last, p, radius - 0.02f)) {
        stroke_.push_back(p);
        return true;
    }
    auto detour = autoRoute(grid, last, p, radius - 0.02f);
    if (detour.empty()) return false;
    stroke_.insert(stroke_.end(), detour.begin() + 1, detour.end());
    return true;
}

}  // namespace nf
