#pragma once
#include <vector>

#include "grid.hpp"

namespace nf {

struct DriveLimits {
    float maxSpeed = 6.5f;   // m/s
    float accel = 7.0f;      // m/s^2
    float brake = 9.0f;      // m/s^2
    float lateral = 9.0f;    // m/s^2, sets cornering speed: v = sqrt(a / curvature)
};

// A drivable route: evenly spaced points, each with the fastest speed that
// respects cornering grip here and braking distance to everything ahead.
struct Route {
    static constexpr float kSpacing = 0.1f;
    std::vector<Vec2> points;
    std::vector<float> speed;

    bool empty() const { return points.size() < 2; }
    float length() const { return points.empty() ? 0 : (points.size() - 1) * kSpacing; }
};

Route buildRoute(const std::vector<Vec2>& stroke, const Grid& grid, float radius,
                 const DriveLimits& limits, float entrySpeed);

// Shortest grid path between two points, pulled tight around corners.
// Includes both ends; empty if there is no way through.
std::vector<Vec2> autoRoute(const Grid& grid, Vec2 from, Vec2 to, float radius);

// Turns raw pointer positions into a stroke that never crosses a rack.
class Sketch {
public:
    void begin(Vec2 from) { stroke_ = {from}; }
    // Returns true if the stroke changed.
    bool extendTo(const Grid& grid, Vec2 pointer, float radius);
    const std::vector<Vec2>& stroke() const { return stroke_; }
    void clear() { stroke_.clear(); }

private:
    std::vector<Vec2> stroke_;
};

}  // namespace nf
