#pragma once
#include "route.hpp"

namespace nf {

// Differential-drive courier. It never teleports along the route: a pure
// pursuit controller picks wheel speeds and the wheels have limited torque, so
// it cuts corners and runs wide the way a real one does.
class Robot {
public:
    static constexpr float kRadius = 0.32f;
    static constexpr float kTrack = 0.46f;       // wheel separation, m
    static constexpr float kWheelAccel = 22.0f;  // m/s^2 at the tyre
    static constexpr float kBumpSpeed = 1.2f;    // slower contact is a graze, m/s
    static constexpr float kLookout = 4.0f;      // obstacle check ahead, m

    void place(Vec2 p, float headingRad);
    void follow(Route r, bool keepProgress);
    void setPayload(int crates);

    // `drift` is the ground velocity under the robot (conveyor belts).
    // Returns impact speed if it hit something this step, else 0.
    float step(float dt, const Grid& grid, Vec2 drift);

    Vec2 position() const { return pos_; }
    float heading() const { return heading_; }
    float speed() const { return (left_ + right_) / 2; }
    float yawRate() const { return (right_ - left_) / kTrack; }
    float wheelLeft() const { return left_; }
    float wheelRight() const { return right_; }
    const Route& route() const { return route_; }
    int progress() const { return progress_; }
    bool idle() const { return route_.empty(); }
    Vec2 lookahead() const { return lookahead_; }
    bool obstructed() const { return obstructed_; }
    bool stalled() const { return stalled_ > 1; }
    float trackingError() const { return error_; }
    const DriveLimits& limits() const { return limits_; }

private:
    void updateProgress();
    float clearSpeed(const Grid& grid);

    Vec2 pos_;
    float heading_ = 0, left_ = 0, right_ = 0;
    Route route_;
    int progress_ = 0;
    Vec2 lookahead_;
    float error_ = 0;
    bool obstructed_ = false;
    float stalled_ = 0;  // seconds without getting further along the route
    DriveLimits limits_;
};

}  // namespace nf
