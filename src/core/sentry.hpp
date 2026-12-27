#pragma once
#include <vector>

#include "dstar_lite.hpp"

namespace nf {

class Sentry {
public:
    enum class State { Patrol, Chase, Investigate, Search };

    static constexpr float kRadius = 0.34f;
    static constexpr float kSight = 6.0f;
    static constexpr float kHalfAngle = 0.52f;
    static constexpr float kNoticeTime = 0.55f;
    static constexpr float kPatrolSpeed = 2.1f;
    static constexpr float kChaseSpeed = 4.2f;

    Sentry(const Grid* walk, std::vector<Cell> patrol);

    // Returns true on the step it starts a chase.
    bool step(float dt, const Grid& walk, const Grid& sight, Vec2 quarry, float quarryRadius);
    void hearNoise(Vec2 at);
    void mapChanged(Cell c);

    bool sees(const Grid& sight, Vec2 p, float radius) const;

    Vec2 position() const { return pos_; }
    float heading() const { return heading_; }
    State state() const { return state_; }
    float suspicion() const { return suspicion_; }  // 0..1, chase begins at 1
    const DStarLite& planner() const { return planner_; }
    int lastExpansions() const { return lastExpansions_; }
    int repairs() const { return repairs_; }

private:
    void goTo(Cell goal);
    void travel(float dt, const Grid& walk, float speed);
    void turnTowards(float dt, float angle, float rate);

    Vec2 pos_;
    float heading_ = 0;
    std::vector<Cell> patrol_;
    size_t leg_ = 0;
    State state_ = State::Patrol;
    float suspicion_ = 0, timer_ = 0;
    Vec2 lastSeen_;
    DStarLite planner_;
    bool dirty_ = true;
    int lastExpansions_ = 0, repairs_ = 0;
};

}  // namespace nf
