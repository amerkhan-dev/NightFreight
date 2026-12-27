#pragma once
#include <vector>

#include "../core/world.hpp"
#include "save.hpp"
#include "style.hpp"

namespace nf {

// Draws a World. Owns only cosmetic state (particles, tyre marks, shake), so
// nothing here can change the outcome of a run.
class View {
public:
    void setLevel(const World& w, int number, const Fonts& fonts, float scale);
    void unload();

    void remember(const World& w);  // call before every tick, for interpolation
    void onEvent(const Event& e);
    void update(const World& w, float dt);
    void draw(const World& w, float alpha, const Pose* ghost, bool xray, const Fonts& fonts);
    Vector2 shake() const;

private:
    struct Particle { Vec2 at, velocity; float age, life, size; Color color; };
    struct Mark { Vec2 a, b; float strength; };
    struct Ring { Vec2 at; float age; Color color; };

    void paintFloor(const World& w, int number, const Fonts& fonts);
    void drawDynamicFloor(const World& w);
    void drawRoute(const World& w);
    void drawCone(const World& w, const Sentry& s, Pose p);
    void drawSentry(const Sentry& s, Pose p, const Fonts& fonts);
    void drawXray(const World& w, const Fonts& fonts);
    void burst(Vec2 at, Color c, int n, float speed);

    RenderTexture2D floor_{};
    Pose robot_, robotBefore_;
    std::vector<Pose> before_;
    std::vector<Particle> particles_;
    std::vector<Mark> marks_;
    size_t nextMark_ = 0;
    std::vector<Ring> rings_;
    float shake_ = 0, time_ = 0;
    Vec2 lastLeft_, lastRight_;
};

void drawRobot(Vector2 at, float heading, int crates, float time, float alpha);

}  // namespace nf
