// Headless tests for the simulation core. No framework: each check prints the
// line that failed and the process exits non-zero.
#include <cstdio>
#include <memory>
#include <random>

#include "../src/core/astar.hpp"
#include "../src/core/record.hpp"
#include "../src/core/world.hpp"

using namespace nf;

static int failures = 0;
static long checks = 0;
#define CHECK(cond)                                                        \
    do {                                                                   \
        ++checks;                                                          \
        if (!(cond) && ++failures <= 20)                                   \
            std::printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);  \
    } while (0)

static Grid randomGrid(std::mt19937& rng, int w, int h, float density) {
    Grid g(w, h);
    std::uniform_real_distribution<float> u;
    for (int i = 0; i < g.size(); ++i) g.setSolid(g.cell(i), u(rng) < density);
    return g;
}

// The agent walks towards its goal while cells flip around it. After every
// change the repaired cost must equal a fresh A* search, exactly.
static void dstarMatchesAstar() {
    std::mt19937 rng(7);
    for (int map = 0; map < 400; ++map) {
        Grid g = randomGrid(rng, 24, 24, 0.28f);
        Cell at{1, 1}, goal{22, 22};
        g.setSolid(at, false);
        g.setSolid(goal, false);
        DStarLite d(&g);
        d.reset(at, goal);
        d.replan();
        for (int step = 0; step < 50; ++step) {
            CHECK(d.cost() == astar(g, at, goal).cost);
            if (d.reachable()) {
                // The path must be walkable and add up to the claimed cost.
                auto p = d.path();
                CHECK(!p.empty() && p.back() == goal);
                int sum = 0;
                for (size_t i = 1; i < p.size(); ++i) sum += stepCost(g, p[i - 1], p[i]);
                CHECK(sum == d.cost());
                at = d.next(at);
                d.moveStart(at);
            }
            if (at == goal) break;
            for (int k = 0; k < 1 + int(rng() % 4); ++k) {
                Cell c{int(rng() % 24), int(rng() % 24)};
                if (c == at || c == goal) continue;
                g.setSolid(c, !g.solid(c));
                d.cellChanged(c);
            }
            d.replan();
        }
    }
}

static void raycastMatchesSampling() {
    std::mt19937 rng(3);
    std::uniform_real_distribution<float> u(1, 23), a(-kPi, kPi);
    Grid g = randomGrid(rng, 24, 24, 0.15f);
    for (int i = 0; i < 3000; ++i) {
        Vec2 o{u(rng), u(rng)};
        if (g.solid(cellAt(o))) continue;
        Vec2 dir = heading(a(rng));
        float hit = g.raycast(o, dir, 12);
        for (float t = 0; t < hit - 0.01f; t += 0.02f) CHECK(!g.solid(cellAt(o + dir * t)));
        if (hit >= 12) continue;
        // A ray can clip a corner for less than a millimetre, so scan finely.
        bool found = false;
        for (float t = -0.0001f; t < 0.001f; t += 0.00002f) found |= g.solid(cellAt(o + dir * (hit + t)));
        CHECK(found);
    }
}

static void speedProfileRespectsLimits() {
    Grid g(40, 40);
    DriveLimits lim;
    std::vector<Vec2> s;
    for (int i = 0; i <= 300; ++i) s.push_back({3 + i * 0.1f, 20 + 6 * std::sin(i * 0.05f)});
    Route r = buildRoute(s, g, 0.3f, lim, 0);
    for (size_t i = 1; i < r.speed.size(); ++i) {
        float dv2 = r.speed[i] * r.speed[i] - r.speed[i - 1] * r.speed[i - 1];
        CHECK(dv2 <= 2 * lim.accel * Route::kSpacing + 1e-2f);
        CHECK(-dv2 <= 2 * lim.brake * Route::kSpacing + 1e-2f);
        CHECK(r.speed[i] <= lim.maxSpeed);
    }
    CHECK(r.speed.back() == 0);
}

// Regression: scribbled routes could leave the robot hovering at the edge of a
// belt, or pinned to a rack corner, with just too little wheel speed to win.
static void scribblesFinishOnEveryLevel() {
    for (Level level : levels()) {
        level.patrols.clear();
        std::mt19937 rng(9);
        for (int run = 0; run < 250; ++run) {
            World w(level);
            for (int k = 0; k < 6 && w.phase() == World::Phase::Running; ++k) {
                Sketch s;
                s.begin(w.robot().position());
                for (int n = 1 + int(rng() % 4); n > 0; --n) {
                    const float x = 1 + (rng() % 3000) / 100.f, y = 1 + (rng() % 1400) / 100.f;
                    s.extendTo(w.planGrid(), {x, y}, Robot::kRadius);
                }
                if (s.stroke().size() < 2) continue;
                w.apply(DriveCommand{s.stroke(), false});
                for (int t = 0; t < 120 * 60 && !w.robot().idle() && w.phase() == World::Phase::Running; ++t) w.tick();
                CHECK(w.robot().idle() || w.phase() == World::Phase::Cleared);
            }
        }
    }
}

// Same start, same end: a clean arc has to beat a shaky one, or the game's
// central promise is false.
static void smoothBeatsShaky() {
    Grid g(40, 40);
    auto drive = [&](float shake) {
        std::vector<Vec2> s;
        for (int i = 0; i <= 100; ++i)
            s.push_back({3 + i * 0.3f, 20 + 5 * std::sin(i * 0.03f) + shake * std::sin(i * 1.1f)});
        Robot r;
        r.place(s[0], 0);
        r.follow(buildRoute(s, g, Robot::kRadius, r.limits(), 0), false);
        int t = 0;
        while (!r.idle() && ++t < 6000) r.step(World::kTick, g, {});
        CHECK(r.idle());
        CHECK(distance(r.position(), s.back()) < 0.4f);
        return t * World::kTick;
    };
    float clean = drive(0), shaky = drive(0.5f);
    std::printf("  clean line %.2f s, shaky line %.2f s\n", clean, shaky);
    CHECK(clean * 1.15f < shaky);
}

// Regression: belts used to carry the robot off its line, where it could end up
// pushing against a rack for good. Every order has to finish.
static void ordersFinishOnBelts() {
    std::mt19937 rng(5);
    Level level = levels()[4];
    level.patrols.clear();
    int orders = 0;
    for (int run = 0; run < 300; ++run) {
        World w(level);
        for (int k = 0; k < 6 && w.phase() == World::Phase::Running; ++k) {
            Vec2 to{1.5f + rng() % 30, 1.5f + rng() % 14};
            auto p = autoRoute(w.walkGrid(), w.robot().position(), to, Robot::kRadius);
            if (p.empty()) continue;
            ++orders;
            w.apply(DriveCommand{p, false});
            for (int t = 0; t < 120 * 25 && !w.robot().idle(); ++t) w.tick();
            CHECK(w.robot().idle() || w.phase() == World::Phase::Cleared);
        }
    }
    CHECK(orders > 1000);
}

static void waitsAtClosedShutter() {
    Level level = levels()[2];
    level.patrols.clear();
    World w(level);
    // Group B is closed at the start; order the robot straight through it.
    auto closed = std::find_if(w.shutters().begin(), w.shutters().end(), [](const auto& s) { return s.closed; });
    CHECK(closed != w.shutters().end());
    const Vec2 door = centre(closed->cell);
    std::vector<Vec2> s = autoRoute(w.planGrid(), w.robot().position(), door + Vec2{-3, 0}, Robot::kRadius);
    s.push_back(door + Vec2{2, 0});
    w.apply(DriveCommand{s, false});
    int bumps = 0;
    for (int t = 0; t < 120 * 12 && !w.robot().idle(); ++t) {
        w.tick();
        for (const Event& e : w.takeEvents()) bumps += e.type == Event::Type::Bump;
    }
    CHECK(bumps == 0);
    CHECK(distance(w.robot().position(), door + Vec2{2, 0}) < 0.4f);
}

static void routesNeverCrossRacks() {
    std::mt19937 rng(11);
    std::uniform_real_distribution<float> ux(1, 31), uy(1, 15);
    for (const Level& level : levels()) {
        World w(level);
        for (int i = 0; i < 60; ++i) {
            Sketch s;
            s.begin(w.robot().position());
            for (int k = 0; k < 6; ++k) s.extendTo(w.walkGrid(), {ux(rng), uy(rng)}, Robot::kRadius);
            Route r = buildRoute(s.stroke(), w.walkGrid(), Robot::kRadius, w.robot().limits(), 0);
            for (Vec2 p : r.points) CHECK(w.walkGrid().circleFree(p, Robot::kRadius - 0.05f));
        }
    }
}

static void levelsAreWellFormed() {
    for (const Level& level : levels()) {
        World w(level);
        Grid open = w.walkGrid();
        for (const auto& s : w.shutters()) open.setSolid(s.cell, false);
        auto reach = [&](Vec2 p) { return astar(open, cellAt(w.robot().position()), cellAt(p)).cost < kInf; };
        CHECK(reach(w.dock()));
        CHECK(!w.crates().empty());
        for (const auto& c : w.crates()) CHECK(reach(c.at));
        for (const auto& patrol : level.patrols)
            for (Cell c : patrol) CHECK(!w.walkGrid().solid({c.x + 1, c.y + 1}));
    }
}

// Feed random orders to every level. Two runs with the same orders must end
// bit-identical, and nobody may ever be left inside a wall.
static void runsAreDeterministic() {
    for (size_t li = 0; li < levels().size(); ++li)
        for (int seed = 0; seed < 12; ++seed) {
            uint64_t hashes[2];
            for (uint64_t& out : hashes) {
                std::mt19937 rng(seed * 31 + int(li));
                World w(levels()[li]);
                for (int t = 0; t < 120 * 30 && w.phase() == World::Phase::Running; ++t) {
                    if (t % 150 == 0) {
                        Vec2 to{1.5f + rng() % 30, 1.5f + rng() % 14};
                        auto p = autoRoute(w.walkGrid(), w.robot().position(), to, Robot::kRadius);
                        if (!p.empty()) w.apply(DriveCommand{p, false});
                    }
                    if (t % 700 == 350) w.apply(PalletCommand{});
                    w.tick();
                    CHECK(w.walkGrid().circleFree(w.robot().position(), Robot::kRadius - 0.06f));
                    for (const Sentry& s : w.sentries())
                        CHECK(w.walkGrid().circleFree(s.position(), Sentry::kRadius - 0.06f));
                }
                out = w.hash();
            }
            CHECK(hashes[0] == hashes[1]);
        }
}

// Regression: walls and shoves can put a guard on a cell its own path never
// visited. The planner must still agree with a fresh search from there.
static void dstarSurvivesShoves() {
    std::mt19937 rng(1);
    for (int map = 0; map < 1000; ++map) {
        Grid g = randomGrid(rng, 20, 20, 0.25f);
        Cell at{1, 1}, goal{18, 18};
        g.setSolid(at, false);
        g.setSolid(goal, false);
        DStarLite d(&g);
        d.reset(at, goal);
        d.replan();
        for (int step = 0; step < 25; ++step) {
            Cell way = kNeighbours[rng() % 8], to{at.x + way.x, at.y + way.y};
            at = rng() % 2 && stepCost(g, at, to) < kInf ? to : d.next(at);
            d.moveStart(at);
            Cell c{int(rng() % 20), int(rng() % 20)};
            if (rng() % 3 == 0 && c != at && c != goal) {
                g.setSolid(c, !g.solid(c));
                d.cellChanged(c);
            }
            d.replan();
            CHECK(d.cost() == astar(g, at, goal).cost);
        }
    }
}

// Nobody should lose while still reading the hint.
static void startIsSafe() {
    for (const Level& level : levels()) {
        World w(level);
        for (int t = 0; t < 120 * 120; ++t) w.tick();
        CHECK(w.phase() == World::Phase::Running);
        CHECK(w.timesSpotted() == 0);
    }
}

static void damagedSavesAreHarmless() {
    std::vector<Record> saved(3);
    saved[0] = {9.5f, {{{1, 2}, 0.5f}, {{3, 4}, -1}}};
    saved[2].time = 20;
    const std::string good = encodeRecords(saved);

    std::vector<Record> back(3);
    decodeRecords(good, back);
    CHECK(back[0].time == 9.5f && back[0].ghost.size() == 2 && back[2].time == 20);

    // Regression: a negative time was accepted, and no run could ever beat it.
    for (const char* bad : {"nf1 3\n-5 0\n", "nf1 3\nnan 0\n", "nf1 3\n9.5 1 -2147483648 5 9\n", "nf1", ""}) {
        std::vector<Record> r(3);
        decodeRecords(bad, r);
        CHECK(r[0].time == 0);
    }

    std::mt19937 rng(4);
    for (int i = 0; i < 20000; ++i) {
        std::string s = good.substr(0, rng() % (good.size() + 1));
        for (int k = int(rng() % 4); k > 0 && !s.empty(); --k) s[rng() % s.size()] = char(32 + rng() % 95);
        std::vector<Record> r(3);
        decodeRecords(s, r);
        for (const Record& x : r) CHECK(x.time >= 0 && x.time < 3600);
    }
}

// Headings wrap at 180 degrees, which is where a guard facing left is looking.
static void guardsSeeTheSameInEveryDirection() {
    Grid g(20, 20);
    for (Cell to : {Cell{2, 10}, Cell{18, 10}, Cell{10, 2}, Cell{10, 18}}) {
        Sentry s(&g, {{10, 10}, to});
        const float ahead = angleOf(centre(to) - s.position());
        for (float side : {-0.4f, -0.1f, 0.1f, 0.4f})
            CHECK(s.sees(g, s.position() + heading(ahead + side) * 4, Robot::kRadius));
        for (float side : {-0.9f, 0.9f, kPi})
            CHECK(!s.sees(g, s.position() + heading(ahead + side) * 4, Robot::kRadius));
    }
}

// A pallet blocks walking and planning but not sight, and has to be cleared
// from both when it goes.
static void palletsLeaveNothingBehind() {
    Level level = levels()[0];
    level.patrols.clear();
    World w(level);
    const Vec2 start = w.robot().position();
    const Cell spot = cellAt(start);
    w.apply(PalletCommand{});
    w.apply(DriveCommand{{start, start + Vec2{0, 8}}, false});
    for (int t = 0; t < 120 * 4; ++t) w.tick();
    CHECK(w.walkGrid().solid(spot) && w.planGrid().solid(spot) && !w.sightGrid().solid(spot));
    for (int t = 0; t < 120 * 6; ++t) w.tick();
    CHECK(w.pallets().empty());
    CHECK(!w.walkGrid().solid(spot) && !w.planGrid().solid(spot) && !w.sightGrid().solid(spot));
}

// In a steady turn the robot should follow the arc pure pursuit asks for. Route
// error alone hides a weak controller, because it just settles further out.
static void steeringMatchesPurePursuit() {
    Grid g(40, 40);
    Robot r;
    r.place({10, 20}, 0);
    std::vector<Vec2> circle;
    for (int i = 0; i <= 250; ++i) circle.push_back(Vec2{10, 24} + heading(-kPi / 2 + i * 0.02f) * 4);
    r.follow(buildRoute(circle, g, Robot::kRadius, r.limits(), 0), false);
    for (int t = 0; t < 240; ++t) r.step(World::kTick, g, {});
    const Vec2 to = r.lookahead() - r.position();
    const float asked = 2 * std::sin(wrapAngle(angleOf(to) - r.heading())) / length(to);
    CHECK(std::abs(r.yawRate() / r.speed() / asked - 1) < 0.25f);
}

static void guardsNoticeCloserThingsFaster() {
    Grid g(20, 20);
    auto noticed = [&](float away) {
        Sentry s(&g, {{3, 10}});
        int t = 0;
        while (!s.step(World::kTick, g, g, s.position() + Vec2{away, 0}, Robot::kRadius) && t < 600) ++t;
        return t * World::kTick;
    };
    const float close = noticed(1.5f), far = noticed(5.5f);
    CHECK(close < 0.45f);
    CHECK(close + 0.1f < far);
    CHECK(far < 1);
}

static void shuttersNeverCloseOnTheRobot() {
    Level level = levels()[2];
    level.patrols.clear();
    World w(level);
    const auto open = std::find_if(w.shutters().begin(), w.shutters().end(), [](const auto& s) { return !s.closed; });
    CHECK(open != w.shutters().end());
    const Vec2 door = centre(open->cell);
    for (int t = 0; t < 120 * 14; ++t) {
        if (w.robot().idle() && distance(w.robot().position(), door) > 0.25f)
            w.apply(DriveCommand{autoRoute(w.planGrid(), w.robot().position(), door, Robot::kRadius), false});
        w.tick();
        CHECK(!w.walkGrid().solid(cellAt(w.robot().position())));
    }
    CHECK(distance(w.robot().position(), door) < 0.3f);  // it really was parked there
}

int main() {
    struct { const char* name; void (*run)(); } tests[] = {
        {"D* Lite cost equals A* after every map change", dstarMatchesAstar},
        {"raycast agrees with dense sampling", raycastMatchesSampling},
        {"speed profile respects drive limits", speedProfileRespectsLimits},
        {"a smooth line beats a shaky one", smoothBeatsShaky},
        {"every order finishes on the belt level", ordersFinishOnBelts},
        {"scribbled routes finish on every level", scribblesFinishOnEveryLevel},
        {"robot waits at a closed shutter", waitsAtClosedShutter},
        {"drawn routes never cross racks", routesNeverCrossRacks},
        {"levels are well formed", levelsAreWellFormed},
        {"D* Lite survives being shoved off its path", dstarSurvivesShoves},
        {"waiting at the start is safe", startIsSafe},
        {"damaged save files are harmless", damagedSavesAreHarmless},
        {"guards see the same in every direction", guardsSeeTheSameInEveryDirection},
        {"pallets leave nothing behind", palletsLeaveNothingBehind},
        {"steering matches pure pursuit", steeringMatchesPurePursuit},
        {"guards notice closer things faster", guardsNoticeCloserThingsFaster},
        {"shutters never close on the robot", shuttersNeverCloseOnTheRobot},
        {"runs are deterministic and stay out of walls", runsAreDeterministic},
    };
    for (auto& t : tests) {
        int before = failures;
        t.run();
        std::printf("%s  %s\n", failures == before ? "ok  " : "FAIL", t.name);
    }
    std::printf("%ld checks, %d failures\n", checks, failures);
    return failures != 0;
}
