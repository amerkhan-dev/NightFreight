// Scores the reports in BUG_HUNT.md by behaviour. Fix src/core, not this file.
#include <cstdio>
#include <random>

#include "../src/core/astar.hpp"
#include "../src/core/world.hpp"

using namespace nf;

static Level quiet(int index) {
    Level level = levels()[size_t(index)];
    level.patrols.clear();
    return level;
}

// Pure pursuit has to turn at the rate its arc asks for: 2 sin(angle) / distance.
static bool report1() {
    Grid g(40, 40);
    Robot r;
    r.place({10, 20}, 0);
    std::vector<Vec2> circle;  // long enough to settle into a steady turn
    for (int i = 0; i <= 250; ++i) circle.push_back(Vec2{10, 24} + heading(-kPi / 2 + i * 0.02f) * 4);
    r.follow(buildRoute(circle, g, Robot::kRadius, r.limits(), 0), false);
    for (int t = 0; t < 240; ++t) r.step(World::kTick, g, {});
    const Vec2 to = r.lookahead() - r.position();
    const float asked = 2 * std::sin(wrapAngle(angleOf(to) - r.heading())) / length(to);
    const float driven = r.yawRate() / r.speed();
    return std::abs(driven / asked - 1) < 0.25f;
}

static bool report2() {
    Grid g(60, 40);
    Route r = buildRoute({{3, 5}, {30, 5}, {30, 30}}, g, Robot::kRadius, DriveLimits{}, 0);
    for (size_t i = 1; i < r.speed.size(); ++i) {
        const float lost = r.speed[i - 1] * r.speed[i - 1] - r.speed[i] * r.speed[i];
        if (lost > 2 * DriveLimits{}.brake * Route::kSpacing + 0.01f) return false;
    }
    return true;
}

static bool report3() {
    Grid g(20, 20);
    auto noticed = [&](float away) {
        Sentry s(&g, {{3, 10}});
        int t = 0;
        while (!s.step(World::kTick, g, g, s.position() + Vec2{away, 0}, Robot::kRadius) && t < 600) ++t;
        return t * World::kTick;
    };
    return noticed(1.5f) < 0.45f && noticed(1.5f) + 0.1f < noticed(5.5f) && noticed(5.5f) < 1;
}

static bool report4() {
    std::mt19937 rng(6);
    for (int map = 0; map < 200; ++map) {
        Grid g(16, 16);
        for (int i = 0; i < g.size(); ++i) g.setSolid(g.cell(i), rng() % 100 < 25);
        const Cell from{1, 1}, to{14, 13};
        g.setSolid(from, false);
        g.setSolid(to, false);
        // Slow but obviously right: relax every step until nothing improves.
        std::vector<int> best(size_t(g.size()), kInf);
        best[size_t(g.index(from))] = 0;
        for (bool again = true; again;) {
            again = false;
            for (int i = 0; i < g.size(); ++i)
                for (Cell d : kNeighbours) {
                    const Cell a = g.cell(i), b{a.x + d.x, a.y + d.y};
                    const int step = stepCost(g, a, b);
                    if (best[size_t(i)] >= kInf || step >= kInf) continue;
                    int& there = best[size_t(g.index(b))];
                    if (best[size_t(i)] + step < there) { there = best[size_t(i)] + step; again = true; }
                }
        }
        if (astar(g, from, to).cost != best[size_t(g.index(to))]) return false;
    }
    return true;
}

static bool report5() {
    World w(quiet(1));
    const float empty = w.robot().limits().lateral;
    float last = empty;
    for (const auto& c : w.crates()) {
        auto p = autoRoute(w.planGrid(), w.robot().position(), c.at, Robot::kRadius);
        w.apply(DriveCommand{p, false});
        const int before = w.cratesLeft();
        for (int t = 0; t < 120 * 20 && w.cratesLeft() == before; ++t) w.tick();
        if (w.cratesLeft() == before || w.robot().limits().lateral >= last) return false;
        last = w.robot().limits().lateral;
    }
    return last < empty;
}

static bool report6() {
    World w(quiet(2));
    // Park in the first doorway while it is open, then wait for it to shut.
    const Cell door = std::find_if(w.shutters().begin(), w.shutters().end(), [](auto& s) { return !s.closed; })->cell;
    for (int t = 0; t < 120 * 14; ++t) {
        if (w.robot().idle() && distance(w.robot().position(), centre(door)) > 0.25f)
            w.apply(DriveCommand{autoRoute(w.planGrid(), w.robot().position(), centre(door), Robot::kRadius), false});
        w.tick();
        if (w.walkGrid().solid(cellAt(w.robot().position()))) return false;
        if (!w.walkGrid().circleFree(w.robot().position(), Robot::kRadius - 0.06f)) return false;
    }
    return distance(w.robot().position(), centre(door)) < 0.3f;
}

int main() {
    bool (*reports[])() = {report1, report2, report3, report4, report5, report6};
    int fixed = 0, n = 0;
    for (auto check : reports) {
        const bool ok = check();
        fixed += ok;
        std::printf("Report %d  %s\n", ++n, ok ? "FIXED" : "still broken");
    }
    std::printf("%d of 6 fixed\n", fixed);
    return fixed != 6;
}
