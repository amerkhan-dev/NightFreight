// Planner benchmark: an agent crosses a map while obstacles appear on its
// path. Compares repairing with D* Lite against re-running A* from scratch.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <random>

#include "../src/core/astar.hpp"
#include "../src/core/dstar_lite.hpp"
#include "../src/core/world.hpp"

using namespace nf;
using Clock = std::chrono::steady_clock;

static double micros(Clock::time_point a) {
    return std::chrono::duration<double, std::micro>(Clock::now() - a).count();
}
static double percentile(std::vector<double> v, double p) {
    std::sort(v.begin(), v.end());
    return v[size_t(p * (v.size() - 1))];
}

static void planners(int n, int maps) {
    std::mt19937 rng(42);
    std::vector<double> dTime, aTime;
    double dNodes = 0, aNodes = 0;
    for (int m = 0; m < maps; ++m) {
        Grid g(n, n);
        for (int i = 0; i < g.size(); ++i) g.setSolid(g.cell(i), rng() % 100 < 20);
        Cell at{2, 2}, goal{n - 3, n - 3};
        g.setSolid(at, false);
        g.setSolid(goal, false);
        DStarLite d(&g);
        d.reset(at, goal);
        d.replan();
        while (d.reachable() && at != goal) {
            for (int i = 0; i < 6 && at != goal; ++i) at = d.next(at);
            d.moveStart(at);
            auto path = d.path();
            if (path.size() < 14) break;
            Cell block = path[4 + rng() % 8];  // within sensor range, like a dropped pallet
            g.setSolid(block, true);

            auto t = Clock::now();
            d.cellChanged(block);
            dNodes += d.replan();
            dTime.push_back(micros(t));

            t = Clock::now();
            auto fresh = astar(g, at, goal);
            aTime.push_back(micros(t));
            aNodes += fresh.expanded;
            if (fresh.cost != d.cost()) { std::puts("cost mismatch"); std::exit(1); }
        }
    }
    const double k = double(dTime.size());
    std::printf("%3dx%-3d  %5.0f replans | nodes: D* %6.1f  A* %8.1f  (%.0fx) | median us: %6.1f vs %7.1f (%.0fx) | p99 us: %.0f vs %.0f\n",
                n, n, k, dNodes / k, aNodes / k, aNodes / dNodes, percentile(dTime, .5), percentile(aTime, .5),
                percentile(aTime, .5) / percentile(dTime, .5), percentile(dTime, .99), percentile(aTime, .99));
}

static void simulation() {
    std::mt19937 rng(1);
    std::vector<double> us;
    std::vector<double> err;
    double simmed = 0;
    auto all = Clock::now();
    for (int run = 0; run < 200; ++run) {
        World w(levels()[run % levels().size()]);
        for (int t = 0; t < 120 * 40 && w.phase() == World::Phase::Running; ++t) {
            if (t % 240 == 0) {
                Vec2 to{1.5f + rng() % 30, 1.5f + rng() % 14};
                auto p = autoRoute(w.walkGrid(), w.robot().position(), to, Robot::kRadius);
                if (!p.empty()) w.apply(DriveCommand{p, false});
            }
            auto s = Clock::now();
            w.tick();
            us.push_back(micros(s));
            simmed += World::kTick;
            if (!w.robot().idle() && w.robot().speed() > 1) err.push_back(w.robot().trackingError());
        }
    }
    std::printf("simulation  %zu ticks | tick us: median %.2f  p99 %.2f | %.0fx real time | tracking error m: median %.3f  p95 %.3f\n",
                us.size(), percentile(us, .5), percentile(us, .99), simmed / (micros(all) / 1e6),
                percentile(err, .5), percentile(err, .95));
}

// Drives random orders on the belt level with nobody chasing. Finishing the
// level counts as finishing the order.
static void beltTracking() {
    std::mt19937 rng(5);
    Level level = levels()[4];
    level.patrols.clear();
    std::vector<double> err;
    int orders = 0, stuck = 0;
    for (int run = 0; run < 300; ++run) {
        World w(level);
        for (int k = 0; k < 6 && w.phase() == World::Phase::Running; ++k) {
            Vec2 to{1.5f + rng() % 30, 1.5f + rng() % 14};
            auto p = autoRoute(w.planGrid(), w.robot().position(), to, Robot::kRadius);
            if (p.empty()) continue;
            ++orders;
            w.apply(DriveCommand{p, false});
            for (int t = 0; t < 120 * 25 && !w.robot().idle() && w.phase() == World::Phase::Running; ++t) {
                w.tick();
                if (w.robot().speed() > 1) err.push_back(w.robot().trackingError());
            }
            stuck += !w.robot().idle() && w.phase() == World::Phase::Running;
        }
    }
    std::printf("belts       %d orders, %d stuck | tracking error m: median %.3f  p95 %.3f\n", orders, stuck,
                percentile(err, .5), percentile(err, .95));
}

int main() {
    planners(32, 300);
    planners(128, 60);
    planners(256, 30);
    simulation();
    beltTracking();
}
