// Records one run as CSV: where the robot really was, and what its wheels did.
// Position estimators can be replayed and scored against this.
//
//   ./build/trace 5 > trace.csv     (level 1 to 6, no guards)
#include <cstdio>
#include <cstdlib>

#include "../src/core/world.hpp"

using namespace nf;

int main(int argc, char** argv) {
    const int number = argc > 1 ? std::atoi(argv[1]) : 1;
    if (number < 1 || number > int(levels().size())) {
        std::fprintf(stderr, "usage: trace [level 1-%d]\n", int(levels().size()));
        return 1;
    }
    Level level = levels()[size_t(number - 1)];
    level.patrols.clear();
    World w(level);

    std::puts("t,x,y,heading,left,right");
    const int limit = int(120 / World::kTick);
    for (int t = 0; t < limit && w.phase() == World::Phase::Running; ++t) {
        const Robot& r = w.robot();
        if (r.idle()) {
            Vec2 next = w.dock();
            for (const auto& c : w.crates())
                if (!c.taken) { next = c.at; break; }
            auto route = autoRoute(w.planGrid(), r.position(), next, Robot::kRadius);
            if (!route.empty()) w.apply(DriveCommand{route, false});
        }
        w.tick();
        std::printf("%.4f,%.4f,%.4f,%.5f,%.4f,%.4f\n", (t + 1) * World::kTick, r.position().x, r.position().y,
                    r.heading(), r.wheelLeft(), r.wheelRight());
    }
    if (w.phase() != World::Phase::Cleared) {
        std::fprintf(stderr, "level %d was not finished\n", number);
        return 1;
    }
}
