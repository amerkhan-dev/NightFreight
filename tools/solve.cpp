// Proves every level can be finished, using only orders a player can give.
// Random-restart search over crate order, detours, waits and pallet drops.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <random>

#include "../src/core/world.hpp"

using namespace nf;

struct Leg { Vec2 to; float wait; bool via; bool pallet; };

static float play(const Level& level, const std::vector<Leg>& plan, int* spotted) {
    World w(level);
    size_t leg = 0;
    float waited = 0;
    while (w.phase() == World::Phase::Running && w.clock() < 90) {
        if (leg < plan.size()) {
            const Leg& l = plan[leg];
            if ((waited += World::kTick) >= l.wait) {
                auto p = autoRoute(w.planGrid(), w.robot().position(), l.to, Robot::kRadius);
                // Shut out: ask again shortly, as a player would.
                if (p.empty()) { waited = l.wait - 0.25f; }
                else {
                    if (l.pallet) w.apply(PalletCommand{});
                    w.apply(DriveCommand{p, false});
                    ++leg;
                    waited = -1e9f;
                }
            }
        }
        w.tick();
        // Give the next order just before arrival so the robot doesn't stop dead.
        if (leg > 0 && waited < 0 && (w.robot().idle() || distance(w.robot().position(), plan[leg - 1].to) < 0.6f)) {
            waited = 0;
            if (w.robot().idle() && leg == plan.size()) break;
        }
    }
    *spotted = w.timesSpotted();
    return w.phase() == World::Phase::Cleared ? w.clock() : 1e9f;
}

int main(int argc, char** argv) {
    const int tries = argc > 1 ? std::atoi(argv[1]) : 1500;
    bool ok = true;
    for (const Level& level : levels()) {
        std::mt19937 rng(99);
        auto unit = [&] { return (rng() % 10000) / 10000.f; };
        World probe(level);
        std::vector<Leg> best;
        float bestTime = 1e9f;
        int wins = 0, bestSpotted = 0;
        for (int i = 0; i < tries; ++i) {
            std::vector<Leg> plan;
            if (!best.empty() && i % 3) {
                plan = best;
                Leg& l = plan[rng() % plan.size()];
                l.wait = unit() < 0.5f ? 0 : unit() * 3;
                if (unit() < 0.3f && plan.size() > 2) std::swap(plan[rng() % (plan.size() - 1)], plan[rng() % (plan.size() - 1)]);
                if (l.via && unit() < 0.5f) plan.erase(plan.begin() + (&l - plan.data()));
            } else {
                for (const auto& c : probe.crates()) plan.push_back({c.at, unit() < 0.5f ? 0 : unit() * 4, false, unit() < 0.2f});
                std::shuffle(plan.begin(), plan.end(), rng);
                for (int k = int(rng() % 3); k > 0; --k) {
                    Cell c{1 + int(rng() % kMapWidth), 1 + int(rng() % kMapHeight)};
                    if (!probe.walkGrid().solid(c))
                        plan.insert(plan.begin() + rng() % (plan.size() + 1), {centre(c), unit() * 2, true, false});
                }
                plan.push_back({probe.dock(), 0, false, false});
            }
            int spotted;
            float t = play(level, plan, &spotted);
            wins += t < 1e8f;
            if (t < bestTime) { bestTime = t; best = plan; bestSpotted = spotted; }
        }
        ok &= wins > 0;
        std::printf("%-14s best %5.1f s (spotted %d)  %d/%d plans finish   medals: gold %.0f silver %.0f\n",
                    level.name, wins ? bestTime : -1.f, bestSpotted, wins, tries, level.gold, level.silver);
    }
    return ok ? 0 : 1;
}
