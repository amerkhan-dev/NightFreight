#pragma once
#include <utility>
#include <variant>
#include <vector>

#include "levels.hpp"
#include "robot.hpp"
#include "sentry.hpp"

namespace nf {

// Everything the player can do to the simulation. The same commands on the
// same ticks always give the same run, which is what replays and tests rely on.
struct DriveCommand { std::vector<Vec2> stroke; bool extends; };
struct PalletCommand {};
using Command = std::variant<DriveCommand, PalletCommand>;

struct Event {
    enum class Type { Pickup, Bump, Spotted, Caught, Cleared, PalletDropped, PalletGone, Shutter };
    Type type;
    Vec2 at;
};

class World {
public:
    static constexpr float kTick = 1.0f / 120.0f;
    static constexpr float kBeltSpeed = 1.6f;
    static constexpr float kDockRadius = 1.0f;
    static constexpr float kReach = 0.95f;  // crate pickup distance
    static constexpr float kPalletLife = 8.0f;

    enum class Phase { Running, Caught, Cleared };
    enum class Tile : uint8_t { Floor, Wall, Rack, BeltE, BeltW, BeltN, BeltS };
    struct Crate { Vec2 at; bool taken; };
    struct Shutter { Cell cell; bool phaseA; bool closed; };
    struct Pallet { Cell cell; float left; bool solid; };

    explicit World(const Level& level);
    // Sentries hold pointers into walk_, so a World stays where it was built.
    World(const World&) = delete;
    World& operator=(const World&) = delete;

    void apply(const Command& c);
    void tick();

    const Level& level() const { return level_; }
    const Robot& robot() const { return robot_; }
    const std::vector<Sentry>& sentries() const { return sentries_; }
    const std::vector<Crate>& crates() const { return crates_; }
    const std::vector<Shutter>& shutters() const { return shutters_; }
    const std::vector<Pallet>& pallets() const { return pallets_; }
    const Grid& walkGrid() const { return walk_; }
    // What routes are planned on. Closed shutters count as open here: the robot
    // drives up and waits, which beats refusing the order.
    const Grid& planGrid() const { return plan_; }
    const Grid& sightGrid() const { return sight_; }
    Tile tile(Cell c) const { return tiles_[walk_.index(c)]; }
    Vec2 dock() const { return dock_; }

    Phase phase() const { return phase_; }
    float clock() const { return clock_; }  // starts with the first order
    bool started() const { return started_; }
    int palletsLeft() const { return palletsLeft_; }
    int cratesLeft() const;
    float topSpeed() const { return topSpeed_; }
    int timesSpotted() const { return spotted_; }
    float untilShutters() const;
    int rejoins() const { return rejoins_; }  // times the robot re-planned back to its line

    std::vector<Event> takeEvents() { return std::exchange(events_, {}); }
    uint64_t hash() const;

private:
    void setSolid(Cell c, bool solid, bool blocksSight);
    bool occupied(Cell c) const;
    void tickShutters();
    void tickPallets();
    void rejoinRoute();
    Vec2 beltUnder(Vec2 p) const;
    void emit(Event::Type t, Vec2 at) { events_.push_back({t, at}); }

    Level level_;
    Grid walk_, sight_, plan_;
    std::vector<Tile> tiles_;
    Robot robot_;
    std::vector<Sentry> sentries_;
    std::vector<Crate> crates_;
    std::vector<Shutter> shutters_;
    std::vector<Pallet> pallets_;
    std::vector<Event> events_;
    Vec2 dock_;
    Phase phase_ = Phase::Running;
    int ticks_ = 0;
    float clock_ = 0, topSpeed_ = 0, noiseCooldown_ = 0, rejoinCooldown_ = 0;
    bool started_ = false;
    int palletsLeft_ = 0, spotted_ = 0, rejoins_ = 0;
};

}  // namespace nf
