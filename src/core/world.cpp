#include "world.hpp"

#include <cstring>
#include <stdexcept>

namespace nf {

World::World(const Level& level)
    : level_(level),
      walk_(kMapWidth + 2, kMapHeight + 2),
      sight_(kMapWidth + 2, kMapHeight + 2),
      plan_(kMapWidth + 2, kMapHeight + 2),
      tiles_(walk_.size(), Tile::Floor),
      palletsLeft_(level.pallets) {
    if (int(level.map.size()) != kMapHeight) throw std::runtime_error(std::string(level.name) + ": wrong map height");

    Vec2 start{2, 2};
    for (int y = 0; y < walk_.height(); ++y)
        for (int x = 0; x < walk_.width(); ++x) {
            const bool border = x == 0 || y == 0 || x == walk_.width() - 1 || y == walk_.height() - 1;
            if (!border && int(level.map[y - 1].size()) != kMapWidth)
                throw std::runtime_error(std::string(level.name) + ": wrong width in row " + std::to_string(y - 1));
            const char ch = border ? 'W' : level.map[y - 1][x - 1];
            const Cell c{x, y};
            Tile& t = tiles_[walk_.index(c)];
            switch (ch) {
            case '.': break;
            case '#': t = Tile::Rack; break;
            case 'W': t = Tile::Wall; break;
            case '>': t = Tile::BeltE; break;
            case '<': t = Tile::BeltW; break;
            case '^': t = Tile::BeltN; break;
            case 'v': t = Tile::BeltS; break;
            case 'S': start = centre(c); break;
            case 'E': dock_ = centre(c); break;
            case 'c': crates_.push_back({centre(c), false}); break;
            case 'A': case 'B': shutters_.push_back({c, ch == 'A', false}); break;
            default: throw std::runtime_error(std::string("unknown map symbol ") + ch);
            }
            if (t == Tile::Rack || t == Tile::Wall) {
                walk_.setSolid(c, true);
                sight_.setSolid(c, true);
                plan_.setSolid(c, true);
            }
        }

    robot_.place(start, 0);
    for (const auto& patrol : level.patrols) {
        std::vector<Cell> cells;
        for (Cell c : patrol) cells.push_back({c.x + 1, c.y + 1});
        sentries_.emplace_back(&walk_, cells);
    }
    tickShutters();
    events_.clear();
}

int World::cratesLeft() const {
    return int(std::count_if(crates_.begin(), crates_.end(), [](const Crate& c) { return !c.taken; }));
}

float World::untilShutters() const {
    if (level_.shutterPeriod <= 0) return 0;
    return level_.shutterPeriod - std::fmod(ticks_ * kTick, level_.shutterPeriod);
}

void World::apply(const Command& command) {
    if (phase_ != Phase::Running) return;
    if (const auto* drive = std::get_if<DriveCommand>(&command)) {
        Route r = buildRoute(drive->stroke, plan_, Robot::kRadius, robot_.limits(), robot_.speed());
        if (r.empty()) return;
        robot_.follow(std::move(r), drive->extends);
        started_ = true;
    } else if (palletsLeft_ > 0) {
        const Cell c = cellAt(robot_.position());
        for (const Pallet& p : pallets_)
            if (p.cell == c) return;
        if (walk_.solid(c)) return;
        for (const Shutter& s : shutters_)
            if (s.cell == c) return;
        --palletsLeft_;
        pallets_.push_back({c, kPalletLife, false});
        emit(Event::Type::PalletDropped, centre(c));
    }
}

void World::setSolid(Cell c, bool solid, bool blocksSight) {
    if (walk_.solid(c) == solid) return;
    walk_.setSolid(c, solid);
    if (blocksSight) sight_.setSolid(c, solid);
    else plan_.setSolid(c, solid);
    for (Sentry& s : sentries_) s.mapChanged(c);
}

// Nothing may turn solid on top of a robot.
bool World::occupied(Cell c) const {
    auto touches = [&](Vec2 p, float r) {
        Vec2 nearest{std::clamp(p.x, float(c.x), c.x + 1.f), std::clamp(p.y, float(c.y), c.y + 1.f)};
        return distance(nearest, p) < r;
    };
    if (touches(robot_.position(), Robot::kRadius)) return true;
    return std::any_of(sentries_.begin(), sentries_.end(),
                       [&](const Sentry& s) { return touches(s.position(), Sentry::kRadius); });
}

void World::tickShutters() {
    if (level_.shutterPeriod <= 0) return;
    const bool aClosed = int(ticks_ * kTick / level_.shutterPeriod) % 2 != 0;
    for (Shutter& s : shutters_) {
        const bool want = s.phaseA == aClosed;
        if (want == s.closed || (want && occupied(s.cell))) continue;
        s.closed = want;
        setSolid(s.cell, want, true);
        emit(Event::Type::Shutter, centre(s.cell));
    }
}

void World::tickPallets() {
    for (Pallet& p : pallets_) {
        p.left -= kTick;
        if (!p.solid && !occupied(p.cell)) {
            p.solid = true;
            setSolid(p.cell, true, false);  // low enough to see over
        }
        if (p.left <= 0) {
            if (p.solid) setSolid(p.cell, false, false);
            emit(Event::Type::PalletGone, centre(p.cell));
        }
    }
    pallets_.erase(std::remove_if(pallets_.begin(), pallets_.end(), [](const Pallet& p) { return p.left <= 0; }),
                   pallets_.end());
}

Vec2 World::beltUnder(Vec2 p) const {
    switch (tile(cellAt(p))) {
    case Tile::BeltE: return {kBeltSpeed, 0};
    case Tile::BeltW: return {-kBeltSpeed, 0};
    case Tile::BeltN: return {0, -kBeltSpeed};
    case Tile::BeltS: return {0, kBeltSpeed};
    default: return {};
    }
}

// Momentum or a belt can leave the robot round a corner from its own line. If
// it can't drive straight back, plan a way back and keep the rest of the route.
void World::rejoinRoute() {
    rejoinCooldown_ -= kTick;
    if (robot_.idle() || robot_.obstructed() || rejoinCooldown_ > 0) return;
    if (robot_.trackingError() < 0.5f && !robot_.stalled()) return;
    if (walk_.sweepFree(robot_.position(), robot_.lookahead(), Robot::kRadius * 0.9f)) return;
    rejoinCooldown_ = 0.25f;
    const auto& pts = robot_.route().points;
    auto stroke = autoRoute(plan_, robot_.position(), pts[robot_.progress()], Robot::kRadius * 0.95f);
    if (stroke.empty()) return;
    stroke.insert(stroke.end(), pts.begin() + robot_.progress(), pts.end());
    robot_.follow(buildRoute(stroke, plan_, Robot::kRadius, robot_.limits(), robot_.speed()), false);
    ++rejoins_;
}

void World::tick() {
    if (phase_ != Phase::Running) return;
    ++ticks_;
    if (started_) clock_ += kTick;
    tickShutters();
    tickPallets();

    const float impact = robot_.step(kTick, walk_, beltUnder(robot_.position()));
    rejoinRoute();
    topSpeed_ = std::max(topSpeed_, robot_.speed());
    noiseCooldown_ -= kTick;
    if (impact > Robot::kBumpSpeed && noiseCooldown_ <= 0) {
        noiseCooldown_ = 0.5f;
        emit(Event::Type::Bump, robot_.position());
        for (Sentry& s : sentries_)
            if (distance(s.position(), robot_.position()) < 7) s.hearNoise(robot_.position());
    }

    for (Crate& c : crates_) {
        if (c.taken || distance(c.at, robot_.position()) > kReach) continue;
        c.taken = true;
        robot_.setPayload(int(crates_.size()) - cratesLeft());
        emit(Event::Type::Pickup, c.at);
    }

    for (Sentry& s : sentries_) {
        if (s.step(kTick, walk_, sight_, robot_.position(), Robot::kRadius)) {
            ++spotted_;
            emit(Event::Type::Spotted, s.position());
        }
        if (distance(s.position(), robot_.position()) < Sentry::kRadius + Robot::kRadius) {
            phase_ = Phase::Caught;
            emit(Event::Type::Caught, robot_.position());
            return;
        }
    }

    if (cratesLeft() == 0 && distance(robot_.position(), dock_) < kDockRadius) {
        phase_ = Phase::Cleared;
        emit(Event::Type::Cleared, dock_);
    }
}

uint64_t World::hash() const {
    uint64_t h = 1469598103934665603ull;  // FNV-1a
    auto mix = [&](float f) {
        uint32_t bits;
        std::memcpy(&bits, &f, 4);
        for (int i = 0; i < 4; ++i) h = (h ^ ((bits >> (8 * i)) & 0xff)) * 1099511628211ull;
    };
    mix(robot_.position().x);
    mix(robot_.position().y);
    mix(robot_.heading());
    mix(clock_);
    for (const Sentry& s : sentries_) {
        mix(s.position().x);
        mix(s.position().y);
        mix(s.suspicion());
    }
    return h;
}

}  // namespace nf
