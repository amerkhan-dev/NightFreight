#include "view.hpp"

#include "rlgl.h"

namespace nf {
namespace {

// Stable per-cell noise, so box layouts don't change between redraws.
unsigned hashCell(int x, int y, int salt) {
    unsigned h = unsigned(x) * 374761393u + unsigned(y) * 668265263u + unsigned(salt) * 2246822519u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return h ^ (h >> 16);
}

Pose between(const Pose& a, const Pose& b, float t) {
    return {lerp(a.at, b.at, t), a.heading + wrapAngle(b.heading - a.heading) * t};
}

struct Local {  // draw in an object's own frame
    Local(Vector2 at, float heading) {
        rlPushMatrix();
        rlTranslatef(at.x, at.y, 0);
        rlRotatef(heading * RAD2DEG, 0, 0, 1);
    }
    ~Local() { rlPopMatrix(); }
};

void roundRect(float x, float y, float w, float h, float r, Color c) {
    DrawRectangleRounded({x, y, w, h}, std::min(1.f, 2 * r / std::min(w, h)), 6, c);
}

void hazard(Rectangle r, float stripe, Color a, Color b) {
    DrawRectangleRec(r, a);
    // One-pixel rows, each shifted by one, so any rectangle clips cleanly.
    for (float dy = 0; dy < r.height; ++dy)
        for (float x = -std::fmod(dy, stripe * 2); x < r.width; x += stripe * 2) {
            const float from = std::max(0.f, x), to = std::min(r.width, x + stripe);
            if (to > from) DrawRectangleRec({r.x + from, r.y + dy, to - from, 1}, b);
        }
}

void drawBoxes(int x, int y) {
    const float X = x * kCell, Y = y * kCell;
    const unsigned h = hashCell(x, y, 1);
    const Color tones[3] = {ink::card, ink::cardAlt, ink::cardPale};
    auto box = [&](float bx, float by, float w, float d, unsigned k) {
        DrawRectangleRec({X + bx, Y + by, w, d}, tones[k % 3]);
        if (w > d) DrawRectangleRec({X + bx, Y + by + d / 2 - 1.5f, w, 3}, Fade(ink::tape, 0.8f));
        else       DrawRectangleRec({X + bx + w / 2 - 1.5f, Y + by, 3, d}, Fade(ink::tape, 0.8f));
        DrawRectangleRec({X + bx, Y + by + d - 2, w, 2}, Fade(BLACK, 0.18f));
        DrawRectangleRec({X + bx + w - 1.5f, Y + by, 1.5f, d}, Fade(BLACK, 0.12f));
    };
    switch (h % 5) {
    case 0: box(3, 3, 34, 26, h >> 3); break;
    case 1: box(3, 3, 16, 26, h >> 3); box(21, 3, 16, 26, h >> 5); break;
    case 2: box(3, 3, 20, 26, h >> 4); box(25, 3, 12, 12, h >> 6); box(25, 17, 12, 12, h >> 8); break;
    case 3: box(3, 3, 34, 12, h >> 3); box(3, 17, 34, 12, h >> 5); break;
    default: box(3, 5, 15, 15, h >> 4); box(20, 3, 17, 26, h >> 7); break;
    }
}

}  // namespace

void View::setLevel(const World& w, int number, const Fonts& fonts, float scale) {
    unload();
    floor_ = LoadRenderTexture(int(kPageW * scale), int(kHudTop * scale));
    SetTextureFilter(floor_.texture, TEXTURE_FILTER_BILINEAR);
    BeginTextureMode(floor_);
    BeginMode2D({{0, 0}, {0, 0}, 0, scale});
    paintFloor(w, number, fonts);
    EndMode2D();
    EndTextureMode();

    particles_.clear();
    marks_.clear();
    rings_.clear();
    nextMark_ = 0;
    shake_ = 0;
    remember(w);
    robot_ = robotBefore_;
    lastLeft_ = lastRight_ = robot_.at;
}

void View::unload() {
    if (floor_.id) UnloadRenderTexture(floor_);
    floor_ = {};
}

void View::paintFloor(const World& w, int number, const Fonts& fonts) {
    ClearBackground(ink::floor);
    const Grid& g = w.walkGrid();
    auto isRack = [&](int x, int y) { return g.inside({x, y}) && w.tile({x, y}) == World::Tile::Rack; };
    auto isWall = [&](int x, int y) { return !g.inside({x, y}) || w.tile({x, y}) == World::Tile::Wall; };

    for (int y = 0; y < g.height(); y += 2)
        for (int x = 0; x < g.width(); x += 2)
            if ((x + y) % 4 == 0) DrawRectangle(int(x * kCell), int(y * kCell), 80, 80, ink::floorAlt);
    for (int x = 0; x <= g.width(); x += 4) DrawRectangle(int(x * kCell), 0, 1, int(kHudTop), ink::joint);
    for (int y = 0; y <= g.height(); y += 4) DrawRectangle(0, int(y * kCell), int(kPageW), 1, ink::joint);
    for (unsigned i = 0; i < 420; ++i) {  // scuffs
        const unsigned h = hashCell(int(i), number, 9);
        const float a = float(h % 628) / 100, len = 4 + float((h >> 9) % 22);
        const Vector2 p{float((h >> 4) % 1280), float((h >> 14) % 640)};
        DrawLineEx(p, {p.x + std::cos(a) * len, p.y + std::sin(a) * len}, 1.2f, Fade(h & 1 ? BLACK : ink::paint, 0.07f));
    }
    text(fonts.bold, TextFormat("%d", number), 1222, 44, 120, Fade(ink::paint, 0.2f), Align::Right);

    const Vector2 d = px(w.dock());
    const Rectangle dock{d.x - 44, d.y - 44, 88, 88};
    DrawRectangleRec(dock, Fade(ink::night, 0.35f));
    for (int i = 0; i < 4; ++i) {
        const bool flat = i < 2;
        const float o = i % 2 ? 80.f : 0.f;
        hazard(flat ? Rectangle{dock.x, dock.y + o, 88, 8} : Rectangle{dock.x + o, dock.y, 8, 88}, 10, ink::gold, ink::night);
    }

    // Painted keep-clear line around every rack, then the rack's shadow.
    for (int y = 0; y < g.height(); ++y)
        for (int x = 0; x < g.width(); ++x)
            if (isRack(x, y)) DrawRectangleRec({x * kCell - 7, y * kCell - 7, kCell + 14, kCell + 14}, Fade(ink::paint, 1));
    for (int y = 0; y < g.height(); ++y)
        for (int x = 0; x < g.width(); ++x)
            if (isRack(x, y)) DrawRectangleRec({x * kCell - 5, y * kCell - 5, kCell + 10, kCell + 10}, ink::floorAlt);
    for (int y = 0; y < g.height(); ++y)
        for (int x = 0; x < g.width(); ++x)
            if (isRack(x, y) || isWall(x, y)) DrawRectangleRec({x * kCell + 7, y * kCell + 9, kCell, kCell}, {20, 58, 58, 255});

    for (int y = 0; y < g.height(); ++y)
        for (int x = 0; x < g.width(); ++x) {
            const float X = x * kCell, Y = y * kCell;
            const World::Tile t = w.tile({x, y});
            if (t >= World::Tile::BeltE) {
                DrawRectangleRec({X, Y, kCell, kCell}, {50, 46, 60, 255});
                const bool flat = t == World::Tile::BeltE || t == World::Tile::BeltW;
                const int ax = flat ? 0 : 1, ay = flat ? 1 : 0;
                auto belt = [&](int bx, int by) { return g.inside({bx, by}) && w.tile({bx, by}) == t; };
                if (!belt(x - ax, y - ay)) DrawRectangleRec({X, Y, flat ? kCell : 4, flat ? 4 : kCell}, ink::silver);
                if (!belt(x + ax, y + ay)) DrawRectangleRec({X + ax * 36, Y + ay * 36, flat ? kCell : 4, flat ? 4 : kCell}, ink::silver);
            } else if (isWall(x, y)) {
                DrawRectangleRec({X, Y, kCell, kCell}, ink::night);
                if (!isWall(x, y + 1)) DrawRectangleRec({X, Y + 30, kCell, 10}, ink::nightEdge);
            } else if (isRack(x, y)) {
                DrawRectangleRec({X, Y, kCell, kCell}, ink::steelDark);
                drawBoxes(x, y);
                const bool front = !isRack(x, y + 1);
                DrawRectangleRec({X, Y + 31, kCell, front ? 9.f : 2.f}, ink::steel);
                if (front) for (int i = 0; i < 4; ++i) DrawCircleV({X + 5 + i * 10.f, Y + 35.5f}, 1.4f, ink::steelDark);
                if (!isRack(x - 1, y)) DrawRectangleRec({X, Y, 3, kCell}, ink::steel);
                if (!isRack(x + 1, y)) DrawRectangleRec({X + 37, Y, 3, kCell}, ink::steel);
                if (!isRack(x, y - 1)) DrawRectangleRec({X, Y, kCell, 2.5f}, ink::steel);
            }
        }
}

void View::remember(const World& w) {
    robotBefore_ = {w.robot().position(), w.robot().heading()};
    before_.clear();
    for (const Sentry& s : w.sentries()) before_.push_back({s.position(), s.heading()});
}

void View::burst(Vec2 at, Color c, int n, float speed) {
    for (int i = 0; i < n; ++i) {
        const float a = GetRandomValue(0, 628) / 100.f, v = speed * GetRandomValue(30, 100) / 100.f;
        particles_.push_back({at, heading(a) * v, 0, GetRandomValue(25, 60) / 100.f, GetRandomValue(20, 50) / 10.f, c});
    }
}

void View::onEvent(const Event& e) {
    switch (e.type) {
    case Event::Type::Pickup: burst(e.at, ink::tape, 14, 4); rings_.push_back({e.at, 0, ink::paint}); break;
    case Event::Type::Bump: burst(e.at, ink::paint, 10, 3); rings_.push_back({e.at, 0, ink::slow}); shake_ = 5; break;
    case Event::Type::Spotted: rings_.push_back({e.at, 0, ink::alarm}); shake_ = 3; break;
    case Event::Type::Caught: burst(e.at, ink::alarm, 30, 6); burst(e.at, ink::robot, 20, 5); shake_ = 12; break;
    case Event::Type::Cleared: burst(e.at, ink::gold, 40, 7); burst(e.at, ink::paint, 20, 5); break;
    case Event::Type::PalletDropped: burst(e.at, ink::card, 8, 2.5f); break;
    case Event::Type::PalletGone: burst(e.at, ink::card, 12, 3); break;
    case Event::Type::Shutter: break;
    }
}

Vector2 View::shake() const {
    return {std::sin(time_ * 71) * shake_, std::cos(time_ * 57) * shake_};
}

void View::update(const World& w, float dt) {
    time_ += dt;
    shake_ *= std::exp(-dt * 9);
    for (Particle& p : particles_) {
        p.age += dt;
        p.at += p.velocity * dt;
        p.velocity = p.velocity * std::exp(-dt * 4);
    }
    particles_.erase(std::remove_if(particles_.begin(), particles_.end(), [](auto& p) { return p.age > p.life; }), particles_.end());
    for (Ring& r : rings_) r.age += dt;
    rings_.erase(std::remove_if(rings_.begin(), rings_.end(), [](auto& r) { return r.age > 0.7f; }), rings_.end());

    // Tyre marks where cornering uses most of the available grip.
    const Robot& r = w.robot();
    const Vec2 side = heading(r.heading() + kPi / 2) * (Robot::kTrack / 2);
    const Vec2 left = r.position() - side, right = r.position() + side;
    if (distance(left, lastLeft_) > 0.08f) {
        const float grip = std::abs(r.speed() * r.yawRate()) / r.limits().lateral;
        if (grip > 0.55f && distance(left, lastLeft_) < 0.5f)
            for (Mark m : {Mark{lastLeft_, left, grip}, Mark{lastRight_, right, grip}}) {
                if (marks_.size() < 1200) marks_.push_back(m);
                else marks_[nextMark_++ % marks_.size()] = m;
            }
        lastLeft_ = left;
        lastRight_ = right;
    }
}

void View::drawDynamicFloor(const World& w) {
    const Grid& g = w.walkGrid();
    for (int y = 0; y < g.height(); ++y)
        for (int x = 0; x < g.width(); ++x) {
            const World::Tile t = w.tile({x, y});
            if (t < World::Tile::BeltE) continue;
            const float dirs[4] = {0, kPi, -kPi / 2, kPi / 2};
            const float slide = std::fmod(time_ * World::kBeltSpeed * kCell, 20.f);
            Local frame(px(centre({x, y})), dirs[int(t) - int(World::Tile::BeltE)]);
            for (float o = -20; o < 20; o += 20) {
                const float cx = o + slide;
                DrawLineEx({cx - 5, -8}, {cx + 2, 0}, 3, {112, 104, 128, 255});
                DrawLineEx({cx + 2, 0}, {cx - 5, 8}, 3, {112, 104, 128, 255});
            }
        }

    for (const auto& s : w.shutters()) {
        const float X = s.cell.x * kCell, Y = s.cell.y * kCell;
        const bool soon = w.untilShutters() < 1 && std::fmod(time_ * 6, 2.f) < 1;
        if (s.closed) {
            DrawRectangleRec({X + 7, Y + 9, kCell, kCell}, {20, 58, 58, 255});
            hazard({X, Y, kCell, kCell}, 13, soon ? ink::text : ink::gold, ink::night);
        } else {
            // Sill on the two faces you drive through.
            const Color sill = soon ? ink::slow : ink::gold;
            const auto wall = [&](int dx, int dy) { return w.tile({s.cell.x + dx, s.cell.y + dy}) == World::Tile::Wall; };
            if (wall(0, -1) || wall(0, 1)) {
                DrawRectangleRec({X, Y, 4, kCell}, sill);
                DrawRectangleRec({X + 36, Y, 4, kCell}, sill);
            } else {
                DrawRectangleRec({X, Y, kCell, 4}, sill);
                DrawRectangleRec({X, Y + 36, kCell, 4}, sill);
            }
        }
    }

    const bool ready = w.cratesLeft() == 0;
    const Vector2 d = px(w.dock());
    if (ready) DrawRectangleRec({d.x - 36, d.y - 36, 72, 72}, Fade(ink::gold, 0.35f + 0.25f * std::sin(time_ * 6)));
    for (int i = 0; i < 3; ++i) {
        const float k = ready ? std::fmod(time_ * 2 + i / 3.f, 1.f) : i / 3.f;
        const float y = d.y - 26 + k * 40;
        DrawLineEx({d.x - 14, y}, {d.x, y + 11}, 5, Fade(ink::paint, ready ? 1 - k * 0.6f : 0.35f));
        DrawLineEx({d.x, y + 11}, {d.x + 14, y}, 5, Fade(ink::paint, ready ? 1 - k * 0.6f : 0.35f));
    }

    for (const Mark& m : marks_) DrawLineEx(px(m.a), px(m.b), 4, Fade(BLACK, std::min(0.3f, m.strength * 0.25f)));
}

void View::drawRoute(const World& w) {
    const Robot& r = w.robot();
    if (r.idle()) return;
    const Route& route = r.route();
    const float top = r.limits().maxSpeed;
    auto colour = [&](float v) {
        const float t = std::clamp((v / top - 0.3f) / 0.6f, 0.f, 1.f);
        return t < 0.5f ? mix(ink::slow, ink::gold, t * 2) : mix(ink::gold, WHITE, t * 2 - 1);
    };
    const int n = int(route.points.size());
    for (int i = r.progress() + 1; i < n; ++i) DrawLineEx(px(route.points[i - 1]), px(route.points[i]), 10, Fade(ink::night, 0.45f));
    for (int i = r.progress() + 1; i < n; ++i) {
        const Color c = colour(route.speed[i]);
        DrawLineEx(px(route.points[i - 1]), px(route.points[i]), 5.5f, c);
        DrawCircleV(px(route.points[i]), 2.7f, c);
    }
    const Vector2 end = px(route.points.back());
    DrawCircleV(end, 9, ink::night);
    DrawCircleV(end, 6, ink::text);
}

void View::drawCone(const World& w, const Sentry& s, Pose p) {
    constexpr int kRays = 44;
    Vector2 fan[kRays + 2], fill[kRays + 2];
    fan[0] = fill[0] = px(p.at);
    const bool hunting = s.state() == Sentry::State::Chase;
    for (int i = 0; i <= kRays; ++i) {
        // Raylib wants fans wound anticlockwise on a y-down screen.
        const Vec2 dir = heading(p.heading + Sentry::kHalfAngle * (1 - 2.f * i / kRays));
        const float d = w.sightGrid().raycast(p.at, dir, Sentry::kSight);
        fan[i + 1] = px(p.at + dir * d);
        fill[i + 1] = px(p.at + dir * std::min(d, Sentry::kSight * s.suspicion()));
    }
    DrawTriangleFan(fan, kRays + 2, Fade(ink::alarm, hunting ? 0.62f : 0.44f));
    if (s.suspicion() > 0.01f) DrawTriangleFan(fill, kRays + 2, Fade(ink::alarm, 0.45f));
    DrawLineEx(fan[0], fan[1], 1.5f, Fade(ink::alarm, 0.8f));
    DrawLineEx(fan[0], fan[kRays + 1], 1.5f, Fade(ink::alarm, 0.8f));
}

void View::drawSentry(const Sentry& s, Pose p, const Fonts& fonts) {
    const Vector2 at = px(p.at);
    const bool hunting = s.state() == Sentry::State::Chase;
    DrawCircleV({at.x + 4, at.y + 6}, 15, Fade(BLACK, 0.28f));
    {
        Local frame(at, p.heading);
        roundRect(-13, -17, 24, 7, 3, {18, 13, 24, 255});
        roundRect(-13, 10, 24, 7, 3, {18, 13, 24, 255});
        DrawCircleV({0, 0}, 14, ink::nightSoft);
        DrawCircleV({-2, 0}, 9, ink::nightEdge);
        DrawRing({0, 0}, 9.5f, 14, -42, 42, 14, ink::alarm);
        DrawCircleV({11.5f, 0}, 2.4f, WHITE);
        if (hunting) DrawCircleV({-3, 0}, 5, std::fmod(time_ * 8, 2.f) < 1 ? ink::alarm : ink::text);
    }
    const char* sign = hunting ? "!" : s.state() != Sentry::State::Patrol || s.suspicion() > 0.05f ? "?" : nullptr;
    if (sign) {
        DrawCircleV({at.x, at.y - 33}, 12, ink::night);
        text(fonts.bold, sign, at.x, at.y - 45, 24, hunting ? ink::alarm : ink::text, Align::Centre);
    }
}

void drawRobot(Vector2 at, float h, int crates, float time, float alpha) {
    auto c = [&](Color k) { return Fade(k, alpha); };
    {
        Local shadow({at.x + 5, at.y + 7}, h);
        roundRect(-15, -13, 30, 26, 7, Fade(BLACK, 0.3f * alpha));
    }
    Local frame(at, h);
    rlScalef(1.15f, 1.15f, 1);
    roundRect(-10, -15, 16, 6, 2, c({24, 18, 32, 255}));
    roundRect(-10, 9, 16, 6, 2, c({24, 18, 32, 255}));
    roundRect(-15, -11, 30, 22, 7, c(ink::robotDark));
    roundRect(-14, -11, 28, 20, 6, c(ink::robot));
    roundRect(9, -7, 4, 14, 2, c(ink::night));
    DrawCircleV({12, -5}, 1.8f, c(WHITE));
    DrawCircleV({12, 5}, 1.8f, c(WHITE));
    if (crates > 0) {
        const float s = std::min(16.f, 10.f + crates * 1.5f);
        for (int i = 0; i < crates; ++i) {
            const float o = i * 1.6f;
            DrawRectangleRec({-13 - o, -s / 2 - o * 0.6f, s, s}, c(i % 2 ? ink::cardAlt : ink::card));
            DrawRectangleRec({-13 - o + s / 2 - 1.5f, -s / 2 - o * 0.6f, 3, s}, c(ink::tape));
            DrawRectangleLinesEx({-13 - o, -s / 2 - o * 0.6f, s, s}, 1, Fade(BLACK, 0.25f * alpha));
        }
    } else {
        DrawCircleV({-3, 0}, 6, c(ink::night));
        const float spin = time * 14;
        DrawLineEx({-3, 0}, {-3 + 5 * std::cos(spin), 5 * std::sin(spin)}, 2.2f, c(ink::alarm));
    }
}

void View::drawXray(const World& w, const Fonts& fonts) {
    const Robot& r = w.robot();
    // The nearest sentry's D* Lite cost field: what "close to the goal" means to it.
    const Sentry* nearest = nullptr;
    for (const Sentry& s : w.sentries())
        if (!nearest || distance(s.position(), r.position()) < distance(nearest->position(), r.position())) nearest = &s;
    if (nearest) {
        const Grid& g = w.walkGrid();
        for (int i = 0; i < g.size(); ++i) {
            const Cell c = g.cell(i);
            const int cost = nearest->planner().costAt(c);
            if (cost >= kInf || g.solid(c)) continue;
            const float t = std::min(1.f, cost / 260.f);
            DrawRectangleRec({c.x * kCell + 1, c.y * kCell + 1, kCell - 2, kCell - 2}, Fade(mix(ink::alarm, ink::steelDark, t), 0.42f));
            text(fonts.medium, TextFormat("%d", cost), c.x * kCell + kCell / 2, c.y * kCell + 12, 16, Fade(ink::text, 0.75f), Align::Centre);
        }
    }
    for (const Sentry& s : w.sentries()) {
        const auto path = s.planner().path();
        for (size_t i = 1; i < path.size(); ++i) DrawLineEx(px(centre(path[i - 1])), px(centre(path[i])), 3, ink::alarm);
        if (!path.empty()) DrawRing(px(centre(path.back())), 6, 9, 0, 360, 24, ink::alarm);
    }
    // Lidar sweep and the pure pursuit target.
    for (int i = 0; i < 72; ++i) {
        const Vec2 dir = heading(i * 2 * kPi / 72);
        const float d = w.walkGrid().raycast(r.position(), dir, 7);
        DrawLineEx(px(r.position()), px(r.position() + dir * d), 1, Fade(ink::text, 0.14f));
        if (d < 7) DrawCircleV(px(r.position() + dir * d), 2.6f, ink::text);
    }
    if (!r.idle()) {
        DrawLineEx(px(r.position()), px(r.lookahead()), 2.5f, ink::night);
        DrawCircleV(px(r.lookahead()), 7, ink::night);
        DrawCircleV(px(r.lookahead()), 4.5f, ink::gold);
    }
}

void View::draw(const World& w, float alpha, const Pose* ghost, bool xray, const Fonts& fonts) {
    const Texture2D& t = floor_.texture;
    DrawTexturePro(t, {0, 0, float(t.width), -float(t.height)}, {0, 0, kPageW, kHudTop}, {0, 0}, 0, WHITE);
    drawDynamicFloor(w);
    if (xray) drawXray(w, fonts);

    std::vector<Pose> poses;
    for (size_t i = 0; i < w.sentries().size(); ++i) {
        const Sentry& s = w.sentries()[i];
        poses.push_back(between(before_[i], {s.position(), s.heading()}, alpha));
        drawCone(w, s, poses.back());
    }
    drawRoute(w);

    for (const auto& p : w.pallets()) {
        const Vector2 o{p.cell.x * kCell, p.cell.y * kCell};
        const bool blink = p.left < 1.5f && std::fmod(p.left * 5, 1.f) < 0.5f;
        const float a = p.solid ? (blink ? 0.45f : 1.f) : 0.55f;
        DrawRectangleRec({o.x + 5, o.y + 7, 36, 36}, Fade(BLACK, 0.25f * a));
        DrawRectangleRec({o.x + 2, o.y + 2, 36, 36}, Fade(ink::steelDark, a));
        for (int i = 0; i < 4; ++i) DrawRectangleRec({o.x + 2, o.y + 3 + i * 9.f, 36, 7}, Fade(i % 2 ? ink::card : ink::cardPale, a));
        DrawRectangleRec({o.x + 2, o.y + 40, 36 * p.left / World::kPalletLife, 3}, ink::gold);
    }
    int slot = 0;
    for (const auto& c : w.crates()) {
        ++slot;
        if (c.taken) continue;
        const Vector2 o = px(c.at);
        const float pulse = 0.5f + 0.5f * std::sin(time_ * 3 + slot);
        DrawRing(o, 19 + pulse * 3, 22 + pulse * 3, 0, 360, 36, Fade(ink::paint, 0.95f - pulse * 0.4f));
        DrawRectangleRec({o.x - 9, o.y - 7, 24, 24}, Fade(BLACK, 0.3f));
        DrawRectangleRec({o.x - 13, o.y - 13, 26, 26}, ink::cardPale);
        DrawRectangleRec({o.x - 13, o.y + 7, 26, 6}, ink::cardAlt);
        DrawRectangleRec({o.x - 3, o.y - 13, 6, 26}, ink::slow);
        DrawRectangleLinesEx({o.x - 13, o.y - 13, 26, 26}, 1.5f, Fade(BLACK, 0.3f));
    }

    if (ghost) drawRobot(px(ghost->at), ghost->heading, 0, time_, 0.35f);
    for (size_t i = 0; i < poses.size(); ++i) drawSentry(w.sentries()[i], poses[i], fonts);
    const Pose r = between(robotBefore_, {w.robot().position(), w.robot().heading()}, alpha);
    drawRobot(px(r.at), r.heading, int(w.crates().size()) - w.cratesLeft(), time_, 1);

    for (const Ring& k : rings_) {
        const float q = k.age / 0.7f, rad = 14 + 60 * std::sqrt(q);
        DrawRing(px(k.at), rad - 4 * (1 - q), rad, 0, 360, 48, Fade(k.color, 1 - q));
    }
    for (const Particle& p : particles_) {
        const float s = p.size * (1 - p.age / p.life) * 1.6f;
        const Vector2 o = px(p.at);
        DrawRectangleRec({o.x - s / 2, o.y - s / 2, s, s}, p.color);
    }
}

}  // namespace nf
