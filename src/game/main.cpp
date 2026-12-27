// Night Freight: draw a route, and a differential-drive robot does its best to
// follow it. This file is the game loop, input and menus; the rules live in
// src/core and the drawing in view.cpp.
#include <memory>

#include "audio.hpp"
#include "view.hpp"

#ifdef __EMSCRIPTEN__
#include <emscripten.h>
// The largest 16:9 canvas that fits the page, in device pixels.
EM_JS(int, webCanvasWidth, (), {
    var ratio = Math.min(window.devicePixelRatio || 1, 2);
    var w = Math.min(window.innerWidth, window.innerHeight * 16 / 9);
    return Math.max(320, Math.round(w * ratio));
});
#endif

namespace nf {
namespace {

constexpr float kDrawingSpeed = 0.15f;  // time slows down while drawing

class Game {
public:
    Game() {
        fonts_.load();
        audio_.open();
        save_.load(levels().size());
        showTitle();
    }
    ~Game() {
        view_.unload();
        fonts_.unload();
        audio_.close();
    }

    void frame() {
        fitWindow();
        readPointer();
        const float dt = std::min(GetFrameTime(), 0.05f);
        if (screen_ == Screen::Title) runDemo();
        else handlePlayInput();
        simulate(dt);
        draw();
    }

private:
    enum class Screen { Title, Play };

    // ---- window and pointer -------------------------------------------------

    void fitWindow() {
#ifdef __EMSCRIPTEN__
        const int w = webCanvasWidth(), h = int(w * 9 / 16.f + 0.5f);
        if (w != GetScreenWidth() || h != GetScreenHeight()) SetWindowSize(w, h);
#endif
        const float scale = std::min(GetScreenWidth() / kPageW, GetScreenHeight() / kPageH);
        camera_.zoom = scale;
        camera_.offset = {(GetScreenWidth() - kPageW * scale) / 2, (GetScreenHeight() - kPageH * scale) / 2};
        if (std::abs(scale - floorScale_) > 0.001f) {
            floorScale_ = scale;
            view_.setLevel(*world_, level_ + 1, fonts_, scale);
        }
    }

    void readPointer() {
        const Vector2 m = GetMousePosition();
        pointer_ = {(m.x - camera_.offset.x) / camera_.zoom, (m.y - camera_.offset.y) / camera_.zoom};
        pressed_ = IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
        down_ = IsMouseButtonDown(MOUSE_BUTTON_LEFT);
    }

    bool over(Rectangle r) const { return CheckCollisionPointRec(pointer_, r); }

    // Buttons act while they are drawn. `pressed_` is consumed so that one
    // click can't also start a route or hit something underneath.
    bool button(Rectangle r, const char* label, bool primary = false, bool on = false) {
        const bool hot = over(r);
        const Color fill = primary ? (hot ? ink::text : ink::gold) : on ? ink::steel : hot ? ink::nightEdge : ink::nightSoft;
        DrawRectangleRounded(r, 0.28f, 6, fill);
        text(fonts_.bold, label, r.x + r.width / 2, r.y + r.height / 2 - 12, 24, primary ? ink::night : ink::text, Align::Centre);
        if (!hot || !pressed_) return false;
        pressed_ = false;
        audio_.click();
        return true;
    }

    // ---- flow ---------------------------------------------------------------

    void startLevel(int index) {
        level_ = index;
        world_ = std::make_unique<World>(levels()[size_t(index)]);
        if (floorScale_ > 0) view_.setLevel(*world_, index + 1, fonts_, floorScale_);
        sketch_.clear();
        drawing_ = false;
        run_.clear();
        runTicks_ = 0;
        accumulator_ = 0;
        overFor_ = 0;
        newBest_ = false;
        demoWait_ = 0;
    }

    void showTitle() {
        screen_ = Screen::Title;
        startLevel(0);
    }

    void play(int index) {
        screen_ = Screen::Play;
        startLevel(index);
    }

    // Behind the menu, the robot runs errands on the autopilot.
    void runDemo() {
        if (world_->phase() != World::Phase::Running) { startLevel(0); return; }
        demoWait_ -= GetFrameTime();
        if (!world_->robot().idle() || demoWait_ > 0) return;
        demoWait_ = 0.4f;
        const Vec2 to{GetRandomValue(130, 305) / 10.f, GetRandomValue(15, 145) / 10.f};
        auto p = autoRoute(world_->planGrid(), world_->robot().position(), to, Robot::kRadius);
        if (!p.empty()) world_->apply(DriveCommand{p, false});
    }

    // ---- playing ------------------------------------------------------------

    void handlePlayInput() {
        if (IsKeyPressed(KEY_R)) { startLevel(level_); return; }
        if (IsKeyPressed(KEY_ESCAPE)) { showTitle(); return; }
        if (IsKeyPressed(KEY_T)) xray_ = !xray_;
        if (IsKeyPressed(KEY_M)) audio_.toggleMute();
        if (world_->phase() != World::Phase::Running) {
            drawing_ = false;
            if (overFor_ > 0.5f && (IsKeyPressed(KEY_ENTER) || IsKeyPressed(KEY_SPACE))) advance();
            return;
        }
        if (IsKeyPressed(KEY_SPACE) || IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) world_->apply(PalletCommand{});

        const Vec2 at{pointer_.x / kCell, pointer_.y / kCell};
        if (pressed_ && pointer_.y < kHudTop) {
            const Robot& r = world_->robot();
            const bool extend = !r.idle() && distance(at, r.route().points.back()) < 0.9f;
            if (extend) rebase();
            else sketch_.begin(r.position());
            fresh_ = true;
            drawing_ = true;
            rejoins_ = world_->rejoins();
        }
        if (!down_) drawing_ = false;
        if (!drawing_) return;

        // The robot found its own way back to the line mid-stroke. Carry on
        // drawing from the route it has now, not the one we remember.
        if (world_->rejoins() != rejoins_) {
            rejoins_ = world_->rejoins();
            rebase();
            fresh_ = true;
        }
        if (sketch_.extendTo(world_->planGrid(), at, Robot::kRadius)) {
            world_->apply(DriveCommand{sketch_.stroke(), !fresh_});
            fresh_ = false;
        }
    }

    // Restart the sketch as "where the robot is, plus what's left to drive".
    void rebase() {
        const Robot& r = world_->robot();
        sketch_.begin(r.position());
        if (r.idle()) return;
        const auto& pts = r.route().points;
        for (size_t i = size_t(r.progress()) + 3; i < pts.size(); i += 2) sketch_.extendTo(world_->planGrid(), pts[i], Robot::kRadius);
        sketch_.extendTo(world_->planGrid(), pts.back(), Robot::kRadius);
    }

    void advance() {
        const bool won = world_->phase() == World::Phase::Cleared;
        if (!won) startLevel(level_);
        else if (level_ + 1 < int(levels().size())) play(level_ + 1);
        else showTitle();
    }

    void simulate(float dt) {
        const bool running = world_->phase() == World::Phase::Running;
        pace_ += ((drawing_ ? kDrawingSpeed : 1.f) - pace_) * std::min(1.f, dt * 14);
        if (running) {
            accumulator_ += dt * pace_;
            while (accumulator_ >= World::kTick && world_->phase() == World::Phase::Running) {
                accumulator_ -= World::kTick;
                view_.remember(*world_);
                world_->tick();
                if (world_->started() && runTicks_++ % Record::kTicksPerSample == 0)
                    run_.push_back({world_->robot().position(), world_->robot().heading()});
            }
        } else {
            overFor_ += dt;
        }
        for (const Event& e : world_->takeEvents()) {
            view_.onEvent(e);
            if (screen_ == Screen::Play) audio_.play(e.type);
            if (e.type == Event::Type::Cleared && screen_ == Screen::Play) finishRun();
        }
        view_.update(*world_, dt * pace_);
        const Robot& r = world_->robot();
        audio_.setMotor(r.speed(), r.yawRate(), screen_ == Screen::Play && running);
    }

    void finishRun() {
        Record& best = save_.records[size_t(level_)];
        previousBest_ = best.time;
        newBest_ = best.time == 0 || world_->clock() < best.time;
        if (!newBest_) return;
        best = {world_->clock(), run_};
        save_.store();
    }

    // ---- drawing ------------------------------------------------------------

    static Color medal(const Level& l, float t) {
        return t <= 0 ? ink::nightEdge : t <= l.gold ? ink::gold : t <= l.silver ? ink::silver : ink::bronze;
    }

    void draw() {
        BeginDrawing();
        ClearBackground(ink::night);
        Camera2D shaken = camera_;
        const Vector2 s = view_.shake();
        shaken.offset.x += s.x * camera_.zoom;
        shaken.offset.y += s.y * camera_.zoom;
        BeginMode2D(shaken);
        const bool running = world_->phase() == World::Phase::Running;
        Pose ghost;
        const bool hasGhost = screen_ == Screen::Play && world_->started() && ghostNow(ghost);
        view_.draw(*world_, running ? accumulator_ / World::kTick : 1, hasGhost ? &ghost : nullptr,
                   xray_ && screen_ == Screen::Play, fonts_);
        EndMode2D();

        BeginMode2D(camera_);
        if (screen_ == Screen::Title) drawTitle();
        else drawPlay();
        EndMode2D();
        EndDrawing();
    }

    bool ghostNow(Pose& out) const {
        const auto& g = save_.records[size_t(level_)].ghost;
        const size_t i = size_t(runTicks_ / Record::kTicksPerSample);
        if (newBest_ || i >= g.size()) return false;
        out = g[i];
        return true;
    }

    void drawTitle() {
        DrawRectangleRec({0, 0, 470, kPageH}, ink::night);
        DrawRectangleRec({470, kHudTop, kPageW, 80}, ink::night);
        text(fonts_.bold, "Night Freight", 40, 26, 88, ink::text);
        text(fonts_.medium, "Draw the line. The robot drives it.", 43, 112, 28, ink::muted);

        for (size_t i = 0; i < levels().size(); ++i) {
            const Level& l = levels()[i];
            const Rectangle row{40, 170 + float(i) * 72, 390, 62};
            const float best = save_.records[i].time;
            const bool hot = over(row);
            DrawRectangleRounded(row, 0.16f, 6, hot ? ink::steel : ink::nightSoft);
            text(fonts_.bold, TextFormat("%d", int(i) + 1), row.x + 28, row.y + 13, 38, hot ? ink::text : ink::muted, Align::Centre);
            text(fonts_.bold, l.name, row.x + 58, row.y + 8, 28, ink::text);
            text(fonts_.medium, TextFormat("Gold %.0f s, silver %.0f s", l.gold, l.silver), row.x + 58, row.y + 34, 20, ink::muted);
            if (best > 0) text(fonts_.bold, TextFormat("%.1f", best), row.x + 336, row.y + 17, 30, ink::text, Align::Right);
            DrawCircleV({row.x + 362, row.y + 31}, 11, medal(l, best));
            if (hot && pressed_) {
                pressed_ = false;
                audio_.click();
                play(int(i));
                return;
            }
        }
        text(fonts_.medium, "Collect every crate, stay out of sight, reach the dock.", 40, 620, 23, ink::text);
        text(fonts_.medium, "Draw with the mouse or a finger.  Space: drop a pallet", 40, 648, 21, ink::muted);
        text(fonts_.medium, "R: retry   T: X-ray   M: mute   Esc: menu", 40, 674, 21, ink::muted);
    }

    void drawPlay() {
        const World& w = *world_;
        const Robot& r = w.robot();
        DrawRectangleRec({0, kHudTop, kPageW, 80}, ink::night);

        clockText(fonts_.bold, w.clock(), 22, 648, 62, ink::text);
        const Level& l = w.level();
        const bool goldAlive = w.clock() <= l.gold;
        const float target = goldAlive ? l.gold : l.silver;
        text(fonts_.bold, l.name, 158, 652, 27, ink::text);
        if (w.clock() <= l.silver) {
            DrawCircleV({166, 694}, 7, goldAlive ? ink::gold : ink::silver);
            text(fonts_.medium, TextFormat("%.0f s", target), 180, 683, 22, ink::muted);
        } else {
            text(fonts_.medium, "Bronze pace", 158, 683, 22, ink::muted);
        }

        text(fonts_.medium, "Crates", 330, 650, 20, ink::muted);
        for (size_t i = 0; i < w.crates().size(); ++i) {
            const bool have = int(i) < int(w.crates().size()) - w.cratesLeft();
            const Rectangle b{330 + float(i) * 29, 676, 23, 23};
            DrawRectangleRec(b, have ? ink::cardPale : ink::nightSoft);
            if (have) DrawRectangleRec({b.x + 9, b.y, 5, 23}, ink::slow);
        }

        if (xray_) {
            int repairs = 0, last = 0;
            for (const Sentry& s : w.sentries()) { repairs += s.repairs(); last = std::max(last, s.lastExpansions()); }
            text(fonts_.medium, TextFormat("Speed %.1f m/s   turn %.1f rad/s   off line %.0f cm", r.speed(), r.yawRate(), r.trackingError() * 100), 500, 653, 21, ink::text);
            text(fonts_.medium, TextFormat("Sentry map repairs %d   last search %d cells", repairs, last), 500, 682, 21, ink::muted);
        } else {
            text(fonts_.medium, r.obstructed() ? "Waiting, route blocked" : "Speed", 500, 650, 20, r.obstructed() ? ink::gold : ink::muted);
            const float full = 290, k = std::clamp(r.speed() / r.limits().maxSpeed, 0.f, 1.f);
            DrawRectangleRounded({500, 680, full, 15}, 1, 6, ink::nightSoft);
            if (k > 0.04f) DrawRectangleRounded({500, 680, full * k, 15}, 1, 6, k < 0.5f ? mix(ink::slow, ink::gold, k * 2) : mix(ink::gold, WHITE, k * 2 - 1));
        }

        const bool running = w.phase() == World::Phase::Running;
        if (button({856, 656, 122, 48}, TextFormat("Pallet  %d", w.palletsLeft())) && running) world_->apply(PalletCommand{});
        if (button({988, 656, 84, 48}, "Retry")) { startLevel(level_); return; }
        if (button({1082, 656, 86, 48}, "X-ray", false, xray_)) xray_ = !xray_;
        if (button({1178, 656, 82, 48}, "Menu")) { showTitle(); return; }

        if (running && !w.started()) {
            const float width = textWidth(fonts_.medium, l.hint, 27) + 48;
            DrawRectangleRounded({kPageW / 2 - width / 2, 578, width, 48}, 0.5f, 8, ink::night);
            text(fonts_.medium, l.hint, kPageW / 2, 588, 27, ink::text, Align::Centre);
        }
        if (!running && overFor_ > 0.45f) drawResult();
    }

    void drawResult() {
        const World& w = *world_;
        const bool won = w.phase() == World::Phase::Cleared;
        DrawRectangleRec({0, 0, kPageW, kHudTop}, Fade(ink::night, 0.45f));
        const Rectangle card{400, 170, 480, 300};
        DrawRectangleRounded(card, 0.07f, 8, ink::night);
        const float x = card.x + 40;
        if (!won) {
            text(fonts_.bold, "Caught", x, card.y + 30, 72, ink::alarm);
            const int left = w.cratesLeft();
            text(fonts_.medium, left == 0 ? "All crates loaded, and so close to the dock."
                                          : TextFormat("%d of %d crates still on the floor.", left, int(w.crates().size())),
                 x, card.y + 112, 27, ink::text);
            text(fonts_.medium, "Break line of sight, or drop a pallet behind you.", x, card.y + 146, 24, ink::muted);
            if (button({x, card.y + 212, 190, 54}, "Try again", true)) { startLevel(level_); return; }
            if (button({x + 206, card.y + 212, 120, 54}, "Menu")) showTitle();
            return;
        }
        const Level& l = w.level();
        text(fonts_.bold, TextFormat("%.1f s", w.clock()), x, card.y + 26, 84, ink::text);
        DrawCircleV({card.x + card.width - 78, card.y + 70}, 36, medal(l, w.clock()));
        DrawCircleV({card.x + card.width - 78, card.y + 70}, 27, Fade(ink::night, 0.18f));
        const char* line = previousBest_ <= 0 ? "Delivered. Your ghost is saved to race against."
                           : newBest_ ? TextFormat("New best, %.1f s faster.", previousBest_ - w.clock())
                                      : TextFormat("Your best is still %.1f s.", previousBest_);
        text(fonts_.medium, line, x, card.y + 116, 27, ink::text);
        text(fonts_.medium, TextFormat("Top speed %.1f m/s    Spotted %d", w.topSpeed(), w.timesSpotted()), x, card.y + 150, 24, ink::muted);
        const bool last = level_ + 1 == int(levels().size());
        if (button({x, card.y + 212, 190, 54}, last ? "Finish" : "Next level", true)) { advance(); return; }
        if (button({x + 206, card.y + 212, 160, 54}, "Beat this time")) startLevel(level_);
    }

    Fonts fonts_{};
    Audio audio_;
    View view_;
    Save save_;
    std::unique_ptr<World> world_;
    Camera2D camera_{{0, 0}, {0, 0}, 0, 1};
    float floorScale_ = 0;

    Screen screen_ = Screen::Title;
    int level_ = 0;
    Vector2 pointer_{};
    bool pressed_ = false, down_ = false;

    Sketch sketch_;
    bool drawing_ = false, fresh_ = false;
    int rejoins_ = 0;
    float accumulator_ = 0, pace_ = 1, overFor_ = 0, demoWait_ = 0;

    std::vector<Pose> run_;
    int runTicks_ = 0;
    float previousBest_ = 0;
    bool newBest_ = false, xray_ = false;
};

}  // namespace
}  // namespace nf

int main() {
    SetTraceLogLevel(LOG_WARNING);
#ifdef __EMSCRIPTEN__
    SetConfigFlags(FLAG_MSAA_4X_HINT);
#else
    SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_VSYNC_HINT | FLAG_WINDOW_RESIZABLE);
#endif
    InitWindow(1280, 720, "Night Freight");
    SetExitKey(KEY_NULL);  // Esc goes back to the menu
#ifdef __EMSCRIPTEN__
    static nf::Game game;
    emscripten_set_main_loop([] { game.frame(); }, 0, true);
#else
    {
        nf::Game game;
        while (!WindowShouldClose()) game.frame();
    }
    CloseWindow();
#endif
}
