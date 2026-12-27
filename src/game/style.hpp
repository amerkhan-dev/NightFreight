#pragma once
#include "../core/vec2.hpp"
#include "raylib.h"

namespace nf {

// Everything is laid out on a 1280 x 720 page and scaled to the window.
constexpr float kPageW = 1280, kPageH = 720;
constexpr float kCell = 40;     // pixels per metre
constexpr float kHudTop = 640;

namespace ink {
constexpr Color floor{52, 116, 109, 255}, floorAlt{49, 111, 105, 255}, joint{41, 97, 92, 255};
constexpr Color paint{236, 230, 208, 255};
constexpr Color night{33, 25, 43, 255}, nightSoft{56, 44, 70, 255}, nightEdge{82, 66, 100, 255};
constexpr Color steel{47, 73, 128, 255}, steelDark{31, 49, 92, 255};
constexpr Color card{204, 154, 98, 255}, cardAlt{188, 137, 82, 255}, cardPale{219, 176, 124, 255}, tape{234, 206, 160, 255};
constexpr Color robot{255, 201, 51, 255}, robotDark{205, 146, 20, 255};
constexpr Color alarm{255, 74, 108, 255}, slow{255, 98, 56, 255};
constexpr Color text{244, 238, 222, 255}, muted{178, 164, 190, 255};
constexpr Color gold{255, 201, 51, 255}, silver{204, 212, 224, 255}, bronze{212, 137, 84, 255};
}  // namespace ink

inline Vector2 px(Vec2 p) { return {p.x * kCell, p.y * kCell}; }
inline Color mix(Color a, Color b, float t) {
    auto m = [t](unsigned char x, unsigned char y) { return (unsigned char)(x + (y - x) * t); };
    return {m(a.r, b.r), m(a.g, b.g), m(a.b, b.b), m(a.a, b.a)};
}

struct Fonts {
    Font medium, bold;
    void load();
    void unload();
};

enum class Align { Left, Centre, Right };
void text(const Font& f, const char* s, float x, float y, float size, Color c, Align a = Align::Left);
float textWidth(const Font& f, const char* s, float size);
// Digits on a fixed pitch, so a running clock doesn't wobble.
void clockText(const Font& f, float seconds, float x, float y, float size, Color c);

}  // namespace nf
