#include "style.hpp"

#include <cstring>

#include "fonts.hpp"

namespace nf {

void Fonts::load() {
    auto get = [](const unsigned char* data, int size) {
        Font f = LoadFontFromMemory(".ttf", data, size, 72, nullptr, 0);
        GenTextureMipmaps(&f.texture);
        SetTextureFilter(f.texture, TEXTURE_FILTER_TRILINEAR);
        return f;
    };
    medium = get(kMediumFont, sizeof kMediumFont);
    bold = get(kBoldFont, sizeof kBoldFont);
}

void Fonts::unload() {
    UnloadFont(medium);
    UnloadFont(bold);
}

float textWidth(const Font& f, const char* s, float size) { return MeasureTextEx(f, s, size, 0).x; }

void text(const Font& f, const char* s, float x, float y, float size, Color c, Align a) {
    if (a != Align::Left) x -= textWidth(f, s, size) * (a == Align::Centre ? 0.5f : 1.f);
    DrawTextEx(f, s, {x, y}, size, 0, c);
}

void clockText(const Font& f, float seconds, float x, float y, float size, Color c) {
    const char* s = TextFormat("%.1f", seconds);
    const float pitch = size * 0.44f;
    for (; *s; ++s) {
        const char one[2] = {*s, 0};
        const float w = *s == '.' ? pitch * 0.55f : pitch;
        text(f, one, x + w / 2, y, size, c, Align::Centre);
        x += w;
    }
}

}  // namespace nf
