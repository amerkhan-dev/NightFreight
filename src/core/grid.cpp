#include "grid.hpp"

namespace nf {

bool Grid::circleFree(Vec2 p, float r) const {
    for (int y = int(std::floor(p.y - r)); y <= int(std::floor(p.y + r)); ++y)
        for (int x = int(std::floor(p.x - r)); x <= int(std::floor(p.x + r)); ++x) {
            if (!solid({x, y})) continue;
            Vec2 nearest{std::clamp(p.x, float(x), x + 1.f), std::clamp(p.y, float(y), y + 1.f)};
            if (distance(nearest, p) < r) return false;
        }
    return true;
}

bool Grid::sweepFree(Vec2 a, Vec2 b, float r) const {
    int steps = std::max(1, int(std::ceil(distance(a, b) / 0.08f)));
    for (int i = 0; i <= steps; ++i)
        if (!circleFree(lerp(a, b, float(i) / steps), r)) return false;
    return true;
}

Vec2 Grid::resolveCircle(Vec2& p, float r) const {
    const Vec2 before = p;
    // Two passes settle inside corners, where fixing one wall can push into the other.
    for (int pass = 0; pass < 2; ++pass)
        for (int y = int(std::floor(p.y - r)); y <= int(std::floor(p.y + r)); ++y)
            for (int x = int(std::floor(p.x - r)); x <= int(std::floor(p.x + r)); ++x) {
                if (!solid({x, y})) continue;
                Vec2 nearest{std::clamp(p.x, float(x), x + 1.f), std::clamp(p.y, float(y), y + 1.f)};
                Vec2 away = p - nearest;
                float d = length(away);
                if (d >= r) continue;
                if (d > 1e-5f) {
                    p += away * ((r - d) / d);
                } else {
                    // Centre is inside the cell: leave by the closest open side.
                    float best = 1e9f;
                    Vec2 exit = p;
                    auto consider = [&](Cell n, Vec2 q) {
                        if (!solid(n) && distance(p, q) < best) { best = distance(p, q); exit = q; }
                    };
                    consider({x - 1, y}, {x - r, p.y});
                    consider({x + 1, y}, {x + 1 + r, p.y});
                    consider({x, y - 1}, {p.x, y - r});
                    consider({x, y + 1}, {p.x, y + 1 + r});
                    p = exit;
                }
            }
    return p - before;
}

// Amanatides & Woo voxel traversal.
float Grid::raycast(Vec2 o, Vec2 d, float maxDist) const {
    Cell c = cellAt(o);
    if (solid(c)) return 0;
    const int sx = d.x > 0 ? 1 : -1, sy = d.y > 0 ? 1 : -1;
    const float dx = d.x != 0 ? std::abs(1 / d.x) : 1e9f;
    const float dy = d.y != 0 ? std::abs(1 / d.y) : 1e9f;
    float tx = d.x != 0 ? (d.x > 0 ? c.x + 1 - o.x : o.x - c.x) * dx : 1e9f;
    float ty = d.y != 0 ? (d.y > 0 ? c.y + 1 - o.y : o.y - c.y) * dy : 1e9f;
    for (;;) {
        float t;
        if (tx < ty) { t = tx; tx += dx; c.x += sx; }
        else         { t = ty; ty += dy; c.y += sy; }
        if (t >= maxDist) return maxDist;
        if (solid(c)) return t;
    }
}

bool Grid::lineOfSight(Vec2 a, Vec2 b) const {
    float d = distance(a, b);
    return d < 1e-4f || raycast(a, (b - a) * (1 / d), d) >= d;
}

}  // namespace nf
