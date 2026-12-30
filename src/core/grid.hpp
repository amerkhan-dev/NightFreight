#pragma once
#include <cstdint>
#include <vector>

#include "vec2.hpp"

namespace nf {

struct Cell {
    int x = 0, y = 0;
    bool operator==(const Cell& o) const { return x == o.x && y == o.y; }
    bool operator!=(const Cell& o) const { return !(*this == o); }
};

inline Cell cellAt(Vec2 p) { return {int(std::floor(p.x)), int(std::floor(p.y))}; }
inline Vec2 centre(Cell c) { return {c.x + 0.5f, c.y + 0.5f}; }

class Grid {
public:
    Grid() = default;
    Grid(int w, int h) : w_(w), h_(h), solid_(size_t(w) * h, 0) {}

    int width() const { return w_; }
    int height() const { return h_; }
    int size() const { return w_ * h_; }
    int index(Cell c) const { return c.y * w_ + c.x; }
    Cell cell(int i) const { return {i % w_, i / w_}; }
    bool inside(Cell c) const { return c.x >= 0 && c.y >= 0 && c.x < w_ && c.y < h_; }

    // Everything outside the map counts as solid, so callers never bounds-check.
    bool solid(Cell c) const { return !inside(c) || solid_[index(c)]; }
    void setSolid(Cell c, bool s) { solid_[index(c)] = s; }

    bool circleFree(Vec2 p, float r) const;
    bool sweepFree(Vec2 a, Vec2 b, float r) const;

    // Moves a circle out of any solid cells it overlaps. Returns the push applied.
    Vec2 resolveCircle(Vec2& p, float r) const;

    // Distance to the first solid cell along `dir` (unit length), capped at maxDist.
    float raycast(Vec2 origin, Vec2 dir, float maxDist) const;
    bool lineOfSight(Vec2 a, Vec2 b) const;

private:
    int w_ = 0, h_ = 0;
    std::vector<uint8_t> solid_;
};

// 8-connected moves. Integer costs keep the planners exact, so tests can
// compare two algorithms with == instead of an epsilon.
constexpr int kStraight = 10;
constexpr int kDiagonal = 14;
constexpr int kInf = 1 << 29;

inline int octile(Cell a, Cell b) {
    int dx = std::abs(a.x - b.x), dy = std::abs(a.y - b.y);
    return kDiagonal * std::min(dx, dy) + kStraight * std::abs(dx - dy);
}

// Cost of stepping between adjacent cells. Diagonals need both shared
// neighbours open: a robot with a radius can't slip between touching corners.
inline int stepCost(const Grid& g, Cell a, Cell b) {
    if (g.solid(a) || g.solid(b)) return kInf;
    if (a.x == b.x || a.y == b.y) return kStraight;
    if (g.solid({a.x, b.y}) || g.solid({b.x, a.y})) return kInf;
    return kDiagonal;
}

constexpr Cell kNeighbours[8] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};

}  // namespace nf
