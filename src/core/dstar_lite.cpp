#include "dstar_lite.hpp"

namespace nf {

DStarLite::Key DStarLite::keyOf(int id) const {
    int m = std::min(g_[id], rhs_[id]);
    if (m >= kInf) return {kInf, kInf};
    return {m + octile(startCell_, grid_->cell(id)) + km_, m};
}

int DStarLite::bestThroughNeighbours(int id) const {
    Cell c = grid_->cell(id);
    int best = kInf;
    for (Cell d : kNeighbours) {
        Cell n{c.x + d.x, c.y + d.y};
        int step = stepCost(*grid_, c, n);
        if (step < kInf) best = std::min(best, step + g_[grid_->index(n)]);
    }
    return std::min(best, kInf);
}

void DStarLite::refresh(int id) {
    if (g_[id] == rhs_[id]) {
        queued_[id] = kNotQueued;
        return;
    }
    Key k = keyOf(id);
    if (queued_[id] == k) return;
    queued_[id] = k;
    heap_.push({k, id});
}

void DStarLite::reset(Cell start, Cell goal) {
    startCell_ = start;
    goalCell_ = goal;
    start_ = grid_->index(start);
    goal_ = grid_->index(goal);
    km_ = 0;
    g_.assign(grid_->size(), kInf);
    rhs_.assign(grid_->size(), kInf);
    queued_.assign(grid_->size(), kNotQueued);
    heap_ = {};
    rhs_[goal_] = 0;
    refresh(goal_);
}

void DStarLite::moveStart(Cell start) {
    // Keys already queued were computed for the old start. Raising km_ by the
    // distance moved keeps them valid lower bounds. The paper does this only
    // when the map changes, which is enough for an agent that never leaves its
    // path. Guards get pushed, so it has to happen on every move.
    km_ += octile(startCell_, start);
    startCell_ = start;
    start_ = grid_->index(start);
}

void DStarLite::cellChanged(Cell c) {
    if (g_.empty()) return;
    // Toggling a cell also opens or closes the diagonals that squeeze past it,
    // and both ends of each of those lie among its eight neighbours.
    for (int dy = -1; dy <= 1; ++dy)
        for (int dx = -1; dx <= 1; ++dx) {
            Cell n{c.x + dx, c.y + dy};
            if (!grid_->inside(n)) continue;
            int id = grid_->index(n);
            if (id != goal_) rhs_[id] = bestThroughNeighbours(id);
            refresh(id);
        }
}

int DStarLite::replan() {
    int expanded = 0;
    while (!heap_.empty()) {
        Entry top = heap_.top();
        if (queued_[top.id] != top.key) { heap_.pop(); continue; }
        if (!(top.key < keyOf(start_)) && g_[start_] == rhs_[start_]) break;
        if (top.key.first >= kInf) break;
        heap_.pop();

        const int u = top.id;
        Key fresh = keyOf(u);
        if (top.key < fresh) {
            queued_[u] = fresh;
            heap_.push({fresh, u});
            continue;
        }
        ++expanded;
        queued_[u] = kNotQueued;
        const Cell c = grid_->cell(u);

        if (g_[u] > rhs_[u]) {
            g_[u] = rhs_[u];
            for (Cell d : kNeighbours) {
                Cell n{c.x + d.x, c.y + d.y};
                int step = stepCost(*grid_, c, n);
                if (step >= kInf) continue;
                int id = grid_->index(n);
                if (id != goal_) rhs_[id] = std::min(rhs_[id], step + g_[u]);
                refresh(id);
            }
        } else {
            const int old = g_[u];
            g_[u] = kInf;
            for (Cell d : kNeighbours) {
                Cell n{c.x + d.x, c.y + d.y};
                int step = stepCost(*grid_, c, n);
                if (step >= kInf) continue;
                int id = grid_->index(n);
                // Only cells that were routed through u need a full recompute.
                if (id != goal_ && rhs_[id] == step + old) rhs_[id] = bestThroughNeighbours(id);
                refresh(id);
            }
            refresh(u);
        }
    }
    return expanded;
}

Cell DStarLite::next(Cell c) const {
    if (g_.empty() || c == goalCell_) return c;
    Cell best = c;
    int bestCost = kInf;
    for (Cell d : kNeighbours) {
        Cell n{c.x + d.x, c.y + d.y};
        int step = stepCost(*grid_, c, n);
        if (step >= kInf) continue;
        int total = step + g_[grid_->index(n)];
        if (total < bestCost) { bestCost = total; best = n; }
    }
    return best;
}

std::vector<Cell> DStarLite::path() const {
    std::vector<Cell> out;
    if (!reachable()) return out;
    out.push_back(startCell_);
    while (out.back() != goalCell_ && int(out.size()) <= grid_->size()) {
        Cell n = next(out.back());
        if (n == out.back()) return {};
        out.push_back(n);
    }
    return out;
}

}  // namespace nf
