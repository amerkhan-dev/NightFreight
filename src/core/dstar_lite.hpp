#pragma once
#include <queue>
#include <utility>
#include <vector>

#include "grid.hpp"

namespace nf {

// D* Lite (Koenig & Likhachev, 2002), optimised variant.
//
// Searches backwards from the goal, so when a door shuts or a pallet lands the
// planner repairs the affected part of its cost field instead of starting over.
class DStarLite {
public:
    explicit DStarLite(const Grid* grid) : grid_(grid) {}

    // Starts a new search. A changed goal invalidates the whole cost field.
    void reset(Cell start, Cell goal);

    // The agent moved. Keeps the search state.
    void moveStart(Cell start);

    // Call after the grid has been edited at `c`.
    void cellChanged(Cell c);

    // Brings the start's cost up to date. Returns the number of expansions.
    int replan();

    int cost() const { return g_.empty() ? kInf : std::min(g_[start_], rhs_[start_]); }
    bool reachable() const { return cost() < kInf; }
    Cell goal() const { return goalCell_; }

    // Best neighbour to step to from `c`, or `c` itself if at the goal or stuck.
    Cell next(Cell c) const;
    std::vector<Cell> path() const;

    int costAt(Cell c) const { return g_.empty() ? kInf : g_[grid_->index(c)]; }

private:
    using Key = std::pair<int, int>;
    struct Entry {
        Key key;
        int id;
        bool operator<(const Entry& o) const { return key > o.key; }
    };

    Key keyOf(int id) const;
    int bestThroughNeighbours(int id) const;
    void refresh(int id);  // (re)queue or dequeue according to g vs rhs

    const Grid* grid_;
    int start_ = 0, goal_ = 0, km_ = 0;
    Cell startCell_, goalCell_, lastStart_;
    std::vector<int> g_, rhs_;

    // std::priority_queue can't remove or re-key, so stale entries stay in the
    // heap and are skipped when their key no longer matches queued_.
    std::priority_queue<Entry> heap_;
    std::vector<Key> queued_;
    static constexpr Key kNotQueued{-1, -1};
};

}  // namespace nf
