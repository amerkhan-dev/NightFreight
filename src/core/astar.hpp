#pragma once
#include <vector>

#include "grid.hpp"

namespace nf {

struct SearchResult {
    std::vector<Cell> path;  // start to goal inclusive, empty if unreachable
    int cost = kInf;
    int expanded = 0;
};

SearchResult astar(const Grid& grid, Cell start, Cell goal);

}  // namespace nf
