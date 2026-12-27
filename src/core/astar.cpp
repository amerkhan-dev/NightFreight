#include "astar.hpp"

#include <queue>

namespace nf {

SearchResult astar(const Grid& grid, Cell start, Cell goal) {
    SearchResult out;
    if (grid.solid(start) || grid.solid(goal)) return out;

    struct Node {
        int f, g, id;
        // Equal f: prefer the deeper node, which avoids flooding open floor.
        bool operator<(const Node& o) const { return f != o.f ? f > o.f : g < o.g; }
    };
    std::priority_queue<Node> open;
    std::vector<int> g(grid.size(), kInf), parent(grid.size(), -1);
    const int s = grid.index(start), t = grid.index(goal);
    g[s] = 0;
    open.push({octile(start, goal), 0, s});

    while (!open.empty()) {
        Node n = open.top();
        open.pop();
        if (n.g != g[n.id]) continue;
        ++out.expanded;
        if (n.id == t) break;
        Cell c = grid.cell(n.id);
        for (Cell d : kNeighbours) {
            Cell m{c.x + d.x, c.y + d.y};
            int step = stepCost(grid, c, m);
            if (step >= kInf) continue;
            int id = grid.index(m);
            if (n.g + step >= g[id]) continue;
            g[id] = n.g + step;
            parent[id] = n.id;
            open.push({g[id] + octile(m, goal), g[id], id});
        }
    }
    if (g[t] >= kInf) return out;
    out.cost = g[t];
    for (int i = t; i != -1; i = parent[i]) out.path.push_back(grid.cell(i));
    std::reverse(out.path.begin(), out.path.end());
    return out;
}

}  // namespace nf
