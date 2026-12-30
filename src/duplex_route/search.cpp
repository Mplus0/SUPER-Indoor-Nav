// Full-map six-neighbour A* for the live node. Indices are flattened ZYX.
// The distance field has a blocked boundary so every expanded node has six neighbours.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <queue>
#include <tuple>
#include <vector>

extern "C" bool duplex_search(const float *clearance, int nx, int ny, int nz,
                              int start, int goal, uint8_t *parent) {
    const int plane = nx * ny;
    const int delta[] = {1, -1, nx, -nx, plane, -plane};
    using Item = std::tuple<int,int,int>;
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> queue;
    std::vector<int> best(plane*nz, std::numeric_limits<int>::max());
    best[start] = 0;
    queue.emplace(0,0,start);
    while (!queue.empty()) {
        auto [priority, neg, i] = queue.top();
        queue.pop();
        if (best[i] != -neg) continue;
        if (i == goal) return true;
        best[i] = -1;
        for (int dir=0; dir<6; ++dir) {
            const int j = i + delta[dir];
            if (clearance[j] <= .300001f || best[j] == -1) continue;
            // Costs in hundredths of a cell, as in planner.search.
            const int cost = -neg + 100 + (dir>=4 ? 35 : 0)
                + std::lround(std::max(0.f,.7f-clearance[j])*400);
            if (cost >= best[j]) continue;
            best[j] = cost;
            parent[j] = dir;
            const int h = std::abs(j%nx-goal%nx) + std::abs(j/nx%ny-goal/nx%ny)
                        + std::abs(j/plane-goal/plane);
            queue.emplace(cost+125*h, -cost, j);
        }
    }
    return false;
}
