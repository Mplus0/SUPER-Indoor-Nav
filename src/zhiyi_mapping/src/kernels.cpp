#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <queue>
#include <tuple>
#include <vector>

// Per-frame evidence for tentative obstacles. A hit wins the vote in its frame.
// Confirmed surfaces and occupied cells from a loaded v2 map are immutable.
// Return the number of usable rays so empty observations never advance time.
extern "C" int integrate(uint8_t* grid, const int* size, const double* eye,
                         const double* ends, int count, uint8_t* hits, uint8_t* passes) {
    int valid = 0;
    constexpr uint8_t occupied = 2, traversed = 3, hit = 4;
    std::vector<int> touched;
    const int stride[] = {1, size[0], size[0]*size[1]};
    for (int n=0; n<count; ++n, ends+=3) {
        int cell[3], last[3], step[3];
        double next[3], delta[3], dist2 = 0;
        for (int i=0; i<3; ++i) {
            const double d = ends[i]-eye[i];
            dist2 += d*d;
        }
        // MARSIM optionally marks no returns at twice its 16 m horizon.
        // Clip those rays to 15.9 m, never insert a synthetic obstacle.
        const bool miss = dist2>=310*310 && dist2<=330*330;
        if (dist2 < 4 || (!miss && dist2 > 160*160)) continue;
        const double scale = miss ? 159/std::sqrt(dist2) : 1.;
        for (int i=0; i<3; ++i) {
            double d = (ends[i]-eye[i])*scale;
            cell[i] = std::floor(eye[i]);
            last[i] = std::floor(miss ? eye[i]+d : ends[i]);
            step[i] = (d>0)-(d<0);
            delta[i] = d ? 1/std::abs(d) : std::numeric_limits<double>::infinity();
            next[i] = d ? (cell[i]+(d>0)-eye[i])/d : delta[i];
            if (cell[i]==last[i]) next[i]=std::numeric_limits<double>::infinity();
        }
        ++valid;
        int index = cell[0]+stride[1]*cell[1]+stride[2]*cell[2];
        while (true) {
            if (std::equal(cell, cell+3, last)) {
                if (!miss) {
                    if (grid[index] < traversed) touched.push_back(index);
                    grid[index] = hit;
                }
                else if (!grid[index]) grid[index] = 1;
                break;
            }
            if (!grid[index]) grid[index] = 1;
            // Don't clear on a no-return ray or a neighbouring surface return.
            if (grid[index] < traversed && hits[index] < 3 && !miss &&
                     (std::abs(cell[0]-last[0]) >= 3 || std::abs(cell[1]-last[1]) >= 3 ||
                      std::abs(cell[2]-last[2]) >= 3)) {
                touched.push_back(index);
                grid[index] = traversed;
            }
            double t = std::min({next[0],next[1],next[2]});
            bool outside = false;
            for (int i=0; i<3; ++i) {
                if (cell[i]!=last[i] && next[i]<=t+1e-12) {
                    cell[i] += step[i];
                    index += step[i]*stride[i];
                    outside |= cell[i]<0 || cell[i]>=size[i];
                    next[i] += delta[i];
                }
                if (cell[i]==last[i]) next[i]=std::numeric_limits<double>::infinity();
            }
            if (outside) break;
        }
    }
    for (int i : touched) {
        if (grid[i] == hit) {
            if (hits[i] < 3) ++hits[i];
        } else {
            if (passes[i] < 24) ++passes[i];
        }
        // Even a late outlier must be checked against prior observations.
        // Keep the hit count after clearing so repeated returns restore the wall.
        grid[i] = hits[i] && passes[i] < std::max(20, 12*hits[i]) ? occupied : 1;
    }
    return valid;
}

// Eight connected A*, octile lower bound, no diagonal corner cutting.
// Output is a reversed sequence of flat indices, cost in grid units.
extern "C" int search_grid(const uint8_t* free, int w, int h, int start, int goal,
                           int* path, double* cost) {
    if (!free[start] || !free[goal]) return 0;
    using Entry = std::tuple<double,double,int>;
    std::priority_queue<Entry,std::vector<Entry>,std::greater<Entry>> open;
    std::vector<double> g(w*h, std::numeric_limits<double>::infinity());
    std::vector<int> parent(w*h,-1);
    g[start]=0;
    open.emplace(0,0,start);
    while (!open.empty()) {
        auto [f,neg,u]=open.top();
        open.pop();
        if (-neg>g[u]) continue;
        if (u==goal) {
            *cost=g[u];
            int count=0;
            for (;u!=-1;u=parent[u]) path[count++]=u;
            return count;
        }
        for (int dy=-1;dy<=1;++dy) for (int dx=-1;dx<=1;++dx) {
            int x=u%w+dx, y=u/w+dy;
            if (x<0 || y<0 || x>=w || y>=h) continue;
            int v=y*w+x;
            if (!free[v] || !free[u+dx] || !free[u+dy*w]) continue;
            double candidate=g[u]+(dx && dy ? std::sqrt(2.) : 1.);
            if (candidate>=g[v]) continue;
            g[v]=candidate;
            parent[v]=u;
            int a=std::abs(x-goal%w), b=std::abs(y-goal/w);
            double estimate=std::max(a,b)+(std::sqrt(2.)-1)*std::min(a,b);
            open.emplace(candidate+estimate,-candidate,v);
        }
    }
    return 0;
}
