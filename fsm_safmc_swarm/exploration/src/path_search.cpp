#include "exploration/path_search.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>

namespace exploration {

Mask near(const Grid& grid, const Mask& mask, double radius) {
  const int r = static_cast<int>(std::ceil(radius / grid.resolution));
  std::vector<std::pair<int, int>> disk;
  for (int dy = -r; dy <= r; ++dy) {
    for (int dx = -r; dx <= r; ++dx) {
      if ((dx || dy) && std::hypot(dx, dy) * grid.resolution < radius) disk.emplace_back(dx, dy);
    }
  }
  Mask out = mask;
  for (int iy = 0; iy < grid.height; ++iy) {
    for (int ix = 0; ix < grid.width; ++ix) {
      if (!mask[grid.index(ix, iy)]) continue;
      for (const auto& [dx, dy] : disk) {
        if (grid.inside(ix + dx, iy + dy)) out[grid.index(ix + dx, iy + dy)] = 1;
      }
    }
  }
  return out;
}

bool isNear(const Grid& grid, const Mask& mask, int cell, double radius) {
  const int iy = cell / grid.width, ix = cell % grid.width;
  const int r = static_cast<int>(std::ceil(radius / grid.resolution));
  for (int y = std::max(iy - r, 0); y <= std::min(iy + r, grid.height - 1); ++y) {
    for (int x = std::max(ix - r, 0); x <= std::min(ix + r, grid.width - 1); ++x) {
      if (mask[grid.index(x, y)] && std::hypot(x - ix, y - iy) * grid.resolution < radius) {
        return true;
      }
    }
  }
  return false;
}

Paths dijkstra(const Grid& grid, const Mask& traversable, int start_x, int start_y,
               const Mask& costly, double factor) {
  const double inf = std::numeric_limits<double>::infinity();
  const int stride = grid.width + 2;        // one cell of border all round
  const int size = stride * (grid.height + 2);
  Mask free(size, 0);
  std::vector<double> weight(size, 1.0), length(size, inf), dist(size, inf);
  std::vector<int> parent(size, -1);
  for (int iy = 0; iy < grid.height; ++iy) {
    for (int ix = 0; ix < grid.width; ++ix) {
      const int u = (iy + 1) * stride + ix + 1;
      free[u] = traversable[grid.index(ix, iy)];
      if (costly[grid.index(ix, iy)]) weight[u] = factor;
    }
  }
  const int s = (start_y + 1) * stride + start_x + 1;
  dist[s] = length[s] = 0.0;
  free[s] = 1;
  const double diag = std::sqrt(2.0);
  struct Step {
    int off;
    double cost;
    int a, b;       // neighbours a diagonal step needs free (0: none)
  };
  const Step steps[8] = {{-stride, 1.0, 0, 0},          {-1, 1.0, 0, 0},
                         {1, 1.0, 0, 0},                {stride, 1.0, 0, 0},
                         {-stride - 1, diag, -stride, -1}, {-stride + 1, diag, -stride, 1},
                         {stride - 1, diag, stride, -1},   {stride + 1, diag, stride, 1}};
  using Entry = std::pair<double, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> heap;
  heap.emplace(0.0, s);
  while (!heap.empty()) {
    const auto [d, u] = heap.top();
    heap.pop();
    if (d > dist[u]) continue;
    for (const Step& step : steps) {
      const int v = u + step.off;
      if (!free[v] || (step.a && !(free[u + step.a] && free[u + step.b]))) continue;
      const double nd = d + step.cost * weight[v];
      if (nd < dist[v]) {
        dist[v] = nd;
        length[v] = length[u] + step.cost;
        parent[v] = u;
        heap.emplace(nd, v);
      }
    }
  }
  Paths out{std::vector<double>(grid.size()), std::vector<int>(grid.size(), -1)};
  for (int iy = 0; iy < grid.height; ++iy) {
    for (int ix = 0; ix < grid.width; ++ix) {
      const int u = (iy + 1) * stride + ix + 1, cell = grid.index(ix, iy);
      out.distance[cell] = length[u] * grid.resolution;
      if (parent[u] >= 0) {
        out.parent[cell] = (parent[u] / stride - 1) * grid.width + parent[u] % stride - 1;
      }
    }
  }
  return out;
}

std::vector<int> backtrace(const std::vector<int>& parent, int cell) {
  std::vector<int> path{cell};
  while (parent[path.back()] >= 0) path.push_back(parent[path.back()]);
  std::reverse(path.begin(), path.end());
  return path;
}

bool lineClear(const Grid& grid, const Mask& ok, double x0, double y0, double x1, double y1) {
  bool clear = true, first = true;
  map_env::traverse(grid, x0, y0, x1, y1, [&](int ix, int iy, bool) {
    if (first) {
      first = false;
      return true;
    }
    clear = grid.inside(ix, iy) && ok[grid.index(ix, iy)];
    return clear;
  });
  return clear;
}

}  // namespace exploration
