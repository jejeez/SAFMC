// Clearance from obstacles, shortest paths, straight-line checks. As scripts/core/path_search.py.
#pragma once

#include <utility>
#include <vector>

#include "map_env/grid.h"

namespace exploration {

using map_env::Grid;
using map_env::Mask;

// Cells whose centre is closer than `radius` to the centre of a set cell.
Mask near(const Grid& grid, const Mask& mask, double radius);
// near() for one cell, without computing the whole grid.
bool isNear(const Grid& grid, const Mask& mask, int cell, double radius);

struct Paths {
  std::vector<double> distance;   // m, infinity if unreachable
  std::vector<int> parent;        // -1 at the start and where unreachable
};

// 8-connected shortest paths from (start_x, start_y). Steps into `costly` cells count `factor`
// times when choosing the route; the distance returned is still the route's real length.
// A diagonal step needs both neighbouring cells free. Ties are broken by cell index.
Paths dijkstra(const Grid& grid, const Mask& traversable, int start_x, int start_y,
               const Mask& costly, double factor);

// Cells from the start to `cell`.
std::vector<int> backtrace(const std::vector<int>& parent, int cell);

// True if every cell the straight line crosses, after the first, is ok.
bool lineClear(const Grid& grid, const Mask& ok, double x0, double y0, double x1, double y1);

}  // namespace exploration
