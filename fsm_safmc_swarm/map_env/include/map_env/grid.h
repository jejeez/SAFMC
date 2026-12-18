// The 2D grid and exact ray traversal. Same as scripts/core/grid.py.
// Layers are flat arrays of width*height cells, row-major (x fastest), like nav_msgs/OccupancyGrid.
#pragma once

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <vector>

namespace map_env {

using Mask = std::vector<uint8_t>;   // 0 or 1 per cell

struct Grid {
  int width = 0;
  int height = 0;
  double resolution = 0.1;
  double origin_x = 0.0;
  double origin_y = 0.0;

  static Grid fromSize(double size_x, double size_y, double resolution, double origin_x,
                       double origin_y) {
    return {static_cast<int>(std::nearbyint(size_x / resolution)),
            static_cast<int>(std::nearbyint(size_y / resolution)), resolution, origin_x, origin_y};
  }

  int size() const { return width * height; }
  int cellX(double x) const { return static_cast<int>(std::floor((x - origin_x) / resolution)); }
  int cellY(double y) const { return static_cast<int>(std::floor((y - origin_y) / resolution)); }
  bool inside(int ix, int iy) const { return ix >= 0 && ix < width && iy >= 0 && iy < height; }
  int index(int ix, int iy) const { return iy * width + ix; }
  double centerX(int ix) const { return origin_x + (ix + 0.5) * resolution; }
  double centerY(int iy) const { return origin_y + (iy + 0.5) * resolution; }
};

// Calls f(ix, iy, is_last) for every cell the segment crosses, start and end cells included
// (Amanatides-Woo). Successive cells share an edge. Cells may lie outside the grid.
// f returns false to stop early.
template <class F>
void traverse(const Grid& grid, double x0, double y0, double x1, double y1, F&& f) {
  const double u0 = (x0 - grid.origin_x) / grid.resolution;
  const double v0 = (y0 - grid.origin_y) / grid.resolution;
  const double u1 = (x1 - grid.origin_x) / grid.resolution;
  const double v1 = (y1 - grid.origin_y) / grid.resolution;
  int cx = static_cast<int>(std::floor(u0));
  int cy = static_cast<int>(std::floor(v0));
  const int ex = static_cast<int>(std::floor(u1));
  const int ey = static_cast<int>(std::floor(v1));
  int rem_x = std::abs(ex - cx);
  int rem_y = std::abs(ey - cy);
  const int steps = rem_x + rem_y;
  const int sx = (ex > cx) - (ex < cx);
  const int sy = (ey > cy) - (ey < cy);
  const double du = u1 - u0;
  const double dv = v1 - v0;
  const double inf = std::numeric_limits<double>::infinity();
  const double t_dx = du != 0 ? 1.0 / std::abs(du) : inf;
  const double t_dy = dv != 0 ? 1.0 / std::abs(dv) : inf;
  double t_x = du > 0 ? (cx + 1 - u0) * t_dx : (u0 - cx) * t_dx;
  double t_y = dv > 0 ? (cy + 1 - v0) * t_dy : (v0 - cy) * t_dy;

  if (!f(cx, cy, steps == 0)) return;
  for (int k = 1; k <= steps; ++k) {
    if (rem_x > 0 && (rem_y == 0 || t_x <= t_y + 1e-9)) {   // exact corners: x first
      cx += sx;
      t_x += t_dx;
      --rem_x;
    } else {
      cy += sy;
      t_y += t_dy;
      --rem_y;
    }
    if (!f(cx, cy, k == steps)) return;
  }
}

}  // namespace map_env
