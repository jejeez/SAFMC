// The map: occupied (from LiDAR), seen (LiDAR has checked it), explored (camera has covered it).
// Same as scripts/core/coverage_map.py; the beam rule is in plan.md section 4.
#pragma once

#include <limits>
#include <vector>

#include "map_env/grid.h"

namespace map_env {

enum TriState : uint8_t { UNEXPLORED = 0, EXPLORED = 1, OCCUPIED = 2 };

struct Point {
  double x, y, z;
};

struct LidarMapParams {
  double z_min = 0.0;
  double z_max = 0.0;
  double update_range = 0.0;
  int free_after_windows = 3;
  double clear_margin = 0.0;
  double clear_height_tolerance = std::numeric_limits<double>::infinity();
};

class CoverageMap {
 public:
  CoverageMap(const Grid& grid, const LidarMapParams& params);

  // Collect one cloud: points and the LiDAR position, both in the map frame.
  void addCloud(const std::vector<Point>& points, const Point& lidar_origin);
  // Apply what was collected since the last call. A hit always beats a pass-through.
  void applyWindow();
  // cells: flat indices the camera covers right now.
  void markExplored(const std::vector<int>& cells);
  // Tri-state view. Occupied wins over explored; explored is never forgotten underneath.
  std::vector<uint8_t> state() const;

  const Grid& grid() const { return grid_; }
  const Mask& occupied() const { return occupied_; }
  const Mask& seen() const { return seen_; }
  const Mask& explored() const { return explored_; }

 private:
  void newWindow();

  Grid grid_;
  LidarMapParams p_;
  Mask occupied_, seen_, explored_;
  std::vector<int> pass_count_;
  std::vector<double> hit_lo_, hit_hi_;            // heights each cell has been hit at
  // Collected for the current window.
  Mask hit_, touched_, passed_;
  std::vector<double> window_lo_, window_hi_;
};

}  // namespace map_env
