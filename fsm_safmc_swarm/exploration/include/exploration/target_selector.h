// Choose where to look from next: a spot and a heading. As scripts/core/target_selector.py
// (the chosen "discount" rule only; the other rules were for comparison in the simulator).
#pragma once

#include <optional>
#include <vector>

#include "exploration/params.h"
#include "exploration/path_search.h"
#include "map_env/camera_footprint.h"

namespace exploration {

struct Target {
  int cell = 0;             // flat index of the spot
  double x = 0, y = 0, yaw = 0;
  int gain = 0;             // unexplored cells the camera would cover from there
  double distance = 0;      // path length, m
  double score = 0;
  std::vector<int> cells;   // the cells behind `gain`
};

struct Fields {
  Mask traversable, goal_ok;
  Paths paths;
};

struct Choice {
  std::optional<Target> best;      // empty: nothing to look at anywhere
  std::optional<Target> current;   // the current target re-evaluated, if still valid
  Fields fields;
};

bool betterEnough(double best, double current, double hysteresis);
// For each cell, the number of set cells in the square of half-width r around it.
std::vector<int> countAround(const Grid& grid, const Mask& mask, int r);

class TargetSelector {
 public:
  TargetSelector(const Grid& grid, const map_env::Footprint& camera, const Params& params);

  // Where the drone at (x, y) can go.
  Fields fields(const Mask& occupied, const Mask& seen, double x, double y) const;

  // current = flat index of the spot being driven to, or -1.
  Choice choose(const Mask& occupied, const Mask& seen, const Mask& explored, double x, double y,
                const Mask& blacklist, int current = -1) const;

  const map_env::ViewTemplates& templates() const { return templates_; }

 private:
  Grid grid_;
  Params p_;
  map_env::ViewTemplates templates_;
};

}  // namespace exploration
