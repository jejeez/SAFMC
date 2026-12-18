#include "map_env/coverage_map.h"

#include <algorithm>
#include <cmath>

namespace map_env {

namespace {
const double INF = std::numeric_limits<double>::infinity();
}

CoverageMap::CoverageMap(const Grid& grid, const LidarMapParams& params)
    : grid_(grid),
      p_(params),
      occupied_(grid.size(), 0),
      seen_(grid.size(), 0),
      explored_(grid.size(), 0),
      pass_count_(grid.size(), 0),
      hit_lo_(grid.size(), INF),
      hit_hi_(grid.size(), -INF) {
  newWindow();
}

void CoverageMap::newWindow() {
  hit_.assign(grid_.size(), 0);
  window_lo_.assign(grid_.size(), INF);
  window_hi_.assign(grid_.size(), -INF);
  touched_.assign(grid_.size(), 0);   // any beam, for `seen`
  passed_.assign(grid_.size(), 0);    // passes that count towards erasing
}

void CoverageMap::addCloud(const std::vector<Point>& points, const Point& o) {
  const bool check_height = std::isfinite(p_.clear_height_tolerance);
  for (const Point& point : points) {
    if (!(point.z >= p_.z_min && point.z <= p_.z_max)) continue;
    const double dx = point.x - o.x, dy = point.y - o.y, dz = point.z - o.z;
    const double dist = std::hypot(dx, dy);
    const bool hit = dist <= p_.update_range;
    // Fraction of the beam that is within range.
    const double t_end = hit ? 1.0 : p_.update_range / std::max(dist, 1e-9);
    // A beam only tells us about the band where it is inside the band. This matters when the
    // LiDAR itself is below or above it (on the ground, during take-off).
    double t_start = 0.0;
    if (o.z < p_.z_min) t_start = (p_.z_min - o.z) / dz;
    if (o.z > p_.z_max) t_start = (p_.z_max - o.z) / dz;
    if (!(t_start <= t_end)) continue;

    traverse(grid_, o.x + t_start * dx, o.y + t_start * dy, o.x + t_end * dx, o.y + t_end * dy,
             [&](int ix, int iy, bool is_last) {
               if (!grid_.inside(ix, iy)) return true;
               const int cell = grid_.index(ix, iy);
               if (is_last && hit) {
                 const double z = o.z + dz;
                 hit_[cell] = 1;
                 window_lo_[cell] = std::min(window_lo_[cell], z);
                 window_hi_[cell] = std::max(window_hi_[cell], z);
                 return true;
               }
               touched_[cell] = 1;
               // Where along its beam the crossed cell lies: 0 at the LiDAR, 1 at the point.
               double s = ((grid_.centerX(ix) - o.x) * dx + (grid_.centerY(iy) - o.y) * dy) /
                          std::max(dist * dist, 1e-9);
               s = std::min(std::max(s, 0.0), 1.0);
               const double z = o.z + s * dz;
               const double short_of_end = hit ? (1.0 - s) * dist : INF;
               bool counts = short_of_end > p_.clear_margin;
               if (check_height) {
                 counts = counts && z >= hit_lo_[cell] - p_.clear_height_tolerance &&
                          z <= hit_hi_[cell] + p_.clear_height_tolerance;
               }
               if (counts) passed_[cell] = 1;
               return true;
             });
  }
}

void CoverageMap::applyWindow() {
  for (int i = 0; i < grid_.size(); ++i) {
    seen_[i] |= hit_[i] | touched_[i];
    if (hit_[i]) {
      occupied_[i] = 1;
      pass_count_[i] = 0;
    }
    hit_lo_[i] = std::min(hit_lo_[i], window_lo_[i]);
    hit_hi_[i] = std::max(hit_hi_[i], window_hi_[i]);
    // Windows in which a cell was neither hit nor passed leave its count as it is.
    if (passed_[i] && !hit_[i] && occupied_[i] && ++pass_count_[i] >= p_.free_after_windows) {
      occupied_[i] = 0;
      pass_count_[i] = 0;
      hit_lo_[i] = INF;
      hit_hi_[i] = -INF;
    }
  }
  newWindow();
}

void CoverageMap::markExplored(const std::vector<int>& cells) {
  for (int cell : cells) {
    if (!occupied_[cell]) explored_[cell] = 1;
  }
}

std::vector<uint8_t> CoverageMap::state() const {
  std::vector<uint8_t> out(grid_.size(), UNEXPLORED);
  for (int i = 0; i < grid_.size(); ++i) {
    if (explored_[i]) out[i] = EXPLORED;
    if (occupied_[i]) out[i] = OCCUPIED;
  }
  return out;
}

}  // namespace map_env
