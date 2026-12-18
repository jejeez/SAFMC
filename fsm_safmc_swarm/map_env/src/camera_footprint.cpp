#include "map_env/camera_footprint.h"

#include <algorithm>
#include <cmath>

namespace map_env {

std::vector<int> visibleCells(const Grid& grid, const Mask& occupied, double x, double y,
                              double yaw, const Footprint& fp) {
  const double c = std::cos(yaw), s = std::sin(yaw);
  double min_x = INFINITY, min_y = INFINITY, max_x = -INFINITY, max_y = -INFINITY;
  for (const auto& [forward, left] : fp.corners()) {
    const double px = x + c * forward - s * left;
    const double py = y + s * forward + c * left;
    min_x = std::min(min_x, px);
    max_x = std::max(max_x, px);
    min_y = std::min(min_y, py);
    max_y = std::max(max_y, py);
  }
  std::vector<int> out;
  for (int iy = std::max(grid.cellY(min_y), 0); iy <= std::min(grid.cellY(max_y), grid.height - 1);
       ++iy) {
    for (int ix = std::max(grid.cellX(min_x), 0);
         ix <= std::min(grid.cellX(max_x), grid.width - 1); ++ix) {
      const double cx = grid.centerX(ix), cy = grid.centerY(iy);
      if (!fp.contains(c * (cx - x) + s * (cy - y), -s * (cx - x) + c * (cy - y))) continue;
      bool clear = true, first = true;
      traverse(grid, x, y, cx, cy, [&](int rx, int ry, bool) {
        if (first) {            // the drone's own cell never blocks
          first = false;
          return true;
        }
        if (grid.inside(rx, ry) && occupied[grid.index(rx, ry)]) clear = false;
        return clear;
      });
      if (clear) out.push_back(grid.index(ix, iy));
    }
  }
  return out;
}

bool markingAllowed(double z, double now, std::optional<double> last_camera_msg,
                    double flight_height, double height_tolerance, double heartbeat_timeout) {
  return std::abs(z - flight_height) <= height_tolerance && last_camera_msg &&
         now - *last_camera_msg <= heartbeat_timeout;
}

ViewTemplates::ViewTemplates(const Grid& grid, const Footprint& fp, int yaw_bins)
    : grid_(grid), fp_(fp) {
  for (int k = 0; k < yaw_bins; ++k) yaws_.push_back(2 * M_PI * k / yaw_bins);
  double reach = 0.0;       // distance to the farthest point
  for (const auto& [forward, left] : fp.corners()) reach = std::max(reach, std::hypot(forward, left));
  const int r = static_cast<int>(std::ceil(reach / grid.resolution));
  pad_ = r + 1;
  stride_ = grid.width + 2 * pad_;

  const Grid unit{1, 1, 1.0, 0.0, 0.0};
  path_start_.push_back(0);
  for (int dy = -r; dy <= r; ++dy) {
    for (int dx = -r; dx <= r; ++dx) {
      const double x = dx * grid.resolution, y = dy * grid.resolution;
      if (!(std::hypot(x, y) <= reach + 1e-9)) continue;   // no heading could cover it
      off_x_.push_back(x);
      off_y_.push_back(y);
      target_.push_back(dy * stride_ + dx);
      bool first = true;
      traverse(unit, 0.5, 0.5, dx + 0.5, dy + 0.5, [&](int px, int py, bool) {
        if (!first) path_.push_back(py * stride_ + px);     // own cell never blocks
        first = false;
        return true;
      });
      path_start_.push_back(static_cast<int>(path_.size()));
    }
  }
  cell_count_ = static_cast<int>(off_x_.size());
  masks_.resize(static_cast<size_t>(yaw_bins) * cell_count_);
  for (int bin = 0; bin < yaw_bins; ++bin) {
    const double c = std::cos(yaws_[bin]), s = std::sin(yaws_[bin]);
    for (int k = 0; k < cell_count_; ++k) masks_[bin * cell_count_ + k] = covers(c, s, k);
  }
}

Mask ViewTemplates::padded(const Mask& mask) const {
  Mask out(static_cast<size_t>(stride_) * (grid_.height + 2 * pad_), 0);
  for (int iy = 0; iy < grid_.height; ++iy) {
    std::copy_n(mask.begin() + iy * grid_.width, grid_.width,
                out.begin() + (iy + pad_) * stride_ + pad_);
  }
  return out;
}

ViewTemplates::Sight ViewTemplates::inSight(const Mask& occupied_p, const Mask& wanted_p, int ix,
                                            int iy) const {
  const int base = (iy + pad_) * stride_ + ix + pad_;
  Sight sight;
  for (int k = 0; k < cell_count_; ++k) {
    const int offset = base + target_[k];
    if (!wanted_p[offset]) continue;
    bool blocked = false;
    for (int j = path_start_[k]; j < path_start_[k + 1] && !blocked; ++j) {
      blocked = occupied_p[base + path_[j]] != 0;
    }
    if (blocked) continue;
    sight.offsets.push_back(k);
    sight.cells.push_back((offset / stride_ - pad_) * grid_.width + offset % stride_ - pad_);
  }
  return sight;
}

}  // namespace map_env
