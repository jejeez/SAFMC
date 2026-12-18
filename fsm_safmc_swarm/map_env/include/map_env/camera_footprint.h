// Which cells the camera covers from a pose. Same as scripts/core/camera_footprint.py.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "map_env/grid.h"

namespace map_env {

// The floor the camera sees, body frame, metres: a wedge from `near` to `far` ahead. Its
// half-widths are given at both ends and change evenly between them.
struct Footprint {
  double near = 0.0;
  double far = 0.0;
  double near_left = 0.0;
  double near_right = 0.0;
  double far_left = 0.0;
  double far_right = 0.0;

  bool contains(double bx, double by) const {
    const double eps = 1e-9;
    const double along = (bx - near) / (far - near);
    const double left = near_left + (far_left - near_left) * along;
    const double right = near_right + (far_right - near_right) * along;
    return bx >= near - eps && bx <= far + eps && by <= left + eps && by >= -right - eps;
  }

  // The wedge with `percent` less area: pulled in equally towards its middle, along and across.
  // Same as Footprint.shrunk in Python.
  Footprint shrunk(double percent) const {
    if (!(percent >= 0.0 && percent < 100.0)) throw std::invalid_argument("shrink_percent must be 0 to less than 100");
    if (percent == 0.0) return *this;
    const double k = std::sqrt(1.0 - percent / 100.0);
    const double middle = 0.5 * (near + far);
    const double new_near = middle - k * (middle - near);
    const double new_far = middle + k * (far - middle);
    const auto side = [this, k](double a, double b, double x) { return k * (a + (b - a) * (x - near) / (far - near)); };
    return {new_near, new_far,
            side(near_left, far_left, new_near), side(near_right, far_right, new_near),
            side(near_left, far_left, new_far), side(near_right, far_right, new_far)};
  }

  // The wedge at `ratio` times the height it was measured at, never larger than it: higher up the
  // floor comes into view further out; lower down, flat markers stop being read sooner. Empty if
  // nothing is left. Same as Footprint.at_height in Python.
  std::optional<Footprint> atHeight(double ratio) const {
    const double new_near = near * std::max(1.0, ratio);
    const double new_far = far * std::min(1.0, std::sqrt(std::max(ratio, 0.0)));
    if (new_near >= new_far) return std::nullopt;
    const auto side = [this](double a, double b, double x) { return a + (b - a) * (x - near) / (far - near); };
    return Footprint{new_near, new_far,
                     side(near_left, far_left, new_near), side(near_right, far_right, new_near),
                     side(near_left, far_left, new_far), side(near_right, far_right, new_far)};
  }

  std::array<std::pair<double, double>, 4> corners() const {   // (forward, left), going round
    return {{{near, near_left}, {far, far_left}, {far, -far_right}, {near, -near_right}}};
  }
};

// Flat indices of free cells whose centre is in the footprint and in line of sight from (x, y).
std::vector<int> visibleCells(const Grid& grid, const Mask& occupied, double x, double y,
                              double yaw, const Footprint& fp);

// True when the drone is at flight height and the camera was heard from recently.
bool markingAllowed(double z, double now, std::optional<double> last_camera_msg,
                    double flight_height, double height_tolerance, double heartbeat_timeout);

// The same view computation, precomputed for a drone standing at a cell centre.
// Used to predict gain for many candidate spots and headings.
class ViewTemplates {
 public:
  ViewTemplates(const Grid& grid, const Footprint& fp, int yaw_bins);

  // A grid-sized layer, padded so that no index around a cell falls outside it.
  Mask padded(const Mask& mask) const;

  // Wanted cells in line of sight from cell (ix, iy).
  struct Sight {
    std::vector<int> offsets;   // indices into the template
    std::vector<int> cells;     // the same cells as flat grid indices
  };
  Sight inSight(const Mask& occupied_p, const Mask& wanted_p, int ix, int iy) const;

  // Does fixed heading `bin` (of yaw_bins) cover template cell k?
  bool covers(int bin, int k) const { return masks_[bin * cell_count_ + k] != 0; }
  // The same for any heading, given as its cosine and sine.
  bool covers(double cos_yaw, double sin_yaw, int k) const {
    return fp_.contains(cos_yaw * off_x_[k] + sin_yaw * off_y_[k],
                        -sin_yaw * off_x_[k] + cos_yaw * off_y_[k]);
  }

  double yaw(int bin) const { return yaws_[bin]; }
  int yawBins() const { return static_cast<int>(yaws_.size()); }
  int reach() const { return pad_ - 1; }   // cells; nothing further off is ever covered
  const Grid& grid() const { return grid_; }

 private:
  Grid grid_;
  Footprint fp_;
  int pad_ = 0;
  int stride_ = 0;
  int cell_count_ = 0;
  std::vector<double> yaws_, off_x_, off_y_;
  std::vector<uint8_t> masks_;            // yaw_bins x cell_count
  std::vector<int> target_;               // padded offset of each template cell
  std::vector<int> path_, path_start_;    // cells crossed on the way there (flattened)
};

}  // namespace map_env
