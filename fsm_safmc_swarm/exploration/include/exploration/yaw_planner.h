// Where to point the camera while flying: a short look-ahead along the route.
// As scripts/core/yaw_planner.py.
#pragma once

#include <optional>
#include <utility>
#include <vector>

#include "exploration/params.h"
#include "map_env/camera_footprint.h"

namespace exploration {

using Route = std::vector<std::pair<double, double>>;

struct RouteNode {
  double s, x, y, travel;   // distance along the route, position, direction of travel
};

struct Heading {
  double s, yaw;            // wanted heading at this distance along the route
};

std::vector<RouteNode> routeNodes(const Route& route, double step, int steps, double smoothing);

// route: polyline from the drone onwards. yaw: the nose now. target_yaw: heading wanted at the end
// of the route, if the target is that close. Empty if there is no route.
std::vector<Heading> planHeadings(const map_env::ViewTemplates& templates,
                                  const map_env::Mask& occupied_p, const map_env::Mask& wanted_p,
                                  const Route& route, double yaw, const Params& p,
                                  std::optional<double> target_yaw = std::nullopt);

}  // namespace exploration
