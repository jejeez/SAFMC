// The "exploration" section of config/fsm_safmc.yaml; see there for what each one does.
#pragma once

#include <cmath>

namespace exploration {

struct Params {
  double lambda = 5.0;
  double hysteresis = 0.25;
  double dwell = 2.0;
  double reselect_period = 2.0;
  double check_period = 0.2;
  int yaw_bins = 16;
  int min_gain = 30;
  double candidate_spacing = 0.4;
  double candidate_reach = 2.0;
  int max_candidates = 200;
  double path_clearance = 0.35;
  double goal_clearance = 0.75;
  double near_obstacle_cost = 3.0;
  double reached_distance = 0.3;
  double reached_yaw = 10.0;
  double stagnation = 20.0;
  int max_failures = 3;
  double blacklist_radius = 0.5;
  double waypoint_distance = 3.0;
  double waypoint_switch = 1.5;
  double waypoint_advance = 0.5;
  double resend_after = 1.0;
  double max_yaw_from_travel = 100.0;
  bool lookahead = true;
  double lookahead_step = 0.5;
  int lookahead_steps = 6;
  double lookahead_period = 0.5;
  int beam_width = 8;
  double heading_step = 20.0;
  double max_turn_per_step = 22.5;
  double heading_smoothing = 1.0;
  double turn_cost = 0.2;
  double away_cost = 0.05;
};

inline double wrapAngle(double a) {       // to [-pi, pi)
  double m = std::fmod(a + M_PI, 2 * M_PI);
  if (m < 0) m += 2 * M_PI;
  return m - M_PI;
}

}  // namespace exploration
