// The single-drone explorer: SELECT, NAVIGATE, REACHED, BLACKLIST, DONE. As scripts/core/explorer.py.
// Call update() about 10 times a second. No clock, randomness or ROS of its own.
#pragma once

#include <limits>
#include <map>
#include <optional>
#include <utility>
#include <vector>

#include "exploration/target_selector.h"
#include "exploration/yaw_planner.h"

namespace explore_manage {

using map_env::Grid;
using map_env::Mask;

struct Observation {
  double t, x, y, yaw, speed;
  const Mask& occupied;
  const Mask& seen;
  const Mask& explored;
};

struct Command {
  std::optional<std::pair<double, double>> goal;   // waypoint to send now
  std::optional<double> yaw;                       // wanted heading
};

enum class State { SELECT, NAVIGATE, REACHED, BLACKLIST, DONE };

const char* stateName(State state);

struct Counts {
  int switches = 0, covered = 0, reached = 0, blacklisted = 0, became_invalid = 0, resends = 0,
      turn_stops = 0, waypoints = 0;
};

class Explorer {
 public:
  Explorer(const Grid& grid, const map_env::Footprint& camera, const exploration::Params& params);

  Command update(const Observation& obs);

  // Start afresh after a pause: pick a target again, without counting the pause as time spent stuck.
  // What was blacklisted stays; DONE stays.
  void resume(double t) {
    if (state_ == State::DONE) return;
    state_ = State::SELECT;
    target_.reset();
    waypoint_.reset();
    waiting_for_turn_ = false;
    yaw_plan_.clear();
    last_progress_ = t;
  }

  State state() const { return state_; }
  const std::optional<exploration::Target>& target() const { return target_; }
  const Counts& counts() const { return counts_; }

 private:
  // One per state: act, then return the next state.
  State select(const Observation& obs, Command& cmd);
  State navigate(const Observation& obs, Command& cmd);
  State reached(const Observation& obs, Command& cmd);
  State blacklist(const Observation& obs, Command& cmd);

  void setTarget(const exploration::Target& target, const exploration::Choice& choice,
                 const Observation& obs);
  void refreshTarget(const exploration::Target& target, const exploration::Choice& choice);

  struct Waypoint {
    std::pair<double, double> point;
    double along;      // its distance along the path
    double current;    // that of the waypoint sent last (-infinity: none)
  };
  Waypoint nextWaypoint(const Observation& obs) const;
  bool drive(const Observation& obs, Command& cmd);      // false if the drone is stuck
  exploration::Route routeAhead(const Observation& obs) const;
  std::optional<double> headingWhileMoving(const Observation& obs);

  Grid grid_;
  exploration::Params p_;
  exploration::TargetSelector selector_;
  State state_ = State::SELECT;
  Mask blacklist_;
  std::map<int, int> failures_;
  Counts counts_;

  std::optional<exploration::Target> target_;
  Mask traversable_, goal_ok_;
  exploration::Route path_;
  std::vector<int> path_cells_;

  double last_progress_ = -1.0;
  int explored_count_ = 0;
  double target_since_ = 0, next_check_ = 0, next_reselect_ = 0;

  std::optional<std::pair<double, double>> waypoint_;
  bool waiting_for_turn_ = false;
  double sent_at_ = 0;
  std::pair<double, double> sent_from_{0, 0};
  int resends_ = 0;

  std::vector<exploration::Heading> yaw_plan_;
  double next_yaw_plan_ = 0.0;
  std::pair<double, double> plan_start_{0, 0};
};

}  // namespace explore_manage
