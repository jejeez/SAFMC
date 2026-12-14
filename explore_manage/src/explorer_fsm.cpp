#include "explore_manage/explorer_fsm.h"

#include <algorithm>
#include <cmath>

namespace explore_manage {

using exploration::Choice;
using exploration::Target;
using exploration::wrapAngle;

namespace {
double radians(double d) { return d * (M_PI / 180.0); }
double distanceBetween(double ax, double ay, double bx, double by) {
  return std::hypot(ax - bx, ay - by);
}
}  // namespace

const char* stateName(State state) {
  switch (state) {
    case State::SELECT: return "SELECT";
    case State::NAVIGATE: return "NAVIGATE";
    case State::REACHED: return "REACHED";
    case State::BLACKLIST: return "BLACKLIST";
    case State::DONE: return "DONE";
  }
  return "?";
}

Explorer::Explorer(const Grid& grid, const map_env::Footprint& camera,
                   const exploration::Params& params)
    : grid_(grid), p_(params), selector_(grid, camera, params), blacklist_(grid.size(), 0) {}

Command Explorer::update(const Observation& obs) {
  const int count = static_cast<int>(std::count(obs.explored.begin(), obs.explored.end(), 1));
  if (count > explored_count_) {
    explored_count_ = count;
    last_progress_ = obs.t;
  }
  Command cmd;
  switch (state_) {
    case State::SELECT: state_ = select(obs, cmd); break;
    case State::NAVIGATE: state_ = navigate(obs, cmd); break;
    default: break;      // REACHED and BLACKLIST are passed through within a call; DONE is final
  }
  return cmd;
}

State Explorer::select(const Observation& obs, Command&) {
  if (explored_count_ == 0) return State::SELECT;   // the camera has covered nothing yet
  const Choice choice = selector_.choose(obs.occupied, obs.seen, obs.explored, obs.x, obs.y,
                                         blacklist_);
  if (!choice.best) return State::DONE;
  setTarget(*choice.best, choice, obs);
  return State::NAVIGATE;
}

State Explorer::navigate(const Observation& obs, Command& cmd) {
  if (obs.t >= next_check_) {
    next_check_ = obs.t + p_.check_period;
    const bool covered = std::all_of(target_->cells.begin(), target_->cells.end(), [&](int c) {
      return obs.explored[c] || obs.occupied[c];
    });
    if (covered) {
      ++counts_.covered;
      return select(obs, cmd);
    }
    if (exploration::isNear(grid_, obs.occupied, target_->cell, p_.goal_clearance)) {
      ++counts_.became_invalid;
      return select(obs, cmd);
    }
  }

  if (distanceBetween(target_->x, target_->y, obs.x, obs.y) <= p_.reached_distance &&
      std::abs(wrapAngle(target_->yaw - obs.yaw)) <= radians(p_.reached_yaw)) {
    return reached(obs, cmd);
  }
  if (obs.t - std::max(last_progress_, target_since_) > p_.stagnation) return blacklist(obs, cmd);

  if (obs.t >= next_reselect_) {
    next_reselect_ = obs.t + p_.reselect_period;
    const Choice choice = selector_.choose(obs.occupied, obs.seen, obs.explored, obs.x, obs.y,
                                           blacklist_, target_->cell);
    if (!choice.current) return select(obs, cmd);
    if (choice.best && choice.best->cell != target_->cell && obs.t - target_since_ >= p_.dwell &&
        exploration::betterEnough(choice.best->score, choice.current->score, p_.hysteresis)) {
      ++counts_.switches;
      setTarget(*choice.best, choice, obs);
    } else {
      refreshTarget(*choice.current, choice);
    }
  }
  return drive(obs, cmd) ? State::NAVIGATE : blacklist(obs, cmd);
}

State Explorer::reached(const Observation& obs, Command& cmd) {
  ++counts_.reached;
  if (last_progress_ <= target_since_ &&      // arrived and nothing new came of it
      ++failures_[target_->cell] >= p_.max_failures) {
    return blacklist(obs, cmd);
  }
  return select(obs, cmd);
}

State Explorer::blacklist(const Observation& obs, Command& cmd) {
  ++counts_.blacklisted;
  Mask spot(grid_.size(), 0);
  spot[target_->cell] = 1;
  const Mask around = exploration::near(grid_, spot, p_.blacklist_radius);
  for (int i = 0; i < grid_.size(); ++i) blacklist_[i] |= around[i];
  return select(obs, cmd);
}

void Explorer::setTarget(const Target& target, const Choice& choice, const Observation& obs) {
  target_since_ = obs.t;
  next_check_ = obs.t + p_.check_period;
  next_reselect_ = obs.t + p_.reselect_period;
  waypoint_.reset();              // send the first waypoint of the new path at once
  waiting_for_turn_ = false;
  next_yaw_plan_ = obs.t;
  refreshTarget(target, choice);
}

void Explorer::refreshTarget(const Target& target, const Choice& choice) {
  target_ = target;
  traversable_ = choice.fields.traversable;
  goal_ok_ = choice.fields.goal_ok;
  path_cells_ = exploration::backtrace(choice.fields.paths.parent, target_->cell);
  path_.clear();
  for (int cell : path_cells_) {
    path_.emplace_back(grid_.centerX(cell % grid_.width), grid_.centerY(cell / grid_.width));
  }
}

Explorer::Waypoint Explorer::nextWaypoint(const Observation& obs) const {
  auto closest = [&](double x, double y) {
    int best = 0;
    double best_d = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < path_.size(); ++i) {
      const double d = distanceBetween(path_[i].first, path_[i].second, x, y);
      if (d < best_d) {
        best_d = d;
        best = static_cast<int>(i);
      }
    }
    return best;
  };
  const int here = closest(obs.x, obs.y);
  std::vector<double> along{0.0};
  for (size_t i = 1; i < path_.size(); ++i) {
    along.push_back(along.back() + std::hypot(path_[i].first - path_[i - 1].first,
                                              path_[i].second - path_[i - 1].second));
  }
  const double limit = along[here] + p_.waypoint_distance;
  const int last = static_cast<int>(path_.size()) - 1;

  auto clear = [&](int i) {
    return exploration::lineClear(grid_, traversable_, obs.x, obs.y, path_[i].first,
                                  path_[i].second);
  };
  auto good = [&](int i) { return (i == last || goal_ok_[path_cells_[i]]) && clear(i); };

  int end = here;                              // last path point within the waypoint distance
  while (end + 1 <= last && along[end + 1] <= limit) ++end;
  int pick = -1;
  for (int i = end; i > here && pick < 0; --i) {
    if (good(i)) pick = i;
  }
  for (int i = end + 1; i <= last && pick < 0; ++i) {   // narrow stretch: first good one beyond
    if (good(i)) pick = i;
  }
  for (int i = end; i > here && pick < 0; --i) {        // no full clearance: as far as we can see
    if (clear(i)) pick = i;
  }
  if (pick < 0) pick = std::min(here + 1, last);

  double current = -std::numeric_limits<double>::infinity();
  if (waypoint_) current = along[closest(waypoint_->first, waypoint_->second)];
  return {path_[pick], along[pick], current};
}

bool Explorer::drive(const Observation& obs, Command& cmd) {
  const std::pair<double, double> pos{obs.x, obs.y};
  double remaining = std::numeric_limits<double>::infinity();
  if (waypoint_) {
    remaining = distanceBetween(waypoint_->first, waypoint_->second, obs.x, obs.y);
  }
  const double limit = radians(p_.max_yaw_from_travel);
  std::optional<double> turn_to;
  std::pair<double, double> point;
  bool send = false;

  if (remaining <= p_.waypoint_switch) {
    const Waypoint next = nextWaypoint(obs);
    point = next.point;
    const bool moved_on = distanceBetween(point.first, point.second, waypoint_->first,
                                          waypoint_->second) >= 0.1;
    send = moved_on && (next.along >= next.current + p_.waypoint_advance || remaining < 0.1 ||
                        point == std::make_pair(target_->x, target_->y));
  } else if (!waypoint_) {
    send = true;
    point = nextWaypoint(obs).point;
  }

  if (send) {
    const double dx = point.first - obs.x, dy = point.second - obs.y;
    const double bearing = std::atan2(dy, dx);
    if (std::hypot(dx, dy) > 0.2 && std::abs(wrapAngle(bearing - obs.yaw)) > limit) {
      if (!waiting_for_turn_) ++counts_.turn_stops;
      waiting_for_turn_ = true;
      turn_to = bearing;
    } else {
      waiting_for_turn_ = false;
      waypoint_ = point;
      cmd.goal = point;
      next_yaw_plan_ = obs.t;
      ++counts_.waypoints;
      sent_at_ = obs.t;
      sent_from_ = pos;
      resends_ = 0;
    }
  }

  if (!cmd.goal && waypoint_ && !waiting_for_turn_ && obs.t - sent_at_ > p_.resend_after) {
    if (distanceBetween(pos.first, pos.second, sent_from_.first, sent_from_.second) < 0.05 &&
        distanceBetween(waypoint_->first, waypoint_->second, obs.x, obs.y) > p_.reached_distance) {
      ++resends_;
      ++counts_.resends;
      if (resends_ >= p_.max_failures) return false;
      cmd.goal = *waypoint_;
    }
    sent_at_ = obs.t;
    sent_from_ = pos;
  }

  const bool at_target =
      distanceBetween(target_->x, target_->y, obs.x, obs.y) <= p_.reached_distance;
  if (at_target) {
    cmd.yaw = target_->yaw;
  } else if (turn_to && obs.speed < 0.05) {
    cmd.yaw = turn_to;                 // stopped: a full turn is allowed
  } else if (waypoint_ &&
             distanceBetween(waypoint_->first, waypoint_->second, obs.x, obs.y) > 0.05) {
    if (p_.lookahead) cmd.yaw = headingWhileMoving(obs);
    if (!cmd.yaw) {                    // face forward
      cmd.yaw = std::atan2(waypoint_->second - obs.y, waypoint_->first - obs.x);
    }
  }
  return true;
}

exploration::Route Explorer::routeAhead(const Observation& obs) const {
  exploration::Route route{{obs.x, obs.y}, *waypoint_};
  if (!waiting_for_turn_) {            // otherwise the next leg goes back the other way
    size_t nearest = 0;
    double best = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < path_.size(); ++i) {
      const double d = distanceBetween(path_[i].first, path_[i].second, waypoint_->first,
                                       waypoint_->second);
      if (d < best) {
        best = d;
        nearest = i;
      }
    }
    route.insert(route.end(), path_.begin() + nearest + 1, path_.end());
  }
  return route;
}

std::optional<double> Explorer::headingWhileMoving(const Observation& obs) {
  if (obs.t >= next_yaw_plan_ || yaw_plan_.empty()) {
    next_yaw_plan_ = obs.t + p_.lookahead_period;
    const exploration::Route route = routeAhead(obs);
    double length = 0.0;
    for (size_t i = 1; i < route.size(); ++i) {
      length += std::hypot(route[i].first - route[i - 1].first,
                           route[i].second - route[i - 1].second);
    }
    const double horizon = p_.lookahead_step * p_.lookahead_steps;
    const bool at_end = length <= horizon && !waiting_for_turn_;
    const auto& t = selector_.templates();
    Mask wanted(grid_.size());
    for (int i = 0; i < grid_.size(); ++i) {
      wanted[i] = obs.seen[i] && !obs.explored[i] && !obs.occupied[i];
    }
    yaw_plan_ = exploration::planHeadings(
        t, t.padded(obs.occupied), t.padded(wanted), route, obs.yaw, p_,
        at_end ? std::optional<double>(target_->yaw) : std::nullopt);
    plan_start_ = {obs.x, obs.y};
  }
  if (yaw_plan_.empty()) return std::nullopt;
  const double flown = std::hypot(obs.x - plan_start_.first, obs.y - plan_start_.second);
  for (const exploration::Heading& h : yaw_plan_) {
    if (h.s > flown + 1e-6) return h.yaw;
  }
  return yaw_plan_.back().yaw;
}

}  // namespace explore_manage
