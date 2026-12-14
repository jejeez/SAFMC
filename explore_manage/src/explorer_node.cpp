// explorer_node: steps 3 and 4 of plan.md on the drone. Reads the map, chooses where to look and
// sends EGO-Planner a waypoint and traj_server a heading. It never arms, takes off or lands.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <optional>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>

#include "explore_manage/explorer_fsm.h"
#include "explore_manage/supervisor.h"
#include "fsm_safmc_swarm/msg/tri_state_map.hpp"

namespace {

using explore_manage::Mode;
using fsm_safmc_swarm::msg::TriStateMap;

double seconds() {   // on a clock that never jumps; only differences are used
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

struct Pose {
  double t = 0.0, x = 0.0, y = 0.0, z = 0.0, yaw = 0.0;
};

class ExplorerNode : public rclcpp::Node {
 public:
  ExplorerNode() : Node("explorer_node") {
    grid_ = map_env::Grid::fromSize(number("grid.size_x"), number("grid.size_y"), number("grid.resolution"),
                                    number("grid.origin_x"), number("grid.origin_y"));
    const double margin = number("camera.edge_margin");
    const map_env::Footprint camera =
        map_env::Footprint{number("camera.near"), number("camera.far"),
                           number("camera.near_left") - margin, number("camera.near_right") - margin,
                           number("camera.far_left") - margin, number("camera.far_right") - margin}
            .shrunk(number("camera.shrink_percent"));

    explore_manage::SupervisorParams s;
    s.flight_height = number("camera.flight_height");
    s.height_tolerance = number("camera.height_tolerance");
    s.camera_fresh = number("camera.heartbeat_timeout");
    s.still_speed = number("explorer_node.still_speed");
    s.still_yaw_rate = number("explorer_node.still_yaw_rate");
    s.still_time = number("explorer_node.still_time");
    s.camera_timeout = number("explorer_node.camera_timeout");
    flight_height_ = s.flight_height;
    still_speed_ = s.still_speed;
    odom_timeout_ = number("explorer_node.odom_timeout");
    map_timeout_ = number("explorer_node.map_timeout");
    supervisor_.emplace(s);
    explorer_.emplace(grid_, camera, explorationParams());

    goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
        declare_parameter<std::string>("explorer_node.goal_topic"), 1);
    yaw_pub_ = create_publisher<std_msgs::msg::Float64>(
        declare_parameter<std::string>("explorer_node.yaw_topic"), 1);
    state_pub_ = create_publisher<std_msgs::msg::String>("/fsm/explorer_state", 1);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        declare_parameter<std::string>("explorer_node.odom_topic"), rclcpp::SensorDataQoS().keep_last(10),
        [this](const nav_msgs::msg::Odometry& m) { onOdometry(m); });
    map_sub_ = create_subscription<TriStateMap>("/fsm/local_map", 1, [this](const TriStateMap& m) { onMap(m); });
    seen_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/fsm/seen_map", 1, [this](const nav_msgs::msg::OccupancyGrid& m) { onSeen(m); });
    camera_sub_ = create_subscription<std_msgs::msg::String>(
        declare_parameter<std::string>("explorer_node.detections_topic"), rclcpp::QoS(10),
        [this](const std_msgs::msg::String&) { last_camera_ = seconds(); });
    command_sub_ = create_subscription<std_msgs::msg::String>(
        declare_parameter<std::string>("explorer_node.command_topic"), rclcpp::QoS(5),
        [this](const std_msgs::msg::String& m) { onCommand(m.data); });

    start_ = seconds();
    every(1.0 / number("explorer_node.update_rate_hz"), [this] { update(); });
    every(1.0 / number("explorer_node.yaw_rate_hz"), [this] { sendYaw(); });
    every(5.0, [this] { report(); });
    RCLCPP_INFO(get_logger(), "ready. Waiting for inputs; exploring needs the command \"start\".");
  }

 private:
  double number(const std::string& name) { return declare_parameter<double>(name); }
  int integer(const std::string& name) { return static_cast<int>(declare_parameter<int64_t>(name)); }

  exploration::Params explorationParams() {
    exploration::Params p;
#define D(name) p.name = number("exploration." #name)
#define I(name) p.name = integer("exploration." #name)
    D(lambda); D(hysteresis); D(dwell); D(reselect_period); D(check_period);
    I(yaw_bins); I(min_gain);
    D(candidate_spacing); D(candidate_reach); I(max_candidates);
    D(path_clearance); D(goal_clearance); D(near_obstacle_cost);
    D(reached_distance); D(reached_yaw); D(stagnation); I(max_failures); D(blacklist_radius);
    D(waypoint_distance); D(waypoint_switch); D(waypoint_advance); D(resend_after); D(max_yaw_from_travel);
    p.lookahead = declare_parameter<bool>("exploration.lookahead");
    D(lookahead_step); I(lookahead_steps); D(lookahead_period); I(beam_width);
    D(heading_step); D(max_turn_per_step); D(heading_smoothing); D(turn_cost); D(away_cost);
#undef D
#undef I
    return p;
  }

  template <class F>
  void every(double period, F f) {
    timers_.push_back(create_wall_timer(std::chrono::duration<double>(period), f));
  }

  void onOdometry(const nav_msgs::msg::Odometry& m) {
    const auto& p = m.pose.pose.position;
    const auto& q = m.pose.pose.orientation;
    const Pose pose{seconds(), p.x, p.y, p.z,
                    std::atan2(2.0 * (q.x * q.y + q.z * q.w), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
    history_.push_back(pose);
    while (history_.size() > 2 && pose.t - history_.front().t > 0.5) history_.pop_front();
  }

  bool sameGrid(const nav_msgs::msg::MapMetaData& info) {
    const bool same = static_cast<int>(info.width) == grid_.width && static_cast<int>(info.height) == grid_.height &&
                      std::abs(info.resolution - grid_.resolution) < 1e-4 &&
                      std::abs(info.origin.position.x - grid_.origin_x) < 1e-4 &&
                      std::abs(info.origin.position.y - grid_.origin_y) < 1e-4;
    if (!same) RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "map grid differs from the config: ignored");
    return same;
  }

  void onMap(const TriStateMap& m) {
    if (!sameGrid(m.info) || static_cast<int>(m.data.size()) != grid_.size()) return;
    occupied_.resize(grid_.size());
    explored_.resize(grid_.size());
    for (int i = 0; i < grid_.size(); ++i) {
      occupied_[i] = m.data[i] == TriStateMap::OCCUPIED;
      explored_[i] = m.data[i] == TriStateMap::EXPLORED;
    }
    last_map_ = seconds();
  }

  void onSeen(const nav_msgs::msg::OccupancyGrid& m) {
    if (!sameGrid(m.info) || static_cast<int>(m.data.size()) != grid_.size()) return;
    seen_.resize(grid_.size());
    for (int i = 0; i < grid_.size(); ++i) seen_[i] = m.data[i] > 0;
    last_seen_ = seconds();
  }

  void onCommand(const std::string& command) {
    if (command == "start") {
      supervisor_->start();
      RCLCPP_INFO(get_logger(), "start requested");
    } else if (command == "stop") {
      supervisor_->stop();
      RCLCPP_INFO(get_logger(), "stop: nothing more is sent");
    } else {
      RCLCPP_WARN(get_logger(), "unknown command \"%s\" (start or stop)", command.c_str());
    }
  }

  explore_manage::Health health() const {
    explore_manage::Health h;
    const double now = seconds();
    h.t = now - start_;
    h.odom = !history_.empty() && now - history_.back().t <= odom_timeout_;
    h.map = last_map_ && now - *last_map_ <= map_timeout_ && last_seen_ && now - *last_seen_ <= map_timeout_;
    if (last_camera_) h.camera_age = now - *last_camera_;
    if (!history_.empty()) {
      const Pose &first = history_.front(), &last = history_.back();
      h.z = last.z;
      // Over the last half second, so that vibration does not look like movement.
      const double span = last.t - first.t;
      if (span > 0.2) {
        h.speed = std::hypot(std::hypot(last.x - first.x, last.y - first.y), last.z - first.z) / span;
        h.yaw_rate = std::abs(exploration::wrapAngle(last.yaw - first.yaw)) * (180.0 / M_PI) / span;
      } else {
        h.speed = 1e9;
      }
    }
    return h;
  }

  void update() {
    const explore_manage::Health h = health();
    const Mode before = supervisor_->mode();
    const Mode mode = supervisor_->update(h);
    if (mode != before) {
      RCLCPP_INFO(get_logger(), "%s -> %s", explore_manage::modeName(before), explore_manage::modeName(mode));
    }
    if (mode == Mode::EXPLORE && before != Mode::EXPLORE) {
      explorer_->resume(h.t);
      yaw_wanted_ = history_.back().yaw;
    }
    std_msgs::msg::String state;
    state.data = std::string(explore_manage::modeName(mode)) + "/" + explore_manage::stateName(explorer_->state());
    state_pub_->publish(state);
    if (mode != Mode::EXPLORE) return;

    const Pose& pose = history_.back();
    const explore_manage::Observation obs{h.t, pose.x, pose.y, pose.yaw, h.speed < still_speed_ ? 0.0 : h.speed,
                                          occupied_, seen_, explored_};
    const auto state_before = explorer_->state();
    const double began = seconds();
    const explore_manage::Command cmd = explorer_->update(obs);
    slowest_ = std::max(slowest_, seconds() - began);
    if (explorer_->state() != state_before) {
      RCLCPP_INFO(get_logger(), "explorer %s -> %s", explore_manage::stateName(state_before),
                  explore_manage::stateName(explorer_->state()));
    }
    if (cmd.yaw) yaw_wanted_ = *cmd.yaw;
    if (cmd.goal) {
      geometry_msgs::msg::PoseStamped goal;
      goal.header.stamp = get_clock()->now();
      goal.header.frame_id = "map";
      goal.pose.position.x = cmd.goal->first;
      goal.pose.position.y = cmd.goal->second;
      goal.pose.position.z = flight_height_;
      goal.pose.orientation.w = 1.0;
      goal_pub_->publish(goal);
      RCLCPP_INFO(get_logger(), "waypoint (%.2f, %.2f), %.0f deg from the nose", cmd.goal->first, cmd.goal->second,
                  exploration::wrapAngle(std::atan2(cmd.goal->second - pose.y, cmd.goal->first - pose.x) - pose.yaw) *
                      (180.0 / M_PI));
    }
  }

  // While exploring or holding. Silence (stop, fault, done) hands traj_server back to its own yaw.
  void sendYaw() {
    const Mode mode = supervisor_->mode();
    const bool active = (mode == Mode::EXPLORE && explorer_->state() != explore_manage::State::DONE) ||
                        mode == Mode::HOLD;
    if (!active) return;
    std_msgs::msg::Float64 msg;
    msg.data = yaw_wanted_;
    yaw_pub_->publish(msg);
  }

  void report() {
    const explore_manage::Health h = health();
    int covered = 0, open = 0;
    for (size_t i = 0; i < explored_.size() && i < seen_.size(); ++i) {
      covered += explored_[i];
      open += seen_[i] && !explored_[i] && !occupied_[i];
    }
    std::string why;
    if (supervisor_->mode() == Mode::BOOT) {
      why = std::string(h.odom ? "" : " no odometry") + (h.map ? "" : " no map") +
            (h.camera_age < 1.0 ? "" : " no detector");
    } else if (supervisor_->mode() == Mode::WAIT_HOVER) {
      char text[128];
      std::snprintf(text, sizeof(text), " z %.2f m, speed %.2f m/s, turning %.0f deg/s, %s", h.z, h.speed, h.yaw_rate,
                    supervisor_->startRequested() ? "started" : "not started");
      why = text;
    }
    const auto& c = explorer_->counts();
    RCLCPP_INFO(get_logger(), "%s/%s%s; covered %.1f m2, still to see %.1f m2; waypoints %d, reached %d, resent %d, "
                "given up %d; slowest decision %.0f ms", explore_manage::modeName(supervisor_->mode()),
                explore_manage::stateName(explorer_->state()), why.c_str(),
                covered * grid_.resolution * grid_.resolution, open * grid_.resolution * grid_.resolution,
                c.waypoints, c.reached, c.resends, c.blacklisted, 1000.0 * slowest_);
    slowest_ = 0.0;
  }

  map_env::Grid grid_;
  std::optional<explore_manage::Supervisor> supervisor_;
  std::optional<explore_manage::Explorer> explorer_;
  map_env::Mask occupied_, seen_, explored_;
  std::deque<Pose> history_;
  std::optional<double> last_map_, last_seen_, last_camera_;
  double start_ = 0, odom_timeout_ = 0, map_timeout_ = 0, flight_height_ = 0, still_speed_ = 0, yaw_wanted_ = 0, slowest_ = 0;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr yaw_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<TriStateMap>::SharedPtr map_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr seen_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr camera_sub_, command_sub_;
  std::vector<rclcpp::TimerBase::SharedPtr> timers_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ExplorerNode>());
  rclcpp::shutdown();
  return 0;
}
