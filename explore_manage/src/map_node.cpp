// map_node: steps 1 and 2 of plan.md on the drone. It builds the map from the LiDAR cloud, marks what
// the camera has covered and publishes both. It only reads sensors: it cannot move the drone.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/point.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "fsm_safmc_swarm/msg/tri_state_map.hpp"
#include "map_env/camera_footprint.h"
#include "map_env/coverage_map.h"

namespace {

using geometry_msgs::msg::Point;
using std_msgs::msg::ColorRGBA;
using visualization_msgs::msg::Marker;

ColorRGBA colour(float r, float g, float b, float a = 1.0f) {
  ColorRGBA c;
  c.r = r; c.g = g; c.b = b; c.a = a;
  return c;
}

Point point(double x, double y, double z) {
  Point p;
  p.x = x; p.y = y; p.z = z;
  return p;
}

double seconds() {   // on a clock that never jumps; only differences are used
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

struct Pose {
  double x = 0.0, y = 0.0, z = 0.0, yaw = 0.0, stamp = 0.0;
  std::array<double, 4> q{0.0, 0.0, 0.0, 1.0};   // x, y, z, w
};

class MapNode : public rclcpp::Node {
 public:
  MapNode() : Node("map_node") {
    grid_ = map_env::Grid::fromSize(number("grid.size_x"), number("grid.size_y"), number("grid.resolution"),
                                    number("grid.origin_x"), number("grid.origin_y"));
    map_env::LidarMapParams lidar;
    lidar.z_min = number("lidar_map.z_min");
    lidar.z_max = number("lidar_map.z_max");
    lidar.update_range = number("lidar_map.update_range");
    lidar.free_after_windows = static_cast<int>(declare_parameter<int64_t>("lidar_map.free_after_windows"));
    lidar.clear_margin = number("lidar_map.clear_margin");
    lidar.clear_height_tolerance = number("lidar_map.clear_height_tolerance");
    map_.emplace(grid_, lidar);

    const double margin = number("camera.edge_margin");
    footprint_ = map_env::Footprint{number("camera.near"), number("camera.far"),
                                    number("camera.near_left") - margin, number("camera.near_right") - margin,
                                    number("camera.far_left") - margin, number("camera.far_right") - margin}
                     .shrunk(number("camera.shrink_percent"));
    flight_height_ = number("camera.flight_height");
    height_tolerance_ = number("camera.height_tolerance");
    heartbeat_timeout_ = number("camera.heartbeat_timeout");

    lidar_in_body_ = declare_parameter<std::vector<double>>("map_node.lidar_in_body");
    if (lidar_in_body_.size() != 3) throw std::runtime_error("map_node.lidar_in_body needs 3 numbers");
    cloud_timeout_ = number("map_node.cloud_timeout");
    odom_timeout_ = number("map_node.odom_timeout");
    drone_id_ = static_cast<int>(declare_parameter<int64_t>("map_node.drone_id", 0));

    local_pub_ = create_publisher<fsm_safmc_swarm::msg::TriStateMap>("/fsm/local_map", 1);
    shared_pub_ = create_publisher<fsm_safmc_swarm::msg::TriStateMap>("/fsm/shared_map", 1);
    seen_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/fsm/seen_map", 1);
    view_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/fsm/map_view", 1);

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        declare_parameter<std::string>("map_node.odom_topic"), rclcpp::SensorDataQoS().keep_last(10),
        [this](const nav_msgs::msg::Odometry& m) { onOdometry(m); });
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        declare_parameter<std::string>("map_node.cloud_topic"), rclcpp::QoS(20),
        [this](const sensor_msgs::msg::PointCloud2& m) { onCloud(m); });
    camera_sub_ = create_subscription<std_msgs::msg::String>(
        declare_parameter<std::string>("map_node.detections_topic"), rclcpp::QoS(10),
        [this](const std_msgs::msg::String&) { last_camera_ = seconds(); });

    every(number("lidar_map.window_s"), [this] { applyWindow(); });
    every(1.0 / number("camera.rate_hz"), [this] { markCamera(); });
    every(1.0 / number("map_node.local_rate_hz"), [this] { publishLocal(); });
    every(1.0 / number("map_node.shared_rate_hz"), [this] { publishShared(); });
    every(1.0 / number("map_node.view_rate_hz"), [this] { publishView(); });
    every(5.0, [this] { report(); });
  }

 private:
  double number(const std::string& name) { return declare_parameter<double>(name); }

  template <class F>
  void every(double period, F f) {
    timers_.push_back(create_wall_timer(std::chrono::duration<double>(period), f));
  }

  bool odomFresh() const { return pose_ && seconds() - pose_->stamp <= odom_timeout_; }
  bool cloudFresh() const { return last_cloud_ && seconds() - *last_cloud_ <= cloud_timeout_; }
  bool cameraFresh() const { return last_camera_ && seconds() - *last_camera_ <= heartbeat_timeout_; }

  void onOdometry(const nav_msgs::msg::Odometry& m) {
    const auto& p = m.pose.pose.position;
    const auto& q = m.pose.pose.orientation;
    Pose pose;
    pose.x = p.x; pose.y = p.y; pose.z = p.z;
    pose.q = {q.x, q.y, q.z, q.w};
    pose.yaw = std::atan2(2.0 * (q.x * q.y + q.z * q.w), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    pose.stamp = seconds();
    pose_ = pose;
  }

  void onCloud(const sensor_msgs::msg::PointCloud2& cloud) {
    if (!odomFresh()) return;               // without a position the beams cannot be traced
    const auto [x, y, z, w] = pose_->q;
    const double r[3][3] = {
        {1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)},
        {2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)},
        {2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)}};
    const double at[3] = {pose_->x, pose_->y, pose_->z};
    double origin[3];
    for (int i = 0; i < 3; ++i) {
      origin[i] = at[i] + r[i][0] * lidar_in_body_[0] + r[i][1] * lidar_in_body_[1] + r[i][2] * lidar_in_body_[2];
    }

    points_.clear();
    sensor_msgs::PointCloud2ConstIterator<float> px(cloud, "x"), py(cloud, "y"), pz(cloud, "z");
    for (; px != px.end(); ++px, ++py, ++pz) points_.push_back({*px, *py, *pz});
    const double start = seconds();
    map_->addCloud(points_, {origin[0], origin[1], origin[2]});
    busy_ += seconds() - start;
    last_cloud_ = seconds();
    ++clouds_;
  }

  void applyWindow() {
    const double start = seconds();
    map_->applyWindow();
    busy_ += seconds() - start;
  }

  // Why the camera is not marking; empty when it is.
  std::string blocked() const {
    if (!odomFresh()) return "no odometry";
    if (!cloudFresh()) return "no LiDAR cloud";
    if (!cameraFresh()) return "no detector messages";
    if (!map_env::markingAllowed(pose_->z, seconds(), last_camera_, flight_height_, height_tolerance_,
                                 heartbeat_timeout_)) {
      char text[96];
      std::snprintf(text, sizeof(text), "height %.2f m, needs %.2f to %.2f", pose_->z,
                    flight_height_ - height_tolerance_, flight_height_ + height_tolerance_);
      return text;
    }
    return "";
  }

  // What the camera covers at the height the drone is at now (z = 0 is where it took off).
  std::optional<map_env::Footprint> viewNow() const { return footprint_.atHeight(pose_->z / flight_height_); }

  void markCamera() {
    if (!blocked().empty()) return;
    const auto view = viewNow();
    if (!view) return;
    const double start = seconds();
    map_->markExplored(map_env::visibleCells(grid_, map_->occupied(), pose_->x, pose_->y, pose_->yaw, *view));
    busy_ += seconds() - start;
  }

  nav_msgs::msg::MapMetaData info() const {
    nav_msgs::msg::MapMetaData m;
    m.resolution = static_cast<float>(grid_.resolution);
    m.width = grid_.width;
    m.height = grid_.height;
    m.origin.position.x = grid_.origin_x;
    m.origin.position.y = grid_.origin_y;
    m.origin.orientation.w = 1.0;
    return m;
  }

  fsm_safmc_swarm::msg::TriStateMap triState() {
    fsm_safmc_swarm::msg::TriStateMap m;
    m.header.stamp = get_clock()->now();
    m.header.frame_id = "map";
    m.drone_id = static_cast<uint8_t>(drone_id_);
    m.info = info();
    m.data = map_->state();
    return m;
  }

  // Nothing is published once the cloud stops, so that a reader notices (plan.md section 9).
  void publishLocal() {
    if (!cloudFresh()) return;
    local_pub_->publish(triState());
    nav_msgs::msg::OccupancyGrid seen;
    seen.header.stamp = get_clock()->now();
    seen.header.frame_id = "map";
    seen.info = info();
    seen.data.resize(grid_.size());
    for (int i = 0; i < grid_.size(); ++i) seen.data[i] = map_->seen()[i] ? 100 : 0;
    seen_pub_->publish(seen);
  }

  void publishShared() {
    if (cloudFresh()) shared_pub_->publish(triState());
  }

  Marker marker(const std::string& name, int type) {
    Marker m;
    m.header.stamp = get_clock()->now();
    m.header.frame_id = "map";
    m.ns = name;
    m.type = type;
    m.action = Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.scale.x = m.scale.y = m.scale.z = 1.0;
    return m;
  }

  // Optional, for a viewer such as Foxglove: the map as coloured strips, the drone, what the camera
  // covers now, and why not.
  void publishView() {
    if (view_pub_->get_subscription_count() == 0) return;    // nobody watching: cost nothing
    visualization_msgs::msg::MarkerArray out;

    Marker cells = marker("map", Marker::TRIANGLE_LIST);
    const ColorRGBA palette[] = {colour(0.80f, 0.80f, 0.80f),    // LiDAR: empty
                                 colour(0.30f, 0.75f, 0.35f),    // camera covered
                                 colour(0.85f, 0.20f, 0.15f)};   // occupied
    const auto state = map_->state();
    const auto kind = [&](int i) {
      if (state[i] == map_env::OCCUPIED) return 2;
      if (state[i] == map_env::EXPLORED) return 1;
      return map_->seen()[i] ? 0 : -1;
    };
    for (int iy = 0; iy < grid_.height; ++iy) {
      int from = 0;
      for (int ix = 1; ix <= grid_.width; ++ix) {
        const int k = kind(grid_.index(from, iy));
        if (ix < grid_.width && kind(grid_.index(ix, iy)) == k) continue;
        if (k >= 0) {
          const double x0 = grid_.origin_x + from * grid_.resolution, x1 = grid_.origin_x + ix * grid_.resolution;
          const double y0 = grid_.origin_y + iy * grid_.resolution, y1 = y0 + grid_.resolution;
          for (const Point& p : {point(x0, y0, 0), point(x1, y0, 0), point(x1, y1, 0),
                                 point(x0, y0, 0), point(x1, y1, 0), point(x0, y1, 0)}) {
            cells.points.push_back(p);
            cells.colors.push_back(palette[k]);
          }
        }
        from = ix;
      }
    }
    cells.color = colour(1, 1, 1);
    if (!cells.points.empty()) out.markers.push_back(cells);

    if (pose_) {
      const std::string why = blocked();
      const double c = std::cos(pose_->yaw), s = std::sin(pose_->yaw);

      Marker drone = marker("drone", Marker::ARROW);
      drone.points = {point(pose_->x, pose_->y, pose_->z), point(pose_->x + 0.4 * c, pose_->y + 0.4 * s, pose_->z)};
      drone.scale.x = 0.06; drone.scale.y = 0.14; drone.scale.z = 0.14;
      drone.color = colour(0.1f, 0.4f, 1.0f);
      out.markers.push_back(drone);

      Marker wedge = marker("camera", Marker::LINE_STRIP);
      for (const auto& [forward, left] : viewNow().value_or(footprint_).corners()) {
        wedge.points.push_back(point(pose_->x + c * forward - s * left, pose_->y + s * forward + c * left, 0.02));
      }
      wedge.points.push_back(wedge.points.front());
      wedge.scale.x = 0.04;
      wedge.color = why.empty() ? colour(0.1f, 1.0f, 0.2f) : colour(1.0f, 0.6f, 0.0f);
      out.markers.push_back(wedge);

      Marker text = marker("status", Marker::TEXT_VIEW_FACING);
      text.pose.position = point(pose_->x, pose_->y, pose_->z + 0.5);
      text.scale.z = 0.2;
      text.color = colour(1, 1, 1);
      char head[48];
      std::snprintf(head, sizeof(head), "z %.2f m: ", pose_->z);
      text.text = head + (why.empty() ? std::string("camera marking") : "NOT marking, " + why);
      out.markers.push_back(text);
    }
    view_pub_->publish(out);
  }

  void report() {
    const double t = seconds();
    const double span = last_report_ ? t - *last_report_ : 5.0;
    last_report_ = t;
    int occupied = 0, explored = 0, seen = 0;
    for (int i = 0; i < grid_.size(); ++i) {
      occupied += map_->occupied()[i];
      explored += map_->explored()[i];
      seen += map_->seen()[i];
    }
    const std::string why = blocked();
    RCLCPP_INFO(get_logger(),
                "%.0f clouds/s, map work %.1f %% of a core; z %.2f; cells: seen %d, occupied %d, covered %d; %s",
                clouds_ / span, 100.0 * busy_ / span, pose_ ? pose_->z : 0.0, seen, occupied, explored,
                why.empty() ? "camera marking" : why.c_str());
    clouds_ = 0;
    busy_ = 0.0;
  }

  map_env::Grid grid_;
  std::optional<map_env::CoverageMap> map_;
  map_env::Footprint footprint_;
  double flight_height_ = 0, height_tolerance_ = 0, heartbeat_timeout_ = 0, cloud_timeout_ = 0, odom_timeout_ = 0;
  std::vector<double> lidar_in_body_;
  int drone_id_ = 0;

  std::optional<Pose> pose_;
  std::optional<double> last_cloud_, last_camera_, last_report_;
  std::vector<map_env::Point> points_;
  int clouds_ = 0;
  double busy_ = 0.0;

  rclcpp::Publisher<fsm_safmc_swarm::msg::TriStateMap>::SharedPtr local_pub_, shared_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr seen_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr view_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr camera_sub_;
  std::vector<rclcpp::TimerBase::SharedPtr> timers_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MapNode>());
  rclcpp::shutdown();
  return 0;
}
