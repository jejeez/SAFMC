/***
 * @Author: ning-zelin && zl.ning@qq.com
 * @Date: 2023-12-21 21:31:51
 * @LastEditTime: 2024-03-06 10:28:56
 * @Description:
 * @
 * @Copyright (c) 2023 by ning-zelin, All Rights Reserved.
 */

#pragma once

#include <Eigen/Eigen>
#include <algorithm>
#include <deque>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <epic_planner/fast_exploration_manager.h>
#include <iostream>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pointcloud_topo/graph_visualizer.hpp>
#include <quadrotor_msgs/msg/takeoff_land.hpp>
#include <ros1_compat/ros.h>
#include <sensor_msgs/msg/battery_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <string>
#include <thread>
#include <vector>
#include <visualization_msgs/msg/marker.hpp>

using Eigen::Vector3d;
using std::shared_ptr;
using std::string;
using std::unique_ptr;
using std::vector;

namespace fast_planner {
class FastPlannerManager;
class FastExplorationManager;
class PlanningVisualization;
struct FSMParam;
struct FSMData;

enum EXPL_STATE { INIT, WAIT_TRIGGER, PLAN_TRAJ, CAUTION, EXEC_TRAJ, FINISH, LAND };

class FastExplorationFSM {
private:
  /* planning utils */
  shared_ptr<FastPlannerManager> planner_manager_;
  shared_ptr<FastExplorationManager> expl_manager_;
  shared_ptr<PlanningVisualization> visualization_;

  shared_ptr<FSMParam> fp_;
  shared_ptr<FSMData> fd_;
  EXPL_STATE state_;

  bool classic_;

  /* ROS utils */
  ros::NodeHandle node_;
  ros::Timer exec_timer_, global_path_update_timer_;
  ros::Subscriber trigger_sub_, map_update_sub_, battary_sub_;
  ros::Publisher stop_pub_, new_pub_, replan_pub_, poly_traj_pub_, heartbeat_pub_, time_cost_pub_, poly_yaw_traj_pub_, static_pub_, state_pub_,
  land_pub_;
  double total_time_;

  /*cloud odom callback*/
  // ROS 2 port: stamp matcher instead of message_filters ApproximateTime
  ros::Subscriber cloud_sub_, odom_sub_;
  std::deque<nav_msgs::msg::Odometry::ConstSharedPtr> odom_buf_;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr pending_cloud_;
  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg);
  void odomBufCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg);
  bool matchCloud();
  // FAST-LIO publishes /cloud_registered at 100 Hz (small slices): merge them into one cloud per
  // cloud_period (s) before EPIC's map + frontier update, which is too heavy to run 100x a second.
  double cloud_period_{0.1};
  pcl::PointCloud<pcl::PointXYZ> accum_cloud_;
  double accum_start_{-1.0};
  void CloudOdomCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg, const nav_msgs::msg::Odometry::ConstSharedPtr &odom_);

  /* helper functions */
  int callExplorationPlanner();
  void transitState(EXPL_STATE new_state, string pos_call, bool red = false);
  void battaryCallback(const sensor_msgs::msg::BatteryState::ConstSharedPtr &msg);
  /* ROS functions */
  void FSMCallback(const ros::TimerEvent &e);
  // void PlannerDebugFSMCallback(const ros::TimerEvent &e);
  void safetyCallback(const ros::TimerEvent &e);
  void updateTopoAndGlobalPath();
  void globalPathUpdateCallback(const ros::TimerEvent &e);
  void triggerCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg);
  void odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg);
  void stopTraj();

  // void goal_cb(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &msg);
  void visualize();
  void pubState();

public:
  FastExplorationFSM(/* args */) {}

  ~FastExplorationFSM() {}

  void init(ros::NodeHandle &nh, FastExplorationManager::Ptr &explorer);

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

} // namespace fast_planner
