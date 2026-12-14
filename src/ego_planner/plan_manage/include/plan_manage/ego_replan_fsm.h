#ifndef _REBO_REPLAN_FSM_H_
#define _REBO_REPLAN_FSM_H_

#include <Eigen/Eigen>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <ros1_compat/ros.h>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include <vector>
#include <visualization_msgs/msg/marker.hpp>

#include <optimizer/poly_traj_optimizer.h>
#include <plan_env/grid_map.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <quadrotor_msgs/msg/goal_set.hpp>
#include <traj_utils/msg/data_disp.hpp>
#include <plan_manage/planner_manager.h>
#include <traj_utils/planning_visualization.h>
#include <traj_utils/msg/poly_traj.hpp>
#include <traj_utils/msg/minco_traj.hpp>
#include <map>

using std::vector;

namespace ego_planner {

class EGOReplanFSM {
  public:
	EGOReplanFSM() {
	}
	~EGOReplanFSM() {
	}

	void init(ros::NodeHandle &nh);

	EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  private:
	/* ---------- flag ---------- */
	enum FSM_EXEC_STATE { INIT, WAIT_TARGET, GEN_NEW_TRAJ, REPLAN_TRAJ, EXEC_TRAJ, EMERGENCY_STOP, SEQUENTIAL_START };
	enum TARGET_TYPE { MANUAL_TARGET = 1, PRESET_TARGET = 2, REFENCE_PATH = 3 };

	std::map<int, Eigen::Vector2d> start_offsets_;

	/* planning utils */
	EGOPlannerManager::Ptr	   planner_manager_;
	PlanningVisualization::Ptr visualization_;
	traj_utils::msg::DataDisp	   data_disp_;

	/* parameters */
	int	   target_type_; // 1 mannual select, 2 hard code
	double no_replan_thresh_, replan_thresh_;
	double waypoints_[50][3];
	double waypoint_yaws_[50];
	double waypoint_lookaheads_[50];
	int	   waypoint_num_, wpt_id_;
	double planning_horizen_;

	double planning_horizen_max_;      
    double adaptive_horizon_step_;     
    double adaptive_horizon_min_;      


	double emergency_time_;
	bool   flag_realworld_experiment_;
	bool   enable_fail_safe_;
	bool   fail_safe_disabled_by_timeout_; // fail-safe was cleared by the odom/depth timeout; re-armed on recovery
	bool   odom_twist_in_body_;			   // odom twist is body-frame (ROS spec) and must be rotated to world
	bool   enable_ground_height_measurement_;
	bool   flag_escape_emergency_;

	bool have_trigger_, have_target_, have_odom_, have_new_target_, have_recv_pre_agent_, touch_goal_, mandatory_stop_;
	FSM_EXEC_STATE exec_state_;

	ros::Time recv_pre_agent_time_;
    double sequential_start_delay_;

	int			   continously_called_times_{0};

	Eigen::Vector3d				 start_pt_, start_vel_, start_acc_;	  // start state
	Eigen::Vector3d				 final_goal_;						  // goal state
	Eigen::Vector3d				 local_target_pt_, local_target_vel_; // local target state
	Eigen::Vector3d				 odom_pos_, odom_vel_, odom_acc_;	  // odometry state
	Eigen::Quaterniond			 odom_orient_;						  // odometry orientation
	std::vector<Eigen::Vector3d> wps_;

	/* signpost waypoint update */
	struct SignpostTracker {
		double weighted_sum_x = 0.0;
		double weighted_sum_y = 0.0;
		double total_weight = 0.0;
		int count = 0;
		int close_count = 0;
		bool locked = false;
	};
	bool enable_signpost_wp_update_;
	int signpost_ids_[50];           // per-waypoint signpost id (-1 = none)
	double signpost_offsets_[50][2]; // per-waypoint offset_x, offset_y
	double signpost_min_count_;
	double signpost_min_close_count_;
	double signpost_close_dist_;
	std::map<int, SignpostTracker> signpost_trackers_;  // signpost_id -> tracker
	std::map<int, int> signpost_to_wp_;                 // signpost_id -> wp index

	/* formation add-on (optimizer/formation.h); inert unless formation/enable is set */
	formation::Config			formation_;
	std::vector<formation::Leg> formation_legs_;		// leg k ends at center waypoint k
	formation::Leg				formation_leg0_repeat_; // leg 0 from the 2nd lap on: last center waypoint -> first
	int							formation_slot_{-1};
	int							formation_round_{0};
	void						initFormation(ros::NodeHandle &nh);
	const formation::Leg	   &formationLeg(const int wp_id) const;
	void						formationNextRound();

	/* ROS utils */
	ros::NodeHandle node_;
	ros::Timer		exec_timer_, safety_timer_;
	ros::Subscriber waypoint_sub_, odom_sub_, trigger_sub_, broadcast_ploytraj_sub_, mandatory_stop_sub_, waypoint2_sub_;
	ros::Subscriber marker_detection_sub_;
	ros::Publisher	poly_traj_pub_, data_disp_pub_, broadcast_ploytraj_pub_, heartbeat_pub_, ground_height_pub_;


	ros::Publisher  next_wp_pub_;

	/* state machine functions */
	void										 execFSMCallback(const ros::TimerEvent &e);
	void										 changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call);
	void										 printFSMExecState();
	std::pair<int, EGOReplanFSM::FSM_EXEC_STATE> timesOfConsecutiveStateCalls();

	/* safety */
	void checkCollisionCallback(const ros::TimerEvent &e);
	bool callEmergencyStop(Eigen::Vector3d stop_pos);
	// Teammates' positions at ROS time t from their broadcast trajectories (grid map teammate filter)
	std::vector<Eigen::Vector3d> teammatesAt(double t) const;

	/* local planning */
	bool callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj);
	bool planFromGlobalTraj(const int trial_times = 1);
	bool planFromLocalTraj(const int trial_times = 1);

	/* global trajectory */
	void waypointCallback(const quadrotor_msgs::msg::GoalSet::SharedPtr &msg);
	void rviz_waypointCallback(const geometry_msgs::msg::PoseStamped::SharedPtr &msg);
	void rviz_waypoint2Callback(const geometry_msgs::msg::PointStamped::ConstPtr &msg);
	void readGivenWps();
	//bool planNextWaypoint(const Eigen::Vector3d next_wp);
	bool planNextWaypoint(const Eigen::Vector3d next_wp, bool flag_2replan = true); 
	bool mondifyInCollisionFinalGoal();

	/* input-output */
	void mandatoryStopCallback(const std_msgs::msg::Empty &msg);
	void odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg);
	void triggerCallback(const geometry_msgs::msg::PoseStamped::SharedPtr &msg);
	void RecvBroadcastMINCOTrajCallback(const traj_utils::msg::MINCOTraj::ConstSharedPtr &msg);
	void markerDetectionCallback(const std_msgs::msg::String::ConstPtr &msg);
	void polyTraj2ROSMsg(traj_utils::msg::PolyTraj &poly_msg, traj_utils::msg::MINCOTraj &MINCO_msg);

	/* ground height measurement */
	bool measureGroundHeight(double &height);

	int replan_fail_count_;
	bool need_hover_stop_;
	//const int MAX_REPLAN_FAIL_COUNT = 200; // 连续失败200次则触发悬停
	int max_replan_fail_count_;
	double goal_nearby_obstacle_radius_;
	double default_flight_height_;
	double max_flight_height_;
	double wp_z_reject_thresh_;
	double bfs_search_radius_;
	double ground_height_forward_dist_;
	int goal_nearby_n_dirs_;
	double bfs_safety_margin_scale_;

	void finishProcess();
};

} // namespace ego_planner

#endif