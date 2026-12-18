#ifndef __PX4CTRLFSM_H
#define __PX4CTRLFSM_H

#include "ros_compat.h"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <mavros_msgs/srv/set_mode.hpp>
#include <mavros_msgs/srv/command_long.hpp>
#include <mavros_msgs/srv/command_bool.hpp>

#include "input.h"
// #include "ThrustCurve.h"
#include "controller.h"

struct AutoTakeoffLand_t
{
	bool landed{true};
	ros::Time toggle_takeoff_land_time;
	std::pair<bool, ros::Time> delay_trigger{std::pair<bool, ros::Time>(false, ros::Time(0))};
	Eigen::Vector4d start_pose;
	
	static constexpr double MOTORS_SPEEDUP_TIME = 3.0; // motors idle running for 3 seconds before takeoff
	static constexpr double DELAY_TRIGGER_TIME = 2.0;  // Time to be delayed when reach at target height
};

class PX4CtrlFSM
{
public:
	Parameter_t &param;

	RC_Data_t rc_data;
	State_Data_t state_data;
	ExtendedState_Data_t extended_state_data;

	Odom_Data_t odom_data;
	Odom_Data_t px4_odom_data;
	// pi2-swarm 2026-12-10: low-pass state for the controller's feedback velocity (param vel_lpf_hz)
	Eigen::Vector3d vel_lpf_state{Eigen::Vector3d::Zero()};
	bool vel_lpf_init{false};
	ros::Time vel_lpf_last;
	EstimatorStatus_Data_t estimator_status_data;

	Imu_Data_t imu_data;
	Command_Data_t cmd_data;
	Battery_Data_t bat_data;
	Takeoff_Land_Data_t takeoff_land_data;
	Camera_Data_t camera_data;

	Controller &controller;

	rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr traj_start_trigger_pub;
	rclcpp::Publisher<mavros_msgs::msg::AttitudeTarget>::SharedPtr ctrl_FCU_pub;
	rclcpp::Publisher<quadrotor_msgs::msg::Px4ctrlDebug>::SharedPtr debug_pub; //debug
	rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr debug_position_cmd_pub; //PoseStamped
	// ROS 2 port: the original calls services synchronously from inside process(). In ROS 2 that
	// deadlocks if the response has to be delivered by the same executor, so the clients live on
	// a separate node that call_service() spins only while it waits (blocking, as in ROS 1).
	rclcpp::Node::SharedPtr srv_node;
	rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr set_FCU_mode_srv;
	rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arming_client_srv;
	rclcpp::Client<mavros_msgs::srv::CommandLong>::SharedPtr reboot_FCU_srv;

	template <typename SrvT>
	typename SrvT::Response::SharedPtr call_service(const typename rclcpp::Client<SrvT>::SharedPtr &cli,
													const typename SrvT::Request::SharedPtr &req,
													double timeout_s = 1.0)
	{
		if (!cli->wait_for_service(std::chrono::milliseconds(200)))
		{
			ROS_ERROR("[px4ctrl] service %s not available", cli->get_service_name());
			return nullptr;
		}
		auto fut = cli->async_send_request(req);
		if (rclcpp::spin_until_future_complete(srv_node, fut, std::chrono::duration<double>(timeout_s)) !=
			rclcpp::FutureReturnCode::SUCCESS)
		{
			cli->remove_pending_request(fut);
			ROS_ERROR("[px4ctrl] service %s timed out", cli->get_service_name());
			return nullptr;
		}
		return fut.get();
	}

	quadrotor_msgs::msg::Px4ctrlDebug debug_msg; //debug

	Eigen::Vector4d hover_pose;

			// 滤波器内部状态 (Filter States)
	Eigen::Vector3d filter_p; // 平滑后的位置
	Eigen::Vector3d filter_v; // 平滑后的速度
	Eigen::Vector3d filter_a; // 平滑后的加速度

	// 滤波参数 (Tuning Parameters)
	double time_const = 0.8; // 时间常数，越小响应越快（约等于0.1~0.5秒达到目标）
	double damp_ratio = 1.5; // 阻尼比，1.0为无超调

	
	ros::Time last_set_hover_pose_time;

	enum State_t
	{
		MANUAL_CTRL = 1, // px4ctrl is deactived. FCU is controled by the remote controller only
		AUTO_HOVER, // px4ctrl is actived, it will keep the drone hover from odom measurments while waiting for commands from PositionCommand topic.
		CMD_CTRL,	// px4ctrl is actived, and controling the drone.
		AUTO_TAKEOFF,
		AUTO_LAND
	};

	PX4CtrlFSM(Parameter_t &, Controller &);
	void process();
	bool rc_is_received(const ros::Time &now_time);
	bool cmd_is_received(const ros::Time &now_time);
	bool odom_is_received(const ros::Time &now_time);
	bool imu_is_received(const ros::Time &now_time);
	bool bat_is_received(const ros::Time &now_time);
	bool recv_new_odom();
	State_t get_state() { return state; }
	bool get_landed() { return takeoff_land.landed; }

private:
	State_t state; // Should only be changed in PX4CtrlFSM::process() function!
	AutoTakeoffLand_t takeoff_land;

	// ---- offboard-loss latch (pi1-swarm, 2026-11-23; NOT in aeromaze) ----
	// PX4 1.14 treats offboard loss (no setpoints for COM_OF_LOSS_T = 1 s) as a mode fallback that
	// is cancelled as soon as setpoints come back, and px4ctrl streams setpoints in every state.
	// So after a Pi/mavros/USB glitch the drone would resume OFFBOARD by itself, mid failsafe-land.
	// The latch makes the failsafe stick: once px4ctrl sees that it lost control (PX4 left OFFBOARD,
	// its own loop stalled, or /mavros/state went silent) it goes to MANUAL_CTRL and STOPS
	// publishing setpoints, so PX4's failsafe (COM_OBL_RC_ACT = 4, Land) continues. The pilot
	// re-engages with CH16 low->high (hover at the current position), or the latch clears once PX4
	// disarms after a latched (armed) landing.
	struct OffboardLatch_t
	{
		static constexpr double MAX_LOOP_GAP_S = 0.9;	   // PX4 drops OFFBOARD after COM_OF_LOSS_T = 1.0 s
		static constexpr double STATE_TIMEOUT_S = 2.5;	   // /mavros/state comes with the 1 Hz FCU HEARTBEAT
		static constexpr double REENGAGE_DELAY_S = 0.3;	   // stream setpoints first: PX4 rejects OFFBOARD without them
		bool latched{false};
		bool latched_armed{false}; // PX4 was armed when the latch fired
		bool offboard_seen{false}; // PX4 reported OFFBOARD since px4ctrl took control
		bool reengage_pending{false};
		ros::Time reengage_at;
		ros::Time last_cycle;	   // previous process() call
	} offb_latch;
	void check_offboard_latch(const ros::Time &now_time);

	// ---- feedback velocity source (pi2-swarm 2026-12-10, param vel_from_fcu) ----
	// lio (/Odometry_hf) velocity lags the FCU IMU/EKF by ~200 ms at 0.2-1.2 Hz (12-10 log10), which
	// leaves the px4ctrl z loop ~10 deg of phase margin (height bobbing at ~0.6 Hz). The EKF velocity
	// (/mavros/local_position/odom, 30 Hz, ~5 ms transport) is IMU-driven and anchored to lio by the EV
	// fusion. Position stays lio. If the EKF velocity looks wrong, px4ctrl uses lio again, latched
	// until MANUAL_CTRL so the source cannot flap in flight.
	struct FcuVel_t
	{
		// The last EKF sample is held between messages (30 Hz; 12-10 bag: p99 gap 37 ms, max 90 ms).
		static constexpr double MAX_AGE_S = 0.30;		  // EKF odom older than this: stale
		static constexpr double STATUS_MAX_AGE_S = 1.0;   // /mavros/estimator_status comes at ~5 Hz (max gap 0.31 s)
		static constexpr double MAX_POS_DIFF_M = 0.5;	  // EKF vs lio position (12-10 log10 flight: max 0.15)
		static constexpr double MAX_YAW_DIFF_DEG = 10.0;  // EKF vs lio heading (12-10: max 1.8, also in a 300 deg/s spin)
		static constexpr double MAX_VEL_DIFF_MS = 1.0;	  // |EKF - lio| velocity after a 1 Hz low-pass (12-10: max 0.58)
		static constexpr double VEL_DIFF_LPF_HZ = 1.0;
		static constexpr double DEBOUNCE_S = 0.3;		  // flag/position/yaw/velocity checks must fail this long
		bool fallback{false};		 // latched: using lio until the next MANUAL_CTRL
		bool using_fcu{false};		 // source used in the last cycle
		bool healthy{false};		 // result of the last check (gates AUTO_TAKEOFF / AUTO_HOVER entry)
		std::string why{"not checked yet"};
		Eigen::Vector3d vdiff_lpf{Eigen::Vector3d::Zero()};
		bool vdiff_init{false};
		ros::Time vdiff_last;
		ros::Time bad_since;		 // first cycle of the current run of failed debounced checks (0 = none)
	} fcu_vel;
	// true if the EKF velocity may be used now; why = reason otherwise. Updates the debounce/LPF state:
	// call once per cycle (select_feedback_velocity does).
	bool fcu_vel_check(const ros::Time &now_time, std::string &why);
	Eigen::Vector3d select_feedback_velocity(const ros::Time &now_time);

	// ---- control related ----
	Desired_State_t get_hover_des();
	Desired_State_t get_cmd_des();

	// ---- auto takeoff/land ----
	void motors_idling(const Imu_Data_t &imu, Controller_Output_t &u);
	void land_detector(const State_t state, const Desired_State_t &des, const Odom_Data_t &odom); // Detect landing 
	void set_start_pose_for_takeoff_land(const Odom_Data_t &odom);
	Desired_State_t get_rotor_speed_up_des(const ros::Time now);
	Desired_State_t get_takeoff_land_des(const double speed);

	// ---- tools ----
	void set_hov_with_odom();
	void set_hov_with_rc();

	bool toggle_offboard_mode(bool on_off); // It will only try to toggle once, so not blocked.
	bool toggle_arm_disarm(bool arm); // It will only try to toggle once, so not blocked.
	void reboot_FCU();

	void publish_bodyrate_ctrl(const Controller_Output_t &u, const ros::Time &stamp);
	void publish_attitude_ctrl(const Controller_Output_t &u, const ros::Time &stamp);
	void publish_trigger(const nav_msgs::msg::Odometry &odom_msg);
};

#endif