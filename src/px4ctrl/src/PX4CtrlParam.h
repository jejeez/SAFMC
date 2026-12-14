#ifndef __PX4CTRLPARAM_H
#define __PX4CTRLPARAM_H

#include "ros_compat.h"

class Parameter_t
{
public:
	struct Gain
	{
		double Kp0, Kp1, Kp2;
		double Kv0, Kv1, Kv2;
		double Kvi0, Kvi1, Kvi2;
		double Kvd0, Kvd1, Kvd2;
		double KAngR, KAngP, KAngY;
	};
	struct ESOControl
	{
		bool enable;
		double omega;
		double limit_xy;
		double limit_z;
	};
	struct FeedForward
	{
		double max_acc_x_error;
		double max_acc_y_error;
		double max_acc_z_error;
		double max_vel_x_error;
		double max_vel_y_error;
		double max_vel_z_error;
	};

	struct RotorDrag
	{
		double x, y, z;
		double k_thrust_horz;
	};

	struct MsgTimeout
	{
		double odom;
		double rc;
		double cmd;
		double imu;
		double bat;
	};

	struct ThrustMapping
	{
		bool print_val;
		double K1;
		double K2;
		double K3;
		bool accurate_thrust_model;
		double hover_percentage;
		bool noisy_imu;
		double rho2; // RLS forgetting factor of the hover-thrust estimator (upstream const 0.998)
	};

	struct RCReverse
	{
		bool roll;
		bool pitch;
		bool yaw;
		bool throttle;
	};

	struct RCChannel
	{
		int mode; // 1-based RC channel of the AUTO_HOVER switch
		int gear; // 1-based RC channel of the command (CMD_CTRL) switch
	};

	struct AutoTakeoffLand
	{
		bool enable;
		bool enable_auto_arm;
		bool no_RC;
		double height;
		double speed;
	};

	Gain gain;
	RotorDrag rt_drag;
	MsgTimeout msg_timeout;
	RCReverse rc_reverse;
	RCChannel rc_channel;
	ThrustMapping thr_map;
	AutoTakeoffLand takeoff_land;
	ESOControl eso_control;
	FeedForward feed_forward;

	int pose_solver;
	double mass;
	double gra;
	double max_angle;
	double ctrl_freq_max;
	double max_manual_vel;
	double low_voltage;
	double vel_lpf_hz; // first-order low-pass on the feedback velocity, Hz (0 = off)
	bool vel_from_fcu; // pi2-swarm 2026-12-10: feedback velocity from the FCU EKF (/mavros/local_position/odom), lio as fallback

	// bool print_dbg;

	Parameter_t();
	void config_from_ros_handle(const rclcpp::Node::SharedPtr &nh);
	void config_full_thrust(double hov);

private:
	// Every parameter is essential, as in the original: abort if the yaml lacks it.
	template <typename TVal>
	void read_essential_param(const rclcpp::Node::SharedPtr &nh, std::string name, TVal &val)
	{
		for (auto &c : name)
			if (c == '/')
				c = '.';
		rcl_interfaces::msg::ParameterDescriptor d;
		d.dynamic_typing = true;   // yaml "80" (int) for a double, as ROS 1 allowed
		if (!nh->has_parameter(name))
			nh->declare_parameter(name, rclcpp::ParameterValue(), d);
		rclcpp::Parameter p;
		if (!nh->get_parameter(name, p) || p.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET)
		{
			ROS_ERROR_STREAM("Read param: " << name << " failed.");
			ROS_BREAK();
		}
		if constexpr (std::is_same<TVal, double>::value)
			val = (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) ? static_cast<double>(p.as_int()) : p.as_double();
		else if constexpr (std::is_same<TVal, int>::value)
			val = static_cast<int>(p.as_int());
		else
			val = p.get_value<TVal>();
	};
};

#endif