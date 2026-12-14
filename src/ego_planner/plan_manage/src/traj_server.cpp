#include <nav_msgs/msg/odometry.hpp>
#include <traj_utils/msg/poly_traj.hpp>
#include <optimizer/poly_traj_utils.hpp>
#include <quadrotor_msgs/msg/position_command.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float64.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <ros1_compat/ros.h>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <mavros_msgs/msg/position_target.hpp>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <geometry_msgs/msg/twist.hpp>

using namespace Eigen;

ros::Publisher pos_cmd_pub;
ros::Publisher debug_pos_cmd_pub, debug_vel_cmd_pub;

quadrotor_msgs::msg::PositionCommand cmd;
mavros_msgs::msg::PositionTarget target;
// double pos_gain[3] = {0, 0, 0};
// double vel_gain[3] = {0, 0, 0};

#define FLIP_YAW_AT_END			  0
#define TURN_YAW_TO_CENTER_AT_END 0

bool									 receive_traj_ = false;
boost::shared_ptr<poly_traj::Trajectory> traj_;
double									 traj_duration_;
ros::Time								 start_time_;
int										 traj_id_;
ros::Time								 heartbeat_time_(0);
Eigen::Vector3d							 last_pos_;


Eigen::Vector3d next_wp_(0, 0, 0);
bool have_next_wp_ = false;
bool enable_anticipatory_yaw_ = false;

double target_yaw_ = 0.0;
double wp_lookahead_time_ = 2.0;
bool have_yaw_cmd_ = false;
Eigen::Vector3d wp_pos_(0, 0, 0);

// yaw control
double last_yaw_, last_yawdot_, slowly_flip_yaw_target_, slowly_turn_to_center_target_;
double time_forward_;

// ---- fsm_safmc_swarm (its plan.md section 8): a heading from the explorer ------------------------
// While a wanted heading keeps arriving, it replaces "face the velocity", and after a trajectory ends
// the position is held so that the drone can turn on the spot. With none arriving (preset waypoint
// flights) traj_server behaves as before.
double ext_yaw_ = 0.0, ext_yaw_timeout_ = 0.5, ext_yaw_rate_ = 45.0, ext_yaw_from_travel_ = 100.0;
double hold_max_error_ = 0.5, odom_yaw_ = 0.0;
ros::Time ext_yaw_time_(0), odom_time_(0);
Eigen::Vector3d odom_pos_(0, 0, 0), hold_pos_(0, 0, 0);
bool holding_ = false, have_cmd_ = false;
bool ext_led_ = false;   // the explorer has steered the heading of the motion now being flown

double wrapYaw(double a) { return std::atan2(std::sin(a), std::cos(a)); }

void extYawCallback(const std_msgs::msg::Float64::ConstSharedPtr &msg) {
	if (!std::isfinite(msg->data)) return;
	ext_yaw_      = msg->data;
	ext_yaw_time_ = ros::Time::now();
}

void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg) {
	const auto &p = msg->pose.pose.position;
	const auto &q = msg->pose.pose.orientation;
	odom_pos_     = Eigen::Vector3d(p.x, p.y, p.z);
	odom_yaw_     = std::atan2(2.0 * (q.x * q.y + q.z * q.w), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
	odom_time_    = ros::Time::now();
}

// One step toward the wanted heading. While moving, never further than ext_yaw_from_travel_ from the
// direction actually flown: the tilted LiDAR cannot see obstacles at its own height behind it.
std::pair<double, double> followYaw(double wanted, const Eigen::Vector3d &vel, double dt) {
	if (vel.head<2>().norm() > 0.2) {
		const double travel = std::atan2(vel(1), vel(0));
		const double limit  = ext_yaw_from_travel_ * M_PI / 180.0;
		wanted = travel + std::max(-limit, std::min(limit, wrapYaw(wanted - travel)));
	}
	const double step = ext_yaw_rate_ * M_PI / 180.0 * dt;
	const double d    = std::max(-step, std::min(step, wrapYaw(wanted - last_yaw_)));
	last_yaw_         = wrapYaw(last_yaw_ + d);
	last_yawdot_      = d / dt;
	return std::make_pair(last_yaw_, last_yawdot_);
}

void heartbeatCallback(std_msgs::msg::Empty::SharedPtr msg) {
	heartbeat_time_ = ros::Time::now();
}


void nextWpCallback(const geometry_msgs::msg::Twist::ConstSharedPtr &msg) {
    wp_pos_(0) = msg->linear.x;
    wp_pos_(1) = msg->linear.y;
    wp_pos_(2) = msg->linear.z;
    target_yaw_ = msg->angular.x;
    wp_lookahead_time_ = msg->angular.y;
    have_yaw_cmd_ = (msg->angular.z >= 0);
	ROS_INFO("Received wp cmd: pos=(%.2f,%.2f,%.2f), yaw=%.2f rad, lookahead=%.2f s, wp_id=%d",
	         wp_pos_(0), wp_pos_(1), wp_pos_(2), target_yaw_, wp_lookahead_time_, (int)msg->angular.z);
}

void polyTrajCallback(traj_utils::msg::PolyTraj::SharedPtr msg) {
	if (msg->order != 5) {
		ROS_ERROR("[traj_server] Only support trajectory order equals 5 now!");
		return;
	}
	if (msg->duration.size() * (msg->order + 1) != msg->coef_x.size()) {
		ROS_ERROR("[traj_server] WRONG trajectory parameters, ");
		return;
	}

	int									   piece_nums = msg->duration.size();
	std::vector<double>					   dura(piece_nums);
	std::vector<poly_traj::CoefficientMat> cMats(piece_nums);
	for (int i = 0; i < piece_nums; ++i) {
		int i6 = i * 6;
		cMats[i].row(0) << msg->coef_x[i6 + 0], msg->coef_x[i6 + 1], msg->coef_x[i6 + 2], msg->coef_x[i6 + 3],
			msg->coef_x[i6 + 4], msg->coef_x[i6 + 5];
		cMats[i].row(1) << msg->coef_y[i6 + 0], msg->coef_y[i6 + 1], msg->coef_y[i6 + 2], msg->coef_y[i6 + 3],
			msg->coef_y[i6 + 4], msg->coef_y[i6 + 5];
		cMats[i].row(2) << msg->coef_z[i6 + 0], msg->coef_z[i6 + 1], msg->coef_z[i6 + 2], msg->coef_z[i6 + 3],
			msg->coef_z[i6 + 4], msg->coef_z[i6 + 5];

		dura[i] = msg->duration[i];
	}

	traj_.reset(new poly_traj::Trajectory(dura, cMats));

	start_time_	   = msg->start_time;
	traj_duration_ = traj_->getTotalDuration();
	traj_id_	   = msg->traj_id;

	receive_traj_ = true;
}

std::pair<double, double> calculate_yaw(double t_cur, Eigen::Vector3d &pos, double dt) {
	//constexpr double		  YAW_DOT_MAX_PER_SEC	  = 2 * M_PI;
	//constexpr double		  YAW_DOT_DOT_MAX_PER_SEC = 5 * M_PI;
	constexpr double		  YAW_DOT_MAX_PER_SEC	  = M_PI * 1.0;
	constexpr double		  YAW_DOT_DOT_MAX_PER_SEC = M_PI * 2.0;
	std::pair<double, double> yaw_yawdot(0, 0);


	double yaw_temp;

	// 基于实际距离和速度估算到达航点的时间
	double dist_to_wp = (wp_pos_ - pos).norm();
	Eigen::Vector3d vel_now = (t_cur < traj_duration_) ? traj_->getVel(t_cur) : Eigen::Vector3d::Zero();
	double speed = vel_now.norm();
	double est_time_to_wp = dist_to_wp / std::max(speed, 0.3);

	if (enable_anticipatory_yaw_ && have_yaw_cmd_ && est_time_to_wp < wp_lookahead_time_) {
		// 预瞄模式：基于到航点的实际距离/速度，提前转向目标 yaw
		yaw_temp = target_yaw_;
		ROS_INFO_THROTTLE(0.5, "[Anticipatory Yaw] ACTIVE: wp_pos=(%.2f,%.2f,%.2f), dist=%.2f m, speed=%.2f m/s, est_time=%.2f s, lookahead=%.2f s, target_yaw=%.2f rad, cur_yaw=%.2f rad",
		                  wp_pos_(0), wp_pos_(1), wp_pos_(2), dist_to_wp, speed, est_time_to_wp, wp_lookahead_time_, target_yaw_, last_yaw_);
	} else {
		// 常规前馈跟随模式
		Eigen::Vector3d dir = t_cur + time_forward_ <= traj_duration_
								? traj_->getPos(t_cur + time_forward_) - pos
								: traj_->getPos(traj_duration_) - pos;
		yaw_temp = dir.norm() > 0.1 ? atan2(dir(1), dir(0)) : last_yaw_;
		ROS_INFO_THROTTLE(0.5, "[Yaw Tracking] cur_yaw=%.2f rad, yaw_temp=%.2f rad", last_yaw_, yaw_temp);
	}

	double yawdot = 0;
	double d_yaw  = yaw_temp - last_yaw_;
	if (d_yaw >= M_PI) {
		d_yaw -= 2 * M_PI;
	}
	if (d_yaw <= -M_PI) {
		d_yaw += 2 * M_PI;
	}

	const double YDM  = d_yaw >= 0 ? YAW_DOT_MAX_PER_SEC : -YAW_DOT_MAX_PER_SEC;
	const double YDDM = d_yaw >= 0 ? YAW_DOT_DOT_MAX_PER_SEC : -YAW_DOT_DOT_MAX_PER_SEC;
	double		 d_yaw_max;
	if (fabs(last_yawdot_ + dt * YDDM) <= fabs(YDM)) {
		// yawdot = last_yawdot_ + dt * YDDM;
		d_yaw_max = last_yawdot_ * dt + 0.5 * YDDM * dt * dt;
	} else {
		// yawdot = YDM;
		double t1 = std::max(0.0, (YDM - last_yawdot_) / YDDM);
		//double t1 = (YDM - last_yawdot_) / YDDM;
		d_yaw_max = ((dt - t1) + dt) * (YDM - last_yawdot_) / 2.0;
	}

	if (fabs(d_yaw) > fabs(d_yaw_max)) {
		d_yaw = d_yaw_max;
	}
	yawdot = d_yaw / dt;

	double yaw = last_yaw_ + d_yaw;
	if (yaw > M_PI)
		yaw -= 2 * M_PI;
	if (yaw < -M_PI)
		yaw += 2 * M_PI;
	yaw_yawdot.first  = yaw;
	yaw_yawdot.second = yawdot;

	last_yaw_	 = yaw_yawdot.first;
	last_yawdot_ = yaw_yawdot.second;

	//#yaw_yawdot.second = yaw_temp;

	return yaw_yawdot;
}

void publish_cmd(Vector3d p, Vector3d v, Vector3d a, Vector3d j, double y, double yd) {

	cmd.header.stamp	= ros::Time::now();
	// ROS_WARN("ros time: %f", ros::Time(cmd.header.stamp).toSec());

	cmd.header.frame_id = "map";
	cmd.trajectory_flag = quadrotor_msgs::msg::PositionCommand::TRAJECTORY_STATUS_READY;
	cmd.trajectory_id	= traj_id_;

	cmd.position.x	   = p(0);
	cmd.position.y	   = p(1);
	cmd.position.z	   = p(2);
	cmd.velocity.x	   = v(0);
	cmd.velocity.y	   = v(1);
	cmd.velocity.z	   = v(2);
	cmd.acceleration.x = a(0);
	cmd.acceleration.y = a(1);
	cmd.acceleration.z = a(2);
	cmd.jerk.x		   = j(0);
	cmd.jerk.y		   = j(1);
	cmd.jerk.z		   = j(2);
	cmd.yaw			   = y;
	cmd.yaw_dot		   = yd;
	pos_cmd_pub.publish(cmd);
	have_cmd_ = true;


	

	last_pos_ = p;
	//ROS_INFO_THROTTLE(1, "\033[42m publish position cmd \033[0m");

	geometry_msgs::msg::PointStamped debug_pos_cmd, debug_vel_cmd;
	debug_pos_cmd.header.stamp	  = ros::Time::now();
	debug_pos_cmd.header.frame_id = "map";
	debug_pos_cmd.point.x		  = p(0);
	debug_pos_cmd.point.y		  = p(1);
	debug_pos_cmd.point.z		  = p(2);
	debug_pos_cmd_pub.publish(debug_pos_cmd);

	debug_vel_cmd.header.stamp	  = ros::Time::now();
	debug_vel_cmd.header.frame_id = "map";
	debug_vel_cmd.point.x		  = v(0);
	debug_vel_cmd.point.y		  = v(1);
	debug_vel_cmd.point.z		  = v(2);
	debug_vel_cmd_pub.publish(debug_vel_cmd);
}

// Stay at the end of the last trajectory (or, before the first one, where the drone is) and turn.
void holdPosition(const ros::Time &now, double dt) {
	if ((now - heartbeat_time_).toSec() > 0.5 || (now - odom_time_).toSec() > 0.2) {
		holding_ = false;
		return;
	}
	if (!holding_) {
		holding_  = true;
		hold_pos_ = have_cmd_ ? last_pos_ : odom_pos_;
		last_yaw_ = odom_yaw_;
	}
	// Never ask for a jump: a drone that is no longer near the held point (flown by hand meanwhile)
	// is held where it is now.
	if ((odom_pos_ - hold_pos_).norm() > hold_max_error_) {
		hold_pos_ = odom_pos_;
		last_yaw_ = odom_yaw_;
	}
	const auto yaw = followYaw(ext_yaw_, Eigen::Vector3d::Zero(), dt);
	publish_cmd(hold_pos_, Vector3d::Zero(), Vector3d::Zero(), Vector3d::Zero(), yaw.first, yaw.second);
}

void cmdCallback(const ros::TimerEvent &e) {
	/* no publishing before receive traj_ and have heartbeat */
	if (heartbeat_time_.toSec() <= 1e-5) {
		// ROS_ERROR_ONCE("[traj_server] No heartbeat from the planner received");
		return;
	}
	ros::Time time_now = ros::Time::now();
	static ros::Time time_last = ros::Time::now();
	double dt = (time_now - time_last).toSec();
	time_last = time_now;
	if (dt > 0.05 || dt <= 0.0) {
        dt = 0.01; 
    }
	const bool ext = ext_yaw_time_.toSec() > 0.0 && (time_now - ext_yaw_time_).toSec() < ext_yaw_timeout_;

	if (!receive_traj_) {
		if (ext)
			holdPosition(time_now, dt);
		else
			holding_ = false;
		return;
	}

	if ((time_now - heartbeat_time_).toSec() > 0.5) {
		ROS_ERROR("[traj_server] Lost heartbeat from the planner, is it dead?");

		receive_traj_ = false;
		publish_cmd(last_pos_, Vector3d::Zero(), Vector3d::Zero(), Vector3d::Zero(), last_yaw_, 0);
	}

	double t_cur = (time_now - start_time_).toSec();

	Eigen::Vector3d pos(Eigen::Vector3d::Zero()), vel(Eigen::Vector3d::Zero()), acc(Eigen::Vector3d::Zero()),
		jer(Eigen::Vector3d::Zero());
	std::pair<double, double> yaw_yawdot(0, 0);

	//static ros::Time time_last = ros::Time::now();
#if FLIP_YAW_AT_END or TURN_YAW_TO_CENTER_AT_END
	static bool finished = false;
#endif
	if (t_cur < traj_duration_ && t_cur >= 0.0) {
		pos = traj_->getPos(t_cur);
		vel = traj_->getVel(t_cur);
		acc = traj_->getAcc(t_cur);
		jer = traj_->getJer(t_cur);

		/*** calculate yaw ***/
		holding_   = false;
		// If the explorer goes quiet ("stop") while a path is still being flown, keep its last heading to
		// the end: the own heading below may turn at up to 180 deg/s.
		ext_led_   = ext_led_ || ext;
		yaw_yawdot = ext_led_ ? followYaw(ext_yaw_, vel, dt) : calculate_yaw(t_cur, pos, dt);
		/*** calculate yaw ***/

		//time_last = time_now;
		last_yaw_ = yaw_yawdot.first;
		last_pos_ = pos;

		slowly_flip_yaw_target_ = yaw_yawdot.first + M_PI;
		if (slowly_flip_yaw_target_ > M_PI)
			slowly_flip_yaw_target_ -= 2 * M_PI;
		if (slowly_flip_yaw_target_ < -M_PI)
			slowly_flip_yaw_target_ += 2 * M_PI;
		constexpr double CENTER[2]	  = {0.0, 0.0};
		slowly_turn_to_center_target_ = atan2(CENTER[1] - pos(1), CENTER[0] - pos(0));

		// publish
		publish_cmd(pos, vel, acc, jer, yaw_yawdot.first, yaw_yawdot.second);
		ROS_INFO_THROTTLE(2.0, "[Traj Server] Executing... Pos=(%.2f, %.2f, %.2f), Vel_norm=%.2f, Yaw=%.2f rad", 
                  pos(0), pos(1), pos(2), vel.norm(), yaw_yawdot.first);
				  
#if FLIP_YAW_AT_END or TURN_YAW_TO_CENTER_AT_END
		finished = false;
#endif
	}

#if FLIP_YAW_AT_END
	else if (t_cur >= traj_duration_) {
		if (finished)
			return;

		/* hover when finished traj_ */
		pos = traj_->getPos(traj_duration_);
		vel.setZero();
		acc.setZero();
		jer.setZero();

		if (slowly_flip_yaw_target_ > 0) {
			last_yaw_ += (time_now - time_last).toSec() * M_PI / 2;
			yaw_yawdot.second = M_PI / 2;
			if (last_yaw_ >= slowly_flip_yaw_target_) {
				finished = true;
			}
		} else {
			last_yaw_ -= (time_now - time_last).toSec() * M_PI / 2;
			yaw_yawdot.second = -M_PI / 2;
			if (last_yaw_ <= slowly_flip_yaw_target_) {
				finished = true;
			}
		}

		yaw_yawdot.first = last_yaw_;
		time_last		 = time_now;

		publish_cmd(pos, vel, acc, jer, yaw_yawdot.first, yaw_yawdot.second);
	}
#endif

#if TURN_YAW_TO_CENTER_AT_END
	else if (t_cur >= traj_duration_) {
		if (finished)
			return;

		/* hover when finished traj_ */
		pos = traj_->getPos(traj_duration_);
		vel.setZero();
		acc.setZero();
		jer.setZero();

		double d_yaw = last_yaw_ - slowly_turn_to_center_target_;
		if (d_yaw >= M_PI) {
			last_yaw_ += (time_now - time_last).toSec() * M_PI / 2;
			yaw_yawdot.second = M_PI / 2;
			if (last_yaw_ > M_PI)
				last_yaw_ -= 2 * M_PI;
		} else if (d_yaw <= -M_PI) {
			last_yaw_ -= (time_now - time_last).toSec() * M_PI / 2;
			yaw_yawdot.second = -M_PI / 2;
			if (last_yaw_ < -M_PI)
				last_yaw_ += 2 * M_PI;
		} else if (d_yaw >= 0) {
			last_yaw_ -= (time_now - time_last).toSec() * M_PI / 2;
			yaw_yawdot.second = -M_PI / 2;
			if (last_yaw_ <= slowly_turn_to_center_target_)
				finished = true;
		} else {
			last_yaw_ += (time_now - time_last).toSec() * M_PI / 2;
			yaw_yawdot.second = M_PI / 2;
			if (last_yaw_ >= slowly_turn_to_center_target_)
				finished = true;
		}

		yaw_yawdot.first = last_yaw_;
		time_last		 = time_now;

		publish_cmd(pos, vel, acc, jer, yaw_yawdot.first, yaw_yawdot.second);
	}
#endif

	if (!(t_cur < traj_duration_ && t_cur >= 0.0))
		ext_led_ = false;
	if (ext && !(t_cur < traj_duration_ && t_cur >= 0.0))
		holdPosition(time_now, dt);
	else if (!ext)
		holding_ = false;
}

int main(int argc, char **argv) {
	ros::init(argc, argv, "traj_server");
	// ros::NodeHandle node;
	ros::NodeHandle nh("~");

	ros::Subscriber poly_traj_sub = nh.subscribe("planning/trajectory", 10, polyTrajCallback);
	ros::Subscriber heartbeat_sub = nh.subscribe("heartbeat", 10, heartbeatCallback);


	ros::Subscriber next_wp_sub = nh.subscribe("planning/next_waypoint", 10, nextWpCallback);

	// pos_cmd_pub		  = nh.advertise<quadrotor_msgs::msg::PositionCommand>("/planning/pos_cmd", 50);
	// pos_cmd_pub = nh.advertise<mavros_msgs::msg::PositionTarget>("/position_cmd", 50);
	pos_cmd_pub = nh.advertise<quadrotor_msgs::msg::PositionCommand>("/position_cmd", 50);

	debug_pos_cmd_pub = nh.advertise<geometry_msgs::msg::PointStamped>("/debug_pos_cmd", 50);
	debug_vel_cmd_pub = nh.advertise<geometry_msgs::msg::PointStamped>("/debug_vel_cmd", 50);

	ros::Timer cmd_timer = nh.createTimer(ros::Duration(0.005), cmdCallback);

	std::string ext_yaw_topic, odom_topic;
	nh.param("traj_server/external_yaw_topic", ext_yaw_topic, std::string("/fsm_safmc/yaw_ref"));
	nh.param("traj_server/external_yaw_timeout", ext_yaw_timeout_, 0.5);
	nh.param("traj_server/external_yaw_rate", ext_yaw_rate_, 45.0);
	nh.param("traj_server/external_yaw_from_travel", ext_yaw_from_travel_, 100.0);
	nh.param("traj_server/hold_max_error", hold_max_error_, 0.5);
	nh.param("traj_server/odom_topic", odom_topic, std::string("/Odometry_hf"));
	ros::Subscriber ext_yaw_sub = nh.subscribe(ext_yaw_topic, 5, extYawCallback);
	ros::Subscriber odom_sub = nh.subscribe(odom_topic, 5, odomCallback);

	nh.param("traj_server/time_forward", time_forward_, -1.0);
	nh.param("traj_server/enable_anticipatory_yaw", enable_anticipatory_yaw_, false);


	ROS_INFO("Loaded time_forward: %f", time_forward_);
	ROS_INFO("Loaded enable_anticipatory_yaw: %s", enable_anticipatory_yaw_ ? "true" : "false");


	last_yaw_	 = 0.0;
	last_yawdot_ = 0.0;

	ros::Duration(1.0).sleep();

	ROS_INFO("[Traj server]: ready.");

	ros::spin();

	return 0;
}
