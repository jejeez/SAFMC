#include "PX4CtrlFSM.h"
#include <uav_utils/converters.h>
#include <algorithm>

using namespace std;
using namespace uav_utils;

PX4CtrlFSM::PX4CtrlFSM(Parameter_t &param_, Controller &controller_) : param(param_), controller(controller_) /*, thrust_curve(thrust_curve_)*/
{
	state = MANUAL_CTRL;
	hover_pose.setZero();
}

/* 
        Finite State Machine

	      system start
	            |
	            |
	            v
	----- > MANUAL_CTRL <-----------------
	|         ^   |    \                 |
	|         |   |     \                |
	|         |   |      > AUTO_TAKEOFF  |
	|         |   |        /             |
	|         |   |       /              |
	|         |   |      /               |
	|         |   v     /                |
	|       AUTO_HOVER <                 |
	|         ^   |  \  \                |
	|         |   |   \  \               |
	|         |	  |    > AUTO_LAND -------
	|         |   |
	|         |   v
	-------- CMD_CTRL

*/

void PX4CtrlFSM::process()
{

	ros::Time now_time = ros::Time::now();
	ros::Time now_time_Odom = odom_data.rcv_stamp;
	Controller_Output_t u;
	Desired_State_t des(odom_data);
	bool rotor_low_speed_during_land = false;

	// STEP0: offboard-loss latch (may switch state to MANUAL_CTRL and stop the setpoint stream)
	check_offboard_latch(now_time);

	// STEP1: state machine runs
	switch (state)
	{
	case MANUAL_CTRL:
	{

		//ROS_INFO_THROTTLE(1.0, "MANUAL_CTRL");
		if (rc_data.enter_hover_mode && offb_latch.latched) // CH16 low->high after a latch
		{
			// Resume the setpoint stream (holding the current position) and enter AUTO_HOVER
			// REENGAGE_DELAY_S later: PX4 only accepts OFFBOARD while setpoints are arriving.
			offb_latch.latched = false;
			offb_latch.reengage_pending = true;
			offb_latch.reengage_at = now_time + ros::Duration(OffboardLatch_t::REENGAGE_DELAY_S);
			set_hov_with_odom();
			ROS_WARN("[px4ctrl] OFFBOARD LATCH cleared by CH16: setpoints resume, AUTO_HOVER in %.1f s",
					 OffboardLatch_t::REENGAGE_DELAY_S);
		}
		else if (rc_data.enter_hover_mode ||
				 (offb_latch.reengage_pending && now_time >= offb_latch.reengage_at)) // Try to jump to AUTO_HOVER
		{
			offb_latch.reengage_pending = false;
			if (!rc_data.is_hover_mode)
			{
				ROS_WARN("[px4ctrl] Re-engage cancelled: CH16 is low again.");
				break;
			}
			if (!odom_is_received(now_time))
			{
				ROS_ERROR("[px4ctrl] Reject AUTO_HOVER(L2). No odom!");
				break;
			}
			if (cmd_is_received(now_time))
			{
				ROS_ERROR("[px4ctrl] Reject AUTO_HOVER(L2). You are sending commands before toggling into AUTO_HOVER, which is not allowed. Stop sending commands now!");
				break;
			}
			if (odom_data.v.norm() > 3.0)
			{
				ROS_ERROR("[px4ctrl] Reject AUTO_HOVER(L2). Odom_Vel=%fm/s, which seems that the locolization module goes wrong!", odom_data.v.norm());
				break;
			}
			if (param.vel_from_fcu && !fcu_vel.healthy)
			{
				ROS_ERROR("[px4ctrl] Reject AUTO_HOVER(L2). vel_from_fcu: FCU EKF velocity not usable (%s). Fix it, or set vel_from_fcu false.", fcu_vel.why.c_str());
				break;
			}

			state = AUTO_HOVER;
			controller.resetThrustMapping();
			set_hov_with_odom();
			toggle_offboard_mode(true);

			ROS_INFO("\033[32m[px4ctrl] MANUAL_CTRL(L1) --> AUTO_HOVER(L2)\033[32m");
		}
		else if (param.takeoff_land.enable && takeoff_land_data.triggered && takeoff_land_data.takeoff_land_cmd == quadrotor_msgs::msg::TakeoffLand::TAKEOFF) // Try to jump to AUTO_TAKEOFF
		{
			if (offb_latch.latched || offb_latch.reengage_pending)
			{
				// No setpoint stream while latched, so PX4 would refuse OFFBOARD while auto-arm still arms.
				ROS_ERROR("[px4ctrl] Reject AUTO_TAKEOFF. OFFBOARD latch is active: disarm (clears it) or flip CH16 low->high first.");
				break;
			}
			if (!odom_is_received(now_time))
			{
				ROS_ERROR("[px4ctrl] Reject AUTO_TAKEOFF. No odom!");
				break;
			}
			if (cmd_is_received(now_time))
			{
				ROS_ERROR("[px4ctrl] Reject AUTO_TAKEOFF. You are sending commands before toggling into AUTO_TAKEOFF, which is not allowed. Stop sending commands now!");
				break;
			}
			if (odom_data.v.norm() > 0.1)
			{
				ROS_ERROR("[px4ctrl] Reject AUTO_TAKEOFF. Odom_Vel=%fm/s, non-static takeoff is not allowed!", odom_data.v.norm());
				break;
			}
			if (!get_landed())
			{
				ROS_ERROR("[px4ctrl] Reject AUTO_TAKEOFF. land detector says that the drone is not landed now!");
				break;
			}
			if (param.vel_from_fcu && !fcu_vel.healthy)
			{
				ROS_ERROR("[px4ctrl] Reject AUTO_TAKEOFF. vel_from_fcu: FCU EKF velocity not usable (%s). Fix it, or set vel_from_fcu false.", fcu_vel.why.c_str());
				break;
			}
			if (rc_is_received(now_time)) // Check this only if RC is connected.
			{
				
				if (!rc_data.is_hover_mode || !rc_data.is_command_mode || !rc_data.check_centered())
				{
					//std:: cout << " rc_data.is_hover_mode = " << rc_data.is_hover_mode << std::endl;
					//std:: cout << " rc_data.is_command_mode = " << rc_data.is_command_mode << std::endl;
					ROS_ERROR("[px4ctrl] Reject AUTO_TAKEOFF. If you have your RC connected, keep its switches at \"auto hover\" and \"command control\" states, and all sticks at the center, then takeoff again.");
					while (ros::ok())
					{
						ros::Duration(0.01).sleep();
						ros::spinOnce();
						if (rc_data.is_hover_mode && rc_data.is_command_mode && rc_data.check_centered())
						{
							ROS_INFO("\033[32m[px4ctrl] OK, you can takeoff again.\033[32m");
							break;
						}
					}
					break;
				}
			}

			state = AUTO_TAKEOFF;
			controller.resetThrustMapping();
			set_start_pose_for_takeoff_land(odom_data);
			toggle_offboard_mode(true);				  // toggle on offboard before arm
			for (int i = 0; i < 10 && ros::ok(); ++i) // wait for 0.1 seconds to allow mode change by FMU // mark
			{
				ros::Duration(0.01).sleep();
				ros::spinOnce();
			}
			if (param.takeoff_land.enable_auto_arm)
			{
				toggle_arm_disarm(true);
			}
			takeoff_land.toggle_takeoff_land_time = now_time;

			ROS_INFO("\033[32m[px4ctrl] MANUAL_CTRL(L1) --> AUTO_TAKEOFF\033[32m");
		}

		if (offb_latch.reengage_pending) // hold the position where CH16 was flipped until AUTO_HOVER takes over
			des = get_hover_des();

		if (rc_data.toggle_reboot) // Try to reboot. EKF2 based PX4 FCU requires reboot when its state estimator goes wrong.
		{
			if (state_data.current_state.armed)
			{
				ROS_ERROR("[px4ctrl] Reject reboot! Disarm the drone first!");
				break;
			}
			ROS_ERROR("[px4ctrl] Reboot Is OK");
			reboot_FCU();
		}

		break;
	}

	case AUTO_HOVER:
	{
		if (!rc_data.is_hover_mode || !odom_is_received(now_time))
		{
			state = MANUAL_CTRL;
			toggle_offboard_mode(false);

			ROS_WARN("[px4ctrl] AUTO_HOVER(L2) --> MANUAL_CTRL(L1)");
		}
		else if (rc_data.is_command_mode && cmd_is_received(now_time))
		{
			if (state_data.current_state.mode == "OFFBOARD")
			{
				state = CMD_CTRL;
				des = get_cmd_des();
				ROS_INFO("\033[32m[px4ctrl] AUTO_HOVER(L2) --> CMD_CTRL(L3)\033[32m");
			}
		}
		else if (takeoff_land_data.triggered && takeoff_land_data.takeoff_land_cmd == quadrotor_msgs::msg::TakeoffLand::LAND)
		{

			state = AUTO_LAND;
			set_start_pose_for_takeoff_land(odom_data);

			ROS_INFO("\033[32m[px4ctrl] AUTO_HOVER(L2) --> AUTO_LAND\033[32m");
		}
		else
		{
			set_hov_with_rc();
			des = get_hover_des();
			/*if ((rc_data.enter_command_mode) ||
				(takeoff_land.delay_trigger.first && now_time > takeoff_land.delay_trigger.second))
			{
				takeoff_land.delay_trigger.first = false;
				publish_trigger(odom_data.msg);
				ROS_INFO("\033[32m[px4ctrl] TRIGGER sent, allow user command.\033[32m");
			}*/

			// cout << "des.p=" << des.p.transpose() << endl;
		}

		break;
	}

	case CMD_CTRL:
	{
		if (!rc_data.is_hover_mode || !odom_is_received(now_time))
		{
			state = MANUAL_CTRL;
			toggle_offboard_mode(false);

			ROS_WARN("[px4ctrl] From CMD_CTRL(L3) to MANUAL_CTRL(L1)!");
		}
		else if (!rc_data.is_command_mode || !cmd_is_received(now_time))
		{
			state = AUTO_HOVER;
			set_hov_with_odom();
			des = get_hover_des();
			ROS_INFO("[px4ctrl] From CMD_CTRL(L3) to AUTO_HOVER(L2)!");
		}
		else
		{
			des = get_cmd_des();
		}

		if (takeoff_land_data.triggered && takeoff_land_data.takeoff_land_cmd == quadrotor_msgs::msg::TakeoffLand::LAND)
		{
			ROS_ERROR("[px4ctrl] Reject AUTO_LAND, which must be triggered in AUTO_HOVER. \
					Stop sending control commands for longer than %fs to let px4ctrl return to AUTO_HOVER first.",
					  param.msg_timeout.cmd);
		}

		break;
	}

	case AUTO_TAKEOFF:
	{
		// Unlike every other automatic state, AUTO_TAKEOFF used to have exactly one exit:
		// reaching the target height. If odom stops updating inside the takeoff window
		// (FAST-LIO suppresses /Odometry_hf after publish/hf_max_dr_s without a scan),
		// odom_data.p(2) freezes so the height test below can never pass, while
		// get_takeoff_land_des() keeps ramping the desired position upward off the wall
		// clock -- an unbounded climb that only the pilot could stop from the PX4 side.
		// Bail out on odom loss / RC takeover exactly like AUTO_HOVER and CMD_CTRL do.
		if (!rc_data.is_hover_mode || !odom_is_received(now_time))
		{
			state = MANUAL_CTRL;
			toggle_offboard_mode(false);

			ROS_ERROR("[px4ctrl] AUTO_TAKEOFF --> MANUAL_CTRL(L1)! Odom lost or RC took over during takeoff!");
		}
		else if ((now_time - takeoff_land.toggle_takeoff_land_time).toSec() < AutoTakeoffLand_t::MOTORS_SPEEDUP_TIME) // Wait for several seconds to warn prople.
		{
			des = get_rotor_speed_up_des(now_time);
		}
		else if (odom_data.p(2) >= (takeoff_land.start_pose(2) + param.takeoff_land.height)) // reach the desired height
		{
			state = AUTO_HOVER;
			set_hov_with_odom();
			ROS_INFO("\033[32m[px4ctrl] AUTO_TAKEOFF --> AUTO_HOVER(L2)\033[32m");

			takeoff_land.delay_trigger.first = true;
			takeoff_land.delay_trigger.second = now_time + ros::Duration(AutoTakeoffLand_t::DELAY_TRIGGER_TIME);
		}
		else
		{
			des = get_takeoff_land_des(param.takeoff_land.speed);
		}

		break;
	}

	case AUTO_LAND:
	{
		if (!rc_data.is_hover_mode || !odom_is_received(now_time))
		{
			state = MANUAL_CTRL;
			toggle_offboard_mode(false);

			ROS_WARN("[px4ctrl] From AUTO_LAND to MANUAL_CTRL(L1)!");
		}
		else if (!rc_data.is_command_mode)
		{
			state = AUTO_HOVER;
			set_hov_with_odom();
			des = get_hover_des();
			ROS_INFO("[px4ctrl] From AUTO_LAND to AUTO_HOVER(L2)!");
		}
		else if (!get_landed())
		{
			des = get_takeoff_land_des(-param.takeoff_land.speed);
		}
		else
		{
			rotor_low_speed_during_land = true;

			static bool print_once_flag = true;
			if (print_once_flag)
			{
				ROS_INFO("\033[32m[px4ctrl] Wait for abount 10s to let the drone arm.\033[32m");
				print_once_flag = false;
			}

			if (extended_state_data.current_extended_state.landed_state == mavros_msgs::msg::ExtendedState::LANDED_STATE_ON_GROUND) // PX4 allows disarm after this
			{
				static double last_trial_time = 0; // Avoid too frequent calls
				if (now_time.toSec() - last_trial_time > 1.0)
				{
					if (toggle_arm_disarm(false)) // disarm
					{
						print_once_flag = true;
						state = MANUAL_CTRL;
						toggle_offboard_mode(false); // toggle off offboard after disarm
						ROS_INFO("\033[32m[px4ctrl] AUTO_LAND --> MANUAL_CTRL(L1)\033[32m");
					}

					last_trial_time = now_time.toSec();
				}
			}
		}

		break;
	}

	default:
		break;
	}

	// pi2-swarm 2026-12-10: the controller gets a copy of the odom with low-passed velocity
	// (param vel_lpf_hz). /Odometry_hf velocity is IMU-propagated, so frame vibration lands in it
	// (12-10: lio vz noise 2-3x of 11-26, x Kv2 -> thrust noise -> height jumps). 5 Hz = 32 ms lag,
	// ~6 deg phase at the 0.5 Hz loop bandwidth. Land detector, takeoff checks and the thrust
	// estimator keep the raw odom_data. Restarts on the raw value in MANUAL_CTRL or after a gap.
	// pi2-swarm 2026-12-10 (vel_from_fcu): the velocity fed back (and low-passed) is the FCU EKF's,
	// lio's only as fallback; see select_feedback_velocity(). The LPF also smooths the 30 Hz EKF steps
	// and any source change in flight.
	const Eigen::Vector3d v_fb = select_feedback_velocity(now_time);
	Odom_Data_t odom_ctrl = odom_data;
	odom_ctrl.v = v_fb;
	if (param.vel_lpf_hz > 0.0)
	{
		const double dt = vel_lpf_init ? (now_time - vel_lpf_last).toSec() : 0.0;
		if (!vel_lpf_init || state == MANUAL_CTRL || dt < 0.0 || dt > 0.1)
			vel_lpf_state = v_fb;
		else if (dt > 0.0)
		{
			const double a = dt / (dt + 1.0 / (2.0 * M_PI * param.vel_lpf_hz));
			vel_lpf_state += a * (v_fb - vel_lpf_state);
		}
		vel_lpf_init = true;
		vel_lpf_last = now_time;
		odom_ctrl.v = vel_lpf_state;
	}

	// STEP2: solve and update new control commands
	if (rotor_low_speed_during_land) // used at the start of auto takeoff
	{
		motors_idling(imu_data, u);
	}
	else
	{
		switch (param.pose_solver)
		{
		case 0:
			debug_msg = controller.update_alg0(des, odom_ctrl, imu_data, u, bat_data.volt);
			debug_msg.header.stamp = now_time;
			debug_pub->publish(debug_msg);
			break;
		case 1:
			debug_msg = controller.update_alg1(des, odom_ctrl, px4_odom_data, imu_data, u, bat_data.volt);
			debug_msg.header.stamp = now_time;
			debug_pub->publish(debug_msg);
			break;

		case 2:
			controller.update_alg2(des, odom_ctrl, imu_data, u, bat_data.volt);
			break;

		default:
			ROS_ERROR("Illegal pose_slover selection!");
			return;
		}
	}

	// pi2-swarm 2026-12-10: level attitude during the motor spool-up. get_rotor_speed_up_des() ramps
	// des.a.z from -7 m/s^2, so the commanded vertical acceleration is only ~2.8 m/s^2 and any xy
	// position/velocity error (noisy lio velocity under vibration) became a +-50 deg tilt setpoint
	// while still on the ground at idle thrust (12-10 logs 4/5/8: rocking on the legs, two hard hits).
	// Thrust ramp unchanged; attitude = level at the current FCU yaw (imu_data.q, mavros ENU).
	if (state == AUTO_TAKEOFF && !rotor_low_speed_during_land &&
		(now_time - takeoff_land.toggle_takeoff_land_time).toSec() < AutoTakeoffLand_t::MOTORS_SPEEDUP_TIME)
	{
		const Eigen::Vector3d fwd = imu_data.q * Eigen::Vector3d::UnitX();
		u.q = Eigen::Quaterniond(Eigen::AngleAxisd(std::atan2(fwd.y(), fwd.x()), Eigen::Vector3d::UnitZ()));
	}

	// STEP3: estimate thrust model
	// pi1-swarm 2026-11-25: also during AUTO_TAKEOFF once airborne. Upstream only estimated in
	// AUTO_HOVER/CMD_CTRL, but AUTO_TAKEOFF exits only on reaching the target height; with a low
	// hover-thrust guess the z PD (no integral, +-3 m/s^2 authority) stalls short of it and the
	// estimator never starts (log_55: stuck at ~0.5 of 1.0 m, 0.24 Hz saturation bounce).
	const bool takeoff_airborne = (state == AUTO_TAKEOFF) &&
		(now_time - takeoff_land.toggle_takeoff_land_time).toSec() > AutoTakeoffLand_t::MOTORS_SPEEDUP_TIME + 0.5 &&
		odom_data.p(2) > takeoff_land.start_pose(2) + 0.15;
	if (state == AUTO_HOVER || state == CMD_CTRL || takeoff_airborne)
	{
		controller.estimateThrustModel(imu_data.a, bat_data.volt, odom_data.v, param);
	}

	// STEP4: publish control commands to mavros (not while the offboard latch holds: the silence is
	// what keeps PX4 in its failsafe instead of resuming OFFBOARD)
	//publish_attitude_ctrl(u, now_time);
	if (!offb_latch.latched)
		publish_attitude_ctrl(u, now_time_Odom);
	offb_latch.last_cycle = now_time;

	
	// STEP5: Detect if the drone has landed
	land_detector(state, des, odom_data);
	// cout << takeoff_land.landed << " ";
	// fflush(stdout);

	// STEP6: Clear flags beyound their lifetime
	rc_data.enter_hover_mode = false;
	rc_data.enter_command_mode = false;
	rc_data.toggle_reboot = false;
	takeoff_land_data.triggered = false;
}

bool PX4CtrlFSM::fcu_vel_check(const ros::Time &now_time, std::string &why)
{
	char buf[160];

	// EKF - lio velocity, 1 Hz low-pass. Runs every cycle so it is settled when it is needed.
	// Normal flight disagrees by up to ~0.6 m/s, because lio's velocity is ~200 ms late, so this
	// only catches gross EKF errors (frame, divergence).
	const double dt = fcu_vel.vdiff_init ? (now_time - fcu_vel.vdiff_last).toSec() : 0.0;
	const Eigen::Vector3d dv = px4_odom_data.v - odom_data.v;
	if (!fcu_vel.vdiff_init || dt < 0.0 || dt > 0.1)
		fcu_vel.vdiff_lpf = dv;
	else if (dt > 0.0)
	{
		const double a = dt / (dt + 1.0 / (2.0 * M_PI * FcuVel_t::VEL_DIFF_LPF_HZ));
		fcu_vel.vdiff_lpf += a * (dv - fcu_vel.vdiff_lpf);
	}
	fcu_vel.vdiff_init = true;
	fcu_vel.vdiff_last = now_time;

	// Immediate: missing or stale inputs.
	if (px4_odom_data.rcv_stamp.ns == 0)
	{
		why = "no /mavros/local_position/odom yet";
		return false;
	}
	const double age = (now_time - px4_odom_data.rcv_stamp).toSec();
	if (age > FcuVel_t::MAX_AGE_S)
	{
		snprintf(buf, sizeof(buf), "EKF odom is %.2f s old (> %.2f s)", age, FcuVel_t::MAX_AGE_S);
		why = buf;
		return false;
	}
	if (estimator_status_data.rcv_stamp.ns == 0)
	{
		why = "no /mavros/estimator_status yet";
		return false;
	}
	const double sage = (now_time - estimator_status_data.rcv_stamp).toSec();
	if (sage > FcuVel_t::STATUS_MAX_AGE_S)
	{
		snprintf(buf, sizeof(buf), "estimator_status is %.2f s old (> %.1f s)", sage, FcuVel_t::STATUS_MAX_AGE_S);
		why = buf;
		return false;
	}

	// Debounced: they must fail for DEBOUNCE_S in a row.
	std::string bad;
	const auto &es = estimator_status_data.msg;
	// PX4 1.14 EKF2 reports all solution flags false while ANY fault flag is set. After a hard
	// lift-off its bad-vertical-accel check holds a fault for 10 s (12-10 log9: solution status
	// 2176 = accel_error + const_pos, yet vehicle_local_position.v_z_valid stayed true and the EKF
	// kept fusing EV). So the flags count only when accel_error is not set; the position check
	// below still catches a lost EV fusion in that window.
	if (!es.accel_error_status_flag &&
		!(es.velocity_horiz_status_flag && es.velocity_vert_status_flag && es.pos_horiz_rel_status_flag))
		bad = "PX4 estimator: velocity/relative position not valid";
	const double dp = (px4_odom_data.p - odom_data.p).norm();
	if (bad.empty() && dp > FcuVel_t::MAX_POS_DIFF_M)
	{
		snprintf(buf, sizeof(buf), "EKF and lio position differ by %.2f m (> %.2f)", dp, FcuVel_t::MAX_POS_DIFF_M);
		bad = buf;
	}
	const double dyaw = std::abs(normalize_angle(get_yaw_from_quaternion(px4_odom_data.q) -
												 get_yaw_from_quaternion(odom_data.q))) * 180.0 / M_PI;
	if (bad.empty() && dyaw > FcuVel_t::MAX_YAW_DIFF_DEG)
	{
		snprintf(buf, sizeof(buf), "EKF and lio heading differ by %.1f deg (> %.0f)", dyaw, FcuVel_t::MAX_YAW_DIFF_DEG);
		bad = buf;
	}
	if (bad.empty() && fcu_vel.vdiff_lpf.norm() > FcuVel_t::MAX_VEL_DIFF_MS)
	{
		snprintf(buf, sizeof(buf), "EKF and lio velocity differ by %.2f m/s after 1 Hz LPF (> %.1f)",
				 fcu_vel.vdiff_lpf.norm(), FcuVel_t::MAX_VEL_DIFF_MS);
		bad = buf;
	}
	if (bad.empty())
	{
		fcu_vel.bad_since = ros::Time();
		why.clear();
		return true;
	}
	if (fcu_vel.bad_since.ns == 0)
		fcu_vel.bad_since = now_time;
	if ((now_time - fcu_vel.bad_since).toSec() < FcuVel_t::DEBOUNCE_S)
		return true; // not long enough yet
	why = bad;
	return false;
}

Eigen::Vector3d PX4CtrlFSM::select_feedback_velocity(const ros::Time &now_time)
{
	std::string why;
	fcu_vel.healthy = fcu_vel_check(now_time, why);
	fcu_vel.why = why;
	if (!param.vel_from_fcu)
	{
		fcu_vel.using_fcu = false;
		return odom_data.v;
	}

	if (state == MANUAL_CTRL)
	{
		if (fcu_vel.fallback)
			ROS_WARN("[px4ctrl] vel_from_fcu: lio fallback cleared (MANUAL_CTRL)");
		fcu_vel.fallback = false;
	}
	else if (!fcu_vel.fallback && !fcu_vel.healthy)
	{
		fcu_vel.fallback = true;
		ROS_ERROR("[px4ctrl] vel_from_fcu: FCU EKF velocity rejected (%s). Using lio velocity until MANUAL_CTRL.",
				  fcu_vel.why.c_str());
	}

	const bool use_fcu = !fcu_vel.fallback && fcu_vel.healthy;
	if (use_fcu != fcu_vel.using_fcu && state != MANUAL_CTRL)
		ROS_WARN("[px4ctrl] feedback velocity source: %s", use_fcu ? "FCU EKF" : "lio");
	fcu_vel.using_fcu = use_fcu;
	if (state != MANUAL_CTRL)
		ROS_INFO_THROTTLE(5.0, "[px4ctrl] feedback velocity %s | EKF-lio: dv(1 Hz) %.2f m/s, dp %.2f m",
						  use_fcu ? "FCU EKF" : "lio", fcu_vel.vdiff_lpf.norm(), (px4_odom_data.p - odom_data.p).norm());
	return use_fcu ? px4_odom_data.v : odom_data.v;
}

void PX4CtrlFSM::check_offboard_latch(const ros::Time &now_time)
{
	const double gap = (offb_latch.last_cycle.ns == 0) ? 0.0 : (now_time - offb_latch.last_cycle).toSec();

	// A latched landing that ended in a disarm needs no latch any more: nothing can fly without
	// arming, and the normal disarmed setpoint stream lets takeoff/AUTO_HOVER work as usual.
	if (offb_latch.latched && offb_latch.latched_armed && !state_data.current_state.armed)
	{
		offb_latch.latched = false;
		ROS_WARN("[px4ctrl] OFFBOARD LATCH cleared: PX4 disarmed after the failsafe. Setpoint stream resumes (MANUAL_CTRL).");
	}

	const bool controlling = (state == AUTO_HOVER || state == CMD_CTRL || state == AUTO_TAKEOFF || state == AUTO_LAND);
	if (!controlling)
	{
		offb_latch.offboard_seen = false;
		return;
	}
	if (state_data.current_state.mode == "OFFBOARD")
		offb_latch.offboard_seen = true;

	char why[160] = "";
	const double state_age = (now_time - state_data.rcv_stamp).toSec();
	if (gap > OffboardLatch_t::MAX_LOOP_GAP_S)
		snprintf(why, sizeof(why), "px4ctrl loop stalled %.2f s", gap);
	else if (offb_latch.offboard_seen && state_data.current_state.mode != "OFFBOARD")
		snprintf(why, sizeof(why), "PX4 left OFFBOARD (now %s)", state_data.current_state.mode.c_str());
	else if (offb_latch.offboard_seen && state_age > OffboardLatch_t::STATE_TIMEOUT_S)
		snprintf(why, sizeof(why), "no /mavros/state for %.1f s (mavros or FCU link down)", state_age);
	if (why[0] == '\0')
		return;

	static const char *names[] = {"?", "MANUAL_CTRL", "AUTO_HOVER", "CMD_CTRL", "AUTO_TAKEOFF", "AUTO_LAND"};
	ROS_ERROR("[px4ctrl] OFFBOARD LATCH: %s in %s -> MANUAL_CTRL, setpoints STOPPED so PX4's failsafe keeps control. "
			  "Flip CH16 low->high to re-engage.", why, names[state]);
	state = MANUAL_CTRL; // deliberately NO toggle_offboard_mode(false): that would cancel PX4's failsafe Land
	offb_latch.latched = true;
	offb_latch.latched_armed = state_data.current_state.armed;
	offb_latch.offboard_seen = false;
	offb_latch.reengage_pending = false;
}

void PX4CtrlFSM::motors_idling(const Imu_Data_t &imu, Controller_Output_t &u)
{
	u.q = imu.q;
	u.bodyrates = Eigen::Vector3d::Zero();
	u.thrust = 0.04;
}

void PX4CtrlFSM::land_detector(const State_t state, const Desired_State_t &des, const Odom_Data_t &odom)
{
	static State_t last_state = State_t::MANUAL_CTRL;
	if (last_state == State_t::MANUAL_CTRL && (state == State_t::AUTO_HOVER || state == State_t::AUTO_TAKEOFF))
	{
		takeoff_land.landed = false; // Always holds
	}
	last_state = state;

	if (state == State_t::MANUAL_CTRL && !state_data.current_state.armed)
	{
		takeoff_land.landed = true;
		return; // No need of other decisions
	}

	// land_detector parameters
	constexpr double POSITION_DEVIATION_C = -0.5; // Constraint 1: target position below real position for POSITION_DEVIATION_C meters.
	constexpr double VELOCITY_THR_C = 0.1;		  // Constraint 2: velocity below VELOCITY_MIN_C m/s.
	constexpr double TIME_KEEP_C = 3.0;			  // Constraint 3: Time(s) the Constraint 1&2 need to keep.

	static ros::Time time_C12_reached; // time_Constraints12_reached
	static bool is_last_C12_satisfy;
	if (takeoff_land.landed)
	{
		time_C12_reached = ros::Time::now();
		is_last_C12_satisfy = false;
	}
	else
	{
		bool C12_satisfy = (des.p(2) - odom.p(2)) < POSITION_DEVIATION_C && odom.v.norm() < VELOCITY_THR_C;
		if (C12_satisfy && !is_last_C12_satisfy)
		{
			time_C12_reached = ros::Time::now();
		}
		else if (C12_satisfy && is_last_C12_satisfy)
		{
			if ((ros::Time::now() - time_C12_reached).toSec() > TIME_KEEP_C) //Constraint 3 reached
			{
				takeoff_land.landed = true;
			}
		}

		is_last_C12_satisfy = C12_satisfy;
	}
}

Desired_State_t PX4CtrlFSM::get_hover_des()
{
	// Desired_State_t des;
	// des.p = hover_pose.head<3>();
	// des.v = Eigen::Vector3d::Zero();
	// des.a = Eigen::Vector3d::Zero();
	// des.j = Eigen::Vector3d::Zero();
	// des.yaw = hover_pose(3);
	// des.yaw_rate = 0.0;

	// return des;
	Desired_State_t des;
    des.p = filter_p;//hover_pose.head<3>();
    
    // [修改点]：注入前馈速度
    // 如果你在 set_hov_with_odom() 里，记得把 manual_vel_sp 设为 Zero
    des.v = filter_v;//manual_vel_sp; 

    des.a = filter_a;//Eigen::Vector3d::Zero(); // 加速度依然保持0，因为二阶导数太噪了
    des.j = Eigen::Vector3d::Zero();
    des.yaw = hover_pose(3);
    des.yaw_rate = 0.0; // 或者也可以把 yaw_rate 传进来，如果你想更跟手

    // ... debug 代码保持不变 ...

    return des;
}

Desired_State_t PX4CtrlFSM::get_cmd_des()
{
	Desired_State_t des;

	des.p = cmd_data.p;
	des.v = cmd_data.v;
	des.a = cmd_data.a;
	des.j = cmd_data.j;
	des.yaw = cmd_data.yaw;
	des.yaw_rate = cmd_data.yaw_rate;

	// // Planner 2 Control time delay elimination
	// ros::Time now = ros::Time::now();

	// double dt = (now - cmd_data.rcv_stamp).toSec();
	// debug_msg.time_diff = dt;
	// std::cout << "time_diff = " << dt << std::endl;

	// if (dt < 0) dt = 0;
    // if (dt > 0.1) dt = 0.1;
	// des.p = cmd_data.p + cmd_data.v * dt + 0.5 * cmd_data.a * dt * dt;
    // des.v = cmd_data.v + cmd_data.a * dt;
    // des.a = cmd_data.a; 
    
    // des.j = cmd_data.j;
    // des.yaw = cmd_data.yaw;// + cmd_data.yaw_rate * dt;
    // des.yaw_rate = cmd_data.yaw_rate;

	return des;
}

Desired_State_t PX4CtrlFSM::get_rotor_speed_up_des(const ros::Time now)
{
	double delta_t = (now - takeoff_land.toggle_takeoff_land_time).toSec();
	double des_a_z = exp((delta_t - AutoTakeoffLand_t::MOTORS_SPEEDUP_TIME) * 6.0) * 7.0 - 7.0; // Parameters 6.0 and 7.0 are just heuristic values which result in a saticfactory curve.
	if (des_a_z > 0.1)
	{
		ROS_ERROR("des_a_z > 0.1!, des_a_z=%f", des_a_z);
		des_a_z = 0.0;
	}

	Desired_State_t des;
	des.p = takeoff_land.start_pose.head<3>();
	des.v = Eigen::Vector3d::Zero();
	des.a = Eigen::Vector3d(0, 0, des_a_z);
	des.j = Eigen::Vector3d::Zero();
	des.yaw = takeoff_land.start_pose(3);
	des.yaw_rate = 0.0;

	return des;
}

Desired_State_t PX4CtrlFSM::get_takeoff_land_des(const double speed)
{
	ros::Time now = ros::Time::now();
	double delta_t = (now - takeoff_land.toggle_takeoff_land_time).toSec() - (speed > 0 ? AutoTakeoffLand_t::MOTORS_SPEEDUP_TIME : 0); // speed > 0 means takeoff
	// takeoff_land.last_set_cmd_time = now;

	// takeoff_land.start_pose(2) += speed * delta_t;

	Desired_State_t des;
	des.p = takeoff_land.start_pose.head<3>() + Eigen::Vector3d(0, 0, speed * delta_t);
	// Defense in depth for takeoff (speed > 0): the ramp above is driven by the wall
	// clock alone, so without this it grows without bound whenever the AUTO_TAKEOFF
	// height test cannot pass. Never command above the requested takeoff height. Landing
	// (speed < 0) is intentionally left unclamped -- it must keep descending until
	// get_landed() is satisfied.
	if (speed > 0)
	{
		des.p(2) = std::min(des.p(2), takeoff_land.start_pose(2) + param.takeoff_land.height);
	}
	des.v = Eigen::Vector3d(0, 0, speed);
	des.a = Eigen::Vector3d::Zero();
	des.j = Eigen::Vector3d::Zero();
	des.yaw = takeoff_land.start_pose(3);
	des.yaw_rate = 0.0;

	return des;
}

void PX4CtrlFSM::set_hov_with_odom()
{
	hover_pose.head<3>() = odom_data.p;
	hover_pose(3) = get_yaw_from_quaternion(odom_data.q);

	//manual_vel_sp.setZero();
	filter_p = odom_data.p;
    filter_v = Eigen::Vector3d::Zero(); // 或者 odom_data.v，但建议从静止开始更安全
    filter_a = Eigen::Vector3d::Zero();

	last_set_hover_pose_time = ros::Time::now();
}

void PX4CtrlFSM::set_hov_with_rc()
{
	// ros::Time now = ros::Time::now();
	// double delta_t = (now - last_set_hover_pose_time).toSec();
	// last_set_hover_pose_time = now;

	// hover_pose(0) += rc_data.ch[1] * param.max_manual_vel * delta_t * (param.rc_reverse.pitch ? 1 : -1);
	// hover_pose(1) += rc_data.ch[0] * param.max_manual_vel * delta_t * (param.rc_reverse.roll ? 1 : -1);
	// hover_pose(2) += rc_data.ch[2] * param.max_manual_vel * delta_t * (param.rc_reverse.throttle ? 1 : -1);
	// hover_pose(3) += rc_data.ch[3] * param.max_manual_vel * delta_t * (param.rc_reverse.yaw ? 1 : -1);

	// if (hover_pose(2) < -0.3)
	// 	hover_pose(2) = -0.3;

	// ros::Time now = ros::Time::now();
    // double delta_t = (now - last_set_hover_pose_time).toSec();
    // last_set_hover_pose_time = now;

    // // 1. 计算当前时刻的期望速度 (世界坐标系下)
    // // 注意：这里暂时还没乘 delta_t
    // double v_x = rc_data.ch[1] * param.max_manual_vel * (param.rc_reverse.pitch ? 1 : -1);
    // double v_y = rc_data.ch[0] * param.max_manual_vel * (param.rc_reverse.roll ? 1 : -1);
    // double v_z = rc_data.ch[2] * param.max_manual_vel * (param.rc_reverse.throttle ? 1 : -1);
    // double yaw_rate = rc_data.ch[3] * param.max_manual_vel * (param.rc_reverse.yaw ? 1 : -1); // 这里的max_vel可能要换成 max_yaw_rate

    // // 2. 将速度存入变量，供 get_hover_des 使用
    // manual_vel_sp = Eigen::Vector3d(v_x, v_y, v_z);

    // // 3. 积分更新位置 (和原来一样)
    // hover_pose(0) += v_x * delta_t;
    // hover_pose(1) += v_y * delta_t;
    // hover_pose(2) += v_z * delta_t;
    // hover_pose(3) += yaw_rate * delta_t;

    // // 高度限位
    // if (hover_pose(2) < -0.3) hover_pose(2) = -0.3;
	ros::Time now = ros::Time::now();
    double dt = (now - last_set_hover_pose_time).toSec();
    if (dt <= 0) dt = 0.01; // 保护
    last_set_hover_pose_time = now;

    // 1. 获取遥控器输入的目标速度 (Target Velocity)
    Eigen::Vector3d target_vel;
    target_vel(0) = rc_data.ch[1] * param.max_manual_vel * (param.rc_reverse.pitch ? 1 : -1);
    target_vel(1) = rc_data.ch[0] * param.max_manual_vel * (param.rc_reverse.roll ? 1 : -1);
    target_vel(2) = rc_data.ch[2] * param.max_manual_vel * (param.rc_reverse.throttle ? 1 : -1);
    
    // 2. 二阶滤波器核心公式 (Second-Order Dynamics)
    // 这是一个 P-D 控制器，只不过是在控制“虚拟点”
    // natural_freq (omega_n) 决定了响应有多快
    double omega_n = 1.0 / time_const; // 比如 1/0.3 ≈ 3.33 rad/s
    double k_p = omega_n * omega_n;    // 弹簧系数
    double k_d = 2.0 * damp_ratio * omega_n; // 阻尼系数

    // 计算为了追上 target_vel，当前需要的加速度
    // 注意：这里我们让 filter_v 追踪 target_vel
    Eigen::Vector3d error_v = target_vel - filter_v;
    
    // 公式变体：我们希望 V 追踪 Target，所以模型是：
    // des_a = k * (V_target - V_current) -> 这是一阶滞后
    // 为了得到平滑的 a，我们通常用临界阻尼方法：
    filter_a = (target_vel - filter_v) * k_d; 
    
    // 限制最大加速度，模拟物理限制 (很重要！防止计算出 100m/s^2)
    double max_acc = 5.0; // 5 m/s^2
    if (filter_a.norm() > max_acc) filter_a = filter_a.normalized() * max_acc;

    // 3. 积分更新虚拟状态 (欧拉积分)
    filter_v += filter_a * dt;
    filter_p += filter_v * dt;
    
    // 处理 Yaw (Yaw通常不需要二阶，一阶或者直接积分就够了)
    double yaw_rate = rc_data.ch[3] * param.max_manual_vel * (param.rc_reverse.yaw ? 1 : -1);
    hover_pose(3) += yaw_rate * dt;

	
}

void PX4CtrlFSM::set_start_pose_for_takeoff_land(const Odom_Data_t &odom)
{
	takeoff_land.start_pose.head<3>() = odom_data.p;
	takeoff_land.start_pose(3) = get_yaw_from_quaternion(odom_data.q);

	takeoff_land.toggle_takeoff_land_time = ros::Time::now();
}

bool PX4CtrlFSM::rc_is_received(const ros::Time &now_time)
{
	return (now_time - rc_data.rcv_stamp).toSec() < param.msg_timeout.rc;
}

bool PX4CtrlFSM::cmd_is_received(const ros::Time &now_time)
{
	return (now_time - cmd_data.rcv_stamp).toSec() < param.msg_timeout.cmd;
}

bool PX4CtrlFSM::odom_is_received(const ros::Time &now_time)
{
	return (now_time - odom_data.rcv_stamp).toSec() < param.msg_timeout.odom;
}

bool PX4CtrlFSM::imu_is_received(const ros::Time &now_time)
{
	return (now_time - imu_data.rcv_stamp).toSec() < param.msg_timeout.imu;
}

bool PX4CtrlFSM::bat_is_received(const ros::Time &now_time)
{
	return (now_time - bat_data.rcv_stamp).toSec() < param.msg_timeout.bat;
}

bool PX4CtrlFSM::recv_new_odom()
{
	if (odom_data.recv_new_msg)
	{
		odom_data.recv_new_msg = false;
		return true;
	}

	return false;
}

void PX4CtrlFSM::publish_bodyrate_ctrl(const Controller_Output_t &u, const ros::Time &stamp)
{
	mavros_msgs::msg::AttitudeTarget msg;

	msg.header.stamp = stamp;
	msg.header.frame_id = std::string("FCU");

	msg.type_mask = mavros_msgs::msg::AttitudeTarget::IGNORE_ATTITUDE;

	msg.body_rate.x = u.bodyrates.x();
	msg.body_rate.y = u.bodyrates.y();
	msg.body_rate.z = u.bodyrates.z();

	msg.thrust = u.thrust;

	ctrl_FCU_pub->publish(msg);
}

void PX4CtrlFSM::publish_attitude_ctrl(const Controller_Output_t &u, const ros::Time &stamp)
{
	mavros_msgs::msg::AttitudeTarget msg;

	msg.header.stamp = stamp;
	msg.header.frame_id = std::string("FCU");

	msg.type_mask = mavros_msgs::msg::AttitudeTarget::IGNORE_ROLL_RATE |
					mavros_msgs::msg::AttitudeTarget::IGNORE_PITCH_RATE |
					mavros_msgs::msg::AttitudeTarget::IGNORE_YAW_RATE;

	msg.orientation.x = u.q.x();
	msg.orientation.y = u.q.y();
	msg.orientation.z = u.q.z();
	msg.orientation.w = u.q.w();

	msg.thrust = u.thrust;

	ctrl_FCU_pub->publish(msg);
}

void PX4CtrlFSM::publish_trigger(const nav_msgs::msg::Odometry &odom_msg)
{
	geometry_msgs::msg::PoseStamped msg;
	msg.header.frame_id = "world";
	msg.pose = odom_msg.pose.pose;

	traj_start_trigger_pub->publish(msg);
}

bool PX4CtrlFSM::toggle_offboard_mode(bool on_off)
{
	auto offb_set_mode = std::make_shared<mavros_msgs::srv::SetMode::Request>();

	if (on_off)
	{
		// 2026-11-23 offboard latch: re-engaging after a latch happens while PX4 is in its failsafe
		// (AUTO.LAND) or already back in OFFBOARD. Keep the pilot mode saved at the first engage, so
		// CH16 low later restores e.g. POSCTL and not AUTO.LAND.
		const std::string &cur = state_data.current_state.mode;
		const std::string &prev = state_data.state_before_offboard.mode;
		const bool cur_not_pilot = (cur == "OFFBOARD" || cur.rfind("AUTO.", 0) == 0);
		const bool prev_is_pilot = !prev.empty() && prev != "OFFBOARD" && prev.rfind("AUTO.", 0) != 0;
		if (!(cur_not_pilot && prev_is_pilot))
			state_data.state_before_offboard = state_data.current_state;
		if (state_data.state_before_offboard.mode == "OFFBOARD") // Not allowed
			state_data.state_before_offboard.mode = "MANUAL";

		offb_set_mode->custom_mode = "OFFBOARD";
		auto resp = call_service<mavros_msgs::srv::SetMode>(set_FCU_mode_srv, offb_set_mode);
		if (!(resp && resp->mode_sent))
		{
			ROS_ERROR("Enter OFFBOARD rejected by PX4!");
			return false;
		}
	}
	else
	{
		offb_set_mode->custom_mode = state_data.state_before_offboard.mode;
		auto resp = call_service<mavros_msgs::srv::SetMode>(set_FCU_mode_srv, offb_set_mode);
		if (!(resp && resp->mode_sent))
		{
			ROS_ERROR("Exit OFFBOARD rejected by PX4!");
			return false;
		}
	}

	return true;

	// if (param.print_dbg)
	// 	printf("offb_set_mode mode_sent=%d(uint8_t)\n", offb_set_mode.response.mode_sent);
}

bool PX4CtrlFSM::toggle_arm_disarm(bool arm)
{
	auto arm_cmd = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
	arm_cmd->value = arm;
	auto resp = call_service<mavros_msgs::srv::CommandBool>(arming_client_srv, arm_cmd);
	if (!(resp && resp->success))
	{
		if (arm)
			ROS_ERROR("ARM rejected by PX4! Kill-switch activated?");
		else
			ROS_ERROR("DISARM rejected by PX4!");

		return false;
	}

	return true;
}

void PX4CtrlFSM::reboot_FCU()
{
	// https://mavlink.io/en/messages/common.html, MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN(#246)
	auto reboot_srv = std::make_shared<mavros_msgs::srv::CommandLong::Request>();
	reboot_srv->broadcast = false;
	reboot_srv->command = 246; // MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN
	reboot_srv->param1 = 1;	  // Reboot autopilot
	reboot_srv->param2 = 0;	  // Do nothing for onboard computer
	reboot_srv->confirmation = true;

	call_service<mavros_msgs::srv::CommandLong>(reboot_FCU_srv, reboot_srv);

	ROS_INFO("Reboot FCU");

	// if (param.print_dbg)
	// 	printf("reboot result=%d(uint8_t), success=%d(uint8_t)\n", reboot_srv.response.result, reboot_srv.response.success);
}
