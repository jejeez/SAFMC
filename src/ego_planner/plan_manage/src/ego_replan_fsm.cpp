
#include <plan_manage/ego_replan_fsm.h>

namespace ego_planner {

void EGOReplanFSM::init(ros::NodeHandle &nh) {
	exec_state_			   = FSM_EXEC_STATE::INIT;
	have_target_		   = false;
	have_odom_			   = false;
	have_recv_pre_agent_   = false;
	flag_escape_emergency_ = true;
	mandatory_stop_		   = false;
	replan_fail_count_     = 0;      // 
	need_hover_stop_       = false;  //
	fail_safe_disabled_by_timeout_ = false;
	/*  fsm param  */
	nh.param("fsm/flight_type", target_type_, -1);
	nh.param("fsm/thresh_replan_time", replan_thresh_, -1.0);
	nh.param("fsm/planning_horizon", planning_horizen_, -1.0);
	nh.param("fsm/emergency_time", emergency_time_, 1.0);
	nh.param("fsm/realworld_experiment", flag_realworld_experiment_, false);
	nh.param("fsm/fail_safe", enable_fail_safe_, true);
	nh.param("fsm/odom_twist_in_body", odom_twist_in_body_, true);
	nh.param("fsm/ground_height_measurement", enable_ground_height_measurement_, false);

	nh.param("fsm/waypoint_num", waypoint_num_, -1);
	
	nh.param("fsm/have_recv_pre_agent", have_recv_pre_agent_, false);
	nh.param("fsm/max_replan_fail_count", max_replan_fail_count_, 10); // 默认值为10

	nh.param("optimization/obstacle_clearance_soft", goal_nearby_obstacle_radius_, 0.5);

	nh.param("fsm/sequential_start_delay", sequential_start_delay_, 1.0);
	nh.param("fsm/adaptive_horizon_min", adaptive_horizon_min_, 2.0); // 默认最小 horizon 为 1.1m

    recv_pre_agent_time_ = ros::Time(0);

	
    std::string flight_type_str;
    switch (target_type_) {
        case TARGET_TYPE::MANUAL_TARGET:
            flight_type_str = "1 (Rviz Manual Goal)";
            break;
        case TARGET_TYPE::PRESET_TARGET:
            flight_type_str = "2 (Preset Waypoints)";
            break;
        case TARGET_TYPE::REFENCE_PATH:
            flight_type_str = "3 (Reference Path)";
            break;
        default:
            flight_type_str = std::to_string(target_type_) + " (Unknown)";
            break;
    }


	planning_horizen_max_ = planning_horizen_;   
	//adaptive_horizon_min_ = 1.0;


   
    ROS_INFO("\n========== EGOReplanFSM Parameters ==========\n"
             "flight_type               : %s\n"
             "thresh_replan_time        : %.2f\n"
             "planning_horizon          : %.2f\n"
             "emergency_time            : %.2f\n"
             "realworld_experiment      : %s\n"
             "fail_safe                 : %s\n"
             "odom_twist_in_body        : %s\n"
             "ground_height_measurement : %s\n"
             "waypoint_num              : %d\n"
			 "have_recv_pre_agent       : %s\n"
			 "max_replan_fail_count     : %d\n"
			 "sequential_start_delay    : %.2f\n"
			 "adaptive_horizon_min      : %.2f\n"
             "=============================================",
             flight_type_str.c_str(), 
             replan_thresh_, 
             planning_horizen_, 
             emergency_time_,
             flag_realworld_experiment_ ? "true" : "false",
             enable_fail_safe_ ? "true" : "false",
             odom_twist_in_body_ ? "true" : "false",
             enable_ground_height_measurement_ ? "true" : "false",
             waypoint_num_,
			 have_recv_pre_agent_ ? "true" : "false",
			 max_replan_fail_count_,
			 sequential_start_delay_,
			 adaptive_horizon_min_);
    // ====================================================


	for (int i = 0; i < waypoint_num_; i++) {
		nh.param("fsm/waypoint" + to_string(i) + "_x", waypoints_[i][0], -1.0);
		nh.param("fsm/waypoint" + to_string(i) + "_y", waypoints_[i][1], -1.0);
		nh.param("fsm/waypoint" + to_string(i) + "_z", waypoints_[i][2], -1.0);
		nh.param("fsm/waypoint" + to_string(i) + "_yaw", waypoint_yaws_[i], 0.0);
		nh.param("fsm/waypoint" + to_string(i) + "_lookahead", waypoint_lookaheads_[i], 2.0);
		// per-waypoint "[Waypoint Load]" print removed (2026-10-17): too noisy with 18+ waypoints
	}

	// Load signpost waypoint update params
	nh.param("fsm/enable_signpost_wp_update", enable_signpost_wp_update_, false);
	nh.param("fsm/signpost_min_count", signpost_min_count_, 5.0);
	nh.param("fsm/signpost_min_close_count", signpost_min_close_count_, 3.0);
	nh.param("fsm/signpost_close_dist", signpost_close_dist_, 2.0);

	// Waypoint z-height handling
	nh.param("fsm/default_flight_height", default_flight_height_, 0.5);
	nh.param("fsm/max_flight_height", max_flight_height_, 1.0);
	nh.param("fsm/wp_z_reject_thresh", wp_z_reject_thresh_, -0.1);

	// Collision avoidance / BFS
	nh.param("fsm/bfs_search_radius", bfs_search_radius_, 3.0);
	nh.param("fsm/goal_nearby_n_dirs", goal_nearby_n_dirs_, 8);
	nh.param("fsm/bfs_safety_margin_scale", bfs_safety_margin_scale_, 0.6);

	// Ground height measurement
	nh.param("fsm/ground_height_forward_dist", ground_height_forward_dist_, 2.0);

	// Adaptive horizon
	nh.param("fsm/adaptive_horizon_step", adaptive_horizon_step_, 0.5);

	for (int i = 0; i < waypoint_num_; i++) {
		nh.param("fsm/waypoint" + to_string(i) + "_signpost_id", signpost_ids_[i], -1);
		nh.param("fsm/waypoint" + to_string(i) + "_signpost_offset_x", signpost_offsets_[i][0], 0.0);
		nh.param("fsm/waypoint" + to_string(i) + "_signpost_offset_y", signpost_offsets_[i][1], 0.0);

		if (signpost_ids_[i] >= 0) {
			signpost_to_wp_[signpost_ids_[i]] = i;
			signpost_trackers_[signpost_ids_[i]] = SignpostTracker();
			ROS_INFO("[Signpost] WP %d linked to signpost id=%d, offset=(%.2f, %.2f)",
			         i, signpost_ids_[i], signpost_offsets_[i][0], signpost_offsets_[i][1]);
		}
	}
	ROS_INFO("[Signpost] enable_signpost_wp_update=%s, min_count=%.0f, min_close_count=%.0f, close_dist=%.2f",
	         enable_signpost_wp_update_ ? "true" : "false",
	         signpost_min_count_, signpost_min_close_count_, signpost_close_dist_);

	// Every id of a swarm of up to 6 (0-5): a sender missing from this table logs an error for each
	// trajectory it broadcasts. Unset entries default to 0, right for a shared (prior-map) frame.
	for (int i = 0; i < 6; i++) {
        double offset_x, offset_y;
        
       
        nh.param("fsm/drone_" + std::to_string(i) + "_init_x", offset_x, 0.0);
        nh.param("fsm/drone_" + std::to_string(i) + "_init_y", offset_y, 0.0);
        
        start_offsets_[i] = Eigen::Vector2d(offset_x, offset_y);
        
        //ROS_INFO("[Swarm Init] Drone %d offset set to: x=%.2f, y=%.2f", i, offset_x, offset_y);
    }


	/* initialize main modules */
	visualization_.reset(new PlanningVisualization(nh));
	planner_manager_.reset(new EGOPlannerManager);
	planner_manager_->initPlanModules(nh, visualization_);
	// grid map teammate filter asks here where the teammates are at a given time
	planner_manager_->grid_map_->setTeammateQuery([this](double t) { return teammatesAt(t); });

	initFormation(nh); // no-op unless formation/enable is set

	have_trigger_	  = !flag_realworld_experiment_;
	no_replan_thresh_ = 0.5 * emergency_time_ * planner_manager_->pp_.max_vel_;

	/* callback */
	exec_timer_	  = nh.createTimer(ros::Duration(0.01), &EGOReplanFSM::execFSMCallback, this);
	safety_timer_ = nh.createTimer(ros::Duration(0.05), &EGOReplanFSM::checkCollisionCallback, this);

	odom_sub_			= nh.subscribe("odom_world", 1, &EGOReplanFSM::odometryCallback, this);
	mandatory_stop_sub_ = nh.subscribe("mandatory_stop", 1, &EGOReplanFSM::mandatoryStopCallback, this);

	/* Use MINCO trajectory to minimize the message size in wireless communication */
	broadcast_ploytraj_pub_ = nh.advertise<traj_utils::msg::MINCOTraj>("planning/broadcast_traj_send", 10);
	broadcast_ploytraj_sub_ = nh.subscribe<traj_utils::msg::MINCOTraj>("planning/broadcast_traj_recv", 100,
																  &EGOReplanFSM::RecvBroadcastMINCOTrajCallback, this,
																  ros::TransportHints().tcpNoDelay());

	marker_detection_sub_ = nh.subscribe("/marker_detection/detections", 10, &EGOReplanFSM::markerDetectionCallback, this);

	poly_traj_pub_	   = nh.advertise<traj_utils::msg::PolyTraj>("planning/trajectory", 10);
	data_disp_pub_	   = nh.advertise<traj_utils::msg::DataDisp>("planning/data_display", 100);
	heartbeat_pub_	   = nh.advertise<std_msgs::msg::Empty>("planning/heartbeat", 10);
	ground_height_pub_ = nh.advertise<std_msgs::msg::Float64>("/ground_height_measurement", 10);

	next_wp_pub_ = nh.advertise<geometry_msgs::msg::Twist>("planning/next_waypoint", 10);


	if (target_type_ == TARGET_TYPE::MANUAL_TARGET) {
		// waypoint_sub_ = nh.subscribe("/goal", 1, &EGOReplanFSM::waypointCallback, this); // wp with id (in quad msg)
		waypoint_sub_ = nh.subscribe("/goal", 1, &EGOReplanFSM::rviz_waypointCallback, this); // rviz simple goal
		waypoint2_sub_ = nh.subscribe("/way_point", 1, &EGOReplanFSM::rviz_waypoint2Callback, this); // rviz simple goal
	} else if (target_type_ == TARGET_TYPE::PRESET_TARGET) {
		trigger_sub_ = nh.subscribe("/traj_start_trigger", 1, &EGOReplanFSM::triggerCallback, this);

		// Only load the waypoints here. The first global trajectory used to be planned right
		// after a fixed 1 s spin, i.e. from odom_pos_/odom_vel_ before any odometry had arrived
		// (indeterminate memory; with a prior map /Odometry_hf is silent until relocalization
		// locks). It is now planned in the INIT state once have_odom_ is set.
		readGivenWps();
	} else
		cout << "Wrong target_type_ value! target_type_=" << target_type_ << endl;
}

/* Where each teammate is at ROS time t, from its broadcast trajectory, for the grid map's teammate
   filter (grid_map/filter_teammates). Same time conventions as swarmGradCostP: before the
   trajectory starts -> its start, after its end -> its end, more than 2 s after its end -> stale
   and NOT returned, so a drone whose broadcasts stopped (mesh loss) becomes an obstacle again. */
std::vector<Eigen::Vector3d> EGOReplanFSM::teammatesAt(double t_query) const {
	std::vector<Eigen::Vector3d> pos;
	for (const LocalTrajData &tr : planner_manager_->traj_.swarm_traj) {
		if (tr.drone_id < 0 || tr.drone_id == planner_manager_->pp_.drone_id)
			continue;
		const double t = t_query - tr.start_time;
		if (t < 0)
			pos.push_back(tr.traj.getPos(0.0));
		else if (t < tr.duration)
			pos.push_back(tr.traj.getPos(t));
		else if (t - tr.duration <= 2.0)
			pos.push_back(tr.traj.getPos(tr.duration));
	}
	return pos;
}

void EGOReplanFSM::execFSMCallback(const ros::TimerEvent &e) {
	exec_timer_.stop(); // To avoid blockage
	std_msgs::msg::Empty heartbeat_msg;
	heartbeat_pub_.publish(heartbeat_msg);

	static int fsm_num = 0;
	fsm_num++;
	if (fsm_num == 500) {
		fsm_num = 0;
		printFSMExecState();
	}

	switch (exec_state_) {
		case INIT: {
			if (!have_odom_) {
				goto force_return; // return;
			}
			// PRESET_TARGET: plan the first global trajectory here, from a real odom_pos_.
			// flag_2replan must be false: the exec timer is stopped for this callback, so the
			// state cannot change and the EXEC_TRAJ spin-wait inside planNextWaypoint would only
			// burn its 0.5 s timeout.
			if (target_type_ == TARGET_TYPE::PRESET_TARGET && !have_target_ && !wps_.empty()) {
				// Retry at most once per second: a failure here (e.g. WP0 in collision with no
				// free cell nearby) is a configuration problem, not something to hammer at 100 Hz.
				static ros::Time last_try;
				if ((ros::Time::now() - last_try).toSec() < 1.0)
					goto force_return;
				last_try = ros::Time::now();
				if (!planNextWaypoint(wps_[wpt_id_], false)) {
					ROS_WARN("[FSM] INIT: first global trajectory to WP%d failed, retrying in 1 s", wpt_id_);
					goto force_return;
				}
			}
			changeFSMExecState(WAIT_TARGET, "FSM");
			break;
		}

		case WAIT_TARGET: {
			if (!have_target_ || !have_trigger_)
				goto force_return; // return;
			else {
				changeFSMExecState(SEQUENTIAL_START, "FSM");
			}
			break;
		}

		/*case SEQUENTIAL_START: // for swarm or single drone with drone_id = 0
		{
			if (planner_manager_->pp_.drone_id <= 0 || (planner_manager_->pp_.drone_id >= 1 && have_recv_pre_agent_)) {
				bool success = planFromGlobalTraj(10); // zx-todo
				if (success) {
					changeFSMExecState(EXEC_TRAJ, "FSM");
				} else {
					ROS_WARN("Failed to generate the first trajectory, keep trying");
					changeFSMExecState(SEQUENTIAL_START,
									   "FSM"); // "changeFSMExecState" must be called each time planned
				}
			}

			break;
		}*/

		case SEQUENTIAL_START: 
		{
			if (planner_manager_->pp_.drone_id <= 0 || (planner_manager_->pp_.drone_id >= 1 && have_recv_pre_agent_)) {
				
				         // Wait for sequential_start_delay_ seconds after receiving pre-agent's trajectory
			    if (planner_manager_->pp_.drone_id >= 1 && recv_pre_agent_time_.toSec() > 0 &&
						(ros::Time::now() - recv_pre_agent_time_).toSec() < sequential_start_delay_) {
						break;
				}

				bool success = planFromGlobalTraj(10); 
				if (success) {
					replan_fail_count_ = 0; // 
					changeFSMExecState(EXEC_TRAJ, "FSM");
				} else {
					ROS_WARN("Failed to generate the first trajectory, keep trying");
					replan_fail_count_++;   // 
					changeFSMExecState(SEQUENTIAL_START, "FSM"); 
				}
			}
			break;
		}

		case GEN_NEW_TRAJ: {

			bool success = planFromGlobalTraj(10); // zx-todo
			if (success) {
				replan_fail_count_ = 0;
				changeFSMExecState(EXEC_TRAJ, "FSM");
				flag_escape_emergency_ = true;
			} else {
				replan_fail_count_++; 
				changeFSMExecState(GEN_NEW_TRAJ, "FSM"); // "changeFSMExecState" must be called each time planned
			}
			break;
		}

		case REPLAN_TRAJ: {
			if (mondifyInCollisionFinalGoal()) {
				ROS_INFO("[REPLAN_TRAJ] mondify fixed goal -> (%.2f,%.2f,%.2f) WP%d",
				         final_goal_(0), final_goal_(1), final_goal_(2), wpt_id_);
			}
			if (planFromLocalTraj(1)) {
				replan_fail_count_ = 0;
				changeFSMExecState(EXEC_TRAJ, "FSM");
			} else {
				replan_fail_count_++;
				changeFSMExecState(REPLAN_TRAJ, "FSM");
			}

			break;
		}

		case EXEC_TRAJ: {
			/* determine if need to replan */
			LocalTrajData *info			   = &planner_manager_->traj_.local_traj;
			double		   t_cur		   = ros::Time::now().toSec() - info->start_time;
			t_cur						   = min(info->duration, t_cur);
			Eigen::Vector3d pos			   = info->traj.getPos(t_cur);
			bool			touch_the_goal = ((local_target_pt_ - final_goal_).norm() < 1e-2);

			const PtsChk_t *chk_ptr					  = &planner_manager_->traj_.local_traj.pts_chk;
			bool			close_to_current_traj_end = (chk_ptr->size() >= 1 && chk_ptr->back().size() >= 1)
												 ? chk_ptr->back().back().first - t_cur < emergency_time_
												 : 0; // In case of empty vector

			if (mondifyInCollisionFinalGoal()) // case 1: find that current goal is in obstacles
			{
				ROS_INFO("[EXEC_TRAJ] mondify fixed goal -> (%.2f,%.2f,%.2f) WP%d",
				         final_goal_(0), final_goal_(1), final_goal_(2), wpt_id_);
				changeFSMExecState(REPLAN_TRAJ, "FSM");
				// pass
			} else if ((target_type_ == TARGET_TYPE::PRESET_TARGET) && (wpt_id_ < waypoint_num_ - 1) &&
					   (final_goal_ - pos).norm() < no_replan_thresh_) // case 2: assign the next waypoint
			{
				wpt_id_++;
				planNextWaypoint(wps_[wpt_id_],true);
			} else if ((t_cur > info->duration - 1e-2) && touch_the_goal) // case 3: the final waypoint reached
			{
				have_target_  = false;
				have_trigger_ = false;

				if (target_type_ == TARGET_TYPE::PRESET_TARGET) {
					// prepare for next round
					wpt_id_ = 0;
					if (formation_.enable)
						formationNextRound();
					planNextWaypoint(wps_[wpt_id_],true);
				}

				/* The navigation task completed */
				changeFSMExecState(WAIT_TARGET, "FSM");
			} else if (t_cur > replan_thresh_ ||
					   (!touch_the_goal && close_to_current_traj_end)) // case 3: time to perform next replan
			{
				changeFSMExecState(REPLAN_TRAJ, "FSM");
			}
			// ROS_ERROR("AAAA");

			break;
		}

		/*case EMERGENCY_STOP: {
			if (flag_escape_emergency_) // Avoiding repeated calls
			{
				callEmergencyStop(odom_pos_);
			} else {
				if (enable_fail_safe_ && odom_vel_.norm() < 0.1)
					changeFSMExecState(GEN_NEW_TRAJ, "FSM");
			}

			flag_escape_emergency_ = false;
			break;
		}*/
		case EMERGENCY_STOP: {
			if (flag_escape_emergency_) { 
				callEmergencyStop(odom_pos_);
			} else {
				if (enable_fail_safe_ && !need_hover_stop_ && odom_vel_.norm() < 0.1) {
					changeFSMExecState(GEN_NEW_TRAJ, "FSM");
				} 
				else if (enable_fail_safe_ && need_hover_stop_ && odom_vel_.norm() < 0.1) {
					// 失败次数过多导致的急停，直接退回等待新目标，不自动重试
					ROS_INFO("Exiting EMERGENCY_STOP. Switching to WAIT_TARGET. Need a new target point !!!");
					need_hover_stop_ = false;
					have_target_ = false;
					have_trigger_ = false;
					changeFSMExecState(WAIT_TARGET, "EMERGENCY_EXIT"); 
				}
			}
			flag_escape_emergency_ = false;
			break;
		}
	}
    finishProcess();
	data_disp_.header.stamp = ros::Time::now();
	data_disp_pub_.publish(data_disp_);

force_return:;
	exec_timer_.start();
}

void EGOReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call) {

	if (new_state == exec_state_)
		continously_called_times_++;
	else
		continously_called_times_ = 1;

	static string state_str[8] = {"INIT",	   "WAIT_TARGET",	 "GEN_NEW_TRAJ",	"REPLAN_TRAJ",
								  "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};
	int			  pre_s		   = int(exec_state_);
	exec_state_				   = new_state;
	// cout << "[" + pos_call + "]"
	// 	 << "Drone:" << planner_manager_->pp_.drone_id
	// 	 << ", from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;

	ROS_INFO("\033[1;32m[FSM:%s] Drone %d: %s -> %s\033[0m", 
             pos_call.c_str(), 
             planner_manager_->pp_.drone_id, 
             state_str[pre_s].c_str(), 
             state_str[int(new_state)].c_str());
}

void EGOReplanFSM::printFSMExecState() {
	static string state_str[8] = {"INIT",	   "WAIT_TARGET",	 "GEN_NEW_TRAJ",	"REPLAN_TRAJ",
								  "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};

	cout << "\r[FSM]: state: " + state_str[int(exec_state_)] << ", Drone:" << planner_manager_->pp_.drone_id;

	// some warnings
	if (!have_odom_ || !have_target_ || !have_trigger_ ||
		(planner_manager_->pp_.drone_id >= 1 && !have_recv_pre_agent_)) {
		cout << ". Waiting for ";
	}
	if (!have_odom_) {
		cout << "odom,";
	}
	if (!have_target_) {
		cout << "target,";
	}
	if (!have_trigger_) {
		cout << "trigger,";
	}
	if (planner_manager_->pp_.drone_id >= 1 && !have_recv_pre_agent_) {
		cout << "prev traj,";
	}

	cout << endl;
}

std::pair<int, EGOReplanFSM::FSM_EXEC_STATE> EGOReplanFSM::timesOfConsecutiveStateCalls() {
	return std::pair<int, FSM_EXEC_STATE>(continously_called_times_, exec_state_);
}

void EGOReplanFSM::checkCollisionCallback(const ros::TimerEvent &e) {
	// check ground height by the way
	if (enable_ground_height_measurement_) {
		double height;
		measureGroundHeight(height);
	}

	/* --------- collision check data ---------- */
	LocalTrajData *info	   = &planner_manager_->traj_.local_traj;
	auto		   map	   = planner_manager_->grid_map_;
	const double   t_cur   = ros::Time::now().toSec() - info->start_time;
	PtsChk_t	   pts_chk = info->pts_chk;

	if (exec_state_ == WAIT_TARGET || info->traj_id <= 0)
		return;

	/* ---------- check lost of depth ---------- */
	if (map->getOdomDepthTimeout()) {
		ROS_ERROR("Depth Lost! EMERGENCY_STOP");
		if (enable_fail_safe_) {
			// Record the transition only: on repeat ticks enable_fail_safe_ is already
			// false and recording again would forget that this path disabled it.
			fail_safe_disabled_by_timeout_ = true;
			enable_fail_safe_			   = false;
		}
		changeFSMExecState(EMERGENCY_STOP, "SAFETY");
	}
	else if (fail_safe_disabled_by_timeout_ && !mandatory_stop_) {
		// grid_map cleared the timeout: odom and clouds are flowing again. Re-arm the
		// fail-safe so the EMERGENCY_STOP exits (both require it) can release once the
		// drone has braked to a hover. A mandatory stop must never be un-done here.
		fail_safe_disabled_by_timeout_ = false;
		enable_fail_safe_			   = true;
		ROS_WARN("Odom/sensing recovered; fail-safe re-armed, EMERGENCY_STOP will release after braking.");
	}

	/* ---------- check trajectory ---------- */
	double t_temp  = t_cur; // t_temp will be changed in the next function!
	int	   i_start = info->traj.locatePieceIdx(t_temp);

	if (i_start >= (int)pts_chk.size()) {
		return;
	}
	size_t j_start = 0;
	for (; i_start < (int)pts_chk.size(); ++i_start) {
		for (j_start = 0; j_start < pts_chk[i_start].size(); ++j_start) {
			if (pts_chk[i_start][j_start].first > t_cur) {
				goto find_ij_start;
			}
		}
	}
find_ij_start:;

	const bool touch_the_end = ((local_target_pt_ - final_goal_).norm() < 1e-2);
	size_t	   i_end		 = touch_the_end ? pts_chk.size() : pts_chk.size() * 3 / 4;
	for (size_t i = i_start; i < i_end; ++i) {
		for (size_t j = j_start; j < pts_chk[i].size(); ++j) {

			double			t = pts_chk[i][j].first;
			Eigen::Vector3d p = pts_chk[i][j].second;

			bool dangerous = false;
			dangerous |= map->getInflateOccupancy(p);

			for (size_t id = 0; id < planner_manager_->traj_.swarm_traj.size(); id++) {
				if ((planner_manager_->traj_.swarm_traj.at(id).drone_id != (int)id) ||
					(planner_manager_->traj_.swarm_traj.at(id).drone_id == planner_manager_->pp_.drone_id)) {
					continue;
				}

				double t_X = t + (info->start_time - planner_manager_->traj_.swarm_traj.at(id).start_time);
				if (t_X > 0 && t_X < planner_manager_->traj_.swarm_traj.at(id).duration) {
					Eigen::Vector3d swarm_pridicted = planner_manager_->traj_.swarm_traj.at(id).traj.getPos(t_X);
					double			dist			= (p - swarm_pridicted).norm();
					double			allowed_dist =
						planner_manager_->getSwarmClearance() + planner_manager_->traj_.swarm_traj.at(id).des_clearance;
					if (dist < allowed_dist) {
						ROS_WARN("swarm distance between drone %d and drone %d is %f, too close!",
								 planner_manager_->pp_.drone_id, (int)id, dist);
						dangerous = true;
						break;
					}
				}
			}

			if (dangerous) {
				/* If the final goal is inside an obstacle, fix it first
				   so the subsequent replan doesn't keep failing with
				   "Local target in collision" */
				mondifyInCollisionFinalGoal();

				/* Handle the collided case immediately */
				if (planFromLocalTraj()) // Make a chance
				{
					ROS_INFO("Plan success when detect collision. %f", t / info->duration);
					changeFSMExecState(EXEC_TRAJ, "SAFETY");
					return;
				} else {
					if (t - t_cur < emergency_time_) // 0.8s of emergency time
					{
						//ROS_WARN("Emergency stop! time=%f", t - t_cur);
						ROS_ERROR("[FSM Safety] EMERGENCY STOP Triggered! Obstacle/Swarm detected in %.2f seconds!", t - t_cur);
						changeFSMExecState(EMERGENCY_STOP, "SAFETY");
					} else {
						//ROS_WARN("current traj in collision, replan.");
						ROS_WARN("[FSM Safety] Future collision detected in %.2f seconds. Triggering REPLAN.", t - t_cur);
						changeFSMExecState(REPLAN_TRAJ, "SAFETY");
					}
					return;
				}
				break;
			}
		}
		j_start = 0;
	}
}

bool EGOReplanFSM::callEmergencyStop(Eigen::Vector3d stop_pos) {

	planner_manager_->EmergencyStop(stop_pos);

	traj_utils::msg::PolyTraj  poly_msg;
	traj_utils::msg::MINCOTraj MINCO_msg;
	polyTraj2ROSMsg(poly_msg, MINCO_msg);
	poly_traj_pub_.publish(poly_msg);
	broadcast_ploytraj_pub_.publish(MINCO_msg);

	return true;
}

/*
bool EGOReplanFSM::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj) {

	planner_manager_->getLocalTarget(planning_horizen_, start_pt_, final_goal_, local_target_pt_, local_target_vel_,
									 touch_goal_);

	bool plan_success =
		planner_manager_->reboundReplan(start_pt_, start_vel_, start_acc_, local_target_pt_, local_target_vel_,
										(have_new_target_ || flag_use_poly_init), flag_randomPolyTraj, touch_goal_);

	have_new_target_ = false;

	if (plan_success) {

		traj_utils::msg::PolyTraj  poly_msg;
		traj_utils::msg::MINCOTraj MINCO_msg;
		polyTraj2ROSMsg(poly_msg, MINCO_msg);
		poly_traj_pub_.publish(poly_msg);
		broadcast_ploytraj_pub_.publish(MINCO_msg);
	}

	return plan_success;
}

*/

bool EGOReplanFSM::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj) {

    // ===== 自适应 horizon 循环 =====
    // 每次从最大值开始尝试，逐步缩小 horizon，直到规划成功或到达最小值
    double horizon = planning_horizen_max_;  // 始终从最大值开始

	const double saved_glb_t = planner_manager_->traj_.global_traj.glb_t_of_lc_tgt;
    const double saved_last_glb_t = planner_manager_->traj_.global_traj.last_glb_t_of_lc_tgt;

    while (horizon >= adaptive_horizon_min_) {

		planner_manager_->traj_.global_traj.glb_t_of_lc_tgt = saved_glb_t;
        planner_manager_->traj_.global_traj.last_glb_t_of_lc_tgt = saved_last_glb_t;


        planner_manager_->getLocalTarget(horizon, start_pt_, final_goal_, 
                                         local_target_pt_, local_target_vel_, touch_goal_);

        bool plan_success =
            planner_manager_->reboundReplan(start_pt_, start_vel_, start_acc_, 
                                            local_target_pt_, local_target_vel_,
                                            (have_new_target_ || flag_use_poly_init), 
                                            flag_randomPolyTraj, touch_goal_);

        if (plan_success) {
            have_new_target_ = false;
            planning_horizen_ = horizon;  // 记录成功时的 horizon（可选，用于日志）

            //ROS_INFO("[Adaptive Horizon] Success with horizon = %.2f m", horizon);

            traj_utils::msg::PolyTraj  poly_msg;
            traj_utils::msg::MINCOTraj MINCO_msg;
            polyTraj2ROSMsg(poly_msg, MINCO_msg);
            poly_traj_pub_.publish(poly_msg);
            broadcast_ploytraj_pub_.publish(MINCO_msg);
            return true;
        }

        // 规划失败，缩小 horizon 再试
        horizon -= adaptive_horizon_step_;
        ROS_WARN("[Adaptive Horizon] Failed at horizon = %.2f m, reducing to %.2f m", 
                 horizon + adaptive_horizon_step_, horizon);
    }

    have_new_target_ = false;
	planner_manager_->traj_.global_traj.glb_t_of_lc_tgt = saved_glb_t;
    planner_manager_->traj_.global_traj.last_glb_t_of_lc_tgt = saved_last_glb_t;
    ROS_ERROR("[Adaptive Horizon] All horizon values exhausted, replan failed!");
    return false;
}

bool EGOReplanFSM::planFromGlobalTraj(const int trial_times /*=1*/) // zx-todo
{

	start_pt_  = odom_pos_;
	start_vel_ = odom_vel_;
	start_acc_.setZero();

	bool flag_random_poly_init;
	if (timesOfConsecutiveStateCalls().first == 1)
		flag_random_poly_init = false;
	else
		flag_random_poly_init = true;

	for (int i = 0; i < trial_times; i++) {
		if (callReboundReplan(true, flag_random_poly_init)) {
			return true;
		}
	}
	return false;
}

bool EGOReplanFSM::planFromLocalTraj(const int trial_times /*=1*/) {

	LocalTrajData *info	 = &planner_manager_->traj_.local_traj;
	double		   t_cur = ros::Time::now().toSec() - info->start_time;

   // --- 终极修复：平滑线性外推 ---
    if (t_cur <= info->duration) {
        // 1. 在轨迹有效期内，精确获取 5 次多项式状态
        start_pt_  = info->traj.getPos(t_cur);
        start_vel_ = info->traj.getVel(t_cur);
        start_acc_ = info->traj.getAcc(t_cur);
    } else {
        // 2. 轨迹超时后，进行安全的匀速线性外推 (防止 $t^5$ 爆炸，顺应物理惯性)
        double t_ex = t_cur - info->duration; // 超出的时间
        
        // 提取轨迹最后一刻的末端状态
        Eigen::Vector3d end_pt  = info->traj.getPos(info->duration);
        Eigen::Vector3d end_vel = info->traj.getVel(info->duration);

        // 顺着末端速度往前匀速推演，给无人机一个平滑过渡的“引导点”
        start_pt_  = end_pt + end_vel * t_ex;
        start_vel_ = end_vel;
        start_acc_.setZero(); // 加速度强制归零，防止二次项随时间发散
    }



	// start_pt_  = info->traj.getPos(t_cur);
	// start_vel_ = info->traj.getVel(t_cur);
	// start_acc_ = info->traj.getAcc(t_cur);

	bool success = callReboundReplan(false, false);

	if (!success) {
		success = callReboundReplan(true, false);
		if (!success) {
			for (int i = 0; i < trial_times; i++) {
				success = callReboundReplan(true, true);
				if (success)
					break;
			}
			if (!success) {
				return false;
			}
		}
	}

	return true;
}


//bool EGOReplanFSM::planNextWaypoint(const Eigen::Vector3d next_wp) {
bool EGOReplanFSM::planNextWaypoint(const Eigen::Vector3d next_wp, bool flag_2replan) {
	// odom_pos_/odom_vel_ are indeterminate until the first odometryCallback (stack object,
	// Eigen does not zero-initialize). A global trajectory from that start poisons every later
	// getLocalTarget(): the local target collapses onto the bogus start, replanning fails until
	// EMERGENCY_STOP drops into WAIT_TARGET with no way back. Refuse instead: the INIT state
	// plans the first preset waypoint once odom is in; rviz/signpost goals are dropped.
	if (!have_odom_) {
		ROS_WARN_THROTTLE(1.0, "[planNextWP] no odometry yet, refusing to plan WP%d from an unknown start", wpt_id_);
		return false;
	}

	// The formation frame follows the center path leg this waypoint ends (also when the goal is
	// shifted off an obstacle: the leg depends on wpt_id_ only).
	if (formation_.enable)
		planner_manager_->setFormationLeg(formationLeg(wpt_id_));

	bool						 success = false;
	std::vector<Eigen::Vector3d> one_pt_wps;
	one_pt_wps.push_back(next_wp);

	// Save old local trajectory before planGlobalTrajWaypoints destroys it.
	// setGlobalTraj resets local_traj.duration=0 and last_glb_t_of_lc_tgt=-1,
	// which prevents planFromLocalTraj from sampling accurate (p,v,a) for the
	// new trajectory's start state, causing velocity discontinuity at high speed.
	LocalTrajData saved_local_traj = planner_manager_->traj_.local_traj;

	success = planner_manager_->planGlobalTrajWaypoints(odom_pos_, odom_vel_, Eigen::Vector3d::Zero(), one_pt_wps,
														Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

	// visualization_->displayGoalPoint(next_wp, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, 0);

	if (success) {


		Eigen::Vector3d safe_wp = next_wp;
		bool wp_was_in_collision = planner_manager_->grid_map_->getInflateOccupancy(safe_wp);
		// ROS_INFO("[planNextWP] next_wp (%.2f,%.2f,%.2f) collision=%d, drone (%.2f,%.2f,%.2f), WP%d",
		//          next_wp(0), next_wp(1), next_wp(2), wp_was_in_collision,
		//          odom_pos_(0), odom_pos_(1), odom_pos_(2), wpt_id_);
		if (wp_was_in_collision) {
			ROS_WARN("[planNextWP] Target in collision! BFS searching...");
			Eigen::Vector3d pdir = odom_pos_ - safe_wp;
			pdir(2) = 0.0;
			Eigen::Vector3d bfs_result;
			if (planner_manager_->grid_map_->findNearestFreePoint(safe_wp, bfs_result, bfs_search_radius_, pdir)) {
				ROS_INFO("[planNextWP] BFS result: (%.2f,%.2f,%.2f), dist from drone=%.2f",
				         bfs_result(0), bfs_result(1), bfs_result(2),
				         (odom_pos_ - bfs_result).head<2>().norm());
				safe_wp = bfs_result;
				planner_manager_->planGlobalTrajWaypoints(odom_pos_, odom_vel_, Eigen::Vector3d::Zero(), {safe_wp}, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
			} else {
				ROS_ERROR("[planNextWP] BFS FAILED! No free point within %.1fm", bfs_search_radius_);
				planner_manager_->traj_.local_traj = saved_local_traj;
				return false;
			}
		}
		final_goal_ = safe_wp;

		// Restore old local trajectory so the subsequent planFromLocalTraj
		// (triggered by REPLAN_TRAJ) can sample accurate (p,v,a) from the
		// old trajectory polynomial, ensuring C2-continuous handover.
		planner_manager_->traj_.local_traj = saved_local_traj;

		// ================= 发布当前航点的位置、目标偏航角和预瞄时间给 traj_server =================
        geometry_msgs::msg::Twist wp_cmd_msg;

        // 判断：如果是预设航点模式 (flight_type=2)
        if (target_type_ == TARGET_TYPE::PRESET_TARGET && wpt_id_ < waypoint_num_) {
            // linear = 航点位置
            wp_cmd_msg.linear.x = waypoints_[wpt_id_][0];
            wp_cmd_msg.linear.y = waypoints_[wpt_id_][1];
            wp_cmd_msg.linear.z = waypoints_[wpt_id_][2];
            // angular = yaw / lookahead / wp_id
            wp_cmd_msg.angular.x = waypoint_yaws_[wpt_id_];
            wp_cmd_msg.angular.y = waypoint_lookaheads_[wpt_id_];
            wp_cmd_msg.angular.z = wpt_id_;
        } else {
            // 非预设模式或越界，发默认值（不触发预瞄）
            wp_cmd_msg.angular.z = -1.0;
        }
        
        next_wp_pub_.publish(wp_cmd_msg);
        // ======================================================================




		/*** display ***/
		constexpr double		step_size_t = 0.1;
		int						i_end		= floor(planner_manager_->traj_.global_traj.duration / step_size_t);
		vector<Eigen::Vector3d> gloabl_traj(i_end);
		for (int i = 0; i < i_end; i++) {
			gloabl_traj[i] = planner_manager_->traj_.global_traj.traj.getPos(i * step_size_t);
		}

		have_target_	 = true;
		have_new_target_ = true;

		/*** FSM ***/
		/*if (exec_state_ != WAIT_TARGET) {
			while (exec_state_ != EXEC_TRAJ) {
				ros::spinOnce();
				ros::Duration(0.001).sleep();
			}
			changeFSMExecState(REPLAN_TRAJ, "TRIG");
		}*/
		/*** FSM ***/
		if (exec_state_ != WAIT_TARGET && flag_2replan && exec_state_ != EMERGENCY_STOP) {
			ros::Time start_time = ros::Time::now();
			ros::Duration timeout(0.5); 
			while (exec_state_ != EXEC_TRAJ) {
				ros::spinOnce();
				ros::Duration(0.001).sleep();
				if (ros::Time::now() - start_time > timeout) {
					ROS_WARN("Timeout waiting for state to change to EXEC_TRAJ.");
					return false; 
				}
			}
			changeFSMExecState(REPLAN_TRAJ, "TRIG");
		}
		else if (exec_state_ == EMERGENCY_STOP) {
			return true;
		}

		// visualization_->displayGoalPoint(final_goal_, Eigen::Vector4d(1, 0, 0, 1), 0.3, 0);
		visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
	} else {
		ROS_ERROR("Unable to generate global trajectory!");
	}

	return success;
}

/*bool EGOReplanFSM::mondifyInCollisionFinalGoal() {
	if (planner_manager_->grid_map_->getInflateOccupancy(final_goal_)) {
		Eigen::Vector3d orig_goal = final_goal_;
		double			t_step	  = planner_manager_->grid_map_->getResolution() / planner_manager_->pp_.max_vel_;
		for (double t = planner_manager_->traj_.global_traj.duration; t > 0; t -= t_step) {
			Eigen::Vector3d pt = planner_manager_->traj_.global_traj.traj.getPos(t);
			if (!planner_manager_->grid_map_->getInflateOccupancy(pt)) {
				if (planNextWaypoint(pt)) // final_goal_=pt inside if success
				{
					ROS_INFO("Current in-collision waypoint (%.3f, %.3f %.3f) has been modified to (%.3f, %.3f %.3f)",
							 orig_goal(0), orig_goal(1), orig_goal(2), final_goal_(0), final_goal_(1), final_goal_(2));
					return true;
				}
			}

			if (t <= t_step) {
				ROS_ERROR("Can't find any collision-free point on global traj.");
			}
		}
	}

	return false;
}*/
/*bool EGOReplanFSM::mondifyInCollisionFinalGoal() {
    if (planner_manager_->grid_map_->getInflateOccupancy(final_goal_)) {
        Eigen::Vector3d orig_goal = final_goal_;
        
        // t_step is the detection precision, do not change this value
        double t_step = planner_manager_->grid_map_->getResolution() / planner_manager_->pp_.max_vel_;
        
        for (double t = planner_manager_->traj_.global_traj.duration; t > 0; t -= t_step) {
            Eigen::Vector3d pt = planner_manager_->traj_.global_traj.traj.getPos(t);
            
            // Once the edge of the obstacle is precisely found
            if (!planner_manager_->grid_map_->getInflateOccupancy(pt)) {
                
                // ==========================================
                // [NEW]: Additional retreat distance logic (consistent with planNextWaypoint)
                // ==========================================
                double extra_retreat_dist = 0.5; // e.g., an additional retreat of 0.5 meters
                double extra_t = extra_retreat_dist / planner_manager_->pp_.max_vel_; 
                double final_safe_t = std::max(0.0, t - extra_t); // Ensure it doesn't retreat past the starting point
                
                // Get the final safe point after retreating
                Eigen::Vector3d safe_wp = planner_manager_->traj_.global_traj.traj.getPos(final_safe_t);
                // ==========================================

                // Note: pass the calculated safe_wp to planNextWaypoint
                if (planNextWaypoint(safe_wp)) 
                {
                    ROS_INFO("Current in-collision waypoint (%.2f, %.2f, %.2f) has been modified to (%.2f, %.2f, %.2f) with %.1fm margin",
                             orig_goal(0), orig_goal(1), orig_goal(2), final_goal_(0), final_goal_(1), final_goal_(2), extra_retreat_dist);
                    return true;
                }
            }

            if (t <= t_step) {
                ROS_ERROR("Can't find any collision-free point on global traj.");
            }
        }
    }

    return false;
}*/

bool EGOReplanFSM::mondifyInCollisionFinalGoal() {
    // Check if goal itself is in inflated occupancy
    bool goal_directly_blocked = planner_manager_->grid_map_->getInflateOccupancy(final_goal_);
    bool goal_blocked = goal_directly_blocked;
    Eigen::Vector3d nearby_obstacle_pos = final_goal_;

    // Also check: are there obstacles NEAR the goal within obstacle_clearance_soft?
    // If yes, the optimizer cannot plan a collision-free trajectory to this goal.
    if (!goal_blocked) {
        const double check_r = goal_nearby_obstacle_radius_;
        const int n_dirs = 8;
        const double radii[] = {check_r * 0.5, check_r};
        for (int r = 0; r < 2 && !goal_blocked; r++) {
            for (int i = 0; i < n_dirs && !goal_blocked; i++) {
                double angle = 2.0 * M_PI * i / n_dirs;
                Eigen::Vector3d sample = final_goal_;
                sample(0) += radii[r] * cos(angle);
                sample(1) += radii[r] * sin(angle);
                if (planner_manager_->grid_map_->getInflateOccupancy(sample)) {
                    goal_blocked = true;
                    nearby_obstacle_pos = sample;
                    ROS_WARN("[mondify] goal (%.2f,%.2f,%.2f) NOT in collision but obstacle found at (%.2f,%.2f) dist=%.2fm",
                             final_goal_(0), final_goal_(1), final_goal_(2),
                             sample(0), sample(1), radii[r]);
                }
            }
        }
    }

    if (goal_blocked) {
        Eigen::Vector3d orig_goal = final_goal_;
        Eigen::Vector3d safe_pt;

        // ===== CASE 1: Proximity triggered (goal cell free, obstacle nearby) =====
        // BFS would return goal itself since it's free. Instead, shift goal away from obstacle.
        if (!goal_directly_blocked) {
            Eigen::Vector3d away_dir = (orig_goal - nearby_obstacle_pos);
            away_dir(2) = 0.0;
            double away_norm = away_dir.head<2>().norm();

            ROS_WARN("[mondify] PROXIMITY: goal (%.2f,%.2f,%.2f), obstacle at (%.2f,%.2f), away_norm=%.2f, drone (%.2f,%.2f,%.2f), WP%d",
                     orig_goal(0), orig_goal(1), orig_goal(2),
                     nearby_obstacle_pos(0), nearby_obstacle_pos(1), away_norm,
                     odom_pos_(0), odom_pos_(1), odom_pos_(2), wpt_id_);

            if (away_norm > 1e-3) {
                away_dir /= away_norm;
                Eigen::Vector3d shifted_goal = orig_goal;
                shifted_goal(0) += away_dir(0) * goal_nearby_obstacle_radius_;
                shifted_goal(1) += away_dir(1) * goal_nearby_obstacle_radius_;

                // Anti ping-pong: check if shifted goal also has nearby obstacles
                bool shifted_has_obstacle = false;
                {
                    const double cr = goal_nearby_obstacle_radius_;
                    const double rr[] = {cr * 0.5, cr};
                    for (int r = 0; r < 2 && !shifted_has_obstacle; r++) {
                        for (int i = 0; i < 8 && !shifted_has_obstacle; i++) {
                            double a = 2.0 * M_PI * i / 8.0;
                            Eigen::Vector3d s = shifted_goal;
                            s(0) += rr[r] * cos(a);
                            s(1) += rr[r] * sin(a);
                            if (planner_manager_->grid_map_->getInflateOccupancy(s))
                                shifted_has_obstacle = true;
                        }
                    }
                }
                if (shifted_has_obstacle) {
                    ROS_WARN("[mondify] PROXIMITY: shifted goal (%.2f,%.2f) also has nearby obstacles, skip shift to avoid ping-pong WP%d",
                             shifted_goal(0), shifted_goal(1), wpt_id_);
                    return false;  // Current goal cell is free — let optimizer handle soft clearance
                }

                //ROS_INFO("[mondify] PROXIMITY: trying shifted goal (%.2f,%.2f,%.2f)", shifted_goal(0), shifted_goal(1), shifted_goal(2));

                if (!planner_manager_->grid_map_->getInflateOccupancy(shifted_goal)) {
                    if (planNextWaypoint(shifted_goal, false)) {
                        // ROS_INFO("[mondify] PROXIMITY: goal shifted from (%.3f,%.3f) to (%.3f,%.3f)",
                        //          orig_goal(0), orig_goal(1), final_goal_(0), final_goal_(1));
                        return true;
                    }
                    ROS_WARN("[mondify] PROXIMITY: planNextWaypoint(shifted) failed");
                } else {
                    ROS_WARN("[mondify] PROXIMITY: shifted goal (%.2f,%.2f) also in collision", shifted_goal(0), shifted_goal(1));
                }
            }

            // Proximity shift failed — skip to next WP
            if (target_type_ == TARGET_TYPE::PRESET_TARGET && wpt_id_ + 1 < waypoint_num_) {
                ROS_WARN("[mondify] PROXIMITY: shift failed, skipping WP%d -> WP%d", wpt_id_, wpt_id_ + 1);
                wpt_id_++;
                if (planNextWaypoint(wps_[wpt_id_], false)) {
                    return true;
                }
            }
            ROS_ERROR("[mondify] PROXIMITY: all fallbacks exhausted.");
            return false;
        }

        // ===== CASE 2: Goal directly in collision — use BFS =====
        Eigen::Vector3d preferred_dir = odom_pos_ - final_goal_;
        preferred_dir(2) = 0.0;
        double pdir_norm = preferred_dir.norm();

        ROS_WARN("[mondify] goal (%.2f,%.2f,%.2f) DIRECTLY IN COLLISION, drone (%.2f,%.2f,%.2f), pdir=(%.2f,%.2f) norm=%.2f, WP%d",
                 final_goal_(0), final_goal_(1), final_goal_(2),
                 odom_pos_(0), odom_pos_(1), odom_pos_(2),
                 preferred_dir(0), preferred_dir(1), pdir_norm, wpt_id_);

        if (planner_manager_->grid_map_->findNearestFreePoint(final_goal_, safe_pt, bfs_search_radius_, preferred_dir)) {
            double dist_drone_to_safe = (odom_pos_ - safe_pt).head<2>().norm();
            double dist_goal_to_safe = (orig_goal - safe_pt).head<2>().norm();
            // ROS_INFO("[mondify] BFS found safe_pt (%.2f,%.2f,%.2f), dist_drone=%.2f, dist_goal=%.2f, no_replan_thresh=%.2f",
            //          safe_pt(0), safe_pt(1), safe_pt(2), dist_drone_to_safe, dist_goal_to_safe, no_replan_thresh_);

            // If drone is already at/past the safe point, skip to next WP
            if (dist_drone_to_safe < no_replan_thresh_ &&
                target_type_ == TARGET_TYPE::PRESET_TARGET && wpt_id_ + 1 < waypoint_num_) {
                ROS_WARN("[mondify] Drone already near BFS safe point (dist=%.2fm), skipping WP%d -> WP%d",
                         dist_drone_to_safe, wpt_id_, wpt_id_ + 1);
                wpt_id_++;
                if (planNextWaypoint(wps_[wpt_id_], false)) {
                    return true;
                }
                ROS_WARN("[mondify] planNextWaypoint(WP%d) failed after skip", wpt_id_);
            }

            if (planNextWaypoint(safe_pt, false)) {
                //ROS_INFO("[mondify] In-collision goal (%.3f,%.3f,%.3f) modified to (%.3f,%.3f,%.3f), drone at (%.3f,%.3f,%.3f)",
                        //  orig_goal(0), orig_goal(1), orig_goal(2), final_goal_(0), final_goal_(1), final_goal_(2),
                        //  odom_pos_(0), odom_pos_(1), odom_pos_(2));
                return true;
            }
            ROS_WARN("[mondify] planNextWaypoint(safe_pt) failed!");
        } else {
            ROS_ERROR("[mondify] BFS findNearestFreePoint FAILED! No free point within %.1fm", bfs_search_radius_);
        }

        // BFS safe point failed to plan — skip this blocked WP
        if (target_type_ == TARGET_TYPE::PRESET_TARGET && wpt_id_ + 1 < waypoint_num_) {
            ROS_WARN("[mondify] BFS safe point unreachable, skipping blocked WP%d -> WP%d", wpt_id_, wpt_id_ + 1);
            wpt_id_++;
            if (planNextWaypoint(wps_[wpt_id_], false)) {
                return true;
            }
        }

        ROS_ERROR("[mondify] Can't find collision-free point near goal. All fallbacks exhausted.");
    }

    return false;
}

void EGOReplanFSM::waypointCallback(const quadrotor_msgs::msg::GoalSet::SharedPtr &msg) {
	if (msg->drone_id != planner_manager_->pp_.drone_id || msg->goal[2] < wp_z_reject_thresh_)
		return;

	ROS_INFO("Received goal 01: %f, %f, %f", msg->goal[0], msg->goal[1], msg->goal[2]);

	Eigen::Vector3d end_wp(msg->goal[0], msg->goal[1], msg->goal[2]);
	if (planNextWaypoint(end_wp,true)) {
		have_trigger_ = true;
	}
}

void EGOReplanFSM::rviz_waypointCallback(const geometry_msgs::msg::PoseStamped::SharedPtr &msg) {
	// if (msg->pose.position.z < -0.1)
	// 	return;

	// ROS_INFO("Received goal: %.2f, %.2f, %.2f", msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);

	// double z = 1.0;
	// if (msg->pose.position.z > 1.0)
	// 	msg->pose.position.z = z;

	// Eigen::Vector3d end_wp(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z); // 发来的目标点的z值是0,就按照1处理
	// if (planNextWaypoint(end_wp)) {
	// 	have_trigger_ = true;
	// }
	if (msg->pose.position.z < wp_z_reject_thresh_)
        return;

    ROS_INFO("Received goal 02: %.2f, %.2f, %.2f", msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);

   
    double final_z = msg->pose.position.z;

    if (final_z < 0.1) {
        final_z = default_flight_height_;
    }
    
    
     if (final_z > max_flight_height_) final_z = default_flight_height_; 
    // ----------------

    Eigen::Vector3d end_wp(msg->pose.position.x, msg->pose.position.y, final_z); 
    
    if (planNextWaypoint(end_wp,true)) {
        have_trigger_ = true;
    }

}

void EGOReplanFSM::rviz_waypoint2Callback(const geometry_msgs::msg::PointStamped::ConstPtr &msg) {
	// if (msg->point.z < -0.1)
	// 	return;

	// ROS_INFO("Received goal: %.2f, %.2f, %.2f", msg->point.x, msg->point.y, msg->point.z);

	// double z = 1.0;
	// if (msg->point.z > 1.0)
	// 	msg->point.z = z;
	// Eigen::Vector3d end_wp(msg->point.x, msg->point.y, msg->point.z); // 发来的目标点的z值是0,就按照1处理
	// if (planNextWaypoint(end_wp)) {
	// 	have_trigger_ = true;
	// }
	if (msg->point.z < wp_z_reject_thresh_)
        return;

    ROS_INFO("Received goal 03: %.2f, %.2f, %.2f", msg->point.x, msg->point.y, msg->point.z);

    // --- 修改开始 ---
    // 使用局部变量 final_z，解决 const 报错和逻辑错误
    double final_z = msg->point.z;

    // 如果 RViz 点的高度接近 0，强制改为默认高度
    if (final_z < 0.1) {
        final_z = default_flight_height_; 
    }
	if (final_z > max_flight_height_) final_z = default_flight_height_; 
    // ----------------

    Eigen::Vector3d end_wp(msg->point.x, msg->point.y, final_z);
    
    if (planNextWaypoint(end_wp,true)) {
        have_trigger_ = true;
    }
}

void EGOReplanFSM::readGivenWps() {
	if (waypoint_num_ <= 0) {
		ROS_ERROR("Wrong waypoint_num_ = %d", waypoint_num_);
		return;
	}

	wps_.resize(waypoint_num_);
	for (int i = 0; i < waypoint_num_; i++) {
		wps_[i](0) = waypoints_[i][0];
		wps_[i](1) = waypoints_[i][1];
		wps_[i](2) = waypoints_[i][2];
	}

	for (size_t i = 0; i < (size_t)waypoint_num_; i++) {
		visualization_->displayGoalPoint(wps_[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
		ros::Duration(0.001).sleep();
	}

	// The first global trajectory (planNextWaypoint(wps_[0])) is planned by the INIT state of
	// execFSMCallback once have_odom_ is true, never from here.
	wpt_id_ = 0;
}

void EGOReplanFSM::markerDetectionCallback(const std_msgs::msg::String::ConstPtr &msg) {
	ROS_INFO("[MarkerDetection] %s", msg->data.c_str());

	// Parse detections from JSON: {"detections":[{"id":3,"x":0.12,"y":-0.03,"z":1.45},...]}
	const std::string &s = msg->data;
	size_t pos = 0;

	// Get rotation matrix from body frame to world frame
	Eigen::Matrix3d R_body2world = odom_orient_.toRotationMatrix();

	while (true) {
		// Find next "id":
		size_t id_pos = s.find("\"id\":", pos);
		if (id_pos == std::string::npos) break;

		auto parseField = [&](const std::string &key, size_t search_from) -> double {
			size_t kp = s.find("\"" + key + "\":", search_from);
			if (kp == std::string::npos) return 0.0;
			size_t vp = s.find(':', kp) + 1;
			return std::stod(s.substr(vp));
		};

		int det_id = std::stoi(s.substr(s.find(':', id_pos) + 1));
		double lx = parseField("x", id_pos);
		double ly = parseField("y", id_pos);
		double lz = parseField("z", id_pos);

		// Rotate body-frame detection to world frame, then add drone position
		Eigen::Vector3d p_body(lx, ly, lz);
		Eigen::Vector3d p_world = odom_pos_ + R_body2world * p_body;
		double body_dist = p_body.norm();

		ROS_INFO("[MarkerDetection] Signpost id=%d | body=(%.2f,%.2f,%.2f) dist=%.2f | drone=(%.2f,%.2f,%.2f) | world=(%.2f,%.2f,%.2f)",
		         det_id, lx, ly, lz, body_dist,
		         odom_pos_(0), odom_pos_(1), odom_pos_(2),
		         p_world(0), p_world(1), p_world(2));

		// Signpost-based waypoint update
		if (enable_signpost_wp_update_) {
			auto it = signpost_trackers_.find(det_id);
			if (it != signpost_trackers_.end() && !it->second.locked) {
				SignpostTracker &tracker = it->second;
				double w = 1.0 / (body_dist * body_dist + 1e-6);
				tracker.weighted_sum_x += w * p_world(0);
				tracker.weighted_sum_y += w * p_world(1);
				tracker.total_weight += w;
				tracker.count++;
				if (body_dist < signpost_close_dist_) {
					tracker.close_count++;
				}

				ROS_INFO("[Signpost] id=%d accumulating: count=%d, close_count=%d, weight=%.4f",
				         det_id, tracker.count, tracker.close_count, tracker.total_weight);

				// Check trigger conditions
				if (tracker.count >= (int)signpost_min_count_ && tracker.close_count >= (int)signpost_min_close_count_) {
					tracker.locked = true;

					double est_x = tracker.weighted_sum_x / tracker.total_weight;
					double est_y = tracker.weighted_sum_y / tracker.total_weight;

					int wp_idx = signpost_to_wp_[det_id];
					double opening_x = est_x + signpost_offsets_[wp_idx][0];
					double opening_y = est_y + signpost_offsets_[wp_idx][1];

					double old_x = wps_[wp_idx](0);
					double old_y = wps_[wp_idx](1);

					wps_[wp_idx](0) = opening_x;
					wps_[wp_idx](1) = opening_y;
					// Keep original z
					waypoints_[wp_idx][0] = opening_x;
					waypoints_[wp_idx][1] = opening_y;

					ROS_WARN("[Signpost] WP %d UPDATED via signpost id=%d: signpost_est=(%.2f,%.2f) + offset=(%.2f,%.2f) -> opening=(%.2f,%.2f) (was %.2f,%.2f)",
					         wp_idx, det_id, est_x, est_y,
					         signpost_offsets_[wp_idx][0], signpost_offsets_[wp_idx][1],
					         opening_x, opening_y, old_x, old_y);

					// If we are currently heading to this waypoint, replan
					if (wpt_id_ == wp_idx) {
						ROS_WARN("[Signpost] Currently targeting WP %d, triggering replan", wp_idx);
						planNextWaypoint(wps_[wpt_id_]);
					}
				}
			}
		}

		pos = id_pos + 4;
	}
}

void EGOReplanFSM::mandatoryStopCallback(const std_msgs::msg::Empty &msg) {
	mandatory_stop_ = true;
	ROS_ERROR("Received a mandatory stop command!");
	changeFSMExecState(EMERGENCY_STOP, "Mandatory Stop");
	enable_fail_safe_ = false;
}

void EGOReplanFSM::odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg) {
	odom_pos_(0) = msg->pose.pose.position.x;
	odom_pos_(1) = msg->pose.pose.position.y;
	odom_pos_(2) = msg->pose.pose.position.z;

	odom_orient_.w() = msg->pose.pose.orientation.w;
	odom_orient_.x() = msg->pose.pose.orientation.x;
	odom_orient_.y() = msg->pose.pose.orientation.y;
	odom_orient_.z() = msg->pose.pose.orientation.z;

	// nav_msgs/Odometry carries twist in child_frame_id (the FCU/body frame), per the
	// ROS spec, and FAST-LIO follows it (fcu_body_twist() rotates world->body before
	// publishing). Everything downstream here -- start_vel_ in planFromGlobalTraj(),
	// and the start velocity handed to planGlobalTrajWaypoints() in planNextWaypoint()
	// -- treats odom_vel_ as a WORLD-frame velocity, so it must be rotated back.
	// Without this, the replan start velocity is wrong by |R - I|*|v| whenever the
	// drone's heading has left its initial yaw (a full 2*|v_xy| at 180 deg), which
	// showed up as a trajectory jump at waypoint switches. px4ctrl does the same
	// rotation in Odom_Data_t::feed() (see VEL_IN_BODY in px4ctrl/src/input.cpp).
	// The uav_simulator odom sources break the spec and publish WORLD-frame twist;
	// their param file (include/advanced_param.xml) sets fsm/odom_twist_in_body=false
	// to skip the rotation, otherwise sim replans start with R*v_world.
	Eigen::Vector3d vel(msg->twist.twist.linear.x, msg->twist.twist.linear.y, msg->twist.twist.linear.z);
	odom_vel_ = odom_twist_in_body_ ? odom_orient_ * vel : vel;

	have_odom_ = true;
	// ROS_INFO_THROTTLE(0.5, "Drone %d Pos: [%.2f, %.2f, %.2f], Speed: %.2f -> WP%d",
    //                   planner_manager_->pp_.drone_id, 
    //                   odom_pos_(0), odom_pos_(1), odom_pos_(2),
    //                   odom_vel_.norm(), 
    //                   wpt_id_);
}

void EGOReplanFSM::triggerCallback(const geometry_msgs::msg::PoseStamped::SharedPtr &msg) {
	have_trigger_ = true;
	ROS_INFO("Triggered to follow a series of waypoints!");
}

void EGOReplanFSM::RecvBroadcastMINCOTrajCallback(const traj_utils::msg::MINCOTraj::ConstSharedPtr &msg) {
	const size_t recv_id = (size_t)msg->drone_id;
	if ((int)recv_id == planner_manager_->pp_.drone_id) // myself
		return;

	

	if (msg->drone_id < 0) {
		ROS_ERROR("drone_id < 0 is not allowed in a swarm system!");
		return;
	}
	if (msg->order != 5) {
		ROS_ERROR("Only support trajectory order equals 5 now!");
		return;
	}
	if (msg->duration.size() != (msg->inner_x.size() + 1)) {
		ROS_ERROR("WRONG trajectory parameters.");
		return;
	}
	if (planner_manager_->traj_.swarm_traj.size() > recv_id &&
		planner_manager_->traj_.swarm_traj[recv_id].drone_id == (int)recv_id &&
		ros::Time(msg->start_time).toSec() - planner_manager_->traj_.swarm_traj[recv_id].start_time <= 0) {
		ROS_WARN("Received drone %d's trajectory out of order or duplicated, abandon it.", (int)recv_id);
		return;
	}

	
    

	ros::Time t_now = ros::Time::now();

	double time_diff = (t_now - msg->start_time).toSec();
    
    
    if (std::abs(time_diff) > 0.1) {
        ROS_WARN_THROTTLE(1.0, "[Swarm Net] High latency/Sync issue! From Drone %d: Diff = %.3f s", 
                          msg->drone_id, time_diff);
    }

	
	if (abs((t_now - msg->start_time).toSec()) > 0.25) {

		if (abs((t_now - msg->start_time).toSec()) <
			10.0) // 10 seconds offset, more likely to be caused by unsynced system time.
		{
			ROS_WARN("Time stamp diff: Local - Remote Agent %d = %fs", msg->drone_id,
					 (t_now - msg->start_time).toSec());
		} else {
			ROS_ERROR("Time stamp diff: Local - Remote Agent %d = %fs, swarm time seems not synchronized, abandon!",
					  msg->drone_id, (t_now - msg->start_time).toSec());
			return;
		}
	}

	/* Fill up the buffer */
	if (planner_manager_->traj_.swarm_traj.size() <= recv_id) {
		for (size_t i = planner_manager_->traj_.swarm_traj.size(); i <= recv_id; i++) {
			LocalTrajData blank;
			blank.drone_id	 = -1;
			blank.start_time = 0.0;
			planner_manager_->traj_.swarm_traj.push_back(blank);
		}
	}

	if (ros::Time(msg->start_time).toSec() <=
		planner_manager_->traj_.swarm_traj[recv_id].start_time) // This must be called after buffer fill-up
	{
		ROS_WARN("Old traj received, ignored.");
		return;
	}


	int my_id = planner_manager_->pp_.drone_id;
	Eigen::Vector2d offset(0.0, 0.0);
    if (start_offsets_.count(my_id) && start_offsets_.count(recv_id)) {
        offset = start_offsets_[recv_id] - start_offsets_[my_id];
    } else {
        ROS_ERROR("Drone ID %d or %d not found in start_offsets_ table!", my_id, (int)recv_id);
    }

	/* Parse and store data */

	int							piece_nums = msg->duration.size();
	Eigen::Matrix<double, 3, 3> headState, tailState;

	headState << msg->start_p[0] + offset(0), msg->start_v[0], msg->start_a[0], 
	             msg->start_p[1] + offset(1), msg->start_v[1], msg->start_a[1],
				 msg->start_p[2],             msg->start_v[2], msg->start_a[2];

	tailState << msg->end_p[0] + offset(0), msg->end_v[0], msg->end_a[0], 
	             msg->end_p[1] + offset(1), msg->end_v[1], msg->end_a[1],
		         msg->end_p[2],             msg->end_v[2], msg->end_a[2];

	Eigen::MatrixXd innerPts(3, piece_nums - 1);
	Eigen::VectorXd durations(piece_nums);
	for (int i = 0; i < piece_nums - 1; i++)
		innerPts.col(i) << msg->inner_x[i] + offset(0), msg->inner_y[i] + offset(1), msg->inner_z[i];

	for (int i = 0; i < piece_nums; i++)
		durations(i) = msg->duration[i];
	poly_traj::MinJerkOpt MJO;
	MJO.reset(headState, tailState, piece_nums);
	MJO.generate(innerPts, durations);

	/* Ignore the trajectories that are far away */
	Eigen::MatrixXd cps_chk	 = MJO.getInitConstraintPoints(5); // K = 5, such accuracy is sufficient
	bool			far_away = true;
	for (int i = 0; i < cps_chk.cols(); ++i) {
		if ((cps_chk.col(i) - odom_pos_).norm() <
			planner_manager_->pp_.planning_horizen_ * 4 / 3) // close to me that can not be ignored
		{
			far_away = false;
			break;
		}
	}
	// Formation teammates are always kept: the formation cost needs every one of them, near or far.
	const bool formation_member = formation_.enable && formation_.slotOf((int)recv_id) >= 0;
	if (!far_away || !have_recv_pre_agent_ || formation_member) // Accept a far traj if no previous agent received
	{
		ROS_INFO("[Swarm Traj Recv] Accepted traj - drone_id: %d, traj_id: %d, start_time: %f", 
                 (int)recv_id, 
                 (int)msg->traj_id, 
                 ros::Time(msg->start_time).toSec());
				 
		poly_traj::Trajectory trajectory						  = MJO.getTraj();
		planner_manager_->traj_.swarm_traj[recv_id].traj		  = trajectory;
		planner_manager_->traj_.swarm_traj[recv_id].drone_id	  = recv_id;
		planner_manager_->traj_.swarm_traj[recv_id].traj_id		  = msg->traj_id;
		planner_manager_->traj_.swarm_traj[recv_id].start_time	  = ros::Time(msg->start_time).toSec();
		planner_manager_->traj_.swarm_traj[recv_id].duration	  = trajectory.getTotalDuration();
		planner_manager_->traj_.swarm_traj[recv_id].start_pos	  = trajectory.getPos(0.0);
		planner_manager_->traj_.swarm_traj[recv_id].des_clearance = msg->des_clearance;

		/* Check Collision */
		if (planner_manager_->checkCollision(recv_id)) {
			changeFSMExecState(REPLAN_TRAJ, "SWARM_CHECK");
		}

		/* Check if receive agents have lower drone id */
		/*if (!have_recv_pre_agent_) {
			if ((int)planner_manager_->traj_.swarm_traj.size() >= planner_manager_->pp_.drone_id) {
				for (int i = 0; i < planner_manager_->pp_.drone_id; ++i) {
					if (planner_manager_->traj_.swarm_traj[i].drone_id != i) {
						break;
					}

					have_recv_pre_agent_ = true;
				}
			}
		}*/
		if (!have_recv_pre_agent_) {
			if ((int)planner_manager_->traj_.swarm_traj.size() >= planner_manager_->pp_.drone_id) {
				bool all_pre_agents_received = true;
				for (int i = 0; i < planner_manager_->pp_.drone_id; ++i) {
					if (planner_manager_->traj_.swarm_traj[i].drone_id != i) {
						all_pre_agents_received = false;
						break;
					}
				}
				if (all_pre_agents_received) {
					have_recv_pre_agent_ = true;
					recv_pre_agent_time_ = ros::Time::now();
				}
			}
		}
	} else {
		planner_manager_->traj_.swarm_traj[recv_id].drone_id = -1; // Means this trajectory is invalid
	}
}

void EGOReplanFSM::polyTraj2ROSMsg(traj_utils::msg::PolyTraj &poly_msg, traj_utils::msg::MINCOTraj &MINCO_msg) {

	auto			data	  = &planner_manager_->traj_.local_traj;
	Eigen::VectorXd durs	  = data->traj.getDurations();
	int				piece_num = data->traj.getPieceNum();

	poly_msg.drone_id	= planner_manager_->pp_.drone_id;
	poly_msg.traj_id	= data->traj_id;
	poly_msg.start_time = ros::Time(data->start_time);
	poly_msg.order		= 5; // todo, only support order = 5 now.
	poly_msg.duration.resize(piece_num);
	poly_msg.coef_x.resize(6 * piece_num);
	poly_msg.coef_y.resize(6 * piece_num);
	poly_msg.coef_z.resize(6 * piece_num);
	for (int i = 0; i < piece_num; ++i) {
		poly_msg.duration[i] = durs(i);

		poly_traj::CoefficientMat cMat = data->traj.getPiece(i).getCoeffMat();
		int						  i6   = i * 6;
		for (int j = 0; j < 6; j++) {
			poly_msg.coef_x[i6 + j] = cMat(0, j);
			poly_msg.coef_y[i6 + j] = cMat(1, j);
			poly_msg.coef_z[i6 + j] = cMat(2, j);
		}
	}

	MINCO_msg.drone_id	 = planner_manager_->pp_.drone_id;
	MINCO_msg.traj_id	 = data->traj_id;
	MINCO_msg.start_time = ros::Time(data->start_time);
	MINCO_msg.order		 = 5; // todo, only support order = 5 now.
	MINCO_msg.duration.resize(piece_num);
	MINCO_msg.des_clearance = planner_manager_->getSwarmClearance();
	Eigen::Vector3d vec;
	vec					 = data->traj.getPos(0);
	MINCO_msg.start_p[0] = vec(0), MINCO_msg.start_p[1] = vec(1), MINCO_msg.start_p[2] = vec(2);
	vec					 = data->traj.getVel(0);
	MINCO_msg.start_v[0] = vec(0), MINCO_msg.start_v[1] = vec(1), MINCO_msg.start_v[2] = vec(2);
	vec					 = data->traj.getAcc(0);
	MINCO_msg.start_a[0] = vec(0), MINCO_msg.start_a[1] = vec(1), MINCO_msg.start_a[2] = vec(2);
	vec				   = data->traj.getPos(data->duration);
	MINCO_msg.end_p[0] = vec(0), MINCO_msg.end_p[1] = vec(1), MINCO_msg.end_p[2] = vec(2);
	vec				   = data->traj.getVel(data->duration);
	MINCO_msg.end_v[0] = vec(0), MINCO_msg.end_v[1] = vec(1), MINCO_msg.end_v[2] = vec(2);
	vec				   = data->traj.getAcc(data->duration);
	MINCO_msg.end_a[0] = vec(0), MINCO_msg.end_a[1] = vec(1), MINCO_msg.end_a[2] = vec(2);
	MINCO_msg.inner_x.resize(piece_num - 1);
	MINCO_msg.inner_y.resize(piece_num - 1);
	MINCO_msg.inner_z.resize(piece_num - 1);
	Eigen::MatrixXd pos = data->traj.getPositions();
	for (int i = 0; i < piece_num - 1; i++) {
		MINCO_msg.inner_x[i] = pos(0, i + 1);
		MINCO_msg.inner_y[i] = pos(1, i + 1);
		MINCO_msg.inner_z[i] = pos(2, i + 1);
	}
	for (int i = 0; i < piece_num; i++)
		MINCO_msg.duration[i] = durs[i];
}

bool EGOReplanFSM::measureGroundHeight(double &height) {
	if (planner_manager_->traj_.local_traj.pts_chk.size() < 3) // means planning have not started
	{
		return false;
	}

	auto	  traj	= &planner_manager_->traj_.local_traj;
	auto	  map	= planner_manager_->grid_map_;
	ros::Time t_now = ros::Time::now();

	double forward_t = ground_height_forward_dist_ / planner_manager_->pp_.max_vel_;
	double traj_t	 = (t_now.toSec() - traj->start_time) + forward_t;
	if (traj_t <= traj->duration) {
		Eigen::Vector3d forward_p = traj->traj.getPos(traj_t);

		double reso = map->getResolution();
		for (;; forward_p(2) -= reso) {
			int ret = map->getOccupancy(forward_p);
			if (ret == -1) // reach map bottom
			{
				return false;
			}
			if (ret == 1) // reach the ground
			{
				height = forward_p(2);

				std_msgs::msg::Float64 height_msg;
				height_msg.data = height;
				ground_height_pub_.publish(height_msg);

				return true;
			}
		}
	}

	return false;
}

void EGOReplanFSM::finishProcess() {
	if (replan_fail_count_ > max_replan_fail_count_) {
		ROS_WARN("Replan failed too many times (%d). Emergency stop triggered!", replan_fail_count_);
		replan_fail_count_ = 0; 
		need_hover_stop_ = true;
		flag_escape_emergency_ = true;
		changeFSMExecState(EMERGENCY_STOP, "finishProcess");
	}
}

/* ---------- formation add-on (optimizer/formation.h) ---------- */

void EGOReplanFSM::initFormation(ros::NodeHandle &nh) {
	formation_ = formation::load(nh, true);
	if (!formation_.enable)
		return;

	const int my_id	  = planner_manager_->pp_.drone_id;
	auto	  disable = [&](const std::string &why) {
		 ROS_ERROR("[Formation] %s -> formation DISABLED, flying as without it", why.c_str());
		 formation_.enable = false;
	};
	formation_slot_ = formation_.slotOf(my_id);
	if (formation_slot_ < 0)
		return disable("drone " + std::to_string(my_id) + " is not in the formation (formation/num or formation/members)");
	if (target_type_ != TARGET_TYPE::PRESET_TARGET)
		return disable("formation flies preset waypoints only: fsm/flight_type must be 2");
	if (formation_.waypoints.size() > 50)
		return disable("more than 50 formation/waypoints");

	// A signpost moves one drone's waypoint by what that drone alone saw: never in formation.
	if (enable_signpost_wp_update_) {
		ROS_WARN("[Formation] signpost waypoint update is ignored in formation flight");
		enable_signpost_wp_update_ = false;
	}

	// Inter-drone avoidance pushes inside (clearance_i + clearance_j) * 1.5 (swarmGradCostP);
	// slots closer than that keep the two costs fighting.
	const double avoid_dist = 2.0 * planner_manager_->getSwarmClearance() * 1.5;
	const double min_gap	= formation::minPairDistance(formation_.offsets);
	if (formation_.num() > 1 && min_gap < avoid_dist)
		ROS_WARN("[Formation] closest slots are %.2f m apart, inside the %.2f m inter-drone avoidance distance: "
				 "raise formation/spacing",
				 min_gap, avoid_dist);
	if (formation_.weight <= 0)
		ROS_WARN("[Formation] optimization/weight_formation <= 0: own waypoints are generated, but the formation "
				 "is not held in flight");

	formation_legs_		   = formation::buildLegs(formation_);
	formation_leg0_repeat_ = formation::Leg::make(formation_.waypoints.back(), formation_.waypoints.front(),
												  formation_legs_.back().dir);
	formation_round_	   = 0;

	// This drone's waypoints (center + its slot offset, per leg) replace the fsm/waypoint* list.
	const Eigen::Vector3d &off = formation_.offsets[formation_slot_];
	waypoint_num_			   = (int)formation_.waypoints.size();
	for (int k = 0; k < waypoint_num_; ++k) {
		const Eigen::Vector3d wp = formation_legs_[k].slotAtEnd(off);
		waypoints_[k][0]		 = wp(0);
		waypoints_[k][1]		 = wp(1);
		waypoints_[k][2]		 = wp(2);
		waypoint_yaws_[k]		 = formation_legs_[k].heading();
		waypoint_lookaheads_[k]	 = 2.0;
	}

	std::string members;
	for (int id : formation_.members)
		members += (members.empty() ? "" : ", ") + std::to_string(id);
	const Eigen::Vector3d takeoff = formation_legs_[0].slot(0.0, off);
	ROS_INFO("\n========== Formation ==========\n"
			 "shape / spacing     : %s / %.2f m (closest slots %.2f m)\n"
			 "drone ids by slot   : %s\n"
			 "this drone          : id %d, slot %d, offset fwd %.2f left %.2f up %.2f\n"
			 "takeoff position    : (%.2f, %.2f, %.2f)  <- place this drone here\n"
			 "weight_formation    : %.1f\n"
			 "===============================",
			 formation_.shape.c_str(), formation_.spacing, min_gap, members.c_str(), my_id, formation_slot_, off(0),
			 off(1), off(2), takeoff(0), takeoff(1), takeoff(2), formation_.weight);
	for (int k = 0; k < waypoint_num_; ++k)
		ROS_INFO("[Formation] WP %d: center (%.2f, %.2f, %.2f) -> own (%.2f, %.2f, %.2f), leg heading %.1f deg", k,
				 formation_.waypoints[k](0), formation_.waypoints[k](1), formation_.waypoints[k](2), waypoints_[k][0],
				 waypoints_[k][1], waypoints_[k][2], formation_legs_[k].heading() * 180.0 / M_PI);
}

const formation::Leg &EGOReplanFSM::formationLeg(const int wp_id) const {
	if (wp_id == 0 && formation_round_ > 0)
		return formation_leg0_repeat_;
	return formation_legs_[std::min(std::max(wp_id, 0), (int)formation_legs_.size() - 1)];
}

void EGOReplanFSM::formationNextRound() {
	// From the 2nd lap on, leg 0 runs from the last center waypoint back to the first, so the
	// first waypoint's slot turns with that leg.
	formation_round_++;
	const Eigen::Vector3d wp = formation_leg0_repeat_.slotAtEnd(formation_.offsets[formation_slot_]);
	wps_[0]					 = wp;
	waypoints_[0][0]		 = wp(0);
	waypoints_[0][1]		 = wp(1);
	waypoints_[0][2]		 = wp(2);
	waypoint_yaws_[0]		 = formation_leg0_repeat_.heading();
}

} // namespace ego_planner
