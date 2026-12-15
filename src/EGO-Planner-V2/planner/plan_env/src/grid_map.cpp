#include "plan_env/grid_map.h"
#include <climits>

void GridMap::initMap(ros::NodeHandle &nh) {
	node_ = nh;

	/* get parameter */
	// double x_size, y_size, z_size;
	node_.param("grid_map/pose_type", mp_.pose_type_, 1);
	node_.param("grid_map/frame_id", mp_.frame_id_, string("map"));
	node_.param("grid_map/odom_depth_timeout", mp_.odom_depth_timeout_, 1.0);

	node_.param("grid_map/resolution", mp_.resolution_, -1.0);
	node_.param("grid_map/local_update_range_x", mp_.local_update_range3d_(0), -1.0);
	node_.param("grid_map/local_update_range_y", mp_.local_update_range3d_(1), -1.0);
	node_.param("grid_map/local_update_range_z", mp_.local_update_range3d_(2), -1.0);
	node_.param("grid_map/obstacles_inflation", mp_.obstacles_inflation_, -1.0);
	node_.param("grid_map/enable_virtual_wall", mp_.enable_virtual_walll_, false);
	node_.param("grid_map/virtual_ceil", mp_.virtual_ceil_, -1.0);
	node_.param("grid_map/virtual_ground", mp_.virtual_ground_, -1.0);
	// Flight box, loaded under /safmc by advanced_param_exp.xml.
	node_.param("/safmc/fence/enable", mp_.enable_fence_, false);
	if (mp_.enable_fence_)
	{
		double sx, sy, ox, oy, margin;
		if (!(node_.getParam("/safmc/grid/size_x", sx) && node_.getParam("/safmc/grid/size_y", sy) &&
					node_.getParam("/safmc/grid/origin_x", ox) && node_.getParam("/safmc/grid/origin_y", oy) &&
					node_.getParam("/safmc/fence/margin", margin)))
		{
			ROS_FATAL("[GridMap] fence: /safmc/grid or /safmc/fence/margin is missing");
			exit(1);
		}
		mp_.fence_x_min_ = ox + margin;
		mp_.fence_x_max_ = ox + sx - margin;
		mp_.fence_y_min_ = oy + margin;
		mp_.fence_y_max_ = oy + sy - margin;
		ROS_INFO("[GridMap] fence ON: x %.2f .. %.2f, y %.2f .. %.2f m", mp_.fence_x_min_, mp_.fence_x_max_,
						 mp_.fence_y_min_, mp_.fence_y_max_);
	}
	else
		ROS_WARN("[GridMap] fence OFF");
	node_.param("grid_map/filter_teammates", mp_.filter_teammates_, false);
	node_.param("grid_map/teammate_filter_radius", mp_.teammate_filter_radius_, 0.8);
	node_.param("grid_map/teammate_filter_dz", mp_.teammate_filter_dz_, 0.6);
	md_.teammate_pts_dropped_ = md_.teammate_cells_cleared_ = 0;
	ROS_INFO("[GridMap] teammate filter %s (radius %.2f m, dz %.2f m)", mp_.filter_teammates_ ? "ON" : "off",
			 mp_.teammate_filter_radius_, mp_.teammate_filter_dz_);

	node_.param("grid_map/fx", mp_.fx_, -1.0);
	node_.param("grid_map/fy", mp_.fy_, -1.0);
	node_.param("grid_map/cx", mp_.cx_, -1.0);
	node_.param("grid_map/cy", mp_.cy_, -1.0);

	node_.param("grid_map/use_depth_filter", mp_.use_depth_filter_, true);
	node_.param("grid_map/depth_filter_tolerance", mp_.depth_filter_tolerance_, -1.0);
	node_.param("grid_map/depth_filter_mindist", mp_.depth_filter_mindist_, 0.1);
	node_.param("grid_map/depth_filter_margin", mp_.depth_filter_margin_, -1);
	node_.param("grid_map/k_depth_scaling_factor", mp_.k_depth_scaling_factor_, -1.0);
	node_.param("grid_map/skip_pixel", mp_.skip_pixel_, -1);

	node_.param("grid_map/p_hit", mp_.p_hit_, 0.70);
	node_.param("grid_map/p_miss", mp_.p_miss_, 0.35);
	node_.param("grid_map/p_min", mp_.p_min_, 0.12);
	node_.param("grid_map/p_max", mp_.p_max_, 0.97);
	node_.param("grid_map/p_occ", mp_.p_occ_, 0.80);
	node_.param("grid_map/fading_time", mp_.fading_time_, 1000.0);
	node_.param("grid_map/bfs_safety_margin_scale", mp_.bfs_safety_margin_scale_, 0.6);
	node_.param("grid_map/min_ray_length", mp_.min_ray_length_, 0.1);

	node_.param("grid_map/show_occ_time", mp_.show_occ_time_, false);

	ROS_INFO("[Grid Map Init] Local Update Range: x=%.2f, y=%.2f, z=%.2f", 
             mp_.local_update_range3d_(0), 
             mp_.local_update_range3d_(1), 
             mp_.local_update_range3d_(2));
             
    ROS_INFO("[Grid Map Init] Obstacles Inflation: %.2f", mp_.obstacles_inflation_);

	mp_.inf_grid_ = ceil((mp_.obstacles_inflation_ - 1e-5) / mp_.resolution_);
	if (mp_.inf_grid_ > 4) {
		mp_.inf_grid_	= 4;
		mp_.resolution_ = mp_.obstacles_inflation_ / mp_.inf_grid_;
		ROS_WARN(
			"Inflation is too big, which will cause siginificant computation! Resolution enalrged to %f automatically.",
			mp_.resolution_);
	}

	mp_.resolution_inv_		  = 1 / mp_.resolution_;
	mp_.local_update_range3i_ = (mp_.local_update_range3d_ * mp_.resolution_inv_).array().ceil().cast<int>();
	mp_.local_update_range3d_ = mp_.local_update_range3i_.array().cast<double>() * mp_.resolution_;
	md_.ringbuffer_size3i_	  = 2 * mp_.local_update_range3i_;
	md_.ringbuffer_inf_size3i_ =
		md_.ringbuffer_size3i_ + Eigen::Vector3i(2 * mp_.inf_grid_, 2 * mp_.inf_grid_, 2 * mp_.inf_grid_);

	mp_.prob_hit_log_	   = logit(mp_.p_hit_);
	mp_.prob_miss_log_	   = logit(mp_.p_miss_);
	mp_.clamp_min_log_	   = logit(mp_.p_min_);
	mp_.clamp_max_log_	   = logit(mp_.p_max_);
	mp_.min_occupancy_log_ = logit(mp_.p_occ_);

	cout << "hit: " << mp_.prob_hit_log_ << endl;
	cout << "miss: " << mp_.prob_miss_log_ << endl;
	cout << "min log: " << mp_.clamp_min_log_ << endl;
	cout << "max: " << mp_.clamp_max_log_ << endl;
	cout << "thresh log: " << mp_.min_occupancy_log_ << endl;

	// initialize data buffers
	Eigen::Vector3i map_voxel_num3i = 2 * mp_.local_update_range3i_;
	int				buffer_size		= map_voxel_num3i(0) * map_voxel_num3i(1) * map_voxel_num3i(2);
	int buffer_inf_size = (map_voxel_num3i(0) + 2 * mp_.inf_grid_) * (map_voxel_num3i(1) + 2 * mp_.inf_grid_) *
						  (map_voxel_num3i(2) + 2 * mp_.inf_grid_);
	md_.ringbuffer_origin3i_	 = Eigen::Vector3i(0, 0, 0);
	md_.ringbuffer_inf_origin3i_ = Eigen::Vector3i(0, 0, 0);

	md_.occupancy_buffer_		  = vector<double>(buffer_size, mp_.clamp_min_log_);
	md_.occupancy_buffer_inflate_ = vector<uint16_t>(buffer_inf_size, 0);

	md_.count_hit_and_miss_ = vector<short>(buffer_size, 0);
	md_.count_hit_			= vector<short>(buffer_size, 0);
	md_.flag_rayend_		= vector<char>(buffer_size, -1);
	md_.flag_traverse_		= vector<char>(buffer_size, -1);
	md_.cache_voxel_		= vector<Eigen::Vector3i>(buffer_size, Eigen::Vector3i(0, 0, 0));

	md_.raycast_num_	 = 0;
	md_.proj_points_cnt_ = 0;
	md_.cache_voxel_cnt_ = 0;
	// 相机的安装
	// md_.cam2body_ << 0.0, 0.0, 1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0;

	// 雷达的安装
	// roll x轴旋转
	// 使用 Eigen 定义绕 X 轴的旋转矩阵
	double roll_rotate_degree = 0;
	double rollRadians = roll_rotate_degree * M_PI / 180;
	Eigen::Matrix3d rotationMatrix_roll;
	rotationMatrix_roll << 1, 0, 0,
						0, std::cos(rollRadians), -std::sin(rollRadians),
						0, std::sin(rollRadians), std::cos(rollRadians);

	// 机体系点云转换成世界系点云，点云还有倾斜角30度
	// pitch y轴旋转
	double pitch_rotate_degree = 0;
	double pitch_rotate_rad = pitch_rotate_degree * M_PI / 180;
	Eigen::Matrix3d rotationMatrix_pitch;
	rotationMatrix_pitch << std::cos(pitch_rotate_rad), 0, std::sin(pitch_rotate_rad),
						0, 1, 0,
						-std::sin(pitch_rotate_rad), 0, std::cos(pitch_rotate_rad);

	// yaw z轴旋转
	// 使用 Eigen 定义绕 Z 轴的旋转矩阵
	double yaw_rotate_degree = 0;
	double yawRadians = yaw_rotate_degree * M_PI / 180;
	Eigen::Matrix3d rotationMatrix_yaw;
	rotationMatrix_yaw << std::cos(yawRadians), -std::sin(yawRadians), 0,
						std::sin(yawRadians), std::cos(yawRadians), 0,
						0, 0, 1;

	
	
	Eigen::Matrix3d rotationMatrix = rotationMatrix_yaw * rotationMatrix_pitch * rotationMatrix_roll;

	md_.cam2body_ << rotationMatrix(0, 0), rotationMatrix(0, 1), rotationMatrix(0, 2), 0,
					rotationMatrix_pitch(1, 0), rotationMatrix(1, 1), rotationMatrix(1, 2), 0,
					rotationMatrix(2, 0), rotationMatrix(2, 1), rotationMatrix(2, 2), 0,
					0, 0, 0, 1;

	/* init callback */
	depth_sub_.reset(new message_filters::Subscriber<sensor_msgs::Image>(node_, "grid_map/depth", 50));
	extrinsic_sub_ =
		node_.subscribe<nav_msgs::Odometry>("/vins_estimator/extrinsic", 10, &GridMap::extrinsicCallback, this); // sub

	if (mp_.pose_type_ == POSE_STAMPED) {
		pose_sub_.reset(new message_filters::Subscriber<geometry_msgs::PoseStamped>(node_, "grid_map/pose", 25));

		sync_image_pose_.reset(
			new message_filters::Synchronizer<SyncPolicyImagePose>(SyncPolicyImagePose(100), *depth_sub_, *pose_sub_));
		sync_image_pose_->registerCallback(boost::bind(&GridMap::depthPoseCallback, this, _1, _2));
	} else if (mp_.pose_type_ == ODOMETRY) {
		odom_sub_.reset(new message_filters::Subscriber<nav_msgs::Odometry>(node_, "grid_map/odom", 100,
																			ros::TransportHints().tcpNoDelay()));

		sync_image_odom_.reset(
			new message_filters::Synchronizer<SyncPolicyImageOdom>(SyncPolicyImageOdom(100), *depth_sub_, *odom_sub_));
		sync_image_odom_->registerCallback(boost::bind(&GridMap::depthOdomCallback, this, _1, _2));
	}

	// use odometry and point cloud
	indep_odom_sub_	 = node_.subscribe<nav_msgs::Odometry>("grid_map/odom", 10, &GridMap::odomCallback, this);
	indep_cloud_sub_ = node_.subscribe<sensor_msgs::PointCloud2>("grid_map/cloud", 10, &GridMap::cloudCallback, this);

	occ_timer_ = node_.createTimer(ros::Duration(0.032), &GridMap::updateOccupancyCallback, this);
	vis_timer_ = node_.createTimer(ros::Duration(0.125), &GridMap::visCallback, this);
	if (mp_.fading_time_ > 0)
		fading_timer_ = node_.createTimer(ros::Duration(0.5), &GridMap::fadingCallback, this);

	map_pub_	 = node_.advertise<sensor_msgs::PointCloud2>("grid_map/occupancy", 10);
	map_inf_pub_ = node_.advertise<sensor_msgs::PointCloud2>("grid_map/occupancy_inflate", 10);

	md_.occ_need_update_ = false;
	md_.has_first_depth_ = false;
	md_.has_odom_		 = false;
	md_.last_occ_update_time_.fromSec(0);

	md_.flag_have_ever_received_depth_ = false;
	md_.flag_have_ever_received_cloud_ = false;
	md_.flag_depth_odom_timeout_	   = false;
	md_.last_odom_time_				   = ros::Time::now();
}

void GridMap::updateOccupancyCallback(const ros::TimerEvent & /*event*/) {
	if (!checkDepthOdomNeedupdate()) {
		ROS_DEBUG_THROTTLE(10, "updateOccupancyCallback: depth donot need update");
		return;
	}


	/* update occupancy */
	ros::Time t1, t2, t3, t4, t5;
	t1 = ros::Time::now();

	moveRingBuffer();
	t2 = ros::Time::now();

	// projectDepthImage();  // 使用雷达需要关闭这个，内部将md_.proj_points_cnt_=0 导致不更新
	t3 = ros::Time::now();

	if (md_.proj_points_cnt_ > 0) {
		raycastProcess();
		t4 = ros::Time::now();

		clearAndInflateLocalMap();
		// Teammate filter step 2: where each teammate is now, and where it was at the last scan
		// (its trail), must stay free whatever stray hits got through.
		if (mp_.filter_teammates_ && md_.teammate_query_) {
			vector<Eigen::Vector3d> tm = md_.teammate_query_(ros::Time::now().toSec());
			tm.insert(tm.end(), md_.teammate_pos_latest_.begin(), md_.teammate_pos_latest_.end());
			clearTeammateCells(tm);
		}
		t5 = ros::Time::now();

		if (mp_.show_occ_time_) {
			cout << setprecision(7);
			cout << "t2=" << (t2 - t1).toSec() << " t3=" << (t3 - t2).toSec() << " t4=" << (t4 - t3).toSec()
				 << " t5=" << (t5 - t4).toSec() << endl;

			static int	  updatetimes		= 0;
			static double raycasttime		= 0;
			static double max_raycasttime	= 0;
			static double inflationtime		= 0;
			static double max_inflationtime = 0;
			raycasttime += (t4 - t3).toSec();
			max_raycasttime = max(max_raycasttime, (t4 - t3).toSec());
			inflationtime += (t5 - t4).toSec();
			max_inflationtime = max(max_inflationtime, (t5 - t4).toSec());
			++updatetimes;

			printf("Raycast(ms): cur t = %lf, avg t = %lf, max t = %lf\n", (t4 - t3).toSec() * 1000,
				   raycasttime / updatetimes * 1000, max_raycasttime * 1000);
			printf("Infaltion(ms): cur t = %lf, avg t = %lf, max t = %lf\n", (t5 - t4).toSec() * 1000,
				   inflationtime / updatetimes * 1000, max_inflationtime * 1000);
		}
	}

	{ // perf
		static double last_time = ros::Time::now().toSec();
		static double rate		= 10;
		double		  dt		= ros::Time::now().toSec() - last_time;
		dt						= std::max(0.001, dt);
		rate					= 0.9 * rate + 0.1 / dt;
		last_time				= ros::Time::now().toSec();
		//ROS_INFO_THROTTLE(10, "updateOccupancyCallback pts: %d   rate: %.1f", md_.proj_points_cnt_, rate);
	}

	md_.occ_need_update_ = false;
}

void GridMap::visCallback(const ros::TimerEvent & /*event*/) {
	if (!mp_.have_initialized_)
		return;

	ros::Time t0 = ros::Time::now();
	publishMapInflate();
	publishMap();
	ros::Time t1 = ros::Time::now();

	if (mp_.show_occ_time_) {
		printf("Visualization(ms):%f\n", (t1 - t0).toSec() * 1000);
	}
}

void GridMap::fadingCallback(const ros::TimerEvent & /*event*/) {
	const double reduce =
		(mp_.clamp_max_log_ - mp_.min_occupancy_log_) / (mp_.fading_time_ * 2); // function called at 2Hz
	const double low_thres = mp_.clamp_min_log_ + reduce;

	ros::Time t0 = ros::Time::now();
	for (size_t i = 0; i < md_.occupancy_buffer_.size(); ++i) {
		if (md_.occupancy_buffer_[i] > low_thres) {
			bool obs_flag = md_.occupancy_buffer_[i] >= mp_.min_occupancy_log_;
			md_.occupancy_buffer_[i] -= reduce;
			if (obs_flag && md_.occupancy_buffer_[i] < mp_.min_occupancy_log_) {
				Eigen::Vector3i idx			= BufIdx2GlobalIdx(i);
				int				inf_buf_idx = globalIdx2InfBufIdx(idx);
				changeInfBuf(false, inf_buf_idx, idx);
			}
		}
	}
	ros::Time t1 = ros::Time::now();

	if (mp_.show_occ_time_) {
		printf("Fading(ms):%f\n", (t1 - t0).toSec() * 1000);
	}
}

void GridMap::depthPoseCallback(const sensor_msgs::ImageConstPtr &img, const geometry_msgs::PoseStampedConstPtr &pose) {
	/* get depth image */
	cv_bridge::CvImagePtr cv_ptr;
	cv_ptr = cv_bridge::toCvCopy(img, img->encoding);

	if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1) {
		(cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, mp_.k_depth_scaling_factor_);
	}
	cv_ptr->image.copyTo(md_.depth_image_);

	static bool first_flag = true;
	if (first_flag) {
		first_flag = false;
		md_.proj_points_.resize(md_.depth_image_.cols * md_.depth_image_.rows / mp_.skip_pixel_ / mp_.skip_pixel_);
	}

	// std::cout << "depth: " << md_.depth_image_.cols << ", " << md_.depth_image_.rows << std::endl;

	/* get pose */
	md_.camera_pos_(0) = pose->pose.position.x;
	md_.camera_pos_(1) = pose->pose.position.y;
	md_.camera_pos_(2) = pose->pose.position.z;
	md_.camera_r_m_ = Eigen::Quaterniond(pose->pose.orientation.w, pose->pose.orientation.x, pose->pose.orientation.y,
										 pose->pose.orientation.z)
						  .toRotationMatrix();

	md_.occ_need_update_			   = true;
	md_.flag_have_ever_received_depth_ = true;
}

void GridMap::depthOdomCallback(const sensor_msgs::ImageConstPtr &img, const nav_msgs::OdometryConstPtr &odom) {

	/* get pose */
	Eigen::Quaterniond body_q	= Eigen::Quaterniond(odom->pose.pose.orientation.w, odom->pose.pose.orientation.x,
													 odom->pose.pose.orientation.y, odom->pose.pose.orientation.z);
	Eigen::Matrix3d	   body_r_m = body_q.toRotationMatrix();
	Eigen::Matrix4d	   body2world;
	body2world.block<3, 3>(0, 0) = body_r_m;
	body2world(0, 3)			 = odom->pose.pose.position.x;
	body2world(1, 3)			 = odom->pose.pose.position.y;
	body2world(2, 3)			 = odom->pose.pose.position.z;
	body2world(3, 3)			 = 1.0;

	Eigen::Matrix4d cam_T = body2world * md_.cam2body_;
	md_.camera_pos_(0)	  = cam_T(0, 3);
	md_.camera_pos_(1)	  = cam_T(1, 3);
	md_.camera_pos_(2)	  = cam_T(2, 3);
	md_.camera_r_m_		  = cam_T.block<3, 3>(0, 0);

	/* get depth image */
	cv_bridge::CvImagePtr cv_ptr;
	cv_ptr = cv_bridge::toCvCopy(img, img->encoding);
	if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1) {
		(cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, mp_.k_depth_scaling_factor_);
	}
	cv_ptr->image.copyTo(md_.depth_image_);

	static bool first_flag = true;
	if (first_flag) {
		first_flag = false;
		md_.proj_points_.resize(md_.depth_image_.cols * md_.depth_image_.rows / mp_.skip_pixel_ / mp_.skip_pixel_);
	}

	md_.occ_need_update_			   = true;
	md_.flag_have_ever_received_depth_ = true;
}

void GridMap::odomCallback(const nav_msgs::OdometryConstPtr &odom) {
	if (md_.flag_have_ever_received_depth_) {
		indep_odom_sub_.shutdown();
		return;
	}

	/* get pose */
	Eigen::Quaterniond body_q	= Eigen::Quaterniond(odom->pose.pose.orientation.w, odom->pose.pose.orientation.x,
													 odom->pose.pose.orientation.y, odom->pose.pose.orientation.z);
	Eigen::Matrix3d	   body_r_m = body_q.toRotationMatrix();
	Eigen::Matrix4d	   body2world;
	body2world.block<3, 3>(0, 0) = body_r_m;
	body2world(0, 3)			 = odom->pose.pose.position.x;
	body2world(1, 3)			 = odom->pose.pose.position.y;
	body2world(2, 3)			 = odom->pose.pose.position.z;
	body2world(3, 3)			 = 1.0;

	Eigen::Matrix4d cam_T = body2world * md_.cam2body_;
	md_.camera_pos_(0)	  = cam_T(0, 3);
	md_.camera_pos_(1)	  = cam_T(1, 3);
	md_.camera_pos_(2)	  = cam_T(2, 3);
	md_.camera_r_m_		  = cam_T.block<3, 3>(0, 0);

	const double x = odom->pose.pose.position.x, y = odom->pose.pose.position.y;
	mp_.drone_inside_fence_ = x > mp_.fence_x_min_ + 0.05 && x < mp_.fence_x_max_ - 0.05 &&
														y > mp_.fence_y_min_ + 0.05 && y < mp_.fence_y_max_ - 0.05;

	md_.has_odom_		= true;
	md_.last_odom_time_	= ros::Time::now();
}

void GridMap::cloudCallback(const sensor_msgs::PointCloud2ConstPtr &img) {
	/* Note: no obstalce elimination in this function! */

	if (!md_.has_odom_) {
		std::cout << "grid_map: no odom!" << std::endl;
		return;
	}

	pcl::PointCloud<pcl::PointXYZ> latest_cloud;
	pcl::fromROSMsg(*img, latest_cloud);

	if (latest_cloud.points.size() == 0)
		return;

	if (isnan(md_.camera_pos_(0)) || isnan(md_.camera_pos_(1)) || isnan(md_.camera_pos_(2)))
		return;

	md_.proj_points_cnt_ = 0;
	// moveRingBuffer();

	pcl::PointXYZ	pt;
	Eigen::Vector3d p3d, p3d_inf;

	// Teammate filter step 1: the cloud (/cloud_registered) is already in the world frame, so a
	// point near where a teammate was AT THE SCAN TIME is the teammate itself, not a wall.
	// (Evaluated at the scan stamp, not at "now": this callback can run late when the planner
	// blocks the node, and at 0.7 m/s a 0.5 s delay would put the teammate 0.35 m off.)
	if (mp_.filter_teammates_ && md_.teammate_query_)
		md_.teammate_pos_latest_ = md_.teammate_query_(img->header.stamp.toSec());
	else
		md_.teammate_pos_latest_.clear();
	const bool	 filter_tm = !md_.teammate_pos_latest_.empty();
	const double tm_r2	   = mp_.teammate_filter_radius_ * mp_.teammate_filter_radius_;
	const double tm_dz	   = mp_.teammate_filter_dz_;
	int			 tm_dropped = 0;

	md_.proj_points_.resize(latest_cloud.points.size());
	for (size_t i = 0; i < latest_cloud.points.size(); i += 1) {
		pt	   = latest_cloud.points[i]; // 已经是世界坐标系 (/cloud_registered)
		p3d(0) = pt.x, p3d(1) = pt.y, p3d(2) = pt.z;
		if (p3d.array().isNaN().sum())
			continue;
		if (filter_tm) {
			bool near_teammate = false;
			for (const Eigen::Vector3d &tm : md_.teammate_pos_latest_)
				if ((p3d.head<2>() - tm.head<2>()).squaredNorm() < tm_r2 && std::abs(p3d(2) - tm(2)) < tm_dz) {
					near_teammate = true;
					break;
				}
			if (near_teammate) { tm_dropped++; continue; }
		}
		// if (abs(p3d(0)) < 0.3 && abs(p3d(1)) < 0.3 && abs(p3d(2)) < 0.3) // 去除近处盲区的点
		// 	continue;

		//if (abs(p3d()0) < 20 && abs(p3d(1)) < 20 && abs(p3d(2)) < 10) {
			// Eigen::Vector3d p_world = md_.camera_r_m_ * p3d + md_.camera_pos_;
			// if (p_world(2) > 2.5 && p_world(2) < 4) // 取 2.5 - 4m高度的点
		md_.proj_points_[md_.proj_points_cnt_++] = p3d;
		//}
	}
	if (filter_tm) {
		md_.teammate_pts_dropped_ += tm_dropped;
		ROS_INFO_THROTTLE(5.0, "[GridMap] teammate filter: %d teammates, dropped %d pts this scan (%d total), cells cleared %d total",
						  (int)md_.teammate_pos_latest_.size(), tm_dropped, md_.teammate_pts_dropped_, md_.teammate_cells_cleared_);
	}
	if (md_.proj_points_cnt_ > 0) {
		md_.occ_need_update_ = true;
		// Arm the odom/sensor-loss failsafe. Deliberately set here rather than at the
		// top of the callback: this is exactly the condition that refreshes
		// last_occ_update_time_, so an all-empty cloud can never trip a false timeout.
		md_.flag_have_ever_received_cloud_ = true;
	}

	md_.last_camera_pos_ = md_.camera_pos_;
	md_.last_camera_r_m_ = md_.camera_r_m_;

	{ // perf
		static double last_time = ros::Time::now().toSec();
		static double rate		= 10;
		double		  dt		= ros::Time::now().toSec() - last_time;
		dt						= std::max(0.001, dt);
		rate					= 0.9 * rate + 0.1 / dt;
		last_time				= ros::Time::now().toSec();
		//ROS_INFO_THROTTLE(10, "cloudCallback end get %d pts,  rate: %.1f", md_.proj_points_cnt_, rate);
		// ROS_INFO("in buf: %d", isInBuf(Eigen::Vector3d(0, 0, 3.5)));
		// ROS_INFO_STREAM(" mp_.local_update_range3i_: " << mp_.local_update_range3i_.transpose());
	}

	// 以下为原版，没有进行障碍物更新
	// moveRingBuffer();

	// pcl::PointXYZ	pt;
	// Eigen::Vector3d p3d, p3d_inf;
	// for (size_t i = 0; i < latest_cloud.points.size(); ++i) {
	// 	pt	   = latest_cloud.points[i];
	// 	p3d(0) = pt.x, p3d(1) = pt.y, p3d(2) = pt.z;
	// 	if (p3d.array().isNaN().sum())
	// 		continue;

	// 	if (isInBuf(p3d)) {
	// 		/* inflate the point */
	// 		Eigen::Vector3i idx			  = pos2GlobalIdx(p3d);
	// 		int				buf_id		  = globalIdx2BufIdx(idx);
	// 		int				inf_buf_id	  = globalIdx2InfBufIdx(idx);
	// 		md_.occupancy_buffer_[buf_id] = mp_.clamp_max_log_;

	// 		if (md_.occupancy_buffer_inflate_[inf_buf_id] < GRID_MAP_OBS_FLAG &&
	// 			md_.occupancy_buffer_[buf_id] >= mp_.min_occupancy_log_) {
	// 			changeInfBuf(true, inf_buf_id, idx);
	// 		}
	// 	}
	// }
}

void GridMap::extrinsicCallback(const nav_msgs::OdometryConstPtr &odom) {
	Eigen::Quaterniond cam2body_q	= Eigen::Quaterniond(odom->pose.pose.orientation.w, odom->pose.pose.orientation.x,
														 odom->pose.pose.orientation.y, odom->pose.pose.orientation.z);
	Eigen::Matrix3d	   cam2body_r_m = cam2body_q.toRotationMatrix();
	md_.cam2body_.block<3, 3>(0, 0) = cam2body_r_m;
	md_.cam2body_(0, 3)				= odom->pose.pose.position.x;
	md_.cam2body_(1, 3)				= odom->pose.pose.position.y;
	md_.cam2body_(2, 3)				= odom->pose.pose.position.z;
	md_.cam2body_(3, 3)				= 1.0;
}

void GridMap::moveRingBuffer() {
	if (!mp_.have_initialized_)
		initMapBoundary();

	Eigen::Vector3i center_new				  = pos2GlobalIdx(md_.camera_pos_);
	Eigen::Vector3i ringbuffer_lowbound3i_new = center_new - mp_.local_update_range3i_;
	Eigen::Vector3d ringbuffer_lowbound3d_new = ringbuffer_lowbound3i_new.cast<double>() * mp_.resolution_;
	Eigen::Vector3i ringbuffer_upbound3i_new  = center_new + mp_.local_update_range3i_;
	Eigen::Vector3d ringbuffer_upbound3d_new  = ringbuffer_upbound3i_new.cast<double>() * mp_.resolution_;
	ringbuffer_upbound3i_new -= Eigen::Vector3i(1, 1, 1);

	const Eigen::Vector3i inf_grid3i(mp_.inf_grid_, mp_.inf_grid_, mp_.inf_grid_);
	const Eigen::Vector3d inf_grid3d					= inf_grid3i.array().cast<double>() * mp_.resolution_;
	Eigen::Vector3i		  ringbuffer_inf_lowbound3i_new = ringbuffer_lowbound3i_new - inf_grid3i;
	Eigen::Vector3d		  ringbuffer_inf_lowbound3d_new = ringbuffer_lowbound3d_new - inf_grid3d;
	Eigen::Vector3i		  ringbuffer_inf_upbound3i_new	= ringbuffer_upbound3i_new + inf_grid3i;
	Eigen::Vector3d		  ringbuffer_inf_upbound3d_new	= ringbuffer_upbound3d_new + inf_grid3d;

	if (center_new(0) < md_.center_last3i_(0))
		clearBuffer(0, ringbuffer_upbound3i_new(0));
	if (center_new(0) > md_.center_last3i_(0))
		clearBuffer(1, ringbuffer_lowbound3i_new(0));
	if (center_new(1) < md_.center_last3i_(1))
		clearBuffer(2, ringbuffer_upbound3i_new(1));
	if (center_new(1) > md_.center_last3i_(1))
		clearBuffer(3, ringbuffer_lowbound3i_new(1));
	if (center_new(2) < md_.center_last3i_(2))
		clearBuffer(4, ringbuffer_upbound3i_new(2));
	if (center_new(2) > md_.center_last3i_(2))
		clearBuffer(5, ringbuffer_lowbound3i_new(2));

	for (int i = 0; i < 3; ++i) {
		while (md_.ringbuffer_origin3i_(i) < md_.ringbuffer_lowbound3i_(i)) {
			md_.ringbuffer_origin3i_(i) += md_.ringbuffer_size3i_(i);
		}
		while (md_.ringbuffer_origin3i_(i) > md_.ringbuffer_upbound3i_(i)) {
			md_.ringbuffer_origin3i_(i) -= md_.ringbuffer_size3i_(i);
		}

		while (md_.ringbuffer_inf_origin3i_(i) < md_.ringbuffer_inf_lowbound3i_(i)) {
			md_.ringbuffer_inf_origin3i_(i) += md_.ringbuffer_inf_size3i_(i);
		}
		while (md_.ringbuffer_inf_origin3i_(i) > md_.ringbuffer_inf_upbound3i_(i)) {
			md_.ringbuffer_inf_origin3i_(i) -= md_.ringbuffer_inf_size3i_(i);
		}
	}

	md_.center_last3i_			   = center_new;
	md_.ringbuffer_lowbound3i_	   = ringbuffer_lowbound3i_new;
	md_.ringbuffer_lowbound3d_	   = ringbuffer_lowbound3d_new;
	md_.ringbuffer_upbound3i_	   = ringbuffer_upbound3i_new;
	md_.ringbuffer_upbound3d_	   = ringbuffer_upbound3d_new;
	md_.ringbuffer_inf_lowbound3i_ = ringbuffer_inf_lowbound3i_new;
	md_.ringbuffer_inf_lowbound3d_ = ringbuffer_inf_lowbound3d_new;
	md_.ringbuffer_inf_upbound3i_  = ringbuffer_inf_upbound3i_new;
	md_.ringbuffer_inf_upbound3d_  = ringbuffer_inf_upbound3d_new;
}

void GridMap::projectDepthImage() {
	md_.proj_points_cnt_ = 0;

	uint16_t *row_ptr;
	int		  cols	   = md_.depth_image_.cols;
	int		  rows	   = md_.depth_image_.rows;
	int		  skip_pix = mp_.skip_pixel_;

	double depth;

	Eigen::Matrix3d camera_r = md_.camera_r_m_;

	if (!mp_.use_depth_filter_) {
		for (int v = 0; v < rows; v += skip_pix) {
			row_ptr = md_.depth_image_.ptr<uint16_t>(v);

			for (int u = 0; u < cols; u += skip_pix) {

				Eigen::Vector3d proj_pt;
				depth	= (*row_ptr) / mp_.k_depth_scaling_factor_;
				row_ptr = row_ptr + mp_.skip_pixel_;

				if (depth < 0.1)
					continue;

				proj_pt(0) = (u - mp_.cx_) * depth / mp_.fx_;
				proj_pt(1) = (v - mp_.cy_) * depth / mp_.fy_;
				proj_pt(2) = depth;

				proj_pt = camera_r * proj_pt + md_.camera_pos_;

				md_.proj_points_[md_.proj_points_cnt_++] = proj_pt;
			}
		}
	}
	/* use depth filter */
	else {

		if (!md_.has_first_depth_)
			md_.has_first_depth_ = true;
		else {
			Eigen::Vector3d pt_cur, pt_world, pt_reproj;

			Eigen::Matrix3d last_camera_r_inv;
			last_camera_r_inv		= md_.last_camera_r_m_.inverse();
			const double inv_factor = 1.0 / mp_.k_depth_scaling_factor_;

			for (int v = mp_.depth_filter_margin_; v < rows - mp_.depth_filter_margin_; v += mp_.skip_pixel_) {
				row_ptr = md_.depth_image_.ptr<uint16_t>(v) + mp_.depth_filter_margin_;

				for (int u = mp_.depth_filter_margin_; u < cols - mp_.depth_filter_margin_; u += mp_.skip_pixel_) {

					depth	= (*row_ptr) * inv_factor;
					row_ptr = row_ptr + mp_.skip_pixel_;

					// filter depth
					// depth += rand_noise_(eng_);
					// if (depth > 0.01) depth += rand_noise2_(eng_);

					if (depth < mp_.depth_filter_mindist_) {
						continue;
					}

					// project to world frame
					pt_cur(0) = (u - mp_.cx_) * depth / mp_.fx_;
					pt_cur(1) = (v - mp_.cy_) * depth / mp_.fy_;
					pt_cur(2) = depth;

					pt_world = camera_r * pt_cur + md_.camera_pos_;

					md_.proj_points_[md_.proj_points_cnt_++] = pt_world;

					// check consistency with last image, disabled...
					if (false) {
						pt_reproj = last_camera_r_inv * (pt_world - md_.last_camera_pos_);
						double uu = pt_reproj.x() * mp_.fx_ / pt_reproj.z() + mp_.cx_;
						double vv = pt_reproj.y() * mp_.fy_ / pt_reproj.z() + mp_.cy_;

						if (uu >= 0 && uu < cols && vv >= 0 && vv < rows) {
							if (fabs(md_.last_depth_image_.at<uint16_t>((int)vv, (int)uu) * inv_factor -
									 pt_reproj.z()) < mp_.depth_filter_tolerance_) {
								md_.proj_points_[md_.proj_points_cnt_++] = pt_world;
							}
						} else {
							md_.proj_points_[md_.proj_points_cnt_++] = pt_world;
						}
					}
				}
			}
		}
	}

	/* maintain camera pose for consistency check */

	md_.last_camera_pos_  = md_.camera_pos_;
	md_.last_camera_r_m_  = md_.camera_r_m_;
	md_.last_depth_image_ = md_.depth_image_;
}

void GridMap::raycastProcess() {
	md_.cache_voxel_cnt_ = 0;

	ros::Time t1, t2, t3;

	md_.raycast_num_ += 1;

	RayCaster		raycaster;
	Eigen::Vector3d ray_pt, pt_w;

	int pts_num = 0;
	t1			= ros::Time::now();
	for (int i = 0; i < md_.proj_points_cnt_; ++i) {
		int vox_idx;
		pt_w = md_.proj_points_[i];

		// set flag for projected point

		if (!isInBuf(pt_w)) {
			pt_w = closetPointInMap(pt_w, md_.camera_pos_);
			pts_num++;
			vox_idx = setCacheOccupancy(pt_w, 0);
		} else {
			pts_num++;
			vox_idx = setCacheOccupancy(pt_w, 1);
		}

		// raycasting between camera center and point

		if (vox_idx != INVALID_IDX) {
			if (md_.flag_rayend_[vox_idx] == md_.raycast_num_) {
				continue;
			} else {
				md_.flag_rayend_[vox_idx] = md_.raycast_num_;
			}
		}

		raycaster.setInput(pt_w / mp_.resolution_, md_.camera_pos_ / mp_.resolution_);

		while (raycaster.step(ray_pt)) {
			Eigen::Vector3d tmp = (ray_pt + Eigen::Vector3d(0.5, 0.5, 0.5)) * mp_.resolution_;

			pts_num++;
			vox_idx = setCacheOccupancy(tmp, 0);

			if (vox_idx != INVALID_IDX) {
				if (md_.flag_traverse_[vox_idx] == md_.raycast_num_) {
					break;
				} else {
					md_.flag_traverse_[vox_idx] = md_.raycast_num_;
				}
			}
		}
	}

	t2 = ros::Time::now();

	for (int i = 0; i < md_.cache_voxel_cnt_; ++i) {

		int idx_ctns = globalIdx2BufIdx(md_.cache_voxel_[i]);

		double log_odds_update =
			md_.count_hit_[idx_ctns] >= md_.count_hit_and_miss_[idx_ctns] - md_.count_hit_[idx_ctns]
				? mp_.prob_hit_log_
				: mp_.prob_miss_log_;

		md_.count_hit_[idx_ctns] = md_.count_hit_and_miss_[idx_ctns] = 0;

		if (log_odds_update >= 0 && md_.occupancy_buffer_[idx_ctns] >= mp_.clamp_max_log_) {
			continue;
		} else if (log_odds_update <= 0 && md_.occupancy_buffer_[idx_ctns] <= mp_.clamp_min_log_) {
			continue;
		}

		md_.occupancy_buffer_[idx_ctns] = std::min(
			std::max(md_.occupancy_buffer_[idx_ctns] + log_odds_update, mp_.clamp_min_log_), mp_.clamp_max_log_);
	}

	t3 = ros::Time::now();

	if (mp_.show_occ_time_) {
		ROS_WARN("Raycast time: t2-t1=%f, t3-t2=%f, pts_num=%d", (t2 - t1).toSec(), (t3 - t2).toSec(), pts_num);
	}
}

void GridMap::clearAndInflateLocalMap() {
	for (int i = 0; i < md_.cache_voxel_cnt_; ++i) {
		Eigen::Vector3i idx		   = md_.cache_voxel_[i];
		int				buf_id	   = globalIdx2BufIdx(idx);
		int				inf_buf_id = globalIdx2InfBufIdx(idx);

		if (md_.occupancy_buffer_inflate_[inf_buf_id] < GRID_MAP_OBS_FLAG &&
			md_.occupancy_buffer_[buf_id] >= mp_.min_occupancy_log_) {
			changeInfBuf(true, inf_buf_id, idx);
		}

		if (md_.occupancy_buffer_inflate_[inf_buf_id] >= GRID_MAP_OBS_FLAG &&
			md_.occupancy_buffer_[buf_id] < mp_.min_occupancy_log_) {
			changeInfBuf(false, inf_buf_id, idx);
		}
	}
}

// Free every cell within teammate_filter_radius_ (horizontal) / teammate_filter_dz_ (vertical) of
// each given position: occupancy back to the minimum, and the inflation buffer kept consistent
// the same way clearAndInflateLocalMap() does it (changeInfBuf(false) for cells that were obstacles).
void GridMap::clearTeammateCells(const vector<Eigen::Vector3d> &tm) {
	const int	 nr = (int)std::ceil(mp_.teammate_filter_radius_ * mp_.resolution_inv_);
	const int	 nz = (int)std::ceil(mp_.teammate_filter_dz_ * mp_.resolution_inv_);
	const double r2 = mp_.teammate_filter_radius_ * mp_.teammate_filter_radius_;
	int			 cleared = 0;
	for (const Eigen::Vector3d &c : tm) {
		const Eigen::Vector3i ci = pos2GlobalIdx(c);
		for (int dx = -nr; dx <= nr; ++dx)
			for (int dy = -nr; dy <= nr; ++dy)
				for (int dz = -nz; dz <= nz; ++dz) {
					const Eigen::Vector3i idx = ci + Eigen::Vector3i(dx, dy, dz);
					if (!isInBuf(idx) || !isInInfBuf(idx))
						continue;
					const Eigen::Vector3d p = globalIdx2Pos(idx);
					if ((p.head<2>() - c.head<2>()).squaredNorm() > r2)
						continue;
					const int buf_id = globalIdx2BufIdx(idx);
					if (md_.occupancy_buffer_[buf_id] > mp_.clamp_min_log_) {
						md_.occupancy_buffer_[buf_id] = mp_.clamp_min_log_;
						++cleared;
					}
					const int inf_buf_id = globalIdx2InfBufIdx(idx);
					if (md_.occupancy_buffer_inflate_[inf_buf_id] >= GRID_MAP_OBS_FLAG)
						changeInfBuf(false, inf_buf_id, idx);
				}
	}
	md_.teammate_cells_cleared_ += cleared;
}

void GridMap::initMapBoundary() {
	mp_.have_initialized_ = true;

	md_.center_last3i_ = pos2GlobalIdx(md_.camera_pos_);

	md_.ringbuffer_lowbound3i_ = md_.center_last3i_ - mp_.local_update_range3i_;
	md_.ringbuffer_lowbound3d_ = md_.ringbuffer_lowbound3i_.cast<double>() * mp_.resolution_;
	md_.ringbuffer_upbound3i_  = md_.center_last3i_ + mp_.local_update_range3i_;
	md_.ringbuffer_upbound3d_  = md_.ringbuffer_upbound3i_.cast<double>() * mp_.resolution_;
	md_.ringbuffer_upbound3i_ -= Eigen::Vector3i(1, 1, 1);

	const Eigen::Vector3i inf_grid3i(mp_.inf_grid_, mp_.inf_grid_, mp_.inf_grid_);
	const Eigen::Vector3d inf_grid3d = inf_grid3i.array().cast<double>() * mp_.resolution_;
	md_.ringbuffer_inf_lowbound3i_	 = md_.ringbuffer_lowbound3i_ - inf_grid3i;
	md_.ringbuffer_inf_lowbound3d_	 = md_.ringbuffer_lowbound3d_ - inf_grid3d;
	md_.ringbuffer_inf_upbound3i_	 = md_.ringbuffer_upbound3i_ + inf_grid3i;
	md_.ringbuffer_inf_upbound3d_	 = md_.ringbuffer_upbound3d_ + inf_grid3d;

	// cout << "md_.ringbuffer_lowbound3i_=" << md_.ringbuffer_lowbound3i_.transpose() << " md_.ringbuffer_lowbound3d_="
	// << md_.ringbuffer_lowbound3d_.transpose() << " md_.ringbuffer_upbound3i_=" <<
	// md_.ringbuffer_upbound3i_.transpose() << " md_.ringbuffer_upbound3d_=" << md_.ringbuffer_upbound3d_.transpose()
	// << endl;

	for (int i = 0; i < 3; ++i) {
		while (md_.ringbuffer_origin3i_(i) < md_.ringbuffer_lowbound3i_(i)) {
			md_.ringbuffer_origin3i_(i) += md_.ringbuffer_size3i_(i);
		}
		while (md_.ringbuffer_origin3i_(i) > md_.ringbuffer_upbound3i_(i)) {
			md_.ringbuffer_origin3i_(i) -= md_.ringbuffer_size3i_(i);
		}

		while (md_.ringbuffer_inf_origin3i_(i) < md_.ringbuffer_inf_lowbound3i_(i)) {
			md_.ringbuffer_inf_origin3i_(i) += md_.ringbuffer_inf_size3i_(i);
		}
		while (md_.ringbuffer_inf_origin3i_(i) > md_.ringbuffer_inf_upbound3i_(i)) {
			md_.ringbuffer_inf_origin3i_(i) -= md_.ringbuffer_inf_size3i_(i);
		}
	}

#if GRID_MAP_NEW_PLATFORM_TEST
	testIndexingCost();
#endif
}

void GridMap::clearBuffer(char casein, int bound) {
	for (int x = (casein == 0 ? bound : md_.ringbuffer_lowbound3i_(0));
		 x <= (casein == 1 ? bound : md_.ringbuffer_upbound3i_(0)); ++x)
		for (int y = (casein == 2 ? bound : md_.ringbuffer_lowbound3i_(1));
			 y <= (casein == 3 ? bound : md_.ringbuffer_upbound3i_(1)); ++y)
			for (int z = (casein == 4 ? bound : md_.ringbuffer_lowbound3i_(2));
				 z <= (casein == 5 ? bound : md_.ringbuffer_upbound3i_(2)); ++z) {
				Eigen::Vector3i id_global(x, y, z);
				int				id_buf	   = globalIdx2BufIdx(id_global);
				int				id_buf_inf = globalIdx2InfBufIdx(id_global);
				Eigen::Vector3i id_global_inf_clr(
					(casein == 0 ? x + mp_.inf_grid_ : (casein == 1 ? x - mp_.inf_grid_ : x)),
					(casein == 2 ? y + mp_.inf_grid_ : (casein == 3 ? y - mp_.inf_grid_ : y)),
					(casein == 4 ? z + mp_.inf_grid_ : (casein == 5 ? z - mp_.inf_grid_ : z)));
				// int id_buf_inf_clr = globalIdx2InfBufIdx(id_global_inf_clr);

				// md_.occupancy_buffer_inflate_[id_buf_inf_clr] = 0;
				md_.count_hit_[id_buf]			= 0;
				md_.count_hit_and_miss_[id_buf] = 0;
				md_.flag_traverse_[id_buf]		= md_.raycast_num_;
				md_.flag_rayend_[id_buf]		= md_.raycast_num_;
				md_.occupancy_buffer_[id_buf]	= mp_.clamp_min_log_;

				if (md_.occupancy_buffer_inflate_[id_buf_inf] > GRID_MAP_OBS_FLAG) {
					changeInfBuf(false, id_buf_inf, id_global);
				}
			}

#if GRID_MAP_NEW_PLATFORM_TEST
	for (int x = (casein == 0 ? bound : md_.ringbuffer_lowbound3i_(0));
		 x <= (casein == 1 ? bound : md_.ringbuffer_upbound3i_(0)); ++x)
		for (int y = (casein == 2 ? bound : md_.ringbuffer_lowbound3i_(1));
			 y <= (casein == 3 ? bound : md_.ringbuffer_upbound3i_(1)); ++y)
			for (int z = (casein == 4 ? bound : md_.ringbuffer_lowbound3i_(2));
				 z <= (casein == 5 ? bound : md_.ringbuffer_upbound3i_(2)); ++z) {
				Eigen::Vector3i id_global_inf_clr(
					(casein == 0 ? x + mp_.inf_grid_ : (casein == 1 ? x - mp_.inf_grid_ : x)),
					(casein == 2 ? y + mp_.inf_grid_ : (casein == 3 ? y - mp_.inf_grid_ : y)),
					(casein == 4 ? z + mp_.inf_grid_ : (casein == 5 ? z - mp_.inf_grid_ : z)));
				int id_buf_inf_clr = globalIdx2InfBufIdx(id_global_inf_clr);
				if (md_.occupancy_buffer_inflate_[id_buf_inf_clr] != 0) {
					ROS_ERROR("Here should be 0!!! md_.occupancy_buffer_inflate_[id_buf_inf_clr]=%d",
							  md_.occupancy_buffer_inflate_[id_buf_inf_clr]);
				}
			}
#endif
}

bool GridMap::findNearestFreePoint(const Eigen::Vector3d &pos, Eigen::Vector3d &free_pos, double max_radius, const Eigen::Vector3d &preferred_dir) {
	if (!getInflateOccupancy(pos)) {
		free_pos = pos;
		return true;
	}

	Eigen::Vector3i start_idx = pos2GlobalIdx(pos);
	int max_expand = (int)ceil(max_radius * mp_.resolution_inv_);
	// Safety margin must exceed optimizer's obstacle_clearance_soft (default 0.5m)
	// to ensure the BFS result is actually plannable by the trajectory optimizer.
	const int safety_margin_voxels = std::max(2, (int)ceil(mp_.bfs_safety_margin_scale_ * mp_.resolution_inv_));

	// Check if we have a preferred direction (XY only)
	Eigen::Vector3d pdir = preferred_dir;
	pdir(2) = 0.0;
	bool has_preferred = pdir.norm() > 1e-6;
	if (has_preferred) pdir.normalize();

	struct IdxHash {
		size_t operator()(const Eigen::Vector3i &v) const {
			size_t h = std::hash<int>()(v(0));
			h ^= std::hash<int>()(v(1)) + 0x9e3779b9 + (h << 6) + (h >> 2);
			h ^= std::hash<int>()(v(2)) + 0x9e3779b9 + (h << 6) + (h >> 2);
			return h;
		}
	};
	struct IdxEqual {
		bool operator()(const Eigen::Vector3i &a, const Eigen::Vector3i &b) const {
			return a(0) == b(0) && a(1) == b(1) && a(2) == b(2);
		}
	};

	std::queue<std::pair<Eigen::Vector3i, int>> queue;
	std::unordered_set<Eigen::Vector3i, IdxHash, IdxEqual> visited;

	queue.push({start_idx, 0});
	visited.insert(start_idx);

	// XY-plane only: 4-connected neighbors (no Z expansion)
	static const int dx[] = {1, -1, 0, 0};
	static const int dy[] = {0, 0, 1, -1};

	// For directional preference: collect candidates and pick best aligned
	struct Candidate {
		Eigen::Vector3d safe_pos;
		double score;
		bool has_margin;  // true if candidate has full safety margin
	};
	std::vector<Candidate> candidates;
	int min_free_depth = INT_MAX;
	const int extra_search_depth = 10;

	while (!queue.empty()) {
		Eigen::Vector3i cur = queue.front().first;
		int cur_depth = queue.front().second;
		queue.pop();

		// Stop searching after exploring enough beyond the first free voxel
		if (has_preferred && !candidates.empty() && cur_depth > min_free_depth + extra_search_depth)
			break;

		for (int d = 0; d < 4; d++) {
			Eigen::Vector3i nbr(cur(0) + dx[d], cur(1) + dy[d], start_idx(2));

			if (visited.count(nbr))
				continue;

			Eigen::Vector3i diff = nbr - start_idx;
			if (diff.cwiseAbs().maxCoeff() > max_expand)
				continue;

			if (!isInInfBuf(nbr))
				continue;

			visited.insert(nbr);

			Eigen::Vector3d nbr_pos = globalIdx2Pos(nbr);
			if (!getInflateOccupancy(nbr_pos)) {
				int nbr_depth = cur_depth + 1;
				if (nbr_depth < min_free_depth)
					min_free_depth = nbr_depth;

				// Push away from obstacle center (radially outward)
				Eigen::Vector3d direction = (nbr_pos - pos);
				direction(2) = 0.0;
				double dir_norm = direction.norm();
				if (dir_norm > 1e-6) direction /= dir_norm;
				else direction = Eigen::Vector3d(1, 0, 0);

				Eigen::Vector3d candidate = nbr_pos + direction * safety_margin_voxels * mp_.resolution_;
				candidate(2) = pos(2);

				Eigen::Vector3d safe;
				bool good_margin = false;
				if (isInInfBuf(candidate) && !getInflateOccupancy(candidate)) {
					safe = candidate;
					good_margin = true;
				} else {
					Eigen::Vector3d walk_pt = nbr_pos;
					walk_pt(2) = pos(2);
					bool found_safe = false;
					for (int step = 1; step <= safety_margin_voxels; step++) {
						walk_pt = nbr_pos + direction * step * mp_.resolution_;
						walk_pt(2) = pos(2);
						if (!isInInfBuf(walk_pt) || getInflateOccupancy(walk_pt)) break;
						if (step == safety_margin_voxels) found_safe = true;
					}
					if (found_safe) {
						safe = walk_pt;
						safe(2) = pos(2);
						good_margin = true;
					} else {
						safe = nbr_pos;
						safe(2) = pos(2);
						good_margin = false;
					}
				}

				if (!has_preferred) {
					// No preferred direction: return first found (original behavior)
					free_pos = safe;
					return true;
				}

				// Score by alignment with preferred direction
				Eigen::Vector3d to_safe = safe - pos;
				to_safe(2) = 0.0;
				double n = to_safe.norm();
				double score = (n > 1e-6) ? to_safe.dot(pdir) / n : 0.0;
				candidates.push_back({safe, score, good_margin});
			} else {
				queue.push({nbr, cur_depth + 1});
			}
		}
	}

	if (candidates.empty())
		return false;

	// First try: pick best-aligned candidate WITH proper safety margin
	double best_score = -2.0;
	bool found_with_margin = false;
	for (size_t i = 0; i < candidates.size(); i++) {
		if (candidates[i].has_margin && candidates[i].score > best_score) {
			best_score = candidates[i].score;
			free_pos = candidates[i].safe_pos;
			found_with_margin = true;
		}
	}
	if (found_with_margin)
		return true;

	// Fallback: no candidate with margin, pick best-aligned anyway
	best_score = -2.0;
	for (size_t i = 0; i < candidates.size(); i++) {
		if (candidates[i].score > best_score) {
			best_score = candidates[i].score;
			free_pos = candidates[i].safe_pos;
		}
	}
	return true;
}

Eigen::Vector3d GridMap::closetPointInMap(const Eigen::Vector3d &pt, const Eigen::Vector3d &camera_pt) {
	Eigen::Vector3d diff   = pt - camera_pt;
	Eigen::Vector3d max_tc = md_.ringbuffer_upbound3d_ - camera_pt;
	Eigen::Vector3d min_tc = md_.ringbuffer_lowbound3d_ - camera_pt;

	double min_t = 1000000;

	for (int i = 0; i < 3; ++i) {
		if (fabs(diff[i]) > 0) {

			double t1 = max_tc[i] / diff[i];
			if (t1 > 0 && t1 < min_t)
				min_t = t1;

			double t2 = min_tc[i] / diff[i];
			if (t2 > 0 && t2 < min_t)
				min_t = t2;
		}
	}

	return camera_pt + (min_t - 1e-3) * diff;
}

bool GridMap::checkDepthOdomNeedupdate() {
	if (md_.last_occ_update_time_.toSec() < 1.0) {
		md_.last_occ_update_time_ = ros::Time::now();
	}

	// Independent odometry-staleness check for the LiDAR path. The occ_need_update_
	// test below only catches a dead cloud stream; if odom dies while clouds keep
	// arriving, every point would be projected with a frozen camera_pos_ and the map
	// would silently corrupt. Only armed on the cloud path: when the depth path is
	// active odomCallback deliberately shuts indep_odom_sub_ down, which would make
	// last_odom_time_ go stale by design and trip a false emergency stop.
	const bool odom_stale =
		md_.flag_have_ever_received_cloud_ && !md_.flag_have_ever_received_depth_ &&
		(ros::Time::now() - md_.last_odom_time_).toSec() > mp_.odom_depth_timeout_;
	if (odom_stale) {
		ROS_ERROR("odom lost! ros::Time::now()=%f, md_.last_odom_time_=%f, mp_.odom_depth_timeout_=%f",
				  ros::Time::now().toSec(), md_.last_odom_time_.toSec(), mp_.odom_depth_timeout_);
		md_.flag_depth_odom_timeout_ = true;
	}

	if (!md_.occ_need_update_) {
		// Arm the timeout once ANY sensing stream has been seen. On this platform the
		// depth path is unused (depth_topic is a dummy /noise2) and the map is fed by
		// /cloud_registered, so gating on the depth flag alone left this failsafe dead.
		if ((md_.flag_have_ever_received_depth_ || md_.flag_have_ever_received_cloud_) &&
			(ros::Time::now() - md_.last_occ_update_time_).toSec() > mp_.odom_depth_timeout_) {
			ROS_ERROR(
				"odom or depth lost! ros::Time::now()=%f, md_.last_occ_update_time_=%f, mp_.odom_depth_timeout_=%f",
				ros::Time::now().toSec(), md_.last_occ_update_time_.toSec(), mp_.odom_depth_timeout_);
			md_.flag_depth_odom_timeout_ = true;
		}
		return false;
	}
	// Reaching here means a fresh non-empty cloud is about to be integrated; with odom
	// also fresh, both streams have demonstrably recovered, so release the timeout
	// latch. Without this the flag stayed true forever and a healed ground-time gap
	// (lidar pipeline restart, brief dropout) forced EMERGENCY_STOP on every later
	// mission until the planner node was restarted.
	if (md_.flag_depth_odom_timeout_ && !odom_stale) {
		ROS_WARN("odom and cloud streams are back; clearing the sensor-timeout failsafe.");
		md_.flag_depth_odom_timeout_ = false;
	}
	md_.last_occ_update_time_ = ros::Time::now();

	return true;
}

void GridMap::publishMap() {

	if (map_pub_.getNumSubscribers() <= 0)
		return;

	Eigen::Vector3d heading = (md_.camera_r_m_ * md_.cam2body_.block<3, 3>(0, 0).transpose()).block<3, 1>(0, 0);
	pcl::PointCloud<pcl::PointXYZ> cloud;
	double lbz = mp_.enable_virtual_walll_ ? max(md_.ringbuffer_lowbound3d_(2), mp_.virtual_ground_)
										   : md_.ringbuffer_lowbound3d_(2);
	double ubz =
		mp_.enable_virtual_walll_ ? min(md_.ringbuffer_upbound3d_(2), mp_.virtual_ceil_) : md_.ringbuffer_upbound3d_(2);
	if (md_.ringbuffer_upbound3d_(0) - md_.ringbuffer_lowbound3d_(0) > mp_.resolution_ &&
		(md_.ringbuffer_upbound3d_(1) - md_.ringbuffer_lowbound3d_(1)) > mp_.resolution_ &&
		(ubz - lbz) > mp_.resolution_)
		for (double xd = md_.ringbuffer_lowbound3d_(0) + mp_.resolution_ / 2; xd <= md_.ringbuffer_upbound3d_(0);
			 xd += mp_.resolution_)
			for (double yd = md_.ringbuffer_lowbound3d_(1) + mp_.resolution_ / 2; yd <= md_.ringbuffer_upbound3d_(1);
				 yd += mp_.resolution_)
				for (double zd = lbz + mp_.resolution_ / 2; zd <= ubz; zd += mp_.resolution_) {
					// Eigen::Vector3d relative_dir = (Eigen::Vector3d(xd, yd, zd) - md_.camera_pos_);
					// if (heading.dot(relative_dir.normalized()) > 0.5) {
					// 	if (md_.occupancy_buffer_[globalIdx2BufIdx(pos2GlobalIdx(Eigen::Vector3d(xd, yd, zd)))] >=
					// 		mp_.min_occupancy_log_)
					// 		cloud.push_back(pcl::PointXYZ(xd, yd, zd));
					// }
					// 原版只发布相机视角内的，这里雷达为360度，不需要
					if (getOccupancy(Eigen::Vector3d(xd, yd, zd))) {
						cloud.push_back(pcl::PointXYZ(xd, yd, zd));
					}
				}

	cloud.width			  = cloud.points.size();
	cloud.height		  = 1;
	cloud.is_dense		  = true;
	cloud.header.frame_id = mp_.frame_id_;
	sensor_msgs::PointCloud2 cloud_msg;

	pcl::toROSMsg(cloud, cloud_msg);
	map_pub_.publish(cloud_msg);
}

void GridMap::publishMapInflate() {

	if (map_inf_pub_.getNumSubscribers() <= 0)
		return;

	Eigen::Vector3d heading = (md_.camera_r_m_ * md_.cam2body_.block<3, 3>(0, 0).transpose()).block<3, 1>(0, 0);
	pcl::PointCloud<pcl::PointXYZ> cloud;
	double lbz = mp_.enable_virtual_walll_ ? max(md_.ringbuffer_inf_lowbound3d_(2), mp_.virtual_ground_)
										   : md_.ringbuffer_inf_lowbound3d_(2);
	double ubz = mp_.enable_virtual_walll_ ? min(md_.ringbuffer_inf_upbound3d_(2), mp_.virtual_ceil_)
										   : md_.ringbuffer_inf_upbound3d_(2);
	if (md_.ringbuffer_inf_upbound3d_(0) - md_.ringbuffer_inf_lowbound3d_(0) > mp_.resolution_ &&
		(md_.ringbuffer_inf_upbound3d_(1) - md_.ringbuffer_inf_lowbound3d_(1)) > mp_.resolution_ &&
		(ubz - lbz) > mp_.resolution_)
		for (double xd = md_.ringbuffer_inf_lowbound3d_(0) + mp_.resolution_ / 2; xd < md_.ringbuffer_inf_upbound3d_(0);
			 xd += mp_.resolution_)
			for (double yd = md_.ringbuffer_inf_lowbound3d_(1) + mp_.resolution_ / 2;
				 yd < md_.ringbuffer_inf_upbound3d_(1); yd += mp_.resolution_)
				for (double zd = lbz + mp_.resolution_ / 2; zd < ubz; zd += mp_.resolution_) {
					// Eigen::Vector3d relative_dir = (Eigen::Vector3d(xd, yd, zd) - md_.camera_pos_);
					// if (heading.dot(relative_dir.normalized()) > 0.5) {
					// 	if (md_.occupancy_buffer_inflate_[globalIdx2InfBufIdx(
					// 			pos2GlobalIdx(Eigen::Vector3d(xd, yd, zd)))])
					// 		cloud.push_back(pcl::PointXYZ(xd, yd, zd));
					// }
					// 同上面
					if (getInflateOccupancy(Eigen::Vector3d(xd, yd, zd))) {
						cloud.push_back(pcl::PointXYZ(xd, yd, zd));
					}
				}

	cloud.width			  = cloud.points.size();
	cloud.height		  = 1;
	cloud.is_dense		  = true;
	cloud.header.frame_id = mp_.frame_id_;
	sensor_msgs::PointCloud2 cloud_msg;

	pcl::toROSMsg(cloud, cloud_msg);
	map_inf_pub_.publish(cloud_msg);
}

void GridMap::testIndexingCost() {
	if (!mp_.have_initialized_)
		return;

	ros::Time t0 = ros::Time::now();
	double	  a	 = 0;
	int		  b	 = 0;
	for (int i = 0; i < 10; ++i)
		for (int x = md_.ringbuffer_lowbound3i_(0); x <= md_.ringbuffer_upbound3i_(0); ++x)
			for (int y = md_.ringbuffer_lowbound3i_(1); y <= md_.ringbuffer_upbound3i_(1); ++y)
				for (int z = md_.ringbuffer_lowbound3i_(2); z <= md_.ringbuffer_upbound3i_(2); ++z) {
					b += x + y + z;
				}
	ros::Time t1 = ros::Time::now();

	for (int i = 0; i < 10; ++i)
		for (int x = md_.ringbuffer_lowbound3i_(0); x <= md_.ringbuffer_upbound3i_(0); ++x)
			for (int y = md_.ringbuffer_lowbound3i_(1); y <= md_.ringbuffer_upbound3i_(1); ++y)
				for (int z = md_.ringbuffer_lowbound3i_(2); z <= md_.ringbuffer_upbound3i_(2); ++z) {
					int id_buf_inf_clr = globalIdx2InfBufIdx(Eigen::Vector3i(x, y, z)); // 8396us = 7970
					b += id_buf_inf_clr;
					b += x + y + z;
				}
	ros::Time t2 = ros::Time::now();

	for (int i = 0; i < 10; ++i)
		for (int x = md_.ringbuffer_lowbound3i_(0); x <= md_.ringbuffer_upbound3i_(0); ++x)
			for (int y = md_.ringbuffer_lowbound3i_(1); y <= md_.ringbuffer_upbound3i_(1); ++y)
				for (int z = md_.ringbuffer_lowbound3i_(2); z <= md_.ringbuffer_upbound3i_(2); ++z) {
					Eigen::Vector3d pos = globalIdx2Pos(Eigen::Vector3i(x, y, z)); // 6553us = 6127
					a += pos.sum();
					b += x + y + z;
				}
	ros::Time t3 = ros::Time::now();

	for (int i = 0; i < 10; ++i)
		for (double xd = md_.ringbuffer_lowbound3d_(0); xd <= md_.ringbuffer_upbound3d_(0); xd += mp_.resolution_)
			for (double yd = md_.ringbuffer_lowbound3d_(1); yd <= md_.ringbuffer_upbound3d_(1); yd += mp_.resolution_)
				for (double zd = md_.ringbuffer_lowbound3d_(2); zd <= md_.ringbuffer_upbound3d_(2);
					 zd += mp_.resolution_) {
					a += xd + yd + zd;
				}
	ros::Time t4 = ros::Time::now();

	for (int i = 0; i < 10; ++i)
		for (double xd = md_.ringbuffer_lowbound3d_(0); xd <= md_.ringbuffer_upbound3d_(0); xd += mp_.resolution_)
			for (double yd = md_.ringbuffer_lowbound3d_(1); yd <= md_.ringbuffer_upbound3d_(1); yd += mp_.resolution_)
				for (double zd = md_.ringbuffer_lowbound3d_(2); zd <= md_.ringbuffer_upbound3d_(2);
					 zd += mp_.resolution_) {
					Eigen::Vector3i idx = pos2GlobalIdx(Eigen::Vector3d(xd, yd, zd)); // 7088us = 478us
					a += xd + yd + zd;
					b += idx.sum();
				}
	ros::Time t5 = ros::Time::now();

	for (int i = 0; i < 10; ++i)
		for (double xd = md_.ringbuffer_lowbound3d_(0); xd <= md_.ringbuffer_upbound3d_(0); xd += mp_.resolution_)
			for (double yd = md_.ringbuffer_lowbound3d_(1); yd <= md_.ringbuffer_upbound3d_(1); yd += mp_.resolution_)
				for (double zd = md_.ringbuffer_lowbound3d_(2); zd <= md_.ringbuffer_upbound3d_(2);
					 zd += mp_.resolution_) {
					int id_buf_inf_clr = globalIdx2InfBufIdx(pos2GlobalIdx(Eigen::Vector3d(xd, yd, zd)));
					a += xd + yd + zd;
					b += id_buf_inf_clr;
				}
	ros::Time t6 = ros::Time::now();

	for (int i = 0; i < 10; ++i)
		for (size_t i = 0; i < md_.occupancy_buffer_.size(); ++i) {
			b += i;
		}
	ros::Time t7 = ros::Time::now();

	for (int i = 0; i < 10; ++i)
		for (size_t i = 0; i < md_.occupancy_buffer_.size(); ++i) {
			Eigen::Vector3i idx = BufIdx2GlobalIdx(i); // 36939
			b += i;
			b += idx.sum();
		}
	ros::Time t8 = ros::Time::now();

	int n = md_.occupancy_buffer_.size() * 10;

	cout << "a=" << a << " b=" << b << endl;
	printf("iter=%d, t1-t0=%f, t2-t1=%f, t3-t2=%f, t4-t3=%f, t5-t4=%f, t6-t5=%f, t7-t6=%f, t8-t7=%f\n", n,
		   (t1 - t0).toSec(), (t2 - t1).toSec(), (t3 - t2).toSec(), (t4 - t3).toSec(), (t5 - t4).toSec(),
		   (t6 - t5).toSec(), (t7 - t6).toSec(), (t8 - t7).toSec());
	printf("globalIdx2InfBufIdx():%fns(1.88), globalIdx2Pos():%fns(0.70), pos2GlobalIdx():%fns(1.11), "
		   "globalIdx2InfBufIdx(pos2GlobalIdx()):%fns(3.56), BufIdx2GlobalIdx():%fns(10.05)\n",
		   ((t2 - t1) - (t1 - t0)).toSec() * 1e9 / n, ((t3 - t2) - (t1 - t0)).toSec() * 1e9 / n,
		   ((t5 - t4) - (t4 - t3)).toSec() * 1e9 / n, ((t6 - t5) - (t4 - t3)).toSec() * 1e9 / n,
		   ((t8 - t7) - (t7 - t6)).toSec() * 1e9 / n);
}
