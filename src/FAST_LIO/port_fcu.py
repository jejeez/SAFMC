"""Port aeromaze's FCU-frame output into upstream FAST_LIO (ROS 2 branch).

Ported from aeromaze FAST_LIO (ROS 1, laserMapping.cpp: fcu_pose_twist_from_state,
maybe_init_fcu_gravity_map, fcu_world_from_cam, fcu_body_twist, publish_mavros_vision_pose):

* Pose/twist of the FCU (not the lidar IMU) via extrinsic_T_fcu / extrinsic_R_fcu (R_F_L, p_F_L),
  including the lever arm in the velocity.
* Output world frame "map": gravity-aligned, origin and yaw = first FCU pose.
  /Odometry is held back until that frame exists.
* /Odometry: frame map -> fcu, twist in the FCU body frame, fixed or EKF covariance
  (upstream filled the covariance after publishing, so it never went out).
* TF map -> fcu; clouds and path in map.
* Optional pose-only /mavros/vision_pose/pose (aeromaze: ODOMETRY with velocity upset EKF2).

Not ported (yet): /Odometry_hf, prior-map relocalisation, still re-levelling.
Usage: python3 port_fcu.py <path/to/laserMapping.cpp>
"""
import re
import sys

path = sys.argv[1]
src = open(path).read()
if 'AEROMAZE_FCU_PORT' in src:
    sys.exit('already patched')
# Whitespace-only lines -> empty, in the file and in every anchor, so anchors don't depend on
# trailing spaces.
blank = re.compile(r'^[ \t]+$', re.M)
src = blank.sub('', src)


def sub(old, new, count=1):
    global src
    old = blank.sub('', old)
    n = src.count(old)
    if n != count:
        sys.exit(f'anchor found {n} times (want {count}):\n{old[:200]}')
    src = src.replace(old, new)


# --- 1. globals + helpers, after p_imu -------------------------------------------------
sub('shared_ptr<ImuProcess> p_imu(new ImuProcess());\n', r'''shared_ptr<ImuProcess> p_imu(new ImuProcess());

/*** AEROMAZE_FCU_PORT: FCU-frame output (ported from aeromaze FAST_LIO, ROS 1) ***/
// Frames: C = camera_init (FAST-LIO world), L = lidar IMU (FAST-LIO body), F = FCU,
// M = output map (gravity-aligned, origin and yaw at the first FCU pose).
bool           transform_to_fcu = false;
vector<double> extrinT_fcu(3, 0.0), extrinR_fcu(9, 0.0);
V3D            FCU_T_wrt_LidarIMU(Zero3d);   // p_F_L: lidar-IMU origin in the FCU frame
M3D            FCU_R_wrt_LidarIMU(Eye3d);    // R_F_L: lidar-IMU frame -> FCU frame
string         fcu_world_frame_id = "map", fcu_body_frame_id = "fcu";
bool           map_world_initialized = false;
M3D            R_C_M0(Eye3d);
V3D            p_C_M0(Zero3d);
bool           fixed_odom_cov_en = true, vision_pose_en = true;
vector<double> fixed_pose_cov_diag{0.1, 0.1, 0.1, 0.2, 0.2, 0.2};
vector<double> fixed_twist_cov_diag{0.10, 0.10, 0.10, 0.05, 0.05, 0.05};

// Bias-corrected gyro (lidar-IMU frame) from the last IMU sample of the current scan.
inline V3D latest_unbiased_gyro()
{
    V3D w(Zero3d);
    if (!Measures.imu.empty() && Measures.imu.back() != nullptr)
    {
        const auto &g = Measures.imu.back()->angular_velocity;
        w << g.x - state_point.bg[0], g.y - state_point.bg[1], g.z - state_point.bg[2];
    }
    return w;
}

// Lidar-IMU state (in C) -> FCU pose/twist (in C). Velocity includes the lever arm.
inline void fcu_pose_twist_from_state(const V3D &pos_L_C, const M3D &R_C_L, const V3D &vel_L_C,
                                      const V3D &omega_L, V3D &p_C_F, M3D &R_C_F, V3D &v_C_F, V3D &w_C_F)
{
    const V3D t_LF_L = -FCU_R_wrt_LidarIMU.transpose() * FCU_T_wrt_LidarIMU;  // L origin -> F origin, in L
    const V3D r_C_LF = R_C_L * t_LF_L;
    p_C_F = pos_L_C + r_C_LF;
    R_C_F = R_C_L * FCU_R_wrt_LidarIMU.transpose();
    w_C_F = R_C_L * omega_L;
    v_C_F = vel_L_C + w_C_F.cross(r_C_LF);
}

inline void compute_fcu_pose_twist_in_cam_init(V3D &p_C_F, M3D &R_C_F, V3D &v_C_F, V3D &w_C_F)
{
    fcu_pose_twist_from_state(state_point.pos, state_point.rot.toRotationMatrix(), state_point.vel,
                              latest_unbiased_gyro(), p_C_F, R_C_F, v_C_F, w_C_F);
}

// Fix the output map frame M at the first FCU pose: z up (against FAST-LIO's gravity estimate),
// x = FCU x projected on the horizontal plane, origin = FCU position.
inline void maybe_init_fcu_gravity_map(const V3D &p_C_F, const M3D &R_C_F)
{
    if (map_world_initialized) return;
    const V3D grav_C = state_point.grav;
    if (grav_C.norm() < 1e-6) return;
    const V3D g_F = R_C_F.transpose() * grav_C.normalized();
    const V3D z_M_F = -g_F.normalized();
    V3D x_proj = V3D(1, 0, 0) - z_M_F * z_M_F.x();
    if (x_proj.norm() < 1e-6) x_proj = V3D(0, 1, 0) - z_M_F * z_M_F.y();
    V3D x_M_F = x_proj.normalized();
    const V3D y_M_F = z_M_F.cross(x_M_F).normalized();
    x_M_F = y_M_F.cross(z_M_F).normalized();
    M3D R_F_M;
    R_F_M.col(0) = x_M_F;
    R_F_M.col(1) = y_M_F;
    R_F_M.col(2) = z_M_F;
    R_C_M0 = R_C_F * R_F_M;
    p_C_M0 = p_C_F;
    map_world_initialized = true;
    const V3D tilt = SO3ToEuler(R_F_M.transpose());
    RCLCPP_INFO(rclcpp::get_logger("laser_mapping"),
                "Output map frame '%s' initialised at the first FCU pose (FCU roll %.2f pitch %.2f deg vs gravity)",
                fcu_world_frame_id.c_str(), tilt(0), tilt(1));
}

inline V3D cam_to_map(const V3D &p_C)
{
    return map_world_initialized ? V3D(R_C_M0.transpose() * (p_C - p_C_M0)) : p_C;
}
/*** end AEROMAZE_FCU_PORT globals ***/
''')

# --- 2. published clouds go to the map frame -------------------------------------------
sub('''    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

void RGBpointBodyLidarToIMU''', '''    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);
    p_global = cam_to_map(p_global);  // AEROMAZE_FCU_PORT: publish clouds in the map frame

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

void RGBpointBodyLidarToIMU''')
sub('laserCloudmsg.header.frame_id = "camera_init";', 'laserCloudmsg.header.frame_id = fcu_world_frame_id;', 2)
sub('laserCloudFullRes3.header.frame_id = "camera_init";', 'laserCloudFullRes3.header.frame_id = fcu_world_frame_id;')
sub('msg_body_pose.header.frame_id = "camera_init";', 'msg_body_pose.header.frame_id = fcu_world_frame_id;')
sub('path.header.frame_id ="camera_init";', 'path.header.frame_id = fcu_world_frame_id;')

# --- 3. pose / twist / odometry ------------------------------------------------------------
sub('''template<typename T>
void set_posestamp(T & out)
{
    out.pose.position.x = state_point.pos(0);
    out.pose.position.y = state_point.pos(1);
    out.pose.position.z = state_point.pos(2);
    out.pose.orientation.x = geoQuat.x;
    out.pose.orientation.y = geoQuat.y;
    out.pose.orientation.z = geoQuat.z;
    out.pose.orientation.w = geoQuat.w;

}
''', '''template<typename T>
void set_posestamp(T & out)
{
    // AEROMAZE_FCU_PORT: FCU pose in the gravity-aligned map frame.
    V3D p_C_F, v_C_F, w_C_F;
    M3D R_C_F;
    compute_fcu_pose_twist_in_cam_init(p_C_F, R_C_F, v_C_F, w_C_F);
    maybe_init_fcu_gravity_map(p_C_F, R_C_F);
    const V3D pos = cam_to_map(p_C_F);
    Eigen::Quaterniond q(M3D(R_C_M0.transpose() * R_C_F));
    q.normalize();
    out.pose.position.x = pos(0);
    out.pose.position.y = pos(1);
    out.pose.position.z = pos(2);
    out.pose.orientation.x = q.x();
    out.pose.orientation.y = q.y();
    out.pose.orientation.z = q.z();
    out.pose.orientation.w = q.w();
}

template<typename T>
void set_twiststamp(T & out)
{
    // AEROMAZE_FCU_PORT: FCU linear/angular velocity expressed in the FCU body frame.
    V3D p_C_F, v_C_F, w_C_F;
    M3D R_C_F;
    compute_fcu_pose_twist_in_cam_init(p_C_F, R_C_F, v_C_F, w_C_F);
    const V3D v = R_C_F.transpose() * v_C_F, w = R_C_F.transpose() * w_C_F;
    out.twist.linear.x = v(0);
    out.twist.linear.y = v(1);
    out.twist.linear.z = v(2);
    out.twist.angular.x = w(0);
    out.twist.angular.y = w(1);
    out.twist.angular.z = w(2);
}
''')

sub('''    odomAftMapped.header.frame_id = "camera_init";
    odomAftMapped.child_frame_id = "body";
    odomAftMapped.header.stamp = get_ros_time(lidar_end_time);
    set_posestamp(odomAftMapped.pose);
    pubOdomAftMapped->publish(odomAftMapped);
    auto P = kf.get_P();
    for (int i = 0; i < 6; i ++)
    {
        int k = i < 3 ? i + 3 : i - 3;
        odomAftMapped.pose.covariance[i*6 + 0] = P(k, 3);
        odomAftMapped.pose.covariance[i*6 + 1] = P(k, 4);
        odomAftMapped.pose.covariance[i*6 + 2] = P(k, 5);
        odomAftMapped.pose.covariance[i*6 + 3] = P(k, 0);
        odomAftMapped.pose.covariance[i*6 + 4] = P(k, 1);
        odomAftMapped.pose.covariance[i*6 + 5] = P(k, 2);
    }

    geometry_msgs::msg::TransformStamped trans;
    trans.header.frame_id = "camera_init";
    trans.child_frame_id = "body";''', '''    // AEROMAZE_FCU_PORT: map -> fcu, twist, covariance filled BEFORE publishing.
    set_posestamp(odomAftMapped.pose);   // also initialises the map frame on the first call
    if (!map_world_initialized) return;
    odomAftMapped.header.frame_id = fcu_world_frame_id;
    odomAftMapped.child_frame_id = fcu_body_frame_id;
    odomAftMapped.header.stamp = get_ros_time(lidar_end_time);
    set_twiststamp(odomAftMapped.twist);
    std::fill(odomAftMapped.pose.covariance.begin(), odomAftMapped.pose.covariance.end(), 0.0);
    std::fill(odomAftMapped.twist.covariance.begin(), odomAftMapped.twist.covariance.end(), 0.0);
    if (fixed_odom_cov_en)
    {
        for (int i = 0; i < 6; ++i)
        {
            odomAftMapped.pose.covariance[i * 6 + i] = fixed_pose_cov_diag[i];
            odomAftMapped.twist.covariance[i * 6 + i] = fixed_twist_cov_diag[i];
        }
    }
    else
    {
        auto P = kf.get_P();   // EKF covariance (lidar-IMU frame, camera_init axes)
        for (int i = 0; i < 6; i ++)
        {
            int k = i < 3 ? i + 3 : i - 3;
            odomAftMapped.pose.covariance[i*6 + 0] = P(k, 3);
            odomAftMapped.pose.covariance[i*6 + 1] = P(k, 4);
            odomAftMapped.pose.covariance[i*6 + 2] = P(k, 5);
            odomAftMapped.pose.covariance[i*6 + 3] = P(k, 0);
            odomAftMapped.pose.covariance[i*6 + 4] = P(k, 1);
            odomAftMapped.pose.covariance[i*6 + 5] = P(k, 2);
        }
    }
    pubOdomAftMapped->publish(odomAftMapped);

    geometry_msgs::msg::TransformStamped trans;
    trans.header.frame_id = fcu_world_frame_id;
    trans.child_frame_id = fcu_body_frame_id;''')

sub('''void publish_path(rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath)''',
    '''// AEROMAZE_FCU_PORT: pose-only vision input for MAVROS (aeromaze: full ODOMETRY with
// velocity made EKF2 reject arming, so only the pose goes to the FCU).
void publish_vision_pose(rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub)
{
    if (!map_world_initialized) return;
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = get_ros_time(lidar_end_time);
    msg.header.frame_id = fcu_world_frame_id;
    msg.pose = odomAftMapped.pose.pose;
    pub->publish(msg);
}

void publish_path(rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath)''')
sub('''void publish_path(rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath)
{
    set_posestamp(msg_body_pose);''', '''void publish_path(rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath)
{
    if (!map_world_initialized) return;
    set_posestamp(msg_body_pose);''')

# --- 4. parameters ------------------------------------------------------------------------
sub('''        this->declare_parameter<vector<double>>("mapping.extrinsic_R", vector<double>());
''', '''        this->declare_parameter<vector<double>>("mapping.extrinsic_R", vector<double>());
        // AEROMAZE_FCU_PORT parameters
        this->declare_parameter<bool>("mapping.transform_to_fcu_frame", false);
        this->declare_parameter<vector<double>>("mapping.extrinsic_T_fcu", vector<double>{0., 0., 0.});
        this->declare_parameter<vector<double>>("mapping.extrinsic_R_fcu", vector<double>{1., 0., 0., 0., 1., 0., 0., 0., 1.});
        this->declare_parameter<string>("mapping.fcu_world_frame_id", "map");
        this->declare_parameter<string>("mapping.fcu_body_frame_id", "fcu");
        this->declare_parameter<bool>("publish.vision_pose_en", true);
        this->declare_parameter<bool>("publish.fixed_odom_covariance_en", true);
        this->declare_parameter<vector<double>>("publish.fixed_pose_covariance_diag", fixed_pose_cov_diag);
        this->declare_parameter<vector<double>>("publish.fixed_twist_covariance_diag", fixed_twist_cov_diag);
''')
sub('''        RCLCPP_INFO(this->get_logger(), "p_pre->lidar_type %d", p_pre->lidar_type);
''', '''        RCLCPP_INFO(this->get_logger(), "p_pre->lidar_type %d", p_pre->lidar_type);

        // AEROMAZE_FCU_PORT parameters
        this->get_parameter_or<bool>("mapping.transform_to_fcu_frame", transform_to_fcu, false);
        this->get_parameter("mapping.extrinsic_T_fcu", extrinT_fcu);
        this->get_parameter("mapping.extrinsic_R_fcu", extrinR_fcu);
        this->get_parameter("mapping.fcu_world_frame_id", fcu_world_frame_id);
        this->get_parameter("mapping.fcu_body_frame_id", fcu_body_frame_id);
        this->get_parameter("publish.vision_pose_en", vision_pose_en);
        this->get_parameter("publish.fixed_odom_covariance_en", fixed_odom_cov_en);
        this->get_parameter("publish.fixed_pose_covariance_diag", fixed_pose_cov_diag);
        this->get_parameter("publish.fixed_twist_covariance_diag", fixed_twist_cov_diag);
        if (fixed_pose_cov_diag.size() != 6 || fixed_twist_cov_diag.size() != 6)
            throw std::runtime_error("publish.fixed_*_covariance_diag must have 6 entries");
        if (transform_to_fcu)
        {
            if (extrinT_fcu.size() != 3 || extrinR_fcu.size() != 9)
                throw std::runtime_error("mapping.extrinsic_T_fcu needs 3 and extrinsic_R_fcu 9 entries");
            FCU_T_wrt_LidarIMU << VEC_FROM_ARRAY(extrinT_fcu);
            FCU_R_wrt_LidarIMU << MAT_FROM_ARRAY(extrinR_fcu);
        }
        RCLCPP_INFO(this->get_logger(), "FCU output: transform_to_fcu %s, frames %s -> %s, vision_pose %s",
                    transform_to_fcu ? "on" : "off (FCU = lidar IMU)", fcu_world_frame_id.c_str(),
                    fcu_body_frame_id.c_str(), vision_pose_en ? "on" : "off");
''')

# --- 5. vision pose publisher + call -----------------------------------------------------
sub('''        pubPath_ = this->create_publisher<nav_msgs::msg::Path>("/path", 20);
''', '''        pubPath_ = this->create_publisher<nav_msgs::msg::Path>("/path", 20);
        if (vision_pose_en)
            pubVisionPose_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/mavros/vision_pose/pose", 20);
''')
sub('''            publish_odometry(pubOdomAftMapped_, tf_broadcaster_);
''', '''            publish_odometry(pubOdomAftMapped_, tf_broadcaster_);
            if (vision_pose_en) publish_vision_pose(pubVisionPose_);
''')
sub('''    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath_;
''', '''    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pubVisionPose_;
''')

open(path, 'w').write(src)
print('patched', path)
