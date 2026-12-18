"""Port aeromaze's /Odometry_hf (IMU-rate forward-propagated odometry) into FAST_LIO ROS 2.

Apply AFTER port_fcu.py. Ported from aeromaze FAST_LIO (ROS 1): HfOdomAnchor, refresh_hf_anchor,
publish_hf_odometry, ImuProcess::get_acc_scale.

* After every scan update the EKF-corrected lidar-IMU state + map-frame context is snapshotted
  into an anchor (stamped lidar_end_time).
* Every IMU sample (200 Hz on the MID-360/360S) forward-propagates the anchor one IMU period
  (midpoint attitude, constant accel), is committed back (chained), sent through the same FCU and
  map transform as /Odometry, and published on /Odometry_hf. It never feeds back into the ESEKF.
* IMU gap > publish.hf_max_dt: hold the state. No real scan update for > publish.hf_max_dr_s:
  stop publishing, so downstream odom timeouts (px4ctrl failsafe) fire instead of following
  IMU-only drift. Resumes automatically with the next scan.

Difference from aeromaze: the ROS 2 node is single-threaded (imu_cbk and the lidar timer share one
executor), so IMU samples that arrive during scan processing are published right after it.
Usage: python3 port_hf.py <path/to/laserMapping.cpp> <path/to/IMU_Processing.hpp>
"""
import re
import sys

lm_path, imu_path = sys.argv[1], sys.argv[2]
blank = re.compile(r'^[ \t]+$', re.M)


def patch(path, edits, marker):
    src = blank.sub('', open(path).read())
    if marker in src:
        sys.exit(f'{path}: already patched')
    for old, new, count in edits:
        old = blank.sub('', old)
        n = src.count(old)
        if n != count:
            sys.exit(f'{path}: anchor found {n} times (want {count}):\n{old[:200]}')
        src = src.replace(old, new)
    open(path, 'w').write(src)
    print('patched', path)


# --- ImuProcess: expose the accel scale (raw -> m/s^2) it applies -------------------------------
patch(imu_path, [(
    ' public:\n',
    ' public:\n'
    '  // AEROMAZE_HF_PORT: raw accel -> m/s^2 scale, as applied in UndistortPcl (for /Odometry_hf)\n'
    '  double get_acc_scale() const { return mean_acc.norm() > 1e-9 ? G_m_s2 / mean_acc.norm() : G_m_s2; }\n',
    1)], 'AEROMAZE_HF_PORT')

HF_BLOCK = r'''/*** AEROMAZE_HF_PORT: /Odometry_hf, IMU-rate forward-propagated odometry ***/
struct HfOdomAnchor
{
    V3D pos = V3D::Zero();        // EKF-corrected lidar-IMU state in camera_init (C)
    M3D rot = M3D::Identity();    // R_C_L
    V3D vel = V3D::Zero();
    V3D bg  = V3D::Zero();
    V3D ba  = V3D::Zero();
    V3D grav = V3D::Zero();       // gravity in C (m/s^2, matches the scaled-accel model)
    double acc_scale = 1.0;       // raw accel -> m/s^2 (ImuProcess::get_acc_scale)
    M3D R_C_M0_a = M3D::Identity();
    V3D p_C_M0_a = V3D::Zero();
    double timestamp = -1.0;      // time the state is valid at; advanced per IMU sample
    double last_scan_time = -1.0; // last REAL scan update (not advanced by propagation)
    bool valid = false;           // true once the output map frame exists
};
HfOdomAnchor hf_anchor;
mutex        mtx_hf_anchor;
bool         hf_odom_en = false;
double       hf_max_dt = 0.5;     // max single propagation step (s): larger IMU gap -> hold state
double       hf_max_dr_s = 1.0;   // max dead-reckoning time since the last scan (s): then go silent
rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdomHf;

// Lidar timer -> IMU path handoff, called right after publish_odometry.
void refresh_hf_anchor()
{
    lock_guard<mutex> lk(mtx_hf_anchor);
    // Compare with last_scan_time, NOT timestamp (which propagation advances), or every EKF
    // correction would be rejected and /Odometry_hf would dead-reckon until the cap.
    if (hf_anchor.valid && lidar_end_time <= hf_anchor.last_scan_time) return;
    hf_anchor.pos  = state_point.pos;
    hf_anchor.rot  = state_point.rot.toRotationMatrix();
    hf_anchor.vel  = state_point.vel;
    hf_anchor.bg   = state_point.bg;
    hf_anchor.ba   = state_point.ba;
    hf_anchor.grav = state_point.grav;
    hf_anchor.acc_scale = p_imu->get_acc_scale();
    hf_anchor.R_C_M0_a = R_C_M0;
    hf_anchor.p_C_M0_a = p_C_M0;
    hf_anchor.timestamp = lidar_end_time;
    hf_anchor.last_scan_time = lidar_end_time;
    hf_anchor.valid = map_world_initialized;
}

// Per IMU sample (time-shifted copy from imu_cbk, same timebase as lidar_end_time).
void publish_hf_odometry(const sensor_msgs::msg::Imu::SharedPtr &msg)
{
    static rclcpp::Clock steady_clock(RCL_STEADY_TIME);
    static const rclcpp::Logger logger = rclcpp::get_logger("laser_mapping");
    HfOdomAnchor a;
    {
        lock_guard<mutex> lk(mtx_hf_anchor);
        a = hf_anchor;
    }
    if (!a.valid) return;

    const double t  = get_time_sec(msg->header.stamp);
    const double dt = t - a.timestamp;
    if (dt <= 0.0) return;                       // older than the anchor: nothing to add

    const double dr_age = t - a.last_scan_time;
    if (dr_age > hf_max_dr_s)
    {
        RCLCPP_WARN_THROTTLE(logger, steady_clock, 1000,
            "[hf_odom] no scan update for %.2fs (> hf_max_dr_s=%.2fs): suppressing /Odometry_hf",
            dr_age, hf_max_dr_s);
        return;
    }

    V3D omega(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
    omega -= a.bg;
    V3D acc(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
    acc = acc * a.acc_scale - a.ba;

    V3D pos, vel;
    M3D rot;
    if (dt > hf_max_dt)
    {
        RCLCPP_WARN_THROTTLE(logger, steady_clock, 1000,
            "[hf_odom] IMU stream gap of %.2fs (> hf_max_dt=%.2fs): holding state", dt, hf_max_dt);
        pos = a.pos;
        vel = a.vel;
        rot = a.rot;
    }
    else
    {
        // Specific force rotated by the midpoint attitude (step-start attitude misdirects gravity
        // compensation during fast rotation).
        const M3D rot_mid = a.rot * Exp(omega, 0.5 * dt);
        const V3D acc_C = rot_mid * acc + a.grav;
        pos = a.pos + a.vel * dt + 0.5 * acc_C * dt * dt;
        vel = a.vel + acc_C * dt;
        rot = a.rot * Exp(omega, dt);
    }

    {   // chain: next sample propagates from here, unless a scan refreshed the anchor meanwhile
        lock_guard<mutex> lk(mtx_hf_anchor);
        if (hf_anchor.timestamp == a.timestamp)
        {
            hf_anchor.pos = pos;
            hf_anchor.vel = vel;
            hf_anchor.rot = rot;
            hf_anchor.timestamp = t;
        }
    }

    // Same FCU + map transform chain as /Odometry, fed from the anchor.
    V3D p_C_F, v_C_F, w_C_F;
    M3D R_C_F;
    fcu_pose_twist_from_state(pos, rot, vel, omega, p_C_F, R_C_F, v_C_F, w_C_F);
    const V3D pos_out = a.R_C_M0_a.transpose() * (p_C_F - a.p_C_M0_a);
    Eigen::Quaterniond q_out(M3D(a.R_C_M0_a.transpose() * R_C_F));
    q_out.normalize();
    const V3D vel_out = R_C_F.transpose() * v_C_F, ang_out = R_C_F.transpose() * w_C_F;

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = msg->header.stamp;
    odom.header.frame_id = fcu_world_frame_id;
    odom.child_frame_id = fcu_body_frame_id;
    odom.pose.pose.position.x = pos_out(0);
    odom.pose.pose.position.y = pos_out(1);
    odom.pose.pose.position.z = pos_out(2);
    odom.pose.pose.orientation.x = q_out.x();
    odom.pose.pose.orientation.y = q_out.y();
    odom.pose.pose.orientation.z = q_out.z();
    odom.pose.pose.orientation.w = q_out.w();
    odom.twist.twist.linear.x = vel_out(0);
    odom.twist.twist.linear.y = vel_out(1);
    odom.twist.twist.linear.z = vel_out(2);
    odom.twist.twist.angular.x = ang_out(0);
    odom.twist.twist.angular.y = ang_out(1);
    odom.twist.twist.angular.z = ang_out(2);
    if (fixed_odom_cov_en)
    {
        for (int i = 0; i < 6; ++i)
        {
            odom.pose.covariance[i * 6 + i]  = fixed_pose_cov_diag[i];
            odom.twist.covariance[i * 6 + i] = fixed_twist_cov_diag[i];
        }
    }
    pubOdomHf->publish(odom);
}
/*** end AEROMAZE_HF_PORT block ***/

void imu_cbk(const sensor_msgs::msg::Imu::UniquePtr msg_in)
'''

patch(lm_path, [
    ('void imu_cbk(const sensor_msgs::msg::Imu::UniquePtr msg_in)\n', HF_BLOCK, 1),
    ('''    imu_buffer.push_back(msg);
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}
''', '''    imu_buffer.push_back(msg);
    mtx_buffer.unlock();
    sig_buffer.notify_all();
    if (hf_odom_en) publish_hf_odometry(msg);   // AEROMAZE_HF_PORT
}
''', 1),
    ('''            if (vision_pose_en) publish_vision_pose(pubVisionPose_);
''', '''            if (vision_pose_en) publish_vision_pose(pubVisionPose_);
            if (hf_odom_en) refresh_hf_anchor();   // AEROMAZE_HF_PORT
''', 1),
    ('''        this->declare_parameter<bool>("publish.vision_pose_en", true);
''', '''        this->declare_parameter<bool>("publish.vision_pose_en", true);
        this->declare_parameter<bool>("publish.hf_odom_en", false);     // AEROMAZE_HF_PORT
        this->declare_parameter<double>("publish.hf_max_dt", 0.5);
        this->declare_parameter<double>("publish.hf_max_dr_s", 1.0);
''', 1),
    ('''        this->get_parameter("publish.vision_pose_en", vision_pose_en);
''', '''        this->get_parameter("publish.vision_pose_en", vision_pose_en);
        this->get_parameter("publish.hf_odom_en", hf_odom_en);           // AEROMAZE_HF_PORT
        this->get_parameter("publish.hf_max_dt", hf_max_dt);
        this->get_parameter("publish.hf_max_dr_s", hf_max_dr_s);
        if (hf_odom_en && !(hf_max_dr_s > hf_max_dt && hf_max_dt > 0.0))
            throw std::runtime_error("publish.hf_max_dr_s must be > publish.hf_max_dt > 0");
        RCLCPP_INFO(this->get_logger(), "/Odometry_hf: %s (hf_max_dt %.2fs, hf_max_dr_s %.2fs)",
                    hf_odom_en ? "on" : "off", hf_max_dt, hf_max_dr_s);
''', 1),
    ('''        if (vision_pose_en)
            pubVisionPose_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/mavros/vision_pose/pose", 20);
''', '''        if (vision_pose_en)
            pubVisionPose_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/mavros/vision_pose/pose", 20);
        if (hf_odom_en)
            pubOdomHf = this->create_publisher<nav_msgs::msg::Odometry>("/Odometry_hf", 100);
''', 1),
], 'AEROMAZE_HF_PORT')
