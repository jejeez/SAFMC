// This is an advanced implementation of the algorithm described in the
// following paper:
//   J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time.
//     Robotics: Science and Systems Conference (RSS). Berkeley, CA, July 2014.

// Modifier: Livox               dev@livoxtech.com

// Copyright 2013, Ji Zhang, Carnegie Mellon University
// Further contributions copyright (c) 2016, Southwest Research Institute
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from this
//    software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
#include <omp.h>
#include <mutex>
#include <chrono>
#include <math.h>
#include <thread>
#include <fstream>
#include <limits>
#include <algorithm>
#include <csignal>
#include <unistd.h>
#include <Python.h>
#include <so3_math.h>
#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <atomic>
#include <Eigen/Core>
#include "IMU_Processing.hpp"
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <visualization_msgs/Marker.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/common/transforms.h>
// small_gicp (vendored, header-only core API in third_party/small_gicp): replaces
// pcl::IterativeClosestPoint / pcl::GeneralizedIterativeClosestPoint for the
// prior-map coarse/fine registration. The PCL-compat wrapper of small_gicp needs
// PCL >= 1.11 (Noetic ships 1.10), so the Eigen-based core API is used instead.
#include <small_gicp/points/point_cloud.hpp>
#include <small_gicp/ann/kdtree_omp.hpp>
#include <small_gicp/util/normal_estimation_omp.hpp>
#include <small_gicp/factors/gicp_factor.hpp>
#include <small_gicp/registration/reduction_omp.hpp>
#include <small_gicp/registration/registration.hpp>
#ifdef USE_KISS_MATCHER
#include <kiss_matcher/KISSMatcher.hpp>
#endif
#include <sensor_msgs/PointCloud2.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>
#include <geometry_msgs/Vector3.h>
#include <livox_ros_driver/CustomMsg.h>
#include "preprocess.h"
#include <ikd-Tree/ikd_Tree.h>
#include "bbs_2d.h"
#include "still_relevel.h"
#include "reloc_log.h"
#include <unordered_map>

// INIT_TIME will be set from configuration file (default 0.1s = ~1 frame)
double INIT_TIME           = 0.1;
#define LASER_POINT_COV     (0.001)
#define MAXN                (720000)
#define PUBFRAME_PERIOD     (20)

/*** Time Log Variables ***/
double kdtree_incremental_time = 0.0, kdtree_search_time = 0.0, kdtree_delete_time = 0.0;
double T1[MAXN], s_plot[MAXN], s_plot2[MAXN], s_plot3[MAXN], s_plot4[MAXN], s_plot5[MAXN], s_plot6[MAXN], s_plot7[MAXN], s_plot8[MAXN], s_plot9[MAXN], s_plot10[MAXN], s_plot11[MAXN];
double match_time = 0, solve_time = 0, solve_const_H_time = 0;
int    kdtree_size_st = 0, kdtree_size_end = 0, add_point_size = 0, kdtree_delete_counter = 0;
bool   runtime_pos_log = false, pcd_save_en = false, time_sync_en = false, extrinsic_est_en = true, path_en = true;
bool   fixed_odom_covariance_en = false;
bool   use_prior_map = false, prior_map_loaded = false, prior_map_aligned = false, prior_map_build_done = false;
bool   prior_map_pub_once_done = false, prior_map_ready_for_publish = false;
int    prior_icp_max_iterations = 60, prior_icp_min_points = 2000;
double prior_icp_max_corr_dist = 3.0, prior_icp_fitness_thresh = 0.8, prior_map_voxel_leaf = 0.5;
int    prior_icp_fine_max_iterations = 60;
double prior_icp_fine_max_corr_dist = 0.8, prior_map_voxel_leaf_fine = 0.2;
int    prior_icp_fail_count = 0;
bool   prior_multi_seed_enable = true;
vector<double> prior_initial_guess_xy(2, 0.0);
double prior_seed_xy_range = 2.0, prior_seed_xy_step = 1.0;
double prior_seed_yaw_range_deg = 20.0, prior_seed_yaw_step_deg = 10.0;
int    prior_seed_top_k = 5;
// --- Global relocalization via 2D Branch-and-Bound (Cartographer-style) ---
// When enabled, the local seed grid above is replaced by a global (x,y,yaw)
// search of the frozen scan against a 2D likelihood grid of the prior map,
// so the drone can start anywhere in a pre-scanned room (not just near origin).
bool   prior_use_bbs = false;
double bbs_resolution = 0.10;        // 2D grid cell size (m)
int    bbs_coarse_cells = 5;         // stage-A coarse cell = this many fine cells
double bbs_stage_a_yaw_step_deg = 2.5; // stage-A yaw step (deg)
int    bbs_stage_a_points = 220;     // stage-A query decimation target
int    bbs_top_m = 20000;            // stage-A survivors fully refined in stage B
double bbs_blur_sigma = 1.5;         // likelihood falloff sigma in cells
double bbs_z_min = 0.3, bbs_z_max = 2.5;  // gravity-frame z band (m, relative to sensor origin)
double bbs_min_score = 0.55;         // accept threshold on normalized score [0,1]
double bbs_score_margin = 0.10;      // if best does NOT beat 2nd by this, treat as 2D-ambiguous
                                     // and defer disambiguation to the 3D ICP (informational gate)
double bbs_nms_radius = 1.0;         // min separation (m) between distinct modes / 3D candidates
int    bbs_top_k = 3;                // distinct BBS modes fed to the 3D ICP to disambiguate
double bbs_yaw_nms_deg = 30.0;       // headings within this are "the same" for distinctness (deg)
double bbs_3d_ambig_ratio = 1.5;     // 3D safety: a distinct rival pose must be >this x worse in
                                     // ICP fitness than the best, else reject as truly ambiguous
double bbs_3d_ambig_abs_margin = 0.05; // ...and at least this much worse in absolute fitness (m^2),
                                     // so the ratio test still bites when the best fitness is ~0
int    bbs_refresh_after_fails = 3;  // re-freeze a fresh scan window after this many failed/ambiguous
                                     // BBS attempts (lets a moving/rotating drone gather new geometry)
int    bbs_crop_min_pts_m2 = 3;      // stray-point crop: keep only the bbox of 1m cells with at least
                                     // this many z-band map points (0 = no crop). Stray points through
                                     // windows/glass otherwise inflate the search grid several-fold.
int    bbs_max_query_points = 1200;  // cap on projected query points fed to B&B (cost is linear in this)
bbs2d::Matcher2D bbs_matcher;
bool   bbs_ready = false;
// --- KISS-Matcher 6-DoF global registration fallback (coarse relocalization) ---
// The 2D BBS above stays the primary coarse localizer. KISS-Matcher only runs when
// BBS cannot lock (no mode above min_score, or a previous full attempt failed):
// it does correspondence-based full-6DoF scan-to-map registration, so it survives
// the cases that break the 2D projection (takeoff floor differs from the map's
// z-band, sloped attitude, heavy z-structure). Compiled only when the kiss_matcher
// package is installed (see CMakeLists.txt); params are read regardless.
// A relocalization attempt costs far more wall time than the lidar frame that
// triggered it (a KM fallback alone runs ~1.2 s on the 3-core cpuset), so calling
// it once per frame makes the node consume lidar slower than real time and the
// buffer backs up: the operator is told to "move the drone" while the scans being
// crunched are already minutes stale. Throttling on WALL time -- not message time,
// which is exactly what is backing up -- lets the skipped iterations drain the
// buffer, so each attempt sees recent geometry.
double prior_align_max_hz = 2.0;     // prior_map/align_max_hz: <= 0 disables the throttle
constexpr double kAlignMaxDeferS = 5.0;  // longest an attempt waits for queued scans to drain
// Still re-level while relocalization is pending (see relevel_if_still()).
bool   still_relevel_enable = true;  // prior_map/still_relevel_enable
double still_window_s = 0.5;         // prior_map/still_window_s: how long the IMU must look still (s)
double still_gyr_thresh = 0.05;      // prior_map/still_gyr_thresh: max |gyro - bg| in that window (rad/s)
double still_acc_std_thresh = 0.1;   // prior_map/still_acc_std_thresh: max specific-force std (m/s^2)
double still_restart_tilt_deg = 0.5; // prior_map/still_restart_tilt_deg + still_restart_vel: a re-level
double still_restart_vel = 0.05;     // correcting more than either means the scan window was built on
                                     // a drifted state, so the window is dropped and restarted
double still_warn_after_s = 3.0;     // prior_map/still_warn_after_s: warn when not still this long (s)
// Relocalization event log (Log/reloc_<date>_<time>.jsonl, see reloc_log.h): one
// record per attempt, window and big re-level, 1 Hz while pending, and tracking
// quality after the lock -- enough to tell offline why a relocalization was slow,
// failed, or locked in the wrong place.
bool     reloc_log_enable = true;    // prior_map/reloc_log_enable
RelocLog reloc_log;
// One alignment attempt, filled in as try_align_prior_map_and_build_tree() runs and
// written out as a single "attempt" record when it returns.
struct RelocAttempt
{
    string result = "none";          // ok | sparse | no_seeds | coarse_failed | fine_failed
                                     // | fitness_high | ambiguous | tree_failed
    int src_coarse = 0, src_fine = 0;
    string seeds_from = "local";     // bbs | local
    int n_seeds = 0;
    RelocFields bbs, km, veto;       // empty when that stage did not run
    string coarse = "[]", fine = "[]";  // best few candidates of each stage
};
RelocAttempt reloc_att;
struct RelocTotals
{
    int attempts = 0, windows = 0, relevels = 0;
    double t_imu_ready = -1.0, t_lock = -1.0;
} reloc_tot;
struct RelocPendingStats             // accumulated between two 1 Hz "pending" records
{
    int frames = 0, still_frames = 0;
    double max_tilt_deg = 0.0, max_removed_vel = 0.0, t_last = -1.0;
} reloc_pend;
bool   prior_use_km_fallback = true; // prior_map/km_fallback_enable
double km_voxel_size = 0.3;          // prior_map/km_voxel: KISS-Matcher voxel (m); all its
                                     // internal thresholds scale with this
int    km_min_inliers = 5;           // prior_map/km_min_inliers: reject the KM pose below this
                                     // many final inliers (upstream suggests 5; larger = stricter)
bool   km_use_quatro = true;         // prior_map/km_use_quatro: both the frozen scan (M) and the
                                     // prior map (P) are gravity-aligned, so the M->P rotation is
                                     // yaw-dominant -> Quatro mode is faster and degeneracy-robust.
                                     // Set false if the map was NOT built gravity-aligned.
#ifdef USE_KISS_MATCHER
bool            km_attempted_this_window = false;  // KM runs at most once per frozen window:
bool            km_seed_valid = false;             // the frozen cloud never changes between
Eigen::Matrix4f km_seed_T = Eigen::Matrix4f::Identity();  // retries, so the result would be identical
#endif

// small_gicp shared setup. MP_PROC_NUM comes from CMakeLists (1 when MP disabled);
// registration is sequential over seeds with small_gicp parallel inside, which also
// builds the source/target KdTrees + covariances once instead of once per seed.
static const int SG_NUM_THREADS = MP_PROC_NUM;
static const int SG_COV_NEIGHBORS = 20;  // = pcl::GICP correspondence-randomness default
using SgCloud = small_gicp::PointCloud;
using SgTree  = small_gicp::KdTree<small_gicp::PointCloud>;
SgCloud::Ptr sg_map_coarse, sg_map_fine;             // prior-map targets, built once at map load
std::shared_ptr<SgTree> sg_map_coarse_tree, sg_map_fine_tree;

/*** Initialization frame buffer ***/
PointCloudXYZI::Ptr init_feats_buffer(new PointCloudXYZI());  // Buffer for collecting frames during init phase
PointCloudXYZI::Ptr init_feats_buffer_local(new PointCloudXYZI()); // Buffer in local FCU-gravity frame for prior-map ICP
bool ikdtree_built = false;  // Flag to track if ikdtree has been built
/**************************/

float res_last[100000] = {0.0};
float DET_RANGE = 300.0f;
const float MOV_THRESHOLD = 1.5f;
double time_diff_lidar_to_imu = 0.0;

mutex mtx_buffer;
condition_variable sig_buffer;

string root_dir = ROOT_DIR;
string map_file_path, lid_topic, imu_topic;

double res_mean_last = 0.05, total_residual = 0.0;
double last_timestamp_lidar = 0, last_timestamp_imu = -1.0;
double gyr_cov = 0.1, acc_cov = 0.1, b_gyr_cov = 0.0001, b_acc_cov = 0.0001;
double filter_size_corner_min = 0, filter_size_surf_min = 0, filter_size_map_min = 0, fov_deg = 0;
double cube_len = 0, HALF_FOV_COS = 0, FOV_DEG = 0, total_distance = 0, lidar_end_time = 0, first_lidar_time = 0.0;
int    effct_feat_num = 0, time_log_counter = 0, scan_count = 0;
std::atomic<int> publish_count(0);   // ++ on the IMU thread, read/-= on the lidar loop
int    iterCount = 0, feats_down_size = 0, NUM_MAX_ITERATIONS = 0, laserCloudValidNum = 0, pcd_save_interval = -1, pcd_index = 0;
bool   point_selected_surf[100000] = {0};
bool   lidar_pushed, flg_first_scan = true, flg_exit = false, flg_EKF_inited;
bool   scan_pub_en = false, dense_pub_en = false, scan_body_pub_en = false;
int lidar_type;

vector<vector<int>>  pointSearchInd_surf; 
vector<BoxPointType> cub_needrm;
vector<PointVector>  Nearest_Points; 
vector<double>       extrinT(3, 0.0);
vector<double>       extrinR(9, 0.0);
vector<double>       fixed_pose_covariance_diag(6, 0.0);
vector<double>       fixed_twist_covariance_diag(6, 0.0);
vector<double>       extrinT_fcu(3, 0.0);  // Translation from LiDAR IMU to FCU
vector<double>       extrinR_fcu(9, 0.0);  // Rotation from LiDAR IMU to FCU
bool                 transform_to_fcu = false;  // Flag to enable FCU frame transformation
V3D                  FCU_T_wrt_LidarIMU(Zero3d);
M3D                  FCU_R_wrt_LidarIMU(Eye3d);

// Always publish odometry/point clouds in an FCU gravity-aligned world frame.
// Internal mapping still runs in camera_init for scan matching.
bool                 map_world_initialized = false;
string               fcu_world_frame_id = "map";
V3D                  p_C_M0(Zero3d);
M3D                  R_C_M0(Eye3d);
M3D                  R_P_M(Eye3d);   // local FCU-gravity frame (M) -> prior-map frame (P)
V3D                  p_P_M(Zero3d);  // local FCU-gravity frame (M) -> prior-map frame (P)

/*** High-frequency IMU-propagated odometry (fr-lio style forward propagation) ***
 * The 100 Hz lidar loop snapshots its EKF-corrected state + the FCU world-frame
 * transform context into hf_anchor after every scan update. imu_cbk (running on
 * a dedicated callback queue / spinner thread) forward-propagates the anchor
 * with each bias-corrected IMU sample and publishes /Odometry_hf at IMU rate
 * (200 Hz on the MID360 built-in IMU). The propagated state never feeds back
 * into the ESEKF. All anchor fields are copied atomically under mtx_hf_anchor
 * so a relocalization jump (R_P_M/p_P_M update) can never be observed half-applied. */
struct HfOdomAnchor
{
    // EKF-corrected LiDAR-IMU state in cam_init (C), stamped at lidar_end_time
    V3D pos = V3D::Zero();
    M3D rot = M3D::Identity();   // R_C_L
    V3D vel = V3D::Zero();
    V3D bg  = V3D::Zero();
    V3D ba  = V3D::Zero();
    V3D grav = V3D::Zero();      // gravity in C (matches the scaled-accel model)
    double acc_scale = 1.0;      // raw accel -> m/s^2 (same scale ImuProcess applies)
    // FCU world-frame transform context (written by the lidar loop on init/relocalization)
    M3D R_C_M0_a = M3D::Identity();
    V3D p_C_M0_a = V3D::Zero();
    bool aligned = false;        // prior_map_aligned snapshot
    M3D R_P_M_a = M3D::Identity();
    V3D p_P_M_a = V3D::Zero();
    double timestamp = -1.0;     // time this state is valid at (shifted-IMU timebase, see
                                 // imu_cbk): lidar_end_time right after a scan refresh,
                                 // then advanced per sample by the chained IMU propagation
    double last_scan_time = -1.0; // last REAL lidar EKF update; NOT advanced by the
                                  // dead-reckon re-anchor, so it measures total DR age
    bool valid = false;          // true once the FCU gravity world frame exists
};
HfOdomAnchor   hf_anchor;
mutex          mtx_hf_anchor;
bool           hf_odom_en = false;   // publish/hf_odom_en
double         hf_max_dt  = 0.5;     // publish/hf_max_dt: max single propagation step (s);
                                     // a larger gap between IMU samples holds the state
double         hf_max_dr_s = 1.0;    // publish/hf_max_dr_s: max total dead-reckoning time (s)
                                     // after the last real scan update; beyond this
                                     // /Odometry_hf stops so downstream odom timeouts
                                     // (px4ctrl failsafe) can fire instead of following
                                     // an unboundedly drifting IMU-only pose
ros::Publisher pubOdomHf;            // /Odometry_hf, advertised in main() when enabled
void publish_hf_odometry(const sensor_msgs::Imu::ConstPtr &msg);  // defined after the transform chain


deque<double>                     time_buffer;
deque<PointCloudXYZI::Ptr>        lidar_buffer;
deque<sensor_msgs::Imu::ConstPtr> imu_buffer;

PointCloudXYZI::Ptr featsFromMap(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_body(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_world(new PointCloudXYZI());
PointCloudXYZI::Ptr normvec(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr laserCloudOri(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr corr_normvect(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr _featsArray;
PointCloudXYZI::Ptr prior_map_cloud(new PointCloudXYZI());
PointCloudXYZI::Ptr prior_map_cloud_coarse(new PointCloudXYZI());
PointCloudXYZI::Ptr prior_map_cloud_fine(new PointCloudXYZI());
PointCloudXYZI::Ptr prior_icp_source_cloud(new PointCloudXYZI());
bool                prior_icp_source_frozen = false;
double              prior_icp_window_start = -1.0;  // start time of the (re)accumulation window

pcl::VoxelGrid<PointType> downSizeFilterSurf;
pcl::VoxelGrid<PointType> downSizeFilterMap;

KD_TREE<PointType> ikdtree;

V3F XAxisPoint_body(LIDAR_SP_LEN, 0.0, 0.0);
V3F XAxisPoint_world(LIDAR_SP_LEN, 0.0, 0.0);
V3D euler_cur;
V3D position_last(Zero3d);
V3D Lidar_T_wrt_IMU(Zero3d);
M3D Lidar_R_wrt_IMU(Eye3d);

/*** EKF inputs and output ***/
MeasureGroup Measures;
esekfom::esekf<state_ikfom, 12, input_ikfom> kf;
state_ikfom state_point;
vect3 pos_lid;

nav_msgs::Path path;
nav_msgs::Odometry odomAftMapped;
geometry_msgs::Quaternion geoQuat;
geometry_msgs::PoseStamped msg_body_pose;

shared_ptr<Preprocess> p_pre(new Preprocess());
shared_ptr<ImuProcess> p_imu(new ImuProcess());

void SigHandle(int sig)
{
    flg_exit = true;
    ROS_WARN("catch sig %d", sig);
    sig_buffer.notify_all();
}

inline void dump_lio_state_to_log(FILE *fp)  
{
    V3D rot_ang(Log(state_point.rot.toRotationMatrix()));
    fprintf(fp, "%lf ", Measures.lidar_beg_time - first_lidar_time);
    fprintf(fp, "%lf %lf %lf ", rot_ang(0), rot_ang(1), rot_ang(2));                   // Angle
    fprintf(fp, "%lf %lf %lf ", state_point.pos(0), state_point.pos(1), state_point.pos(2)); // Pos  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // omega  
    fprintf(fp, "%lf %lf %lf ", state_point.vel(0), state_point.vel(1), state_point.vel(2)); // Vel  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // Acc  
    fprintf(fp, "%lf %lf %lf ", state_point.bg(0), state_point.bg(1), state_point.bg(2));    // Bias_g  
    fprintf(fp, "%lf %lf %lf ", state_point.ba(0), state_point.ba(1), state_point.ba(2));    // Bias_a  
    fprintf(fp, "%lf %lf %lf ", state_point.grav[0], state_point.grav[1], state_point.grav[2]); // Bias_a  
    fprintf(fp, "\r\n");  
    fflush(fp);
}

void pointBodyToWorld_ikfom(PointType const * const pi, PointType * const po, state_ikfom &s)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}


void pointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

template<typename T>
void pointBodyToWorld(const Matrix<T, 3, 1> &pi, Matrix<T, 3, 1> &po)
{
    V3D p_body(pi[0], pi[1], pi[2]);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po[0] = p_global(0);
    po[1] = p_global(1);
    po[2] = p_global(2);
}

void RGBpointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);
    
    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

void RGBpointBodyLidarToIMU(PointType const * const pi, PointType * const po)
{
    V3D p_body_lidar(pi->x, pi->y, pi->z);
    V3D p_body_imu(state_point.offset_R_L_I*p_body_lidar + state_point.offset_T_L_I);

    po->x = p_body_imu(0);
    po->y = p_body_imu(1);
    po->z = p_body_imu(2);
    po->intensity = pi->intensity;
}

void RGBpointBodyLidarToFCU(PointType const * const pi, PointType * const po)
{
    // Transform: LiDAR -> LiDAR IMU -> FCU IMU
    V3D p_body_lidar(pi->x, pi->y, pi->z);
    V3D p_body_imu(state_point.offset_R_L_I*p_body_lidar + state_point.offset_T_L_I);
    V3D p_fcu_imu(FCU_R_wrt_LidarIMU * p_body_imu + FCU_T_wrt_LidarIMU);

    po->x = p_fcu_imu(0);
    po->y = p_fcu_imu(1);
    po->z = p_fcu_imu(2);
    po->intensity = pi->intensity;
}

// IMU-dependent helper functions (placed after dependent globals are declared)
inline bool has_latest_imu()
{
    // imu_buffer is mutated on the IMU spinner thread (push_back, loop-back clear)
    // under mtx_buffer; this runs on the main loop's publish path, so the read must
    // hold the same lock. Measures is main-thread-only and needs none. No caller
    // holds mtx_buffer (sync_packages never calls this), so no self-deadlock.
    bool imu_pending;
    {
        lock_guard<mutex> lock(mtx_buffer);
        imu_pending = !imu_buffer.empty();
    }
    return imu_pending && (Measures.imu.size() > 0) && (Measures.imu.back() != nullptr);
}

inline void maybe_init_fcu_gravity_map(const V3D &p_C_F, const M3D &R_C_F)
{
    if (map_world_initialized) {
        return;
    }

    V3D grav_C = state_point.grav;
    if (grav_C.norm() < 1e-6) {
        return;
    }

    const V3D g_C_unit = grav_C.normalized();
    V3D g_F = R_C_F.transpose() * g_C_unit;
    if (g_F.norm() < 1e-6) {
        return;
    }

    V3D z_M_F = -g_F.normalized();
    V3D x_F(1.0, 0.0, 0.0);
    V3D x_proj = x_F - z_M_F * (x_F.dot(z_M_F));
    if (x_proj.norm() < 1e-6) {
        V3D y_F(0.0, 1.0, 0.0);
        x_proj = y_F - z_M_F * (y_F.dot(z_M_F));
    }
    V3D x_M_F = x_proj.normalized();
    V3D y_M_F = z_M_F.cross(x_M_F).normalized();
    x_M_F = y_M_F.cross(z_M_F).normalized();

    M3D R_F_M;
    R_F_M.col(0) = x_M_F;
    R_F_M.col(1) = y_M_F;
    R_F_M.col(2) = z_M_F;

    R_C_M0 = R_C_F * R_F_M;
    p_C_M0 = p_C_F;
    map_world_initialized = true;
    
    ROS_INFO("Map coordinate system initialized: origin at p_C_M0 = [%.3f, %.3f, %.3f]", 
             p_C_M0(0), p_C_M0(1), p_C_M0(2));
}

inline V3D transform_cam_to_local_map(const V3D &p_C)
{
    if (!map_world_initialized) {
        return p_C;
    }
    return R_C_M0.transpose() * (p_C - p_C_M0);
}

inline V3D transform_local_map_to_output_map(const V3D &p_M)
{
    if (!prior_map_aligned) {
        return p_M;
    }
    return R_P_M * p_M + p_P_M;
}

inline V3D transform_cam_to_map(const V3D &p_C)
{
    return transform_local_map_to_output_map(transform_cam_to_local_map(p_C));
}

inline string resolve_prior_map_path(const string &pcd_path)
{
    if (pcd_path.empty()) {
        return pcd_path;
    }
    if (pcd_path[0] == '/') {
        return pcd_path;
    }
    if (pcd_path.size() >= 2 && pcd_path[0] == '.' && pcd_path[1] == '/') {
        return string(ROOT_DIR) + pcd_path.substr(2);
    }
    return string(ROOT_DIR) + pcd_path;
}

// Body-side extrinsic (LiDAR-IMU L -> FCU F): PURE function of its inputs.
// Shared by the 100 Hz lidar path (via the wrapper below) and the 200 Hz
// IMU-propagated path — keep it free of global state reads (FCU_T/R_wrt_LidarIMU
// are set once at param load, before any thread starts, so they are safe here).
inline void fcu_pose_twist_from_state(const V3D &pos_L_C, const M3D &R_C_L, const V3D &vel_L_C,
                                      const V3D &omega_L_unbiased,
                                      V3D &p_C_F, M3D &R_C_F, V3D &v_C_F, V3D &w_C_F)
{
    // FCU_T_wrt_LidarIMU is the LiDAR-IMU origin expressed in the FCU frame (p_F_L),
    // matching RGBpointBodyLidarToFCU's p_F = R_F_L * p_L + p_F_L. The lever arm from
    // LiDAR-IMU origin to FCU origin expressed in L is therefore -R_F_L^T * p_F_L.
    const V3D t_LF_L = -FCU_R_wrt_LidarIMU.transpose() * FCU_T_wrt_LidarIMU;
    const V3D r_C_LF = R_C_L * t_LF_L;  // lever arm expressed in cam_init/world (C)

    // Position of FCU origin in cam_init/world (C)
    p_C_F = pos_L_C + r_C_LF;

    // Interpret FCU_R_wrt_LidarIMU as rotation from LiDAR-IMU frame (L) to FCU frame (F): R_F_L.
    // Then orientation of FCU in cam_init/world is: R_C_F = R_C_L * R_L_F = R_C_L * R_F_L^T.
    R_C_F = R_C_L * FCU_R_wrt_LidarIMU.transpose();

    // Express angular velocity in cam_init/world (C)
    w_C_F = R_C_L * omega_L_unbiased;

    // Linear velocity of FCU origin in cam_init/world (C): v_F = v_L + ω × r
    v_C_F = vel_L_C + w_C_F.cross(r_C_LF);
}

// World-side transform: cam_init (C) -> gravity-aligned local map (M0) -> optional
// prior map (P). PURE function; both odometry paths call it (the lidar path with
// the live globals, the IMU path with its anchor snapshot). With the default
// context (R0=I, p0=0, aligned=false) it is the identity, matching the old
// "map not yet initialized" pass-through behavior.
inline void fcu_world_from_cam(const V3D &p_C_F, const M3D &R_C_F,
                               const M3D &R_C_M0_, const V3D &p_C_M0_,
                               bool aligned_, const M3D &R_P_M_, const V3D &p_P_M_,
                               V3D &pos_out, M3D &R_out)
{
    // T_M0_F = T_C_M0^{-1} * T_C_F
    pos_out = R_C_M0_.transpose() * (p_C_F - p_C_M0_);
    R_out   = R_C_M0_.transpose() * R_C_F;
    // If prior-map alignment is enabled, output pose is in prior-map frame P:
    // T_P_F = T_P_M0 * T_M0_F
    if (aligned_)
    {
        pos_out = R_P_M_ * pos_out + p_P_M_;
        R_out   = R_P_M_ * R_out;
    }
}

// Twist expressed in the FCU/body frame (child frame). PURE.
inline void fcu_body_twist(const M3D &R_C_F, const V3D &v_C_F, const V3D &w_C_F,
                           V3D &vel_out, V3D &ang_vel_out)
{
    vel_out     = R_C_F.transpose() * v_C_F;
    ang_vel_out = R_C_F.transpose() * w_C_F;
}

// Wrapper for the 100 Hz lidar path: reads the freshly-updated EKF state and the
// last IMU sample of the scan, then delegates to the pure core above.
inline void compute_fcu_pose_twist_in_cam_init(V3D &p_C_F, M3D &R_C_F, V3D &v_C_F, V3D &w_C_F)
{
    // Angular velocity: IMU gyro is expressed in LiDAR-IMU frame (L). Remove estimated bias.
    V3D omega_L(Zero3d);
    if (has_latest_imu())
    {
        omega_L << Measures.imu.back()->angular_velocity.x,
                   Measures.imu.back()->angular_velocity.y,
                   Measures.imu.back()->angular_velocity.z;
        omega_L(0) -= state_point.bg[0];
        omega_L(1) -= state_point.bg[1];
        omega_L(2) -= state_point.bg[2];
    }

    fcu_pose_twist_from_state(state_point.pos, state_point.rot.toRotationMatrix(),
                              state_point.vel, omega_L,
                              p_C_F, R_C_F, v_C_F, w_C_F);
}

// Project a gravity-aligned cloud to the 2D (x,y) plane, keeping only points
// whose z lies in [z_min, z_max] (drops floor/ceiling, keeps wall structure).
// Optionally stride-decimates to at most max_pts points.
inline void project_zband_xy(const PointCloudXYZI::Ptr &cloud,
                             double z_min, double z_max, int max_pts,
                             vector<Eigen::Vector2f> &out)
{
    out.clear();
    if (!cloud || cloud->empty()) return;
    out.reserve(cloud->size());
    for (const auto &pt : cloud->points)
    {
        if (pt.z >= z_min && pt.z <= z_max)
            out.emplace_back(pt.x, pt.y);
    }
    if (max_pts > 0 && (int)out.size() > max_pts)
    {
        const int stride = (int)out.size() / max_pts + 1;
        vector<Eigen::Vector2f> dec;
        dec.reserve(out.size() / stride + 1);
        for (size_t i = 0; i < out.size(); i += stride) dec.push_back(out[i]);
        out.swap(dec);
    }
}

inline bbs2d::Params make_bbs_params()
{
    bbs2d::Params bp;
    bp.resolution = static_cast<float>(bbs_resolution);
    bp.coarse_cells = bbs_coarse_cells;
    bp.stage_a_yaw_step_deg = static_cast<float>(bbs_stage_a_yaw_step_deg);
    bp.stage_a_points = bbs_stage_a_points;
    bp.top_m      = bbs_top_m;
    bp.blur_sigma = static_cast<float>(bbs_blur_sigma);
    bp.min_score  = static_cast<float>(bbs_min_score);
    bp.nms_radius = static_cast<float>(bbs_nms_radius);
    bp.yaw_nms    = static_cast<float>(bbs_yaw_nms_deg * M_PI / 180.0);
    bp.yaw_min    = -static_cast<float>(M_PI);
    bp.yaw_max    =  static_cast<float>(M_PI);
    return bp;
}

// ---- small_gicp helpers for the prior-map coarse/fine registration ----

inline SgCloud::Ptr to_sg_cloud(const PointCloudXYZI::Ptr &in)
{
    auto out = std::make_shared<SgCloud>();
    out->resize(in->size());
    for (size_t i = 0; i < in->size(); ++i)
        out->point(i) = Eigen::Vector4d(in->points[i].x, in->points[i].y, in->points[i].z, 1.0);
    return out;
}

// Build the KdTree and estimate per-point GICP covariances (in place) for a cloud.
inline std::shared_ptr<SgTree> build_sg_tree_with_covs(const SgCloud::Ptr &cloud)
{
    auto tree = std::make_shared<SgTree>(cloud, small_gicp::KdTreeBuilderOMP(SG_NUM_THREADS));
    small_gicp::estimate_covariances_omp(*cloud, *tree, SG_COV_NEIGHBORS, SG_NUM_THREADS);
    return tree;
}

// Mean squared nearest-neighbor distance of the transformed source against the
// target — the same quantity pcl::Registration::getFitnessScore() reports, so the
// existing icp_fitness_thresh / ambiguity gates keep their calibrated meaning.
inline double sg_fitness_score(const SgCloud &source, const SgTree &target_tree, const Eigen::Isometry3d &T)
{
    if (source.size() == 0) return std::numeric_limits<double>::infinity();
    const Eigen::Matrix4d Tm = T.matrix();
    double sum = 0.0;
    for (size_t i = 0; i < source.size(); ++i)
    {
        const Eigen::Vector4d p = Tm * source.point(i);
        size_t idx; double sq_dist;
        if (target_tree.knn_search(p, 1, &idx, &sq_dist) > 0) sum += sq_dist;
    }
    return sum / static_cast<double>(source.size());
}

// One registration engine per stage; align() is re-entered per seed with a new
// initial guess while the preprocessed clouds/trees are reused.
inline small_gicp::RegistrationResult sg_gicp_align(
    const SgCloud &target, const SgCloud &source, const SgTree &target_tree,
    const Eigen::Matrix4f &guess, double max_corr_dist, int max_iterations, double translation_eps)
{
    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::ParallelReductionOMP> reg;
    reg.reduction.num_threads = SG_NUM_THREADS;
    reg.rejector.max_dist_sq = max_corr_dist * max_corr_dist;
    reg.criteria.translation_eps = translation_eps;
    reg.criteria.rotation_eps = 0.1 * M_PI / 180.0;
    reg.optimizer.max_iterations = max_iterations;
    Eigen::Isometry3d init_T = Eigen::Isometry3d::Identity();
    init_T.matrix() = guess.cast<double>();
    return reg.align(target, source, target_tree, init_T);
}

#ifdef USE_KISS_MATCHER
// 6-DoF global fallback: KISS-Matcher scan-to-map registration of the frozen
// window against the fine prior map. Cached per frozen window (the inputs cannot
// change until the window is re-accumulated). Returns true with T_P_M on success.
inline bool get_kiss_matcher_seed(const PointCloudXYZI::Ptr &source, Eigen::Matrix4f &T_out)
{
    if (km_attempted_this_window)
    {
        T_out = km_seed_T;
        reloc_att.km.boolean("cached", true).boolean("accepted", km_seed_valid);
        return km_seed_valid;
    }
    km_attempted_this_window = true;
    km_seed_valid = false;

    // KISSMatcherConfig throws below 5mm; a yaml typo must not kill the node.
    if (km_voxel_size < 5e-3)
    {
        ROS_WARN_ONCE("[KM] km_voxel=%.4f is below KISS-Matcher's 0.005 m minimum; fallback disabled. Fix prior_map/km_voxel.",
                      km_voxel_size);
        reloc_att.km.str("error", "km_voxel below 5 mm");
        return false;
    }

    std::vector<Eigen::Vector3f> src_vec, tgt_vec;
    src_vec.reserve(source->size());
    for (const auto &p : source->points) src_vec.emplace_back(p.x, p.y, p.z);
    tgt_vec.reserve(prior_map_cloud_fine->size());
    for (const auto &p : prior_map_cloud_fine->points) tgt_vec.emplace_back(p.x, p.y, p.z);

    try
    {
        kiss_matcher::KISSMatcherConfig config(static_cast<float>(km_voxel_size));
        config.use_quatro_ = km_use_quatro;
        kiss_matcher::KISSMatcher matcher(config);
        const auto t0 = std::chrono::steady_clock::now();
        const kiss_matcher::RegistrationSolution solution = matcher.estimate(src_vec, tgt_vec);
        const double dt_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

        const size_t num_final_inliers = matcher.getNumFinalInliers();
        if (!solution.valid || num_final_inliers < static_cast<size_t>(std::max(1, km_min_inliers)))
        {
            ROS_WARN("[KM] KISS-Matcher fallback rejected: valid=%d final_inliers=%zu (< %d) in %.0f ms.",
                     solution.valid ? 1 : 0, num_final_inliers, km_min_inliers, dt_ms);
            reloc_att.km.boolean("valid", solution.valid).integer("inliers", (long)num_final_inliers)
                        .num("ms", dt_ms).boolean("accepted", false);
            return false;
        }

        km_seed_T = Eigen::Matrix4f::Identity();
        km_seed_T.block<3,3>(0,0) = solution.rotation.cast<float>();
        km_seed_T.block<3,1>(0,3) = solution.translation.cast<float>();
        km_seed_valid = true;
        T_out = km_seed_T;
        ROS_INFO("[KM] KISS-Matcher fallback pose: x=%.2f y=%.2f z=%.2f yaw=%.0f deg, final_inliers=%zu, %.0f ms.",
                 km_seed_T(0,3), km_seed_T(1,3), km_seed_T(2,3),
                 std::atan2(km_seed_T(1,0), km_seed_T(0,0)) * 180.0 / M_PI, num_final_inliers, dt_ms);
        reloc_att.km.boolean("valid", true).integer("inliers", (long)num_final_inliers).num("ms", dt_ms)
                    .boolean("accepted", true).num("x", km_seed_T(0,3)).num("y", km_seed_T(1,3))
                    .num("z", km_seed_T(2,3))
                    .num("yaw_deg", std::atan2(km_seed_T(1,0), km_seed_T(0,0)) * 180.0 / M_PI);
        return true;
    }
    catch (const std::exception &e)
    {
        // A relocalization fallback must degrade, never terminate the LIO node.
        ROS_ERROR("[KM] KISS-Matcher threw: %s. Fallback disabled for this window.", e.what());
        reloc_att.km.str("error", e.what());
        return false;
    }
}
#endif

inline bool load_prior_map_from_pcd(const string &pcd_path)
{
    if (pcd_path.empty()) {
        ROS_WARN("prior_map enabled but map_file_path is empty.");
        return false;
    }

    const string resolved_pcd_path = resolve_prior_map_path(pcd_path);
    PointCloudXYZI::Ptr loaded(new PointCloudXYZI());
    if (pcl::io::loadPCDFile<PointType>(resolved_pcd_path, *loaded) < 0)
    {
        ROS_ERROR("Failed to load prior map PCD: %s", resolved_pcd_path.c_str());
        return false;
    }

    if (loaded->empty())
    {
        ROS_ERROR("Prior map PCD is empty: %s", resolved_pcd_path.c_str());
        return false;
    }

    const double coarse_leaf = (prior_map_voxel_leaf > 1e-3) ? prior_map_voxel_leaf : filter_size_map_min;
    const double fine_leaf = (prior_map_voxel_leaf_fine > 1e-3) ? prior_map_voxel_leaf_fine : coarse_leaf;

    pcl::VoxelGrid<PointType> coarse_filter;
    coarse_filter.setLeafSize(coarse_leaf, coarse_leaf, coarse_leaf);
    coarse_filter.setInputCloud(loaded);
    coarse_filter.filter(*prior_map_cloud_coarse);

    pcl::VoxelGrid<PointType> fine_filter;
    fine_filter.setLeafSize(fine_leaf, fine_leaf, fine_leaf);
    fine_filter.setInputCloud(loaded);
    fine_filter.filter(*prior_map_cloud_fine);

    // Keep published prior_map consistent with map used for final registration/build.
    *prior_map_cloud = *prior_map_cloud_fine;

    if (prior_map_cloud_coarse->empty() || prior_map_cloud_fine->empty())
    {
        ROS_ERROR("Prior map became empty after voxel filtering.");
        return false;
    }

    // Preprocess the small_gicp targets once (KdTree + GICP covariances): every
    // later registration attempt reuses them instead of rebuilding per seed.
    sg_map_coarse = to_sg_cloud(prior_map_cloud_coarse);
    sg_map_coarse_tree = build_sg_tree_with_covs(sg_map_coarse);
    sg_map_fine = to_sg_cloud(prior_map_cloud_fine);
    sg_map_fine_tree = build_sg_tree_with_covs(sg_map_fine);

    prior_map_loaded = true;
    ROS_INFO("Loaded prior map: raw=%zu, coarse=%zu (leaf=%.3f), fine=%zu (leaf=%.3f)",
             loaded->size(), prior_map_cloud_coarse->size(), coarse_leaf,
             prior_map_cloud_fine->size(), fine_leaf);

    // Build the 2D Branch-and-Bound likelihood grid for global relocalization.
    if (prior_use_bbs)
    {
        vector<Eigen::Vector2f> map_xy;
        project_zband_xy(prior_map_cloud_fine, bbs_z_min, bbs_z_max, 0, map_xy);

        // Stray points (through windows/glass, multipath) can inflate the map bbox
        // several-fold, blowing up the B&B search area. Crop to the bbox of 1m cells
        // that hold real structure (>= bbs_crop_min_pts_m2 z-band points), + margin.
        if (bbs_crop_min_pts_m2 > 0 && map_xy.size() >= 100)
        {
            const long long OFF = 500000;  // shift to keep cell keys non-negative
            std::unordered_map<long long, int> cell_cnt;
            for (const auto &q : map_xy)
            {
                const long long cx = static_cast<long long>(std::floor(q.x())) + OFF;
                const long long cy = static_cast<long long>(std::floor(q.y())) + OFF;
                cell_cnt[cx * 1000000 + cy]++;
            }
            float kx0 = 1e9f, ky0 = 1e9f, kx1 = -1e9f, ky1 = -1e9f;
            size_t kept_cells = 0;
            for (const auto &kv : cell_cnt)
            {
                if (kv.second < bbs_crop_min_pts_m2) continue;
                kept_cells++;
                const float cx = static_cast<float>(kv.first / 1000000 - OFF);
                const float cy = static_cast<float>(kv.first % 1000000 - OFF);
                kx0 = std::min(kx0, cx);        ky0 = std::min(ky0, cy);
                kx1 = std::max(kx1, cx + 1.f);  ky1 = std::max(ky1, cy + 1.f);
            }
            if (kept_cells > 0)
            {
                const float margin = 3.0f;
                kx0 -= margin; ky0 -= margin; kx1 += margin; ky1 += margin;
                vector<Eigen::Vector2f> cropped;
                cropped.reserve(map_xy.size());
                for (const auto &q : map_xy)
                    if (q.x() >= kx0 && q.x() <= kx1 && q.y() >= ky0 && q.y() <= ky1)
                        cropped.push_back(q);
                ROS_INFO("[BBS] stray-point crop: kept bbox x[%.1f, %.1f] y[%.1f, %.1f] (%zu dense 1m-cells), points %zu -> %zu.",
                         kx0, kx1, ky0, ky1, kept_cells, map_xy.size(), cropped.size());
                map_xy.swap(cropped);
            }
        }

        if (map_xy.size() < 100)
        {
            ROS_WARN("[BBS] only %zu prior-map points in z-band [%.2f, %.2f]; disabling BBS. "
                     "Adjust bbs_z_min/bbs_z_max to the wall height range.",
                     map_xy.size(), bbs_z_min, bbs_z_max);
        }
        else if (bbs_matcher.build(map_xy, make_bbs_params()))
        {
            bbs_ready = true;
            ROS_INFO("[BBS] grid built: %d x %d cells @ %.2fm, %zu map points in z-band [%.2f, %.2f].",
                     bbs_matcher.width(), bbs_matcher.height(), bbs_resolution,
                     map_xy.size(), bbs_z_min, bbs_z_max);
        }
        else
        {
            ROS_WARN("[BBS] grid build failed; falling back to local seed grid.");
        }
    }
    return true;
}

// Global relocalization: run 2D Branch-and-Bound on the frozen source scan to
// find (x,y,yaw) of frame M in the prior-map frame P, gate on score + ambiguity
// margin, then emit a small micro-grid of T_P_M seeds around the winner so the
// downstream coarse/fine ICP has a comfortable convergence basin.
inline vector<Eigen::Matrix4f> build_bbs_seeds(const PointCloudXYZI::Ptr &source)
{
    vector<Eigen::Matrix4f> seeds;
    vector<Eigen::Vector2f> query_xy;
    reloc_att.seeds_from = "bbs";
    project_zband_xy(source, bbs_z_min, bbs_z_max, bbs_max_query_points, query_xy);
    if ((int)query_xy.size() < 50)
    {
        ROS_WARN_THROTTLE(1.0, "[BBS] too few query points in z-band [%.2f, %.2f]: %zu. Check bbs_z_min/z_max vs takeoff height.",
                          bbs_z_min, bbs_z_max, query_xy.size());
        reloc_att.bbs.integer("query", (long)query_xy.size()).str("fail", "few_query_points");
        return seeds;
    }

    bbs2d::Params bp = make_bbs_params();
    bp.top_k = std::max(1, bbs_top_k);
    const bbs2d::Result r = bbs_matcher.match(query_xy, bp);
    if (r.modes.empty())
    {
        ROS_WARN_THROTTLE(1.0,
            "[BBS] no candidate above min_score=%.2f. Best leaf examined: score=%.3f at x=%.2f y=%.2f yaw=%.0f deg (expansions=%ld, query=%zu). "
            "~0.5 = near miss (thin map coverage there: lower min_score or rescan that area); <0.3 = scene not in map.",
            bbs_min_score, r.best_leaf_score, r.best_leaf_pose.x, r.best_leaf_pose.y,
            r.best_leaf_pose.yaw * 180.0 / M_PI, r.expansions, query_xy.size());
        reloc_att.bbs.integer("query", (long)query_xy.size()).integer("modes", 0)
                     .num("best_leaf_score", r.best_leaf_score).num("best_leaf_x", r.best_leaf_pose.x)
                     .num("best_leaf_y", r.best_leaf_pose.y)
                     .num("best_leaf_yaw_deg", r.best_leaf_pose.yaw * 180.0 / M_PI)
                     .integer("expansions", r.expansions);

        // Persist the frozen query for offline analysis (overwritten on each failed
        // attempt, so the file always holds the latest window).
        if (prior_icp_source_cloud && !prior_icp_source_cloud->empty())
        {
            const string dump_path = string(ROOT_DIR) + "prior_map/bbs_query_dump.pcd";
            if (pcl::io::savePCDFileBinary(dump_path, *prior_icp_source_cloud) == 0)
                ROS_WARN_ONCE("[BBS] frozen query cloud saved to %s for offline analysis.", dump_path.c_str());
        }
        return seeds;
    }

    // Build a compact description of all returned modes for the log.
    string modes_str;
    char buf[128];
    for (size_t i = 0; i < r.modes.size(); ++i)
    {
        snprintf(buf, sizeof(buf), " #%zu(x=%.2f y=%.2f yaw=%.0f s=%.3f)",
                 i, r.modes[i].pose.x, r.modes[i].pose.y,
                 r.modes[i].pose.yaw * 180.0 / M_PI, r.modes[i].score);
        modes_str += buf;
    }
    const double margin = r.best_score - r.second_score;
    {
        string modes_json = "[";
        for (size_t i = 0; i < r.modes.size(); ++i)
            modes_json += (i ? "," : "") + RelocFields().num("x", r.modes[i].pose.x).num("y", r.modes[i].pose.y)
                              .num("yaw_deg", r.modes[i].pose.yaw * 180.0 / M_PI).num("score", r.modes[i].score).object();
        reloc_att.bbs.integer("query", (long)query_xy.size()).integer("modes", (long)r.modes.size())
                     .num("best", r.best_score).num("second", r.second_score).num("margin", margin)
                     .raw("mode_list", modes_json + "]").integer("expansions", r.expansions);
    }
    if (r.modes.size() == 1 || margin >= bbs_score_margin)
    {
        ROS_INFO("[BBS] confident match (margin=%.3f), feeding %zu mode(s) to 3D ICP:%s",
                 margin, r.modes.size(), modes_str.c_str());
    }
    else
    {
        // 2D projection cannot separate these; hand all modes to the 3D ICP, which
        // uses full geometry (floor/ceiling/furniture) that the 2D grid discarded.
        ROS_INFO("[BBS] 2D-ambiguous (margin=%.3f<%.2f); feeding %zu modes to 3D ICP to disambiguate:%s",
                 margin, bbs_score_margin, r.modes.size(), modes_str.c_str());
    }

    // One seed per distinct mode. BBS is already at grid accuracy (~res, sub-degree),
    // well inside the coarse-ICP basin, so no micro-grid is needed; this also keeps
    // the seed count == mode count so every mode reaches the fine GICP stage.
    seeds.reserve(r.modes.size());
    for (const auto &m : r.modes)
    {
        const double c = cos(m.pose.yaw), s = sin(m.pose.yaw);
        Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
        T(0,0) = static_cast<float>(c);
        T(0,1) = static_cast<float>(-s);
        T(1,0) = static_cast<float>(s);
        T(1,1) = static_cast<float>(c);
        T(0,3) = static_cast<float>(m.pose.x);
        T(1,3) = static_cast<float>(m.pose.y);
        T(2,3) = 0.0f;  // single-floor assumption; downstream 3D ICP recovers residual z
        seeds.push_back(T);
    }
    return seeds;
}

inline vector<Eigen::Matrix4f> build_prior_icp_seeds(const PointCloudXYZI::Ptr &source_coarse)
{
    // Global relocalization path: replace the local seed grid with a BBS search.
    if (prior_use_bbs && bbs_ready)
    {
        return build_bbs_seeds(source_coarse);
    }

    vector<Eigen::Matrix4f> seeds;
    seeds.reserve(100);
    const double base_x = prior_initial_guess_xy.size() > 0 ? prior_initial_guess_xy[0] : 0.0;
    const double base_y = prior_initial_guess_xy.size() > 1 ? prior_initial_guess_xy[1] : 0.0;
    auto make_seed = [base_x, base_y](double dx, double dy, double yaw_deg) {
        const double yaw = yaw_deg * M_PI / 180.0;
        const double c = cos(yaw), s = sin(yaw);
        Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
        T(0,0) = static_cast<float>(c);
        T(0,1) = static_cast<float>(-s);
        T(1,0) = static_cast<float>(s);
        T(1,1) = static_cast<float>(c);
        T(0,3) = static_cast<float>(base_x + dx);
        T(1,3) = static_cast<float>(base_y + dy);
        return T;
    };

    if (!prior_multi_seed_enable)
    {
        seeds.push_back(make_seed(0.0, 0.0, 0.0));
        return seeds;
    }

    const double xy_step = max(0.1, prior_seed_xy_step);
    const double yaw_step = max(1.0, prior_seed_yaw_step_deg);
    for (double yaw = -prior_seed_yaw_range_deg; yaw <= prior_seed_yaw_range_deg + 1e-6; yaw += yaw_step)
    {
        for (double dx = -prior_seed_xy_range; dx <= prior_seed_xy_range + 1e-6; dx += xy_step)
        {
            for (double dy = -prior_seed_xy_range; dy <= prior_seed_xy_range + 1e-6; dy += xy_step)
            {
                seeds.push_back(make_seed(dx, dy, yaw));
            }
        }
    }

    // Always include the configured base pose explicitly in case step/range misses it.
    seeds.push_back(make_seed(0.0, 0.0, 0.0));
    return seeds;
}

// Drop the relocalization scan window (accumulating or frozen) and start a fresh one.
// Also un-anchors the M frame; the caller re-derives it from the current pose with
// maybe_init_fcu_gravity_map() in the same iteration, so the new window does not
// inherit whatever spoiled the old one.
inline void restart_prior_icp_window(const char *reason)
{
    reloc_log.event("window_restart", Measures.lidar_end_time, RelocFields()
        .str("reason", reason).integer("window", reloc_tot.windows).integer("fails", prior_icp_fail_count)
        .boolean("was_frozen", prior_icp_source_frozen)
        .integer("points", (long)(prior_icp_source_frozen ? prior_icp_source_cloud->size()
                                                          : init_feats_buffer_local->size())));
    prior_icp_source_frozen = false;
    prior_icp_source_cloud->clear();
    init_feats_buffer_local->clear();
    prior_icp_window_start = -1.0;
    prior_icp_fail_count = 0;
#ifdef USE_KISS_MATCHER
    // New window = new KM inputs: allow one fresh KM attempt.
    km_attempted_this_window = false;
    km_seed_valid = false;
#endif
    map_world_initialized = false;
}

/*** Relocalization: pin the IMU-only state whenever the drone is still ***
 * Until the prior-map lock the main loop skips the EKF update (no ikd-tree yet), so
 * the ESEKF free-runs on the IMU. A gyro-bias residual tilts the attitude, the tilt
 * leaks gravity into the horizontal acceleration, and the velocity error grows with
 * the square of the wait (a 0.03 deg/s residual is ~3 m/s of fake velocity after
 * 30 s). Every new scan window then comes out smeared (velocity x window time) and
 * tilted, and the state handed to the scan-to-map tracker at lock time carries that
 * velocity. Re-anchoring the M frame per window removes the position offset, not
 * these. So whenever the IMU shows the drone is still, the state is pinned back
 * (still_relevel.h): zero velocity, roll/pitch levelled onto the measured gravity,
 * and the cold-start covariance. A lock taken while still then hands over exactly
 * like a normal FAST-LIO start. The covariance reset matters too: a long IMU-only
 * propagation builds up velocity-pose cross-covariance, and through it the first
 * scan update after the lock would kick the velocity.
 *
 * Not ImuProcess::Reset() + IMU_init: IMU_init writes the body-frame accel direction
 * into the WORLD-frame gravity, which is only right while the attitude is the
 * identity it has at startup. */
deque<still_relevel::ImuSample> still_imu_buf;   // last still_window_s of IMU, main thread only
double still_last_relevel_t = -1.0;   // lidar time of the last re-level; IMU init counts as one
bool   reloc_window_stale = false;    // a re-level invalidated the current scan window

// Once per scan, right after p_imu->Process() and before the state is used.
inline void relevel_if_still(const MeasureGroup &meas)
{
    if (!use_prior_map || prior_map_build_done || !still_relevel_enable || !p_imu->init_done())
        return;
    if (still_last_relevel_t < 0.0)
        still_last_relevel_t = meas.lidar_end_time;   // IMU init assumed the drone still

    // At lio_hz=100 a scan carries only ~2 IMU samples, so stillness is judged over a
    // sliding window that spans scans.
    const double acc_scale = p_imu->get_acc_scale();   // raw accel -> m/s^2, as the filter does
    for (const auto &imu : meas.imu)
    {
        const double t = imu->header.stamp.toSec();
        if (!still_imu_buf.empty() && t <= still_imu_buf.back().t)
        {
            if (t < still_imu_buf.back().t) still_imu_buf.clear();   // time jumped back
            else continue;                                            // duplicate stamp
        }
        still_imu_buf.push_back({t,
            V3D(imu->linear_acceleration.x, imu->linear_acceleration.y, imu->linear_acceleration.z) * acc_scale,
            V3D(imu->angular_velocity.x, imu->angular_velocity.y, imu->angular_velocity.z)});
    }
    while (still_imu_buf.size() > 1 && still_imu_buf.back().t - still_imu_buf.front().t > still_window_s)
        still_imu_buf.pop_front();

    // Stillness statistics only count frames the detector could actually judge
    // (full window): right after IMU init a still drone is not "not still".
    if (still_imu_buf.size() >= 10 && still_imu_buf.back().t - still_imu_buf.front().t >= 0.9 * still_window_s)
        reloc_pend.frames++;

    state_ikfom x = kf.get_x();
    V3D acc_mean;
    if (!still_relevel::window_is_still(still_imu_buf, V3D(x.bg), 0.9 * still_window_s,
                                        still_gyr_thresh, still_acc_std_thresh, G_m_s2, acc_mean))
    {
        const double age = meas.lidar_end_time - still_last_relevel_t;
        if (age > still_warn_after_s)
            ROS_WARN_THROTTLE(2.0, "[reloc] drone not still for %.1fs: until it is, the IMU-only state drifts and "
                              "every scan window degrades. Set it down / hold it still for ~1 s.", age);
        return;
    }

    double tilt, removed_vel;
    still_relevel::relevel(x, acc_mean, tilt, removed_vel);
    kf.change_x(x);
    esekfom::esekf<state_ikfom, 12, input_ikfom>::cov P0 = ImuProcess::initial_cov();
    kf.change_P(P0);
    still_last_relevel_t = meas.lidar_end_time;
    reloc_tot.relevels++;
    reloc_pend.still_frames++;
    reloc_pend.max_tilt_deg = std::max(reloc_pend.max_tilt_deg, tilt * 180.0 / M_PI);
    reloc_pend.max_removed_vel = std::max(reloc_pend.max_removed_vel, removed_vel);

    // Per-frame re-levels while still are tiny. A big one means the drone was moving
    // (or nothing re-levelled it for a while) and the points gathered meanwhile were
    // placed with the drifted state: that window must not be used for the lock.
    const double tilt_deg = tilt * 180.0 / M_PI;
    if (tilt_deg > still_restart_tilt_deg || removed_vel > still_restart_vel)
    {
        reloc_window_stale = true;
        reloc_log.event("relevel", meas.lidar_end_time, RelocFields()
            .num("tilt_deg", tilt_deg).num("removed_vel", removed_vel).boolean("window_dropped", true));
        ROS_INFO("[reloc] drone still: re-levelled the IMU by %.2f deg and removed %.2f m/s of drifted "
                 "velocity; restarting the scan window (it was built on the drifted state).",
                 tilt_deg, removed_vel);
    }
}

// 1 Hz while relocalization is pending: is the drone still, how much the IMU-only
// state gets corrected, where the window/attempt cycle is, how far behind it runs.
inline void reloc_pending_sample(const MeasureGroup &meas)
{
    if (!reloc_log.is_open() || !use_prior_map || prior_map_build_done || !p_imu->init_done())
        return;
    const double t = meas.lidar_end_time;
    if (reloc_tot.t_imu_ready < 0.0)
    {
        reloc_tot.t_imu_ready = t;
        reloc_log.event("imu_ready", t, RelocFields().num("acc_scale", p_imu->get_acc_scale()));
        reloc_pend = RelocPendingStats();
        reloc_pend.t_last = t;   // first sample after a full second, not on the first frame
        return;
    }
    if (reloc_pend.t_last >= 0.0 && t - reloc_pend.t_last < 1.0)
        return;
    size_t queued;
    {
        lock_guard<mutex> lk(mtx_buffer);
        queued = lidar_buffer.size();
    }
    const char *window = prior_icp_source_frozen ? "frozen"
                       : (prior_icp_window_start >= 0.0 ? "accumulating" : "idle");
    reloc_log.event("pending", t, RelocFields()
        .integer("frames", reloc_pend.frames)
        .num("still_ratio", reloc_pend.frames ? double(reloc_pend.still_frames) / reloc_pend.frames : -1.0)
        .num("max_tilt_deg", reloc_pend.max_tilt_deg).num("max_removed_vel", reloc_pend.max_removed_vel)
        .num("vel", V3D(state_point.vel).norm())
        .num("relevel_age", still_last_relevel_t >= 0.0 ? t - still_last_relevel_t : -1.0)
        .str("window", window)
        .integer("window_points", (long)(prior_icp_source_frozen ? prior_icp_source_cloud->size()
                                                                 : init_feats_buffer_local->size()))
        .integer("fails", prior_icp_fail_count).integer("queued", (long)queued));
    reloc_pend = RelocPendingStats();
    reloc_pend.t_last = t;
}

// After every alignment attempt: one "attempt" record, plus "lock" when it
// succeeded. queued = scans waiting when it started, i.e. how far behind real time.
inline void log_reloc_attempt(double t, size_t queued, double dur_ms)
{
    reloc_tot.attempts++;
    if (!reloc_log.is_open())
        return;
    reloc_log.event("attempt", t, RelocFields()
        .integer("n", reloc_tot.attempts).integer("window", reloc_tot.windows).str("result", reloc_att.result)
        .num("ms", dur_ms).integer("queued", (long)queued).integer("fails", prior_icp_fail_count)
        .integer("src_coarse", reloc_att.src_coarse).integer("src_fine", reloc_att.src_fine)
        .str("seeds_from", reloc_att.seeds_from).integer("seeds", reloc_att.n_seeds)
        .raw("bbs", reloc_att.bbs.object()).raw("km", reloc_att.km.object())
        .raw("coarse", reloc_att.coarse).raw("fine", reloc_att.fine).raw("veto", reloc_att.veto.object()));
    if (!prior_map_build_done || reloc_tot.t_lock >= 0.0)
        return;
    reloc_tot.t_lock = t;
    // T_P_M: the local gravity frame M (anchored at the window's start pose) in the
    // prior map. Roll/pitch should be ~0 for a gravity-aligned map; more means the
    // lock absorbed a tilt.
    const M3D &R = R_P_M;
    reloc_log.event("lock", t, RelocFields()
        .num("x", p_P_M(0)).num("y", p_P_M(1)).num("z", p_P_M(2))
        .num("yaw_deg", std::atan2(R(1,0), R(0,0)) * 180.0 / M_PI)
        .num("pitch_deg", std::asin(std::max(-1.0, std::min(1.0, -R(2,0)))) * 180.0 / M_PI)
        .num("roll_deg", std::atan2(R(2,1), R(2,2)) * 180.0 / M_PI)
        .num("since_imu_ready", reloc_tot.t_imu_ready >= 0.0 ? t - reloc_tot.t_imu_ready : -1.0)
        .integer("attempts", reloc_tot.attempts).integer("windows", reloc_tot.windows)
        .integer("relevels", reloc_tot.relevels).num("vel", V3D(state_point.vel).norm())
        .integer("queued", (long)queued));
}

// After the lock: tracking quality, 10 Hz for the first 10 s (where a bad handover
// or a wrong lock shows) and 1 Hz after. Positions are in the filter's own frame.
// A jump between scans or an implausible speed is logged the moment it happens.
inline void reloc_track_sample(double t)
{
    static double t_last = -1.0, t_anomaly = -1.0;
    static V3D last_pos(0.0, 0.0, 0.0);
    static bool have_last = false;
    if (!reloc_log.is_open() || !prior_map_build_done)
        return;
    const V3D pos = state_point.pos, vel = state_point.vel;
    const double step = have_last ? (pos - last_pos).norm() : 0.0;
    last_pos = pos;
    have_last = true;
    if ((step > 0.3 || vel.norm() > 5.0) && (t_anomaly < 0.0 || t - t_anomaly > 1.0))
    {
        t_anomaly = t;
        reloc_log.event("track_anomaly", t, RelocFields().num("step", step).num("vel", vel.norm())
                        .integer("effective", effct_feat_num).num("res_mean", res_mean_last));
    }
    const double since_lock = reloc_tot.t_lock >= 0.0 ? t - reloc_tot.t_lock : -1.0;
    if (t_last >= 0.0 && t - t_last < ((since_lock >= 0.0 && since_lock < 10.0) ? 0.1 : 1.0))
        return;
    t_last = t;
    reloc_log.event("track", t, RelocFields().num("since_lock", since_lock)
        .num("x", pos(0)).num("y", pos(1)).num("z", pos(2)).num("vel", vel.norm())
        .integer("feats", feats_down_size).integer("effective", effct_feat_num).num("res_mean", res_mean_last));
}

inline bool try_align_prior_map_and_build_tree()
{
    if (!use_prior_map || prior_map_build_done || !prior_map_loaded || !map_world_initialized) {
        return false;
    }

    if (!prior_icp_source_frozen || (int)prior_icp_source_cloud->size() < prior_icp_min_points) {
        return false;
    }

    PointCloudXYZI::Ptr source_coarse(new PointCloudXYZI());
    PointCloudXYZI::Ptr source_fine(new PointCloudXYZI());
    {
        pcl::VoxelGrid<PointType> coarse_filter;
        const double coarse_leaf = (prior_map_voxel_leaf > 1e-3) ? prior_map_voxel_leaf : filter_size_map_min;
        coarse_filter.setLeafSize(coarse_leaf, coarse_leaf, coarse_leaf);
        coarse_filter.setInputCloud(prior_icp_source_cloud);
        coarse_filter.filter(*source_coarse);
    }
    {
        pcl::VoxelGrid<PointType> fine_filter;
        const double fine_leaf = (prior_map_voxel_leaf_fine > 1e-3) ? prior_map_voxel_leaf_fine : prior_map_voxel_leaf;
        fine_filter.setLeafSize(fine_leaf, fine_leaf, fine_leaf);
        fine_filter.setInputCloud(prior_icp_source_cloud);
        fine_filter.filter(*source_fine);
    }

    reloc_att.src_coarse = (int)source_coarse->size();
    reloc_att.src_fine = (int)source_fine->size();
    if (source_coarse->size() < 50 || source_fine->size() < 50) {
        // Degenerate geometry after voxelization. Counts as a failed attempt so the
        // window-refresh hatch can trigger; the frozen cloud never changes, so
        // without the count this would retry identically forever.
        prior_icp_fail_count++;
        reloc_att.result = "sparse";
        ROS_WARN_THROTTLE(1.0, "Prior-map ICP source too sparse after voxel filter: coarse=%zu fine=%zu (< 50).",
                          source_coarse->size(), source_fine->size());
        return false;
    }

    // build_prior_icp_seeds falls back to the local seed grid when the BBS grid
    // could not be built (bbs_ready=false), so the BBS-only branches below must key
    // on this, not on the prior_use_bbs param alone: local-grid seeds are ~76
    // near-identical guesses, not distinct global hypotheses.
    const bool bbs_seeds_used = prior_use_bbs && bbs_ready;
    auto seeds = build_prior_icp_seeds(source_coarse);

    // KISS-Matcher 6-DoF fallback: only in BBS (global) mode, and only once the 2D
    // search has demonstrably failed — either no mode cleared min_score this attempt
    // (seeds empty) or a full previous attempt on this same frozen window failed.
    // Its pose is appended as one more global hypothesis and passes through the
    // same coarse/fine registration, fitness gate, and 3D ambiguity veto as the
    // BBS modes (so a KM-vs-BBS disagreement refuses the lock instead of guessing).
    int km_seed_idx = -1;
#ifdef USE_KISS_MATCHER
    if (prior_use_km_fallback && bbs_seeds_used && (seeds.empty() || prior_icp_fail_count > 0))
    {
        Eigen::Matrix4f T_km;
        if (get_kiss_matcher_seed(source_fine, T_km))
        {
            seeds.push_back(T_km);
            km_seed_idx = static_cast<int>(seeds.size()) - 1;
        }
    }
#else
    if (prior_use_km_fallback && bbs_seeds_used && seeds.empty())
        ROS_WARN_ONCE("[KM] km_fallback_enable=true but this binary was built without KISS-Matcher "
                      "(install it and rebuild to enable the 6-DoF fallback).");
#endif

    reloc_att.n_seeds = (int)seeds.size();
    if (seeds.empty())
    {
        prior_icp_fail_count++;
        reloc_att.result = "no_seeds";
        ROS_WARN_THROTTLE(1.0, "Prior-map registration: no seed candidates this attempt.");
        return false;
    }

    struct CoarseCandidate
    {
        int seed_idx;
        double coarse_fitness;
        Eigen::Matrix4f T_P_M_coarse;
    };
    vector<CoarseCandidate> coarse_candidates;
    coarse_candidates.reserve(seeds.size());

    double best_coarse_fitness = std::numeric_limits<double>::infinity();
    double best_fine_fitness = std::numeric_limits<double>::infinity();
    Eigen::Matrix4f best_T_P_M = Eigen::Matrix4f::Identity();
    int best_seed_idx = -1;

    // Preprocess the frozen sources once per attempt (KdTree + covariances); the
    // map-side targets were preprocessed at load. Seeds are then aligned
    // sequentially with small_gicp parallelizing internally (SG_NUM_THREADS),
    // which replaces the old scheme of one single-threaded PCL ICP per OpenMP
    // worker rebuilding its trees for every seed.
    SgCloud::Ptr sg_source_coarse = to_sg_cloud(source_coarse);
    build_sg_tree_with_covs(sg_source_coarse);  // GICP needs source covariances; tree only used for that
    SgCloud::Ptr sg_source_fine = to_sg_cloud(source_fine);
    build_sg_tree_with_covs(sg_source_fine);

    ROS_INFO_ONCE("[Prior-ICP] small_gicp GICP, threads: %d, seeds: %zu", SG_NUM_THREADS, seeds.size());
    for (size_t i = 0; i < seeds.size(); ++i)
    {
        // No hasConverged() gate here: PCL counted hitting max iterations as
        // "converged", so the honest equivalent is to keep every result and let
        // the fitness ranking + thresholds decide, exactly as before.
        // translation_eps compares the RAW per-iteration delta norm (PCL compared
        // the SQUARED norm), so the PCL-equivalent of the old 1e-6 is sqrt(1e-6)=1e-3.
        const small_gicp::RegistrationResult result = sg_gicp_align(
            *sg_map_coarse, *sg_source_coarse, *sg_map_coarse_tree, seeds[i],
            prior_icp_max_corr_dist, prior_icp_max_iterations, 1e-3);
        const double fit = sg_fitness_score(*sg_source_coarse, *sg_map_coarse_tree, result.T_target_source);
        if (!std::isfinite(fit)) continue;
        coarse_candidates.push_back(
            CoarseCandidate{static_cast<int>(i), fit,
                            result.T_target_source.matrix().cast<float>()});
    }

    if (coarse_candidates.empty())
    {
        prior_icp_fail_count++;
        reloc_att.result = "coarse_failed";
        ROS_WARN_THROTTLE(1.0, "Prior-map coarse ICP failed for all seeds.");
        return false;
    }

    std::sort(coarse_candidates.begin(), coarse_candidates.end(),
              [](const CoarseCandidate &a, const CoarseCandidate &b) {
                  return a.coarse_fitness < b.coarse_fitness;
              });
    {
        string js = "[";
        for (size_t i = 0; i < coarse_candidates.size() && i < 5; ++i)
            js += (i ? "," : "") + RelocFields().integer("seed", coarse_candidates[i].seed_idx)
                                       .num("fit", coarse_candidates[i].coarse_fitness).object();
        reloc_att.coarse = js + "]";
    }
    // In BBS mode each coarse candidate is a distinct GLOBAL hypothesis, so refine
    // them all; otherwise keep the legacy top-k of the local seed grid.
    const int top_k = std::max(1, bbs_seeds_used
                                      ? static_cast<int>(coarse_candidates.size())
                                      : std::min(prior_seed_top_k, static_cast<int>(coarse_candidates.size())));

    struct FineResult { double fine_fit; double coarse_fit; Eigen::Matrix4f T; int seed_idx; };
    vector<FineResult> fine_results;
    fine_results.reserve(top_k);

    for (int k = 0; k < top_k; ++k)
    {
        const CoarseCandidate &cand = coarse_candidates[k];
        // Raw-norm equivalent of the old squared-norm 1e-7: sqrt(1e-7) ~= 3e-4.
        const small_gicp::RegistrationResult result = sg_gicp_align(
            *sg_map_fine, *sg_source_fine, *sg_map_fine_tree, cand.T_P_M_coarse,
            prior_icp_fine_max_corr_dist, prior_icp_fine_max_iterations, 3e-4);
        const double fine_fit = sg_fitness_score(*sg_source_fine, *sg_map_fine_tree, result.T_target_source);
        if (!std::isfinite(fine_fit)) continue;
        fine_results.push_back(
            FineResult{fine_fit, cand.coarse_fitness,
                       result.T_target_source.matrix().cast<float>(), cand.seed_idx});
    }

    if (fine_results.empty())
    {
        prior_icp_fail_count++;
        reloc_att.result = "fine_failed";
        ROS_WARN_THROTTLE(1.0, "Prior-map fine ICP failed for coarse top-%d seeds.", top_k);
        return false;
    }

    std::sort(fine_results.begin(), fine_results.end(),
              [](const FineResult &a, const FineResult &b) { return a.fine_fit < b.fine_fit; });
    {
        string js = "[";
        for (size_t i = 0; i < fine_results.size() && i < 5; ++i)
        {
            const Eigen::Matrix4f &T = fine_results[i].T;
            js += (i ? "," : "") + RelocFields().integer("seed", fine_results[i].seed_idx)
                      .num("fit", fine_results[i].fine_fit).num("coarse_fit", fine_results[i].coarse_fit)
                      .num("x", T(0,3)).num("y", T(1,3)).num("z", T(2,3))
                      .num("yaw_deg", std::atan2(T(1,0), T(0,0)) * 180.0 / M_PI).object();
        }
        reloc_att.fine = js + "]";
    }
    const FineResult &best = fine_results.front();

    if (best.fine_fit > prior_icp_fitness_thresh)
    {
        prior_icp_fail_count++;
        reloc_att.result = "fitness_high";
        ROS_WARN_THROTTLE(1.0, "Prior-map best fine ICP fitness too high: %.6f > %.6f",
                          best.fine_fit, prior_icp_fitness_thresh);
        return false;
    }

    // 3D ambiguity safety (BBS multi-mode): if a DISTINCT rival pose (different place
    // OR different heading) also fits well and is not clearly worse than the best, the
    // scene is genuinely self-similar even in 3D -> refuse to lock rather than risk a
    // wrong global pose. Distinctness is full SE(2): a same-(x,y), flipped-yaw rival
    // (rotationally symmetric room) MUST be treated as a rival, not skipped.
    // Only meaningful for BBS seeds: neighboring local-grid convergences are not
    // rival global hypotheses, and vetoing on them rejects perfectly good locks.
    if (bbs_seeds_used)
    {
        const V3D best_t = best.T.block<3,1>(0,3).cast<double>();
        const double best_yaw = std::atan2(best.T(1,0), best.T(0,0));
        const double yaw_nms = bbs_yaw_nms_deg * M_PI / 180.0;
        for (size_t i = 1; i < fine_results.size(); ++i)
        {
            const V3D ti = fine_results[i].T.block<3,1>(0,3).cast<double>();
            const double d_xy = (ti.head<2>() - best_t.head<2>()).norm();
            const double yaw_i = std::atan2(fine_results[i].T(1,0), fine_results[i].T(0,0));
            double d_yaw = yaw_i - best_yaw;
            while (d_yaw >  M_PI) d_yaw -= 2.0 * M_PI;
            while (d_yaw < -M_PI) d_yaw += 2.0 * M_PI;
            // Same place AND same heading == consensus (two seeds agreed) -> not a rival.
            if (d_xy <= bbs_nms_radius && std::fabs(d_yaw) <= yaw_nms) continue;
            const double rival_fit = fine_results[i].fine_fit;
            if (rival_fit < prior_icp_fitness_thresh &&
                (rival_fit < best.fine_fit * bbs_3d_ambig_ratio ||
                 rival_fit < best.fine_fit + bbs_3d_ambig_abs_margin))
            {
                prior_icp_fail_count++;
                reloc_att.result = "ambiguous";
                reloc_att.veto.num("best_fit", best.fine_fit).num("rival_fit", rival_fit)
                              .num("dxy", d_xy).num("dyaw_deg", d_yaw * 180.0 / M_PI);
                ROS_WARN_THROTTLE(1.0,
                    "[BBS+ICP] 3D-ambiguous: best fit=%.4f vs distinct rival fit=%.4f (dxy=%.1fm dyaw=%.0fdeg) too close. Refusing global lock; move to a more distinctive spot.",
                    best.fine_fit, rival_fit, d_xy, d_yaw * 180.0 / M_PI);
                return false;
            }
            break;   // results sorted by fitness -> first distinct rival is the strongest
        }
    }

    best_fine_fitness = best.fine_fit;
    best_coarse_fitness = best.coarse_fit;
    best_T_P_M = best.T;
    best_seed_idx = best.seed_idx;
    if (km_seed_idx >= 0)
        reloc_att.km.boolean("won", best_seed_idx == km_seed_idx);
    if (km_seed_idx >= 0 && best_seed_idx == km_seed_idx)
        ROS_INFO("[KM] KISS-Matcher fallback seed won the fine stage (fitness=%.4f).", best.fine_fit);

    const Eigen::Matrix4f T_P_M_f = best_T_P_M;
    R_P_M = T_P_M_f.block<3,3>(0,0).cast<double>();
    p_P_M = T_P_M_f.block<3,1>(0,3).cast<double>();
    prior_map_aligned = true;

    PointCloudXYZI::Ptr prior_map_cam_init(new PointCloudXYZI());
    prior_map_cam_init->reserve(prior_map_cloud->size());
    for (const auto &pt_P : prior_map_cloud->points)
    {
        V3D p_P(pt_P.x, pt_P.y, pt_P.z);
        V3D p_M = R_P_M.transpose() * (p_P - p_P_M);
        V3D p_C = R_C_M0 * p_M + p_C_M0;
        PointType out;
        out.x = p_C(0);
        out.y = p_C(1);
        out.z = p_C(2);
        out.intensity = pt_P.intensity;
        prior_map_cam_init->push_back(out);
    }

    if (prior_map_cam_init->size() < 10)
    {
        ROS_ERROR("Transformed prior map has too few points for ikdtree build.");
        reloc_att.result = "tree_failed";
        return false;
    }

    ikdtree.set_downsample_param(filter_size_map_min);
    ikdtree.Build(prior_map_cam_init->points);
    ikdtree_built = true;
    prior_map_build_done = true;
    prior_map_ready_for_publish = true;
    prior_icp_fail_count = 0;

    init_feats_buffer->clear();
    init_feats_buffer_local->clear();

    reloc_att.result = "ok";
    ROS_INFO("Prior-map ICP success. seeds=%zu coarse_valid=%zu top_k=%d best_seed=%d coarse_fitness=%.6f fine_fitness=%.6f tree_points=%zu. Mapping update enabled.",
             seeds.size(), coarse_candidates.size(), top_k, best_seed_idx,
             best_coarse_fitness, best_fine_fitness, prior_map_cam_init->size());
    return true;
}

inline void publish_prior_map_once(const ros::Publisher &pubPriorMap)
{
    if (!prior_map_ready_for_publish || prior_map_pub_once_done || prior_map_cloud->empty()) {
        return;
    }

    sensor_msgs::PointCloud2 prior_map_msg;
    pcl::toROSMsg(*prior_map_cloud, prior_map_msg);
    prior_map_msg.header.stamp = ros::Time::now();
    prior_map_msg.header.frame_id = fcu_world_frame_id;
    pubPriorMap.publish(prior_map_msg);

    prior_map_pub_once_done = true;
    prior_map_ready_for_publish = false;
    ROS_INFO("Published prior_map once, points=%zu, frame=%s",
             prior_map_cloud->size(), fcu_world_frame_id.c_str());
}

void points_cache_collect()
{
    PointVector points_history;
    ikdtree.acquire_removed_points(points_history);
    // for (int i = 0; i < points_history.size(); i++) _featsArray->push_back(points_history[i]);
}

BoxPointType LocalMap_Points;
bool Localmap_Initialized = false;
void lasermap_fov_segment()
{
    cub_needrm.clear();
    kdtree_delete_counter = 0;
    kdtree_delete_time = 0.0;    
    pointBodyToWorld(XAxisPoint_body, XAxisPoint_world);
    V3D pos_LiD = pos_lid;
    if (!Localmap_Initialized){
        for (int i = 0; i < 3; i++){
            LocalMap_Points.vertex_min[i] = pos_LiD(i) - cube_len / 2.0;
            LocalMap_Points.vertex_max[i] = pos_LiD(i) + cube_len / 2.0;
        }
        Localmap_Initialized = true;
        return;
    }
    float dist_to_map_edge[3][2];
    bool need_move = false;
    for (int i = 0; i < 3; i++){
        dist_to_map_edge[i][0] = fabs(pos_LiD(i) - LocalMap_Points.vertex_min[i]);
        dist_to_map_edge[i][1] = fabs(pos_LiD(i) - LocalMap_Points.vertex_max[i]);
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE || dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE) need_move = true;
    }
    if (!need_move) return;
    BoxPointType New_LocalMap_Points, tmp_boxpoints;
    New_LocalMap_Points = LocalMap_Points;
    float mov_dist = max((cube_len - 2.0 * MOV_THRESHOLD * DET_RANGE) * 0.5 * 0.9, double(DET_RANGE * (MOV_THRESHOLD -1)));
    for (int i = 0; i < 3; i++){
        tmp_boxpoints = LocalMap_Points;
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] -= mov_dist;
            New_LocalMap_Points.vertex_min[i] -= mov_dist;
            tmp_boxpoints.vertex_min[i] = LocalMap_Points.vertex_max[i] - mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        } else if (dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] += mov_dist;
            New_LocalMap_Points.vertex_min[i] += mov_dist;
            tmp_boxpoints.vertex_max[i] = LocalMap_Points.vertex_min[i] + mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        }
    }
    LocalMap_Points = New_LocalMap_Points;

    points_cache_collect();
    double delete_begin = omp_get_wtime();
    if(cub_needrm.size() > 0) kdtree_delete_counter = ikdtree.Delete_Point_Boxes(cub_needrm);
    kdtree_delete_time = omp_get_wtime() - delete_begin;
}

void standard_pcl_cbk(const sensor_msgs::PointCloud2::ConstPtr &msg) 
{
    mtx_buffer.lock();
    scan_count ++;
    double preprocess_start_time = omp_get_wtime();
    if (msg->header.stamp.toSec() < last_timestamp_lidar)
    {
        ROS_ERROR("lidar loop back, clear buffer");
        lidar_buffer.clear();
    }

    PointCloudXYZI::Ptr  ptr(new PointCloudXYZI());
    p_pre->process(msg, ptr);
    lidar_buffer.push_back(ptr);
    time_buffer.push_back(msg->header.stamp.toSec());
    last_timestamp_lidar = msg->header.stamp.toSec();
    s_plot11[scan_count] = omp_get_wtime() - preprocess_start_time;
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}

double timediff_lidar_wrt_imu = 0.0;
bool   timediff_set_flg = false;
void livox_pcl_cbk(const livox_ros_driver::CustomMsg::ConstPtr &msg) 
{
    mtx_buffer.lock();
    double preprocess_start_time = omp_get_wtime();
    scan_count ++;
    if (msg->header.stamp.toSec() < last_timestamp_lidar)
    {
        ROS_ERROR("lidar loop back, clear buffer");
        lidar_buffer.clear();
    }
    last_timestamp_lidar = msg->header.stamp.toSec();
    
    if (!time_sync_en && abs(last_timestamp_imu - last_timestamp_lidar) > 10.0 && !imu_buffer.empty() && !lidar_buffer.empty() )
    {
        printf("IMU and LiDAR not Synced, IMU time: %lf, lidar header time: %lf \n",last_timestamp_imu, last_timestamp_lidar);
    }

    if (time_sync_en && !timediff_set_flg && abs(last_timestamp_lidar - last_timestamp_imu) > 1 && !imu_buffer.empty())
    {
        timediff_set_flg = true;
        timediff_lidar_wrt_imu = last_timestamp_lidar + 0.1 - last_timestamp_imu;
        printf("Self sync IMU and LiDAR, time diff is %.10lf \n", timediff_lidar_wrt_imu);
    }

    PointCloudXYZI::Ptr  ptr(new PointCloudXYZI());
    p_pre->process(msg, ptr);
    lidar_buffer.push_back(ptr);
    time_buffer.push_back(last_timestamp_lidar);
    
    s_plot11[scan_count] = omp_get_wtime() - preprocess_start_time;
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}

void imu_cbk(const sensor_msgs::Imu::ConstPtr &msg_in) 
{
    publish_count ++;
    // cout<<"IMU got at: "<<msg_in->header.stamp.toSec()<<endl;
    sensor_msgs::Imu::Ptr msg(new sensor_msgs::Imu(*msg_in));

    mtx_buffer.lock();   // also guards timediff_lidar_wrt_imu (written by livox_pcl_cbk under this lock)

    msg->header.stamp = ros::Time().fromSec(msg_in->header.stamp.toSec() - time_diff_lidar_to_imu);
    if (abs(timediff_lidar_wrt_imu) > 0.1 && time_sync_en)
    {
        msg->header.stamp = \
        ros::Time().fromSec(timediff_lidar_wrt_imu + msg_in->header.stamp.toSec());
    }

    double timestamp = msg->header.stamp.toSec();

    if (timestamp < last_timestamp_imu)
    {
        ROS_WARN("imu loop back, clear buffer");
        imu_buffer.clear();
    }

    last_timestamp_imu = timestamp;

    imu_buffer.push_back(msg);
    mtx_buffer.unlock();
    sig_buffer.notify_all();

    // 200 Hz IMU-propagated odometry: runs on the dedicated IMU spinner thread,
    // after the buffer hand-off so it never holds mtx_buffer and mtx_hf_anchor
    // at the same time (no lock nesting anywhere -> no deadlock).
    if (hf_odom_en) publish_hf_odometry(msg);
}

double lidar_mean_scantime = 0.0;
int    scan_num = 0;
bool sync_packages(MeasureGroup &meas)
{
    // imu_cbk now runs on a dedicated spinner thread, so every access to
    // imu_buffer / last_timestamp_imu here must hold mtx_buffer. The lidar
    // callbacks still run on the main thread's spinOnce, but the whole-body
    // guard is cheap (buffer ops only) and keeps the invariants simple.
    lock_guard<mutex> lock(mtx_buffer);

    if (lidar_buffer.empty() || imu_buffer.empty()) {
        return false;
    }

    /*** push a lidar scan ***/
    if(!lidar_pushed)
    {
        meas.lidar = lidar_buffer.front();
        meas.lidar_beg_time = time_buffer.front();


        if (meas.lidar->points.size() <= 1) // time too little
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
            ROS_WARN("Too few input point cloud!\n");
        }
        else if (meas.lidar->points.back().curvature / double(1000) < 0.5 * lidar_mean_scantime)
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
        }
        else
        {
            scan_num ++;
            lidar_end_time = meas.lidar_beg_time + meas.lidar->points.back().curvature / double(1000);
            lidar_mean_scantime += (meas.lidar->points.back().curvature / double(1000) - lidar_mean_scantime) / scan_num;
        }
        if(lidar_type == MARSIM)
            lidar_end_time = meas.lidar_beg_time;

        meas.lidar_end_time = lidar_end_time;

        lidar_pushed = true;
    }

    if (last_timestamp_imu < lidar_end_time)
    {
        return false;
    }

    /*** push imu data, and pop from imu buffer ***/
    double imu_time = imu_buffer.front()->header.stamp.toSec();
    meas.imu.clear();
    while ((!imu_buffer.empty()) && (imu_time < lidar_end_time))
    {
        imu_time = imu_buffer.front()->header.stamp.toSec();
        if(imu_time > lidar_end_time) break;
        meas.imu.push_back(imu_buffer.front());
        imu_buffer.pop_front();
    }

    lidar_buffer.pop_front();
    time_buffer.pop_front();
    lidar_pushed = false;
    return true;
}

int process_increments = 0;
void map_incremental()
{
    PointVector PointToAdd;
    PointVector PointNoNeedDownsample;
    PointToAdd.reserve(feats_down_size);
    PointNoNeedDownsample.reserve(feats_down_size);
    for (int i = 0; i < feats_down_size; i++)
    {
        /* transform to world frame */
        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
        /* decide if need add to map */
        if (!Nearest_Points[i].empty() && flg_EKF_inited)
        {
            const PointVector &points_near = Nearest_Points[i];
            bool need_add = true;
            BoxPointType Box_of_Point;
            PointType downsample_result, mid_point; 
            mid_point.x = floor(feats_down_world->points[i].x/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.y = floor(feats_down_world->points[i].y/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.z = floor(feats_down_world->points[i].z/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            float dist  = calc_dist(feats_down_world->points[i],mid_point);
            if (fabs(points_near[0].x - mid_point.x) > 0.5 * filter_size_map_min && fabs(points_near[0].y - mid_point.y) > 0.5 * filter_size_map_min && fabs(points_near[0].z - mid_point.z) > 0.5 * filter_size_map_min){
                PointNoNeedDownsample.push_back(feats_down_world->points[i]);
                continue;
            }
            for (int readd_i = 0; readd_i < NUM_MATCH_POINTS; readd_i ++)
            {
                if (points_near.size() < NUM_MATCH_POINTS) break;
                if (calc_dist(points_near[readd_i], mid_point) < dist)
                {
                    need_add = false;
                    break;
                }
            }
            if (need_add) PointToAdd.push_back(feats_down_world->points[i]);
        }
        else
        {
            PointToAdd.push_back(feats_down_world->points[i]);
        }
    }

    double st_time = omp_get_wtime();
    add_point_size = ikdtree.Add_Points(PointToAdd, true);
    ikdtree.Add_Points(PointNoNeedDownsample, false); 
    add_point_size = PointToAdd.size() + PointNoNeedDownsample.size();
    kdtree_incremental_time = omp_get_wtime() - st_time;
}

PointCloudXYZI::Ptr pcl_wait_pub(new PointCloudXYZI(500000, 1));
PointCloudXYZI::Ptr pcl_wait_save(new PointCloudXYZI());
void publish_frame_world(const ros::Publisher & pubLaserCloudFull)
{
    if(scan_pub_en)
    {
        PointCloudXYZI::Ptr laserCloudFullRes(dense_pub_en ? feats_undistort : feats_down_body);
        int size = laserCloudFullRes->points.size();
        PointCloudXYZI::Ptr laserCloudWorld( \
                        new PointCloudXYZI(size, 1));

        // FCU pose and gravity-map init are constant across the frame: once, not per point.
        V3D p_C_F, v_C_F, w_C_F;
        M3D R_C_F;
        compute_fcu_pose_twist_in_cam_init(p_C_F, R_C_F, v_C_F, w_C_F);
        maybe_init_fcu_gravity_map(p_C_F, R_C_F);

        for (int i = 0; i < size; i++)
        {
            PointType &point_body = laserCloudFullRes->points[i];
            V3D p_body(point_body.x, point_body.y, point_body.z);
            V3D p_C(state_point.rot * (state_point.offset_R_L_I * p_body + state_point.offset_T_L_I) + state_point.pos);
            V3D p_out = transform_cam_to_map(p_C);

            PointType &point_out = laserCloudWorld->points[i];
            point_out.x = p_out(0);
            point_out.y = p_out(1);
            point_out.z = p_out(2);
            point_out.intensity = point_body.intensity;
        }

        sensor_msgs::PointCloud2 laserCloudmsg;
        pcl::toROSMsg(*laserCloudWorld, laserCloudmsg);
        laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time);
        laserCloudmsg.header.frame_id = fcu_world_frame_id;
        pubLaserCloudFull.publish(laserCloudmsg);
        publish_count -= PUBFRAME_PERIOD;
    }

    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. noted that pcd save will influence the real-time performences **/
    if (pcd_save_en)
    {
        int size = feats_undistort->points.size();
        PointCloudXYZI::Ptr laserCloudWorld( \
                        new PointCloudXYZI(size, 1));

        // Same frame-constant hoist as the scan branch above.
        V3D p_C_F, v_C_F, w_C_F;
        M3D R_C_F;
        compute_fcu_pose_twist_in_cam_init(p_C_F, R_C_F, v_C_F, w_C_F);
        maybe_init_fcu_gravity_map(p_C_F, R_C_F);

        for (int i = 0; i < size; i++)
        {
            PointType &point_body = feats_undistort->points[i];
            V3D p_body(point_body.x, point_body.y, point_body.z);
            V3D p_C(state_point.rot * (state_point.offset_R_L_I * p_body + state_point.offset_T_L_I) + state_point.pos);
            V3D p_out = transform_cam_to_map(p_C);

            PointType &point_out = laserCloudWorld->points[i];
            point_out.x = p_out(0);
            point_out.y = p_out(1);
            point_out.z = p_out(2);
            point_out.intensity = point_body.intensity;
        }
        *pcl_wait_save += *laserCloudWorld;

        static int scan_wait_num = 0;
        scan_wait_num ++;
        if (pcl_wait_save->size() > 0 && pcd_save_interval > 0  && scan_wait_num >= pcd_save_interval)
        {
            pcd_index ++;
            string all_points_dir(string(string(ROOT_DIR) + "PCD/scans_") + to_string(pcd_index) + string(".pcd"));
            pcl::PCDWriter pcd_writer;
            cout << "current scan saved to /PCD/" << all_points_dir << endl;
            pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
            pcl_wait_save->clear();
            scan_wait_num = 0;
        }
    }
}

void publish_frame_body(const ros::Publisher & pubLaserCloudFull_body)
{
    int size = feats_undistort->points.size();
    PointCloudXYZI::Ptr laserCloudFCUBody(new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++)
    {
        RGBpointBodyLidarToFCU(&feats_undistort->points[i], \
                            &laserCloudFCUBody->points[i]);
    }

    sensor_msgs::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*laserCloudFCUBody, laserCloudmsg);
    laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time);
    laserCloudmsg.header.frame_id = "fcu";
    pubLaserCloudFull_body.publish(laserCloudmsg);
    publish_count -= PUBFRAME_PERIOD;
}

void publish_effect_world(const ros::Publisher & pubLaserCloudEffect)
{
    PointCloudXYZI::Ptr laserCloudWorld( \
                    new PointCloudXYZI(effct_feat_num, 1));

    // Same frame-constant hoist as publish_frame_world.
    V3D p_C_F, v_C_F, w_C_F;
    M3D R_C_F;
    compute_fcu_pose_twist_in_cam_init(p_C_F, R_C_F, v_C_F, w_C_F);
    maybe_init_fcu_gravity_map(p_C_F, R_C_F);

    for (int i = 0; i < effct_feat_num; i++)
    {
        PointType &point_body = laserCloudOri->points[i];
        V3D p_body(point_body.x, point_body.y, point_body.z);
        V3D p_C(state_point.rot * (state_point.offset_R_L_I * p_body + state_point.offset_T_L_I) + state_point.pos);
        V3D p_out = transform_cam_to_map(p_C);

        PointType &point_out = laserCloudWorld->points[i];
        point_out.x = p_out(0);
        point_out.y = p_out(1);
        point_out.z = p_out(2);
        point_out.intensity = point_body.intensity;
    }
    sensor_msgs::PointCloud2 laserCloudFullRes3;
    pcl::toROSMsg(*laserCloudWorld, laserCloudFullRes3);
    laserCloudFullRes3.header.stamp = ros::Time().fromSec(lidar_end_time);
    laserCloudFullRes3.header.frame_id = fcu_world_frame_id;
    pubLaserCloudEffect.publish(laserCloudFullRes3);
}

void publish_map(const ros::Publisher & pubLaserCloudMap)
{
    // Note: featsFromMap is the internal ikd-tree map in camera_init frame
    // It is NOT transformed to FCU frame since it's used for internal matching
    sensor_msgs::PointCloud2 laserCloudMap;
    pcl::toROSMsg(*featsFromMap, laserCloudMap);
    laserCloudMap.header.stamp = ros::Time().fromSec(lidar_end_time);
    laserCloudMap.header.frame_id = "camera_init";  // Always camera_init (internal map)
    pubLaserCloudMap.publish(laserCloudMap);
}

template<typename T>
void set_posestamp(T & out)
{
    V3D p_C_F, v_C_F, w_C_F;
    M3D R_C_F;
    compute_fcu_pose_twist_in_cam_init(p_C_F, R_C_F, v_C_F, w_C_F);

    maybe_init_fcu_gravity_map(p_C_F, R_C_F);

    // C -> M0 -> (P): same pure transform the 200 Hz IMU path uses with its
    // anchor snapshot. Identity while the map frame is uninitialized (R_C_M0=I,
    // p_C_M0=0, prior_map_aligned=false), preserving the old pass-through.
    V3D pos_out;
    M3D R_out;
    fcu_world_from_cam(p_C_F, R_C_F, R_C_M0, p_C_M0,
                       prior_map_aligned, R_P_M, p_P_M, pos_out, R_out);

    Eigen::Quaterniond q_out(R_out);
    q_out.normalize();
    out.pose.position.x = pos_out(0);
    out.pose.position.y = pos_out(1);
    out.pose.position.z = pos_out(2);
    out.pose.orientation.x = q_out.x();
    out.pose.orientation.y = q_out.y();
    out.pose.orientation.z = q_out.z();
    out.pose.orientation.w = q_out.w();
    
}

template<typename T>
void set_twiststamp(T & out)
{
    V3D vel_out = state_point.vel;
    V3D ang_vel_out(Zero3d);
    if (has_latest_imu())
    {
        ang_vel_out << Measures.imu.back()->angular_velocity.x,
                       Measures.imu.back()->angular_velocity.y,
                       Measures.imu.back()->angular_velocity.z;
        ang_vel_out(0) -= state_point.bg[0];
        ang_vel_out(1) -= state_point.bg[1];
        ang_vel_out(2) -= state_point.bg[2];
    }

    V3D p_C_F, v_C_F, w_C_F;
    M3D R_C_F;
    compute_fcu_pose_twist_in_cam_init(p_C_F, R_C_F, v_C_F, w_C_F);

    maybe_init_fcu_gravity_map(p_C_F, R_C_F);

    // Express twist in the FCU/body frame (child frame).
    fcu_body_twist(R_C_F, v_C_F, w_C_F, vel_out, ang_vel_out);

    out.twist.linear.x = vel_out(0);
    out.twist.linear.y = vel_out(1);
    out.twist.linear.z = vel_out(2);
    out.twist.angular.x = ang_vel_out(0);
    out.twist.angular.y = ang_vel_out(1);
    out.twist.angular.z = ang_vel_out(2);
}

void publish_odometry(const ros::Publisher & pubOdomAftMapped)
{
    // Only publish odometry after map coordinate system is initialized
    if (!map_world_initialized) {
        return;
    }
    
    string world_frame = fcu_world_frame_id;
    odomAftMapped.header.frame_id = world_frame;
    odomAftMapped.child_frame_id = "fcu";
    odomAftMapped.header.stamp = ros::Time().fromSec(lidar_end_time);// ros::Time().fromSec(lidar_end_time);
    set_posestamp(odomAftMapped.pose);
    // use selfdefined function
    set_twiststamp(odomAftMapped.twist);

    std::fill(odomAftMapped.pose.covariance.begin(), odomAftMapped.pose.covariance.end(), 0.0);
    std::fill(odomAftMapped.twist.covariance.begin(), odomAftMapped.twist.covariance.end(), 0.0);

    if (fixed_odom_covariance_en)
    {
        for (int i = 0; i < 6; ++i)
        {
            odomAftMapped.pose.covariance[i * 6 + i] = fixed_pose_covariance_diag[i];
            odomAftMapped.twist.covariance[i * 6 + i] = fixed_twist_covariance_diag[i];
        }
    }
    else
    {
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
    }

    pubOdomAftMapped.publish(odomAftMapped);

    static tf::TransformBroadcaster br;
    tf::Transform                   transform;
    tf::Quaternion                  q;
    transform.setOrigin(tf::Vector3(odomAftMapped.pose.pose.position.x, \
                                    odomAftMapped.pose.pose.position.y, \
                                    odomAftMapped.pose.pose.position.z));
    q.setW(odomAftMapped.pose.pose.orientation.w);
    q.setX(odomAftMapped.pose.pose.orientation.x);
    q.setY(odomAftMapped.pose.pose.orientation.y);
    q.setZ(odomAftMapped.pose.pose.orientation.z);
    transform.setRotation( q );
    br.sendTransform( tf::StampedTransform( transform, odomAftMapped.header.stamp, world_frame, odomAftMapped.child_frame_id ) );
}

void publish_mavros_odometry(const ros::Publisher & pubMavrosOdom)
{
    // Only publish odometry after map coordinate system is initialized
    if (!map_world_initialized) {
        return;
    }
    
    nav_msgs::Odometry mavros_odom = odomAftMapped;
    mavros_odom.header.frame_id = "odom";
    mavros_odom.child_frame_id = "base_link";
    pubMavrosOdom.publish(mavros_odom);
}

// Lidar loop -> IMU thread handoff: snapshot the EKF-corrected state and the FCU
// world-frame transform context after every scan update. Called from the main loop
// right after publish_odometry, which the explicit FCU gravity-map init in the
// main loop precedes (so map_world_initialized is already decided for this scan).
void refresh_hf_anchor()
{
    lock_guard<mutex> lk(mtx_hf_anchor);
    // Staleness guard against last_scan_time (last REAL scan), NOT timestamp: the
    // IMU thread advances timestamp with every chained propagation step, so a
    // timestamp comparison would reject every EKF correction and /Odometry_hf
    // would dead-reckon until the hf_max_dr_s cap blacks it out while /Odometry
    // publishes fine.
    if (hf_anchor.valid && lidar_end_time <= hf_anchor.last_scan_time) return;
    hf_anchor.pos  = state_point.pos;
    hf_anchor.rot  = state_point.rot.toRotationMatrix();
    hf_anchor.vel  = state_point.vel;
    hf_anchor.bg   = state_point.bg;
    hf_anchor.ba   = state_point.ba;
    hf_anchor.grav = state_point.grav;
    hf_anchor.acc_scale = p_imu->get_acc_scale();
    hf_anchor.R_C_M0_a  = R_C_M0;
    hf_anchor.p_C_M0_a  = p_C_M0;
    hf_anchor.aligned   = prior_map_aligned;
    hf_anchor.R_P_M_a   = R_P_M;
    hf_anchor.p_P_M_a   = p_P_M;
    hf_anchor.timestamp = lidar_end_time;
    hf_anchor.last_scan_time = lidar_end_time;   // real scan update: DR age resets
    // Gate on the FCU gravity world frame, matching /Odometry's early-return.
    hf_anchor.valid = map_world_initialized;
}

// 200 Hz path: called from imu_cbk (dedicated spinner thread) for every IMU
// message. Forward-propagates the anchor with this bias-corrected sample
// (constant-accel + SO(3) exponential, same model as fr-lio), then applies the
// SAME pure FCU transform chain as the 100 Hz path and publishes /Odometry_hf.
// Never touches the ESEKF or the lidar loop's state.
void publish_hf_odometry(const sensor_msgs::Imu::ConstPtr &msg)
{
    HfOdomAnchor a;
    {
        lock_guard<mutex> lk(mtx_hf_anchor);
        a = hf_anchor;
    }
    if (!a.valid) return;

    // msg->header.stamp is already shifted by time_diff_lidar_to_imu in imu_cbk,
    // i.e. the same timebase as the anchor's lidar_end_time.
    const double t  = msg->header.stamp.toSec();
    const double dt = t - a.timestamp;
    if (dt <= 0.0) return;   // IMU sample older than the anchor: nothing to add

    // DR time cap: total dead-reckoning age since the last REAL scan update.
    // Short lidar dropouts are bridged (chained re-anchor below), but beyond
    // hf_max_dr_s we stop publishing so downstream odom-timeout failsafes
    // (px4ctrl) fire instead of tracking an unboundedly drifting pose.
    // Publishing resumes automatically once refresh_hf_anchor sees a new scan.
    const double dr_age = t - a.last_scan_time;
    if (dr_age > hf_max_dr_s)
    {
        ROS_WARN_THROTTLE(1.0,
            "[hf_odom] no scan update for %.2fs (> hf_max_dr_s=%.2fs): suppressing /Odometry_hf",
            dr_age, hf_max_dr_s);
        static double t_logged = -1.0;
        if (t_logged < 0.0 || t - t_logged > 1.0)
        {
            t_logged = t;
            reloc_log.event("hf_suppress", t, RelocFields().num("dr_age", dr_age));
        }
        return;
    }

    // Bias-corrected IMU sample; accel rescaled to m/s^2 exactly like ImuProcess.
    V3D omega(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
    omega -= a.bg;
    V3D acc(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
    acc = acc * a.acc_scale - a.ba;

    // Chained per-sample propagation: the state computed here is committed back into
    // the anchor below, so each step covers ONE IMU period and the published pose is
    // the integral of the whole IMU stream since the last scan -- not one sample
    // held constant over the full scan-to-now interval (which loses any motion that
    // ended before the latest sample and misdirects gravity compensation by the
    // attitude change across the interval). A dt above hf_max_dt can then only mean
    // an IMU stream gap; one sample cannot represent that interval, so hold the
    // state and restamp (dr_age keeps growing toward the hf_max_dr_s cap anyway).
    V3D pos, vel;
    M3D rot;
    if (dt > hf_max_dt)
    {
        ROS_WARN_THROTTLE(1.0, "[hf_odom] IMU stream gap of %.2fs (> hf_max_dt=%.2fs): holding state.",
                          dt, hf_max_dt);
        static double t_logged = -1.0;
        if (t_logged < 0.0 || t - t_logged > 1.0)
        {
            t_logged = t;
            reloc_log.event("hf_hold", t, RelocFields().num("dt", dt).num("dr_age", dr_age));
        }
        pos = a.pos;
        vel = a.vel;
        rot = a.rot;
    }
    else
    {
        // Specific force rotated by the midpoint attitude: over a fast attitude
        // change the step-start attitude misdirects the ~9.8 m/s^2 gravity term.
        const M3D rot_mid = a.rot * Exp(omega, 0.5 * dt);
        const V3D acc_C = rot_mid * acc + a.grav;
        pos = a.pos + a.vel * dt + 0.5 * acc_C * dt * dt;
        vel = a.vel + acc_C * dt;
        rot = a.rot * Exp(omega, dt);
    }

    // Commit so the next sample chains from here. last_scan_time is deliberately
    // NOT advanced (it tracks real scan updates only, for the DR age cap), and
    // refresh_hf_anchor's staleness guard compares against last_scan_time, so the
    // per-sample timestamp advance never blocks an EKF correction.
    {
        lock_guard<mutex> lk(mtx_hf_anchor);
        if (hf_anchor.timestamp == a.timestamp)   // lidar loop did not refresh meanwhile
        {
            hf_anchor.pos = pos;
            hf_anchor.vel = vel;
            hf_anchor.rot = rot;
            hf_anchor.timestamp = t;
        }
    }

    // Same pure FCU transform chain as the 100 Hz path, fed from the anchor
    // snapshot instead of the live globals.
    V3D p_C_F, v_C_F, w_C_F;
    M3D R_C_F;
    fcu_pose_twist_from_state(pos, rot, vel, omega, p_C_F, R_C_F, v_C_F, w_C_F);
    V3D pos_out;
    M3D R_out;
    fcu_world_from_cam(p_C_F, R_C_F, a.R_C_M0_a, a.p_C_M0_a,
                       a.aligned, a.R_P_M_a, a.p_P_M_a, pos_out, R_out);
    V3D vel_out, ang_vel_out;
    fcu_body_twist(R_C_F, v_C_F, w_C_F, vel_out, ang_vel_out);

    nav_msgs::Odometry odom;
    odom.header.stamp = msg->header.stamp;   // IMU time (shifted timebase, same as /Odometry)
    odom.header.frame_id = fcu_world_frame_id;
    odom.child_frame_id = "fcu";
    Eigen::Quaterniond q_out(R_out);
    q_out.normalize();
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
    odom.twist.twist.angular.x = ang_vel_out(0);
    odom.twist.twist.angular.y = ang_vel_out(1);
    odom.twist.twist.angular.z = ang_vel_out(2);

    if (fixed_odom_covariance_en)
    {
        for (int i = 0; i < 6; ++i)
        {
            odom.pose.covariance[i * 6 + i]  = fixed_pose_covariance_diag[i];
            odom.twist.covariance[i * 6 + i] = fixed_twist_covariance_diag[i];
        }
    }

    pubOdomHf.publish(odom);
}

// PX4's estimator aiding source. Fed from the 100 Hz lidar loop (the EKF-corrected
// state), NOT from the 200 Hz /Odometry_hf: that stream is forward-propagated from
// this very anchor with the same IMU the FCU already integrates at >200 Hz, so it
// carries no new information for EKF2, only correlated noise -- and it deliberately
// goes silent after hf_max_dr_s, which is right for the px4ctrl failsafe and wrong
// for the FCU's aiding source.
void publish_mavros_vision_pose(const ros::Publisher &pubVisionPose)
{
    // Send pose-only to MAVROS vision_pose interface.
    // Avoids the EKF2 velocity innovation gate that causes ARM rejection with /mavros/odometry/out.
    if (!map_world_initialized) return;
    geometry_msgs::PoseStamped pose_msg;
    pose_msg.header.stamp    = ros::Time().fromSec(lidar_end_time);
    pose_msg.header.frame_id = "map";     // MAVROS vision_pose expects "map" or "odom"
    set_posestamp(pose_msg);              // reuses FCU-frame pose computation
    pubVisionPose.publish(pose_msg);
}

void publish_path(const ros::Publisher pubPath)
{
    set_posestamp(msg_body_pose);
    msg_body_pose.header.stamp = ros::Time().fromSec(lidar_end_time);
    msg_body_pose.header.frame_id = fcu_world_frame_id;

    /*** if path is too large, the rvis will crash ***/
    static int jjj = 0;
    jjj++;
    if (jjj % 10 == 0) 
    {
        path.poses.push_back(msg_body_pose);
        pubPath.publish(path);
    }
}

void h_share_model(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data)
{
    double match_start = omp_get_wtime();
    laserCloudOri->clear(); 
    corr_normvect->clear(); 
    total_residual = 0.0; 

    /** closest surface search and residual computation **/
    #ifdef MP_EN
        omp_set_num_threads(MP_PROC_NUM);
        #pragma omp parallel for
    #endif
    for (int i = 0; i < feats_down_size; i++)
    {
        PointType &point_body  = feats_down_body->points[i]; 
        PointType &point_world = feats_down_world->points[i]; 

        /* transform to world frame */
        V3D p_body(point_body.x, point_body.y, point_body.z);
        V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);
        point_world.x = p_global(0);
        point_world.y = p_global(1);
        point_world.z = p_global(2);
        point_world.intensity = point_body.intensity;

        vector<float> pointSearchSqDis(NUM_MATCH_POINTS);

        auto &points_near = Nearest_Points[i];

        if (ekfom_data.converge)
        {
            /** Find the closest surfaces in the map **/
            ikdtree.Nearest_Search(point_world, NUM_MATCH_POINTS, points_near, pointSearchSqDis);
            point_selected_surf[i] = points_near.size() < NUM_MATCH_POINTS ? false : pointSearchSqDis[NUM_MATCH_POINTS - 1] > 5 ? false : true;
        }

        if (!point_selected_surf[i]) continue;

        VF(4) pabcd;
        point_selected_surf[i] = false;
        if (esti_plane(pabcd, points_near, 0.1f))
        {
            float pd2 = pabcd(0) * point_world.x + pabcd(1) * point_world.y + pabcd(2) * point_world.z + pabcd(3);
            float s = 1 - 0.9 * fabs(pd2) / sqrt(p_body.norm());

            if (s > 0.9)
            {
                point_selected_surf[i] = true;
                normvec->points[i].x = pabcd(0);
                normvec->points[i].y = pabcd(1);
                normvec->points[i].z = pabcd(2);
                normvec->points[i].intensity = pd2;
                res_last[i] = abs(pd2);
            }
        }
    }
    
    effct_feat_num = 0;

    for (int i = 0; i < feats_down_size; i++)
    {
        if (point_selected_surf[i])
        {
            laserCloudOri->points[effct_feat_num] = feats_down_body->points[i];
            corr_normvect->points[effct_feat_num] = normvec->points[i];
            total_residual += res_last[i];
            effct_feat_num ++;
        }
    }

    if (effct_feat_num < 1)
    {
        ekfom_data.valid = false;
        ROS_WARN("No Effective Points! \n");
        return;
    }

    res_mean_last = total_residual / effct_feat_num;
    match_time  += omp_get_wtime() - match_start;
    double solve_start_  = omp_get_wtime();
    
    /*** Computation of Measuremnt Jacobian matrix H and measurents vector ***/
    ekfom_data.h_x = MatrixXd::Zero(effct_feat_num, 12); //23
    ekfom_data.h.resize(effct_feat_num);

    for (int i = 0; i < effct_feat_num; i++)
    {
        const PointType &laser_p  = laserCloudOri->points[i];
        V3D point_this_be(laser_p.x, laser_p.y, laser_p.z);
        M3D point_be_crossmat;
        point_be_crossmat << SKEW_SYM_MATRX(point_this_be);
        V3D point_this = s.offset_R_L_I * point_this_be + s.offset_T_L_I;
        M3D point_crossmat;
        point_crossmat<<SKEW_SYM_MATRX(point_this);

        /*** get the normal vector of closest surface/corner ***/
        const PointType &norm_p = corr_normvect->points[i];
        V3D norm_vec(norm_p.x, norm_p.y, norm_p.z);

        /*** calculate the Measuremnt Jacobian matrix H ***/
        V3D C(s.rot.conjugate() *norm_vec);
        V3D A(point_crossmat * C);
        if (extrinsic_est_en)
        {
            V3D B(point_be_crossmat * s.offset_R_L_I.conjugate() * C); //s.rot.conjugate()*norm_vec);
            ekfom_data.h_x.block<1, 12>(i,0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);
        }
        else
        {
            ekfom_data.h_x.block<1, 12>(i,0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
        }

        /*** Measuremnt: distance to the closest surface/corner ***/
        ekfom_data.h(i) = -norm_p.intensity;
    }
    solve_time += omp_get_wtime() - solve_start_;
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "laserMapping");
    ros::NodeHandle nh;

    nh.param<bool>("publish/path_en",path_en, true);
    nh.param<bool>("publish/scan_publish_en",scan_pub_en, true);
    nh.param<bool>("publish/dense_publish_en",dense_pub_en, true);
    nh.param<bool>("publish/scan_bodyframe_pub_en",scan_body_pub_en, true);
    nh.param<bool>("publish/fixed_odom_covariance_en", fixed_odom_covariance_en, false);
    nh.param<vector<double>>("publish/fixed_pose_covariance_diag", fixed_pose_covariance_diag, vector<double>(6, 0.0));
    nh.param<vector<double>>("publish/fixed_twist_covariance_diag", fixed_twist_covariance_diag, vector<double>(6, 0.0));
    nh.param<bool>("publish/hf_odom_en", hf_odom_en, false);
    nh.param<double>("publish/hf_max_dt", hf_max_dt, 0.5);
    nh.param<double>("publish/hf_max_dr_s", hf_max_dr_s, 1.0);
    nh.param<int>("max_iteration",NUM_MAX_ITERATIONS,4);
    nh.param<string>("map_file_path",map_file_path,"");
    nh.param<string>("common/lid_topic",lid_topic,"/livox/lidar");
    nh.param<string>("common/imu_topic", imu_topic,"/livox/imu");
    nh.param<bool>("common/time_sync_en", time_sync_en, false);
    nh.param<double>("common/time_offset_lidar_to_imu", time_diff_lidar_to_imu, 0.0);
    nh.param<double>("filter_size_corner",filter_size_corner_min,0.5);
    nh.param<double>("filter_size_surf",filter_size_surf_min,0.5);
    nh.param<double>("filter_size_map",filter_size_map_min,0.5);
    nh.param<double>("cube_side_length",cube_len,200);
    nh.param<float>("mapping/det_range",DET_RANGE,300.f);
    nh.param<double>("mapping/fov_degree",fov_deg,180);
    nh.param<double>("mapping/gyr_cov",gyr_cov,0.1);
    nh.param<double>("mapping/acc_cov",acc_cov,0.1);
    nh.param<double>("mapping/b_gyr_cov",b_gyr_cov,0.0001);
    nh.param<double>("mapping/b_acc_cov",b_acc_cov,0.0001);
    nh.param<double>("preprocess/blind", p_pre->blind, 0.01);
    nh.param<int>("preprocess/lidar_type", lidar_type, AVIA);
    nh.param<int>("preprocess/scan_line", p_pre->N_SCANS, 16);
    nh.param<int>("preprocess/timestamp_unit", p_pre->time_unit, US);
    nh.param<int>("preprocess/scan_rate", p_pre->SCAN_RATE, 10);
    nh.param<int>("point_filter_num", p_pre->point_filter_num, 2);
    nh.param<double>("initialization/init_time_s", INIT_TIME, 0.1);
    nh.param<bool>("feature_extract_enable", p_pre->feature_enabled, false);
    nh.param<bool>("runtime_pos_log_enable", runtime_pos_log, 0);
    nh.param<bool>("mapping/extrinsic_est_en", extrinsic_est_en, true);
    nh.param<bool>("pcd_save/pcd_save_en", pcd_save_en, false);
    nh.param<int>("pcd_save/interval", pcd_save_interval, -1);
    nh.param<bool>("prior_map/use_prior_map", use_prior_map, false);
    nh.param<int>("prior_map/icp_max_iterations", prior_icp_max_iterations, 60);
    nh.param<double>("prior_map/icp_max_corr_dist", prior_icp_max_corr_dist, 3.0);
    nh.param<double>("prior_map/icp_fitness_thresh", prior_icp_fitness_thresh, 0.8);
    nh.param<int>("prior_map/icp_min_points", prior_icp_min_points, 2000);
    nh.param<double>("prior_map/voxel_leaf", prior_map_voxel_leaf, 0.5);
    nh.param<int>("prior_map/icp_fine_max_iterations", prior_icp_fine_max_iterations, 60);
    nh.param<double>("prior_map/icp_fine_max_corr_dist", prior_icp_fine_max_corr_dist, 0.8);
    nh.param<double>("prior_map/voxel_leaf_fine", prior_map_voxel_leaf_fine, 0.2);
    nh.param<bool>("prior_map/multi_seed_enable", prior_multi_seed_enable, true);
    nh.param<vector<double>>("prior_map/initial_guess_xy", prior_initial_guess_xy, vector<double>(2, 0.0));
    nh.param<double>("prior_map/seed_xy_range", prior_seed_xy_range, 2.0);
    nh.param<double>("prior_map/seed_xy_step", prior_seed_xy_step, 1.0);
    nh.param<double>("prior_map/seed_yaw_range_deg", prior_seed_yaw_range_deg, 20.0);
    nh.param<double>("prior_map/seed_yaw_step_deg", prior_seed_yaw_step_deg, 10.0);
    nh.param<int>("prior_map/seed_top_k", prior_seed_top_k, 5);
    nh.param<bool>("prior_map/use_bbs", prior_use_bbs, false);
    nh.param<double>("prior_map/bbs_resolution", bbs_resolution, 0.10);
    nh.param<int>("prior_map/bbs_coarse_cells", bbs_coarse_cells, 5);
    nh.param<double>("prior_map/bbs_stage_a_yaw_step_deg", bbs_stage_a_yaw_step_deg, 2.5);
    nh.param<int>("prior_map/bbs_stage_a_points", bbs_stage_a_points, 220);
    nh.param<int>("prior_map/bbs_top_m", bbs_top_m, 20000);
    nh.param<double>("prior_map/bbs_blur_sigma", bbs_blur_sigma, 1.5);
    nh.param<double>("prior_map/bbs_z_min", bbs_z_min, 0.3);
    nh.param<double>("prior_map/bbs_z_max", bbs_z_max, 2.5);
    nh.param<double>("prior_map/bbs_min_score", bbs_min_score, 0.55);
    nh.param<double>("prior_map/bbs_score_margin", bbs_score_margin, 0.10);
    nh.param<double>("prior_map/bbs_nms_radius", bbs_nms_radius, 1.0);
    nh.param<int>("prior_map/bbs_top_k", bbs_top_k, 3);
    nh.param<double>("prior_map/bbs_yaw_nms_deg", bbs_yaw_nms_deg, 30.0);
    nh.param<double>("prior_map/bbs_3d_ambig_ratio", bbs_3d_ambig_ratio, 1.5);
    nh.param<double>("prior_map/bbs_3d_ambig_abs_margin", bbs_3d_ambig_abs_margin, 0.05);
    nh.param<int>("prior_map/bbs_refresh_after_fails", bbs_refresh_after_fails, 3);
    nh.param<int>("prior_map/bbs_crop_min_pts_m2", bbs_crop_min_pts_m2, 3);
    nh.param<int>("prior_map/bbs_max_query_points", bbs_max_query_points, 1200);
    nh.param<double>("prior_map/align_max_hz", prior_align_max_hz, 2.0);
    nh.param<bool>("prior_map/still_relevel_enable", still_relevel_enable, true);
    nh.param<double>("prior_map/still_window_s", still_window_s, 0.5);
    nh.param<double>("prior_map/still_gyr_thresh", still_gyr_thresh, 0.05);
    nh.param<double>("prior_map/still_acc_std_thresh", still_acc_std_thresh, 0.1);
    nh.param<double>("prior_map/still_restart_tilt_deg", still_restart_tilt_deg, 0.5);
    nh.param<double>("prior_map/still_restart_vel", still_restart_vel, 0.05);
    nh.param<double>("prior_map/still_warn_after_s", still_warn_after_s, 3.0);
    nh.param<bool>("prior_map/reloc_log_enable", reloc_log_enable, true);
    if (still_window_s < 0.1)
    {
        ROS_WARN("prior_map/still_window_s=%.3f is too short to judge stillness; using 0.1 s.", still_window_s);
        still_window_s = 0.1;
    }
    nh.param<bool>("prior_map/km_fallback_enable", prior_use_km_fallback, true);
    nh.param<double>("prior_map/km_voxel", km_voxel_size, 0.3);
    nh.param<int>("prior_map/km_min_inliers", km_min_inliers, 5);
    nh.param<bool>("prior_map/km_use_quatro", km_use_quatro, true);
    nh.param<vector<double>>("mapping/extrinsic_T", extrinT, vector<double>());
    nh.param<vector<double>>("mapping/extrinsic_R", extrinR, vector<double>());
    nh.param<bool>("mapping/transform_to_fcu_frame", transform_to_fcu, false);
    nh.param<vector<double>>("mapping/extrinsic_T_fcu", extrinT_fcu, vector<double>());
    nh.param<vector<double>>("mapping/extrinsic_R_fcu", extrinR_fcu, vector<double>());
    nh.param<string>("mapping/fcu_world_frame_id", fcu_world_frame_id, string("map"));

    p_pre->lidar_type = lidar_type;
    cout<<"p_pre->lidar_type "<<p_pre->lidar_type<<endl;
    
    path.header.stamp    = ros::Time::now();
    // path.header.frame_id will be set after FCU transform params are loaded

    if (fixed_pose_covariance_diag.size() != 6)
    {
        ROS_WARN("publish/fixed_pose_covariance_diag must have 6 elements. Falling back to zeros.");
        fixed_pose_covariance_diag.assign(6, 0.0);
    }
    if (fixed_twist_covariance_diag.size() != 6)
    {
        ROS_WARN("publish/fixed_twist_covariance_diag must have 6 elements. Falling back to zeros.");
        fixed_twist_covariance_diag.assign(6, 0.0);
    }
    if (prior_initial_guess_xy.size() != 2)
    {
        ROS_WARN("prior_map/initial_guess_xy must have 2 elements [x, y]. Falling back to [0.0, 0.0].");
        prior_initial_guess_xy.assign(2, 0.0);
    }

    /*** variables definition ***/
    int effect_feat_num = 0, frame_num = 0;
    double deltaT, deltaR, aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0, aver_time_incre = 0, aver_time_solve = 0, aver_time_const_H_time = 0;
    bool flg_EKF_converged, EKF_stop_flg = 0;
    
    FOV_DEG = (fov_deg + 10.0) > 179.9 ? 179.9 : (fov_deg + 10.0);
    HALF_FOV_COS = cos((FOV_DEG) * 0.5 * PI_M / 180.0);

    _featsArray.reset(new PointCloudXYZI());

    memset(point_selected_surf, true, sizeof(point_selected_surf));
    memset(res_last, -1000.0f, sizeof(res_last));
    downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
    downSizeFilterMap.setLeafSize(filter_size_map_min, filter_size_map_min, filter_size_map_min);
    memset(point_selected_surf, true, sizeof(point_selected_surf));
    memset(res_last, -1000.0f, sizeof(res_last));

    Lidar_T_wrt_IMU<<VEC_FROM_ARRAY(extrinT);
    Lidar_R_wrt_IMU<<MAT_FROM_ARRAY(extrinR);
    p_imu->set_extrinsic(Lidar_T_wrt_IMU, Lidar_R_wrt_IMU);
    p_imu->set_gyr_cov(V3D(gyr_cov, gyr_cov, gyr_cov));
    p_imu->set_acc_cov(V3D(acc_cov, acc_cov, acc_cov));
    p_imu->set_gyr_bias_cov(V3D(b_gyr_cov, b_gyr_cov, b_gyr_cov));
    p_imu->set_acc_bias_cov(V3D(b_acc_cov, b_acc_cov, b_acc_cov));
    p_imu->lidar_type = lidar_type;
    
    // Load FCU extrinsic (LiDAR-IMU <-> FCU) if provided.
    const bool fcu_extrinsic_valid = (extrinT_fcu.size() == 3 && extrinR_fcu.size() == 9);
    if (fcu_extrinsic_valid)
    {
        FCU_T_wrt_LidarIMU << VEC_FROM_ARRAY(extrinT_fcu);
        FCU_R_wrt_LidarIMU << MAT_FROM_ARRAY(extrinR_fcu);
        ROS_WARN("FCU extrinsic loaded.");
        ROS_WARN("FCU_R_wrt_LidarIMU (R_F_L):\n%f %f %f\n%f %f %f\n%f %f %f",
                 FCU_R_wrt_LidarIMU(0,0), FCU_R_wrt_LidarIMU(0,1), FCU_R_wrt_LidarIMU(0,2),
                 FCU_R_wrt_LidarIMU(1,0), FCU_R_wrt_LidarIMU(1,1), FCU_R_wrt_LidarIMU(1,2),
                 FCU_R_wrt_LidarIMU(2,0), FCU_R_wrt_LidarIMU(2,1), FCU_R_wrt_LidarIMU(2,2));
    }
    else
    {
        FCU_R_wrt_LidarIMU = Eye3d;
        FCU_T_wrt_LidarIMU = Zero3d;
        if (transform_to_fcu)
        {
            ROS_WARN("FCU frame transformation requested but extrinsic is invalid; disabling transform_to_fcu_frame.");
            transform_to_fcu = false;
        }
    }
    ROS_WARN("Publishing FCU-origin odometry in '%s' frame (first FCU pose = identity).", fcu_world_frame_id.c_str());
    
    // Set path frame_id after params loaded
    path.header.frame_id = fcu_world_frame_id;

    if (use_prior_map)
    {
        if (reloc_log_enable)
        {
            if (reloc_log.open(string(ROOT_DIR) + "Log/"))
            {
#ifdef USE_KISS_MATCHER
                const bool km_compiled = true;
#else
                const bool km_compiled = false;
#endif
                ROS_INFO("Relocalization log: %s", reloc_log.path().c_str());
                reloc_log.event("start", -1, RelocFields()
                    .str("map_file", map_file_path).num("init_time", INIT_TIME)
                    .boolean("use_bbs", prior_use_bbs).num("bbs_resolution", bbs_resolution)
                    .integer("bbs_coarse_cells", bbs_coarse_cells).num("bbs_z_min", bbs_z_min).num("bbs_z_max", bbs_z_max)
                    .num("bbs_min_score", bbs_min_score).num("bbs_score_margin", bbs_score_margin)
                    .integer("bbs_top_k", bbs_top_k).num("bbs_nms_radius", bbs_nms_radius)
                    .num("bbs_yaw_nms_deg", bbs_yaw_nms_deg).num("bbs_3d_ambig_ratio", bbs_3d_ambig_ratio)
                    .num("bbs_3d_ambig_abs_margin", bbs_3d_ambig_abs_margin)
                    .integer("bbs_refresh_after_fails", bbs_refresh_after_fails)
                    .integer("icp_min_points", prior_icp_min_points).num("voxel_leaf", prior_map_voxel_leaf)
                    .num("voxel_leaf_fine", prior_map_voxel_leaf_fine).num("icp_fitness_thresh", prior_icp_fitness_thresh)
                    .num("icp_max_corr_dist", prior_icp_max_corr_dist).num("icp_fine_max_corr_dist", prior_icp_fine_max_corr_dist)
                    .integer("icp_max_iterations", prior_icp_max_iterations)
                    .integer("icp_fine_max_iterations", prior_icp_fine_max_iterations)
                    .boolean("km_compiled", km_compiled).boolean("km_fallback_enable", prior_use_km_fallback)
                    .num("km_voxel", km_voxel_size).integer("km_min_inliers", km_min_inliers)
                    .boolean("km_use_quatro", km_use_quatro).boolean("still_relevel_enable", still_relevel_enable)
                    .num("still_window_s", still_window_s).num("still_gyr_thresh", still_gyr_thresh)
                    .num("still_acc_std_thresh", still_acc_std_thresh).num("still_restart_tilt_deg", still_restart_tilt_deg)
                    .num("still_restart_vel", still_restart_vel).num("align_max_hz", prior_align_max_hz)
                    .boolean("hf_odom_en", hf_odom_en).num("hf_max_dt", hf_max_dt).num("hf_max_dr_s", hf_max_dr_s));
            }
            else
                ROS_WARN("Relocalization log: cannot write to %sLog/; continuing without it.", ROOT_DIR);
        }
        if (prior_use_bbs)
            ROS_INFO("Prior-map mode: GLOBAL relocalization via 2D Branch-and-Bound (res=%.2fm, coarse_cells=%d, z-band=[%.2f, %.2f], min_score=%.2f, margin=%.2f).",
                     bbs_resolution, bbs_coarse_cells, bbs_z_min, bbs_z_max, bbs_min_score, bbs_score_margin);
        else
            ROS_INFO("Prior-map ICP initial guess: x=%.3f, y=%.3f, z=0.000, R=I",
                     prior_initial_guess_xy[0], prior_initial_guess_xy[1]);
        if (still_relevel_enable)
            ROS_INFO("Relocalization still re-level: %.2fs window, gyro < %.3f rad/s, accel std < %.3f m/s^2; "
                     "restart the scan window above %.2f deg / %.2f m/s.",
                     still_window_s, still_gyr_thresh, still_acc_std_thresh, still_restart_tilt_deg, still_restart_vel);
        else
            ROS_WARN("Relocalization still re-level DISABLED: the ESEKF free-runs on the IMU until the prior-map lock.");
        const auto t_load = std::chrono::steady_clock::now();
        const bool map_ok = load_prior_map_from_pcd(map_file_path);
        reloc_log.event("map_loaded", -1, RelocFields().boolean("ok", map_ok)
            .num("load_s", std::chrono::duration<double>(std::chrono::steady_clock::now() - t_load).count())
            .integer("coarse_points", (long)prior_map_cloud_coarse->size())
            .integer("fine_points", (long)prior_map_cloud_fine->size()).boolean("bbs_ready", bbs_ready));
        if (!map_ok)
        {
            ROS_FATAL("Prior-map mode requested, but failed to load prior map. Exiting.");
            return 1;
        }
        else
        {
            ROS_INFO("Prior-map mode enabled. Waiting ICP success before mapping update.");
        }
    }
    
    double epsi[23] = {0.001};
    fill(epsi, epsi+23, 0.001);
    kf.init_dyn_share(get_f, df_dx, df_dw, h_share_model, NUM_MAX_ITERATIONS, epsi);

    /*** debug record ***/
    FILE *fp;
    string pos_log_dir = root_dir + "/Log/pos_log.txt";
    fp = fopen(pos_log_dir.c_str(),"w");

    ofstream fout_pre, fout_out, fout_dbg;
    fout_pre.open(DEBUG_FILE_DIR("mat_pre.txt"),ios::out);
    fout_out.open(DEBUG_FILE_DIR("mat_out.txt"),ios::out);
    fout_dbg.open(DEBUG_FILE_DIR("dbg.txt"),ios::out);
    if (fout_pre && fout_out)
        cout << "~~~~"<<ROOT_DIR<<" file opened" << endl;
    else
        cout << "~~~~"<<ROOT_DIR<<" doesn't exist" << endl;

    /*** ROS subscribe initialization ***/
    ros::Subscriber sub_pcl = p_pre->lidar_type == AVIA ? \
        nh.subscribe(lid_topic, 200000, livox_pcl_cbk) : \
        nh.subscribe(lid_topic, 200000, standard_pcl_cbk);
    // IMU on its own callback queue + spinner thread: scan processing in the main
    // loop can no longer delay IMU intake, and the 200 Hz /Odometry_hf publisher
    // in imu_cbk keeps its cadence regardless of how long a scan update takes.
    // (fr-lio does the same with a dedicated executor thread; this is the ROS1 form.)
    ros::CallbackQueue imu_cb_queue;
    ros::NodeHandle nh_imu;
    nh_imu.setCallbackQueue(&imu_cb_queue);
    ros::Subscriber sub_imu = nh_imu.subscribe(imu_topic, 200000, imu_cbk);
    ros::AsyncSpinner imu_spinner(1, &imu_cb_queue);
    imu_spinner.start();
    ros::Publisher pubLaserCloudFull = nh.advertise<sensor_msgs::PointCloud2>
            ("/cloud_registered", 100000);
    ros::Publisher pubLaserCloudFull_body = nh.advertise<sensor_msgs::PointCloud2>
            ("/cloud_registered_body", 100000);
    ros::Publisher pubLaserCloudEffect = nh.advertise<sensor_msgs::PointCloud2>
            ("/cloud_effected", 100000);
    ros::Publisher pubLaserCloudMap = nh.advertise<sensor_msgs::PointCloud2>
            ("/Laser_map", 100000);
    ros::Publisher pubOdomAftMapped = nh.advertise<nav_msgs::Odometry> 
            ("/Odometry", 100000);
    ros::Publisher pubMavrosOdom = nh.advertise<nav_msgs::Odometry> 
            ("/mavros/odometry/out", 100000);
    ros::Publisher pubVisionPose = nh.advertise<geometry_msgs::PoseStamped>
            ("/mavros/vision_pose/pose", 100);
    ros::Publisher pubPath          = nh.advertise<nav_msgs::Path> 
            ("/path", 100000);
    ros::Publisher pubPriorMap      = nh.advertise<sensor_msgs::PointCloud2>
            ("prior_map", 1, true);
    if (hf_odom_en)
        pubOdomHf = nh.advertise<nav_msgs::Odometry>("/Odometry_hf", 100);
//------------------------------------------------------------------------------------------------------
    signal(SIGINT, SigHandle);
    ros::Rate rate(5000);
    bool status = ros::ok();
    while (status)
    {
        if (flg_exit) break;
        ros::spinOnce();
        if(sync_packages(Measures)) 
        {
            if (flg_first_scan)
            {
                first_lidar_time = Measures.lidar_beg_time;
                p_imu->first_lidar_time = first_lidar_time;
                flg_first_scan = false;
                continue;
            }

            double t0,t1,t2,t3,t4,t5,match_start, solve_start, svd_time;

            match_time = 0;
            kdtree_search_time = 0.0;
            solve_time = 0;
            solve_const_H_time = 0;
            svd_time   = 0;
            t0 = omp_get_wtime();

            p_imu->Process(Measures, kf, feats_undistort);
            // Relocalization pending: pin the IMU-only state while the drone is still.
            // Before state_point is taken -- the scan window is built from it.
            relevel_if_still(Measures);
            state_point = kf.get_x();
            reloc_pending_sample(Measures);
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;

            if (feats_undistort->empty() || (feats_undistort == NULL))
            {
                ROS_WARN("No point, skip this scan!\n");
                continue;
            }

            // EKF initialization is complete when INIT_TIME has passed AND ikdtree has been built
            flg_EKF_inited = ((Measures.lidar_beg_time - first_lidar_time) >= INIT_TIME && ikdtree_built) ? \
                            true : false;
            /*** Segment the map in lidar FOV ***/
            lasermap_fov_segment();

            /*** downsample the feature points in a scan ***/
            const double active_scan_leaf =
                (use_prior_map && !prior_map_build_done && prior_map_voxel_leaf > 1e-3)
                    ? prior_map_voxel_leaf
                    : filter_size_surf_min;
            downSizeFilterSurf.setLeafSize(active_scan_leaf, active_scan_leaf, active_scan_leaf);
            downSizeFilterSurf.setInputCloud(feats_undistort);
            downSizeFilterSurf.filter(*feats_down_body);
            t1 = omp_get_wtime();
            feats_down_size = feats_down_body->points.size();
            /*** initialize the map kdtree ***/
            if(ikdtree.Root_Node == nullptr)
            {
                if(feats_down_size > 5)
                {
                    ikdtree.set_downsample_param(filter_size_map_min);
                    feats_down_world->resize(feats_down_size);
                    for(int i = 0; i < feats_down_size; i++)
                    {
                        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
                    }

                    if (use_prior_map)
                    {
                        V3D p_C_F, v_C_F, w_C_F;
                        M3D R_C_F;
                        compute_fcu_pose_twist_in_cam_init(p_C_F, R_C_F, v_C_F, w_C_F);
                        // A material still re-level means the current window was built on
                        // the drifted state: drop it. The line below then re-anchors M at
                        // the corrected pose.
                        if (reloc_window_stale)
                        {
                            restart_prior_icp_window("relevel");
                            reloc_window_stale = false;
                        }
                        maybe_init_fcu_gravity_map(p_C_F, R_C_F);
                        if (!map_world_initialized)
                        {
                            ROS_WARN_THROTTLE(1.0, "Waiting FCU gravity initialization before prior-map ICP.");
                            continue;
                        }

                        if (!prior_icp_source_frozen)
                        {
                            if (prior_icp_window_start < 0.0)
                            {
                                prior_icp_window_start = Measures.lidar_beg_time;  // (re)accumulation window start
                                reloc_tot.windows++;
                                reloc_log.event("window_start", Measures.lidar_beg_time,
                                                RelocFields().integer("window", reloc_tot.windows));
                            }
                            for (const auto &pt_C : feats_down_world->points)
                            {
                                V3D p_C(pt_C.x, pt_C.y, pt_C.z);
                                V3D p_M = transform_cam_to_local_map(p_C);
                                PointType out = pt_C;
                                out.x = p_M(0);
                                out.y = p_M(1);
                                out.z = p_M(2);
                                init_feats_buffer_local->push_back(out);
                            }
                        }

                        if (prior_icp_window_start >= 0.0 && !prior_icp_source_frozen &&
                            (Measures.lidar_beg_time - prior_icp_window_start) >= INIT_TIME)
                        {
                            // Freeze only a window that clears the alignment gate. An
                            // undersized window frozen here would hit the min-points
                            // early return in try_align_prior_map_and_build_tree()
                            // forever (that path cannot advance the fail counter, so
                            // the refresh hatch below would never fire): keep the
                            // window open and let further scans grow it instead.
                            if ((int)init_feats_buffer_local->size() >= prior_icp_min_points)
                            {
                                *prior_icp_source_cloud = *init_feats_buffer_local;
                                prior_icp_source_frozen = true;
                                ROS_INFO("Prior-map ICP source frozen with %zu points from %.2f s window.",
                                         prior_icp_source_cloud->size(), INIT_TIME);
                                reloc_log.event("window_frozen", Measures.lidar_beg_time, RelocFields()
                                    .integer("window", reloc_tot.windows)
                                    .integer("points", (long)prior_icp_source_cloud->size())
                                    .num("span_s", Measures.lidar_beg_time - prior_icp_window_start));
                            }
                            else
                            {
                                ROS_WARN_THROTTLE(1.0,
                                                  "Prior-map ICP window has %zu < %d points after %.2f s; extending accumulation. "
                                                  "Move the drone away from close obstacles if this persists.",
                                                  init_feats_buffer_local->size(), prior_icp_min_points,
                                                  Measures.lidar_beg_time - prior_icp_window_start);
                                static int extend_logged_window = -1;   // once per window
                                if (extend_logged_window != reloc_tot.windows)
                                {
                                    extend_logged_window = reloc_tot.windows;
                                    reloc_log.event("window_extend", Measures.lidar_beg_time, RelocFields()
                                        .integer("window", reloc_tot.windows)
                                        .integer("points", (long)init_feats_buffer_local->size())
                                        .integer("needed", prior_icp_min_points));
                                }
                            }
                        }

                        if (prior_icp_source_frozen)
                        {
                            // Wall-clock throttle (see prior_align_max_hz). steady_clock, not
                            // ros::Time: this must not be perturbed by sim time or a clock step.
                            // The gap runs from the END of the last attempt: one attempt (BBS +
                            // KISS-Matcher) can outlast the gap itself, so timing it from the start
                            // would let the very next frame attempt again, back-to-back, with
                            // nothing drained in between. A new attempt also waits until the
                            // queued scans are consumed, so it never runs on stale data -- for at
                            // most kAlignMaxDeferS, so an overloaded node still retries. The first
                            // attempt is never delayed.
                            static std::chrono::steady_clock::time_point last_align_end{};
                            bool align_due = true;
                            if (prior_align_max_hz > 0.0 &&
                                last_align_end != std::chrono::steady_clock::time_point{})
                            {
                                const double since_s = std::chrono::duration<double>(
                                        std::chrono::steady_clock::now() - last_align_end).count();
                                size_t queued;
                                {
                                    lock_guard<mutex> lk(mtx_buffer);
                                    queued = lidar_buffer.size();
                                }
                                align_due = since_s >= 1.0 / prior_align_max_hz &&
                                            (queued <= 1 || since_s >= kAlignMaxDeferS);
                            }
                            if (align_due)
                            {
                                size_t queued_now;
                                {
                                    lock_guard<mutex> lk(mtx_buffer);
                                    queued_now = lidar_buffer.size();
                                }
                                reloc_att = RelocAttempt();
                                const auto t_attempt = std::chrono::steady_clock::now();
                                try_align_prior_map_and_build_tree();
                                last_align_end = std::chrono::steady_clock::now();
                                log_reloc_attempt(Measures.lidar_end_time, queued_now,
                                                  std::chrono::duration<double, std::milli>(last_align_end - t_attempt).count());
                            }
                            publish_prior_map_once(pubPriorMap);
                            if (!prior_map_build_done)
                            {
                                ROS_WARN_THROTTLE(1.0,
                                                  "Prior-map ICP pending... source_points=%zu target_points=%zu fails=%d last_still_relevel=%.1fs ago",
                                                  prior_icp_source_cloud->size(), prior_map_cloud->size(),
                                                  prior_icp_fail_count,
                                                  still_last_relevel_t >= 0.0 ? Measures.lidar_end_time - still_last_relevel_t : -1.0);
                                // The frozen scan is fixed, so repeated attempts give identical results.
                                // After enough failures, re-accumulate a fresh window so a moving/rotating
                                // drone can gather more distinctive geometry and break the ambiguity.
                                if (prior_use_bbs && bbs_refresh_after_fails > 0 &&
                                    prior_icp_fail_count >= bbs_refresh_after_fails)
                                {
                                    // Re-anchor the M frame at the CURRENT pose (p_C_F/R_C_F
                                    // computed above this same iteration) so the fresh window
                                    // does not inherit the old anchor's position offset. The
                                    // state's own velocity/tilt drift is handled separately, by
                                    // relevel_if_still() whenever the drone is still.
                                    restart_prior_icp_window("fails");
                                    maybe_init_fcu_gravity_map(p_C_F, R_C_F);
                                    ROS_WARN("[BBS] re-accumulating a fresh %.2fs scan window after repeated failures; move/rotate the drone, then hold it still for ~1 s so the IMU can re-level.",
                                             INIT_TIME);
                                }
                            }
                        }
                    }
                    else if (!ikdtree_built)
                    {
                        // During free-mapping initialization, collect frames then build.
                        *init_feats_buffer += *feats_down_world;
                        if ((Measures.lidar_beg_time - first_lidar_time) >= INIT_TIME &&
                            init_feats_buffer->points.size() > 5)
                        {
                            ROS_INFO("Initialization complete: Building ikdtree with %zu points from %.2f seconds of data",
                                     init_feats_buffer->points.size(), INIT_TIME);
                            ikdtree.Build(init_feats_buffer->points);
                            ikdtree_built = true;
                            init_feats_buffer->clear();
                        }
                    }
                }
                continue;
            }
            int featsFromMapNum = ikdtree.validnum();
            kdtree_size_st = ikdtree.size();
            
            // cout<<"[ mapping ]: In num: "<<feats_undistort->points.size()<<" downsamp "<<feats_down_size<<" Map num: "<<featsFromMapNum<<"effect num:"<<effct_feat_num<<endl;

            /*** ICP and iterated Kalman filter update ***/
            if (feats_down_size < 5)
            {
                ROS_WARN("No point, skip this scan!\n");
                continue;
            }
            
            normvec->resize(feats_down_size);
            feats_down_world->resize(feats_down_size);

            V3D ext_euler = SO3ToEuler(state_point.offset_R_L_I);
            fout_pre<<setw(20)<<Measures.lidar_beg_time - first_lidar_time<<" "<<euler_cur.transpose()<<" "<< state_point.pos.transpose()<<" "<<ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<< " " << state_point.vel.transpose() \
            <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<< endl;

            if(0) // If you need to see map point, change to "if(1)"
            {
                PointVector ().swap(ikdtree.PCL_Storage);
                ikdtree.flatten(ikdtree.Root_Node, ikdtree.PCL_Storage, NOT_RECORD);
                featsFromMap->clear();
                featsFromMap->points = ikdtree.PCL_Storage;
            }

            pointSearchInd_surf.resize(feats_down_size);
            Nearest_Points.resize(feats_down_size);
            int  rematch_num = 0;
            bool nearest_search_en = true; //

            t2 = omp_get_wtime();
            
            /*** iterated state estimation ***/
            double t_update_start = omp_get_wtime();
            double solve_H_time = 0;
            kf.update_iterated_dyn_share_modified(LASER_POINT_COV, solve_H_time);
            state_point = kf.get_x();
            euler_cur = SO3ToEuler(state_point.rot);
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;
            geoQuat.x = state_point.rot.coeffs()[0];
            geoQuat.y = state_point.rot.coeffs()[1];
            geoQuat.z = state_point.rot.coeffs()[2];
            geoQuat.w = state_point.rot.coeffs()[3];

            double t_update_end = omp_get_wtime();

            /*** FCU gravity world frame: explicit init before anything consumes it ***/
            // map_world_initialized gates /Odometry, /mavros/vision_pose/pose and the
            // /Odometry_hf anchor (refresh_hf_anchor). Until now it was only ever set as
            // a side effect of publish_path / publish_frame_world, i.e. of path_en,
            // scan_publish_en and pcd_save_en: with all three off, non-prior-map mode
            // never published any odometry at all. In prior-map mode the init already
            // ran in the relocalization branch above and this is a no-op.
            // IMU init is complete here (an uninitialized IMU leaves feats_undistort
            // empty and the scan is skipped above), so state_point.grav is the
            // estimated gravity and not the S2 default (0,0,G), which the norm check
            // inside maybe_init_fcu_gravity_map cannot tell apart.
            {
                V3D p_C_F, v_C_F, w_C_F;
                M3D R_C_F;
                compute_fcu_pose_twist_in_cam_init(p_C_F, R_C_F, v_C_F, w_C_F);
                maybe_init_fcu_gravity_map(p_C_F, R_C_F);
            }

            /******* Publish odometry *******/
            publish_odometry(pubOdomAftMapped);
            // publish_mavros_odometry(pubMavrosOdom);  // disabled: ODOMETRY msg fuses velocity and dominates vision_pose, causing EKF2 health failure
            publish_mavros_vision_pose(pubVisionPose);
            // Hand the corrected state to the 200 Hz IMU-propagation path. The FCU
            // gravity-map init above has already run for this scan, so the anchor is
            // valid from the very first published /Odometry on.
            if (hf_odom_en) refresh_hf_anchor();
            reloc_track_sample(lidar_end_time);

            /*** add the feature points to map kdtree ***/
            t3 = omp_get_wtime();
            map_incremental();
            t5 = omp_get_wtime();
            
            /******* Publish points *******/
            if (path_en)                         publish_path(pubPath);
            if (scan_pub_en || pcd_save_en)      publish_frame_world(pubLaserCloudFull);
            if (scan_pub_en && scan_body_pub_en) publish_frame_body(pubLaserCloudFull_body);
            // publish_effect_world(pubLaserCloudEffect);
            // publish_map(pubLaserCloudMap);

            /*** Debug variables ***/
            if (runtime_pos_log)
            {
                frame_num ++;
                kdtree_size_end = ikdtree.size();
                double t_preprocess = t1 - t0;      // IMU + Downsample
                double t_match = t2 - t1;            // Search start
                double t_update = t_update_end - t_update_start;  // EKF update
                double t_incremental = t3 - t1;     // Wait for kdtree
                double t_map_add = t5 - t3;         // Map incremental add
                double t_publish = omp_get_wtime() - t5;  // Publish
                
                aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t5 - t0) / frame_num;
                aver_time_icp = aver_time_icp * (frame_num - 1)/frame_num + (t_update_end - t_update_start) / frame_num;
                aver_time_match = aver_time_match * (frame_num - 1)/frame_num + (match_time)/frame_num;
                aver_time_incre = aver_time_incre * (frame_num - 1)/frame_num + (kdtree_incremental_time)/frame_num;
                aver_time_solve = aver_time_solve * (frame_num - 1)/frame_num + (solve_time + solve_H_time)/frame_num;
                aver_time_const_H_time = aver_time_const_H_time * (frame_num - 1)/frame_num + solve_time / frame_num;
                T1[time_log_counter] = Measures.lidar_beg_time;
                s_plot[time_log_counter] = t5 - t0;
                s_plot2[time_log_counter] = feats_undistort->points.size();
                s_plot3[time_log_counter] = kdtree_incremental_time;
                s_plot4[time_log_counter] = kdtree_search_time;
                s_plot5[time_log_counter] = kdtree_delete_counter;
                s_plot6[time_log_counter] = kdtree_delete_time;
                s_plot7[time_log_counter] = kdtree_size_st;
                s_plot8[time_log_counter] = kdtree_size_end;
                s_plot9[time_log_counter] = aver_time_consu;
                s_plot10[time_log_counter] = add_point_size;
                time_log_counter ++;
                printf("[ mapping ]: time: IMU + Map + Input Downsample: %0.6f ave match: %0.6f ave solve: %0.6f  ave ICP: %0.6f  map incre: %0.6f ave total: %0.6f icp: %0.6f construct H: %0.6f \n",t1-t0,aver_time_match,aver_time_solve,t3-t1,t5-t3,aver_time_consu,aver_time_icp, aver_time_const_H_time);
                
                // Detailed timing breakdown
                printf("\033[92m=== Detailed FAST-LIO Timing ===\033[0m\n");
                printf("  Preprocess:      %8.4f ms  (IMU + Downsample)\n", t_preprocess * 1000);
                printf("  Match + Update:  %8.4f ms  (ICP iterations)\n", t_update * 1000);
                printf("  Map Incremental: %8.4f ms  (Add to kdtree)\n", t_map_add * 1000);
                printf("  Publish:         %8.4f ms  (Output)\n", t_publish * 1000);
                printf("  Total:           %8.4f ms  (All stages)\n", (t5 - t0 + t_publish) * 1000);
                printf("  Points: undistort=%d, downsampled=%d, effective=%d, map_size=%d\n", 
                       (int)feats_undistort->points.size(), (int)feats_down_size, effct_feat_num, kdtree_size_end);
                printf("  KDtree: add=%d, search_time=%.4f ms, delete_time=%.4f ms\n", 
                       add_point_size, kdtree_search_time * 1000, kdtree_delete_time * 1000);
                printf("  Solve: match_time=%.4f ms, solve_time=%.4f ms, solve_H_time=%.4f ms\n", 
                       match_time * 1000, solve_time * 1000, solve_H_time * 1000);
                printf("\033[92m================================\033[0m\n");
                
                ext_euler = SO3ToEuler(state_point.offset_R_L_I);
                fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << state_point.pos.transpose()<< " " << ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<<" "<< state_point.vel.transpose() \
                <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<<" "<<feats_undistort->points.size()<<endl;
                dump_lio_state_to_log(fp);
            }
        }

        status = ros::ok();
        rate.sleep();
    }

    reloc_log.event("end", lidar_end_time, RelocFields()
        .boolean("locked", prior_map_build_done)
        .num("lock_after_s", (reloc_tot.t_lock >= 0.0 && reloc_tot.t_imu_ready >= 0.0)
                                 ? reloc_tot.t_lock - reloc_tot.t_imu_ready : -1.0)
        .integer("attempts", reloc_tot.attempts).integer("windows", reloc_tot.windows)
        .integer("relevels", reloc_tot.relevels));

    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. pcd save will largely influence the real-time performences **/
    if (pcl_wait_save->size() > 0 && pcd_save_en)
    {
        string file_name = string("scans.pcd");
        string all_points_dir(string(string(ROOT_DIR) + "PCD/") + file_name);
        pcl::PCDWriter pcd_writer;
        cout << "current scan saved to /PCD/" << file_name<<endl;
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
    }

    fout_out.close();
    fout_pre.close();

    if (runtime_pos_log)
    {
        vector<double> t, s_vec, s_vec2, s_vec3, s_vec4, s_vec5, s_vec6, s_vec7;    
        FILE *fp2;
        string log_dir = root_dir + "/Log/fast_lio_time_log.csv";
        fp2 = fopen(log_dir.c_str(),"w");
        fprintf(fp2,"time_stamp, total time, scan point size, incremental time, search time, delete size, delete time, tree size st, tree size end, add point size, preprocess time\n");
        for (int i = 0;i<time_log_counter; i++){
            fprintf(fp2,"%0.8f,%0.8f,%d,%0.8f,%0.8f,%d,%0.8f,%d,%d,%d,%0.8f\n",T1[i],s_plot[i],int(s_plot2[i]),s_plot3[i],s_plot4[i],int(s_plot5[i]),s_plot6[i],int(s_plot7[i]),int(s_plot8[i]), int(s_plot10[i]), s_plot11[i]);
            t.push_back(T1[i]);
            s_vec.push_back(s_plot9[i]);
            s_vec2.push_back(s_plot3[i] + s_plot6[i]);
            s_vec3.push_back(s_plot4[i]);
            s_vec5.push_back(s_plot[i]);
        }
        fclose(fp2);
    }

    return 0;
}
