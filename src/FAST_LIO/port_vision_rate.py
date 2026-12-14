"""Rate-cap /mavros/vision_pose/pose (publish.vision_pose_max_hz, default 30; <= 0 = every scan).

ROS 2 mavros on the Pi 5 spends ~0.35 % of a core per vision pose/s: at 100 Hz (every scan,
aeromaze) mavros went 17 % -> 53 % of a core (measured 2026-11-19). PX4 EKF2 needs ~30-50 Hz.
/Odometry and /Odometry_hf are unaffected. Apply after port_fcu.py.
Usage: python3 port_vision_rate.py <path/to/laserMapping.cpp>
"""
import re
import sys

path = sys.argv[1]
blank = re.compile(r'^[ \t]+$', re.M)
src = blank.sub('', open(path).read())
if 'AEROMAZE_VISION_RATE' in src:
    sys.exit('already patched')


def sub(old, new):
    global src
    old = blank.sub('', old)
    if src.count(old) != 1:
        sys.exit(f'anchor found {src.count(old)} times:\n{old[:160]}')
    src = src.replace(old, new)


sub('''bool           fixed_odom_cov_en = true, vision_pose_en = true;
''', '''bool           fixed_odom_cov_en = true, vision_pose_en = true;
double         vision_pose_max_hz = 30.0;   // AEROMAZE_VISION_RATE: <= 0 = every scan
''')
sub('''    if (!map_world_initialized) return;
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = get_ros_time(lidar_end_time);''', '''    if (!map_world_initialized) return;
    // AEROMAZE_VISION_RATE: skip scans until 1/vision_pose_max_hz has passed, minus 5 ms (half a
    // 100 Hz scan) so stamp jitter cannot push it one scan later. 100 Hz scans + 30 Hz cap = every
    // 3rd scan (33 Hz); 10 Hz scans = every scan. (Old 0.9/max_hz: 30 ms = exactly 3 scans, so
    // jitter often gave every 4th scan, 28 Hz measured 2026-11-20.)
    static double last_pub = -1.0;
    if (vision_pose_max_hz > 0.0 && last_pub > 0.0 &&
        lidar_end_time - last_pub < 1.0 / vision_pose_max_hz - 0.005) return;
    last_pub = lidar_end_time;
    geometry_msgs::msg::PoseStamped msg;
    msg.header.stamp = get_ros_time(lidar_end_time);''')
sub('''        this->declare_parameter<bool>("publish.vision_pose_en", true);
''', '''        this->declare_parameter<bool>("publish.vision_pose_en", true);
        this->declare_parameter<double>("publish.vision_pose_max_hz", 30.0);   // AEROMAZE_VISION_RATE
''')
sub('''        this->get_parameter("publish.vision_pose_en", vision_pose_en);
''', '''        this->get_parameter("publish.vision_pose_en", vision_pose_en);
        this->get_parameter("publish.vision_pose_max_hz", vision_pose_max_hz);   // AEROMAZE_VISION_RATE
''')
open(path, 'w').write(src)
print('patched', path)
