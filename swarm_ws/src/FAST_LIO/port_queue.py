"""Deep subscription queues so no IMU sample / scan is ever dropped while the single-threaded node
is busy. Upstream: IMU depth 10 (= 50 ms at 200 Hz), Livox depth 20. When the node drains a
backlog of scans (port_drain.py) or a scan takes long, IMU samples beyond 10 were silently dropped
(KEEP_LAST), which broke IMU integration (bench 2026-11-19: map frame init at roll 6.7 deg instead
of -1.9, 23 cm z jump, and one run diverged to z -12 m). Depth 2000 IMU (10 s), 200 scans (2 s).
Usage: python3 port_queue.py <path/to/laserMapping.cpp>
"""
import sys

path = sys.argv[1]
src = open(path).read()
if 'AEROMAZE_QUEUE_FIX' in src:
    sys.exit('already patched')
edits = [
    ('create_subscription<livox_ros_driver2::msg::CustomMsg>(lid_topic, 20, livox_pcl_cbk);',
     'create_subscription<livox_ros_driver2::msg::CustomMsg>(lid_topic, 200, livox_pcl_cbk);  // AEROMAZE_QUEUE_FIX: was 20'),
    ('create_subscription<sensor_msgs::msg::Imu>(imu_topic, 10, imu_cbk);',
     'create_subscription<sensor_msgs::msg::Imu>(imu_topic, 2000, imu_cbk);  // AEROMAZE_QUEUE_FIX: was 10'),
]
for old, new in edits:
    if src.count(old) != 1:
        sys.exit(f'anchor not found: {old}')
    src = src.replace(old, new)
open(path, 'w').write(src)
print('patched', path)
