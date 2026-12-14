#!/bin/bash
# LiDAR + FAST-LIO, as aeromaze lio.sh, but WITHOUT the prior map (SAFMC: the map origin is where
# FAST-LIO starts, so keep the drone still on its start spot) and without killing roscore (mavros
# runs on it, from roslaunch_autostart.service).
#   lio.sh        perf.sh on, Livox driver (core 1, FIFO 80), FAST-LIO (cores 4-6, FIFO 50); waits
#                 for /Odometry_hf. Exit 1 if it does not come.
#   lio.sh stop
source "$(dirname "${BASH_SOURCE[0]}")/common.sh" || exit 1
LIVOX="^\S*/livox_ros_driver2_node"
FLIO="^\S*/fast_lio/fastlio_mapping"

stop() {
    kill_nodes /laserMapping /livox_lidar_publisher2
    stop_procs "^\S*python3 \S*/roslaunch fast_lio" "^\S*python3 \S*/roslaunch livox_ros_driver2" "$FLIO" "$LIVOX"
}
[ "$1" = "stop" ] && { stop; echo "[lio] stopped"; exit 0; }

need_master lio || exit 1
"$U/perf.sh" on || exit 1
stop                                         # a leftover driver would hold the LiDAR's ports

# rosmaster and rosout on core 0, as aeromaze's roscore (taskset -a: every thread). byebye.sh undoes it.
for p in $(pgrep -f "^\S*python3 \S*/rosmaster --core") $(pgrep -x rosout); do taskset -a -cp 0 "$p" > /dev/null; done

# FAST-LIO fopen()s Log/pos_log.txt and segfaults without the folder (it is in .gitignore).
mkdir -p "$WS/src/FAST_LIO/Log"
LIO_HZ=$(yq -r .lio_hz "$DRONE_CONFIG" 2>/dev/null); [[ "$LIO_HZ" =~ ^[0-9.]+$ ]] || LIO_HZ=100.0

echo "[lio] Livox driver (CPU 1, $LIO_HZ Hz)..."
bg livox_driver.log 1 roslaunch livox_ros_driver2 msg_MID360.launch publish_freq:=$LIO_HZ
sleep 2
echo "[lio] FAST-LIO without the prior map (CPU 4-6)..."
bg fast_lio.log 4,5,6 roslaunch fast_lio mapping_mid360_noprior.launch

L=$(wait_pid "$LIVOX" 15) || { echo "[lio] FAILED: Livox driver did not start, see $LOGDIR/livox_driver.log" >&2; exit 1; }
F=$(wait_pid "$FLIO" 15) || { echo "[lio] FAILED: FAST-LIO did not start, see $LOGDIR/fast_lio.log" >&2; exit 1; }
sleep 2                                      # let the OpenMP / ikd-tree threads be created first
rt_all "$L" 80 "Livox driver"
rt_all "$F" 50 "FAST-LIO"

if timeout 20 rostopic echo -n 1 /Odometry_hf > /dev/null 2>&1; then
    echo "[lio] up: /Odometry_hf is published. Logs: $LOGDIR/livox_driver.log, $LOGDIR/fast_lio.log"
else
    echo "[lio] FAILED: no /Odometry_hf within 20 s (LiDAR powered and on 192.168.1.x?), see $LOGDIR/fast_lio.log" >&2
    exit 1
fi
