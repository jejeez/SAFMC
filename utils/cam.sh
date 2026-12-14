#!/bin/bash
# ArUco tag detector (aruco_detect.py, main's 4x4 detector ported to ROS 1) on the DCXIN camera,
# core 7 as aeromaze's camera stack. It opens the camera itself (MJPG, decoded only for the frames
# it checks: no usb_cam). /aruco/detections (std_msgs/String JSON) on every processed frame, also
# with no tag in view: fsm_safmc_swarm's camera heartbeat.
#   cam.sh [aruco_detect.py options]   start; waits up to 20 s for the first message
#                                      (e.g. --bits 5, --dict 50, --rate 15, --scale 2; -h for all)
#   cam.sh stop
# The camera can be opened by one process only: no usb_cam, YOLO marker_detection or gstreamer
# recording (aeromaze cam.sh) at the same time.
source "$(dirname "${BASH_SOURCE[0]}")/common.sh" || exit 1
DET="^\S*python3 -u $U/aruco_detect.py"

stop() {
    kill_nodes /aruco_detect
    stop_procs "$DET"
}
[ "$1" = "stop" ] && { stop; echo "[cam] stopped"; exit 0; }

need_master cam || exit 1
stop
DEV=/dev/v4l/by-id/usb-DCXIN_DCXIN_Camera_01.00.000-video-index0
[ -e "$DEV" ] || { echo "[cam] FAILED: $DEV not found (camera unplugged?)" >&2; exit 1; }
if pgrep -f "^\S*/usb_cam_node|marker_detection_node.py|^\S*gst-launch-1.0 .*v4l2src" > /dev/null; then
    echo "[cam] FAILED: another program holds the camera (usb_cam, YOLO detector or gstreamer): stop it first" >&2
    exit 1
fi

echo "[cam] ArUco detector (CPU 7)..."
# OpenCV single-threaded (as main's aruco.sh)
OMP_NUM_THREADS=1 OPENCV_FOR_THREADS_NUM=1 bg cam.log 7 python3 -u "$U/aruco_detect.py" --ros --quiet "$@"
wait_pid "$DET" 10 > /dev/null || { echo "[cam] FAILED: detector did not start, see $LOGDIR/cam.log" >&2; exit 1; }
if timeout 20 rostopic echo -n 1 /aruco/detections > /dev/null 2>&1; then
    echo "[cam] up: $(grep -m1 '^aruco:' "$LOGDIR/cam.log" | sed 's/^aruco: //'). Log: $LOGDIR/cam.log"
else
    echo "[cam] FAILED: no /aruco/detections within 20 s, see $LOGDIR/cam.log" >&2
    exit 1
fi
