#!/bin/bash
# 4x4 ArUco detector on the DECXIN USB camera (aruco_detect.py), pinned to core 3, low priority.
#   aruco.sh [options]        run in foreground (Ctrl-C to stop)
#   aruco.sh bg [options]     run in background, output in /tmp/aruco.log
#   aruco.sh stop | status | log
# Common options: --bits 4|5  --dict 50|100|250|1000  --rate 15  --scale 1|2|4  --ros  --log FILE.csv
#                 --record FILE.mjpg  --size 0.15 (pose, marker side m; calib ~/calib/decxin_cam_1280x800.yaml)   (-h for all)
# The camera can only be opened once: stop cam.sh first (use --record instead to keep video).
S="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY=$HOME/aruco_venv/bin/python; PIDF=/tmp/aruco.pid; LOG=/tmp/aruco.log

running() { [ -f $PIDF ] && kill -0 "$(cat $PIDF)" 2>/dev/null; }

case "$1" in
  stop) if running; then kill -INT "$(cat $PIDF)"; sleep 1; running && kill "$(cat $PIDF)"; echo "aruco stopped"
        else echo "aruco: not running"; fi; rm -f $PIDF; exit 0 ;;
  status) running && echo "aruco RUNNING pid $(cat $PIDF)" || echo "aruco: not running"; tail -3 $LOG 2>/dev/null; exit 0 ;;
  log) exec tail -f $LOG ;;
esac

running && { echo "aruco: already running (aruco.sh stop)"; exit 1; }
[ -f /tmp/cam_rec.pid ] && kill -0 "$(cat /tmp/cam_rec.pid)" 2>/dev/null && \
  { echo "aruco: cam.sh is recording and holds the camera; 'cam.sh stop' first or use --record"; exit 1; }
[ -x $PY ] || { echo "aruco: $PY missing (venv with opencv-python-headless)"; exit 1; }

# ROS only if asked (sourcing ROS costs nothing at runtime, but keep the plain path minimal)
if [[ " $* " == *" --ros "* ]]; then source /opt/ros/jazzy/setup.bash; fi
export OMP_NUM_THREADS=1 OPENCV_FOR_THREADS_NUM=1

if [ "$1" = "bg" ]; then
  shift
  nohup taskset -c 3 nice -n 5 $PY -u $S/aruco_detect.py "$@" > $LOG 2>&1 &
  echo $! > $PIDF; sleep 2
  running && { echo "aruco running in background (pid $(cat $PIDF)), log: aruco.sh log"; tail -2 $LOG; } \
          || { echo "aruco failed:"; tail -5 $LOG; rm -f $PIDF; exit 1; }
else
  exec taskset -c 3 nice -n 5 $PY -u $S/aruco_detect.py "$@"
fi
