#!/bin/bash
# Bench vibration tests for the pi2 lidar mount (passive: reads the lidar and FCU IMU topics, never commands anything).
#   bench <label> [--duration S]      record, e.g. bench tap_old ; bench m1_sweep    (Ctrl-C stops and saves)
#   bench an tap <files...>           tap-test analysis, e.g. bench an tap ~/calib/bench/*tap_old*.npz ~/calib/bench/*tap_new*.npz
#   bench an run <files...>           motor-test analysis
#   bench ls                          list recordings
# Needs the lidar driver running (lio). Recordings go to ~/calib/bench/. Procedure: analysis/pi2_lidar_mount/bench/README.md on the PC.
S=$HOME/swarm_ws/scripts
case "$1" in
    an) shift; exec python3 $S/bench_an.py "$@" ;;
    ls) ls -lt $HOME/calib/bench/ 2>/dev/null | head -30 ;;
    ""|-h|--help) sed -n '2,7p' "$0" ;;
    *) source /opt/ros/jazzy/setup.bash; exec python3 $S/bench_rec.py "$@" ;;
esac
