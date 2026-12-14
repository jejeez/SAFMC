#!/bin/bash
# Start px4ctrl (ROS 2) on the Pi 5 drone. ROS 2 counterpart of aeromaze utils/super_setup/fsm.sh.
#   fsm.sh          start (needs px4.sh running; waits for RC before the control loop starts)
#   fsm.sh stop
# Exit 1 if refused by the frame interlock below, or if px4ctrl_node did not start.
# Cores: 0 = IRQs + mavros + px4ctrl, 1 = Livox driver, 2-3 = FAST-LIO (see lio.sh / px4.sh).
# RT: FIFO 70, as aeromaze (px4ctrl 70 > FAST-LIO 50). Its loop sleeps between 200 Hz ticks,
# so FIFO does not make it spin; it only stops mavros from delaying a tick.
#
# SAFETY INTERLOCK (2026-11-20): px4ctrl must not fly while FAST-LIO runs with
# mapping.transform_to_fcu_frame: false. Then /Odometry_hf carries the LIDAR attitude (mount pitched
# ~19 deg) and px4ctrl controller.cpp:475 (u.q = imu.q * odom.q.inverse() * desired) puts that tilt
# into the attitude setpoint. fsm.sh refuses in that case unless PX4CTRL_ALLOW_LIDAR_FRAME=1 is set,
# which is ONLY for the props-off RC test. takeoff.sh has the same check and no override.
WS=$HOME/swarm_ws
LOGDIR=$HOME/ros_log
mkdir -p "$LOGDIR"
LIO_YAML=$WS/src/FAST_LIO/config/mid360l_pi.yaml   # the config lio.sh passes

stop_fsm() {
    pkill -INT -f "[p]x4ctrl/px4ctrl_node"; sleep 1
    pkill -9 -f "[p]x4ctrl/px4ctrl_node"; pkill -9 -f "[r]os2 launch px4ctrl"
}
if [ "$1" = "stop" ]; then stop_fsm; echo "px4ctrl stopped"; exit 0; fi

source /opt/ros/jazzy/setup.bash
source $WS/install/setup.bash

# Sets LIO_FCU_FRAME (true|false|unknown) and LIO_FCU_SRC. Running node first, else the yaml.
read_lio_fcu_frame() {
    local out v
    LIO_FCU_FRAME=unknown
    if pgrep -f "[f]ast_lio/fastlio_mapping" > /dev/null; then
        LIO_FCU_SRC="running node /laser_mapping"
        out=$(timeout 20 ros2 param get /laser_mapping mapping.transform_to_fcu_frame 2>&1)
        case "$out" in
            *"Boolean value is: True"*)  LIO_FCU_FRAME=true ;;
            *"Boolean value is: False"*) LIO_FCU_FRAME=false ;;
        esac
    else
        LIO_FCU_SRC="$LIO_YAML (FAST-LIO not running)"
        v=$(grep -m1 -E '^[[:space:]]*transform_to_fcu_frame:' "$LIO_YAML" 2>/dev/null \
            | sed 's/#.*//;s/.*://;s/[[:space:]]//g' | tr 'A-Z' 'a-z')
        case "$v" in true|false) LIO_FCU_FRAME=$v ;; esac
    fi
}
read_lio_fcu_frame
if [ "$LIO_FCU_FRAME" != "true" ]; then
    if [ "${PX4CTRL_ALLOW_LIDAR_FRAME:-0}" = "1" ]; then
        echo "##########################################################################"
        echo "## WARNING: PX4CTRL_ALLOW_LIDAR_FRAME=1 - INTERLOCK OVERRIDDEN"
        echo "## mapping.transform_to_fcu_frame = $LIO_FCU_FRAME ($LIO_FCU_SRC)"
        echo "## px4ctrl would command ~19 deg of EXTRA PITCH (lidar mount tilt) in auto hover."
        echo "## PROPS OFF ONLY (RC / AUTO_HOVER bench test). Do NOT arm with props on."
        echo "##########################################################################"
    else
        echo "[fsm] REFUSED: FAST-LIO mapping.transform_to_fcu_frame = $LIO_FCU_FRAME ($LIO_FCU_SRC)." >&2
        echo "[fsm]   With it off, /Odometry_hf is the LIDAR attitude (~19 deg pitch) and px4ctrl" >&2
        echo "[fsm]   (controller.cpp:475) would put that tilt into the attitude setpoint." >&2
        echo "[fsm]   Fix: do the lidar->FCU extrinsic calibration, set transform_to_fcu_frame: true in" >&2
        echo "[fsm]   $LIO_YAML, restart lio.sh. Props-off RC test only: PX4CTRL_ALLOW_LIDAR_FRAME=1 fsm.sh" >&2
        exit 1
    fi
fi

stop_fsm 2>/dev/null

taskset -c 0 setsid ros2 launch px4ctrl run_ctrl.launch.py > $LOGDIR/fsm.log 2>&1 &

PID=""
for i in $(seq 15); do
    sleep 1
    PID=$(pgrep -n -f "[p]x4ctrl/px4ctrl_node") && break
done
sleep 1
if [ -n "$PID" ] && kill -0 "$PID" 2>/dev/null; then
    for tid in $(ls /proc/$PID/task 2>/dev/null); do sudo chrt -f -p 70 "$tid" 2>/dev/null; done
    echo "[fsm] px4ctrl (PID $PID) -> CPU 0, FIFO 70, $(ls /proc/$PID/task | wc -l) threads. Log: $LOGDIR/fsm.log"
else
    echo "[fsm] ERROR: px4ctrl_node not running - see $LOGDIR/fsm.log" >&2
    exit 1
fi
