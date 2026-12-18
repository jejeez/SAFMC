#!/bin/bash
# Start mavros (ROS 2) to the NxtPX4 on the Pi 5 drone. ROS 2 counterpart of aeromaze
# utils/super_setup/px4.sh (+ the 200 Hz IMU that aeromaze sets via extras.txt on the FCU SD card).
#   px4.sh            start (exit 1 if no FCU heartbeat after one retry)
#   px4.sh stop
#   px4.sh check      only run the MAVROS_IMPL checks below (starts and stops nothing)
# Env overrides: FCU_URL, GCS_URL (default udp://:14550@ - QGC: add a UDP link to <pi-ip>:14550),
#                TGT_SYSTEM (2), IMU_HZ (200),
#                MAVROS_IMPL: apt (default) = /opt/ros/jazzy mavros 2.16 (MultiThreadedExecutor);
#                  events = ~/mavros_ws overlay (2.16.0 source built with -DMAVROS_FORCE_EVENTS_CBG=ON)
#                  running rclcpp EventsCBGExecutor (MAVROS_EXECUTOR_TYPE=events). Trial 2026-11-23.
#                  It refuses to start (exit 1) unless: build.sh's stamp exists (= last build finished),
#                  the apt versions the overlay was built against are unchanged, `ros2 pkg prefix`
#                  resolves mavros + mavros_extras to the overlay, and (after start) the log shows
#                  EventsCBGExecutor for both executors. Docs: mavros_events/README.md.
WS=$HOME/swarm_ws
LOGDIR=$HOME/ros_log
mkdir -p "$LOGDIR"
FCU_URL=${FCU_URL:-/dev/serial/by-id/usb-Matek_HKUST_UAV_NxtPX4_0-if00:921600}
GCS_URL=${GCS_URL:-udp://:14550@}
TGT_SYSTEM=${TGT_SYSTEM:-2}  # pi2 new FCU MAV_SYS_ID 2 (2026-12-09); was 1
IMU_HZ=${IMU_HZ:-200}
FCU_DEV=${FCU_URL%:*}           # serial device without the :baud suffix

stop_all() {
    pkill -INT -f "[m]avros/mavros_node"; sleep 1
    pkill -9 -f "[m]avros/mavros_node"; pkill -9 -f "[r]os2 launch mavros"
}
if [ "$1" = "stop" ]; then stop_all; echo "px4 (mavros) stopped"; exit 0; fi

source /opt/ros/jazzy/setup.bash
MAVROS_IMPL=${MAVROS_IMPL:-apt}
case "$MAVROS_IMPL" in
    apt) unset MAVROS_EXECUTOR_TYPE ;;
    events)
        # Same list and format as ~/mavros_ws/build.sh writes into the stamp. The overlay links these
        # apt packages, so an apt upgrade of any of them needs a rebuild (2026-11-23 review, finding 4).
        apt_versions() {
            dpkg-query -W -f='${Package} ${Version}\n' ros-jazzy-rclcpp ros-jazzy-mavros-msgs \
                ros-jazzy-libmavconn ros-jazzy-mavlink 2>&1
        }
        fail() { echo "[px4] ERROR (MAVROS_IMPL=events): $*" >&2; echo "[px4]   Rebuild: ~/mavros_ws/build.sh, or run without MAVROS_IMPL for apt mavros." >&2; exit 1; }
        MWS=$HOME/mavros_ws/install
        STAMP=$MWS/apt_versions.txt
        [ -f "$MWS/setup.bash" ] || fail "$MWS/setup.bash is missing (overlay not built)"
        # build.sh deletes the stamp first and writes it only after a complete build, so a missing
        # stamp means the last build failed or was interrupted (a partial install still has setup.bash).
        [ -f "$STAMP" ] || fail "$STAMP is missing (last build.sh failed or did not finish)"
        if [ "$(apt_versions)" != "$(cat "$STAMP")" ]; then
            diff <(cat "$STAMP") <(apt_versions) | sed 's/^/[px4]   /' >&2
            fail "apt packages changed since the overlay was built (< built against, > installed now)"
        fi
        source "$MWS/setup.bash"
        for pkg in mavros mavros_extras; do
            pre=$(ros2 pkg prefix $pkg 2>/dev/null)
            [ "$pre" = "$MWS/$pkg" ] || fail "$pkg resolves to '$pre', not $MWS/$pkg"
        done
        export MAVROS_EXECUTOR_TYPE=events ;;
    *) echo "[px4] ERROR: MAVROS_IMPL must be apt or events (got '$MAVROS_IMPL')" >&2; exit 1 ;;
esac
echo "[px4] mavros: $MAVROS_IMPL ($(ros2 pkg prefix mavros))"
if [ "$1" = "check" ]; then echo "[px4] check OK"; exit 0; fi
stop_all 2>/dev/null; sleep 1

# UNVERIFIED precaution (2026-11-20): the first mavros start after a Pi boot once got no RX at all
# ("TX queue overflow", no HEARTBEAT) while the FCU was streaming; the 2nd start was fine. A fresh
# tty may still be in cooked/echo mode on first open, so force raw mode before mavros opens it.
# Not proven to be the cause; the long heartbeat wait below is the real safety net.
if [ -e "$FCU_DEV" ]; then
    stty -F "$FCU_DEV" raw -echo 2>/dev/null || echo "[px4] WARNING: stty raw on $FCU_DEV failed"
else
    echo "[px4] WARNING: $FCU_DEV not found (FCU USB unplugged?)"
fi

# Core 0 (system + eth0 IRQs). Keep mavros OFF core 1: the Livox driver there stamps IMU/points with
# host receive time (no PTP), and mavros load on its core jittered those stamps enough to break
# FAST-LIO start-up (bench 2026-11-19: 1 of 5 starts diverged with mavros on core 1).
start_mavros() {
    echo "Starting mavros: $FCU_URL, GCS $GCS_URL, sysid $TGT_SYSTEM (core 0)..."
    taskset -c 0 setsid ros2 launch mavros node.launch fcu_url:=$FCU_URL gcs_url:=$GCS_URL \
        tgt_system:=$TGT_SYSTEM tgt_component:=1 \
        pluginlists_yaml:=$WS/config/mavros/px4_pluginlists_pi.yaml \
        config_yaml:=/opt/ros/jazzy/share/mavros/launch/px4_config.yaml > $LOGDIR/px4.log 2>&1 &
}
# Wait for the FCU heartbeat (up to HB_TIMEOUT s). Returns 0 once mavros logged it.
# 2026-11-20: right after power-up the FCU does not read its USB port for ~1-2 min (mavros logs
# "TX queue overflow" meanwhile). The old 20 s wait + mavros restart gave up although the 2nd mavros
# got the HEARTBEAT 59 s after it started. Restarting does not help, so wait on one mavros instead.
HB_TIMEOUT=${PX4_HB_TIMEOUT:-90}
wait_heartbeat() {
    for i in $(seq $HB_TIMEOUT); do
        sleep 1
        grep -q "CON: Got HEARTBEAT" $LOGDIR/px4.log 2>/dev/null && { echo "[px4] heartbeat after ${i} s"; return 0; }
        [ $((i % 15)) -eq 0 ] && echo "[px4] waiting for FCU heartbeat... ${i}/${HB_TIMEOUT} s (FCU still booting after power-up?)"
    done
    return 1
}
# The events overlay must log EventsCBGExecutor for BOTH executors (main container, threads 2, and UAS
# plugins, threads 4; both are created before the heartbeat). Otherwise it fell back to the
# MultiThreadedExecutor (85 % of a core, core 0 saturated), so it is FATAL rather than a warning
# (2026-11-23 review, finding 2): autolaunch must not silently come up on MT.
check_executor() {
    [ "$MAVROS_IMPL" = events ] || return 0
    n=$(grep -c "Using EventsCBGExecutor" $LOGDIR/px4.log)
    if [ "$n" -ge 2 ]; then
        grep -o "Using EventsCBGExecutor.*" $LOGDIR/px4.log | sed 's/^/[px4] executor: /'
        return 0
    fi
    cp $LOGDIR/px4.log $LOGDIR/px4.log.failed
    stop_all 2>/dev/null
    echo "[px4] ERROR: MAVROS_IMPL=events but the log has $n of 2 'Using EventsCBGExecutor' lines" >&2
    echo "[px4]        (fell back to MultiThreadedExecutor?). mavros stopped; log kept: $LOGDIR/px4.log.failed" >&2
    exit 1
}

start_mavros
if ! wait_heartbeat; then
    cp $LOGDIR/px4.log $LOGDIR/px4.log.failed
    stop_all 2>/dev/null
    echo "[px4] ERROR: no FCU heartbeat after ${HB_TIMEOUT} s; mavros stopped (log kept: $LOGDIR/px4.log.failed)." >&2
    echo "[px4]        Check FCU power/USB; PX4_HB_TIMEOUT=<s> overrides the wait." >&2
    exit 1
fi
echo "[px4] FCU connected"
check_executor

# High-rate IMU (aeromaze: 200 Hz). /mavros/imu/data = ATTITUDE_QUATERNION (31) + HIGHRES_IMU (105).
for id in 31 105; do
    timeout 10 ros2 service call /mavros/set_message_interval mavros_msgs/srv/MessageInterval \
        "{message_id: $id, message_rate: $IMU_HZ.0}" 2>&1 | grep -q "success=True" \
        && echo "[px4] MAVLink msg $id -> $IMU_HZ Hz" || echo "[px4] WARNING: setting msg $id rate failed"
done

# NO real-time priority here, unlike aeromaze px4.sh (ROS 1 mavros, chrt -f 60): with ROS 2 mavros
# under SCHED_FIFO one uas-executor thread busy-spins at ~94 % of a core (measured on the Pi,
# 2026-11-19); with normal scheduling all of mavros is ~18 % at the 200 Hz IMU setting.
P=$(pgrep -n -f "[m]avros/mavros_node")
[ -n "$P" ] && echo "[px4] mavros (PID $P): core $(taskset -cp $P | sed 's/.*: //'), normal scheduling"
echo "Log: $LOGDIR/px4.log   check: ros2 topic hz /mavros/imu/data (expect ~$IMU_HZ)   stop: px4.sh stop"
