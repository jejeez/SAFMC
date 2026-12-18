#!/bin/bash
# Start the MID-360S driver + FAST-LIO (ROS 2) on the Pi 5 drone. ROS 2 counterpart of
# aeromaze utils/super_setup/lio.sh (which targets the Orin NX: jetson_clocks, 8 cores, RT FIFO).
#   lio.sh [publish_freq]      default 100 (aeromaze lio_hz). 10 is lighter.
#   lio.sh stop
# Exit 1 if FAST-LIO has not set up its output map frame within 15 s (or a node died).
# Measured on the bench (drone still): 100 Hz -> FAST-LIO ~35 % of one core, driver ~12 %;
# 10 Hz -> ~20 % and ~10 %.
WS=$HOME/swarm_ws
LOGDIR=$HOME/ros_log
mkdir -p "$LOGDIR"
GOV_FILE=/tmp/pi2_stack_governor   # governor before the stack started; byebye.sh restores it

stop_all() {
    # Both nodes ignore SIGINT/SIGTERM in places, so finish with SIGKILL.
    pkill -INT -f "[f]ast_lio/fastlio_mapping"; sleep 1
    pkill -9 -f "[f]ast_lio/fastlio_mapping";  pkill -9 -f "[r]os2 launch fast_lio"
    pkill -9 -f "[l]ivox_ros_driver2/livox_ros_driver2_node"; pkill -9 -f "[r]os2 launch livox_ros_driver2"
}

if [ "$1" = "stop" ]; then stop_all; echo "lio stopped"; exit 0; fi
FREQ=${1:-100.0}

source /opt/ros/jazzy/setup.bash
source $WS/install/setup.bash

echo "Cleaning up previous lio processes..."
stop_all 2>/dev/null; sleep 1

# Performance mode and big UDP receive buffers for the lidar stream (as aeromaze lio.sh).
# Save the governor first (only if not saved yet, so a 2nd lio.sh does not record "performance").
[ -f $GOV_FILE ] || cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor > $GOV_FILE 2>/dev/null
echo performance | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor > /dev/null
sudo sysctl -q -w net.core.rmem_max=134217728 net.core.rmem_default=134217728
# eth0 (lidar) interrupts on core 0, away from the driver and FAST-LIO.
IRQ=$(grep -m1 eth0 /proc/interrupts | sed 's/:.*//;s/ //g')
[ -n "$IRQ" ] && echo 0 | sudo tee /proc/irq/$IRQ/smp_affinity_list > /dev/null 2>&1

# Cores: 0 = IRQs/system, 1 = Livox driver, 2-3 = FAST-LIO (main + 1 OpenMP worker; MP_PROC_NUM=2).
echo "Starting Livox MID-360S driver at $FREQ Hz (core 1)..."
taskset -c 1 setsid ros2 launch livox_ros_driver2 msg_MID360l_pi_launch.py publish_freq:=$FREQ \
    > $LOGDIR/livox_driver.log 2>&1 &
sleep 3

# FAST-LIO's Log/ must exist (it fopen()s Log/pos_log.txt and crashes otherwise).
mkdir -p $WS/src/FAST_LIO/Log
echo "Starting FAST-LIO (cores 2-3)..."
taskset -c 2,3 setsid ros2 launch fast_lio mapping.launch.py config_path:=$WS/src/FAST_LIO/config \
    config_file:=mid360l_pi.yaml rviz:=false > $LOGDIR/fast_lio.log 2>&1 &
sleep 3

# Real-time priority on ALL threads (as aeromaze lio.sh: driver FIFO 80, FAST-LIO FIFO 50). Without
# PTP the driver stamps IMU samples and points with host receive time, so its threads must not be
# delayed, or the stamps bunch and FAST-LIO start-up goes wrong. Checked: no busy-spin under FIFO
# (driver ~9 %, FAST-LIO ~28 %). Do NOT do this for mavros (its executor spins at ~94 % under FIFO).
apply_rt() {
    local pid="$1" prio="$2" name="$3" n=0
    [ -z "$pid" ] && { echo "  [RT] $name not found"; return; }
    for tid in $(ls /proc/$pid/task 2>/dev/null); do sudo chrt -f -p $prio $tid 2>/dev/null && n=$((n+1)); done
    echo "  [RT] $name (PID $pid): $n threads FIFO $prio"
}
apply_rt "$(pgrep -n -f '[l]ivox_ros_driver2/livox_ros_driver2_node')" 80 "Livox driver"
apply_rt "$(pgrep -n -f '[f]ast_lio/fastlio_mapping')" 50 "FAST-LIO"

# Wait (up to 15 s) for FAST-LIO to initialise: it logs "Output map frame ... initialised" once
# it has a gravity estimate (laserMapping.cpp maybe_init_fcu_gravity_map). Both nodes must live.
ok=0
for i in $(seq 15); do
    if ! pgrep -f "[l]ivox_ros_driver2/livox_ros_driver2_node" > /dev/null; then
        echo "[lio] ERROR: Livox driver died - see $LOGDIR/livox_driver.log" >&2; exit 1
    fi
    if ! pgrep -f "[f]ast_lio/fastlio_mapping" > /dev/null; then
        echo "[lio] ERROR: FAST-LIO died - see $LOGDIR/fast_lio.log" >&2; exit 1
    fi
    grep -q "Output map frame" $LOGDIR/fast_lio.log 2>/dev/null && { ok=1; break; }
    sleep 1
done
if [ $ok != 1 ]; then
    echo "[lio] ERROR: FAST-LIO did not log 'Output map frame' within 15 s (no lidar/IMU data?)" \
         "- see $LOGDIR/fast_lio.log, $LOGDIR/livox_driver.log. Stop: lio.sh stop" >&2
    exit 1
fi
echo "[lio] FAST-LIO initialised: $(grep -m1 -o "Output map frame.*" $LOGDIR/fast_lio.log)"

echo "=========================================="
echo "lio started ($FREQ Hz). Logs: $LOGDIR/livox_driver.log, $LOGDIR/fast_lio.log"
echo "  ros2 topic hz /Odometry        (expect $FREQ)"
echo "  ros2 topic echo /Odometry --field pose.pose.position"
echo "  lio.sh stop"
echo "=========================================="
