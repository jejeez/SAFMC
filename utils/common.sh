# Sourced (not run) by the other utils scripts:  source "$(dirname "${BASH_SOURCE[0]}")/common.sh"
# Paths, the ROS and CUDA environment, this drone's id, and helpers.
#
# CPU map (Orin NX, 8 cores), as aeromaze measured and pinned it:
#   core 0     rosmaster, rosout, the eth0 (MID360) interrupt, the flight recorder
#   core 1     Livox driver            SCHED_FIFO 80
#   core 2     EGO-Planner, traj_server, map_node, explorer_node
#   core 3     mavros FIFO 60, px4ctrl FIFO 70 (the two ends of the FCU link)
#   cores 4-6  FAST-LIO                SCHED_FIFO 50 (main thread + 2 OpenMP workers)
#   core 7     ArUco detector (aruco_detect.py; it reads the camera itself, MJPG)
# roscore and mavros are NOT started here: on these drones roslaunch_autostart.service starts them
# at boot (~/ros/planner_ws). Nothing here may kill them.

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
U="$WS/utils"
LOGDIR=$HOME/ros_log
mkdir -p "$LOGDIR"
export ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONUNBUFFERED=1
# CUDA 11.4 (JetPack 5), as aeromaze's .bashrc.
export PATH=/usr/local/cuda-11.4/bin:$PATH
export LD_LIBRARY_PATH=/usr/local/cuda-11.4/lib64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}

source /opt/ros/noetic/setup.bash
if [ -f "$WS/devel/setup.bash" ]; then
    source "$WS/devel/setup.bash"
else
    echo "[utils] $WS is not built (no devel/setup.bash): see $WS/README.md" >&2
    return 1 2>/dev/null || exit 1
fi

# The drone's id comes from its own ~/ros/drone_config/drone_config.yaml, the file the boot-time
# mavros also reads: swarm_ws holds nothing per drone. DRONE_ID=<n> before a command overrides it.
DRONE_CONFIG=$HOME/ros/drone_config/drone_config.yaml
DRONE_ID=${DRONE_ID:-$(yq -r .drone_id "$DRONE_CONFIG" 2>/dev/null)}
if ! [[ "$DRONE_ID" =~ ^[0-9]+$ ]]; then
    echo "[utils] no drone id: drone_id '$DRONE_ID' in $DRONE_CONFIG (or set DRONE_ID=<n>)" >&2
    return 1 2>/dev/null || exit 1
fi

# The FAST-LIO config lio.sh runs with (mapping_mid360_noprior.launch loads it).
LIO_YAML=$WS/src/FAST_LIO/config/mid360.yaml

# master_up: the ROS master answers.
master_up() { timeout 5 rosparam get /run_id > /dev/null 2>&1; }

# need_master <who>: return 1, with the reason, when there is no master.
need_master() {
    master_up && return 0
    echo "[$1] no ROS master. It comes from roslaunch_autostart.service at boot (with mavros):" >&2
    echo "[$1]   systemctl status roslaunch_autostart" >&2
    return 1
}

# wait_pid <pattern> <seconds>: print the NEWEST pid matching <pattern> once it exists (-n: never a
# leftover from an earlier run). Return 1 if none appears in time.
wait_pid() {
    local pid i
    for i in $(seq "$2"); do
        pid=$(pgrep -n -f "$1") && { echo "$pid"; return 0; }
        sleep 1
    done
    return 1
}

# rt_all <pid> <prio> <name>: SCHED_FIFO <prio> on EVERY thread of the real node (not the roslaunch
# parent, and the OpenMP / ikd-tree threads too). Needs lio.sh's perf settings (cgroup RT budget).
rt_all() {
    local pid="$1" prio="$2" name="$3" tid total=0 ok=0
    if [ -z "$pid" ] || [ ! -d "/proc/$pid" ]; then echo "  [RT] $name not running, skipped" >&2; return 1; fi
    for tid in $(ls /proc/$pid/task 2>/dev/null); do
        total=$((total + 1))
        sudo -n chrt -f -p "$prio" "$tid" 2>/dev/null && ok=$((ok + 1))
    done
    echo "  [RT] $name (PID $pid): $ok/$total threads FIFO $prio, CPU $(taskset -cp "$pid" 2>/dev/null | sed 's/.*: //')"
    [ "$ok" -gt 0 ]
}

# bg <log> <cpus> <command...>: start a launch in the background, in its own session (closing the
# terminal or SSH does not stop it), pinned to <cpus>. set -m: a script's background jobs otherwise
# start with SIGINT ignored, and roslaunch must still stop cleanly on SIGINT (Ubuntu 20.04's env has
# no --default-signal).
bg() {
    local log="$1" cpus="$2"; shift 2
    (set -m; setsid nohup taskset -c "$cpus" "$@" > "$LOGDIR/$log" 2>&1 < /dev/null &)
}

# kill_nodes <ros node name>...: shut them down through the master (bags are closed properly).
kill_nodes() { [ $# -gt 0 ] && master_up && rosnode kill "$@" > /dev/null 2>&1; true; }

# stop_procs <pattern>...: SIGINT, then SIGKILL what is left after 5 s, matched on the command line.
stop_procs() {
    local p i
    for p in "$@"; do pkill -INT -f "$p" 2>/dev/null; done
    for i in $(seq 10); do
        local left=0
        for p in "$@"; do pgrep -f "$p" > /dev/null && left=1; done
        [ $left = 0 ] && return 0
        sleep 0.5
    done
    for p in "$@"; do pkill -9 -f "$p" 2>/dev/null; done
}
