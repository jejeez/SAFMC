#!/bin/bash
# px4ctrl auto takeoff on pi2-swarm (ARMS THE DRONE!). Based on aeromaze planner_ws/shfiles/takeoff.sh.
#   takeoff.sh           pre-flight checks; if all pass, publishes the takeoff at once (no prompt)
#   takeoff.sh --check   checks only, never publishes
#
# px4ctrl takes off only from MANUAL_CTRL: landed, still (< 0.1 m/s), CH6 HIGH, sticks centred.
# Gotchas these checks cover (2026-11-25):
#  - CH6 must be HIGH BEFORE fsm.sh starts. Flipping it high later sends px4ctrl to AUTO_HOVER on the
#    ground and takeoff is then ignored -> restart px4ctrl with CH6 already high.
#  - px4ctrl check_centered() only tests ch[0] (upstream bug), so THROTTLE is not checked by px4ctrl.
#    After takeoff it hovers on mid-throttle; throttle at the bottom = 1.5 m/s descent. Checked here.
#  - A bench (props-off) AUTO_HOVER drives the hover-thrust estimate to its 0.1 clamp -> px4ctrl must be
#    freshly started (no AUTO_HOVER / takeoff since its start).
# SAFETY INTERLOCK (2026-11-20), NO override: refuses unless FAST-LIO runs (or is configured) with
# mapping.transform_to_fcu_frame: true (else px4ctrl puts the ~19 deg lidar tilt into the setpoint).
WS=$HOME/swarm_ws
S=$WS/scripts
LIO_YAML=$WS/src/FAST_LIO/config/mid360l_pi.yaml   # the config lio.sh passes
PX4CTRL_YAML=$WS/install/px4ctrl/share/px4ctrl/config/ctrl_param_fpv.yaml
FSM_LOG=$HOME/ros_log/fsm.log
LIO_MIN_AGE=60        # s since FAST-LIO start (yaw settles within ~40 s)
CHECK_ONLY=0; [ "$1" = "--check" ] && CHECK_ONLY=1
source /opt/ros/jazzy/setup.bash
source $WS/install/setup.bash

FAILS=0
fail() { echo "[check] FAIL $*"; FAILS=$((FAILS+1)); }
ok()   { echo "[check] OK   $*"; }

# 1. Lidar -> FCU frame interlock (same check as fsm.sh)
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
    echo "[takeoff] REFUSED (no override): FAST-LIO mapping.transform_to_fcu_frame = $LIO_FCU_FRAME ($LIO_FCU_SRC)." >&2
    echo "[takeoff]   Fix: set transform_to_fcu_frame: true in $LIO_YAML, restart lio.sh and fsm.sh. Nothing was published." >&2
    exit 1
fi
ok "FAST-LIO transform_to_fcu_frame = true"

# 2. Stack processes
MAV=$(pgrep -n -f "[m]avros/mavros_node")
LIO=$(pgrep -n -f "[f]ast_lio/fastlio_mapping")
CTL=$(pgrep -n -f "[p]x4ctrl/px4ctrl_node")
[ -n "$MAV" ] && ok "mavros running (PID $MAV)" || fail "mavros not running (MAVROS_IMPL=events px4.sh)"
if [ -n "$MAV" ]; then
    grep -q EventsCBGExecutor $HOME/ros_log/px4.log 2>/dev/null && ok "mavros is the events build" \
        || fail "mavros log has no EventsCBGExecutor: restart with MAVROS_IMPL=events px4.sh"
fi
if [ -n "$LIO" ]; then
    AGE=$(ps -o etimes= -p $LIO | tr -d ' ')
    [ "$AGE" -ge $LIO_MIN_AGE ] && ok "FAST-LIO running ${AGE} s" \
        || fail "FAST-LIO only ${AGE} s old: wait until ${LIO_MIN_AGE} s (yaw settling), drone still"
else
    fail "FAST-LIO not running (lio.sh, drone still)"
fi

# 3. px4ctrl freshly started, nothing done since its start
if [ -z "$CTL" ]; then
    fail "px4ctrl not running: put CH6 HIGH, then fsm.sh"
elif [ ! -f "$FSM_LOG" ]; then
    fail "no $FSM_LOG"
else
    ok "px4ctrl running (PID $CTL)"
    grep -q "RC switches: AUTO_HOVER = CH6" "$FSM_LOG" && ok "px4ctrl uses CH6" || fail "px4ctrl log does not say 'AUTO_HOVER = CH6'"
    grep -q "RC received" "$FSM_LOG" && ok "px4ctrl has RC" || fail "px4ctrl has not received RC"
    USED=$(grep -cE "\-\-> (AUTO_HOVER|AUTO_TAKEOFF|CMD_CTRL|AUTO_LAND)|hover_percentage >0.8" "$FSM_LOG")
    if [ "$USED" -eq 0 ]; then
        ok "px4ctrl fresh: no AUTO_HOVER / takeoff since its start"
    else
        fail "px4ctrl already went to AUTO_HOVER/takeoff (or hover estimate clamped) since its start ($USED log lines)."
        echo "[check]        Restart it with CH6 ALREADY HIGH:  fsm.sh stop ; fsm.sh"
    fi
fi

# 4. FCU / RC / battery / odom (passive probe, UDPv4, core 3)
FASTDDS_BUILTIN_TRANSPORTS=UDPv4 taskset -c 3 python3 $S/takeoff_check.py --switch-ch 6 --kill-ch 8
FAILS=$((FAILS + $?))

H=$(sed -n 's/^[[:space:]]*takeoff_height:[[:space:]]*\([0-9.]*\).*/\1/p' "$PX4CTRL_YAML" | head -1)
HOV=$(sed -n 's/^[[:space:]]*hover_percentage:[[:space:]]*\([0-9.]*\).*/\1/p' "$PX4CTRL_YAML" | head -1)
M=$(sed -n 's/^[[:space:]]*mass[[:space:]]*:[[:space:]]*\([0-9.]*\).*/\1/p' "$PX4CTRL_YAML" | head -1)
echo "[takeoff] px4ctrl: takeoff to ${H} m at 0.2 m/s, hover_percentage ${HOV}, mass ${M} kg"

if [ $FAILS -gt 0 ]; then
    echo "[takeoff] $FAILS check(s) FAILED. Nothing was published."
    exit 1
fi
if [ $CHECK_ONLY -eq 1 ]; then
    echo "[takeoff] all checks passed (--check: nothing published)."
    exit 0
fi

echo "[takeoff] All checks passed: px4ctrl ARMS the drone and climbs to ${H} m (CH6 low = you take over)."

LINES=$(wc -l < "$FSM_LOG")
ros2 topic pub --once -w 1 /px4ctrl/takeoff_land quadrotor_msgs/msg/TakeoffLand "{takeoff_land_cmd: 1}" > /dev/null
echo "[takeoff] takeoff command sent. px4ctrl log (10 s):"
timeout 10 tail -n +$((LINES+1)) -f "$FSM_LOG" | grep --line-buffered -E "\-\->|Reject|ERROR|WARN|LATCH" \
    | grep --line-buffered -v "hover_percentage" | sed -u 's/\x1b\[[0-9;]*m//g'
echo "[takeoff] land with land.sh (only in AUTO_HOVER), or CH6 low to fly by hand."
