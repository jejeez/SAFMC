#!/bin/bash
# px4ctrl auto takeoff (ARMS THE DRONE). As aeromaze planner_ws/shfiles/takeoff.sh, after checks.
#   takeoff.sh           checks; if all pass, publishes the takeoff at once (no prompt)
#   takeoff.sh --check   checks only, never publishes
#   takeoff.sh --test    for a test flight without the explorer and camera (yawtest.sh)
# px4ctrl takes off only from MANUAL_CTRL: landed, still, AUTO_HOVER switch HIGH since before
# fsm.sh started, sticks centred. Climbs to takeoff_height in px4ctrl's ctrl_param_fpv.yaml.
source "$(dirname "${BASH_SOURCE[0]}")/common.sh" || exit 1
need_master takeoff || exit 1
FAILS=0
CHECK=0; TEST=0
for a in "$@"; do
    case $a in --check) CHECK=1 ;; --test) TEST=1 ;; *) echo "[takeoff] unknown option $a" >&2; exit 1 ;; esac
done
ok()   { echo "[check] OK   $*"; }
fail() { echo "[check] FAIL $*"; FAILS=$((FAILS + 1)); }

V=$(rosparam get /mapping/transform_to_fcu_frame 2>/dev/null)
[ "$V" = "true" ] && ok "FAST-LIO publishes in the FCU frame" || fail "FAST-LIO transform_to_fcu_frame is '$V' (running?)"
F=$(pgrep -n -f "^\S*/fast_lio/fastlio_mapping")
if [ -n "$F" ]; then
    AGE=$(ps -o etimes= -p "$F" | tr -d ' ')
    [ "$AGE" -ge 60 ] && ok "FAST-LIO running ${AGE} s" || fail "FAST-LIO only ${AGE} s old: wait until 60 s (yaw settles), drone still"
else
    fail "FAST-LIO not running (lio.sh)"
fi
timeout 5 rostopic echo -n 1 /mavros/state 2>/dev/null | grep -q "connected: True" \
    && ok "mavros connected to the FCU" || fail "mavros not connected (px4.sh)"
pgrep -f "^\S*/px4ctrl/px4ctrl_node" > /dev/null && ok "px4ctrl running" || fail "px4ctrl not running (fsm.sh, AUTO_HOVER switch HIGH first)"
for n in ego_planner_node traj_server; do
    pgrep -f "^\S*/ego_planner/$n" > /dev/null && ok "$n running" || fail "$n not running (planner.sh)"
done
if [ $TEST = 0 ]; then
    pgrep -f "^\S*/fsm_safmc_swarm/explorer_node" > /dev/null && ok "explorer_node running" || fail "explorer_node not running (explore.sh)"
    timeout 5 rostopic echo -n 1 /aruco/detections > /dev/null 2>&1 \
        && ok "camera heartbeat" || fail "no /aruco/detections (cam.sh)"
fi

H=$(yq -r .auto_takeoff_land.takeoff_height "$WS/src/px4ctrl/config/ctrl_param_fpv.yaml" 2>/dev/null)
[ $FAILS -gt 0 ] && { echo "[takeoff] $FAILS check(s) FAILED. Nothing was published."; exit 1; }
[ $CHECK = 1 ] && { echo "[takeoff] all checks passed (--check: nothing published)."; exit 0; }

echo "[takeoff] all checks passed: px4ctrl ARMS the drone and climbs to ${H:-takeoff_height} m."
rostopic pub -1 /px4ctrl/takeoff_land quadrotor_msgs/TakeoffLand "takeoff_land_cmd: 1" > /dev/null
if [ $TEST = 1 ]; then echo "[takeoff] sent. Next: yawtest.sh once it hovers, land.sh."
else echo "[takeoff] sent. Next: execute.sh (explore), hold.sh (stop exploring), land.sh."; fi
