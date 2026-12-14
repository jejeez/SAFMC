#!/bin/bash
# Stop exploring: explorer_node sends no more goals or headings; EGO-Planner flies out the current
# trajectory, then /position_cmd stops and px4ctrl hovers on the spot. Then land.sh (or the RC).
#   hold.sh          stop
#   hold.sh start    resume (as execute.sh norec)
source "$(dirname "${BASH_SOURCE[0]}")/common.sh" || exit 1
need_master hold || exit 1
C=stop; [ "$1" = "start" ] && C=start
rostopic pub -1 /fsm_safmc/command std_msgs/String "data: '$C'" > /dev/null && echo "[hold] \"$C\" sent"
