# Shell shortcuts, as aeromaze's .bashrc aliases. To use them, add this line to ~/.bashrc:
#     source ~/SAFMC/swarm_ws/utils/aliases.sh
_U="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
alias astart='$_U/autolaunch.sh'
alias lio='$_U/lio.sh'
alias cam='$_U/cam.sh'
alias px4='$_U/px4.sh'
alias fsm='$_U/fsm.sh'
alias plan='$_U/planner.sh'
alias explore='$_U/explore.sh'
alias takeoff='$_U/takeoff.sh'
alias execute='$_U/execute.sh'
alias hold='$_U/hold.sh'
alias land='$_U/land.sh'
alias byebye='$_U/byebye.sh'
alias swarmenv='source /opt/ros/noetic/setup.bash && source ${_U%/utils}/devel/setup.bash'
