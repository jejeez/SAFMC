#!/bin/bash
# Background CPU recorder (passive). cpu_rec.sh [seconds, default 1200] | cpu_rec.sh stop
# Writes ~/calib/cpu_<stamp>_{cores,procs,temp}.txt at 1 s: per-core (mpstat), per-process for the
# stack (pidstat -u -t off), SoC temperature + throttle flags.
D=$HOME/calib; mkdir -p $D; PIDF=/tmp/cpu_rec.pids
if [ "$1" = "stop" ]; then [ -f $PIDF ] && kill $(cat $PIDF) 2>/dev/null; rm -f $PIDF; echo "cpu_rec stopped"; exit 0; fi
N=${1:-1200}; S=$(date +%Y%m%d_%H%M%S); P=$D/cpu_$S
PIDS=$(pgrep -d, -f "[m]avros/mavros_node|[f]ast_lio/fastlio_mapping|[l]ivox_ros_driver2/livox_ros_driver2_node|[p]x4ctrl/px4ctrl_node|[e]go_planner|[e]xploration_node|[t]raj_server")
nohup taskset -c 3 mpstat -P ALL 1 $N > ${P}_cores.txt 2>&1 & echo $! > $PIDF
nohup taskset -c 3 pidstat -u -h -p $PIDS 1 $N > ${P}_procs.txt 2>&1 & echo $! >> $PIDF
nohup taskset -c 3 bash -c "for i in \$(seq $N); do echo \"\$(date +%T) \$(cat /sys/class/thermal/thermal_zone0/temp) \$(vcgencmd get_throttled 2>/dev/null)\"; sleep 1; done" > ${P}_temp.txt 2>&1 & echo $! >> $PIDF
echo "cpu_rec: $N s -> ${P}_{cores,procs,temp}.txt  (pids: $PIDS)  stop: cpu_rec.sh stop"
