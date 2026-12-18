#!/bin/bash
# Repeatable lio carry test (no props, mavros must already be running for the FCU topics).
#   carry_run.sh start   restart lio fresh, record bag (lidar/imu/Odometry + mavros imu/pose/estimator/state) + cpu_rec
#   carry_run.sh stop    stop recording, run carry_analyse.py, print + save the report
# Files: ~/calib/stageB/bag_<stamp>, ~/calib/stageB/carry_<stamp>.txt, ~/calib/cpu_<stamp>_*
D=$HOME/calib/stageB; PIDF=/tmp/stageB_bag.pid; STAMPF=/tmp/carry_stamp
source /opt/ros/jazzy/setup.bash; source ~/swarm_ws/install/setup.bash; source ~/mavros_ws/install/setup.bash 2>/dev/null
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

if [ "$1" = "stop" ]; then
  [ -f $PIDF ] && kill -INT $(cat $PIDF) 2>/dev/null; sleep 3; rm -f $PIDF
  ~/swarm_ws/scripts/cpu_rec.sh stop >/dev/null
  S=$(cat $STAMPF)
  python3 ~/calib/carry_analyse.py $D/bag_$S --cpu ~/calib/cpu_$S > $D/carry_$S.txt 2>&1
  cat $D/carry_$S.txt; echo "report: $D/carry_$S.txt"; exit 0
fi

pgrep -f "[m]avros/mavros_node" >/dev/null || { echo "mavros not running - start px4.sh first"; exit 1; }
env -u FASTDDS_BUILTIN_TRANSPORTS ~/swarm_ws/scripts/lio.sh stop >/dev/null 2>&1; sleep 1
env -u FASTDDS_BUILTIN_TRANSPORTS ~/swarm_ws/scripts/lio.sh 2>&1 | grep -iE "error|warn"
sleep 5
HZ=$(timeout -s INT 6 ros2 topic hz /Odometry 2>/dev/null | awk '/average rate/{r=$3} END{print (r==""?0:r)}')
echo "lio /Odometry ${HZ} Hz"
S=$(date +%Y%m%d_%H%M%S); echo $S > $STAMPF
nohup taskset -c 3 timeout -s INT 600 ros2 bag record -s mcap -o $D/bag_$S /livox/lidar /livox/imu /Odometry \
  /mavros/imu/data /mavros/local_position/pose /mavros/estimator_status /mavros/state > $D/bag_$S.log 2>&1 &
echo $! > $PIDF
# cpu_rec names its files by its own start time; make it match the bag stamp
~/swarm_ws/scripts/cpu_rec.sh 600 >/dev/null
sleep 1; for f in $(ls -t ~/calib/cpu_*_procs.txt | head -1); do b=${f%_procs.txt}; [ "$b" = "$HOME/calib/cpu_$S" ] || for k in cores procs temp; do ln -sf ${b}_$k.txt ~/calib/cpu_${S}_$k.txt; done; done
for i in $(seq 15); do grep -q "All requested topics are subscribed" $D/bag_$S.log && break; sleep 1; done
grep -q "All requested topics are subscribed" $D/bag_$S.log && echo "RECORDING bag_$S - hold still 5 s at the start mark, then go" \
  || { echo "WARNING: recorder did not subscribe to all topics:"; tail -5 $D/bag_$S.log; }
