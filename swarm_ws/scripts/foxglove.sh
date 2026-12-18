#!/bin/bash
# Foxglove bridge on pi1-swarm (2026-11-24). BENCH ONLY: view the FAST-LIO cloud/odom from the desktop.
#   foxglove.sh          start (ws://<pi-ip>:8765, log ~/ros_log/foxglove.log)
#   foxglove.sh stop
# Safety (flight rule from the stall hunt: no extra ROS 2 subscribers on shared memory):
#   - FASTDDS_BUILTIN_TRANSPORTS=UDPv4, so a slow bridge cannot stall px4ctrl / FAST-LIO / mavros writers;
#   - pinned to core 3, nice 10, 1 worker thread;
#   - read-only: capabilities = connectionGraph only (no client publish, services or parameters);
#   - topic whitelist (no /mavros/setpoint*, no raw lidar CustomMsg, which Foxglove cannot draw anyway);
#   - refuses to start while px4ctrl is running (= a flight stack), unless FOXGLOVE_FORCE=1.
LOGDIR=$HOME/ros_log; mkdir -p "$LOGDIR"
PARAMS=$HOME/swarm_ws/config/foxglove_bridge.yaml

if [ "$1" = "stop" ]; then
    pkill -INT -f "[f]oxglove_bridge" ; sleep 2; pkill -9 -f "[f]oxglove_bridge"
    echo "foxglove bridge stopped"; exit 0
fi
if pgrep -f "[p]x4ctrl_node" >/dev/null && [ "${FOXGLOVE_FORCE:-0}" != 1 ]; then
    echo "REFUSED: px4ctrl is running (flight stack). The bridge is bench-only." >&2; exit 1
fi
if pgrep -f "[f]oxglove_bridge" >/dev/null; then echo "already running"; exit 0; fi

mkdir -p "$(dirname "$PARAMS")"
cat > "$PARAMS" <<'EOF'
foxglove_bridge:
  ros__parameters:
    port: 8765
    address: 0.0.0.0
    num_threads: 1
    send_buffer_limit: 4000000          # bytes per client; drops messages on a slow Wi-Fi link instead of queueing
    use_compression: false              # saves Pi CPU
    capabilities: [connectionGraph]     # read-only: no clientPublish, services, parameters
    client_topic_whitelist: ['^$']
    topic_whitelist: ['^/cloud_registered$', '^/cloud_registered_body$', '^/Laser_map$', '^/path$',
                      '^/Odometry$', '^/tf$', '^/tf_static$',
                      '^/mavros/imu/data$', '^/mavros/local_position/pose$', '^/mavros/vision_pose/pose$',
                      '^/mavros/state$']
    service_whitelist: ['^$']
    param_whitelist: ['^$']
EOF

source /opt/ros/jazzy/setup.bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
nohup taskset -c 3 nice -n 10 ros2 run foxglove_bridge foxglove_bridge --ros-args --params-file "$PARAMS" \
    > "$LOGDIR/foxglove.log" 2>&1 &
sleep 3
if pgrep -f "[f]oxglove_bridge" >/dev/null; then
    IP=$(ip -4 -br a show wlan0 | awk '{print $3}' | cut -d/ -f1)
    echo "foxglove bridge up: ws://$IP:8765  (log $LOGDIR/foxglove.log; stop: foxglove.sh stop)"
else
    echo "foxglove bridge FAILED, see $LOGDIR/foxglove.log" >&2; tail -5 "$LOGDIR/foxglove.log" >&2; exit 1
fi
