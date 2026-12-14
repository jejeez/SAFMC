#!/bin/bash
# Test 07: Concurrent Multi-Drone Load
# Simulates realistic swarm traffic with all drones transmitting simultaneously

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../lib/benchmark_common.sh"

# =============================================================================
# CONFIGURATION
# =============================================================================

OUTPUT_JSON=""
VERBOSE=false
TEST_DURATION="$CONCURRENT_DURATION"

# Simulated traffic rates
ODOM_HZ=70      # Odometry rate per drone
TRAJ_HZ=2       # Trajectory update rate per drone
ODOM_SIZE=200   # Approximate bytes per odometry message
TRAJ_SIZE=500   # Approximate bytes per trajectory message

usage() {
    echo "Usage: $0 [OPTIONS]"
    echo ""
    echo "Options:"
    echo "  --json FILE      Output results to JSON file"
    echo "  --verbose        Show detailed output"
    echo "  --duration N     Test duration in seconds (default: $TEST_DURATION)"
    echo "  --help           Show this help"
    exit 0
}

while [[ $# -gt 0 ]]; do
    case $1 in
        --json) OUTPUT_JSON="$2"; shift 2 ;;
        --verbose) VERBOSE=true; shift ;;
        --duration) TEST_DURATION="$2"; shift 2 ;;
        --help) usage ;;
        *) log_error "Unknown option: $1"; exit 1 ;;
    esac
done

# =============================================================================
# HELPER FUNCTIONS
# =============================================================================

# Generate payload of specific size
generate_payload() {
    local size=$1
    head -c "$size" /dev/urandom | base64 | head -c "$size"
}

# Start traffic generator on a drone
start_drone_traffic() {
    local drone=$1
    local drone_id="${DRONE_IDS[$drone]}"
    local duration=$2

    # Create traffic generator script on drone
    local script='
#!/bin/bash
BROADCAST_IP="'"$BROADCAST_IP"'"
PORT="'"$BENCHMARK_UDP_PORT"'"
DURATION="'"$duration"'"
DRONE_ID="'"$drone_id"'"
ODOM_HZ="'"$ODOM_HZ"'"

end_time=$(($(date +%s) + DURATION))
odom_interval=$(echo "scale=6; 1.0 / $ODOM_HZ" | bc)
seq=0

while [ $(date +%s) -lt $end_time ]; do
    seq=$((seq + 1))
    timestamp=$(date +%s%N)
    msg="ODOM:${DRONE_ID}:${seq}:${timestamp}"
    echo "$msg" | socat - UDP-DATAGRAM:$BROADCAST_IP:$PORT,broadcast 2>/dev/null
    sleep $odom_interval
done
'

    # Run traffic generator on drone
    ssh_to_drone "$drone" "echo '$script' > /tmp/bench_traffic.sh && chmod +x /tmp/bench_traffic.sh && nohup /tmp/bench_traffic.sh > /tmp/bench_traffic.log 2>&1 &"
}

# Start receiver on GCS
start_gcs_receiver() {
    local duration=$1
    local recv_file="/tmp/bench_concurrent_recv.log"

    rm -f "$recv_file"
    timeout $((duration + 5)) socat -u UDP-RECV:$BENCHMARK_UDP_PORT - > "$recv_file" 2>/dev/null &
    echo $!
}

# Stop traffic on all drones
stop_all_traffic() {
    for drone in "${!DRONE_IPS[@]}"; do
        ssh_to_drone "$drone" "pkill -f 'bench_traffic.sh' 2>/dev/null; pkill -f 'socat.*UDP-DATAGRAM' 2>/dev/null" &
    done
    wait
}

# Analyze received packets
analyze_results() {
    local recv_file="/tmp/bench_concurrent_recv.log"
    local duration=$1

    # Expected packets per drone
    local expected_per_drone=$((ODOM_HZ * duration))

    # Parse results per drone
    declare -A received_counts
    declare -A last_seq
    declare -A gaps

    for drone in "${!DRONE_IDS[@]}"; do
        local id="${DRONE_IDS[$drone]}"
        received_counts[$drone]=0
        gaps[$drone]=0
        last_seq[$drone]=0
    done

    # Count packets per drone
    while IFS=':' read -r type drone_id seq timestamp; do
        if [ "$type" = "ODOM" ] && [ -n "$drone_id" ]; then
            for drone in "${!DRONE_IDS[@]}"; do
                if [ "${DRONE_IDS[$drone]}" = "$drone_id" ]; then
                    received_counts[$drone]=$((${received_counts[$drone]} + 1))

                    # Check for gaps
                    if [ "${last_seq[$drone]}" -gt 0 ] && [ "$seq" -ne $((${last_seq[$drone]} + 1)) ]; then
                        gaps[$drone]=$((${gaps[$drone]} + 1))
                    fi
                    last_seq[$drone]=$seq
                    break
                fi
            done
        fi
    done < "$recv_file"

    # Output results
    echo "${expected_per_drone}"
    for drone in "${!DRONE_IPS[@]}"; do
        echo "${drone}:${received_counts[$drone]}:${gaps[$drone]}"
    done
}

# =============================================================================
# MAIN TEST
# =============================================================================

run_concurrent_load_test() {
    log_info "Starting concurrent load test..."
    log_info "Duration: ${TEST_DURATION}s"
    log_info "Simulated traffic: ${ODOM_HZ}Hz odometry per drone"

    local num_drones=${#DRONE_IPS[@]}
    local total_rate=$((ODOM_HZ * num_drones))
    local total_bandwidth=$((total_rate * ODOM_SIZE * 8 / 1000))  # kbps

    log_info "Total traffic: ${total_rate} packets/s (~${total_bandwidth} kbps)"
    echo ""

    if ! check_command "socat"; then
        log_error "socat not installed. Run: sudo apt install socat"
        return 1
    fi

    # Stop any existing traffic
    stop_all_traffic

    # Start GCS receiver
    log_info "Starting GCS receiver..."
    local recv_pid=$(start_gcs_receiver "$TEST_DURATION")
    sleep 1

    # Start traffic on reachable drones
    log_info "Starting traffic generators on drones..."
    local reachable_drones=()
    for drone in "${!DRONE_IPS[@]}"; do
        local ip="${DRONE_IPS[$drone]}"
        if ! ping -c 1 -W 2 "$ip" &>/dev/null; then
            log_warn "  Skipping $drone ($ip) - unreachable"
            continue
        fi
        log_info "  Starting traffic on $drone..."
        start_drone_traffic "$drone" "$TEST_DURATION"
        reachable_drones+=("$drone")
    done

    if [ ${#reachable_drones[@]} -eq 0 ]; then
        log_error "No reachable drones to test"
        kill $recv_pid 2>/dev/null
        return 1
    fi

    # Wait for test to complete
    log_info "Running test for ${TEST_DURATION}s..."
    local start_time=$(date +%s)
    while [ $(($(date +%s) - start_time)) -lt "$TEST_DURATION" ]; do
        local elapsed=$(($(date +%s) - start_time))
        echo -ne "  Progress: ${elapsed}s / ${TEST_DURATION}s\r"
        sleep 1
    done
    echo ""

    # Wait for stragglers
    sleep 3

    # Stop receiver
    kill $recv_pid 2>/dev/null
    wait $recv_pid 2>/dev/null

    # Stop traffic on drones
    log_info "Stopping traffic generators..."
    stop_all_traffic

    # Analyze results
    log_info "Analyzing results..."
    echo ""

    local analysis=$(analyze_results "$TEST_DURATION")
    local expected_per_drone=$(echo "$analysis" | head -1)

    local results_json=""
    local is_first=true
    local overall_status="$STATUS_GOOD"
    local total_received=0
    local total_expected=0

    while IFS=':' read -r drone received seq_gaps; do
        if [ -z "$drone" ] || [ "$drone" = "$expected_per_drone" ]; then
            continue
        fi

        local delivery_pct=$(echo "scale=2; $received * 100 / $expected_per_drone" | bc 2>/dev/null || echo "0")
        local loss_pct=$(echo "scale=2; 100 - $delivery_pct" | bc 2>/dev/null || echo "100")

        total_received=$((total_received + received))
        total_expected=$((total_expected + expected_per_drone))

        # Evaluate status
        local drone_status=$(evaluate_broadcast "$delivery_pct")

        if [ "$drone_status" = "$STATUS_FAIL" ]; then
            overall_status="$STATUS_FAIL"
        elif [ "$drone_status" = "$STATUS_WARN" ] && [ "$overall_status" != "$STATUS_FAIL" ]; then
            overall_status="$STATUS_WARN"
        fi

        # Print results
        local color=$(status_color "$drone_status")
        echo -e "${color}[$drone_status]${COLOR_NC} $drone: $received / $expected_per_drone packets (${delivery_pct}%)"
        echo "          Sequence gaps: $seq_gaps, Loss: ${loss_pct}%"

        # Build JSON
        if [ -n "$OUTPUT_JSON" ]; then
            if [ "$is_first" != true ]; then
                results_json+=","
            fi
            is_first=false

            results_json+="
    \"$drone\": {
      \"ip\": \"${DRONE_IPS[$drone]}\",
      \"expected_packets\": $expected_per_drone,
      \"received_packets\": $received,
      \"delivery_pct\": $delivery_pct,
      \"loss_pct\": $loss_pct,
      \"sequence_gaps\": $seq_gaps,
      \"status\": \"$drone_status\"
    }"
        fi
    done <<< "$(echo "$analysis" | tail -n +2)"

    echo ""

    # Overall statistics
    local overall_delivery=0
    if [ $total_expected -gt 0 ]; then
        overall_delivery=$(echo "scale=2; $total_received * 100 / $total_expected" | bc)
    fi

    local color=$(status_color "$overall_status")
    echo -e "Overall concurrent load: ${color}$overall_status${COLOR_NC}"
    echo "Total: $total_received / $total_expected packets (${overall_delivery}%)"

    # Measure latency during load (quick ping test)
    log_info ""
    log_info "Measuring latency after load test..."
    for drone in "${!DRONE_IPS[@]}"; do
        local ip="${DRONE_IPS[$drone]}"
        local ping_result=$(ping -c 5 -i 0.2 "$ip" 2>&1 | grep "rtt" | cut -d'=' -f2 | cut -d'/' -f2)
        if [ -n "$ping_result" ]; then
            echo "  $drone latency: ${ping_result}ms"
        fi
    done

    # Write JSON output
    if [ -n "$OUTPUT_JSON" ]; then
        local timestamp=$(date -Iseconds)
        cat > "$OUTPUT_JSON" << EOF
{
  "test": "concurrent_load",
  "timestamp": "$timestamp",
  "config": {
    "duration_seconds": $TEST_DURATION,
    "odom_hz": $ODOM_HZ,
    "traj_hz": $TRAJ_HZ,
    "odom_size_bytes": $ODOM_SIZE,
    "num_drones": $num_drones,
    "total_rate_pps": $total_rate,
    "expected_packets_per_drone": $expected_per_drone,
    "thresholds": {
      "delivery_good_pct": $THRESHOLD_BROADCAST_GOOD,
      "delivery_warn_pct": $THRESHOLD_BROADCAST_WARN
    }
  },
  "overall_status": "$overall_status",
  "summary": {
    "total_expected": $total_expected,
    "total_received": $total_received,
    "overall_delivery_pct": $overall_delivery
  },
  "results": {$results_json
  }
}
EOF
        log_info "Results written to: $OUTPUT_JSON"
    fi

    # Cleanup
    rm -f /tmp/bench_concurrent_recv.log

    case "$overall_status" in
        "$STATUS_GOOD") return 0 ;;
        "$STATUS_WARN") return 1 ;;
        "$STATUS_FAIL") return 2 ;;
    esac
}

# =============================================================================
# RUN
# =============================================================================

setup_cleanup_trap

echo "============================================"
echo "Test 07: Concurrent Multi-Drone Load"
echo "============================================"
echo ""

run_concurrent_load_test
exit $?
