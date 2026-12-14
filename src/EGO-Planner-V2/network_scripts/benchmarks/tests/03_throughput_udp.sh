#!/bin/bash
# Test 03: UDP Throughput
# Measures UDP throughput and finds saturation point using iperf3

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../lib/benchmark_common.sh"

# =============================================================================
# CONFIGURATION
# =============================================================================

OUTPUT_JSON=""
VERBOSE=false
TARGET_DRONE=""
TEST_DURATION="$IPERF_DURATION"

usage() {
    echo "Usage: $0 [OPTIONS]"
    echo ""
    echo "Options:"
    echo "  --json FILE      Output results to JSON file"
    echo "  --verbose        Show detailed output"
    echo "  --target DRONE   Test only specific drone"
    echo "  --duration N     Test duration in seconds (default: $TEST_DURATION)"
    echo "  --help           Show this help"
    exit 0
}

while [[ $# -gt 0 ]]; do
    case $1 in
        --json) OUTPUT_JSON="$2"; shift 2 ;;
        --verbose) VERBOSE=true; shift ;;
        --target) TARGET_DRONE="$2"; shift 2 ;;
        --duration) TEST_DURATION="$2"; shift 2 ;;
        --help) usage ;;
        *) log_error "Unknown option: $1"; exit 1 ;;
    esac
done

# =============================================================================
# HELPER FUNCTIONS
# =============================================================================

start_iperf_server() {
    local drone=$1
    local ip="${DRONE_IPS[$drone]}"

    ssh_to_drone "$drone" "pkill -f 'iperf3 -s' 2>/dev/null"
    sleep 0.5
    ssh_to_drone "$drone" "iperf3 -s -1 -p $IPERF_PORT -D" 2>/dev/null
    sleep 1

    if ssh_to_drone "$drone" "pgrep -f 'iperf3 -s'" &>/dev/null; then
        return 0
    else
        return 1
    fi
}

run_udp_test() {
    local ip=$1
    local bandwidth=$2

    iperf3 -c "$ip" -p "$IPERF_PORT" -u -b "$bandwidth" -t "$TEST_DURATION" -J 2>/dev/null
}

# =============================================================================
# MAIN TEST
# =============================================================================

run_udp_throughput_test() {
    log_info "Starting UDP throughput test..."
    log_info "Duration: ${TEST_DURATION}s per bandwidth level"
    log_info "Bandwidths to test: ${UDP_BANDWIDTHS[*]}"
    echo ""

    if ! check_command "iperf3"; then
        log_error "iperf3 not installed. Run: sudo apt install iperf3"
        return 1
    fi

    local results_json=""
    local is_first_drone=true
    local overall_status="$STATUS_GOOD"

    # Determine which drones to test
    local drones_to_test=()
    if [ -n "$TARGET_DRONE" ]; then
        drones_to_test=("$TARGET_DRONE")
    else
        drones_to_test=("${!DRONE_IPS[@]}")
    fi

    for drone in "${drones_to_test[@]}"; do
        local ip="${DRONE_IPS[$drone]}"

        # Quick reachability check - skip if drone is offline
        if ! ping -c 1 -W 2 "$ip" &>/dev/null; then
            log_warn "Skipping $drone ($ip) - unreachable"
            continue
        fi

        log_test "Testing $drone ($ip)..."

        local bandwidth_results=""
        local is_first_bw=true
        local max_throughput=0
        local saturation_bandwidth=""
        local best_loss=100

        for bandwidth in "${UDP_BANDWIDTHS[@]}"; do
            # Start iperf server
            if ! start_iperf_server "$drone"; then
                log_error "  Failed to start iperf3 server"
                continue
            fi

            log_info "  Testing at ${bandwidth}..."
            local result_json=$(run_udp_test "$ip" "$bandwidth")

            # Parse results
            local throughput_bps=$(echo "$result_json" | jq -r '.end.sum.bits_per_second // 0' 2>/dev/null)
            local throughput_mbps=$(echo "scale=2; $throughput_bps / 1000000" | bc 2>/dev/null || echo "0")
            local packets_sent=$(echo "$result_json" | jq -r '.end.sum.packets // 0' 2>/dev/null)
            local packets_lost=$(echo "$result_json" | jq -r '.end.sum.lost_packets // 0' 2>/dev/null)
            local jitter_ms=$(echo "$result_json" | jq -r '.end.sum.jitter_ms // 0' 2>/dev/null)

            local loss_pct=0
            if [ "$packets_sent" -gt 0 ]; then
                loss_pct=$(echo "scale=2; $packets_lost * 100 / $packets_sent" | bc 2>/dev/null || echo "0")
            fi

            # Track best results
            if (( $(echo "$throughput_mbps > $max_throughput" | bc -l) )); then
                max_throughput=$throughput_mbps
            fi
            if (( $(echo "$loss_pct < $best_loss" | bc -l) )) && (( $(echo "$throughput_mbps > 0" | bc -l) )); then
                best_loss=$loss_pct
                saturation_bandwidth=$bandwidth
            fi

            # Print results
            local loss_indicator=""
            if (( $(echo "$loss_pct > 1" | bc -l) )); then
                loss_indicator="${COLOR_YELLOW}(!)${COLOR_NC}"
            fi
            echo -e "    ${bandwidth}: ${throughput_mbps} Mbps, loss: ${loss_pct}% ${loss_indicator}, jitter: ${jitter_ms}ms"

            if [ "$VERBOSE" = true ]; then
                echo "$result_json" | jq '.end.sum' 2>/dev/null | sed 's/^/      /'
            fi

            # Build bandwidth results JSON
            if [ "$is_first_bw" != true ]; then
                bandwidth_results+=","
            fi
            is_first_bw=false

            bandwidth_results+="
        {
          \"target_bandwidth\": \"$bandwidth\",
          \"achieved_mbps\": $throughput_mbps,
          \"packets_sent\": $packets_sent,
          \"packets_lost\": $packets_lost,
          \"loss_pct\": $loss_pct,
          \"jitter_ms\": $jitter_ms
        }"
        done

        # Evaluate status based on max throughput
        local drone_status=$(evaluate_udp_throughput "$max_throughput")

        if [ "$drone_status" = "$STATUS_FAIL" ]; then
            overall_status="$STATUS_FAIL"
        elif [ "$drone_status" = "$STATUS_WARN" ] && [ "$overall_status" != "$STATUS_FAIL" ]; then
            overall_status="$STATUS_WARN"
        fi

        local color=$(status_color "$drone_status")
        echo -e "  ${color}[$drone_status]${COLOR_NC} Max throughput: ${max_throughput} Mbps"
        echo ""

        # Build drone JSON
        if [ -n "$OUTPUT_JSON" ]; then
            if [ "$is_first_drone" != true ]; then
                results_json+=","
            fi
            is_first_drone=false

            results_json+="
    \"$drone\": {
      \"ip\": \"$ip\",
      \"max_throughput_mbps\": $max_throughput,
      \"saturation_bandwidth\": \"$saturation_bandwidth\",
      \"best_loss_pct\": $best_loss,
      \"status\": \"$drone_status\",
      \"bandwidth_tests\": [$bandwidth_results
      ]
    }"
        fi
    done

    local color=$(status_color "$overall_status")
    echo -e "Overall UDP throughput: ${color}$overall_status${COLOR_NC}"

    # Write JSON output
    if [ -n "$OUTPUT_JSON" ]; then
        local timestamp=$(date -Iseconds)
        cat > "$OUTPUT_JSON" << EOF
{
  "test": "throughput_udp",
  "timestamp": "$timestamp",
  "config": {
    "duration_seconds": $TEST_DURATION,
    "bandwidths_tested": $(printf '%s\n' "${UDP_BANDWIDTHS[@]}" | jq -R . | jq -s .),
    "thresholds": {
      "good_mbps": $THRESHOLD_UDP_THROUGHPUT_GOOD,
      "warn_mbps": $THRESHOLD_UDP_THROUGHPUT_WARN,
      "fail_mbps": $THRESHOLD_UDP_THROUGHPUT_FAIL
    }
  },
  "overall_status": "$overall_status",
  "results": {$results_json
  }
}
EOF
        log_info "Results written to: $OUTPUT_JSON"
    fi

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
echo "Test 03: UDP Throughput"
echo "============================================"
echo ""

run_udp_throughput_test
exit $?
