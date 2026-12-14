#!/bin/bash
# Test 02: TCP Throughput
# Measures TCP throughput using iperf3 between GCS and drones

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

    # Kill any existing iperf3 server
    ssh_to_drone "$drone" "pkill -f 'iperf3 -s' 2>/dev/null"
    sleep 0.5

    # Start server in background
    ssh_to_drone "$drone" "iperf3 -s -1 -p $IPERF_PORT -D" 2>/dev/null
    sleep 1

    # Verify server started
    if ssh_to_drone "$drone" "pgrep -f 'iperf3 -s'" &>/dev/null; then
        return 0
    else
        return 1
    fi
}

run_iperf_client() {
    local ip=$1
    local direction=$2  # "upload" (GCS->Drone) or "download" (Drone->GCS)

    local reverse_flag=""
    if [ "$direction" = "download" ]; then
        reverse_flag="-R"
    fi

    iperf3 -c "$ip" -p "$IPERF_PORT" -t "$TEST_DURATION" $reverse_flag -J 2>/dev/null
}

# =============================================================================
# MAIN TEST
# =============================================================================

run_tcp_throughput_test() {
    log_info "Starting TCP throughput test..."
    log_info "Duration: ${TEST_DURATION}s per direction"
    echo ""

    # Check iperf3 availability
    if ! check_command "iperf3"; then
        log_error "iperf3 not installed. Run: sudo apt install iperf3"
        return 1
    fi

    local results_json=""
    local is_first=true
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

        # Start iperf3 server on drone
        log_info "  Starting iperf3 server on $drone..."
        if ! start_iperf_server "$drone"; then
            log_error "  Failed to start iperf3 server on $drone"
            log_error "  Make sure iperf3 is installed: ssh $SSH_USER@$ip 'sudo apt install iperf3'"
            continue
        fi

        # Test upload (GCS -> Drone)
        log_info "  Testing upload (GCS -> $drone)..."
        local upload_json=$(run_iperf_client "$ip" "upload")
        local upload_bps=$(echo "$upload_json" | jq -r '.end.sum_sent.bits_per_second // 0' 2>/dev/null)
        local upload_mbps=$(echo "scale=2; $upload_bps / 1000000" | bc 2>/dev/null || echo "0")
        local upload_retransmits=$(echo "$upload_json" | jq -r '.end.sum_sent.retransmits // 0' 2>/dev/null)

        # Restart server for download test
        start_iperf_server "$drone" &>/dev/null

        # Test download (Drone -> GCS)
        log_info "  Testing download ($drone -> GCS)..."
        local download_json=$(run_iperf_client "$ip" "download")
        local download_bps=$(echo "$download_json" | jq -r '.end.sum_received.bits_per_second // 0' 2>/dev/null)
        local download_mbps=$(echo "scale=2; $download_bps / 1000000" | bc 2>/dev/null || echo "0")

        # Evaluate status
        local avg_mbps=$(echo "scale=2; ($upload_mbps + $download_mbps) / 2" | bc 2>/dev/null || echo "0")
        local drone_status="$STATUS_GOOD"

        if (( $(echo "$avg_mbps < $THRESHOLD_TCP_THROUGHPUT_FAIL" | bc -l) )); then
            drone_status="$STATUS_FAIL"
            overall_status="$STATUS_FAIL"
        elif (( $(echo "$avg_mbps < $THRESHOLD_TCP_THROUGHPUT_WARN" | bc -l) )); then
            drone_status="$STATUS_WARN"
            if [ "$overall_status" != "$STATUS_FAIL" ]; then
                overall_status="$STATUS_WARN"
            fi
        fi

        # Print results
        local color=$(status_color "$drone_status")
        echo -e "  ${color}[$drone_status]${COLOR_NC} Upload: ${upload_mbps} Mbps (retrans: $upload_retransmits)"
        echo -e "            Download: ${download_mbps} Mbps"
        echo ""

        if [ "$VERBOSE" = true ]; then
            echo "  Upload details:"
            echo "$upload_json" | jq '.end.sum_sent' 2>/dev/null | sed 's/^/    /'
            echo "  Download details:"
            echo "$download_json" | jq '.end.sum_received' 2>/dev/null | sed 's/^/    /'
            echo ""
        fi

        # Build JSON output
        if [ -n "$OUTPUT_JSON" ]; then
            if [ "$is_first" != true ]; then
                results_json+=","
            fi
            is_first=false

            results_json+="
    \"$drone\": {
      \"ip\": \"$ip\",
      \"upload_mbps\": $upload_mbps,
      \"upload_retransmits\": $upload_retransmits,
      \"download_mbps\": $download_mbps,
      \"avg_mbps\": $avg_mbps,
      \"status\": \"$drone_status\"
    }"
        fi
    done

    local color=$(status_color "$overall_status")
    echo -e "Overall TCP throughput: ${color}$overall_status${COLOR_NC}"

    # Write JSON output
    if [ -n "$OUTPUT_JSON" ]; then
        local timestamp=$(date -Iseconds)
        cat > "$OUTPUT_JSON" << EOF
{
  "test": "throughput_tcp",
  "timestamp": "$timestamp",
  "config": {
    "duration_seconds": $TEST_DURATION,
    "thresholds": {
      "good_mbps": $THRESHOLD_TCP_THROUGHPUT_GOOD,
      "warn_mbps": $THRESHOLD_TCP_THROUGHPUT_WARN,
      "fail_mbps": $THRESHOLD_TCP_THROUGHPUT_FAIL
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
echo "Test 02: TCP Throughput"
echo "============================================"
echo ""

run_tcp_throughput_test
exit $?
