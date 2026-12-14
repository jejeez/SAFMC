#!/bin/bash
# Test 01: Basic Connectivity & Latency
# Measures ping RTT and packet loss to all drones

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../lib/benchmark_common.sh"

# =============================================================================
# CONFIGURATION
# =============================================================================

OUTPUT_JSON=""
VERBOSE=false
TARGET_DRONE=""

usage() {
    echo "Usage: $0 [OPTIONS]"
    echo ""
    echo "Options:"
    echo "  --json FILE      Output results to JSON file"
    echo "  --verbose        Show detailed output"
    echo "  --target DRONE   Test only specific drone (Drone 0, Drone 1, Drone 2)"
    echo "  --count N        Number of pings (default: $PING_COUNT)"
    echo "  --help           Show this help"
    exit 0
}

# Parse arguments
while [[ $# -gt 0 ]]; do
    case $1 in
        --json) OUTPUT_JSON="$2"; shift 2 ;;
        --verbose) VERBOSE=true; shift ;;
        --target) TARGET_DRONE="$2"; shift 2 ;;
        --count) PING_COUNT="$2"; shift 2 ;;
        --help) usage ;;
        *) log_error "Unknown option: $1"; exit 1 ;;
    esac
done

# =============================================================================
# MAIN TEST
# =============================================================================

run_connectivity_test() {
    log_info "Starting connectivity test..."
    log_info "Ping count: $PING_COUNT, Interval: ${PING_INTERVAL}s"
    echo ""

    local results_json=""
    local is_first=true
    local overall_status="$STATUS_GOOD"

    # Determine which drones to test
    local drones_to_test=()
    if [ -n "$TARGET_DRONE" ]; then
        if [ -z "${DRONE_IPS[$TARGET_DRONE]}" ]; then
            log_error "Unknown drone: $TARGET_DRONE"
            exit 1
        fi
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

        # Run ping test
        local ping_output=$(ping -c "$PING_COUNT" -i "$PING_INTERVAL" -W "$PING_TIMEOUT" "$ip" 2>&1)
        local ping_exit=$?

        # Parse results
        local packet_loss=100
        local rtt_min=0
        local rtt_avg=0
        local rtt_max=0
        local rtt_mdev=0
        local reachable=false

        if [ $ping_exit -eq 0 ]; then
            reachable=true

            # Extract packet loss
            packet_loss=$(echo "$ping_output" | grep -oP '\d+(?=% packet loss)' || echo "100")

            # Extract RTT statistics (format: min/avg/max/mdev)
            local rtt_line=$(echo "$ping_output" | grep -oP 'rtt min/avg/max/mdev = \K[\d./]+')
            if [ -n "$rtt_line" ]; then
                rtt_min=$(echo "$rtt_line" | cut -d'/' -f1)
                rtt_avg=$(echo "$rtt_line" | cut -d'/' -f2)
                rtt_max=$(echo "$rtt_line" | cut -d'/' -f3)
                rtt_mdev=$(echo "$rtt_line" | cut -d'/' -f4)
            fi
        fi

        # Evaluate status
        local rtt_status=$(evaluate_rtt "$rtt_avg")
        local loss_status=$(evaluate_loss "$packet_loss")

        # Determine overall status for this drone
        local drone_status="$STATUS_GOOD"
        if [ "$rtt_status" = "$STATUS_FAIL" ] || [ "$loss_status" = "$STATUS_FAIL" ]; then
            drone_status="$STATUS_FAIL"
            overall_status="$STATUS_FAIL"
        elif [ "$rtt_status" = "$STATUS_WARN" ] || [ "$loss_status" = "$STATUS_WARN" ]; then
            drone_status="$STATUS_WARN"
            if [ "$overall_status" != "$STATUS_FAIL" ]; then
                overall_status="$STATUS_WARN"
            fi
        fi

        # Print results
        local color=$(status_color "$drone_status")
        if [ "$reachable" = true ]; then
            echo -e "  ${color}[$drone_status]${COLOR_NC} RTT: ${rtt_avg}ms (min: ${rtt_min}, max: ${rtt_max}, mdev: ${rtt_mdev})"
            echo -e "            Loss: ${packet_loss}%"
        else
            echo -e "  ${COLOR_RED}[UNREACHABLE]${COLOR_NC} No response from $ip"
        fi

        if [ "$VERBOSE" = true ]; then
            echo "  ---"
            echo "$ping_output" | grep -E "(packets transmitted|rtt)" | sed 's/^/  /'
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
      \"reachable\": $reachable,
      \"rtt_min_ms\": $rtt_min,
      \"rtt_avg_ms\": $rtt_avg,
      \"rtt_max_ms\": $rtt_max,
      \"rtt_stddev_ms\": $rtt_mdev,
      \"packet_loss_pct\": $packet_loss,
      \"packets_sent\": $PING_COUNT,
      \"rtt_status\": \"$rtt_status\",
      \"loss_status\": \"$loss_status\",
      \"status\": \"$drone_status\"
    }"
        fi
    done

    echo ""
    local color=$(status_color "$overall_status")
    echo -e "Overall connectivity: ${color}$overall_status${COLOR_NC}"

    # Write JSON output
    if [ -n "$OUTPUT_JSON" ]; then
        local timestamp=$(date -Iseconds)
        cat > "$OUTPUT_JSON" << EOF
{
  "test": "connectivity",
  "timestamp": "$timestamp",
  "config": {
    "ping_count": $PING_COUNT,
    "ping_interval": $PING_INTERVAL,
    "thresholds": {
      "rtt_good_ms": $THRESHOLD_RTT_GOOD,
      "rtt_warn_ms": $THRESHOLD_RTT_WARN,
      "loss_good_pct": $THRESHOLD_LOSS_GOOD,
      "loss_warn_pct": $THRESHOLD_LOSS_WARN
    }
  },
  "overall_status": "$overall_status",
  "results": {$results_json
  }
}
EOF
        log_info "Results written to: $OUTPUT_JSON"
    fi

    # Return exit code based on status
    case "$overall_status" in
        "$STATUS_GOOD") return 0 ;;
        "$STATUS_WARN") return 1 ;;
        "$STATUS_FAIL") return 2 ;;
    esac
}

# =============================================================================
# RUN
# =============================================================================

echo "============================================"
echo "Test 01: Connectivity & Latency"
echo "============================================"
echo ""

run_connectivity_test
exit $?
