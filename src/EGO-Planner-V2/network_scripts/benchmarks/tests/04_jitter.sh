#!/bin/bash
# Test 04: Jitter Measurement
# Measures latency variation over time (critical for real-time control)

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../lib/benchmark_common.sh"

# =============================================================================
# CONFIGURATION
# =============================================================================

OUTPUT_JSON=""
VERBOSE=false
TARGET_DRONE=""
SAMPLES="$JITTER_SAMPLES"
INTERVAL="$JITTER_INTERVAL"

usage() {
    echo "Usage: $0 [OPTIONS]"
    echo ""
    echo "Options:"
    echo "  --json FILE      Output results to JSON file"
    echo "  --verbose        Show detailed output"
    echo "  --target DRONE   Test only specific drone"
    echo "  --samples N      Number of samples (default: $SAMPLES)"
    echo "  --interval S     Interval between samples in seconds (default: $INTERVAL)"
    echo "  --help           Show this help"
    exit 0
}

while [[ $# -gt 0 ]]; do
    case $1 in
        --json) OUTPUT_JSON="$2"; shift 2 ;;
        --verbose) VERBOSE=true; shift ;;
        --target) TARGET_DRONE="$2"; shift 2 ;;
        --samples) SAMPLES="$2"; shift 2 ;;
        --interval) INTERVAL="$2"; shift 2 ;;
        --help) usage ;;
        *) log_error "Unknown option: $1"; exit 1 ;;
    esac
done

# =============================================================================
# HELPER FUNCTIONS
# =============================================================================

measure_latency() {
    local ip=$1
    # Extract actual RTT from ping output (more accurate than shell timing)
    local ping_output=$(ping -c 1 -W 1 "$ip" 2>/dev/null)
    local rtt=$(echo "$ping_output" | grep -oP 'time[=<]\K[0-9.]+')
    if [ -n "$rtt" ]; then
        echo "$rtt"
    else
        # Return empty on failure (will be filtered out)
        echo ""
    fi
}

collect_latency_samples() {
    local ip=$1
    local samples=$2
    local interval=$3
    local temp_file=$4

    for ((i=1; i<=samples; i++)); do
        local latency=$(measure_latency "$ip")
        # Only record valid measurements (non-empty)
        if [ -n "$latency" ]; then
            echo "$latency" >> "$temp_file"
        fi

        # Progress indicator
        if [ $((i % 50)) -eq 0 ]; then
            echo -ne "  Progress: $i / $samples\r"
        fi

        sleep "$interval"
    done
    echo ""
}

# =============================================================================
# MAIN TEST
# =============================================================================

run_jitter_test() {
    log_info "Starting jitter test..."
    log_info "Samples: $SAMPLES, Interval: ${INTERVAL}s"
    local total_time=$(echo "scale=1; $SAMPLES * $INTERVAL" | bc)
    log_info "Estimated duration: ${total_time}s per drone"
    echo ""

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

        # Create temp file for samples
        local temp_file="/tmp/bench_jitter_${drone}.tmp"
        rm -f "$temp_file"

        # Collect samples
        collect_latency_samples "$ip" "$SAMPLES" "$INTERVAL" "$temp_file"

        # Calculate statistics
        local stats=$(calc_stats "$temp_file")
        read -r min_lat avg_lat max_lat stddev p95 p99 count <<< "$stats"

        # Calculate jitter (mean absolute difference between consecutive samples)
        local jitter=$(calc_jitter "$temp_file")

        # Evaluate status
        local drone_status=$(evaluate_jitter "$jitter")

        if [ "$drone_status" = "$STATUS_FAIL" ]; then
            overall_status="$STATUS_FAIL"
        elif [ "$drone_status" = "$STATUS_WARN" ] && [ "$overall_status" != "$STATUS_FAIL" ]; then
            overall_status="$STATUS_WARN"
        fi

        # Print results
        local color=$(status_color "$drone_status")
        echo -e "  ${color}[$drone_status]${COLOR_NC} Latency: avg=${avg_lat}ms, min=${min_lat}ms, max=${max_lat}ms"
        echo -e "            Jitter: ${jitter}ms, stddev: ${stddev}ms"
        echo -e "            Percentiles: p95=${p95}ms, p99=${p99}ms"

        if [ "$VERBOSE" = true ]; then
            echo "  Raw samples (first 10):"
            head -10 "$temp_file" | sed 's/^/    /'
            echo ""
        fi

        # Build JSON output
        if [ -n "$OUTPUT_JSON" ]; then
            if [ "$is_first" != true ]; then
                results_json+=","
            fi
            is_first=false

            # Get all samples as array for detailed analysis
            local samples_array=$(cat "$temp_file" | head -100 | jq -R 'tonumber' | jq -s '.')

            results_json+="
    \"$drone\": {
      \"ip\": \"$ip\",
      \"samples_collected\": $count,
      \"latency_min_ms\": $min_lat,
      \"latency_avg_ms\": $avg_lat,
      \"latency_max_ms\": $max_lat,
      \"latency_stddev_ms\": $stddev,
      \"latency_p95_ms\": $p95,
      \"latency_p99_ms\": $p99,
      \"jitter_ms\": $jitter,
      \"status\": \"$drone_status\",
      \"sample_preview\": $samples_array
    }"
        fi

        # Cleanup
        rm -f "$temp_file"
        echo ""
    done

    local color=$(status_color "$overall_status")
    echo -e "Overall jitter: ${color}$overall_status${COLOR_NC}"

    # Write JSON output
    if [ -n "$OUTPUT_JSON" ]; then
        local timestamp=$(date -Iseconds)
        cat > "$OUTPUT_JSON" << EOF
{
  "test": "jitter",
  "timestamp": "$timestamp",
  "config": {
    "samples": $SAMPLES,
    "interval_seconds": $INTERVAL,
    "thresholds": {
      "good_ms": $THRESHOLD_JITTER_GOOD,
      "warn_ms": $THRESHOLD_JITTER_WARN,
      "fail_ms": $THRESHOLD_JITTER_FAIL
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
echo "Test 04: Jitter Measurement"
echo "============================================"
echo ""

run_jitter_test
exit $?
