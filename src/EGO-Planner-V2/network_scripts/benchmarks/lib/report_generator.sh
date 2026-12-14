#!/bin/bash
# Report Generator
# Generates a markdown report from benchmark JSON results

RESULTS_DIR="$1"
SUMMARY_ONLY=false

if [ "$2" = "--summary" ]; then
    SUMMARY_ONLY=true
fi

if [ -z "$RESULTS_DIR" ] || [ ! -d "$RESULTS_DIR" ]; then
    echo "Usage: $0 <results_directory> [--summary]" >&2
    exit 1
fi

# =============================================================================
# HELPER FUNCTIONS
# =============================================================================

get_json_value() {
    local file=$1
    local key=$2
    jq -r "$key // \"N/A\"" "$file" 2>/dev/null
}

status_emoji() {
    case "$1" in
        "HEALTHY") echo "+" ;;
        "DEGRADED") echo "~" ;;
        "CRITICAL") echo "!" ;;
        *) echo "?" ;;
    esac
}

# =============================================================================
# GENERATE REPORT
# =============================================================================

generate_report() {
    local timestamp=$(basename "$RESULTS_DIR")

    cat << EOF
# Mesh Network Benchmark Report

**Generated:** $timestamp
**Results Directory:** $RESULTS_DIR

---

## Executive Summary

EOF

    # Collect overall statuses
    local statuses=()
    local overall="HEALTHY"

    for json in "$RESULTS_DIR"/*.json; do
        if [ -f "$json" ]; then
            local status=$(get_json_value "$json" ".overall_status")
            statuses+=("$status")
            if [ "$status" = "CRITICAL" ]; then
                overall="CRITICAL"
            elif [ "$status" = "DEGRADED" ] && [ "$overall" != "CRITICAL" ]; then
                overall="DEGRADED"
            fi
        fi
    done

    local emoji=$(status_emoji "$overall")
    echo "**Overall Status:** \`[$emoji] $overall\`"
    echo ""

    # Summary table
    cat << EOF
| Test | Status | Key Metric |
|------|--------|------------|
EOF

    # Connectivity
    if [ -f "$RESULTS_DIR/connectivity.json" ]; then
        local status=$(get_json_value "$RESULTS_DIR/connectivity.json" ".overall_status")
        local emoji=$(status_emoji "$status")
        # Get average RTT across all drones
        local avg_rtt=$(jq -r '[.results[].rtt_avg_ms] | add / length | floor' "$RESULTS_DIR/connectivity.json" 2>/dev/null || echo "N/A")
        echo "| Connectivity | \`[$emoji] $status\` | Avg RTT: ${avg_rtt}ms |"
    fi

    # TCP Throughput
    if [ -f "$RESULTS_DIR/throughput_tcp.json" ]; then
        local status=$(get_json_value "$RESULTS_DIR/throughput_tcp.json" ".overall_status")
        local emoji=$(status_emoji "$status")
        local avg_mbps=$(jq -r '[.results[].avg_mbps] | add / length | . * 10 | floor / 10' "$RESULTS_DIR/throughput_tcp.json" 2>/dev/null || echo "N/A")
        echo "| TCP Throughput | \`[$emoji] $status\` | Avg: ${avg_mbps} Mbps |"
    fi

    # UDP Throughput
    if [ -f "$RESULTS_DIR/throughput_udp.json" ]; then
        local status=$(get_json_value "$RESULTS_DIR/throughput_udp.json" ".overall_status")
        local emoji=$(status_emoji "$status")
        local max_mbps=$(jq -r '[.results[].max_throughput_mbps] | max | . * 10 | floor / 10' "$RESULTS_DIR/throughput_udp.json" 2>/dev/null || echo "N/A")
        echo "| UDP Throughput | \`[$emoji] $status\` | Max: ${max_mbps} Mbps |"
    fi

    # Jitter
    if [ -f "$RESULTS_DIR/jitter.json" ]; then
        local status=$(get_json_value "$RESULTS_DIR/jitter.json" ".overall_status")
        local emoji=$(status_emoji "$status")
        local avg_jitter=$(jq -r '[.results[].jitter_ms] | add / length | . * 100 | floor / 100' "$RESULTS_DIR/jitter.json" 2>/dev/null || echo "N/A")
        echo "| Jitter | \`[$emoji] $status\` | Avg: ${avg_jitter}ms |"
    fi

    # Broadcast
    if [ -f "$RESULTS_DIR/broadcast.json" ]; then
        local status=$(get_json_value "$RESULTS_DIR/broadcast.json" ".overall_status")
        local emoji=$(status_emoji "$status")
        local delivery=$(get_json_value "$RESULTS_DIR/broadcast.json" ".average_delivery_pct")
        echo "| Broadcast | \`[$emoji] $status\` | Delivery: ${delivery}% |"
    fi

    # Batman Health
    if [ -f "$RESULTS_DIR/batman_health.json" ]; then
        local status=$(get_json_value "$RESULTS_DIR/batman_health.json" ".overall_status")
        local emoji=$(status_emoji "$status")
        local avg_tq=$(get_json_value "$RESULTS_DIR/batman_health.json" ".originators.tq_avg")
        echo "| Batman Health | \`[$emoji] $status\` | Avg TQ: ${avg_tq}/255 |"
    fi

    # Concurrent Load
    if [ -f "$RESULTS_DIR/concurrent_load.json" ]; then
        local status=$(get_json_value "$RESULTS_DIR/concurrent_load.json" ".overall_status")
        local emoji=$(status_emoji "$status")
        local delivery=$(get_json_value "$RESULTS_DIR/concurrent_load.json" ".summary.overall_delivery_pct")
        echo "| Concurrent Load | \`[$emoji] $status\` | Delivery: ${delivery}% |"
    fi

    # Application Test
    if [ -f "$RESULTS_DIR/application_test.json" ]; then
        local status=$(get_json_value "$RESULTS_DIR/application_test.json" ".overall_status")
        local emoji=$(status_emoji "$status")
        local delivery=$(get_json_value "$RESULTS_DIR/application_test.json" ".summary.overall_delivery_pct")
        echo "| Application Test | \`[$emoji] $status\` | Delivery: ${delivery}% |"
    fi

    echo ""
    echo "---"
    echo ""

    if [ "$SUMMARY_ONLY" = true ]; then
        return
    fi

    # =============================================================================
    # DETAILED RESULTS
    # =============================================================================

    cat << EOF
## Detailed Results

### 1. Connectivity Test

Tests basic network reachability and latency using ICMP ping.

EOF

    if [ -f "$RESULTS_DIR/connectivity.json" ]; then
        echo "| Drone | RTT Avg | RTT Min | RTT Max | Loss | Status |"
        echo "|-------|---------|---------|---------|------|--------|"

        jq -r '.results | to_entries[] | "| \(.key) | \(.value.rtt_avg_ms)ms | \(.value.rtt_min_ms)ms | \(.value.rtt_max_ms)ms | \(.value.packet_loss_pct)% | `\(.value.status)` |"' "$RESULTS_DIR/connectivity.json" 2>/dev/null
    else
        echo "*Test not run*"
    fi

    echo ""

    cat << EOF
### 2. TCP Throughput

Measures reliable TCP throughput using iperf3.

EOF

    if [ -f "$RESULTS_DIR/throughput_tcp.json" ]; then
        echo "| Drone | Upload | Download | Retransmits | Status |"
        echo "|-------|--------|----------|-------------|--------|"

        jq -r '.results | to_entries[] | "| \(.key) | \(.value.upload_mbps) Mbps | \(.value.download_mbps) Mbps | \(.value.upload_retransmits) | `\(.value.status)` |"' "$RESULTS_DIR/throughput_tcp.json" 2>/dev/null
    else
        echo "*Test not run*"
    fi

    echo ""

    cat << EOF
### 3. UDP Throughput

Tests UDP throughput at various bandwidth levels to find saturation point.

EOF

    if [ -f "$RESULTS_DIR/throughput_udp.json" ]; then
        echo "| Drone | Max Throughput | Saturation Point | Best Loss | Status |"
        echo "|-------|----------------|------------------|-----------|--------|"

        jq -r '.results | to_entries[] | "| \(.key) | \(.value.max_throughput_mbps) Mbps | \(.value.saturation_bandwidth) | \(.value.best_loss_pct)% | `\(.value.status)` |"' "$RESULTS_DIR/throughput_udp.json" 2>/dev/null
    else
        echo "*Test not run*"
    fi

    echo ""

    cat << EOF
### 4. Jitter Test

Measures latency variation over time (critical for real-time control).

EOF

    if [ -f "$RESULTS_DIR/jitter.json" ]; then
        echo "| Drone | Jitter | Latency Avg | P95 | P99 | Status |"
        echo "|-------|--------|-------------|-----|-----|--------|"

        jq -r '.results | to_entries[] | "| \(.key) | \(.value.jitter_ms)ms | \(.value.latency_avg_ms)ms | \(.value.latency_p95_ms)ms | \(.value.latency_p99_ms)ms | `\(.value.status)` |"' "$RESULTS_DIR/jitter.json" 2>/dev/null
    else
        echo "*Test not run*"
    fi

    echo ""

    cat << EOF
### 5. Broadcast Test

Tests UDP broadcast delivery rate from GCS to all drones.

EOF

    if [ -f "$RESULTS_DIR/broadcast.json" ]; then
        local packets_sent=$(get_json_value "$RESULTS_DIR/broadcast.json" ".config.packets_sent")
        echo "Packets sent: $packets_sent"
        echo ""
        echo "| Drone | Received | Delivery | Duplicates | Gaps | Status |"
        echo "|-------|----------|----------|------------|------|--------|"

        jq -r '.results | to_entries[] | "| \(.key) | \(.value.packets_received) | \(.value.delivery_pct)% | \(.value.duplicates) | \(.value.sequence_gaps) | `\(.value.status)` |"' "$RESULTS_DIR/broadcast.json" 2>/dev/null
    else
        echo "*Test not run*"
    fi

    echo ""

    cat << EOF
### 6. Batman-adv Health

Checks batman-adv mesh network status and routing quality.

EOF

    if [ -f "$RESULTS_DIR/batman_health.json" ]; then
        local bat0_up=$(get_json_value "$RESULTS_DIR/batman_health.json" ".gcs_status.bat0_up")
        local bat0_ip=$(get_json_value "$RESULTS_DIR/batman_health.json" ".gcs_status.bat0_ip")
        local neighbor_count=$(get_json_value "$RESULTS_DIR/batman_health.json" ".neighbors.count")

        echo "**GCS Status:** bat0 up: $bat0_up, IP: $bat0_ip"
        echo "**Direct Neighbors:** $neighbor_count"
        echo ""

        echo "**Originators (Routing Table):**"
        echo ""
        echo "| Originator | Drone | TQ | Nexthop | Status |"
        echo "|------------|-------|-----|---------|--------|"

        jq -r '.originators.list[]? | "| \(.originator) | \(.drone) | \(.tq)/255 | \(.nexthop) | `\(.tq_status)` |"' "$RESULTS_DIR/batman_health.json" 2>/dev/null
    else
        echo "*Test not run*"
    fi

    echo ""

    cat << EOF
### 7. Concurrent Load Test

Simulates realistic multi-drone traffic with all drones transmitting simultaneously.

EOF

    if [ -f "$RESULTS_DIR/concurrent_load.json" ]; then
        local duration=$(get_json_value "$RESULTS_DIR/concurrent_load.json" ".config.duration_seconds")
        local odom_hz=$(get_json_value "$RESULTS_DIR/concurrent_load.json" ".config.odom_hz")

        echo "**Configuration:** ${odom_hz}Hz odometry for ${duration}s"
        echo ""
        echo "| Drone | Received | Expected | Delivery | Gaps | Status |"
        echo "|-------|----------|----------|----------|------|--------|"

        jq -r '.results | to_entries[] | "| \(.key) | \(.value.received_packets) | \(.value.expected_packets) | \(.value.delivery_pct)% | \(.value.sequence_gaps) | `\(.value.status)` |"' "$RESULTS_DIR/concurrent_load.json" 2>/dev/null
    else
        echo "*Test not run*"
    fi

    echo ""

    cat << EOF
### 8. Application Test

Simulates swarm_bridge message format at realistic rates (70Hz odometry).

EOF

    if [ -f "$RESULTS_DIR/application_test.json" ]; then
        local duration=$(get_json_value "$RESULTS_DIR/application_test.json" ".config.duration_seconds")
        local odom_hz=$(get_json_value "$RESULTS_DIR/application_test.json" ".config.odom_hz")

        echo "**Configuration:** ${odom_hz}Hz for ${duration}s"
        echo ""
        echo "| Drone | Received | Delivery | Latency Avg | Gaps | Status |"
        echo "|-------|----------|----------|-------------|------|--------|"

        jq -r '.results | to_entries[] | "| \(.key) | \(.value.packets_received) | \(.value.delivery_pct | . * 10 | floor / 10)% | \(.value.latency_avg_ms | . * 100 | floor / 100)ms | \(.value.sequence_gaps) | `\(.value.status)` |"' "$RESULTS_DIR/application_test.json" 2>/dev/null
    else
        echo "*Test not run*"
    fi

    echo ""
    echo "---"
    echo ""

    # =============================================================================
    # RECOMMENDATIONS
    # =============================================================================

    cat << EOF
## Recommendations

Based on the benchmark results:

EOF

    # Analyze results and provide recommendations
    if [ -f "$RESULTS_DIR/connectivity.json" ]; then
        local conn_status=$(get_json_value "$RESULTS_DIR/connectivity.json" ".overall_status")
        if [ "$conn_status" = "DEGRADED" ] || [ "$conn_status" = "CRITICAL" ]; then
            echo "### High Latency / Packet Loss"
            echo ""
            echo "- Check physical distance between drones"
            echo "- Look for obstacles or interference sources"
            echo "- Consider changing WiFi channel"
            echo "- Verify antenna orientation"
            echo ""
        fi
    fi

    if [ -f "$RESULTS_DIR/throughput_udp.json" ]; then
        local udp_status=$(get_json_value "$RESULTS_DIR/throughput_udp.json" ".overall_status")
        if [ "$udp_status" = "DEGRADED" ] || [ "$udp_status" = "CRITICAL" ]; then
            echo "### Low UDP Throughput"
            echo ""
            echo "- Consider using 5GHz band (less interference)"
            echo "- Reduce odometry broadcast rate if possible"
            echo "- Check for WiFi congestion in the area"
            echo ""
        fi
    fi

    if [ -f "$RESULTS_DIR/batman_health.json" ]; then
        local tq_avg=$(get_json_value "$RESULTS_DIR/batman_health.json" ".originators.tq_avg")
        if [ "$tq_avg" != "N/A" ] && [ "$tq_avg" -lt 150 ]; then
            echo "### Low Batman-adv TQ Values"
            echo ""
            echo "Batman-adv Transmission Quality (TQ) is low, indicating poor mesh link quality."
            echo ""
            echo "**Tuning options:**"
            echo "\`\`\`bash"
            echo "# Reduce OGM interval (faster route updates, more overhead)"
            echo "sudo batctl it 500"
            echo ""
            echo "# Lower hop penalty (prefer multi-hop routes)"
            echo "sudo batctl hp 10"
            echo ""
            echo "# Disable network coding (reduces latency)"
            echo "sudo batctl nc 0"
            echo "\`\`\`"
            echo ""
        fi
    fi

    if [ -f "$RESULTS_DIR/concurrent_load.json" ] || [ -f "$RESULTS_DIR/application_test.json" ]; then
        local load_status="HEALTHY"
        [ -f "$RESULTS_DIR/concurrent_load.json" ] && load_status=$(get_json_value "$RESULTS_DIR/concurrent_load.json" ".overall_status")
        local app_status="HEALTHY"
        [ -f "$RESULTS_DIR/application_test.json" ] && app_status=$(get_json_value "$RESULTS_DIR/application_test.json" ".overall_status")

        if [ "$load_status" = "CRITICAL" ] || [ "$app_status" = "CRITICAL" ]; then
            echo "### Poor Performance Under Load"
            echo ""
            echo "The mesh network struggles under realistic swarm traffic."
            echo ""
            echo "**Options:**"
            echo "- Reduce odometry broadcast rate (currently 70Hz)"
            echo "- Implement message compression"
            echo "- Use 5GHz mesh for higher bandwidth"
            echo "- Consider wired backhaul for GCS"
            echo ""
        fi
    fi

    echo "---"
    echo ""
    echo "*Report generated by EGO-Planner-V2 Mesh Benchmark Suite*"
}

# =============================================================================
# RUN
# =============================================================================

generate_report
