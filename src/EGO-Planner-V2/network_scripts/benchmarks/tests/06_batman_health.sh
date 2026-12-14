#!/bin/bash
# Test 06: Batman-adv Health Metrics
# Collects batman-adv specific metrics: TQ, neighbors, routing, statistics

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../lib/benchmark_common.sh"

# =============================================================================
# CONFIGURATION
# =============================================================================

OUTPUT_JSON=""
VERBOSE=false

usage() {
    echo "Usage: $0 [OPTIONS]"
    echo ""
    echo "Options:"
    echo "  --json FILE      Output results to JSON file"
    echo "  --verbose        Show detailed output"
    echo "  --help           Show this help"
    exit 0
}

while [[ $# -gt 0 ]]; do
    case $1 in
        --json) OUTPUT_JSON="$2"; shift 2 ;;
        --verbose) VERBOSE=true; shift ;;
        --help) usage ;;
        *) log_error "Unknown option: $1"; exit 1 ;;
    esac
done

# =============================================================================
# HELPER FUNCTIONS
# =============================================================================

check_batman_loaded() {
    if lsmod | grep -q "^batman_adv"; then
        return 0
    else
        return 1
    fi
}

check_bat0_up() {
    if ip link show bat0 &>/dev/null; then
        return 0
    else
        return 1
    fi
}

get_neighbors() {
    # Returns: MAC last-seen interface
    sudo batctl n 2>/dev/null | grep -v "^IF" | awk '{print $2, $3, $1}'
}

get_originators() {
    # Returns: Originator last-seen TQ Nexthop outgoingIF
    # Format: xx:xx:xx:xx:xx:xx 0.123s (234) xx:xx:xx:xx:xx:xx [wlan0]
    sudo batctl o 2>/dev/null | grep -v "^Originator" | grep -v "^\*" | while read -r line; do
        if [[ "$line" =~ ^([0-9a-f:]+)[[:space:]]+([0-9.]+s)[[:space:]]+\(([0-9]+)\)[[:space:]]+([0-9a-f:]+)[[:space:]]+\[([^\]]+)\] ]]; then
            echo "${BASH_REMATCH[1]} ${BASH_REMATCH[2]} ${BASH_REMATCH[3]} ${BASH_REMATCH[4]} ${BASH_REMATCH[5]}"
        fi
    done
}

get_statistics() {
    sudo batctl s 2>/dev/null
}

get_interfaces() {
    sudo batctl if 2>/dev/null | awk '{print $1, $2}'
}

mac_to_drone() {
    local mac=$1
    # Try to resolve MAC to drone name via ARP table or known MACs
    # This is a simple lookup - in practice you might have a MAC->name mapping

    for drone in "${!DRONE_IPS[@]}"; do
        local ip="${DRONE_IPS[$drone]}"
        local drone_mac=$(arp -n "$ip" 2>/dev/null | grep -oE '([0-9a-f]{2}:){5}[0-9a-f]{2}')
        if [ "$drone_mac" = "$mac" ]; then
            echo "$drone"
            return
        fi
    done
    echo "unknown"
}

# =============================================================================
# MAIN TEST
# =============================================================================

run_batman_health_test() {
    log_info "Starting batman-adv health test..."
    echo ""

    local overall_status="$STATUS_GOOD"

    # Check batman-adv module
    log_test "Checking batman-adv module..."
    if check_batman_loaded; then
        log_success "batman-adv module loaded"
    else
        log_error "batman-adv module not loaded"
        overall_status="$STATUS_FAIL"
    fi

    # Check bat0 interface
    log_test "Checking bat0 interface..."
    if check_bat0_up; then
        local bat0_ip=$(ip -4 addr show bat0 2>/dev/null | grep -oP 'inet \K[\d.]+')
        log_success "bat0 interface up (IP: $bat0_ip)"
    else
        log_error "bat0 interface not found"
        overall_status="$STATUS_FAIL"
    fi
    echo ""

    # Get interfaces
    log_test "Mesh interfaces:"
    local interfaces=$(get_interfaces)
    local interfaces_json="["
    local is_first_if=true
    while read -r iface status; do
        if [ -n "$iface" ]; then
            echo "  $iface: $status"
            if [ "$is_first_if" != true ]; then
                interfaces_json+=","
            fi
            is_first_if=false
            interfaces_json+="{\"interface\": \"$iface\", \"status\": \"$status\"}"
        fi
    done <<< "$interfaces"
    interfaces_json+="]"
    echo ""

    # Get neighbors (direct links)
    log_test "Direct neighbors:"
    local neighbors=$(get_neighbors)
    local neighbor_count=0
    local neighbors_json="["
    local is_first_nb=true
    while read -r mac last_seen iface; do
        if [ -n "$mac" ]; then
            neighbor_count=$((neighbor_count + 1))
            local drone_name=$(mac_to_drone "$mac")
            echo "  $mac ($drone_name) - last seen: $last_seen via $iface"

            if [ "$is_first_nb" != true ]; then
                neighbors_json+=","
            fi
            is_first_nb=false
            neighbors_json+="{\"mac\": \"$mac\", \"drone\": \"$drone_name\", \"last_seen\": \"$last_seen\", \"interface\": \"$iface\"}"
        fi
    done <<< "$neighbors"
    neighbors_json+="]"

    if [ $neighbor_count -eq 0 ]; then
        log_warn "No direct neighbors found"
        if [ "$overall_status" != "$STATUS_FAIL" ]; then
            overall_status="$STATUS_WARN"
        fi
    else
        log_success "$neighbor_count direct neighbor(s)"
    fi
    echo ""

    # Get originators (routing table with TQ)
    log_test "Originator table (routing quality):"
    local originators=$(get_originators)
    local originators_json="["
    local is_first_orig=true
    local min_tq=255
    local max_tq=0
    local tq_sum=0
    local tq_count=0

    while read -r orig last_seen tq nexthop out_if; do
        if [ -n "$orig" ]; then
            local drone_name=$(mac_to_drone "$orig")
            local tq_status=$(evaluate_tq "$tq")
            local color=$(status_color "$tq_status")

            echo -e "  $orig ($drone_name): ${color}TQ=$tq${COLOR_NC} via $nexthop [$out_if] (seen: $last_seen)"

            # Track TQ stats
            if [ "$tq" -lt "$min_tq" ]; then min_tq=$tq; fi
            if [ "$tq" -gt "$max_tq" ]; then max_tq=$tq; fi
            tq_sum=$((tq_sum + tq))
            tq_count=$((tq_count + 1))

            # Update overall status based on TQ
            if [ "$tq_status" = "$STATUS_FAIL" ]; then
                overall_status="$STATUS_FAIL"
            elif [ "$tq_status" = "$STATUS_WARN" ] && [ "$overall_status" != "$STATUS_FAIL" ]; then
                overall_status="$STATUS_WARN"
            fi

            if [ "$is_first_orig" != true ]; then
                originators_json+=","
            fi
            is_first_orig=false
            originators_json+="{\"originator\": \"$orig\", \"drone\": \"$drone_name\", \"tq\": $tq, \"tq_status\": \"$tq_status\", \"nexthop\": \"$nexthop\", \"interface\": \"$out_if\", \"last_seen\": \"$last_seen\"}"
        fi
    done <<< "$originators"
    originators_json+="]"

    if [ $tq_count -eq 0 ]; then
        log_warn "No originators in routing table"
        min_tq=0
        max_tq=0
    else
        local avg_tq=$((tq_sum / tq_count))
        echo ""
        log_info "TQ Summary: min=$min_tq, max=$max_tq, avg=$avg_tq (out of 255)"
    fi
    echo ""

    # Get statistics
    log_test "Batman-adv statistics:"
    local stats=$(get_statistics)
    local tx_packets=0
    local rx_packets=0
    local mgmt_tx=0
    local mgmt_rx=0

    while IFS=':' read -r key value; do
        key=$(echo "$key" | xargs)
        value=$(echo "$value" | xargs)

        case "$key" in
            "tx") tx_packets=$value ;;
            "rx") rx_packets=$value ;;
            "mgmt_tx") mgmt_tx=$value ;;
            "mgmt_rx") mgmt_rx=$value ;;
        esac

        if [ "$VERBOSE" = true ]; then
            echo "  $key: $value"
        fi
    done <<< "$stats"

    echo "  TX packets: $tx_packets"
    echo "  RX packets: $rx_packets"
    echo "  Management TX: $mgmt_tx"
    echo "  Management RX: $mgmt_rx"
    echo ""

    # Final status
    local color=$(status_color "$overall_status")
    echo -e "Overall batman-adv health: ${color}$overall_status${COLOR_NC}"

    # Write JSON output
    if [ -n "$OUTPUT_JSON" ]; then
        local timestamp=$(date -Iseconds)
        local avg_tq_json=0
        if [ $tq_count -gt 0 ]; then
            avg_tq_json=$((tq_sum / tq_count))
        fi

        cat > "$OUTPUT_JSON" << EOF
{
  "test": "batman_health",
  "timestamp": "$timestamp",
  "config": {
    "thresholds": {
      "tq_good": $THRESHOLD_OGM_QUALITY_GOOD,
      "tq_warn": $THRESHOLD_OGM_QUALITY_WARN,
      "tq_fail": $THRESHOLD_OGM_QUALITY_FAIL
    }
  },
  "overall_status": "$overall_status",
  "gcs_status": {
    "module_loaded": $(check_batman_loaded && echo "true" || echo "false"),
    "bat0_up": $(check_bat0_up && echo "true" || echo "false"),
    "bat0_ip": "$bat0_ip"
  },
  "interfaces": $interfaces_json,
  "neighbors": {
    "count": $neighbor_count,
    "list": $neighbors_json
  },
  "originators": {
    "count": $tq_count,
    "tq_min": $min_tq,
    "tq_max": $max_tq,
    "tq_avg": $avg_tq_json,
    "list": $originators_json
  },
  "statistics": {
    "tx_packets": $tx_packets,
    "rx_packets": $rx_packets,
    "mgmt_tx": $mgmt_tx,
    "mgmt_rx": $mgmt_rx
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

echo "============================================"
echo "Test 06: Batman-adv Health"
echo "============================================"
echo ""

run_batman_health_test
exit $?
