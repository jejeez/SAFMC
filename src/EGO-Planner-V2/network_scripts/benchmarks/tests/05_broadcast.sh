#!/bin/bash
# Test 05: Broadcast Efficiency
# Measures UDP broadcast delivery rate to all drones

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../lib/benchmark_common.sh"

# =============================================================================
# CONFIGURATION
# =============================================================================

OUTPUT_JSON=""
VERBOSE=false
PACKETS="$BROADCAST_PACKETS"
SEND_INTERVAL="$BROADCAST_INTERVAL"
RECV_TIMEOUT="$BROADCAST_TIMEOUT"

usage() {
    echo "Usage: $0 [OPTIONS]"
    echo ""
    echo "Options:"
    echo "  --json FILE      Output results to JSON file"
    echo "  --verbose        Show detailed output"
    echo "  --packets N      Number of packets to send (default: $PACKETS)"
    echo "  --interval S     Interval between packets (default: $SEND_INTERVAL)"
    echo "  --help           Show this help"
    exit 0
}

while [[ $# -gt 0 ]]; do
    case $1 in
        --json) OUTPUT_JSON="$2"; shift 2 ;;
        --verbose) VERBOSE=true; shift ;;
        --packets) PACKETS="$2"; shift 2 ;;
        --interval) SEND_INTERVAL="$2"; shift 2 ;;
        --help) usage ;;
        *) log_error "Unknown option: $1"; exit 1 ;;
    esac
done

# =============================================================================
# HELPER FUNCTIONS
# =============================================================================

start_receiver() {
    local drone=$1
    local recv_file="/tmp/bench_broadcast_recv.log"

    # Start receiver via SSH
    ssh_to_drone "$drone" "rm -f $recv_file; timeout $RECV_TIMEOUT socat -u UDP-RECV:$BENCHMARK_UDP_PORT - > $recv_file 2>/dev/null &"
}

get_received_packets() {
    local drone=$1
    local recv_file="/tmp/bench_broadcast_recv.log"

    # Get received packet count and content
    ssh_to_drone "$drone" "cat $recv_file 2>/dev/null | wc -l"
}

get_received_sequences() {
    local drone=$1
    local recv_file="/tmp/bench_broadcast_recv.log"

    ssh_to_drone "$drone" "cat $recv_file 2>/dev/null | cut -d':' -f1 | sort -n"
}

cleanup_receivers() {
    for drone in "${!DRONE_IPS[@]}"; do
        ssh_to_drone "$drone" "pkill -f 'socat.*UDP-RECV:$BENCHMARK_UDP_PORT' 2>/dev/null; rm -f /tmp/bench_broadcast_recv.log" &
    done
    wait
}

# =============================================================================
# MAIN TEST
# =============================================================================

run_broadcast_test() {
    log_info "Starting broadcast test..."
    log_info "Packets: $PACKETS, Interval: ${SEND_INTERVAL}s"
    log_info "Broadcast address: $BROADCAST_IP:$BENCHMARK_UDP_PORT"
    echo ""

    if ! check_command "socat"; then
        log_error "socat not installed. Run: sudo apt install socat"
        return 1
    fi

    # Start receivers on reachable drones
    log_info "Starting receivers on drones..."
    local reachable_drones=()
    for drone in "${!DRONE_IPS[@]}"; do
        local ip="${DRONE_IPS[$drone]}"
        if ! ping -c 1 -W 2 "$ip" &>/dev/null; then
            log_warn "  Skipping $drone ($ip) - unreachable"
            continue
        fi
        log_info "  Starting receiver on $drone..."
        start_receiver "$drone"
        reachable_drones+=("$drone")
    done
    sleep 2  # Give receivers time to start

    if [ ${#reachable_drones[@]} -eq 0 ]; then
        log_error "No reachable drones to test"
        return 1
    fi

    # Send broadcast packets using Python for efficiency (single socket)
    log_info "Sending $PACKETS broadcast packets..."
    local send_start=$(date +%s%N)

    python3 << PYSEND
import socket
import time

BROADCAST_IP = "$BROADCAST_IP"
PORT = $BENCHMARK_UDP_PORT
PACKETS = $PACKETS
INTERVAL = $SEND_INTERVAL

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, b'bat0')

for seq in range(1, PACKETS + 1):
    timestamp = int(time.time() * 1e9)
    msg = f"{seq}:{timestamp}".encode()
    sock.sendto(msg, (BROADCAST_IP, PORT))

    if seq % 100 == 0:
        print(f"  Sent: {seq} / {PACKETS}", end='\r')

    time.sleep(INTERVAL)

print(f"  Sent: {PACKETS} / {PACKETS}    ")
sock.close()
PYSEND
    echo ""

    local send_end=$(date +%s%N)
    local send_duration=$(echo "scale=2; ($send_end - $send_start) / 1000000000" | bc)
    log_info "Sent $PACKETS packets in ${send_duration}s"

    # Wait for receivers to finish
    log_info "Waiting for receivers to complete..."
    sleep 3

    # Collect results
    log_info "Collecting results..."
    echo ""

    local results_json=""
    local is_first=true
    local overall_status="$STATUS_GOOD"
    local total_delivery=0
    local drone_count=0

    for drone in "${reachable_drones[@]}"; do
        local ip="${DRONE_IPS[$drone]}"
        log_test "Results for $drone ($ip):"

        # Get received packet count
        local received=$(get_received_packets "$drone")
        received=${received:-0}

        # Calculate delivery rate
        local delivery_pct=$(echo "scale=2; $received * 100 / $PACKETS" | bc 2>/dev/null || echo "0")
        local loss_pct=$(echo "scale=2; 100 - $delivery_pct" | bc 2>/dev/null || echo "100")

        # Track for average
        total_delivery=$(echo "$total_delivery + $delivery_pct" | bc)
        drone_count=$((drone_count + 1))

        # Check for duplicates and out-of-order
        local sequences=$(get_received_sequences "$drone")
        local unique_count=$(echo "$sequences" | sort -u | wc -l)
        local duplicates=$((received - unique_count))

        # Check sequence gaps (out of order or missing)
        local gaps=0
        local prev_seq=0
        while read -r seq; do
            if [ -n "$seq" ] && [ "$seq" -gt 0 ]; then
                if [ $prev_seq -gt 0 ] && [ $seq -ne $((prev_seq + 1)) ]; then
                    gaps=$((gaps + 1))
                fi
                prev_seq=$seq
            fi
        done <<< "$sequences"

        # Evaluate status
        local drone_status=$(evaluate_broadcast "$delivery_pct")

        if [ "$drone_status" = "$STATUS_FAIL" ]; then
            overall_status="$STATUS_FAIL"
        elif [ "$drone_status" = "$STATUS_WARN" ] && [ "$overall_status" != "$STATUS_FAIL" ]; then
            overall_status="$STATUS_WARN"
        fi

        # Print results
        local color=$(status_color "$drone_status")
        echo -e "  ${color}[$drone_status]${COLOR_NC} Received: $received / $PACKETS (${delivery_pct}%)"
        echo -e "            Loss: ${loss_pct}%, Duplicates: $duplicates, Sequence gaps: $gaps"

        if [ "$VERBOSE" = true ]; then
            echo "  First 10 sequences received:"
            echo "$sequences" | head -10 | sed 's/^/    /'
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
      \"packets_sent\": $PACKETS,
      \"packets_received\": $received,
      \"delivery_pct\": $delivery_pct,
      \"loss_pct\": $loss_pct,
      \"duplicates\": $duplicates,
      \"sequence_gaps\": $gaps,
      \"status\": \"$drone_status\"
    }"
        fi

        echo ""
    done

    # Calculate average delivery
    local avg_delivery=0
    if [ $drone_count -gt 0 ]; then
        avg_delivery=$(echo "scale=2; $total_delivery / $drone_count" | bc)
    fi

    # Cleanup receivers
    cleanup_receivers

    local color=$(status_color "$overall_status")
    echo -e "Overall broadcast delivery: ${color}$overall_status${COLOR_NC} (avg: ${avg_delivery}%)"

    # Write JSON output
    if [ -n "$OUTPUT_JSON" ]; then
        local timestamp=$(date -Iseconds)
        cat > "$OUTPUT_JSON" << EOF
{
  "test": "broadcast",
  "timestamp": "$timestamp",
  "config": {
    "packets_sent": $PACKETS,
    "send_interval_seconds": $SEND_INTERVAL,
    "broadcast_ip": "$BROADCAST_IP",
    "port": $BENCHMARK_UDP_PORT,
    "send_duration_seconds": $send_duration,
    "thresholds": {
      "good_pct": $THRESHOLD_BROADCAST_GOOD,
      "warn_pct": $THRESHOLD_BROADCAST_WARN,
      "fail_pct": $THRESHOLD_BROADCAST_FAIL
    }
  },
  "overall_status": "$overall_status",
  "average_delivery_pct": $avg_delivery,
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
echo "Test 05: Broadcast Efficiency"
echo "============================================"
echo ""

run_broadcast_test
exit $?
