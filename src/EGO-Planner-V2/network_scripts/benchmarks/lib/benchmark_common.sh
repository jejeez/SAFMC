#!/bin/bash
# Shared functions for mesh network benchmarks
# EGO-Planner-V2 benchmark suite

_BENCHMARK_LIB_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$_BENCHMARK_LIB_DIR/../config/benchmark_config.sh"

# =============================================================================
# LOGGING FUNCTIONS
# =============================================================================

log_info() {
    echo -e "${COLOR_BLUE}[INFO]${COLOR_NC} $1"
}

log_success() {
    echo -e "${COLOR_GREEN}[OK]${COLOR_NC} $1"
}

log_warn() {
    echo -e "${COLOR_YELLOW}[WARN]${COLOR_NC} $1"
}

log_error() {
    echo -e "${COLOR_RED}[ERROR]${COLOR_NC} $1"
}

log_test() {
    echo -e "${COLOR_BLUE}[TEST]${COLOR_NC} $1"
}

# =============================================================================
# DEPENDENCY CHECKS
# =============================================================================

check_command() {
    local cmd=$1
    if ! command -v "$cmd" &> /dev/null; then
        log_error "Required command not found: $cmd"
        return 1
    fi
    return 0
}

check_dependencies() {
    local missing=0
    local deps=("ping" "jq" "bc" "iperf3" "socat" "ssh")

    for dep in "${deps[@]}"; do
        if ! check_command "$dep"; then
            missing=$((missing + 1))
        fi
    done

    if [ $missing -gt 0 ]; then
        log_error "Missing $missing dependencies. Install with:"
        echo "  sudo apt install -y iperf3 jq bc socat"
        return 1
    fi

    log_success "All dependencies available"
    return 0
}

# =============================================================================
# CONNECTIVITY CHECKS
# =============================================================================

check_drone_reachable() {
    local drone=$1
    local ip="${DRONE_IPS[$drone]}"

    if [ -z "$ip" ]; then
        log_error "Unknown drone: $drone"
        return 1
    fi

    if ping -c 1 -W 2 "$ip" &> /dev/null; then
        return 0
    else
        return 1
    fi
}

check_all_drones() {
    local reachable=0
    local total=${#DRONE_IPS[@]}

    for drone in "${!DRONE_IPS[@]}"; do
        if check_drone_reachable "$drone"; then
            log_success "$drone (${DRONE_IPS[$drone]}) reachable"
            reachable=$((reachable + 1))
        else
            log_warn "$drone (${DRONE_IPS[$drone]}) unreachable"
        fi
    done

    echo ""
    log_info "Reachable: $reachable / $total drones"
    return $((total - reachable))
}

# =============================================================================
# REACHABLE DRONES
# =============================================================================

# Get list of reachable drone names (space-separated)
get_reachable_drones() {
    local reachable=""
    for drone in "${!DRONE_IPS[@]}"; do
        if check_drone_reachable "$drone"; then
            reachable+="$drone "
        fi
    done
    echo "$reachable"
}

# =============================================================================
# STATISTICS FUNCTIONS
# =============================================================================

# Calculate statistics from a file of numbers (one per line)
# Uses external sort instead of gawk's asort for compatibility with mawk
calc_stats() {
    local file=$1

    if [ ! -f "$file" ] || [ ! -s "$file" ]; then
        echo "0 0 0 0 0 0 0"
        return
    fi

    # Create sorted temp file for percentile calculation
    local sorted_file="/tmp/bench_sorted_$$.tmp"
    grep -E '^[0-9.]+$' "$file" | sort -n > "$sorted_file"

    local count=$(wc -l < "$sorted_file")
    if [ "$count" -eq 0 ]; then
        rm -f "$sorted_file"
        echo "0 0 0 0 0 0 0"
        return
    fi

    # Calculate min, max, mean, stddev
    local stats=$(awk '
    BEGIN { min = 999999; max = 0; sum = 0; count = 0 }
    {
        if ($1 != "" && $1 + 0 == $1) {
            sum += $1
            count++
            if ($1 < min) min = $1
            if ($1 > max) max = $1
            values[count] = $1
        }
    }
    END {
        if (count == 0) {
            print "0 0 0 0"
            exit
        }
        mean = sum / count
        sumsq = 0
        for (i = 1; i <= count; i++) {
            sumsq += (values[i] - mean) ^ 2
        }
        stddev = sqrt(sumsq / count)
        printf "%.3f %.3f %.3f %.3f", min, mean, max, stddev
    }
    ' "$file")

    # Calculate percentiles from sorted file
    local p95_idx=$(echo "scale=0; $count * 95 / 100" | bc)
    local p99_idx=$(echo "scale=0; $count * 99 / 100" | bc)
    [ "$p95_idx" -lt 1 ] && p95_idx=1
    [ "$p99_idx" -lt 1 ] && p99_idx=1

    local p95=$(sed -n "${p95_idx}p" "$sorted_file")
    local p99=$(sed -n "${p99_idx}p" "$sorted_file")

    rm -f "$sorted_file"

    echo "$stats $p95 $p99 $count"
}

# Calculate jitter (mean absolute difference between consecutive samples)
calc_jitter() {
    local file=$1

    awk '
    NR > 1 {
        diff = $1 - prev
        if (diff < 0) diff = -diff
        sum += diff
        count++
    }
    { prev = $1 }
    END {
        if (count > 0) printf "%.3f\n", sum / count
        else print "0"
    }
    ' "$file"
}

# =============================================================================
# STATUS EVALUATION
# =============================================================================

evaluate_rtt() {
    local rtt=$1

    if (( $(echo "$rtt < $THRESHOLD_RTT_GOOD" | bc -l) )); then
        echo "$STATUS_GOOD"
    elif (( $(echo "$rtt < $THRESHOLD_RTT_WARN" | bc -l) )); then
        echo "$STATUS_WARN"
    else
        echo "$STATUS_FAIL"
    fi
}

evaluate_loss() {
    local loss=$1

    if (( $(echo "$loss <= $THRESHOLD_LOSS_GOOD" | bc -l) )); then
        echo "$STATUS_GOOD"
    elif (( $(echo "$loss <= $THRESHOLD_LOSS_WARN" | bc -l) )); then
        echo "$STATUS_WARN"
    else
        echo "$STATUS_FAIL"
    fi
}

evaluate_jitter() {
    local jitter=$1

    if (( $(echo "$jitter < $THRESHOLD_JITTER_GOOD" | bc -l) )); then
        echo "$STATUS_GOOD"
    elif (( $(echo "$jitter < $THRESHOLD_JITTER_WARN" | bc -l) )); then
        echo "$STATUS_WARN"
    else
        echo "$STATUS_FAIL"
    fi
}

evaluate_udp_throughput() {
    local throughput=$1

    if (( $(echo "$throughput >= $THRESHOLD_UDP_THROUGHPUT_GOOD" | bc -l) )); then
        echo "$STATUS_GOOD"
    elif (( $(echo "$throughput >= $THRESHOLD_UDP_THROUGHPUT_WARN" | bc -l) )); then
        echo "$STATUS_WARN"
    else
        echo "$STATUS_FAIL"
    fi
}

evaluate_broadcast() {
    local delivery=$1

    if (( $(echo "$delivery >= $THRESHOLD_BROADCAST_GOOD" | bc -l) )); then
        echo "$STATUS_GOOD"
    elif (( $(echo "$delivery >= $THRESHOLD_BROADCAST_WARN" | bc -l) )); then
        echo "$STATUS_WARN"
    else
        echo "$STATUS_FAIL"
    fi
}

evaluate_tq() {
    local tq=$1

    if (( tq >= THRESHOLD_OGM_QUALITY_GOOD )); then
        echo "$STATUS_GOOD"
    elif (( tq >= THRESHOLD_OGM_QUALITY_WARN )); then
        echo "$STATUS_WARN"
    else
        echo "$STATUS_FAIL"
    fi
}

# Return color for status
status_color() {
    local status=$1

    case "$status" in
        "$STATUS_GOOD") echo "$COLOR_GREEN" ;;
        "$STATUS_WARN") echo "$COLOR_YELLOW" ;;
        "$STATUS_FAIL") echo "$COLOR_RED" ;;
        *) echo "$COLOR_NC" ;;
    esac
}

# =============================================================================
# JSON OUTPUT HELPERS
# =============================================================================

json_start() {
    local test_name=$1
    local timestamp=$(date -Iseconds)

    echo "{"
    echo "  \"test\": \"$test_name\","
    echo "  \"timestamp\": \"$timestamp\","
    echo "  \"results\": {"
}

json_end() {
    echo "  }"
    echo "}"
}

json_drone_start() {
    local drone=$1
    local is_first=$2

    if [ "$is_first" != "true" ]; then
        echo ","
    fi
    echo "    \"$drone\": {"
}

json_drone_end() {
    local is_last=$1

    if [ "$is_last" = "true" ]; then
        echo "    }"
    else
        echo "    }"
    fi
}

json_field() {
    local key=$1
    local value=$2
    local is_string=$3
    local is_last=$4

    local comma=","
    if [ "$is_last" = "true" ]; then
        comma=""
    fi

    if [ "$is_string" = "true" ]; then
        echo "      \"$key\": \"$value\"$comma"
    else
        echo "      \"$key\": $value$comma"
    fi
}

# =============================================================================
# SSH HELPERS
# =============================================================================

ssh_to_drone() {
    local drone=$1
    shift
    local cmd="$@"
    local ip="${DRONE_IPS[$drone]}"

    ssh -o ConnectTimeout=5 -o StrictHostKeyChecking=no "$SSH_USER@$ip" "$cmd" 2>/dev/null
}

ssh_to_drone_bg() {
    local drone=$1
    shift
    local cmd="$@"
    local ip="${DRONE_IPS[$drone]}"

    ssh -o ConnectTimeout=5 -o StrictHostKeyChecking=no "$SSH_USER@$ip" "nohup $cmd > /dev/null 2>&1 &" 2>/dev/null
}

# =============================================================================
# CLEANUP
# =============================================================================

cleanup_temp_files() {
    rm -f /tmp/bench_*.tmp /tmp/bench_*.log 2>/dev/null
}

# Kill any background benchmark processes on drones
cleanup_drone_processes() {
    for drone in "${!DRONE_IPS[@]}"; do
        ssh_to_drone "$drone" "pkill -f 'iperf3 -s' 2>/dev/null; pkill -f 'socat.*$BENCHMARK_UDP_PORT' 2>/dev/null" &
    done
    wait
}

# Trap for cleanup on script exit
setup_cleanup_trap() {
    trap 'cleanup_temp_files; cleanup_drone_processes' EXIT
}
