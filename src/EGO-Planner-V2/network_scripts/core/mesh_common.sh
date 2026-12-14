#!/bin/bash
# =============================================================================
# EGO-Planner-V2 Mesh Network Common Configuration
# Shared constants and functions for all network scripts
# =============================================================================

# ---- Network Configuration ----
# Preferred mesh target: 2.4 GHz channel 6 (2437 MHz).
export MESH_PREFERRED_CHANNEL=6
export MESH_PREFERRED_FREQUENCY=2437
export MESH_CHANNEL="$MESH_PREFERRED_CHANNEL"
export MESH_FREQUENCY="$MESH_PREFERRED_FREQUENCY"

# Ordered fallback list (first usable entry wins).
export MESH_CANDIDATE_FREQUENCIES="2437"
export MESH_NETWORK_ID="drone_swarm_mesh"
export IBSS_NETWORK_ID="drone_swarm"

# Legacy IBSS fallback stays fixed on 2.4 GHz.
export IBSS_CHANNEL=6
export IBSS_FREQUENCY=2437

# ---- Subnet Configuration ----
export MESH_SUBNET="192.168.200"
export IBSS_SUBNET="192.168.100"
export MESH_BROADCAST="${MESH_SUBNET}.255"
export IBSS_BROADCAST="${IBSS_SUBNET}.255"
export MESH_NETMASK="255.255.255.0"

# ---- Internet over the Mesh ----
# The GCS whose internet the drones borrow when their own uplink (wlan1) is down; see
# deployment/setup_mesh_internet.sh. gcs_tiny, the GCS laptop, is on .21. To use the GCS on
# .20 instead, change this and re-run setup_mesh_internet.sh on every drone.
export MESH_INTERNET_GW="${MESH_SUBNET}.21"

# ---- Interface Names ----
export MESH_INTERFACE="bat0"

# ---- Timeouts ----
export MESH_STABILIZE_TIME=10
export MESH_ACTIVATION_TIMEOUT=30

# ---- Log Files ----
export NETWORK_LOG="/tmp/network_mode.log"
export NETWORK_STATE_FILE="/tmp/current_network_mode"

# ---- Drone Registry ----
# Format: DRONE_ID:NAME:MESH_IP:SSH_USER:LAN_IP:EGO_PATH
export DRONE_REGISTRY=(
    "0:Drone 0:192.168.200.1:swarm:192.168.0.100:/home/swarm/aeromaze/planner_ws/src/EGO-Planner-V2"
    "1:Drone 1:192.168.200.2:swarm:192.168.0.101:/home/swarm/aeromaze/planner_ws/src/EGO-Planner-V2"
    "2:Drone 2:192.168.200.3:swarm:192.168.0.102:/home/swarm/aeromaze/planner_ws/src/EGO-Planner-V2"
    "3:Drone 3:192.168.200.4:swarm:192.168.0.103:/home/swarm/aeromaze/planner_ws/src/EGO-Planner-V2"
    "4:Drone 4:192.168.200.5:swarm:192.168.0.104:/home/swarm/aeromaze/planner_ws/src/EGO-Planner-V2"
    "5:Drone 5:192.168.200.6:swarm:192.168.0.105:/home/swarm/aeromaze/planner_ws/src/EGO-Planner-V2"
)

# ---- Functions ----

log_msg() {
    local msg="[$(date '+%Y-%m-%d %H:%M:%S')] $1"
    echo "$msg" | tee -a "$NETWORK_LOG"
}

log_error() {
    local msg="[$(date '+%Y-%m-%d %H:%M:%S')] ERROR: $1"
    echo "$msg" | tee -a "$NETWORK_LOG" >&2
}

log_success() {
    local msg="[$(date '+%Y-%m-%d %H:%M:%S')] SUCCESS: $1"
    echo "$msg" | tee -a "$NETWORK_LOG"
}

get_current_mode() {
    if [[ -f "$NETWORK_STATE_FILE" ]]; then
        cat "$NETWORK_STATE_FILE"
    else
        echo "unknown"
    fi
}

set_current_mode() {
    echo "$1" > "$NETWORK_STATE_FILE"
}

check_interface_exists() {
    local iface=$1
    ip link show "$iface" &>/dev/null
}

check_batman_module() {
    lsmod | grep -q "^batman_adv"
}

get_mesh_candidate_frequencies() {
    if [[ -n "${MESH_CANDIDATE_FREQUENCIES:-}" ]]; then
        echo "$MESH_CANDIDATE_FREQUENCIES"
    else
        echo "$MESH_FREQUENCY"
    fi
}

get_iw_list_cache() {
    if [[ -z "${IW_LIST_CACHE_INITIALIZED:-}" ]]; then
        if command -v iw &>/dev/null; then
            IW_LIST_CACHE="$(iw list 2>/dev/null || true)"
        else
            IW_LIST_CACHE=""
        fi
        IW_LIST_CACHE_INITIALIZED=1
    fi
    echo "$IW_LIST_CACHE"
}

reset_iw_list_cache() {
    IW_LIST_CACHE_INITIALIZED=""
    IW_LIST_CACHE=""
}

get_iw_frequency_line() {
    local freq=$1
    local iw_list
    iw_list="$(get_iw_list_cache)"

    if [[ -z "$iw_list" ]]; then
        return 1
    fi

    echo "$iw_list" | awk -v freq="$freq" '
        $1 == "*" && $2 == freq && $3 == "MHz" {
            print
            exit
        }
    '
}

get_frequency_channel() {
    local freq=$1
    local line
    line="$(get_iw_frequency_line "$freq" || true)"

    if [[ "$line" =~ \[([0-9]+)\] ]]; then
        echo "${BASH_REMATCH[1]}"
        return 0
    fi

    echo "?"
    return 1
}

# Returns "ok|..." on success, or "<status>|<reason>" on failure.
evaluate_frequency_usability() {
    local freq=$1
    local line

    if ! command -v iw &>/dev/null; then
        echo "error|iw command not available"
        return 1
    fi

    line="$(get_iw_frequency_line "$freq" || true)"
    if [[ -z "$line" ]]; then
        echo "unlisted|frequency ${freq} MHz is not listed by this adapter"
        return 1
    fi

    if echo "$line" | grep -qi "disabled"; then
        echo "blocked|disabled by driver/regulatory policy"
        return 1
    fi

    if echo "$line" | grep -qi "no IR"; then
        echo "blocked|no IR (cannot initiate IBSS; may still join an existing IBSS cell)"
        return 1
    fi

    echo "ok|usable"
    return 0
}

select_mesh_frequency() {
    local freq
    local status_and_reason
    local status
    local reason

    for freq in $(get_mesh_candidate_frequencies); do
        status_and_reason="$(evaluate_frequency_usability "$freq" || true)"
        status="${status_and_reason%%|*}"
        reason="${status_and_reason#*|}"

        if [[ "$status" == "ok" || "$reason" == *"no IR"* ]]; then
            echo "$freq"
            return 0
        fi
    done

    return 1
}

load_batman_module() {
    if ! check_batman_module; then
        log_msg "Loading batman-adv kernel module..."
        sudo modprobe batman-adv
        sleep 1
        if check_batman_module; then
            log_success "batman-adv module loaded"
            return 0
        else
            log_error "Failed to load batman-adv module"
            return 1
        fi
    fi
    return 0
}

get_drone_info() {
    local drone_id=$1
    for entry in "${DRONE_REGISTRY[@]}"; do
        IFS=':' read -r id name mesh_ip ssh_user lan_ip ego_path <<< "$entry"
        if [[ "$id" == "$drone_id" ]]; then
            echo "$name:$mesh_ip:$ssh_user:$lan_ip:$ego_path"
            return 0
        fi
    done
    return 1
}

ping_check() {
    local ip=$1
    local timeout=${2:-2}
    ping -c 1 -W "$timeout" "$ip" &>/dev/null
}

wait_for_connectivity() {
    local ip=$1
    local max_attempts=${2:-10}
    local attempt=1

    while [[ $attempt -le $max_attempts ]]; do
        if ping_check "$ip"; then
            return 0
        fi
        log_msg "Waiting for $ip... (attempt $attempt/$max_attempts)"
        sleep 1
        ((attempt++))
    done
    return 1
}
