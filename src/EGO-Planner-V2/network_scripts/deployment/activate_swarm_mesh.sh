#!/bin/bash
# =============================================================================
# EGO-Planner-V2 Swarm Mesh Activation Script
# Run from GCS to activate mesh network on all drones
# Usage: ./activate_swarm_mesh.sh
# =============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../core/mesh_common.sh"

quote_for_single_quotes() {
    local value=$1
    printf "%s" "${value//\'/\'\"\'\"\'}"
}

build_remote_mesh_activation_command() {
    local ego_path=$1
    local quoted_ego_path

    quoted_ego_path="$(quote_for_single_quotes "$ego_path")"

    printf "sudo systemd-run --unit=mesh-activate bash -lc 'rm -f %s && cd '%s'/network_scripts/core && ./network_controller.sh mesh > /tmp/mesh_activation.log 2>&1'" \
        "$NETWORK_STATE_FILE" \
        "$quoted_ego_path"
}

is_mesh_activation_dispatch_success() {
    local result=$1
    [[ "$result" -eq 0 ]]
}

main() {
    echo "============================================"
    echo "EGO-Planner-V2 Swarm Mesh Activation"
    echo "============================================"
    echo ""

    # Load GCS configuration
    if [[ -f "$SCRIPT_DIR/../configs/local_config.conf" ]]; then
        source "$SCRIPT_DIR/../configs/local_config.conf"
    elif [[ -f "$SCRIPT_DIR/../configs/gcs.conf" ]]; then
        source "$SCRIPT_DIR/../configs/gcs.conf"
    else
        echo "ERROR: GCS configuration not found"
        exit 1
    fi

    echo "GCS Device: $DEVICE_NAME"
    echo "Drones to activate:"
    for entry in "${DRONE_REGISTRY[@]}"; do
        IFS=':' read -r id name mesh_ip ssh_user lan_ip ego_path <<< "$entry"
        echo "  - $name (ID $id) @ $lan_ip -> $mesh_ip"
    done
    echo ""

    # Step 0: Pre-flight ping check — skip unreachable drones
    echo "[Step 0/5] Pre-flight: checking all drones are reachable on LAN..."
    declare -A skip_drone
    reachable_count=0
    for entry in "${DRONE_REGISTRY[@]}"; do
        IFS=':' read -r id name mesh_ip ssh_user lan_ip ego_path <<< "$entry"
        echo -n "  $name ($lan_ip): "
        if ping -c 1 -W 2 "$lan_ip" > /dev/null 2>&1; then
            echo "✓ Reachable"
            skip_drone[$name]=false
            ((reachable_count++))
        else
            echo "✗ Not reachable — will skip"
            skip_drone[$name]=true
        fi
    done

    if [ "$reachable_count" -eq 0 ]; then
        echo ""
        echo "ERROR: No drones are reachable on LAN. Aborting."
        exit 1
    fi
    echo ""

    # Step 1: Activate mesh on each drone via SSH (using LAN IPs)
    echo "[Step 1/5] Activating mesh on drones..."
    for entry in "${DRONE_REGISTRY[@]}"; do
        IFS=':' read -r id name mesh_ip ssh_user lan_ip ego_path <<< "$entry"
        local remote_command

        # Skip drones that were unreachable in pre-flight
        if ${skip_drone[$name]}; then
            echo "  Skipping $name (unreachable in pre-flight)"
            continue
        fi

        echo ""
        echo "--- Activating $name ---"

        # Stop any stale mesh-activate unit before dispatching a new activation.
        ssh -o ConnectTimeout=5 -o StrictHostKeyChecking=no \
            "$ssh_user@$lan_ip" \
            "sudo systemctl stop mesh-activate 2>/dev/null; sudo systemctl reset-failed mesh-activate 2>/dev/null" \
            2>/dev/null || true

        echo -n "  [$name] Dispatching mesh activation... "

        remote_command="$(build_remote_mesh_activation_command "$ego_path")"
        timeout 10 ssh -o ConnectTimeout=5 -o StrictHostKeyChecking=no \
            "$ssh_user@$lan_ip" \
            "$remote_command" 2>/dev/null
        result=$?

        if is_mesh_activation_dispatch_success "$result"; then
            echo "✓ Mesh activation dispatched"
        else
            echo "✗ Failed to dispatch mesh activation"
        fi
    done

    # Step 2: Give drones time to leave LAN and start forming the mesh before GCS switches.
    echo ""
    echo "[Step 2/5] Waiting 20 seconds for drones to start mesh activation..."
    for i in {20..1}; do
        echo -ne "\r  Countdown: $i seconds "
        sleep 1
    done
    echo -e "\r  Countdown: Complete!      "

    # Step 3: Switch GCS to mesh mode
    echo ""
    echo "[Step 3/5] Switching GCS to mesh mode..."
    if ! "$SCRIPT_DIR/../core/network_controller.sh" mesh; then
        echo ""
        echo "============================================"
        echo "MESH ACTIVATION FAILED ON GCS"
        echo "============================================"
        echo "GCS could not join mesh mode."
        echo "Recovery guidance:"
        echo "  1. Confirm GCS is back on managed LAN (NetworkManager restarted automatically)."
        echo "  2. Run preflight diagnostics:"
        echo "     $SCRIPT_DIR/../core/network_controller.sh preflight"
        echo "  3. Check detailed logs:"
        echo "     tail -n 80 /tmp/network_mode.log"
        echo "  4. Retry activation after adjusting channel/frequency candidates."
        echo "============================================"
        exit 1
    fi

    # Step 4: Wait for mesh to stabilize and poll for drone connectivity
    echo ""
    echo "[Step 4/5] Waiting for mesh network (initial 5s stabilization, then polling)..."
    sleep 5

    echo ""
    echo "Polling mesh connectivity (timeout 60s)..."
    declare -A reached
    for entry in "${DRONE_REGISTRY[@]}"; do
        IFS=':' read -r id name mesh_ip ssh_user lan_ip ego_path <<< "$entry"
        if ${skip_drone[$name]}; then
            reached[$name]=skipped
        else
            reached[$name]=false
        fi
    done

    spin_chars='|/-\'
    spin_idx=0
    deadline=$((SECONDS + 60))
    while [ $SECONDS -lt $deadline ]; do
        all_ok=true
        pending=""
        for entry in "${DRONE_REGISTRY[@]}"; do
            IFS=':' read -r id name mesh_ip ssh_user lan_ip ego_path <<< "$entry"
            [[ "${reached[$name]}" == "skipped" ]] && continue
            if [[ "${reached[$name]}" == "true" ]]; then
                continue
            fi
            if ping -c 1 -W 1 "$mesh_ip" > /dev/null 2>&1; then
                echo -ne "\r\033[K"
                echo "  $name ($mesh_ip): ✓ Reachable"
                reached[$name]=true
            else
                all_ok=false
                pending="$pending $name"
            fi
        done
        if $all_ok; then
            break
        fi
        elapsed=$((SECONDS - (deadline - 60)))
        spinner="${spin_chars:spin_idx:1}"
        spin_idx=$(( (spin_idx + 1) % 4 ))
        echo -ne "\r\033[K  $spinner Waiting for:$pending ... (${elapsed}s)"
        sleep 2
    done
    echo -ne "\r\033[K"
    echo ""

    # Confirm SSH on each reached drone
    for entry in "${DRONE_REGISTRY[@]}"; do
        IFS=':' read -r id name mesh_ip ssh_user lan_ip ego_path <<< "$entry"
        if [[ "${reached[$name]}" == "skipped" ]]; then
            echo "  $name: skipped (was unreachable on LAN)"
            continue
        fi
        if [[ "${reached[$name]}" == "true" ]]; then
            ssh -o ConnectTimeout=2 -o StrictHostKeyChecking=no "$ssh_user@$mesh_ip" "hostname" > /dev/null 2>&1 \
                && echo "  $name: SSH ✓" || echo "  $name: SSH ✗ (ping ok but SSH failed)"
        else
            echo "  $name ($mesh_ip): ✗ Not reachable after 60s"
            all_ok=false
        fi
    done

    # Step 5: Show mesh status
    echo ""
    echo "[Step 5/5] Mesh status:"
    echo ""
    echo "Mesh neighbors:"
    sudo batctl n

    echo ""
    echo "Mesh routing table:"
    sudo batctl o | head -10

    echo ""
    echo "============================================"
    skipped_count=0
    for entry in "${DRONE_REGISTRY[@]}"; do
        IFS=':' read -r id name mesh_ip ssh_user lan_ip ego_path <<< "$entry"
        [[ "${reached[$name]}" == "skipped" ]] && ((skipped_count++))
    done

    if $all_ok && [ "$skipped_count" -eq 0 ]; then
        echo "MESH ACTIVATION SUCCESSFUL"
        echo ""
        echo "All drones are reachable on mesh network."
    elif $all_ok && [ "$skipped_count" -gt 0 ]; then
        echo "MESH ACTIVATION PARTIAL ($skipped_count drone(s) skipped)"
        echo ""
        echo "Reachable drones are on mesh. Skipped drones were not on LAN."
    else
        echo "MESH ACTIVATION PARTIAL"
        echo ""
        echo "Some drones are not reachable."
        echo "Check mesh status with: ./mesh_status.sh"
        echo "To recover: ./emergency_recovery.sh (on each device)"
    fi
    echo "============================================"

    # Show SSH connection info for active drones
    echo ""
    echo "You can now SSH to:"
    for entry in "${DRONE_REGISTRY[@]}"; do
        IFS=':' read -r id name mesh_ip ssh_user lan_ip ego_path <<< "$entry"
        if [[ "${reached[$name]}" == "skipped" ]]; then
            echo "  $name: SKIPPED"
        else
            echo "  $name: ssh $ssh_user@$mesh_ip"
        fi
    done
}

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    main "$@"
fi
