#!/bin/bash
# =============================================================================
# EGO-Planner-V2 Swarm Mesh Deactivation Script
# Run from GCS to stop mesh and return all drones to normal WiFi
# Usage: ./deactivate_swarm_mesh.sh
# =============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../core/mesh_common.sh"

quote_for_single_quotes() {
    local value=$1
    printf "%s" "${value//\'/\'\"\'\"\'}"
}

build_remote_mesh_deactivation_command() {
    local ego_path=$1
    local quoted_ego_path

    quoted_ego_path="$(quote_for_single_quotes "$ego_path")"

    printf "sudo bash -lc 'rm -f %s && cd '%s'/network_scripts/core && ./network_controller.sh stop > /tmp/mesh_deactivation.log 2>&1'" \
        "$NETWORK_STATE_FILE" \
        "$quoted_ego_path"
}

main() {
    echo "============================================"
    echo "EGO-Planner-V2 Swarm Mesh Deactivation"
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
    echo "Drones to deactivate:"
    for entry in "${DRONE_REGISTRY[@]}"; do
        IFS=':' read -r id name mesh_ip ssh_user lan_ip ego_path <<< "$entry"
        echo "  - $name (ID $id) @ $mesh_ip"
    done
    echo ""

    # Step 0: Pre-flight — check drones are reachable on mesh, skip unreachable
    echo "[Step 0/3] Pre-flight: checking all drones are reachable on mesh..."
    declare -A skip_drone
    reachable_count=0
    for entry in "${DRONE_REGISTRY[@]}"; do
        IFS=':' read -r id name mesh_ip ssh_user lan_ip ego_path <<< "$entry"
        echo -n "  $name ($mesh_ip): "
        if ping -c 1 -W 2 "$mesh_ip" > /dev/null 2>&1; then
            echo "✓ Reachable"
            skip_drone[$name]=false
            ((reachable_count++))
        else
            echo "✗ Not reachable — will skip (may already be on LAN)"
            skip_drone[$name]=true
        fi
    done

    if [ "$reachable_count" -eq 0 ]; then
        echo ""
        echo "WARNING: No drones are reachable on mesh (may already be on LAN). Stopping GCS mesh only."
    fi
    echo ""

    # Step 1: Stop mesh on each drone via SSH (mesh IPs)
    echo "[Step 1/3] Stopping mesh on drones..."
    for entry in "${DRONE_REGISTRY[@]}"; do
        IFS=':' read -r id name mesh_ip ssh_user lan_ip ego_path <<< "$entry"
        local remote_command

        # Skip drones that were unreachable in pre-flight
        if ${skip_drone[$name]}; then
            echo "  Skipping $name (unreachable on mesh in pre-flight)"
            continue
        fi

        echo ""
        echo "--- Stopping $name ---"

        echo -n "  [$name] Initiating mesh stop... "

        remote_command="$(build_remote_mesh_deactivation_command "$ego_path")"
        timeout 10 ssh -o ConnectTimeout=5 -o StrictHostKeyChecking=no \
            "$ssh_user@$mesh_ip" \
            "$remote_command"
        result=$?

        if [ $result -eq 0 ] || [ $result -eq 124 ]; then
            echo "✓ Mesh stop initiated"
        else
            echo "✗ Failed to connect to $name"
        fi
    done

    # Step 2: Stop mesh on GCS
    echo ""
    echo "[Step 2/3] Stopping mesh on GCS..."
    if ! "$SCRIPT_DIR/../core/network_controller.sh" stop; then
        echo "WARNING: GCS mesh stop returned an error. Check /tmp/network_mode.log for details."
    fi

    # Step 3: Poll for drones returning on LAN IPs
    echo ""
    echo "[Step 3/3] Waiting for drones to return on LAN (initial 5s, then polling up to 60s)..."
    sleep 5

    echo ""
    echo "Polling LAN connectivity..."
    declare -A returned
    for entry in "${DRONE_REGISTRY[@]}"; do
        IFS=':' read -r id name mesh_ip ssh_user lan_ip ego_path <<< "$entry"
        if ${skip_drone[$name]}; then
            returned[$name]=skipped
        else
            returned[$name]=false
        fi
    done

    all_ok=true
    spin_chars='|/-\'
    spin_idx=0
    deadline=$((SECONDS + 60))
    while [ $SECONDS -lt $deadline ]; do
        all_ok=true
        pending=""
        for entry in "${DRONE_REGISTRY[@]}"; do
            IFS=':' read -r id name mesh_ip ssh_user lan_ip ego_path <<< "$entry"
            [[ "${returned[$name]}" == "skipped" ]] && continue
            if [[ "${returned[$name]}" == "true" ]]; then
                continue
            fi
            if ping -c 1 -W 1 "$lan_ip" > /dev/null 2>&1; then
                echo -ne "\r\033[K"
                echo "  $name ($lan_ip): ✓ Back on LAN"
                returned[$name]=true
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

    for entry in "${DRONE_REGISTRY[@]}"; do
        IFS=':' read -r id name mesh_ip ssh_user lan_ip ego_path <<< "$entry"
        if [[ "${returned[$name]}" == "skipped" ]]; then
            echo "  $name: skipped (was unreachable on mesh)"
        elif [[ "${returned[$name]}" != "true" ]]; then
            echo "  $name ($lan_ip): ✗ Not back on LAN after 60s"
            all_ok=false
        fi
    done

    echo ""
    echo "============================================"
    skipped_count=0
    for entry in "${DRONE_REGISTRY[@]}"; do
        IFS=':' read -r id name mesh_ip ssh_user lan_ip ego_path <<< "$entry"
        [[ "${returned[$name]}" == "skipped" ]] && ((skipped_count++))
    done

    if $all_ok && [ "$skipped_count" -eq 0 ]; then
        echo "MESH DEACTIVATION SUCCESSFUL"
        echo ""
        echo "All drones are back on LAN."
    elif $all_ok && [ "$skipped_count" -gt 0 ]; then
        echo "MESH DEACTIVATION PARTIAL ($skipped_count drone(s) skipped)"
        echo ""
        echo "Reachable drones are back on LAN. Skipped drones were already off mesh."
    else
        echo "MESH DEACTIVATION PARTIAL"
        echo ""
        echo "Some drones did not return to LAN within 60s."
        echo "Check drone logs: ssh swarm@<mesh_ip> cat /tmp/mesh_deactivation.log"
        echo "If unreachable on both mesh and LAN, reboot the drone."
    fi
    echo "============================================"

    echo ""
    echo "You can now SSH to:"
    for entry in "${DRONE_REGISTRY[@]}"; do
        IFS=':' read -r id name mesh_ip ssh_user lan_ip ego_path <<< "$entry"
        if [[ "${returned[$name]}" == "skipped" ]]; then
            echo "  $name: SKIPPED"
        else
            echo "  $name: ssh $ssh_user@$lan_ip"
        fi
    done
}

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    main "$@"
fi
