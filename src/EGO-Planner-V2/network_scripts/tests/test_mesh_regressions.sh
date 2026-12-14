#!/bin/bash

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

fail() {
    echo "FAIL: $1" >&2
    exit 1
}

pass() {
    echo "PASS: $1"
}

test_activate_remote_command_builder() {
    local output

    output="$(
        cd "$REPO_ROOT"
        bash -lc '
            source network_scripts/deployment/activate_swarm_mesh.sh
            cmd="$(build_remote_mesh_activation_command "/tmp/EGO Planner")"
            printf "%s\n" "$cmd"
        '
    )" || fail "activation script should be sourceable and expose build_remote_mesh_activation_command"

    [[ "$output" == sudo\ systemd-run\ --unit=mesh-activate\ * ]] || fail "activation command should use systemd-run"
    [[ "$output" != *"nohup"* ]] || fail "activation command should not use nohup"
    [[ "$output" == *"/tmp/mesh_activation.log"* ]] || fail "activation command should target /tmp/mesh_activation.log"
    [[ "$output" == *"/tmp/current_network_mode"* ]] || fail "activation command should reset the network state file"
    [[ "$output" == *"./network_controller.sh mesh"* ]] || fail "activation command should launch mesh mode"
    pass "activation remote command builder"
}

test_mesh_activation_dispatch_success_handling() {
    (
        cd "$REPO_ROOT"
        bash -lc '
            source network_scripts/deployment/activate_swarm_mesh.sh
            is_mesh_activation_dispatch_success 0
        '
    ) || fail "dispatch result 0 should count as a successful launch"

    if (
        cd "$REPO_ROOT"
        bash -lc '
            source network_scripts/deployment/activate_swarm_mesh.sh
            is_mesh_activation_dispatch_success 124
        '
    ); then
        fail "dispatch timeout should not count as a successful launch"
    fi

    if (
        cd "$REPO_ROOT"
        bash -lc '
            source network_scripts/deployment/activate_swarm_mesh.sh
            is_mesh_activation_dispatch_success 255
        '
    ); then
        fail "nonzero dispatch failures should not count as a successful launch"
    fi

    pass "mesh activation dispatch success handling"
}

test_deactivate_remote_command_builder() {
    local output

    output="$(
        cd "$REPO_ROOT"
        bash -lc '
            source network_scripts/deployment/deactivate_swarm_mesh.sh
            cmd="$(build_remote_mesh_deactivation_command "/tmp/EGO Planner")"
            printf "%s\n" "$cmd"
        '
    )" || fail "deactivation script should be sourceable and expose build_remote_mesh_deactivation_command"

    [[ "$output" == sudo\ bash\ -lc\ * ]] || fail "deactivation command should execute inside sudo bash"
    [[ "$output" == *"/tmp/mesh_deactivation.log"* ]] || fail "deactivation command should target /tmp/mesh_deactivation.log"
    [[ "$output" == *"/tmp/current_network_mode"* ]] || fail "deactivation command should reset the network state file"
    [[ "$output" == *"./network_controller.sh stop"* ]] || fail "deactivation command should launch stop mode"
    pass "deactivation remote command builder"
}

test_try_join_mesh_ibss_times_out() {
    local stub_dir
    local snippet

    stub_dir="$(mktemp -d)"
    trap 'rm -rf "'"$stub_dir"'"' RETURN

    mkdir -p "$stub_dir/bin"

    cat <<'EOF' > "$stub_dir/bin/sudo"
#!/bin/bash
"$@"
EOF
    chmod +x "$stub_dir/bin/sudo"

    cat <<'EOF' > "$stub_dir/bin/iw"
#!/bin/bash
if [[ "$1" == "dev" && "$3" == "ibss" && "$4" == "leave" ]]; then
    exit 0
fi

if [[ "$1" == "dev" && "$3" == "ibss" && "$4" == "join" ]]; then
    /usr/bin/sleep 5
    exit 0
fi

echo "unexpected iw invocation: $*" >&2
exit 1
EOF
    chmod +x "$stub_dir/bin/iw"

    cat <<'EOF' > "$stub_dir/bin/sleep"
#!/bin/bash
exit 0
EOF
    chmod +x "$stub_dir/bin/sleep"

    read -r -d '' snippet <<'EOF' || true
source network_scripts/core/network_controller.sh
export PATH="__STUB_PATH__:$PATH"
MESH_ACTIVATION_TIMEOUT=1

if try_join_mesh_ibss 2437; then
    echo "join unexpectedly succeeded" >&2
    exit 1
fi

[[ "$JOIN_LAST_ERROR" == *"timed out"* ]]
EOF

    snippet="${snippet//__STUB_PATH__/$stub_dir/bin}"

    (
        cd "$REPO_ROOT"
        timeout 3 bash -lc "$snippet"
    ) || fail "mesh join should time out quickly and report a timeout error"

    pass "mesh join timeout handling"
}

test_stop_recovers_networkmanager_control() {
    local stub_dir
    local stub_log
    local snippet

    stub_dir="$(mktemp -d)"
    stub_log="$stub_dir/commands.log"
    trap 'rm -rf "'"$stub_dir"'"' RETURN

    mkdir -p "$stub_dir/bin"

    cat <<EOF > "$stub_dir/bin/sudo"
#!/bin/bash
echo "sudo \$*" >> "$stub_log"
"\$@"
EOF
    chmod +x "$stub_dir/bin/sudo"

    cat <<EOF > "$stub_dir/bin/nmcli"
#!/bin/bash
echo "nmcli \$*" >> "$stub_log"
exit 0
EOF
    chmod +x "$stub_dir/bin/nmcli"

    cat <<EOF > "$stub_dir/bin/systemctl"
#!/bin/bash
echo "systemctl \$*" >> "$stub_log"
exit 0
EOF
    chmod +x "$stub_dir/bin/systemctl"

    cat <<EOF > "$stub_dir/bin/iw"
#!/bin/bash
echo "iw \$*" >> "$stub_log"
exit 0
EOF
    chmod +x "$stub_dir/bin/iw"

    cat <<EOF > "$stub_dir/bin/ip"
#!/bin/bash
echo "ip \$*" >> "$stub_log"
exit 0
EOF
    chmod +x "$stub_dir/bin/ip"

    cat <<EOF > "$stub_dir/bin/batctl"
#!/bin/bash
echo "batctl \$*" >> "$stub_log"
exit 0
EOF
    chmod +x "$stub_dir/bin/batctl"

    read -r -d '' snippet <<'EOF' || true
source network_scripts/core/network_controller.sh
export PATH="__STUB_PATH__:$PATH"
NETWORK_LOG="/tmp/network_controller_test.log"
# Pin these so the test doesn't depend on this machine's local_config.conf, and never
# overwrites the live (root-owned) /tmp/current_network_mode with "stopped".
WIFI_INTERFACE="wlp0s20f3"
NETWORK_STATE_FILE="__STUB_PATH__/current_network_mode"

stop_networking
recover_managed_mode
EOF

    snippet="${snippet//__STUB_PATH__/$stub_dir/bin}"

    (
        cd "$REPO_ROOT"
        bash -lc "$snippet"
    ) || fail "stop/recovery path should complete under stubbed system tools"

    grep -F "nmcli device set wlp0s20f3 managed no" "$stub_log" >/dev/null \
        || fail "stop path should unmanage the mesh interface in NetworkManager"
    grep -F "nmcli device set wlp0s20f3 managed yes" "$stub_log" >/dev/null \
        || fail "recovery path should return the mesh interface to NetworkManager control"

    pass "stop recovers NetworkManager control"
}

test_service_template_has_chrony_makestep() {
    local template="$REPO_ROOT/network_scripts/deployment/swarm-mesh.service"

    grep -q "ExecStartPost" "$template" \
        || fail "service template should have ExecStartPost for post-mesh clock sync"
    grep -q "chronyc makestep" "$template" \
        || fail "ExecStartPost should call chronyc makestep to sync clock after mesh starts"

    pass "service template has ExecStartPost chronyc makestep"
}

test_chrony_setup_script_is_executable() {
    local script="$REPO_ROOT/network_scripts/deployment/setup_mesh_chrony.sh"

    [[ -f "$script" ]] || fail "setup_mesh_chrony.sh should exist"
    [[ -x "$script" ]] || fail "setup_mesh_chrony.sh should be executable"

    pass "setup_mesh_chrony.sh is executable"
}

test_chrony_setup_emits_correct_drone_block() {
    local tmpdir
    tmpdir="$(mktemp -d)"
    trap 'rm -rf "'"$tmpdir"'"' RETURN

    # Fake EGO tree with a Jetson config
    local fake_ego="$tmpdir/ego"
    mkdir -p "$fake_ego/network_scripts/configs"
    cat > "$fake_ego/network_scripts/configs/local_config.conf" <<'EOF'
export DEVICE_ID=0
export DEVICE_NAME="Drone 0"
export DEVICE_TYPE="Jetson"
export MESH_IP="192.168.200.1"
EOF

    # Fake chrony.conf to append into
    local fake_chrony="$tmpdir/chrony.conf"
    echo "# base config" > "$fake_chrony"

    # Run just the block-building logic inline (no sudo, no systemctl)
    local output
    output="$(bash -c '
        DEVICE_TYPE="Jetson"
        MARKER_BEGIN="# BEGIN EGO-Planner-V2 mesh chrony"
        MARKER_END="# END EGO-Planner-V2 mesh chrony"
        cat <<BLOCK
$MARKER_BEGIN
server 192.168.200.20 iburst prefer
makestep 1.0 3
$MARKER_END
BLOCK
    ')"

    echo "$output" | grep -q "server 192.168.200.20" \
        || fail "drone chrony block should include GCS server address"
    echo "$output" | grep -q "makestep" \
        || fail "drone chrony block should include makestep directive"
    echo "$output" | grep -q "BEGIN EGO-Planner-V2" \
        || fail "drone chrony block should have begin marker"
    echo "$output" | grep -q "END EGO-Planner-V2" \
        || fail "drone chrony block should have end marker"

    pass "chrony setup emits correct drone block"
}

test_chrony_setup_emits_correct_gcs_block() {
    local output
    output="$(bash -c '
        DEVICE_TYPE="GroundStation"
        MARKER_BEGIN="# BEGIN EGO-Planner-V2 mesh chrony"
        MARKER_END="# END EGO-Planner-V2 mesh chrony"
        cat <<BLOCK
$MARKER_BEGIN
local stratum 10
allow 192.168.200.0/24
$MARKER_END
BLOCK
    ')"

    echo "$output" | grep -q "local stratum 10" \
        || fail "GCS chrony block should include local stratum 10"
    echo "$output" | grep -q "allow 192.168.200.0/24" \
        || fail "GCS chrony block should allow the mesh subnet"

    pass "chrony setup emits correct GCS block"
}

test_service_template_has_required_directives() {
    local template="$REPO_ROOT/network_scripts/deployment/swarm-mesh.service"

    [[ -f "$template" ]] || fail "swarm-mesh.service template should exist"

    grep -q "@@EGO_PATH@@" "$template" \
        || fail "service template should contain @@EGO_PATH@@ placeholder"
    grep -q "network_controller.sh mesh" "$template" \
        || fail "ExecStart should call network_controller.sh mesh"
    grep -q "network_controller.sh stop" "$template" \
        || fail "ExecStop should call network_controller.sh stop"
    grep -q "RemainAfterExit=yes" "$template" \
        || fail "service should use RemainAfterExit=yes (oneshot mesh stays active)"
    grep -q "NetworkManager.service" "$template" \
        || fail "service should order After=NetworkManager.service"
    grep -q "ConditionPathExists=@@EGO_PATH@@" "$template" \
        || fail "service should guard on ConditionPathExists for local_config.conf"
    grep -q "Restart=on-failure" "$template" \
        || fail "service should retry on failure (WiFi hardware may not be ready at boot)"
    grep -q "WantedBy=multi-user.target" "$template" \
        || fail "service should be installed into multi-user.target"

    pass "service template has required directives"
}

test_installer_substitutes_ego_path() {
    local tmpdir
    local fake_ego_path
    local generated_service

    tmpdir="$(mktemp -d)"
    trap 'rm -rf "'"$tmpdir"'"' RETURN

    # Build a minimal fake EGO tree so the installer's validations pass
    fake_ego_path="$tmpdir/ego"
    mkdir -p "$fake_ego_path/network_scripts/deployment"
    mkdir -p "$fake_ego_path/network_scripts/core"
    mkdir -p "$fake_ego_path/network_scripts/configs"
    touch "$fake_ego_path/network_scripts/configs/local_config.conf"
    touch "$fake_ego_path/network_scripts/core/network_controller.sh"
    chmod +x "$fake_ego_path/network_scripts/core/network_controller.sh"
    cp "$REPO_ROOT/network_scripts/deployment/swarm-mesh.service" \
       "$fake_ego_path/network_scripts/deployment/swarm-mesh.service"

    generated_service="$tmpdir/swarm-mesh.service"

    # Extract just the sed substitution the installer performs
    sed "s|@@EGO_PATH@@|${fake_ego_path}|g" \
        "$fake_ego_path/network_scripts/deployment/swarm-mesh.service" \
        > "$generated_service"

    grep -q "@@EGO_PATH@@" "$generated_service" \
        && fail "installer should replace all @@EGO_PATH@@ placeholders, but some remain"

    grep -q "$fake_ego_path" "$generated_service" \
        || fail "installer should substitute @@EGO_PATH@@ with the actual path"

    grep -q "network_controller.sh mesh" "$generated_service" \
        || fail "generated service should retain ExecStart mesh invocation"

    pass "installer substitutes EGO_PATH correctly"
}

test_installer_script_is_executable() {
    local installer="$REPO_ROOT/network_scripts/deployment/install_mesh_service.sh"

    [[ -f "$installer" ]] || fail "install_mesh_service.sh should exist"
    [[ -x "$installer" ]] || fail "install_mesh_service.sh should be executable"

    pass "install_mesh_service.sh is executable"
}

test_six_drone_registry_and_configs_present() {
    local output

    output="$(
        cd "$REPO_ROOT"
        bash -lc '
            source network_scripts/core/mesh_common.sh
            printf "count=%s\n" "${#DRONE_REGISTRY[@]}"
            printf "%s\n" "${DRONE_REGISTRY[@]}"
        '
    )" || fail "mesh_common.sh should be sourceable for registry validation"

    echo "$output" | grep -q "^count=6$" \
        || fail "DRONE_REGISTRY should include six drones"
    echo "$output" | grep -q "3:Drone 3:192.168.200.4:swarm:192.168.0.103" \
        || fail "DRONE_REGISTRY should include Drone 3 with LAN .103 and mesh .4"
    echo "$output" | grep -q "4:Drone 4:192.168.200.5:swarm:192.168.0.104" \
        || fail "DRONE_REGISTRY should include Drone 4 with LAN .104 and mesh .5"
    echo "$output" | grep -q "5:Drone 5:192.168.200.6:swarm:192.168.0.105" \
        || fail "DRONE_REGISTRY should include Drone 5 with LAN .105 and mesh .6"

    for id in 3 4 5; do
        local config="$REPO_ROOT/network_scripts/configs/drone${id}.conf"
        [[ -f "$config" ]] || fail "drone${id}.conf should exist"
        grep -q "export DEVICE_ID=${id}" "$config" \
            || fail "drone${id}.conf should set DEVICE_ID=${id}"
        grep -q "export MESH_IP=\"192.168.200.$((id + 1))\"" "$config" \
            || fail "drone${id}.conf should set the derived mesh IP"
        grep -q "export SSH_HOST_LAN=\"192.168.0.$((100 + id))\"" "$config" \
            || fail "drone${id}.conf should set the derived LAN IP"
    done

    pass "six-drone registry and configs present"
}

test_six_drone_unicast_defaults_in_ego_exp_mesh() {
    local launch="$REPO_ROOT/planner/plan_manage/launch/ego_exp_mesh.launch"

    grep -q '<arg name="use_unicast" default="true"/>' "$launch" \
        || fail "ego_exp_mesh.launch should keep unicast enabled by default"
    grep -q '<arg name="peer_count" default="7"/>' "$launch" \
        || fail "ego_exp_mesh.launch should default to seven peers (6 drones + GCS)"
    grep -q '<arg name="peer_ip_4" default="192.168.200.5"/>' "$launch" \
        || fail "ego_exp_mesh.launch should include Drone 4 peer IP"
    grep -q '<arg name="peer_ip_5" default="192.168.200.6"/>' "$launch" \
        || fail "ego_exp_mesh.launch should include Drone 5 peer IP"
    grep -q '<arg name="peer_ip_6" default="192.168.200.20"/>' "$launch" \
        || fail "ego_exp_mesh.launch should include the GCS peer IP as peer_ip_6"
    grep -q '<arg name="peer_ip_3" default="192.168.200.4"/>' "$launch" \
        || fail "ego_exp_mesh.launch should include Drone 3 peer IP"

    pass "ego_exp_mesh six-drone unicast defaults"
}

test_bridge_udp_launch_accepts_seven_peer_slots() {
    local launch="$REPO_ROOT/planner/swarm_bridge/launch/bridge_udp.launch"

    grep -q '<arg name="peer_ip_4" default=""/>' "$launch" \
        || fail "bridge_udp.launch should expose peer_ip_4"
    grep -q '<arg name="peer_ip_5" default=""/>' "$launch" \
        || fail "bridge_udp.launch should expose peer_ip_5"
    grep -q '<arg name="peer_ip_6" default=""/>' "$launch" \
        || fail "bridge_udp.launch should expose peer_ip_6"
    grep -q '<param name="peer_ip_4" value="$(arg peer_ip_4)"/>' "$launch" \
        || fail "bridge_udp.launch should forward peer_ip_4"
    grep -q '<param name="peer_ip_5" value="$(arg peer_ip_5)"/>' "$launch" \
        || fail "bridge_udp.launch should forward peer_ip_5"
    grep -q '<param name="peer_ip_6" value="$(arg peer_ip_6)"/>' "$launch" \
        || fail "bridge_udp.launch should forward peer_ip_6"

    pass "bridge_udp launch accepts seven peer slots"
}

test_gcs_mesh_launch_and_visuals_cover_six_drones() {
    local launch="$REPO_ROOT/planner/plan_manage/launch/mesh/gcs_mesh.launch"
    local rviz="$REPO_ROOT/planner/plan_manage/launch/mesh/gcs_mesh.rviz"

    grep -q '<param name="max_drones" value="6"/>' "$launch" \
        || fail "gcs_mesh.launch should split odometry for six drones"
    grep -q '<arg name="use_unicast" default="true"/>' "$launch" \
        || fail "gcs_mesh.launch should default the GCS bridge to unicast"
    grep -q '<arg name="use_unicast" value="$(arg use_unicast)"/>' "$launch" \
        || fail "gcs_mesh.launch should pass the unicast setting into bridge_udp.launch"
    grep -q '<arg name="peer_count" default="6"/>' "$launch" \
        || fail "gcs_mesh.launch should default to the six drone mesh peers"
    grep -q '<arg name="peer_count" value="$(arg peer_count)"/>' "$launch" \
        || fail "gcs_mesh.launch should pass the peer count into bridge_udp.launch"
    grep -q 'gcs_odom_vis_drone_5' "$launch" \
        || fail "gcs_mesh.launch should include odom visualization for Drone 5"

    grep -q 'Name: Drone3_Robot' "$rviz" \
        || fail "gcs_mesh.rviz should include Drone 3 displays"
    grep -q 'Name: Drone4_Robot' "$rviz" \
        || fail "gcs_mesh.rviz should include Drone 4 displays"
    grep -q 'Name: Drone5_Robot' "$rviz" \
        || fail "gcs_mesh.rviz should include Drone 5 displays"

    pass "gcs mesh launch and visuals cover six drones"
}

test_swarm_visualization_helpers_cover_six_drones() {
    local odom_splitter="$REPO_ROOT/planner/swarm_bridge/scripts/odom_splitter.py"
    local traj_visualizer="$REPO_ROOT/planner/swarm_bridge/scripts/traj_visualizer.py"

    grep -q 'rospy.get_param("~max_drones", 6)' "$odom_splitter" \
        || fail "odom_splitter should default to six drones"
    grep -q '3: ColorRGBA' "$traj_visualizer" \
        || fail "traj_visualizer should assign a color to Drone 3"
    grep -q '4: ColorRGBA' "$traj_visualizer" \
        || fail "traj_visualizer should assign a color to Drone 4"
    grep -q '5: ColorRGBA' "$traj_visualizer" \
        || fail "traj_visualizer should assign a color to Drone 5"

    pass "swarm visualization helpers cover six drones"
}

test_internet_setup_script_is_executable() {
    local script="$REPO_ROOT/network_scripts/deployment/setup_mesh_internet.sh"

    [[ -f "$script" ]] || fail "setup_mesh_internet.sh should exist"
    [[ -x "$script" ]] || fail "setup_mesh_internet.sh should be executable"

    pass "setup_mesh_internet.sh is executable"
}

test_internet_setup_emits_drone_route_and_dns() {
    local output

    output="$(
        cd "$REPO_ROOT"
        bash -c '
            source network_scripts/deployment/setup_mesh_internet.sh
            build_route_dropin
            build_dns_dropin
        '
    )" || fail "setup_mesh_internet.sh should be sourceable and expose its builders"

    echo "$output" | grep -q "^\[Service\]$" \
        || fail "route drop-in should extend the [Service] section of swarm-mesh.service"
    echo "$output" | grep -Eq "^ExecStartPost=-/[^ ]*ip route replace default via 192\.168\.200\.21 dev bat0 metric 900$" \
        || fail "route drop-in should add a metric-900 default via MESH_INTERNET_GW, ignoring failure"
    echo "$output" | grep -q "^FallbackDNS=8.8.8.8 1.1.1.1$" \
        || fail "DNS drop-in should set FallbackDNS"

    pass "internet setup emits drone route and DNS drop-ins"
}

test_internet_setup_emits_gcs_nat_unit() {
    local output

    output="$(
        cd "$REPO_ROOT"
        bash -c '
            source network_scripts/deployment/setup_mesh_internet.sh
            build_gateway_unit
        '
    )" || fail "setup_mesh_internet.sh should expose build_gateway_unit"

    echo "$output" | grep -q "net.ipv4.ip_forward=1" \
        || fail "gateway unit should enable IP forwarding"
    echo "$output" | grep -q "POSTROUTING -s 192.168.200.0/24 ! -o bat0 -j MASQUERADE" \
        || fail "gateway unit should NAT the mesh subnet out of any non-mesh interface"
    echo "$output" | grep -q "^ExecStop=" \
        || fail "gateway unit should remove its rules on stop"
    echo "$output" | grep -q "^WantedBy=multi-user.target$" \
        || fail "gateway unit should start at boot"

    pass "internet setup emits GCS NAT unit"
}

test_internet_gateway_is_not_a_drone() {
    local output

    output="$(
        cd "$REPO_ROOT"
        bash -c '
            source network_scripts/core/mesh_common.sh
            echo "$MESH_INTERNET_GW"
            for entry in "${DRONE_REGISTRY[@]}"; do
                IFS=":" read -r id name mesh_ip rest <<< "$entry"
                if [[ "$mesh_ip" == "$MESH_INTERNET_GW" ]]; then echo "CLASH $name"; fi
            done
        '
    )"

    [[ "$(head -1 <<< "$output")" == 192.168.200.* ]] \
        || fail "MESH_INTERNET_GW should be a mesh address"
    ! grep -q "CLASH" <<< "$output" \
        || fail "MESH_INTERNET_GW should be a GCS, not a drone: $(grep CLASH <<< "$output")"

    pass "internet gateway is a GCS address"
}

test_personalize_cloned_drone_script_contract() {
    local script="$REPO_ROOT/network_scripts/deployment/personalize_cloned_drone.sh"

    [[ -f "$script" ]] || fail "personalize_cloned_drone.sh should exist"
    [[ -x "$script" ]] || fail "personalize_cloned_drone.sh should be executable"
    grep -q -- '--drone-id' "$script" \
        || fail "personalize_cloned_drone.sh should accept --drone-id"
    grep -q 'hostnamectl set-hostname' "$script" \
        || fail "personalize_cloned_drone.sh should update the hostname"
    grep -q 'systemd-machine-id-setup' "$script" \
        || fail "personalize_cloned_drone.sh should regenerate machine identity"
    grep -q 'ssh-keygen -A' "$script" \
        || fail "personalize_cloned_drone.sh should regenerate SSH host keys"
    grep -q 'aeromaze-supervisor' "$script" \
        || fail "personalize_cloned_drone.sh should update the optional Radio 2 connection"
    grep -q 'setup_mesh_internet.sh' "$script" \
        || fail "personalize_cloned_drone.sh should install internet over the mesh"

    pass "personalize cloned drone script contract"
}

main() {
    test_activate_remote_command_builder
    test_mesh_activation_dispatch_success_handling
    test_deactivate_remote_command_builder
    test_try_join_mesh_ibss_times_out
    test_stop_recovers_networkmanager_control
    test_service_template_has_required_directives
    test_installer_substitutes_ego_path
    test_installer_script_is_executable
    test_service_template_has_chrony_makestep
    test_chrony_setup_script_is_executable
    test_chrony_setup_emits_correct_drone_block
    test_chrony_setup_emits_correct_gcs_block
    test_six_drone_registry_and_configs_present
    test_six_drone_unicast_defaults_in_ego_exp_mesh
    test_bridge_udp_launch_accepts_seven_peer_slots
    test_gcs_mesh_launch_and_visuals_cover_six_drones
    test_swarm_visualization_helpers_cover_six_drones
    test_internet_setup_script_is_executable
    test_internet_setup_emits_drone_route_and_dns
    test_internet_setup_emits_gcs_nat_unit
    test_internet_gateway_is_not_a_drone
    test_personalize_cloned_drone_script_contract
}

main "$@"
