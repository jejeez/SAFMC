#!/bin/bash
# =============================================================================
# EGO-Planner-V2 Internet over the Mesh
# Keeps a drone online when its own uplink (USB WiFi wlan1) is unplugged or has no
# internet, by borrowing a GCS's internet over the mesh:
#   - Drones (Jetson)     → fallback default route via the GCS (MESH_INTERNET_GW in
#                           core/mesh_common.sh) on bat0 with metric 900, added each time
#                           swarm-mesh.service starts, plus fallback DNS for when wlan1's
#                           DNS is gone. wlan1's default route (metric 600) wins whenever it
#                           is up; NetworkManager adds 20000 to it while its connectivity
#                           check fails.
#   - GCS (GroundStation) → mesh-gateway.service: NAT the mesh subnet out of the GCS's own
#                           internet connection.
#
# Usage (run as root or with sudo):
#   sudo ./setup_mesh_internet.sh              # install
#   sudo ./setup_mesh_internet.sh --uninstall  # remove
#
# Must be run after local_config.conf is in place. Re-running is safe. After changing
# MESH_INTERNET_GW (e.g. to the GCS on .20), re-run it on every drone.
# =============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
EGO_PATH="$(cd "$SCRIPT_DIR/../.." && pwd)"
CONFIG_DIR="$EGO_PATH/network_scripts/configs"
# shellcheck source=../core/mesh_common.sh
source "$EGO_PATH/network_scripts/core/mesh_common.sh"

ROUTE_DROPIN="/etc/systemd/system/swarm-mesh.service.d/internet-via-gcs.conf"
DNS_DROPIN="/etc/systemd/resolved.conf.d/mesh-fallback-dns.conf"
GATEWAY_UNIT="/etc/systemd/system/mesh-gateway.service"
FALLBACK_METRIC=900
FALLBACK_DNS="8.8.8.8 1.1.1.1"
IP_BIN="$(command -v ip || echo /usr/sbin/ip)"
SYSCTL_BIN="$(command -v sysctl || echo /usr/sbin/sysctl)"

# ---- Helpers ----

die() { echo "ERROR: $*" >&2; exit 1; }
info() { echo "  $*"; }
ok() { echo "  ✓ $*"; }

check_root() {
    [[ $EUID -eq 0 ]] || die "This script must be run as root (use sudo)"
}

load_config() {
    local config_file="$CONFIG_DIR/local_config.conf"
    [[ -f "$config_file" ]] || die "No local_config.conf found at $config_file
  Copy the appropriate drone/gcs config first."
    # shellcheck source=/dev/null
    source "$config_file"
}

restart_resolved() {
    if systemctl restart systemd-resolved 2>/dev/null; then
        ok "Restarted systemd-resolved"
    else
        info "Warning: could not restart systemd-resolved — restart it manually: sudo systemctl restart systemd-resolved"
    fi
}

# ---- Drone (Jetson): fallback route + DNS ----

build_route_dropin() {
    cat <<EOF
# Installed by setup_mesh_internet.sh: fallback internet over the mesh via the GCS
# ($MESH_INTERNET_GW), which NATs to its own uplink. Metric $FALLBACK_METRIC > wlan1 (600), so it
# is used only when wlan1 has no default route or NetworkManager has penalised it.
[Service]
ExecStartPost=-$IP_BIN route replace default via $MESH_INTERNET_GW dev $MESH_INTERFACE metric $FALLBACK_METRIC
EOF
}

build_dns_dropin() {
    cat <<EOF
# Installed by setup_mesh_internet.sh. Used only when no interface provides DNS, e.g. wlan1
# is down and the internet goes through the GCS over the mesh.
[Resolve]
FallbackDNS=$FALLBACK_DNS
EOF
}

install_drone() {
    mkdir -p "$(dirname "$ROUTE_DROPIN")" "$(dirname "$DNS_DROPIN")"
    build_route_dropin > "$ROUTE_DROPIN"
    ok "Installed $ROUTE_DROPIN: default via $MESH_INTERNET_GW, metric $FALLBACK_METRIC"
    build_dns_dropin > "$DNS_DROPIN"
    ok "Installed $DNS_DROPIN: FallbackDNS=$FALLBACK_DNS"

    systemctl daemon-reload
    restart_resolved

    # Add the route now too when the mesh is already up, so no reboot is needed.
    if ip -4 addr show dev "$MESH_INTERFACE" 2>/dev/null | grep -q "inet "; then
        ip route replace default via "$MESH_INTERNET_GW" dev "$MESH_INTERFACE" metric "$FALLBACK_METRIC"
        ok "Added the fallback route now"
    else
        info "Mesh is not up yet: swarm-mesh.service adds the route when it starts"
    fi

    echo ""
    echo "Done. Verify with:"
    echo "  ip route show default    # should list: default via $MESH_INTERNET_GW dev $MESH_INTERFACE metric $FALLBACK_METRIC"
    echo "The GCS on $MESH_INTERNET_GW must run mesh-gateway.service (this script, run on the GCS)."
}

uninstall_drone() {
    rm -f "$ROUTE_DROPIN" "$DNS_DROPIN"
    rmdir "$(dirname "$ROUTE_DROPIN")" 2>/dev/null || true
    ok "Removed $ROUTE_DROPIN and $DNS_DROPIN"
    systemctl daemon-reload
    restart_resolved
    ip route del default dev "$MESH_INTERFACE" metric "$FALLBACK_METRIC" 2>/dev/null || true
    ok "Removed the fallback route"
}

# ---- GCS (GroundStation): NAT the mesh out of this machine's internet ----

build_gateway_unit() {
    local nat="POSTROUTING -s ${MESH_SUBNET}.0/24 ! -o $MESH_INTERFACE -j MASQUERADE"
    local out="FORWARD -i $MESH_INTERFACE ! -o $MESH_INTERFACE -j ACCEPT"
    local back="FORWARD ! -i $MESH_INTERFACE -o $MESH_INTERFACE -m conntrack --ctstate RELATED,ESTABLISHED -j ACCEPT"
    cat <<EOF
# Installed by setup_mesh_internet.sh: drones on the mesh use this GCS as their fallback
# internet gateway (MESH_INTERNET_GW). Each rule is added only if it is missing.
[Unit]
Description=Share this GCS's internet with the drone mesh (NAT for ${MESH_SUBNET}.0/24)
After=network.target

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=$SYSCTL_BIN -w net.ipv4.ip_forward=1
ExecStart=/bin/sh -c 'iptables -t nat -C $nat 2>/dev/null || iptables -t nat -A $nat'
ExecStart=/bin/sh -c 'iptables -C $out 2>/dev/null || iptables -I $out'
ExecStart=/bin/sh -c 'iptables -C $back 2>/dev/null || iptables -I $back'
ExecStop=/bin/sh -c 'iptables -t nat -D $nat 2>/dev/null; iptables -D $out 2>/dev/null; iptables -D $back 2>/dev/null; true'

[Install]
WantedBy=multi-user.target
EOF
}

install_gcs() {
    build_gateway_unit > "$GATEWAY_UNIT"
    ok "Installed $GATEWAY_UNIT"
    systemctl daemon-reload
    systemctl enable mesh-gateway.service
    systemctl restart mesh-gateway.service
    ok "mesh-gateway.service enabled and running: ${MESH_SUBNET}.0/24 → this machine's internet"

    if [[ "${MESH_IP:-}" != "$MESH_INTERNET_GW" ]]; then
        info "Warning: drones send their fallback internet to $MESH_INTERNET_GW, but this GCS is ${MESH_IP:-unset}."
        info "Set MESH_INTERNET_GW in core/mesh_common.sh to this GCS and re-run this script on every drone."
    fi

    echo ""
    echo "Done. Verify with:"
    echo "  sudo iptables -t nat -S POSTROUTING   # should list: -s ${MESH_SUBNET}.0/24 ! -o $MESH_INTERFACE -j MASQUERADE"
}

uninstall_gcs() {
    systemctl disable --now mesh-gateway.service 2>/dev/null || true
    rm -f "$GATEWAY_UNIT"
    systemctl daemon-reload
    ok "Stopped and removed mesh-gateway.service (its NAT rules are removed on stop)"
}

# ---- Main ----

main() {
    local action="${1:-}"
    case "$action" in
        ""|--install|--uninstall|-u) ;;
        *)
            echo "Usage: sudo $0 [--install|--uninstall]"
            exit 1
            ;;
    esac

    check_root
    load_config
    echo "Internet over the mesh on $DEVICE_NAME ($DEVICE_TYPE)..."
    echo ""

    case "$DEVICE_TYPE" in
        Jetson)
            if [[ "$action" == "--uninstall" || "$action" == "-u" ]]; then uninstall_drone; else install_drone; fi
            ;;
        GroundStation)
            if [[ "$action" == "--uninstall" || "$action" == "-u" ]]; then uninstall_gcs; else install_gcs; fi
            ;;
        *)
            die "Unknown DEVICE_TYPE '$DEVICE_TYPE' in local_config.conf (expected Jetson or GroundStation)"
            ;;
    esac
}

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    main "$@"
fi
