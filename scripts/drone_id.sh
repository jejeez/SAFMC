# Sourced (not run) by the scripts:   source "$(dirname "${BASH_SOURCE[0]}")/drone_id.sh" || exit 1
# Sets DRONE_ID (0-5) and DRONE_CONFIG from ~/swarm_ws/config/drone_config.yaml (as aeromaze drone_id.sh;
# plain sed instead of yq, which is not installed on the Pi).
DRONE_CONFIG="$HOME/swarm_ws/config/drone_config.yaml"
DRONE_ID=$(sed -n 's/^drone_id:[[:space:]]*\([0-9]*\).*/\1/p' "$DRONE_CONFIG" 2>/dev/null | head -1)
if ! [[ "$DRONE_ID" =~ ^[0-5]$ ]]; then
    echo "drone_id '$DRONE_ID' in $DRONE_CONFIG is not 0-5" >&2
    return 1
fi
