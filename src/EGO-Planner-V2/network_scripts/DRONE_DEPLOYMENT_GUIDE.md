# Deploying Mesh Network to Drones (Preserving Tuned Parameters)

This guide explains how to add mesh network capability to drones that already have customized EGO-Planner-V2 installations with tuned parameters.

## Overview

**Problem:** Drones have tuned EGO-Planner parameters that must not be overwritten.

**Solution:** Only copy the NEW mesh-related files - existing parameters remain untouched.

## Drone Workspace Paths

| Drone | SSH Access | EGO-Planner Path |
|-------|------------|------------------|
| Drone 0 (NUC) | `swarm1@192.168.0.110` | `~/aeromaze/planner_ws/src/EGO-Planner-V2` |
| Drone 1 (Jetson) | `swarm@192.168.0.111` | `~/aeromaze/planner_ws/src/EGO-Planner-V2` |
| Drone 2 | `swarm@192.168.0.112` | `~/aeromaze/planner_ws/src/EGO-Planner-V2` |

## Files to Copy (Minimal Set)

```
Only these NEW files/directories need to be copied:

network_scripts/              <-- ENTIRE directory (NEW)
├── configs/
│   ├── drone0.conf
│   ├── drone1.conf
│   ├── drone2.conf
│   └── gcs.conf
├── core/
│   ├── mesh_common.sh
│   ├── network_controller.sh
│   └── emergency_recovery.sh
├── deployment/
│   ├── activate_swarm_mesh.sh
│   └── mesh_status.sh
└── README.md

planner/plan_manage/launch/
└── ego_exp_mesh.launch   <-- NEW wrapper file (create per drone)
```

**NOT copied:** All existing launch files (`ego_exp.launch`), parameter XMLs, and tuning values.

---

## Step-by-Step Deployment

### Step 1: Copy network_scripts to Drone 0 (NUC)

From GCS terminal:

```bash
scp -r ~/EGO-Planner-V2/network_scripts \
    swarm@192.168.0.100:~/aeromaze/planner_ws/src/EGO-Planner-V2/
```

### Step 2: Copy network_scripts to Drone 1 (Jetson)

```bash
scp -r ~/EGO-Planner-V2/network_scripts \
    swarm@192.168.0.101:~/aeromaze/planner_ws/src/EGO-Planner-V2/
```

### Step 3: Configure Each Drone

SSH to each drone and set up the local configuration:

**On Drone 0:**
```bash
ssh swarm@192.168.0.100

cd ~/aeromaze/planner_ws/src/EGO-Planner-V2/network_scripts/configs
cp drone0.conf local_config.conf

# Make scripts executable
chmod +x ~/aeromaze/planner_ws/src/EGO-Planner-V2/network_scripts/core/*.sh
chmod +x ~/aeromaze/planner_ws/src/EGO-Planner-V2/network_scripts/deployment/*.sh
```

**On Drone 1:**
```bash
ssh swarm@192.168.0.101

cd ~/aeromaze/planner_ws/src/EGO-Planner-V2/network_scripts/configs
cp drone1.conf local_config.conf
*-
# Make scripts executable
chmod +x ~/aeromaze/planner_ws/src/EGO-Planner-V2/network_scripts/core/*.sh
chmod +x ~/aeromaze/planner_ws/src/EGO-Planner-V2/network_scripts/deployment/*.sh
```

### Step 4: Verify WiFi Interface Name

On each drone, check the WiFi interface name:

```bash
ip link show | grep -E "wlan|wlo|wlp"
```

If it differs from the config, edit `local_config.conf`:
```bash
nano ~/aeromaze/planner_ws/src/EGO-Planner-V2/network_scripts/configs/local_config.conf
# Change WIFI_INTERFACE to match your hardware
```

### Step 5: Build swarm_bridge Package

The swarm_bridge package exists but needs to be built:

```bash
cd ~/aeromaze/planner_ws
catkin build swarm_bridge
source devel/setup.bash
```

### Step 6: Test Network Controller

```bash
cd ~/aeromaze/planner_ws/src/EGO-Planner-V2/network_scripts/core
./network_controller.sh status
```

---

## Integrating Mesh with Your Existing Launch (planner.sh)

Your drones currently launch EGO-Planner via:
```
~/aeromaze/utils/super_setup/planner.sh → roslaunch ego_planner ego_exp.launch
```

The `ego_exp.launch` contains all your tuned parameters. **Do NOT modify it.**

### Solution: Create a Wrapper Launch File

Create `ego_exp_mesh.launch` that includes both the bridge AND your existing tuned launch:

**On each drone, create this file:**
```bash
nano ~/aeromaze/planner_ws/src/EGO-Planner-V2/planner/plan_manage/launch/ego_exp_mesh.launch
```

**Contents for Drone 0 (drone_id=0):**
```xml
<launch>
    <!-- Swarm Bridge for mesh trajectory exchange -->
    <include file="$(find swarm_bridge)/launch/bridge_udp.launch">
        <arg name="drone_id" value="0"/>
        <arg name="broadcast_ip" value="192.168.200.255"/>
    </include>

    <!-- Your existing tuned ego_exp.launch (unchanged) -->
    <include file="$(find ego_planner)/launch/ego_exp.launch"/>
</launch>
```

**Contents for Drone 1 (drone_id=1):**
```xml
<launch>
    <include file="$(find swarm_bridge)/launch/bridge_udp.launch">
        <arg name="drone_id" value="1"/>
        <arg name="broadcast_ip" value="192.168.200.255"/>
    </include>
    <include file="$(find ego_planner)/launch/ego_exp.launch"/>
</launch>
```

**Contents for Drone 2 (drone_id=2):**
```xml
<launch>
    <include file="$(find swarm_bridge)/launch/bridge_udp.launch">
        <arg name="drone_id" value="2"/>
        <arg name="broadcast_ip" value="192.168.200.255"/>
    </include>
    <include file="$(find ego_planner)/launch/ego_exp.launch"/>
</launch>
```

### Update planner.sh

Modify `~/aeromaze/utils/super_setup/planner.sh` to use the new mesh launch:

**Before:**
```bash
roslaunch ego_planner ego_exp.launch > $LOGDIR/planner.log 2>&1 &
```

**After:**
```bash
roslaunch ego_planner ego_exp_mesh.launch > $LOGDIR/planner.log 2>&1 &
```

### Alternative: Keep Both Options

You can keep both launch files and choose at runtime:

```bash
# For mesh swarm operation:
roslaunch ego_planner ego_exp_mesh.launch

# For standalone operation (no mesh):
roslaunch ego_planner ego_exp.launch
```

Or create two scripts:
- `planner.sh` - original, no mesh
- `planner_mesh.sh` - with mesh networking

---

## Quick Reference: Drone IP Addresses

| Drone | drone_id | Mesh IP | IBSS IP (fallback) |
|-------|----------|---------|-------------------|
| Drone 0 | 0 | 192.168.200.1 | 192.168.100.1 |
| Drone 1 | 1 | 192.168.200.2 | 192.168.100.2 |
| Drone 2 | 2 | 192.168.200.3 | 192.168.100.3 |
| GCS | 999 | 192.168.200.20 | 192.168.100.10 |

---

## Deployment Checklist

### Per Drone:

- [ ] Copy `network_scripts/` directory via scp
- [ ] SSH to drone
- [ ] Copy correct config: `cp <name>.conf local_config.conf`
- [ ] Make scripts executable: `chmod +x .../*.sh`
- [ ] Verify WiFi interface name matches config
- [ ] Build swarm_bridge: `catkin_make --only-pkg-with-deps swarm_bridge`
- [ ] Create `ego_exp_mesh.launch` with correct drone_id
- [ ] Update `planner.sh` to use `ego_exp_mesh.launch`
- [ ] Test: `./network_controller.sh status`

### After All Drones Configured:

- [ ] Test mesh activation from GCS: `./activate_swarm_mesh.sh`
- [ ] Verify connectivity: `./mesh_status.sh`
- [ ] Test trajectory exchange between drones

---

## Troubleshooting

### "swarm_bridge package not found"
```bash
cd ~/aeromaze/planner_ws
catkin_make --only-pkg-with-deps swarm_bridge
source devel/setup.bash
```

### "Permission denied" on scripts
```bash
chmod +x ~/aeromaze/planner_ws/src/EGO-Planner-V2/network_scripts/core/*.sh
chmod +x ~/aeromaze/planner_ws/src/EGO-Planner-V2/network_scripts/deployment/*.sh
```

### "No such file: local_config.conf"
```bash
cd ~/aeromaze/planner_ws/src/EGO-Planner-V2/network_scripts/configs
cp drone0.conf local_config.conf  # Use correct drone name
```

### WiFi interface not found
```bash
# Check actual interface name
ip link show

# Update config
nano local_config.conf
# Set WIFI_INTERFACE to correct name
```
