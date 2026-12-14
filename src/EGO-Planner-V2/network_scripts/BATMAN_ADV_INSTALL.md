# Batman-adv Installation Guide

This guide explains how to install batman-adv mesh networking on drones for the EGO-Planner-V2 swarm system.

## Prerequisites

- Ubuntu 18.04/20.04/22.04 or Debian-based system
- WiFi adapter that supports ad-hoc (IBSS) mode
- SSH access to the drone

---

## Quick Install (All Drones from GCS)

Run this from GCS to install batman-adv on all drones at once:

```bash
for ip in 192.168.0.100 192.168.0.101 192.168.0.103; do
    echo "=== Installing batman-adv on $ip ==="
    ssh swarm@$ip "sudo apt update && sudo apt install -y batctl && sudo modprobe batman-adv && echo 'batman-adv' | sudo tee -a /etc/modules"
    echo ""
done
```

---

## Manual Installation (Per Drone)

### Step 1: Check if Already Installed

```bash
# Check for kernel module
lsmod | grep batman

# Check for batctl utility
batctl -v
```

If both commands return results, batman-adv is already installed.

### Step 2: Install batctl Package

```bash
sudo apt update
sudo apt install -y batctl
```

This installs both the `batctl` utility and ensures the `batman-adv` kernel module is available.

### Step 3: Load the Kernel Module

```bash
sudo modprobe batman-adv
```

### Step 4: Verify Installation

```bash
# Should show batman_adv module
lsmod | grep batman

# Should show version (e.g., batctl 2021.4)
batctl -v
```

### Step 5: Enable Auto-load on Boot

```bash
echo "batman-adv" | sudo tee -a /etc/modules
```

This ensures batman-adv loads automatically when the drone boots.

---

## Passwordless Sudo for Mesh Commands (Recommended)

The mesh activation scripts require sudo for network commands. To avoid password prompts during automated activation:

### Step 1: Create Sudoers File

```bash
sudo visudo -f /etc/sudoers.d/mesh-network
```

### Step 2: Add These Lines

```
# Allow mesh network commands without password
swarm ALL=(ALL) NOPASSWD: /sbin/modprobe batman-adv
swarm ALL=(ALL) NOPASSWD: /sbin/ip *
swarm ALL=(ALL) NOPASSWD: /usr/sbin/iw *
swarm ALL=(ALL) NOPASSWD: /usr/sbin/batctl *
swarm ALL=(ALL) NOPASSWD: /sbin/ifconfig *
```

Save and exit (Ctrl+X, then Y, then Enter in nano).

### Quick Setup (All Drones from GCS)

```bash
for ip in 192.168.0.100 192.168.0.101 192.168.0.103; do
    echo "=== Setting up passwordless sudo on $ip ==="
    ssh swarm@$ip "echo 'swarm ALL=(ALL) NOPASSWD: /sbin/modprobe batman-adv
swarm ALL=(ALL) NOPASSWD: /sbin/ip *
swarm ALL=(ALL) NOPASSWD: /usr/sbin/iw *
swarm ALL=(ALL) NOPASSWD: /usr/sbin/batctl *
swarm ALL=(ALL) NOPASSWD: /sbin/ifconfig *' | sudo tee /etc/sudoers.d/mesh-network && sudo chmod 440 /etc/sudoers.d/mesh-network"
    echo ""
done
```

---

## Verification

After installation, verify on each drone:

```bash
# Test module loading (should work without password prompt)
sudo modprobe batman-adv

# Check module is loaded
lsmod | grep batman

# Check batctl version
batctl -v

# Test batctl commands (should work without password)
sudo batctl -v
```

---

## Troubleshooting

### "batman-adv module not found"

The kernel module may not be available. Try:

```bash
# Check available kernel modules
find /lib/modules/$(uname -r) -name "*batman*"

# If not found, install linux-modules-extra
sudo apt install linux-modules-extra-$(uname -r)
sudo modprobe batman-adv
```

### "sudo: a terminal is required to read the password"

This error occurs when SSH is trying to run sudo commands non-interactively. Set up passwordless sudo as described above.

### WiFi Interface Not Found

Check your WiFi interface name:

```bash
ip link show | grep -E "wlan|wlo|wlp"
```

Update your `local_config.conf` with the correct interface name:

```bash
export WIFI_INTERFACE="wlan0"  # or wlo1, wlp2s0, etc.
```

---

## Complete Setup Checklist

For each drone:

- [ ] Install batctl: `sudo apt install batctl`
- [ ] Load module: `sudo modprobe batman-adv`
- [ ] Enable auto-load: `echo "batman-adv" | sudo tee -a /etc/modules`
- [ ] Set up passwordless sudo (see above)
- [ ] Verify: `batctl -v` and `lsmod | grep batman`
- [ ] Copy network_scripts to drone
- [ ] Set local_config.conf for this drone
