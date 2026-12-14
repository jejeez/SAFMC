#!/bin/bash
# System settings for flight, from aeromaze lio.sh; and back to what they were (byebye.sh).
#   perf.sh on    performance governor, jetson_clocks (CPU, GPU and memory clocks at maximum), big
#                 UDP buffers for the MID360, no transparent huge pages, RT budgets (nodes started
#                 from this shell, and the boot-time mavros), eth0 interrupt on core 0
#   perf.sh off   restore the values saved by "on"
# Runtime only (a reboot also undoes it); passwordless sudo (sudo -n), no password in this file.
# The power mode (nvpmodel, now 25 W) is left as it is, as in aeromaze.
SAVE=$HOME/ros_log/.perf_saved
mkdir -p "$SAVE"
S() { sudo -n "$@"; }
put() { echo "$1" | S tee "$2" > /dev/null; }   # put <value> <file>
CG_ROOT=/sys/fs/cgroup/cpu,cpuacct
IRQ=$(grep -m1 eth0 /proc/interrupts | sed 's/:.*//;s/ //g')
# RT budget (cpu.rt_runtime_us, per CPU per 1 s period) for two cgroup chains: the one this shell is
# in (the nodes started from here inherit it) and the boot service that runs mavros. The children's
# budgets may not add up to more than the root's 950000, hence 650000 + 250000. Measured: no FIFO
# thread here uses more than 30 % of its core (mavros 21 %).
USER_BUDGET=650000
SVC_BUDGET=250000
cgf() { echo "$CG_ROOT$1/cpu.rt_runtime_us"; }
chain() { local P="" part; for part in $(echo "$1" | tr '/' ' '); do P="$P/$part"; echo "$P"; done; }
USER_CHAIN=$(chain "$(grep -oP 'cpu,cpuacct:\K.*' /proc/$$/cgroup)")
SVC_CHAIN=$(chain /system.slice/roslaunch_autostart.service)
set_chain() {   # set_chain <value> <cgroup>... (top-down): lower the deepest first, raise the top first
    local v=$1 i d; shift
    local dirs=("$@")
    for ((i=${#dirs[@]}-1; i>=0; i--)); do d=${dirs[$i]}; [ "$(cat "$(cgf "$d")")" -gt "$v" ] && put "$v" "$(cgf "$d")"; done
    for d in "${dirs[@]}"; do [ "$(cat "$(cgf "$d")")" -lt "$v" ] && put "$v" "$(cgf "$d")"; done
}

case "$1" in
on)
    S true || { echo "[perf] needs passwordless sudo" >&2; exit 1; }
    # Save once: a second "on" must not save the flight settings as the defaults.
    if [ ! -f "$SAVE/governor" ]; then
        cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor > "$SAVE/governor"
        sed 's/.*\[\(.*\)\].*/\1/' /sys/kernel/mm/transparent_hugepage/enabled > "$SAVE/thp"
        sysctl -n net.core.rmem_max > "$SAVE/rmem_max"
        sysctl -n net.core.rmem_default > "$SAVE/rmem_default"
        sysctl -n kernel.sched_rt_runtime_us > "$SAVE/rt_runtime"
        [ -n "$IRQ" ] && cat /proc/irq/$IRQ/smp_affinity_list > "$SAVE/irq"
        for d in $USER_CHAIN; do echo "$d $(cat "$(cgf "$d")")"; done > "$SAVE/cg_user"
        for d in $SVC_CHAIN; do [ -f "$(cgf "$d")" ] && echo "$d $(cat "$(cgf "$d")")"; done > "$SAVE/cg_svc"
        S jetson_clocks --store "$SAVE/jetson_clocks" > /dev/null 2>&1
        # jetson_clocks --store writes as root: let byebye read it back without a race
        S chown "$(id -u):$(id -g)" "$SAVE/jetson_clocks" 2>/dev/null
    fi
    for f in /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor; do put performance "$f"; done
    S jetson_clocks
    S sysctl -q -w net.core.rmem_max=134217728 net.core.rmem_default=134217728
    put never /sys/kernel/mm/transparent_hugepage/enabled
    # RT throttling stays ON with a 5 % escape valve (aeromaze: a runaway FIFO thread must not starve
    # ksoftirqd/kworker). With it on, a cgroup without RT budget gets EPERM on every chrt
    # ("0/14 threads"): give the budgets above, the user chain first (it may have to come down).
    S sysctl -q -w kernel.sched_rt_runtime_us=950000
    set_chain $USER_BUDGET $USER_CHAIN
    [ -d "$CG_ROOT/system.slice/roslaunch_autostart.service" ] && set_chain $SVC_BUDGET $SVC_CHAIN
    [ -n "$IRQ" ] && put 0 /proc/irq/$IRQ/smp_affinity_list 2>/dev/null
    echo "[perf] on: performance governor, jetson_clocks, UDP buffers 128 MB, THP never, RT budgets, eth0 IRQ on core 0"
    ;;
off)
    [ -f "$SAVE/governor" ] || { echo "[perf] nothing saved: perf.sh on was not run"; exit 0; }
    if [ -s "$SAVE/jetson_clocks" ]; then S jetson_clocks --restore "$SAVE/jetson_clocks" > /dev/null 2>&1; fi
    for f in /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor; do put "$(cat "$SAVE/governor")" "$f"; done
    S sysctl -q -w net.core.rmem_max="$(cat "$SAVE/rmem_max")" net.core.rmem_default="$(cat "$SAVE/rmem_default")"
    S sysctl -q -w kernel.sched_rt_runtime_us="$(cat "$SAVE/rt_runtime")"
    # cgroup budgets back: the service's first (deepest first: they go down), then the user chain
    tac "$SAVE/cg_svc" 2>/dev/null | while read -r d v; do put "$v" "$(cgf "$d")"; done
    while read -r d v; do put "$v" "$(cgf "$d")"; done < "$SAVE/cg_user"
    put "$(cat "$SAVE/thp")" /sys/kernel/mm/transparent_hugepage/enabled
    [ -n "$IRQ" ] && [ -f "$SAVE/irq" ] && put "$(cat "$SAVE/irq")" /proc/irq/$IRQ/smp_affinity_list 2>/dev/null
    rm -rf "$SAVE"
    echo "[perf] off: governor, clocks, UDP buffers, THP, RT limit and budgets, eth0 IRQ restored"
    ;;
*) echo "usage: perf.sh on | off"; exit 1 ;;
esac
