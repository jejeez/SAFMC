#!/usr/bin/env python3
"""
Test 11: Congestion Report Generator
Generates visualizations and comparison report from JSONL congestion data.

Outputs:
- Terminal summary (ASCII table)
- PNG graphs (matplotlib): latency_timeline, tq_timeline, bandwidth_timeline, comparison_boxplot
- Markdown report with embedded graphs
"""

import argparse
import json
import os
import sys
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple

# Try to import matplotlib (optional for graphs)
try:
    import matplotlib.pyplot as plt
    import matplotlib.dates as mdates
    from matplotlib.patches import Patch
    HAS_MATPLOTLIB = True
except ImportError:
    HAS_MATPLOTLIB = False
    print("[WARN] matplotlib not installed. Graphs will be skipped.", file=sys.stderr)
    print("       Install with: pip3 install matplotlib", file=sys.stderr)

# =============================================================================
# CONFIGURATION
# =============================================================================

# Thresholds (match benchmark_config.sh)
THRESHOLD_RTT_GOOD = 5
THRESHOLD_RTT_WARN = 20
THRESHOLD_RTT_FAIL = 100
THRESHOLD_TQ_GOOD = 200
THRESHOLD_TQ_WARN = 150
THRESHOLD_TQ_FAIL = 100

# Colors for graphs
COLOR_BASELINE = '#2ecc71'      # Green
COLOR_TRANSITION = '#f39c12'    # Orange
COLOR_LOADED = '#e74c3c'        # Red
COLOR_GOOD = '#27ae60'
COLOR_WARN = '#f1c40f'
COLOR_FAIL = '#c0392b'
PHASE_ORDER = ['baseline', 'transition', 'loaded']


@dataclass
class PhaseStats:
    """Statistics for a single phase."""
    name: str
    samples: int = 0
    duration_sec: float = 0.0

    # RTT stats per drone
    rtt_mean: Dict[str, float] = field(default_factory=dict)
    rtt_min: Dict[str, float] = field(default_factory=dict)
    rtt_max: Dict[str, float] = field(default_factory=dict)
    rtt_loss_pct: Dict[str, float] = field(default_factory=dict)

    # TQ stats per drone
    tq_mean: Dict[str, float] = field(default_factory=dict)
    tq_min: Dict[str, int] = field(default_factory=dict)
    tq_max: Dict[str, int] = field(default_factory=dict)

    # Bandwidth
    tx_kbps_mean: float = 0.0
    rx_kbps_mean: float = 0.0


@dataclass
class ConsolidatedData:
    """All parsed data from JSONL file."""
    timestamps: List[float] = field(default_factory=list)
    phases: List[str] = field(default_factory=list)
    events: List[Tuple[float, str]] = field(default_factory=list)

    # Per-drone time series
    drone_rtt: Dict[str, List[Optional[float]]] = field(default_factory=lambda: defaultdict(list))
    drone_loss: Dict[str, List[int]] = field(default_factory=lambda: defaultdict(list))
    drone_tq: Dict[str, List[Optional[int]]] = field(default_factory=lambda: defaultdict(list))

    # Batman stats time series
    batman_tx: List[int] = field(default_factory=list)
    batman_rx: List[int] = field(default_factory=list)
    neighbor_count: List[int] = field(default_factory=list)

    # Bandwidth time series
    tx_kbps: List[float] = field(default_factory=list)
    rx_kbps: List[float] = field(default_factory=list)


# =============================================================================
# DATA PARSING
# =============================================================================

def parse_jsonl(filepath: str) -> ConsolidatedData:
    """Parse JSONL file into consolidated data structure."""
    data = ConsolidatedData()

    with open(filepath, 'r') as f:
        for line in f:
            line = line.strip()
            if not line:
                continue

            try:
                record = json.loads(line)
            except json.JSONDecodeError:
                continue

            timestamp = record.get('timestamp', 0)
            phase = record.get('phase', 'unknown')

            # Handle event markers
            if 'event' in record:
                data.events.append((timestamp, record['event']))
                continue

            # Regular sample
            data.timestamps.append(timestamp)
            data.phases.append(phase)

            # Drone data
            drones = record.get('drones', {})
            for drone_name, drone_data in drones.items():
                data.drone_rtt[drone_name].append(drone_data.get('ping_rtt_ms'))
                data.drone_loss[drone_name].append(drone_data.get('ping_loss', 0))
                data.drone_tq[drone_name].append(drone_data.get('tq'))

            # Batman stats
            batman = record.get('batman', {})
            data.batman_tx.append(batman.get('tx_packets', 0))
            data.batman_rx.append(batman.get('rx_packets', 0))
            data.neighbor_count.append(batman.get('neighbor_count', 0))

            # Bandwidth
            bw = record.get('bandwidth', {})
            data.tx_kbps.append(bw.get('tx_kbps', 0.0))
            data.rx_kbps.append(bw.get('rx_kbps', 0.0))

    return data


def calculate_phase_stats(data: ConsolidatedData) -> Dict[str, PhaseStats]:
    """Calculate statistics for each phase."""
    stats = {}

    # Group samples by phase
    phase_indices = defaultdict(list)
    for i, phase in enumerate(data.phases):
        phase_indices[phase].append(i)

    for phase_name, indices in phase_indices.items():
        ps = PhaseStats(name=phase_name)
        ps.samples = len(indices)

        if ps.samples < 2:
            stats[phase_name] = ps
            continue

        # Duration
        start_ts = data.timestamps[indices[0]]
        end_ts = data.timestamps[indices[-1]]
        ps.duration_sec = end_ts - start_ts

        # Per-drone stats
        for drone_name in data.drone_rtt.keys():
            rtts = [data.drone_rtt[drone_name][i] for i in indices
                    if i < len(data.drone_rtt[drone_name]) and data.drone_rtt[drone_name][i] is not None]
            losses = [data.drone_loss[drone_name][i] for i in indices
                      if i < len(data.drone_loss[drone_name])]
            tqs = [data.drone_tq[drone_name][i] for i in indices
                   if i < len(data.drone_tq[drone_name]) and data.drone_tq[drone_name][i] is not None]

            if rtts:
                ps.rtt_mean[drone_name] = sum(rtts) / len(rtts)
                ps.rtt_min[drone_name] = min(rtts)
                ps.rtt_max[drone_name] = max(rtts)

            if losses:
                ps.rtt_loss_pct[drone_name] = (sum(losses) / len(losses)) * 100

            if tqs:
                ps.tq_mean[drone_name] = sum(tqs) / len(tqs)
                ps.tq_min[drone_name] = min(tqs)
                ps.tq_max[drone_name] = max(tqs)

        # Bandwidth stats
        tx_vals = [data.tx_kbps[i] for i in indices if i < len(data.tx_kbps)]
        rx_vals = [data.rx_kbps[i] for i in indices if i < len(data.rx_kbps)]

        if tx_vals:
            ps.tx_kbps_mean = sum(tx_vals) / len(tx_vals)
        if rx_vals:
            ps.rx_kbps_mean = sum(rx_vals) / len(rx_vals)

        stats[phase_name] = ps

    return stats


def get_all_drones(data: ConsolidatedData) -> List[str]:
    """Return sorted list of drones present in parsed data."""
    return sorted(set(data.drone_rtt.keys()))


def get_phase_drones(ps: PhaseStats, all_drones: List[str], reachable_only: bool) -> List[str]:
    """Get drones used for phase-level aggregation."""
    if not reachable_only:
        return list(all_drones)
    return [drone for drone in all_drones if drone in ps.rtt_mean]


def summarize_phase(ps: PhaseStats, all_drones: List[str], reachable_only: bool) -> Dict[str, object]:
    """Build aggregate summary for one phase."""
    selected = get_phase_drones(ps, all_drones, reachable_only)
    excluded = [drone for drone in all_drones if drone not in selected]

    rtt_vals = [ps.rtt_mean[d] for d in selected if d in ps.rtt_mean]
    loss_vals = [ps.rtt_loss_pct[d] for d in selected if d in ps.rtt_loss_pct]
    tq_vals = [ps.tq_mean[d] for d in selected if d in ps.tq_mean]

    avg_rtt = (sum(rtt_vals) / len(rtt_vals)) if rtt_vals else None
    avg_loss = (sum(loss_vals) / len(loss_vals)) if loss_vals else None
    avg_tq = (sum(tq_vals) / len(tq_vals)) if tq_vals else None

    return {
        "samples": ps.samples,
        "duration_sec": ps.duration_sec,
        "avg_rtt": avg_rtt,
        "avg_loss": avg_loss,
        "avg_tq": avg_tq,
        "tx_kbps_mean": ps.tx_kbps_mean,
        "rx_kbps_mean": ps.rx_kbps_mean,
        "selected_drones": selected,
        "excluded_drones": excluded,
    }


def compute_overall_status(
    stats: Dict[str, PhaseStats],
    all_drones: List[str],
    reachable_only: bool
) -> Tuple[str, List[str]]:
    """Compute overall status from loaded vs baseline delta and compared drones."""
    if 'baseline' not in stats or 'loaded' not in stats:
        return "N/A", []

    baseline = stats['baseline']
    loaded = stats['loaded']
    drones = get_phase_drones(loaded, all_drones, reachable_only)

    compared = [
        drone for drone in drones
        if drone in baseline.rtt_mean and drone in loaded.rtt_mean
    ]
    if not compared:
        return "N/A", []

    status = "HEALTHY"
    for drone in compared:
        rtt_change = loaded.rtt_mean[drone] - baseline.rtt_mean[drone]
        tq_change = 0
        if drone in baseline.tq_mean and drone in loaded.tq_mean:
            tq_change = loaded.tq_mean[drone] - baseline.tq_mean[drone]

        if rtt_change > THRESHOLD_RTT_WARN or tq_change < -50:
            status = "DEGRADED"
        if rtt_change > THRESHOLD_RTT_FAIL or tq_change < -100:
            return "CRITICAL", compared

    return status, compared


def calculate_tq_coverage(data: ConsolidatedData) -> Dict[str, Dict[str, Tuple[int, int]]]:
    """Calculate non-null TQ coverage per drone and phase."""
    all_drones = get_all_drones(data)
    phase_indices = defaultdict(list)
    for i, phase in enumerate(data.phases):
        phase_indices[phase].append(i)

    coverage: Dict[str, Dict[str, Tuple[int, int]]] = defaultdict(dict)
    for phase, indices in phase_indices.items():
        for drone in all_drones:
            total = 0
            non_null = 0
            values = data.drone_tq.get(drone, [])
            for idx in indices:
                if idx >= len(values):
                    continue
                total += 1
                if values[idx] is not None:
                    non_null += 1
            coverage[phase][drone] = (non_null, total)

    return coverage


# =============================================================================
# TERMINAL OUTPUT
# =============================================================================

def print_terminal_summary(stats: Dict[str, PhaseStats], data: ConsolidatedData):
    """Print ASCII table summary to terminal."""
    print("\n" + "=" * 80)
    print("CONGESTION TEST SUMMARY")
    print("=" * 80)

    all_drones = get_all_drones(data)
    available_phases = [p for p in PHASE_ORDER if p in stats]
    if not available_phases:
        print("\nNo phase data available.")
        return

    status_all, compared_all = compute_overall_status(stats, all_drones, reachable_only=False)
    status_reach, compared_reach = compute_overall_status(stats, all_drones, reachable_only=True)
    print(f"\nOverall Status (All Drones): {status_all}")
    print(f"Overall Status (Reachable-Only): {status_reach}")
    if compared_reach:
        print(f"Compared drones (reachable-only): {', '.join(compared_reach)}")

    def print_phase_table(title: str, reachable_only: bool):
        print("\n" + "-" * 80)
        print(title)
        print("-" * 80)
        print(f"{'Phase':<12} | {'Samples':>8} | {'Duration':>10} | ", end='')
        print(f"{'Avg RTT (ms)':>14} | {'Loss %':>8} | {'Avg TQ':>8} | {'TX KB/s':>9} | {'RX KB/s':>9}")
        print("-" * 100)
        for phase in available_phases:
            row = summarize_phase(stats[phase], all_drones, reachable_only=reachable_only)
            avg_rtt = f"{row['avg_rtt']:.1f}" if row['avg_rtt'] is not None else "N/A"
            avg_loss = f"{row['avg_loss']:.1f}" if row['avg_loss'] is not None else "N/A"
            avg_tq = f"{row['avg_tq']:.0f}" if row['avg_tq'] is not None else "N/A"
            print(f"{phase:<12} | {row['samples']:>8} | {row['duration_sec']:>8.1f}s | "
                  f"{avg_rtt:>14} | {avg_loss:>8} | {avg_tq:>8} | "
                  f"{row['tx_kbps_mean']:>9.1f} | {row['rx_kbps_mean']:>9.1f}")
            if reachable_only and row['excluded_drones']:
                print(f"  excluded: {', '.join(row['excluded_drones'])}")

    print_phase_table("PHASE SUMMARY (ALL DRONES)", reachable_only=False)
    print_phase_table("PHASE SUMMARY (REACHABLE-ONLY)", reachable_only=True)

    # Per-drone breakdown
    print("\n" + "-" * 80)
    print("PER-DRONE BREAKDOWN")
    print("-" * 80)

    for drone in all_drones:
        print(f"\n{drone}:")
        print(f"  {'Phase':<12} | {'RTT Mean':>10} | {'RTT Max':>10} | {'Loss %':>8} | {'TQ Mean':>8} | {'TQ Min':>8}")
        print("  " + "-" * 70)

        for phase in available_phases:
            ps = stats[phase]
            rtt_mean = ps.rtt_mean.get(drone, None)
            rtt_max = ps.rtt_max.get(drone, None)
            loss = ps.rtt_loss_pct.get(drone, None)
            tq_mean = ps.tq_mean.get(drone, None)
            tq_min = ps.tq_min.get(drone, None)

            rtt_mean_str = f"{rtt_mean:.2f}" if rtt_mean is not None else "N/A"
            rtt_max_str = f"{rtt_max:.2f}" if rtt_max is not None else "N/A"
            loss_str = f"{loss:.1f}" if loss is not None else "N/A"
            tq_mean_str = f"{tq_mean:.0f}" if tq_mean is not None else "N/A"
            tq_min_str = f"{tq_min}" if tq_min is not None else "N/A"

            print(f"  {phase:<12} | {rtt_mean_str:>10} | {rtt_max_str:>10} | "
                  f"{loss_str:>8} | {tq_mean_str:>8} | {tq_min_str:>8}")

    # Degradation analysis
    if 'baseline' in stats and 'loaded' in stats:
        baseline = stats['baseline']
        loaded = stats['loaded']

        print("\n" + "-" * 80)
        print("DEGRADATION ANALYSIS (loaded vs baseline)")
        print("-" * 80)

        for drone in all_drones:
            if drone in baseline.rtt_mean and drone in loaded.rtt_mean:
                rtt_change = loaded.rtt_mean[drone] - baseline.rtt_mean[drone]
                rtt_pct = (rtt_change / baseline.rtt_mean[drone]) * 100 if baseline.rtt_mean[drone] > 0 else 0

                tq_change = 0
                if drone in baseline.tq_mean and drone in loaded.tq_mean:
                    tq_change = loaded.tq_mean[drone] - baseline.tq_mean[drone]

                status = "OK"
                if rtt_change > THRESHOLD_RTT_WARN or tq_change < -50:
                    status = "DEGRADED"
                if rtt_change > THRESHOLD_RTT_FAIL or tq_change < -100:
                    status = "CRITICAL"

                print(f"  {drone}: RTT +{rtt_change:.1f}ms ({rtt_pct:+.0f}%), TQ {tq_change:+.0f} -> [{status}]")

    # TQ coverage
    tq_coverage = calculate_tq_coverage(data)
    print("\n" + "-" * 80)
    print("TQ COVERAGE (non-null / total)")
    print("-" * 80)
    print(f"{'Drone':<12} | {'Baseline':>12} | {'Transition':>12} | {'Loaded':>12}")
    print("-" * 60)
    for drone in all_drones:
        cols = []
        for phase in PHASE_ORDER:
            non_null, total = tq_coverage.get(phase, {}).get(drone, (0, 0))
            cols.append(f"{non_null}/{total}")
        print(f"{drone:<12} | {cols[0]:>12} | {cols[1]:>12} | {cols[2]:>12}")

    print("\n" + "=" * 80)


# =============================================================================
# GRAPH GENERATION
# =============================================================================

def get_phase_color(phase: str) -> str:
    """Get color for a phase."""
    colors = {
        'baseline': COLOR_BASELINE,
        'transition': COLOR_TRANSITION,
        'loaded': COLOR_LOADED
    }
    return colors.get(phase, '#95a5a6')


def generate_latency_timeline(data: ConsolidatedData, output_dir: str) -> str:
    """Generate RTT latency timeline graph."""
    if not HAS_MATPLOTLIB or not data.timestamps:
        return ""

    filepath = os.path.join(output_dir, 'graphs', 'latency_timeline.png')

    fig, ax = plt.subplots(figsize=(12, 6))

    # Normalize timestamps to start at 0
    t0 = data.timestamps[0]
    times = [(t - t0) for t in data.timestamps]

    # Plot each drone's RTT
    colors = ['#3498db', '#e74c3c', '#2ecc71', '#9b59b6']
    for i, (drone_name, rtts) in enumerate(sorted(data.drone_rtt.items())):
        color = colors[i % len(colors)]
        # Filter None values for plotting
        valid_times = []
        valid_rtts = []
        for j, rtt in enumerate(rtts):
            if j < len(times) and rtt is not None:
                valid_times.append(times[j])
                valid_rtts.append(rtt)

        ax.plot(valid_times, valid_rtts, label=drone_name, color=color, linewidth=1, alpha=0.8)

    # Add phase background colors
    phase_regions = []
    current_phase = None
    region_start = 0

    for i, phase in enumerate(data.phases):
        if phase != current_phase:
            if current_phase is not None:
                phase_regions.append((region_start, times[i-1], current_phase))
            current_phase = phase
            region_start = times[i] if i < len(times) else 0

    if current_phase and len(times) > 0:
        phase_regions.append((region_start, times[-1], current_phase))

    for start, end, phase in phase_regions:
        ax.axvspan(start, end, alpha=0.1, color=get_phase_color(phase))

    # Add threshold lines
    ax.axhline(y=THRESHOLD_RTT_GOOD, color=COLOR_GOOD, linestyle='--', alpha=0.5, label=f'Good (<{THRESHOLD_RTT_GOOD}ms)')
    ax.axhline(y=THRESHOLD_RTT_WARN, color=COLOR_WARN, linestyle='--', alpha=0.5, label=f'Warn (<{THRESHOLD_RTT_WARN}ms)')
    ax.axhline(y=THRESHOLD_RTT_FAIL, color=COLOR_FAIL, linestyle='--', alpha=0.5, label=f'Fail (<{THRESHOLD_RTT_FAIL}ms)')

    # Event markers
    for ts, event in data.events:
        if 'phase_change' in event or 'planner' in event:
            ax.axvline(x=(ts - t0), color='black', linestyle=':', alpha=0.5)

    ax.set_xlabel('Time (seconds)')
    ax.set_ylabel('RTT (ms)')
    ax.set_title('Network Latency Over Time')
    ax.legend(loc='upper right', fontsize=8)
    ax.grid(True, alpha=0.3)
    ax.set_ylim(bottom=0)

    plt.tight_layout()
    plt.savefig(filepath, dpi=150)
    plt.close()

    return filepath


def generate_tq_timeline(data: ConsolidatedData, output_dir: str) -> str:
    """Generate TQ timeline graph."""
    if not HAS_MATPLOTLIB or not data.timestamps:
        return ""

    filepath = os.path.join(output_dir, 'graphs', 'tq_timeline.png')

    fig, ax = plt.subplots(figsize=(12, 6))

    t0 = data.timestamps[0]
    times = [(t - t0) for t in data.timestamps]

    colors = ['#3498db', '#e74c3c', '#2ecc71', '#9b59b6']
    for i, (drone_name, tqs) in enumerate(sorted(data.drone_tq.items())):
        color = colors[i % len(colors)]
        valid_times = []
        valid_tqs = []
        for j, tq in enumerate(tqs):
            if j < len(times) and tq is not None:
                valid_times.append(times[j])
                valid_tqs.append(tq)

        if valid_tqs:
            ax.plot(valid_times, valid_tqs, label=drone_name, color=color, linewidth=1, alpha=0.8)

    # Phase backgrounds
    phase_regions = []
    current_phase = None
    region_start = 0
    for i, phase in enumerate(data.phases):
        if phase != current_phase:
            if current_phase is not None:
                phase_regions.append((region_start, times[i-1], current_phase))
            current_phase = phase
            region_start = times[i] if i < len(times) else 0
    if current_phase and len(times) > 0:
        phase_regions.append((region_start, times[-1], current_phase))

    for start, end, phase in phase_regions:
        ax.axvspan(start, end, alpha=0.1, color=get_phase_color(phase))

    # Threshold lines
    ax.axhline(y=THRESHOLD_TQ_GOOD, color=COLOR_GOOD, linestyle='--', alpha=0.5, label=f'Good (>{THRESHOLD_TQ_GOOD})')
    ax.axhline(y=THRESHOLD_TQ_WARN, color=COLOR_WARN, linestyle='--', alpha=0.5, label=f'Warn (>{THRESHOLD_TQ_WARN})')
    ax.axhline(y=THRESHOLD_TQ_FAIL, color=COLOR_FAIL, linestyle='--', alpha=0.5, label=f'Fail (>{THRESHOLD_TQ_FAIL})')

    ax.set_xlabel('Time (seconds)')
    ax.set_ylabel('TQ (0-255)')
    ax.set_title('Batman-adv TQ (Transmission Quality) Over Time')
    ax.legend(loc='lower right', fontsize=8)
    ax.grid(True, alpha=0.3)
    ax.set_ylim(0, 260)

    plt.tight_layout()
    plt.savefig(filepath, dpi=150)
    plt.close()

    return filepath


def generate_bandwidth_timeline(data: ConsolidatedData, output_dir: str) -> str:
    """Generate bandwidth timeline graph."""
    if not HAS_MATPLOTLIB or not data.timestamps:
        return ""

    filepath = os.path.join(output_dir, 'graphs', 'bandwidth_timeline.png')

    fig, ax = plt.subplots(figsize=(12, 6))

    t0 = data.timestamps[0]
    times = [(t - t0) for t in data.timestamps]

    ax.plot(times, data.tx_kbps, label='TX', color='#3498db', linewidth=1, alpha=0.8)
    ax.plot(times, data.rx_kbps, label='RX', color='#e74c3c', linewidth=1, alpha=0.8)

    # Phase backgrounds
    phase_regions = []
    current_phase = None
    region_start = 0
    for i, phase in enumerate(data.phases):
        if phase != current_phase:
            if current_phase is not None:
                phase_regions.append((region_start, times[i-1], current_phase))
            current_phase = phase
            region_start = times[i] if i < len(times) else 0
    if current_phase and len(times) > 0:
        phase_regions.append((region_start, times[-1], current_phase))

    for start, end, phase in phase_regions:
        ax.axvspan(start, end, alpha=0.1, color=get_phase_color(phase))

    ax.set_xlabel('Time (seconds)')
    ax.set_ylabel('Bandwidth (kbps)')
    ax.set_title('Network Bandwidth Over Time')
    ax.legend(loc='upper right', fontsize=8)
    ax.grid(True, alpha=0.3)
    ax.set_ylim(bottom=0)

    plt.tight_layout()
    plt.savefig(filepath, dpi=150)
    plt.close()

    return filepath


def generate_comparison_boxplot(stats: Dict[str, PhaseStats], data: ConsolidatedData, output_dir: str) -> str:
    """Generate side-by-side boxplot comparing baseline vs loaded."""
    if not HAS_MATPLOTLIB:
        return ""

    filepath = os.path.join(output_dir, 'graphs', 'comparison_boxplot.png')

    fig, axes = plt.subplots(1, 2, figsize=(12, 5))

    phases = ['baseline', 'loaded']
    available_phases = [p for p in phases if p in stats]

    if len(available_phases) < 2:
        return ""

    all_drones = sorted(set(data.drone_rtt.keys()))

    # RTT comparison
    ax1 = axes[0]
    positions = []
    labels = []
    box_data = []

    for i, drone in enumerate(all_drones):
        for j, phase in enumerate(available_phases):
            # Get RTT values for this drone/phase
            rtts = []
            for k, (p, rtt) in enumerate(zip(data.phases, data.drone_rtt.get(drone, []))):
                if p == phase and rtt is not None:
                    rtts.append(rtt)

            if rtts:
                box_data.append(rtts)
                positions.append(i * 3 + j)
                labels.append(f"{drone}\n{phase}")

    if box_data:
        bp = ax1.boxplot(box_data, positions=positions, widths=0.6, patch_artist=True)
        for i, patch in enumerate(bp['boxes']):
            phase = labels[i].split('\n')[1]
            patch.set_facecolor(get_phase_color(phase))
            patch.set_alpha(0.7)

        ax1.set_xticks(positions)
        ax1.set_xticklabels(labels, fontsize=8)
        ax1.set_ylabel('RTT (ms)')
        ax1.set_title('RTT Distribution: Baseline vs Loaded')
        ax1.axhline(y=THRESHOLD_RTT_WARN, color=COLOR_WARN, linestyle='--', alpha=0.5)
        ax1.grid(True, alpha=0.3, axis='y')

    # TQ comparison
    ax2 = axes[1]
    positions = []
    labels = []
    box_data = []

    for i, drone in enumerate(all_drones):
        for j, phase in enumerate(available_phases):
            tqs = []
            for k, (p, tq) in enumerate(zip(data.phases, data.drone_tq.get(drone, []))):
                if p == phase and tq is not None:
                    tqs.append(tq)

            if tqs:
                box_data.append(tqs)
                positions.append(i * 3 + j)
                labels.append(f"{drone}\n{phase}")

    if box_data:
        bp = ax2.boxplot(box_data, positions=positions, widths=0.6, patch_artist=True)
        for i, patch in enumerate(bp['boxes']):
            phase = labels[i].split('\n')[1]
            patch.set_facecolor(get_phase_color(phase))
            patch.set_alpha(0.7)

        ax2.set_xticks(positions)
        ax2.set_xticklabels(labels, fontsize=8)
        ax2.set_ylabel('TQ (0-255)')
        ax2.set_title('TQ Distribution: Baseline vs Loaded')
        ax2.axhline(y=THRESHOLD_TQ_WARN, color=COLOR_WARN, linestyle='--', alpha=0.5)
        ax2.grid(True, alpha=0.3, axis='y')

    plt.tight_layout()
    plt.savefig(filepath, dpi=150)
    plt.close()

    return filepath


# =============================================================================
# MARKDOWN REPORT
# =============================================================================

def generate_markdown_report(
    stats: Dict[str, PhaseStats],
    data: ConsolidatedData,
    graphs: Dict[str, str],
    output_file: str
):
    """Generate markdown report with embedded graphs."""
    lines = []

    lines.append("# Network Congestion Test Report")
    lines.append("")
    lines.append(f"Generated: {__import__('datetime').datetime.now().strftime('%Y-%m-%d %H:%M:%S')}")
    lines.append("")

    # Summary
    lines.append("## Summary")
    lines.append("")

    available_phases = [p for p in PHASE_ORDER if p in stats]
    all_drones = get_all_drones(data)
    status_all, compared_all = compute_overall_status(stats, all_drones, reachable_only=False)
    status_reachable, compared_reachable = compute_overall_status(stats, all_drones, reachable_only=True)

    lines.append(f"**Overall Status (All Drones):** {status_all}")
    lines.append(f"**Overall Status (Reachable-Only):** {status_reachable}")
    if compared_all:
        lines.append(f"**Compared Drones (All):** {', '.join(compared_all)}")
    if compared_reachable:
        lines.append(f"**Compared Drones (Reachable-Only):** {', '.join(compared_reachable)}")
    lines.append("")

    lines.append("### Phase Summary (All Drones)")
    lines.append("")
    lines.append("| Phase | Samples | Duration | Avg RTT | Loss % | Avg TQ | TX KB/s | RX KB/s |")
    lines.append("|-------|---------|----------|---------|--------|--------|---------|---------|")
    for phase in available_phases:
        row = summarize_phase(stats[phase], all_drones, reachable_only=False)
        avg_rtt = f"{row['avg_rtt']:.1f}ms" if row['avg_rtt'] is not None else "N/A"
        avg_loss = f"{row['avg_loss']:.1f}%" if row['avg_loss'] is not None else "N/A"
        avg_tq = f"{row['avg_tq']:.0f}" if row['avg_tq'] is not None else "N/A"
        lines.append(f"| {phase} | {row['samples']} | {row['duration_sec']:.1f}s | "
                     f"{avg_rtt} | {avg_loss} | {avg_tq} | "
                     f"{row['tx_kbps_mean']:.1f} | {row['rx_kbps_mean']:.1f} |")
    lines.append("")

    lines.append("### Phase Summary (Reachable-Only)")
    lines.append("")
    lines.append("| Phase | Samples | Duration | Avg RTT | Loss % | Avg TQ | TX KB/s | RX KB/s | Excluded Drones |")
    lines.append("|-------|---------|----------|---------|--------|--------|---------|---------|------------------|")
    for phase in available_phases:
        row = summarize_phase(stats[phase], all_drones, reachable_only=True)
        avg_rtt = f"{row['avg_rtt']:.1f}ms" if row['avg_rtt'] is not None else "N/A"
        avg_loss = f"{row['avg_loss']:.1f}%" if row['avg_loss'] is not None else "N/A"
        avg_tq = f"{row['avg_tq']:.0f}" if row['avg_tq'] is not None else "N/A"
        excluded = ", ".join(row['excluded_drones']) if row['excluded_drones'] else "None"
        lines.append(f"| {phase} | {row['samples']} | {row['duration_sec']:.1f}s | "
                     f"{avg_rtt} | {avg_loss} | {avg_tq} | "
                     f"{row['tx_kbps_mean']:.1f} | {row['rx_kbps_mean']:.1f} | {excluded} |")
    lines.append("")

    # TQ coverage summary
    lines.append("## TQ Coverage")
    lines.append("")
    lines.append("Non-null TQ samples per phase (`non-null / total`).")
    lines.append("")
    lines.append("| Drone | Baseline | Transition | Loaded |")
    lines.append("|-------|----------|------------|--------|")
    tq_coverage = calculate_tq_coverage(data)
    for drone in all_drones:
        baseline_cov = tq_coverage.get('baseline', {}).get(drone, (0, 0))
        transition_cov = tq_coverage.get('transition', {}).get(drone, (0, 0))
        loaded_cov = tq_coverage.get('loaded', {}).get(drone, (0, 0))
        lines.append(f"| {drone} | {baseline_cov[0]}/{baseline_cov[1]} | "
                     f"{transition_cov[0]}/{transition_cov[1]} | {loaded_cov[0]}/{loaded_cov[1]} |")
    lines.append("")

    # Degradation analysis
    if 'baseline' in stats and 'loaded' in stats:
        lines.append("## Degradation Analysis")
        lines.append("")
        lines.append("Comparison of loaded vs baseline phase:")
        lines.append("")
        lines.append("| Drone | RTT Change | RTT % Change | TQ Change | Status |")
        lines.append("|-------|------------|--------------|-----------|--------|")

        baseline = stats['baseline']
        loaded = stats['loaded']

        if not compared_all:
            lines.append("| (none) | N/A | N/A | N/A | N/A |")
        for drone in compared_all:
            if drone in baseline.rtt_mean and drone in loaded.rtt_mean:
                rtt_change = loaded.rtt_mean[drone] - baseline.rtt_mean[drone]
                rtt_pct = (rtt_change / baseline.rtt_mean[drone]) * 100 if baseline.rtt_mean[drone] > 0 else 0

                tq_change = 0
                if drone in baseline.tq_mean and drone in loaded.tq_mean:
                    tq_change = loaded.tq_mean[drone] - baseline.tq_mean[drone]

                status = "OK"
                if rtt_change > THRESHOLD_RTT_WARN or tq_change < -50:
                    status = "DEGRADED"
                if rtt_change > THRESHOLD_RTT_FAIL or tq_change < -100:
                    status = "CRITICAL"

                lines.append(f"| {drone} | +{rtt_change:.1f}ms | {rtt_pct:+.0f}% | {tq_change:+.0f} | {status} |")

        lines.append("")

    # Graphs
    lines.append("## Visualizations")
    lines.append("")

    if graphs.get('latency_timeline'):
        lines.append("### Latency Over Time")
        lines.append(f"![Latency Timeline](graphs/latency_timeline.png)")
        lines.append("")

    if graphs.get('tq_timeline'):
        lines.append("### TQ Over Time")
        lines.append(f"![TQ Timeline](graphs/tq_timeline.png)")
        lines.append("")

    if graphs.get('bandwidth_timeline'):
        lines.append("### Bandwidth Over Time")
        lines.append(f"![Bandwidth Timeline](graphs/bandwidth_timeline.png)")
        lines.append("")

    if graphs.get('comparison_boxplot'):
        lines.append("### Baseline vs Loaded Comparison")
        lines.append(f"![Comparison Boxplot](graphs/comparison_boxplot.png)")
        lines.append("")

    # Per-drone details
    lines.append("## Per-Drone Details")
    lines.append("")

    for drone in all_drones:
        lines.append(f"### {drone}")
        lines.append("")
        lines.append("| Phase | RTT Mean | RTT Max | Loss % | TQ Mean | TQ Min |")
        lines.append("|-------|----------|---------|--------|---------|--------|")

        for phase in available_phases:
            ps = stats[phase]
            rtt_mean = f"{ps.rtt_mean.get(drone, 0):.2f}ms" if drone in ps.rtt_mean else "N/A"
            rtt_max = f"{ps.rtt_max.get(drone, 0):.2f}ms" if drone in ps.rtt_max else "N/A"
            loss = f"{ps.rtt_loss_pct.get(drone, 0):.1f}%" if drone in ps.rtt_loss_pct else "N/A"
            tq_mean = f"{ps.tq_mean.get(drone, 0):.0f}" if drone in ps.tq_mean else "N/A"
            tq_min = f"{ps.tq_min.get(drone, 0)}" if drone in ps.tq_min else "N/A"

            lines.append(f"| {phase} | {rtt_mean} | {rtt_max} | {loss} | {tq_mean} | {tq_min} |")

        lines.append("")

    # Thresholds reference
    lines.append("## Thresholds Reference")
    lines.append("")
    lines.append("| Metric | Good | Warn | Fail |")
    lines.append("|--------|------|------|------|")
    lines.append(f"| RTT (ms) | <{THRESHOLD_RTT_GOOD} | <{THRESHOLD_RTT_WARN} | >{THRESHOLD_RTT_FAIL} |")
    lines.append(f"| TQ | >{THRESHOLD_TQ_GOOD} | >{THRESHOLD_TQ_WARN} | <{THRESHOLD_TQ_FAIL} |")
    lines.append("")

    # Write report
    with open(output_file, 'w') as f:
        f.write('\n'.join(lines))


# =============================================================================
# MAIN
# =============================================================================

def main():
    parser = argparse.ArgumentParser(
        description="Generate congestion test report from JSONL data"
    )
    parser.add_argument(
        "-i", "--input",
        type=str,
        required=True,
        help="Input JSONL file from congestion monitor"
    )
    parser.add_argument(
        "-o", "--output-dir",
        type=str,
        required=True,
        help="Output directory for graphs and report"
    )
    parser.add_argument(
        "-r", "--report",
        type=str,
        default=None,
        help="Output markdown report file (default: <output-dir>/congestion_report.md)"
    )
    parser.add_argument(
        "--no-graphs",
        action="store_true",
        help="Skip graph generation"
    )
    parser.add_argument(
        "--quiet",
        action="store_true",
        help="Suppress terminal output"
    )

    args = parser.parse_args()

    # Validate input
    if not os.path.exists(args.input):
        print(f"[ERROR] Input file not found: {args.input}", file=sys.stderr)
        sys.exit(1)

    # Create output directory
    os.makedirs(args.output_dir, exist_ok=True)
    os.makedirs(os.path.join(args.output_dir, 'graphs'), exist_ok=True)

    # Default report path
    report_file = args.report or os.path.join(args.output_dir, 'congestion_report.md')

    # Parse data
    print(f"[INFO] Parsing data from: {args.input}")
    data = parse_jsonl(args.input)

    if not data.timestamps:
        print("[ERROR] No valid samples found in input file", file=sys.stderr)
        sys.exit(1)

    print(f"[INFO] Found {len(data.timestamps)} samples, {len(data.events)} events")

    # Calculate statistics
    stats = calculate_phase_stats(data)

    # Print terminal summary
    if not args.quiet:
        print_terminal_summary(stats, data)

    # Generate graphs
    graphs = {}
    if not args.no_graphs and HAS_MATPLOTLIB:
        print("\n[INFO] Generating graphs...")
        graphs['latency_timeline'] = generate_latency_timeline(data, args.output_dir)
        graphs['tq_timeline'] = generate_tq_timeline(data, args.output_dir)
        graphs['bandwidth_timeline'] = generate_bandwidth_timeline(data, args.output_dir)
        graphs['comparison_boxplot'] = generate_comparison_boxplot(stats, data, args.output_dir)

        for name, path in graphs.items():
            if path:
                print(f"  Generated: {path}")

    # Generate markdown report
    print(f"\n[INFO] Generating report: {report_file}")
    generate_markdown_report(stats, data, graphs, report_file)

    print(f"\n[OK] Report generation complete!")


if __name__ == "__main__":
    main()
