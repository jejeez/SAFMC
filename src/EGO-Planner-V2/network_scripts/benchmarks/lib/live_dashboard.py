#!/usr/bin/env python3
"""
Live Dashboard for Congestion Monitor
Real-time terminal dashboard using Python rich library.

Shows:
- Per-drone status (RTT, loss, TQ)
- Bandwidth metrics
- RTT sparkline graphs
- Phase status and elapsed time
"""

import argparse
import json
import os
import sys
import time
from collections import deque
from pathlib import Path
from typing import Dict, Optional

# Try to import rich (required for dashboard)
try:
    from rich.console import Console
    from rich.live import Live
    from rich.table import Table
    from rich.panel import Panel
    from rich.layout import Layout
    from rich.text import Text
    HAS_RICH = True
except ImportError:
    HAS_RICH = False
    print("[ERROR] rich library not installed.", file=sys.stderr)
    print("        Install with: pip3 install rich", file=sys.stderr)
    sys.exit(1)

# =============================================================================
# CONFIGURATION
# =============================================================================

# Thresholds
THRESHOLD_RTT_GOOD = 5
THRESHOLD_RTT_WARN = 20
THRESHOLD_RTT_FAIL = 100
THRESHOLD_TQ_GOOD = 200
THRESHOLD_TQ_WARN = 150

# Sparkline characters (unicode blocks)
SPARKLINE_CHARS = "▁▂▃▄▅▆▇█"

# History length for sparklines (last N samples)
SPARKLINE_LENGTH = 30

# Colors
COLOR_HEALTHY = "green"
COLOR_DEGRADED = "yellow"
COLOR_CRITICAL = "red"
COLOR_UNKNOWN = "dim"


def get_status_color(status: str) -> str:
    """Get color for status string."""
    status_lower = status.lower()
    if status_lower in ('healthy', 'ok', 'good'):
        return COLOR_HEALTHY
    elif status_lower in ('degraded', 'warn', 'warning'):
        return COLOR_DEGRADED
    elif status_lower in ('critical', 'fail', 'failed', 'unreachable'):
        return COLOR_CRITICAL
    return COLOR_UNKNOWN


def make_sparkline(values: list, min_val: float = 0, max_val: float = None) -> str:
    """Generate a sparkline string from values."""
    if not values:
        return ""

    # Filter None values
    valid_values = [v for v in values if v is not None]
    if not valid_values:
        return "─" * len(values)

    if max_val is None:
        max_val = max(valid_values) if valid_values else 1
    if max_val <= min_val:
        max_val = min_val + 1

    chars = []
    for v in values:
        if v is None:
            chars.append("·")
        else:
            # Normalize to 0-1 range
            norm = (v - min_val) / (max_val - min_val)
            norm = max(0, min(1, norm))
            # Map to character index
            idx = int(norm * (len(SPARKLINE_CHARS) - 1))
            chars.append(SPARKLINE_CHARS[idx])

    return "".join(chars)


class LiveDashboard:
    """Real-time terminal dashboard for congestion monitoring."""

    def __init__(self, input_file: str, follow: bool = True):
        self.input_file = input_file
        self.follow = follow
        self.console = Console()

        # State
        self.start_time = time.time()
        self.current_phase = "unknown"
        self.sample_count = 0

        # Per-drone history for sparklines
        self.drone_rtt_history: Dict[str, deque] = {}
        self.drone_tq_history: Dict[str, deque] = {}

        # Latest sample data
        self.latest_drones: Dict[str, dict] = {}
        self.latest_bandwidth: dict = {"tx_kbps": 0, "rx_kbps": 0}
        self.latest_batman: dict = {"neighbor_count": 0}

        # Baseline reference (for delta display)
        self.baseline_rtt: Dict[str, float] = {}
        self.baseline_bandwidth: dict = {"tx_kbps": 0, "rx_kbps": 0}

        # File position for following
        self.file_position = 0

    def _read_new_lines(self) -> list:
        """Read new lines from the input file."""
        lines = []
        try:
            if not os.path.exists(self.input_file):
                return lines

            with open(self.input_file, 'r') as f:
                f.seek(self.file_position)
                for line in f:
                    line = line.strip()
                    if line:
                        lines.append(line)
                self.file_position = f.tell()
        except Exception as e:
            pass

        return lines

    def _process_line(self, line: str):
        """Process a single JSONL line."""
        try:
            record = json.loads(line)
        except json.JSONDecodeError:
            return

        # Update phase
        if 'phase' in record:
            new_phase = record['phase']
            if new_phase != self.current_phase:
                # Save baseline when transitioning from baseline
                if self.current_phase == 'baseline':
                    for drone_name, drone_data in self.latest_drones.items():
                        if drone_data.get('ping_rtt_ms') is not None:
                            self.baseline_rtt[drone_name] = drone_data['ping_rtt_ms']
                    self.baseline_bandwidth = self.latest_bandwidth.copy()
                self.current_phase = new_phase

        # Handle events
        if 'event' in record:
            return

        # Update sample count
        self.sample_count += 1

        # Update drone data
        drones = record.get('drones', {})
        for drone_name, drone_data in drones.items():
            self.latest_drones[drone_name] = drone_data

            # Update history
            if drone_name not in self.drone_rtt_history:
                self.drone_rtt_history[drone_name] = deque(maxlen=SPARKLINE_LENGTH)
                self.drone_tq_history[drone_name] = deque(maxlen=SPARKLINE_LENGTH)

            self.drone_rtt_history[drone_name].append(drone_data.get('ping_rtt_ms'))
            self.drone_tq_history[drone_name].append(drone_data.get('tq'))

        # Update bandwidth
        self.latest_bandwidth = record.get('bandwidth', self.latest_bandwidth)

        # Update batman stats
        self.latest_batman = record.get('batman', self.latest_batman)

    def _build_display(self) -> Layout:
        """Build the dashboard layout."""
        layout = Layout()

        # Header
        elapsed = time.time() - self.start_time
        phase_color = {
            'baseline': 'green',
            'transition': 'yellow',
            'loaded': 'red'
        }.get(self.current_phase, 'white')

        header = Table.grid(expand=True)
        header.add_column(justify="left")
        header.add_column(justify="center")
        header.add_column(justify="right")
        header.add_row(
            f"[bold]MESH CONGESTION MONITOR[/bold]",
            f"Phase: [{phase_color}]{self.current_phase.upper()}[/{phase_color}]",
            f"[dim]{elapsed:.0f}s elapsed | Ctrl+C = quit[/dim]"
        )

        # Drone status table
        drone_table = Table(title="Drone Status", expand=True)
        drone_table.add_column("Drone", style="cyan")
        drone_table.add_column("RTT (ms)", justify="right")
        drone_table.add_column("Delta", justify="right")
        drone_table.add_column("Loss", justify="center")
        drone_table.add_column("TQ", justify="right")
        drone_table.add_column("Status", justify="center")

        for drone_name in sorted(self.latest_drones.keys()):
            drone_data = self.latest_drones[drone_name]
            rtt = drone_data.get('ping_rtt_ms')
            loss = drone_data.get('ping_loss', 0)
            tq = drone_data.get('tq')
            status = drone_data.get('status', 'unknown')

            # Format values
            rtt_str = f"{rtt:.1f}" if rtt is not None else "---"

            # Delta from baseline
            delta_str = ""
            if drone_name in self.baseline_rtt and rtt is not None:
                delta = rtt - self.baseline_rtt[drone_name]
                if delta > 0:
                    delta_str = f"[red]+{delta:.1f}[/red]"
                else:
                    delta_str = f"[green]{delta:.1f}[/green]"

            loss_str = "[red]LOST[/red]" if loss else "[green]OK[/green]"
            tq_str = str(tq) if tq is not None else "---"
            status_color = get_status_color(status)

            drone_table.add_row(
                drone_name,
                rtt_str,
                delta_str,
                loss_str,
                tq_str,
                f"[{status_color}]{status.upper()}[/{status_color}]"
            )

        # Bandwidth table
        bw_table = Table(title="Bandwidth", expand=True)
        bw_table.add_column("Direction")
        bw_table.add_column("Current KB/s", justify="right")
        bw_table.add_column("Delta from baseline", justify="right")

        tx_kbps = self.latest_bandwidth.get('tx_kbps', 0)
        rx_kbps = self.latest_bandwidth.get('rx_kbps', 0)
        base_tx = self.baseline_bandwidth.get('tx_kbps', 0)
        base_rx = self.baseline_bandwidth.get('rx_kbps', 0)

        tx_delta = tx_kbps - base_tx if base_tx > 0 else 0
        rx_delta = rx_kbps - base_rx if base_rx > 0 else 0

        tx_delta_str = f"+{tx_delta:.1f}" if tx_delta > 0 else f"{tx_delta:.1f}"
        rx_delta_str = f"+{rx_delta:.1f}" if rx_delta > 0 else f"{rx_delta:.1f}"

        bw_table.add_row("TX", f"{tx_kbps:.1f}", tx_delta_str)
        bw_table.add_row("RX", f"{rx_kbps:.1f}", rx_delta_str)

        # Sparklines
        sparkline_text = Text()
        sparkline_text.append("RTT SPARKLINE (last 30 samples, scale 0-50ms)\n\n", style="bold")

        # Find max RTT for scaling
        all_rtts = []
        for hist in self.drone_rtt_history.values():
            all_rtts.extend([v for v in hist if v is not None])
        max_rtt = max(all_rtts) if all_rtts else 50
        max_rtt = max(max_rtt, 50)  # Minimum scale of 50ms

        for drone_name in sorted(self.drone_rtt_history.keys()):
            history = list(self.drone_rtt_history[drone_name])
            sparkline = make_sparkline(history, min_val=0, max_val=max_rtt)
            sparkline_text.append(f"{drone_name}: ", style="cyan")
            sparkline_text.append(sparkline + "\n")

        # Stats line
        stats_text = Text()
        stats_text.append(f"Samples: {self.sample_count} | ")
        stats_text.append(f"Neighbors: {self.latest_batman.get('neighbor_count', 0)} | ")
        stats_text.append(f"File: {self.input_file}")

        # Combine into layout
        layout.split(
            Layout(Panel(header, style="bold"), size=3, name="header"),
            Layout(name="main"),
            Layout(Panel(stats_text, style="dim"), size=3, name="footer")
        )

        layout["main"].split_row(
            Layout(name="left"),
            Layout(name="right")
        )

        layout["left"].split(
            Layout(drone_table, name="drones"),
            Layout(bw_table, name="bandwidth", size=7)
        )

        layout["right"].update(
            Panel(sparkline_text, title="Latency History")
        )

        return layout

    def run(self):
        """Run the live dashboard."""
        try:
            with Live(self._build_display(), console=self.console, refresh_per_second=2) as live:
                while True:
                    # Read new data
                    new_lines = self._read_new_lines()
                    for line in new_lines:
                        self._process_line(line)

                    # Update display
                    live.update(self._build_display())

                    # Sleep a bit
                    time.sleep(0.5)

        except KeyboardInterrupt:
            pass

        self.console.print("\n[bold]Dashboard stopped.[/bold]")


# =============================================================================
# CLI
# =============================================================================

def main():
    parser = argparse.ArgumentParser(
        description="Live terminal dashboard for congestion monitoring"
    )
    parser.add_argument(
        "-i", "--input",
        type=str,
        required=True,
        help="Input JSONL file to monitor"
    )
    parser.add_argument(
        "--follow",
        action="store_true",
        default=True,
        help="Follow file for new data (default: True)"
    )

    args = parser.parse_args()

    dashboard = LiveDashboard(args.input, follow=args.follow)
    dashboard.run()


if __name__ == "__main__":
    main()
