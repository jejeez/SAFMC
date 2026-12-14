#!/usr/bin/env python3
"""
Test 09: Congestion Monitor
Continuous background monitor that samples network metrics at configurable rate.
Outputs JSONL (one JSON record per line) for streaming analysis.

Metrics per sample:
- timestamp (epoch)
- phase ("baseline" | "transition" | "loaded")
- per_drone: ping_rtt_ms, ping_loss, tq
- batman: tx_packets, rx_packets, neighbor_count
- bandwidth: tx_kbps, rx_kbps
"""

import argparse
import json
import os
import re
import signal
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Set, Tuple

# =============================================================================
# CONFIGURATION
# =============================================================================

# Drone registry (matches benchmark_config.sh)
DRONE_IPS = {
    "Drone 0": "192.168.200.1",
    "Drone 1": "192.168.200.2",
    "Drone 2": "192.168.200.3",
}

# Default parameters (matches benchmark_config.sh)
DEFAULT_SAMPLE_RATE = 2.0  # Hz
DEFAULT_PING_TIMEOUT = 1   # seconds
CACHE_STALENESS_SEC = 5    # seconds before cache is considered stale

# Thresholds
THRESHOLD_RTT_GOOD = 5
THRESHOLD_RTT_WARN = 20
THRESHOLD_RTT_FAIL = 100
THRESHOLD_TQ_GOOD = 200
THRESHOLD_TQ_WARN = 150
THRESHOLD_TQ_FAIL = 100

VALID_PHASES = {"baseline", "transition", "loaded"}
TQ_DIAG_INTERVAL_SAMPLES = 20


@dataclass
class DroneSample:
    """Per-drone metrics for a single sample."""
    drone_id: str
    ip: str
    ping_rtt_ms: Optional[float] = None
    ping_loss: int = 0  # 0 = success, 1 = lost
    tq: Optional[int] = None
    status: str = "unknown"


@dataclass
class BatmanStats:
    """Batman-adv statistics."""
    tx_packets: int = 0
    rx_packets: int = 0
    neighbor_count: int = 0


@dataclass
class BandwidthStats:
    """Network bandwidth from interface stats."""
    tx_bytes: int = 0
    rx_bytes: int = 0
    tx_kbps: float = 0.0
    rx_kbps: float = 0.0


@dataclass
class Sample:
    """Complete sample record."""
    timestamp: float
    phase: str
    drones: Dict[str, DroneSample] = field(default_factory=dict)
    batman: BatmanStats = field(default_factory=BatmanStats)
    bandwidth: BandwidthStats = field(default_factory=BandwidthStats)
    event: Optional[str] = None


# =============================================================================
# BATMAN-ADV CACHE
# =============================================================================

class BatmanCache:
    """Cached batman-adv data with staleness tracking."""

    def __init__(self, known_ips: Optional[List[str]] = None):
        self.originators: Dict[str, int] = {}  # MAC -> TQ
        self.ip_to_mac: Dict[str, str] = {}    # IP -> MAC
        self.known_ips = known_ips or list(DRONE_IPS.values())
        self.last_update = 0.0
        self.originator_update_ok = False
        self.ip_mapping_update_ok = False
        self.lock = threading.Lock()

    @staticmethod
    def _extract_macs(text: str) -> List[str]:
        return [
            m.lower() for m in re.findall(
                r'([0-9a-f]{2}(?::[0-9a-f]{2}){5})',
                text,
                re.IGNORECASE
            )
        ]

    @staticmethod
    def _extract_ips(text: str) -> List[str]:
        return re.findall(r'\b(?:\d{1,3}\.){3}\d{1,3}\b', text)

    def update(self) -> bool:
        """Update cache from batctl commands. Returns True if successful."""
        try:
            # Update originator table (TQ values)
            result = subprocess.run(
                ["sudo", "batctl", "o"],
                capture_output=True,
                text=True,
                timeout=2
            )

            if result.returncode == 0:
                originators = {}
                # Support both legacy and newer batctl output variants.
                for raw_line in result.stdout.split('\n'):
                    line = raw_line.strip()
                    if not line or line.startswith('[') or 'Originator' in line:
                        continue
                    # Some outputs prefix active routes with '*'
                    line = line.lstrip('*').strip()
                    tq_match = re.search(r'\((\d{1,3})\)', line)
                    macs = self._extract_macs(line)
                    if tq_match and macs:
                        tq = int(tq_match.group(1))
                        originators[macs[0]] = tq

                with self.lock:
                    self.originators = originators
                    self.originator_update_ok = True
                    self.last_update = time.time()
                return True

        except subprocess.TimeoutExpired:
            pass
        except Exception as e:
            print(f"[WARN] batctl o failed: {e}", file=sys.stderr)

        with self.lock:
            self.originator_update_ok = False
        return False

    def update_ip_mapping(self) -> bool:
        """Update IP to MAC mapping from ARP and translation table."""
        ip_to_mac: Dict[str, str] = {}
        tg_ok = False
        try:
            # Get translation table
            result = subprocess.run(
                ["sudo", "batctl", "tg"],
                capture_output=True,
                text=True,
                timeout=2
            )

            if result.returncode == 0:
                tg_ok = True
                for raw_line in result.stdout.split('\n'):
                    line = raw_line.strip()
                    if not line or line.startswith('['):
                        continue
                    ips = [ip for ip in self._extract_ips(line) if ip in self.known_ips]
                    macs = self._extract_macs(line)
                    if ips and macs:
                        # Use first MAC on line as the mapped address.
                        mapped_mac = macs[0]
                        for ip in ips:
                            ip_to_mac[ip] = mapped_mac

        except subprocess.TimeoutExpired:
            pass
        except Exception as e:
            print(f"[WARN] IP mapping failed: {e}", file=sys.stderr)

        # ARP fallback for missing known IPs.
        for ip in self.known_ips:
            if ip in ip_to_mac:
                continue
            try:
                arp_result = subprocess.run(
                    ["arp", "-n", ip],
                    capture_output=True,
                    text=True,
                    timeout=1
                )
                if arp_result.returncode == 0:
                    match = re.search(
                        r'([0-9a-f]{2}:[0-9a-f]{2}:[0-9a-f]{2}:[0-9a-f]{2}:[0-9a-f]{2}:[0-9a-f]{2})',
                        arp_result.stdout,
                        re.IGNORECASE
                    )
                    if match:
                        ip_to_mac[ip] = match.group(1).lower()
            except Exception:
                pass

        with self.lock:
            self.ip_to_mac = ip_to_mac
            self.ip_mapping_update_ok = bool(ip_to_mac) or tg_ok
        return self.ip_mapping_update_ok

    def get_tq_for_ip(self, ip: str) -> Optional[int]:
        """Get TQ value for a drone IP address."""
        with self.lock:
            # Check if cache is stale
            if time.time() - self.last_update > CACHE_STALENESS_SEC:
                return None

            mac = self.ip_to_mac.get(ip)
            if mac:
                return self.originators.get(mac)
        return None

    def is_stale(self) -> bool:
        """Check if cache is stale."""
        return time.time() - self.last_update > CACHE_STALENESS_SEC

    def diagnostics(self) -> Dict[str, object]:
        """Return cache diagnostics for observability."""
        with self.lock:
            return {
                "originator_count": len(self.originators),
                "ip_mapping_count": len(self.ip_to_mac),
                "cache_stale": self.is_stale(),
                "originator_update_ok": self.originator_update_ok,
                "ip_mapping_update_ok": self.ip_mapping_update_ok,
            }


# =============================================================================
# METRICS COLLECTION
# =============================================================================

def ping_drone(ip: str, timeout: int = 1) -> Tuple[Optional[float], int]:
    """
    Ping a drone and return (rtt_ms, loss).
    Returns (None, 1) on timeout/failure.
    """
    try:
        result = subprocess.run(
            ["ping", "-c", "1", "-W", str(timeout), ip],
            capture_output=True,
            text=True,
            timeout=timeout + 1
        )

        if result.returncode == 0:
            # Parse "time=X.XX ms" from output
            match = re.search(r'time[=<](\d+\.?\d*)\s*ms', result.stdout)
            if match:
                return float(match.group(1)), 0

        return None, 1

    except subprocess.TimeoutExpired:
        return None, 1
    except Exception:
        return None, 1


def ping_drones_parallel(
    drone_ips: Dict[str, str],
    timeout: int = 1
) -> Dict[str, Tuple[Optional[float], int]]:
    """Ping all drones in parallel and return results."""
    results = {}
    threads = []

    def ping_worker(name: str, ip: str):
        rtt, loss = ping_drone(ip, timeout)
        results[name] = (rtt, loss)

    for name, ip in drone_ips.items():
        t = threading.Thread(target=ping_worker, args=(name, ip))
        threads.append(t)
        t.start()

    for t in threads:
        t.join(timeout=timeout + 2)

    return results


def get_batman_stats() -> BatmanStats:
    """Get batman-adv statistics."""
    stats = BatmanStats()

    try:
        # Get statistics
        result = subprocess.run(
            ["sudo", "batctl", "s"],
            capture_output=True,
            text=True,
            timeout=2
        )

        if result.returncode == 0:
            for line in result.stdout.split('\n'):
                if ':' in line:
                    key, value = line.split(':', 1)
                    key = key.strip()
                    value = value.strip()
                    if key == 'tx':
                        stats.tx_packets = int(value)
                    elif key == 'rx':
                        stats.rx_packets = int(value)

        # Get neighbor count
        result = subprocess.run(
            ["sudo", "batctl", "n"],
            capture_output=True,
            text=True,
            timeout=2
        )

        if result.returncode == 0:
            # Count non-header lines with MACs
            lines = [l for l in result.stdout.split('\n')
                     if re.search(r'[0-9a-f]{2}:', l, re.IGNORECASE)]
            stats.neighbor_count = len(lines)

    except subprocess.TimeoutExpired:
        pass
    except Exception as e:
        print(f"[WARN] batctl s failed: {e}", file=sys.stderr)

    return stats


def get_interface_bytes(interface: str = "bat0") -> Tuple[int, int]:
    """Get TX/RX bytes from interface statistics."""
    tx_bytes = 0
    rx_bytes = 0

    try:
        tx_path = f"/sys/class/net/{interface}/statistics/tx_bytes"
        rx_path = f"/sys/class/net/{interface}/statistics/rx_bytes"

        if os.path.exists(tx_path):
            with open(tx_path, 'r') as f:
                tx_bytes = int(f.read().strip())

        if os.path.exists(rx_path):
            with open(rx_path, 'r') as f:
                rx_bytes = int(f.read().strip())

    except Exception:
        pass

    return tx_bytes, rx_bytes


def evaluate_status(rtt: Optional[float], tq: Optional[int]) -> str:
    """Evaluate drone status based on RTT and TQ."""
    if rtt is None:
        return "unreachable"

    # RTT-based status
    if rtt < THRESHOLD_RTT_GOOD:
        rtt_status = "healthy"
    elif rtt < THRESHOLD_RTT_WARN:
        rtt_status = "degraded"
    else:
        rtt_status = "critical"

    # TQ-based status (if available)
    if tq is not None:
        if tq >= THRESHOLD_TQ_GOOD:
            tq_status = "healthy"
        elif tq >= THRESHOLD_TQ_WARN:
            tq_status = "degraded"
        else:
            tq_status = "critical"

        # Return worse of the two
        status_order = ["critical", "degraded", "healthy"]
        return min([rtt_status, tq_status], key=lambda s: status_order.index(s))

    return rtt_status


# =============================================================================
# MONITOR CLASS
# =============================================================================

class CongestionMonitor:
    """Continuous network metrics monitor."""

    def __init__(
        self,
        output_file: str,
        sample_rate: float = DEFAULT_SAMPLE_RATE,
        ping_timeout: int = DEFAULT_PING_TIMEOUT,
        drone_ips: Optional[Dict[str, str]] = None,
        phase_file: Optional[str] = None
    ):
        self.output_file = output_file
        self.sample_interval = 1.0 / sample_rate
        self.ping_timeout = ping_timeout
        self.drone_ips = drone_ips or DRONE_IPS
        self.phase_file = phase_file

        self.running = False
        self.phase = "baseline"
        self.stop_signal: Optional[int] = None
        self.batman_cache = BatmanCache(known_ips=list(self.drone_ips.values()))
        self.phase_file_read_warned = False
        self.invalid_phase_warned = False
        self.tq_warning_sent: Set[str] = set()
        self.last_tq_diag_sample = 0

        # Bandwidth tracking
        self.prev_tx_bytes = 0
        self.prev_rx_bytes = 0
        self.prev_time = 0.0

        # Statistics
        self.sample_count = 0
        self.start_time = 0.0

    def set_phase(self, phase: str):
        """Change the current phase label."""
        if phase == self.phase:
            return
        self.phase = phase
        self.write_event(f"phase_change:{phase}")

    def write_event(self, event: str):
        """Write an event marker to the output file."""
        sample = Sample(
            timestamp=time.time(),
            phase=self.phase,
            event=event
        )
        self._write_sample(sample)

    def _write_sample(self, sample: Sample):
        """Write a sample to the output file as JSONL."""
        record = {
            "timestamp": sample.timestamp,
            "phase": sample.phase,
        }

        if sample.event:
            record["event"] = sample.event
        else:
            record["drones"] = {
                name: {
                    "ip": d.ip,
                    "ping_rtt_ms": d.ping_rtt_ms,
                    "ping_loss": d.ping_loss,
                    "tq": d.tq,
                    "status": d.status
                }
                for name, d in sample.drones.items()
            }
            record["batman"] = {
                "tx_packets": sample.batman.tx_packets,
                "rx_packets": sample.batman.rx_packets,
                "neighbor_count": sample.batman.neighbor_count
            }
            record["bandwidth"] = {
                "tx_kbps": round(sample.bandwidth.tx_kbps, 2),
                "rx_kbps": round(sample.bandwidth.rx_kbps, 2)
            }

        with open(self.output_file, 'a') as f:
            f.write(json.dumps(record) + '\n')

    def _collect_sample(self) -> Sample:
        """Collect all metrics for a single sample."""
        now = time.time()

        # Ping all drones in parallel
        ping_results = ping_drones_parallel(self.drone_ips, self.ping_timeout)

        # Update batman cache (in background thread to not block)
        cache_thread = threading.Thread(target=self._update_batman_cache)
        cache_thread.start()

        # Get batman stats
        batman_stats = get_batman_stats()

        # Get bandwidth
        tx_bytes, rx_bytes = get_interface_bytes("bat0")
        bandwidth = BandwidthStats(tx_bytes=tx_bytes, rx_bytes=rx_bytes)

        if self.prev_time > 0:
            elapsed = now - self.prev_time
            if elapsed > 0:
                bandwidth.tx_kbps = ((tx_bytes - self.prev_tx_bytes) * 8 / 1000) / elapsed
                bandwidth.rx_kbps = ((rx_bytes - self.prev_rx_bytes) * 8 / 1000) / elapsed

        self.prev_tx_bytes = tx_bytes
        self.prev_rx_bytes = rx_bytes
        self.prev_time = now

        # Build drone samples
        drones = {}
        for name, ip in self.drone_ips.items():
            rtt, loss = ping_results.get(name, (None, 1))
            tq = self.batman_cache.get_tq_for_ip(ip)
            status = evaluate_status(rtt, tq)

            drones[name] = DroneSample(
                drone_id=name,
                ip=ip,
                ping_rtt_ms=rtt,
                ping_loss=loss,
                tq=tq,
                status=status
            )

        # Wait for cache update
        cache_thread.join(timeout=1)

        return Sample(
            timestamp=now,
            phase=self.phase,
            drones=drones,
            batman=batman_stats,
            bandwidth=bandwidth
        )

    def _update_batman_cache(self):
        """Update batman cache in background."""
        self.batman_cache.update()
        self.batman_cache.update_ip_mapping()

    def _sync_phase_from_file(self):
        """Update phase from shared phase file if configured."""
        if not self.phase_file:
            return

        try:
            with open(self.phase_file, 'r') as f:
                phase = f.read().strip()
            self.phase_file_read_warned = False
        except FileNotFoundError:
            if not self.phase_file_read_warned:
                print(f"[WARN] Phase file not found: {self.phase_file}", file=sys.stderr)
                self.phase_file_read_warned = True
            return
        except Exception as e:
            if not self.phase_file_read_warned:
                print(f"[WARN] Could not read phase file {self.phase_file}: {e}", file=sys.stderr)
                self.phase_file_read_warned = True
            return

        if not phase:
            return

        if phase not in VALID_PHASES:
            if not self.invalid_phase_warned:
                print(f"[WARN] Ignoring invalid phase '{phase}' in {self.phase_file}", file=sys.stderr)
                self.invalid_phase_warned = True
            return

        self.invalid_phase_warned = False
        self.set_phase(phase)

    def _emit_tq_warning_once(self, category: str, details: str):
        """Emit one-time TQ warning as stderr + event marker."""
        if category in self.tq_warning_sent:
            return
        self.tq_warning_sent.add(category)
        print(f"[WARN] TQ diagnostics: {category} ({details})", file=sys.stderr)
        self.write_event(f"tq_warn:{category}:{details}")

    def _emit_tq_diagnostics(self, sample: Sample):
        """Emit periodic TQ coverage diagnostics for active drones."""
        active = 0
        with_tq = 0
        for drone_sample in sample.drones.values():
            if drone_sample.ping_rtt_ms is not None:
                active += 1
                if drone_sample.tq is not None:
                    with_tq += 1

        cache_diag = self.batman_cache.diagnostics()
        if not cache_diag["originator_update_ok"]:
            self._emit_tq_warning_once("originator_update_failed", "batctl_o_failed")
        if cache_diag["originator_count"] == 0:
            self._emit_tq_warning_once("originators_empty", "no_tq_rows")
        if not cache_diag["ip_mapping_update_ok"]:
            self._emit_tq_warning_once("ip_mapping_update_failed", "batctl_tg_arp_failed")
        if cache_diag["ip_mapping_count"] == 0:
            self._emit_tq_warning_once("ip_mapping_empty", "no_ip_to_mac")
        if active > 0 and with_tq == 0:
            self._emit_tq_warning_once("tq_unavailable_for_active_drones", "active_without_tq")

        if self.sample_count == 1 or (self.sample_count - self.last_tq_diag_sample) >= TQ_DIAG_INTERVAL_SAMPLES:
            event = (
                f"tq_diag:active={active},with_tq={with_tq},"
                f"originators={cache_diag['originator_count']},"
                f"ip_mapped={cache_diag['ip_mapping_count']},"
                f"cache_stale={str(cache_diag['cache_stale']).lower()}"
            )
            self.write_event(event)
            self.last_tq_diag_sample = self.sample_count

    def run(self, duration: Optional[float] = None):
        """Run the monitor. If duration is None, runs until stopped."""
        self.running = True
        self.start_time = time.time()
        self.sample_count = 0
        self.stop_signal = None

        # Set up signal handlers for graceful shutdown
        def signal_handler(signum, frame):
            self.stop_signal = signum
            self.running = False

        signal.signal(signal.SIGTERM, signal_handler)
        signal.signal(signal.SIGINT, signal_handler)

        # Initial cache population
        self._update_batman_cache()

        print(f"[INFO] Congestion monitor started (PID: {os.getpid()})")
        print(f"[INFO] Output: {self.output_file}")
        print(f"[INFO] Sample rate: {1.0/self.sample_interval:.1f}Hz")
        print(f"[INFO] Drones: {list(self.drone_ips.keys())}")
        if self.phase_file:
            print(f"[INFO] Phase file: {self.phase_file}")
        print()

        self._sync_phase_from_file()
        self.write_event("monitor_start")

        try:
            while self.running:
                loop_start = time.time()

                # Check duration limit
                if duration and (loop_start - self.start_time) >= duration:
                    break

                # Phase updates are externally driven by test orchestration script
                self._sync_phase_from_file()

                # Collect and write sample
                sample = self._collect_sample()
                self._write_sample(sample)
                self.sample_count += 1
                self._emit_tq_diagnostics(sample)

                # Progress every 10 samples
                if self.sample_count % 10 == 0:
                    elapsed = loop_start - self.start_time
                    print(f"\r  Samples: {self.sample_count} | "
                          f"Elapsed: {elapsed:.0f}s | "
                          f"Phase: {self.phase}", end='', flush=True)

                # Sleep for remaining interval
                elapsed = time.time() - loop_start
                sleep_time = self.sample_interval - elapsed
                if sleep_time > 0:
                    time.sleep(sleep_time)

        except KeyboardInterrupt:
            if self.stop_signal is None:
                self.stop_signal = signal.SIGINT
            self.running = False

        self.running = False
        if self.stop_signal is not None:
            print()
            print(f"[INFO] Received signal {self.stop_signal}, stopping...")
        self.write_event("monitor_stop")

        print()
        print(f"[INFO] Monitor stopped. Total samples: {self.sample_count}")

    def stop(self):
        """Stop the monitor."""
        self.running = False


# =============================================================================
# CLI
# =============================================================================

def main():
    parser = argparse.ArgumentParser(
        description="Continuous network congestion monitor (JSONL output)"
    )
    parser.add_argument(
        "-o", "--output",
        type=str,
        required=True,
        help="Output JSONL file path"
    )
    parser.add_argument(
        "--rate",
        type=float,
        default=DEFAULT_SAMPLE_RATE,
        help=f"Sample rate in Hz (default: {DEFAULT_SAMPLE_RATE})"
    )
    parser.add_argument(
        "--timeout",
        type=int,
        default=DEFAULT_PING_TIMEOUT,
        help=f"Ping timeout in seconds (default: {DEFAULT_PING_TIMEOUT})"
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=None,
        help="Run for specified duration in seconds (default: run until Ctrl+C)"
    )
    parser.add_argument(
        "--phase",
        type=str,
        default="baseline",
        help="Initial phase label (default: baseline)"
    )
    parser.add_argument(
        "--drones",
        type=str,
        default=None,
        help="Comma-separated list of drone IPs (default: use registry)"
    )
    parser.add_argument(
        "--include-drones",
        type=str,
        default=None,
        help="Comma-separated drone names to include (e.g. 'Drone 0,Drone 1')"
    )
    parser.add_argument(
        "--phase-file",
        type=str,
        default=None,
        help="Path to phase state file (baseline|transition|loaded)"
    )

    args = parser.parse_args()

    # Parse custom drone filters if provided
    drone_ips = None
    if args.include_drones and args.drones:
        parser.error("--include-drones cannot be combined with --drones")

    if args.include_drones:
        names = [name.strip() for name in args.include_drones.split(',') if name.strip()]
        if not names:
            parser.error("--include-drones requires at least one valid drone name")
        unknown = [name for name in names if name not in DRONE_IPS]
        if unknown:
            parser.error(f"Unknown drone names in --include-drones: {', '.join(unknown)}")
        selected = []
        for name in names:
            if name not in selected:
                selected.append(name)
        drone_ips = {name: DRONE_IPS[name] for name in selected}

    if args.drones:
        ips = args.drones.split(',')
        drone_ips = {f"Drone {i}": ip.strip() for i, ip in enumerate(ips)}

    # Create output directory if needed
    output_path = Path(args.output)
    output_path.parent.mkdir(parents=True, exist_ok=True)

    # Run monitor
    monitor = CongestionMonitor(
        output_file=args.output,
        sample_rate=args.rate,
        ping_timeout=args.timeout,
        drone_ips=drone_ips,
        phase_file=args.phase_file
    )
    monitor.phase = args.phase
    monitor.run(duration=args.duration)


if __name__ == "__main__":
    main()
