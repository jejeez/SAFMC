#!/usr/bin/env python3
"""
Test 08: Application-Level Test
Simulates swarm_bridge message format at realistic rates.
Measures delivery rate, latency, and sequence gaps.
"""

import socket
import struct
import time
import json
import argparse
import threading
import sys
from collections import defaultdict
from dataclasses import dataclass, asdict
from typing import Dict, List, Optional

# =============================================================================
# CONFIGURATION
# =============================================================================

# Default configuration (matches benchmark_config.sh)
DEFAULT_CONFIG = {
    "broadcast_ip": "192.168.200.255",
    "port": 8081,  # swarm_bridge port
    "odom_hz": 70,
    "traj_hz": 2,
    "duration": 30,
    "drone_ids": [0, 1, 2],  # Drone 0, Drone 1, Drone 2
}

# Message types (from bridge_node_udp.cpp)
MSG_ODOM = 100
MSG_TRAJ = 101

# Thresholds
THRESHOLD_DELIVERY_GOOD = 99
THRESHOLD_DELIVERY_WARN = 95
THRESHOLD_LATENCY_GOOD = 5  # ms
THRESHOLD_LATENCY_WARN = 20  # ms


@dataclass
class DroneResult:
    drone_id: int
    packets_sent: int = 0
    packets_received: int = 0
    delivery_pct: float = 0.0
    latency_min_ms: float = 0.0
    latency_avg_ms: float = 0.0
    latency_max_ms: float = 0.0
    sequence_gaps: int = 0
    out_of_order: int = 0
    status: str = "UNKNOWN"


# =============================================================================
# SENDER
# =============================================================================

class SwarmBridgeSender:
    """Simulates swarm_bridge message sending."""

    def __init__(self, broadcast_ip: str, port: int):
        self.broadcast_ip = broadcast_ip
        self.port = port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.sent_counts: Dict[int, int] = defaultdict(int)

    def send_odom(self, drone_id: int, seq: int):
        """Send fake odometry message."""
        timestamp = time.time()
        # Format: type(1B) + drone_id(4B) + seq(4B) + timestamp(8B)
        msg = struct.pack('!BIId', MSG_ODOM, drone_id, seq, timestamp)
        self.sock.sendto(msg, (self.broadcast_ip, self.port))
        self.sent_counts[drone_id] += 1

    def send_traj(self, drone_id: int, seq: int):
        """Send fake trajectory message."""
        timestamp = time.time()
        msg = struct.pack('!BIId', MSG_TRAJ, drone_id, seq, timestamp)
        self.sock.sendto(msg, (self.broadcast_ip, self.port))

    def close(self):
        self.sock.close()


# =============================================================================
# RECEIVER
# =============================================================================

class SwarmBridgeReceiver:
    """Receives and analyzes swarm_bridge messages."""

    def __init__(self, port: int):
        self.port = port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('', port))
        self.sock.settimeout(1.0)

        self.running = False
        self.received: Dict[int, List[dict]] = defaultdict(list)
        self.lock = threading.Lock()

    def start(self):
        """Start receiver thread."""
        self.running = True
        self.thread = threading.Thread(target=self._receive_loop, daemon=True)
        self.thread.start()

    def stop(self):
        """Stop receiver thread."""
        self.running = False
        self.thread.join(timeout=2.0)
        self.sock.close()

    def _receive_loop(self):
        """Main receive loop."""
        while self.running:
            try:
                data, addr = self.sock.recvfrom(1024)
                recv_time = time.time()

                if len(data) >= 17:  # Minimum message size
                    msg_type, drone_id, seq, send_time = struct.unpack('!BIId', data[:17])

                    if msg_type == MSG_ODOM:
                        latency = (recv_time - send_time) * 1000  # ms

                        with self.lock:
                            self.received[drone_id].append({
                                'seq': seq,
                                'send_time': send_time,
                                'recv_time': recv_time,
                                'latency_ms': latency
                            })

            except socket.timeout:
                continue
            except Exception as e:
                if self.running:
                    print(f"Receiver error: {e}", file=sys.stderr)

    def get_results(self, expected_per_drone: int) -> Dict[int, DroneResult]:
        """Analyze received packets and return results."""
        results = {}

        with self.lock:
            for drone_id, packets in self.received.items():
                result = DroneResult(drone_id=drone_id)
                result.packets_received = len(packets)
                result.packets_sent = expected_per_drone

                if packets:
                    # Calculate delivery
                    result.delivery_pct = (len(packets) / expected_per_drone) * 100

                    # Calculate latency stats
                    latencies = [p['latency_ms'] for p in packets if p['latency_ms'] > 0]
                    if latencies:
                        result.latency_min_ms = min(latencies)
                        result.latency_max_ms = max(latencies)
                        result.latency_avg_ms = sum(latencies) / len(latencies)

                    # Check for sequence gaps and out-of-order
                    sequences = [p['seq'] for p in packets]
                    prev_seq = 0
                    for seq in sequences:
                        if prev_seq > 0:
                            if seq != prev_seq + 1:
                                if seq < prev_seq:
                                    result.out_of_order += 1
                                else:
                                    result.sequence_gaps += seq - prev_seq - 1
                        prev_seq = seq

                    # Determine status
                    if result.delivery_pct >= THRESHOLD_DELIVERY_GOOD:
                        result.status = "HEALTHY"
                    elif result.delivery_pct >= THRESHOLD_DELIVERY_WARN:
                        result.status = "DEGRADED"
                    else:
                        result.status = "CRITICAL"

                results[drone_id] = result

        return results


# =============================================================================
# MAIN TEST
# =============================================================================

def run_application_test(config: dict, verbose: bool = False) -> dict:
    """Run the application-level test."""

    print("=" * 44)
    print("Test 08: Application-Level Test")
    print("=" * 44)
    print()

    broadcast_ip = config.get("broadcast_ip", DEFAULT_CONFIG["broadcast_ip"])
    port = config.get("port", DEFAULT_CONFIG["port"])
    odom_hz = config.get("odom_hz", DEFAULT_CONFIG["odom_hz"])
    duration = config.get("duration", DEFAULT_CONFIG["duration"])
    drone_ids = config.get("drone_ids", DEFAULT_CONFIG["drone_ids"])

    print(f"[INFO] Starting application-level test...")
    print(f"[INFO] Broadcast: {broadcast_ip}:{port}")
    print(f"[INFO] Rate: {odom_hz}Hz odometry for {duration}s")
    print(f"[INFO] Simulating {len(drone_ids)} drones")
    print()

    expected_per_drone = odom_hz * duration

    # Create sender and receiver
    sender = SwarmBridgeSender(broadcast_ip, port)
    receiver = SwarmBridgeReceiver(port)

    # Start receiver
    print("[INFO] Starting receiver...")
    receiver.start()
    time.sleep(0.5)

    # Send packets
    print(f"[INFO] Sending packets for {duration}s...")
    interval = 1.0 / odom_hz
    start_time = time.time()
    seq_counters = {drone_id: 0 for drone_id in drone_ids}

    while time.time() - start_time < duration:
        for drone_id in drone_ids:
            seq_counters[drone_id] += 1
            sender.send_odom(drone_id, seq_counters[drone_id])

        # Progress
        elapsed = time.time() - start_time
        if int(elapsed) % 5 == 0 and elapsed > 0:
            pct = (elapsed / duration) * 100
            print(f"  Progress: {elapsed:.0f}s / {duration}s ({pct:.0f}%)", end='\r')

        time.sleep(interval)

    print()
    print("[INFO] Transmission complete. Waiting for stragglers...")
    time.sleep(2)

    # Stop receiver
    receiver.stop()
    sender.close()

    # Get results
    print("[INFO] Analyzing results...")
    print()

    results = receiver.get_results(expected_per_drone)

    # Print results
    overall_status = "HEALTHY"
    total_sent = 0
    total_received = 0

    drone_names = {0: "Drone 0", 1: "Drone 1", 2: "Drone 2"}

    for drone_id in sorted(results.keys()):
        result = results[drone_id]
        drone_name = drone_names.get(drone_id, f"Drone_{drone_id}")

        total_sent += result.packets_sent
        total_received += result.packets_received

        # Status color (ANSI)
        if result.status == "HEALTHY":
            color = "\033[32m"  # Green
        elif result.status == "DEGRADED":
            color = "\033[33m"  # Yellow
            if overall_status == "HEALTHY":
                overall_status = "DEGRADED"
        else:
            color = "\033[31m"  # Red
            overall_status = "CRITICAL"
        reset = "\033[0m"

        print(f"{color}[{result.status}]{reset} {drone_name} (ID={drone_id}):")
        print(f"          Received: {result.packets_received} / {result.packets_sent} ({result.delivery_pct:.1f}%)")
        print(f"          Latency: avg={result.latency_avg_ms:.2f}ms, min={result.latency_min_ms:.2f}ms, max={result.latency_max_ms:.2f}ms")
        print(f"          Gaps: {result.sequence_gaps}, Out-of-order: {result.out_of_order}")
        print()

    # Overall
    overall_delivery = (total_received / total_sent * 100) if total_sent > 0 else 0

    if overall_status == "HEALTHY":
        color = "\033[32m"
    elif overall_status == "DEGRADED":
        color = "\033[33m"
    else:
        color = "\033[31m"
    reset = "\033[0m"

    print(f"Overall application test: {color}{overall_status}{reset}")
    print(f"Total: {total_received} / {total_sent} packets ({overall_delivery:.1f}%)")

    # Build output
    output = {
        "test": "application_test",
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "config": {
            "broadcast_ip": broadcast_ip,
            "port": port,
            "odom_hz": odom_hz,
            "duration_seconds": duration,
            "expected_per_drone": expected_per_drone,
            "thresholds": {
                "delivery_good_pct": THRESHOLD_DELIVERY_GOOD,
                "delivery_warn_pct": THRESHOLD_DELIVERY_WARN,
                "latency_good_ms": THRESHOLD_LATENCY_GOOD,
                "latency_warn_ms": THRESHOLD_LATENCY_WARN
            }
        },
        "overall_status": overall_status,
        "summary": {
            "total_sent": total_sent,
            "total_received": total_received,
            "overall_delivery_pct": round(overall_delivery, 2)
        },
        "results": {
            drone_names.get(drone_id, f"Drone_{drone_id}"): asdict(result)
            for drone_id, result in results.items()
        }
    }

    return output


# =============================================================================
# CLI
# =============================================================================

def main():
    parser = argparse.ArgumentParser(description="Application-level mesh network test")
    parser.add_argument("--json", type=str, help="Output JSON file")
    parser.add_argument("--verbose", action="store_true", help="Verbose output")
    parser.add_argument("--broadcast-ip", type=str, default=DEFAULT_CONFIG["broadcast_ip"],
                        help=f"Broadcast IP (default: {DEFAULT_CONFIG['broadcast_ip']})")
    parser.add_argument("--port", type=int, default=DEFAULT_CONFIG["port"],
                        help=f"UDP port (default: {DEFAULT_CONFIG['port']})")
    parser.add_argument("--odom-hz", type=int, default=DEFAULT_CONFIG["odom_hz"],
                        help=f"Odometry rate (default: {DEFAULT_CONFIG['odom_hz']})")
    parser.add_argument("--duration", type=int, default=DEFAULT_CONFIG["duration"],
                        help=f"Test duration in seconds (default: {DEFAULT_CONFIG['duration']})")

    args = parser.parse_args()

    config = {
        "broadcast_ip": args.broadcast_ip,
        "port": args.port,
        "odom_hz": args.odom_hz,
        "duration": args.duration,
        "drone_ids": DEFAULT_CONFIG["drone_ids"]
    }

    try:
        results = run_application_test(config, args.verbose)

        if args.json:
            with open(args.json, 'w') as f:
                json.dump(results, f, indent=2)
            print(f"\n[INFO] Results written to: {args.json}")

        # Exit code based on status
        if results["overall_status"] == "HEALTHY":
            sys.exit(0)
        elif results["overall_status"] == "DEGRADED":
            sys.exit(1)
        else:
            sys.exit(2)

    except KeyboardInterrupt:
        print("\n[INFO] Test interrupted")
        sys.exit(1)
    except Exception as e:
        print(f"[ERROR] {e}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
