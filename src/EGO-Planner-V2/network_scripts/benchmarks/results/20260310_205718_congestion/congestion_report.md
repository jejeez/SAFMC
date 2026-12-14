# Network Congestion Test Report

Generated: 2026-03-10 21:01:10

## Summary

**Overall Status (All Drones):** HEALTHY
**Overall Status (Reachable-Only):** HEALTHY
**Compared Drones (All):** Drone 0, Drone 1, Drone 2
**Compared Drones (Reachable-Only):** Drone 0, Drone 1, Drone 2

### Phase Summary (All Drones)

| Phase | Samples | Duration | Avg RTT | Loss % | Avg TQ | TX KB/s | RX KB/s |
|-------|---------|----------|---------|--------|--------|---------|---------|
| baseline | 130 | 64.6s | 2.1ms | 0.0% | N/A | 13.6 | 14.0 |
| transition | 76 | 37.5s | 2.8ms | 0.0% | N/A | 43.8 | 286.2 |
| loaded | 245 | 122.1s | 2.4ms | 0.0% | N/A | 68.0 | 436.9 |

### Phase Summary (Reachable-Only)

| Phase | Samples | Duration | Avg RTT | Loss % | Avg TQ | TX KB/s | RX KB/s | Excluded Drones |
|-------|---------|----------|---------|--------|--------|---------|---------|------------------|
| baseline | 130 | 64.6s | 2.1ms | 0.0% | N/A | 13.6 | 14.0 | None |
| transition | 76 | 37.5s | 2.8ms | 0.0% | N/A | 43.8 | 286.2 | None |
| loaded | 245 | 122.1s | 2.4ms | 0.0% | N/A | 68.0 | 436.9 | None |

## TQ Coverage

Non-null TQ samples per phase (`non-null / total`).

| Drone | Baseline | Transition | Loaded |
|-------|----------|------------|--------|
| Drone 0 | 0/130 | 0/76 | 0/245 |
| Drone 1 | 0/130 | 0/76 | 0/245 |
| Drone 2 | 0/130 | 0/76 | 0/245 |

## Degradation Analysis

Comparison of loaded vs baseline phase:

| Drone | RTT Change | RTT % Change | TQ Change | Status |
|-------|------------|--------------|-----------|--------|
| Drone 0 | +0.0ms | +0% | +0 | OK |
| Drone 1 | +0.5ms | +24% | +0 | OK |
| Drone 2 | +0.5ms | +23% | +0 | OK |

## Visualizations

### Latency Over Time
![Latency Timeline](graphs/latency_timeline.png)

### TQ Over Time
![TQ Timeline](graphs/tq_timeline.png)

### Bandwidth Over Time
![Bandwidth Timeline](graphs/bandwidth_timeline.png)

### Baseline vs Loaded Comparison
![Comparison Boxplot](graphs/comparison_boxplot.png)

## Per-Drone Details

### Drone 0

| Phase | RTT Mean | RTT Max | Loss % | TQ Mean | TQ Min |
|-------|----------|---------|--------|---------|--------|
| baseline | 2.33ms | 29.40ms | 0.0% | N/A | N/A |
| transition | 2.94ms | 38.30ms | 0.0% | N/A | N/A |
| loaded | 2.33ms | 49.60ms | 0.0% | N/A | N/A |

### Drone 1

| Phase | RTT Mean | RTT Max | Loss % | TQ Mean | TQ Min |
|-------|----------|---------|--------|---------|--------|
| baseline | 2.00ms | 13.30ms | 0.0% | N/A | N/A |
| transition | 2.81ms | 32.00ms | 0.0% | N/A | N/A |
| loaded | 2.47ms | 42.20ms | 0.0% | N/A | N/A |

### Drone 2

| Phase | RTT Mean | RTT Max | Loss % | TQ Mean | TQ Min |
|-------|----------|---------|--------|---------|--------|
| baseline | 1.98ms | 12.00ms | 0.0% | N/A | N/A |
| transition | 2.52ms | 31.30ms | 0.0% | N/A | N/A |
| loaded | 2.44ms | 34.10ms | 0.0% | N/A | N/A |

## Thresholds Reference

| Metric | Good | Warn | Fail |
|--------|------|------|------|
| RTT (ms) | <5 | <20 | >100 |
| TQ | >200 | >150 | <100 |
