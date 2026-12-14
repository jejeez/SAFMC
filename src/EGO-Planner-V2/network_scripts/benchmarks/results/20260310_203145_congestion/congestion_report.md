# Network Congestion Test Report

Generated: 2026-03-10 20:35:37

## Summary

**Overall Status (All Drones):** HEALTHY
**Overall Status (Reachable-Only):** HEALTHY
**Compared Drones (All):** Drone 1
**Compared Drones (Reachable-Only):** Drone 1

### Phase Summary (All Drones)

| Phase | Samples | Duration | Avg RTT | Loss % | Avg TQ | TX KB/s | RX KB/s |
|-------|---------|----------|---------|--------|--------|---------|---------|
| baseline | 130 | 64.6s | 2.0ms | 0.0% | N/A | 7.5 | 7.2 |
| transition | 76 | 37.5s | 3.1ms | 0.0% | N/A | 22.2 | 121.8 |
| loaded | 245 | 122.1s | 2.1ms | 0.0% | N/A | 20.5 | 146.3 |

### Phase Summary (Reachable-Only)

| Phase | Samples | Duration | Avg RTT | Loss % | Avg TQ | TX KB/s | RX KB/s | Excluded Drones |
|-------|---------|----------|---------|--------|--------|---------|---------|------------------|
| baseline | 130 | 64.6s | 2.0ms | 0.0% | N/A | 7.5 | 7.2 | None |
| transition | 76 | 37.5s | 3.1ms | 0.0% | N/A | 22.2 | 121.8 | None |
| loaded | 245 | 122.1s | 2.1ms | 0.0% | N/A | 20.5 | 146.3 | None |

## TQ Coverage

Non-null TQ samples per phase (`non-null / total`).

| Drone | Baseline | Transition | Loaded |
|-------|----------|------------|--------|
| Drone 1 | 0/130 | 0/76 | 0/245 |

## Degradation Analysis

Comparison of loaded vs baseline phase:

| Drone | RTT Change | RTT % Change | TQ Change | Status |
|-------|------------|--------------|-----------|--------|
| Drone 1 | +0.0ms | +1% | +0 | OK |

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

### Drone 1

| Phase | RTT Mean | RTT Max | Loss % | TQ Mean | TQ Min |
|-------|----------|---------|--------|---------|--------|
| baseline | 2.03ms | 15.60ms | 0.0% | N/A | N/A |
| transition | 3.14ms | 32.80ms | 0.0% | N/A | N/A |
| loaded | 2.05ms | 28.00ms | 0.0% | N/A | N/A |

## Thresholds Reference

| Metric | Good | Warn | Fail |
|--------|------|------|------|
| RTT (ms) | <5 | <20 | >100 |
| TQ | >200 | >150 | <100 |
