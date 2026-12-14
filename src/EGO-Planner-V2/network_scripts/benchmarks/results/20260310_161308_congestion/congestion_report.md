# Network Congestion Test Report

Generated: 2026-03-10 16:21:16

## Summary

**Overall Status (All Drones):** HEALTHY
**Overall Status (Reachable-Only):** HEALTHY
**Compared Drones (All):** Drone 0, Drone 1, Drone 2
**Compared Drones (Reachable-Only):** Drone 0, Drone 1, Drone 2

### Phase Summary (All Drones)

| Phase | Samples | Duration | Avg RTT | Loss % | Avg TQ | TX KB/s | RX KB/s |
|-------|---------|----------|---------|--------|--------|---------|---------|
| baseline | 183 | 118.6s | 422.0ms | 4.6% | N/A | 6.8 | 51.2 |
| transition | 192 | 120.4s | 416.4ms | 2.8% | N/A | 7.7 | 96.0 |
| loaded | 316 | 171.4s | 374.0ms | 0.0% | N/A | 6.1 | 150.2 |

### Phase Summary (Reachable-Only)

| Phase | Samples | Duration | Avg RTT | Loss % | Avg TQ | TX KB/s | RX KB/s | Excluded Drones |
|-------|---------|----------|---------|--------|--------|---------|---------|------------------|
| baseline | 183 | 118.6s | 422.0ms | 4.6% | N/A | 6.8 | 51.2 | None |
| transition | 192 | 120.4s | 416.4ms | 2.8% | N/A | 7.7 | 96.0 | None |
| loaded | 316 | 171.4s | 374.0ms | 0.0% | N/A | 6.1 | 150.2 | None |

## TQ Coverage

Non-null TQ samples per phase (`non-null / total`).

| Drone | Baseline | Transition | Loaded |
|-------|----------|------------|--------|
| Drone 0 | 0/183 | 0/192 | 0/316 |
| Drone 1 | 0/183 | 0/192 | 0/316 |
| Drone 2 | 0/183 | 0/192 | 0/316 |

## Degradation Analysis

Comparison of loaded vs baseline phase:

| Drone | RTT Change | RTT % Change | TQ Change | Status |
|-------|------------|--------------|-----------|--------|
| Drone 0 | +-45.6ms | -11% | +0 | OK |
| Drone 1 | +-34.0ms | -8% | +0 | OK |
| Drone 2 | +-64.2ms | -15% | +0 | OK |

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
| baseline | 407.89ms | 892.00ms | 2.2% | N/A | N/A |
| transition | 425.42ms | 905.00ms | 0.5% | N/A | N/A |
| loaded | 362.32ms | 792.00ms | 0.0% | N/A | N/A |

### Drone 1

| Phase | RTT Mean | RTT Max | Loss % | TQ Mean | TQ Min |
|-------|----------|---------|--------|---------|--------|
| baseline | 419.51ms | 958.00ms | 4.9% | N/A | N/A |
| transition | 404.56ms | 961.00ms | 5.7% | N/A | N/A |
| loaded | 385.47ms | 859.00ms | 0.0% | N/A | N/A |

### Drone 2

| Phase | RTT Mean | RTT Max | Loss % | TQ Mean | TQ Min |
|-------|----------|---------|--------|---------|--------|
| baseline | 438.46ms | 890.00ms | 6.6% | N/A | N/A |
| transition | 419.36ms | 990.00ms | 2.1% | N/A | N/A |
| loaded | 374.30ms | 712.00ms | 0.0% | N/A | N/A |

## Thresholds Reference

| Metric | Good | Warn | Fail |
|--------|------|------|------|
| RTT (ms) | <5 | <20 | >100 |
| TQ | >200 | >150 | <100 |
