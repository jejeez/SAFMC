# Network Congestion Test Report

Generated: 2026-03-10 15:10:58

## Summary

**Overall Status (All Drones):** CRITICAL
**Overall Status (Reachable-Only):** CRITICAL
**Compared Drones (All):** Drone 0, Drone 1
**Compared Drones (Reachable-Only):** Drone 0, Drone 1

### Phase Summary (All Drones)

| Phase | Samples | Duration | Avg RTT | Loss % | Avg TQ | TX KB/s | RX KB/s |
|-------|---------|----------|---------|--------|--------|---------|---------|
| baseline | 61 | 61.9s | 5.7ms | 33.3% | N/A | 3.0 | 2.7 |
| transition | 36 | 36.1s | 351.9ms | 33.3% | N/A | 4.3 | 152.6 |
| loaded | 117 | 119.7s | 350.0ms | 33.3% | N/A | 1.9 | 192.8 |

### Phase Summary (Reachable-Only)

| Phase | Samples | Duration | Avg RTT | Loss % | Avg TQ | TX KB/s | RX KB/s | Excluded Drones |
|-------|---------|----------|---------|--------|--------|---------|---------|------------------|
| baseline | 61 | 61.9s | 5.7ms | 0.0% | N/A | 3.0 | 2.7 | Drone 2 |
| transition | 36 | 36.1s | 351.9ms | 0.0% | N/A | 4.3 | 152.6 | Drone 2 |
| loaded | 117 | 119.7s | 350.0ms | 0.0% | N/A | 1.9 | 192.8 | Drone 2 |

## TQ Coverage

Non-null TQ samples per phase (`non-null / total`).

| Drone | Baseline | Transition | Loaded |
|-------|----------|------------|--------|
| Drone 0 | 0/61 | 0/36 | 0/117 |
| Drone 1 | 0/61 | 0/36 | 0/117 |
| Drone 2 | 0/61 | 0/36 | 0/117 |

## Degradation Analysis

Comparison of loaded vs baseline phase:

| Drone | RTT Change | RTT % Change | TQ Change | Status |
|-------|------------|--------------|-----------|--------|
| Drone 0 | +336.7ms | +6934% | +0 | CRITICAL |
| Drone 1 | +351.8ms | +5325% | +0 | CRITICAL |

## Visualizations

## Per-Drone Details

### Drone 0

| Phase | RTT Mean | RTT Max | Loss % | TQ Mean | TQ Min |
|-------|----------|---------|--------|---------|--------|
| baseline | 4.86ms | 70.10ms | 0.0% | N/A | N/A |
| transition | 341.19ms | 764.00ms | 0.0% | N/A | N/A |
| loaded | 341.56ms | 948.00ms | 0.0% | N/A | N/A |

### Drone 1

| Phase | RTT Mean | RTT Max | Loss % | TQ Mean | TQ Min |
|-------|----------|---------|--------|---------|--------|
| baseline | 6.61ms | 48.60ms | 0.0% | N/A | N/A |
| transition | 362.65ms | 751.00ms | 0.0% | N/A | N/A |
| loaded | 358.38ms | 946.00ms | 0.0% | N/A | N/A |

### Drone 2

| Phase | RTT Mean | RTT Max | Loss % | TQ Mean | TQ Min |
|-------|----------|---------|--------|---------|--------|
| baseline | N/A | N/A | 100.0% | N/A | N/A |
| transition | N/A | N/A | 100.0% | N/A | N/A |
| loaded | N/A | N/A | 100.0% | N/A | N/A |

## Thresholds Reference

| Metric | Good | Warn | Fail |
|--------|------|------|------|
| RTT (ms) | <5 | <20 | >100 |
| TQ | >200 | >150 | <100 |
