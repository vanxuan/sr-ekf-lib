---
title: Coasting and GPS-Denied Navigation
tags: [concept, coasting, tunnel, barometer]
sourceRefs: [workspace:src/sr-ekf.ts]
lastReviewed: 2026-11-28
---

# Coasting and GPS-Denied Navigation

When GPS is lost (tunnel, garage, urban canyon), `coast()` sets the coasting flag and the filter runs on IMU plus pseudo-measurements.

## Aids that stay active

- **ZARU** keeps correcting gyro bias whenever `|ω| < 0.1`.
- **Nonholonomic constraint** (`β→0`) and **lateral-accel constraint** run inside `predict()` regardless of GPS.
- **Magnetometer** remains independent of GPS and carries ψ at low speed.

## Coasting-specific tuning

- Position/velocity Q scaled to 30 % (`COAST_Q_FACTOR = 0.3`) — bias-driven error is already in P via cross-covariance; heading/bias Q stay full because ZARU/mag still correct.
- Covariance caps: position σ 500 m, velocity σ 50 m/s.
- `lastGpsSpeed` decays toward 0 with a 2 s time constant so ZUPT can engage ~2 s after stopping in a garage (previously blocked ~25 s).
- **Velocity damping** after 3 s without GPS when `motionStillness > 0.5`: `v→0` with `R = max(0.05, 10/coastTimeS)`.
- **Velocity prior** while moving: pulls `v` toward the speed captured at GPS loss (`coastSpeed`), `R = 2 + 0.6·coastTimeS` (cap 20) — tight at onset, loose after ~30 s.
- **Barometric speed** (`updateBaro`, needs `setOrientation`): on grades (`|sin pitch| > 0.03`) injects `v = vz/sin(pitch)` with `R = max(0.5, 0.1·|vz|)`, χ² gate 11.3. Skipped on flat ground.

## Related

- [[concepts/gps-fusion-pipeline]] · [[concepts/stillness-zupt-zaru]]
