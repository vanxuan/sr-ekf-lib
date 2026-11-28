---
title: GPS Fusion Pipeline
tags: [concept, gps, gating, re-anchor, rewind]
sourceRefs: [workspace:src/sr-ekf.ts, workspace:src/heuristics.ts]
lastReviewed: 2026-11-28
---

# GPS Fusion Pipeline

`updateGps(x, y, vx, vy, t, accuracy?, courseRad?)` returns whether the fix was fused.

## Measurement model

```
z = [x_gps, y_gps, vx_gps, vy_gps]
h = [x, y, v·cos(ψ+β), v·sin(ψ+β)]
H = [[1,0,0,0,0,0,0,0],
     [0,1,0,0,0,0,0,0],
     [0,0,cos(ψ+β), −v·sin(ψ+β), −v·sin(ψ+β), 0,0,0],
     [0,0,sin(ψ+β),  v·cos(ψ+β),  v·cos(ψ+β), 0,0,0]]
```

Doppler direction is therefore an observation of `ψ+β`, not `ψ` alone.

## Gating

- Joint 4-DOF Mahalanobis gate: `chiSq < gateThreshold` (default 9.488).
- Augmented with a 2-DOF **position-only** χ²: a noisy velocity may not block a good position fix at low speed.
- When robust M-estimation is active and `totalWeight ≥ 0.1`, the reweighted χ² is accepted and the separate gate is bypassed.
- While coasting, any gate failure triggers `resetFromGps()` instead of rejection — the filter snaps to the first valid fix after a gap.

## Direction-aware outlier guard

Position innovation is split into along-track/cross-track relative to the velocity direction; each has a plausibility threshold and multiplicative `posR` inflation (never outright rejection):

- forward: `maxPlausibleSpeed = max(2|v|,1)+2`, threshold `×dtBase×2`, cap 5×, floor `max(posR·2, 1.0)`
- cross-track: same speed bound, threshold `×dtBase×0.5`, cap 10×, floor `max(posR·0.5, 0.5)`

If inflation exceeds 3× and the jump is physically plausible, the fix is applied via `resetFromGps()` when moving (`|v| > 0.5`) or the jump is large (`> 15 m`) — otherwise the inflated R starves the gain ("stuck car").

## Anisotropic covariance

Position noise is a heading-rotated 2×2 covariance: along-track σ `0.5·posR`, cross-track σ `1.33·posR`. Its Cholesky factor is written into the QR pre-array. Cross-track process noise is 0.3× forward.

## GPS course re-anchor

Optional `courseRad` (receiver smoothed course, CW-from-north) refines ψ during low-speed turns when Doppler flips ~180° yet position stays consistent. All must hold: `courseRad` finite; fix speed > `GPS_REANCHOR_MIN_V` (0.6 m/s); GPS confirms motion; `chiSqPos ≤ posGateThreshold`; `|wrap(coursePsi − (ψ+β))| > 0.5 rad`; not coasting.

Correction is capped at `GPS_REANCHOR_MAX_STEP` = 1.05 rad (~60°) per fix, `r = measurementNoise.velocity / spd`, and `S[PSI][PSI]` is loosened to `max(current, min(r, 0.35))`. Downstream H/innovation/χ² are recomputed after the anchor (`computeGpsPostFit`). Omitting `courseRad` is a no-op. Field-log result: mean heading error 3.32° → 2.64°, >90° errors 38 → 5.

## GPS initialization (first fix after reset)

- Position snaps directly to the fix (no Kalman step).
- Heading/velocity from GPS direction when `|v| > 0.1` m/s; the ψ snap requires ψ still unlearned **or** reliable direction (`velR/spd < 0.2`). At creep speed the Doppler direction is too noisy to override a compass-learned ψ.
- Covariance is tightened: position σ `min(current, max(accuracy/3, 1))`, velocity σ ≤ 0.5, heading σ ≤ 0.3 when velocity-initialized. Without this the default σ=10 m persists and the outlier guard rejects valid fixes.

## Latency rewind

If GPS timestamps lag IMU time, rewind state to the fix time, update, then replay predictions (with the buffered orientation angles). Safeguard: if the restored-vs-fix position gap exceeds 10 m, apply the fix directly; when coasting, re-derive ψ/β from the fix direction **only if speed > `GPS_RESET_PSI_MIN_V` (1.0 m/s)** — below that the direction is meaningless and the learned heading is preserved. See [[concepts/square-root-qr-filter]].

## resetFromGps rules

- Keeps learned biases and their covariances (aBiasX, gBiasZ, magDeclination); resets only x, y, v, ψ, β.
- Position σ capped at 5 m.
- Heading/sideslip preserved below 1.0 m/s (stopped fixes have `atan2(0,0)=0`).
- Auto-divergence: not coasting, previous gate failed (or `robustWeight < 0.05`), position error > 100 m → force coasting to trigger a full reset on the next fix. Post-update error > 1e8 m² → hard reset.

## Related

- [[concepts/magnetometer-heading-authority]] · [[concepts/coasting-and-gps-denied]] · [[concepts/low-speed-heading-corruption]]
