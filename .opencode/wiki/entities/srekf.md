---
title: SrEkf
tags: [entity, api, class]
sourceRefs: [workspace:src/sr-ekf.ts, workspace:src/config.ts, workspace:README.md]
lastReviewed: 2026-11-28
---

# SrEkf

The single public class. Zero runtime dependencies; the package entry `src/sr-ekf.ts` re-exports the types from `config.ts` and compiles to `dist/`.

## Constructor and configuration

`new SrEkf(config?: EkfConfig)` — all fields optional, `DEFAULTS` in `src/config.ts`. Grouped knobs:

- `processNoise` — position/velocity/heading/sideslip/accelBias/gyroBias/magDeclination (σ per √s).
- `measurementNoise` — GPS position/velocity, mag heading (σ).
- `initialCovariance` — per-state σ².
- `gateThreshold`, `coastTimeoutMs`, `gpsTimeOffsetMs`, `useLateralAccel`.
- `robustWeight` (Cauchy/Huber), `adaptiveNoise` (smoothing, maxScale), `adaptiveScaling` gains.

Defaults are tuned for handheld/wearable use; the behaviour of each is described in the concept pages.

## Methods

| Method | Notes |
|---|---|
| `predict(ax, ay, gz, dt, t, az?, gx?, gy?)` | IMU control input; zero-allocation hot path. |
| `updateGps(x, y, vx, vy, t, accuracy?, courseRad?)` | Returns whether the fix was accepted; `courseRad` optional (CW-from-north) enables [[concepts/gps-fusion-pipeline|course re-anchor]]. |
| `updateMag(bearing, t)` | Compass heading (CW-from-north) → ψ; see [[concepts/magnetometer-heading-authority]]. |
| `updateBaro(altitude, t)` | Ramp speed constraint while coasting. |
| `setOrientation(az, pitch, roll)` | W3C Z-X-Y device→ENU; requires `az`. |
| `coast(timeoutMs, now)` | Sets the coasting flag from GPS age. |
| `isGpsInitialized()` | True after the first fix. |
| `getState()` / `getStateInto(out)` | `getState()` allocates a fresh 8×8 covariance; use `getStateInto` on render loops. |
| `getStillness()` | Device stillness (IMU 3D variance), 0–1. |
| `getImuStats()`, `getDebug()` | Scalar diagnostics (mag reject count, trust, alpha, gates). |
| `getDiagnostics()` | Allocation-free `EkfDiagnostics`. |
| `reset(x, y, v, psi)`, `resetBiases()`, `inflateCovariance()` | Manual state control. |

## Determinism

No `Date.now()` anywhere — every timestamp is an explicit argument. Simulations are bit-reproducible.

## Allocation contract

Scratch matrices are created once in the constructor. `predict()`, `applyZupt()`, `magUpdateSingle()`, and the QR helpers never allocate. The latency buffer is a flat `Float64Array` (state stride `N`, Cholesky stride `N(N+1)/2`). See [[concepts/square-root-qr-filter]].

## Related

- [[concepts/state-and-ctra-model]] — state layout and motion model.
- [[concepts/frame-alignment]] — device→ENU rotation and bias-reset rules.
- [[concepts/testing-and-validation]] — how to verify changes.
