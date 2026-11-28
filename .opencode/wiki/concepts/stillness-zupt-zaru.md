---
title: Stillness, ZUPT and ZARU
tags: [concept, zupt, zaru, stillness]
sourceRefs: [workspace:src/sr-ekf.ts, workspace:src/config.ts]
lastReviewed: 2026-11-28
---

# Stillness, ZUPT and ZARU

Two distinct stillness notions — do not mix them:

- `motionStillness` — **velocity domain**, fused, answers "is the vehicle stopped?". Drives ZUPT, coast damping, GPS stationary weighting, the `stationary` diagnostic.
- `getStillness()` — **device domain**, IMU 3D-variance based (`exp(−(accel3DVar/T_a² + gyro3DEnergy/T_w²))`, `T_a=0.3`, `T_w=0.05`). Drives adaptive mag noise and rest-rotation `omegaScale`. Returns 0.5 before 5 samples.

## motionStillness

```
motionStillness = clamp(1 − max(speedEvidence, deviceMotion), 0, 1)
```

Fresh branch (GPS, not coasting): `speedEvidence = max(0, smoothedSpeed − GPS_REST_NOISE)/MOTION_V_CUT` with `GPS_REST_NOISE = 1.0`, `MOTION_V_CUT = 1.0`. `smoothedSpeed` is a 3 s EMA of `max(lastGpsSpeed, 0.3·|v|)` — GPS primary, 30 % of filter speed as RF-dropout fallback. ≤1 m/s → 0 (stopped); ≥2 m/s → 1 (moving).

Stale branch (coasting): `speedEvidence = max(|v|/9.0, 1 − exp(−(varAx+varAy)/0.3²))` — the forward-axis proxy reads a hand-held tunnel stop as still.

Device evidence (both branches): `max(varEvidence, rawAxEvidence, gyroEvidence)·8`. Variance gating prevents a constant accel bias from counting as motion.

## ZUPT

- Weight `= motionStillness · speedGate(|v|) · (gpsConfirmMoving() ? 0 : 1) · gpsStopFactor`, hysteresis ON 0.15 / OFF 0.05, `speedGate = clamp((8−|v|)/4,0,1)`, `gpsStopFactor = clamp(1 − smoothedSpeed/1.0, 0, 1)`.
- Injects `v=0` with `R = 0.01/weight`; **never clamps `v`** — the Kalman update pulls it naturally, so IMU acceleration can still build speed.
- Suppressed when `gpsConfirmMoving() = !coasting && smoothedSpeed > 1.0` — prevents learning a 1.2 m/s traffic-jam creep as an accel bias.
- `S[PSI][PSI]` floored at 0.05 rad after the update.

## ZARU

Standalone, called from `predict()`: injects `ω = 0` with `R = 0.01/zaruGate`, firing when `zaruGate = 1 − min(|ω|/0.2, 1) > 0.5` (i.e. `|ω| < 0.1 rad/s`). Gating on the bias-corrected rate (the quantity ψ integrates) rather than IMU variance is what lets it bootstrap from a wrong initial bias and kills the "large circle" rest drift.

## Velocity-noise inflation (`velR`)

- Speed ramp: `velR *= 1 + 2·max(0, 1 − |v|/10)`, skipped entirely during GPS-confirmed creep (`gpsConfirmMoving() && |v| < 2.5`).
- Stationary weight: `velR *= 1 + min(4, 9·stationaryWeight)`, `stationaryWeight = gpsConfirmMoving() ? 0 : motionStillness`.
- Extra ×4 when low-speed Doppler opposes the IMU heading direction (`|v| < 2.5`, dot < 0) — anti-multipath protection. Note this assumes the heading is trustworthy; see [[concepts/low-speed-heading-corruption]] for why the mag course veto now protects that assumption.

## Related

- [[concepts/gps-fusion-pipeline]] · [[concepts/coasting-and-gps-denied]] · [[concepts/adaptive-tuning]]
