---
title: Adaptive Tuning
tags: [concept, process-noise, robust, adaptation]
sourceRefs: [workspace:src/sr-ekf.ts, workspace:src/config.ts]
lastReviewed: 2026-11-28
---

# Adaptive Tuning

## IMU energy metrics

- `accelEnergy` — 0.9 EMA of `max(sqrt(varAx+varAy)/5, |a_forward|/5)`, clamped [0,5]. The magnitude term captures sustained braking where variance is zero.
- `gyroEnergy` — 0.9 EMA of `max(sqrt(varGz), 0.1·|ω|)/0.5`, clamped [0,5].
- `stepEnergy` — `min(stepFreq/3, 1)`.
- `smoothAngAccel` — EMA-sustained `|dω/dt|` (0.5 s), `angAccelBoost = min(smoothAngAccel/2, 1)`.

## Q scaling (multiplicative on diagonals)

| State | Factor |
|---|---|
| position | `1 + positionAccel·accelEnergy` |
| velocity | `1 + velocityAccel·accelEnergy + velocityStep·stepEnergy` |
| heading | `1 + headingGyro·gyroEnergy + headingStep·stepEnergy + 0.3·accelEnergy + 1.5·angAccelBoost + 0.3·|ω|` |
| sideslip | `1 + sideslipGyro·gyroEnergy + sideslipStep·stepEnergy + 2·angAccelBoost + 0.5·|ω|` |
| accel bias | none (random walk) |
| gyro bias | `1 + 0.3·gyroEnergy + 0.5·angAccelBoost` |

Defaults: `positionAccel 2.0, velocityAccel 1.0, velocityStep 2.5, headingGyro 0.5, headingStep 1.5, sideslipGyro 0.5, sideslipStep 1.8`.

Speed-scaled position/velocity Q: `speedScale = min(sqrt(max(|v|,0.05)/5), 2)` (1.0 at 5 m/s, cap 2.0). Heading/bias/sideslip are not speed-scaled.

## Robust M-estimation

Replaces the binary gate with a smooth weight: Cauchy `w = 1/(1+(χ²/threshold)²)` or Huber `w = threshold/max(χ², threshold)`, default threshold 9.488.

**Per-component velocity robustness**: GPS heading is inferred from Doppler, and urban multipath corrupts velocity while position stays usable. A velocity-only weight from the 2-DOF velocity χ² (threshold scaled by `0.63 = χ²₀.₉₅,₂/χ²₀.₉₅,₄`) is applied to `velR` alone: `velR /= sqrt(totalWeight·velRobustW)`. No-op on clean GPS; ~40 % lower heading jitter under ±1.8 m/s cross-velocity multipath with position untouched.

## Adaptive measurement noise

EMA of `innov²/S_innov` across GPS updates; when the ratio exceeds 1, inflate R by the adaptive scale (smoothing 0.1, maxScale 3).

## Related

- [[concepts/gps-fusion-pipeline]] · [[concepts/stillness-zupt-zaru]] · [[concepts/square-root-qr-filter]]
