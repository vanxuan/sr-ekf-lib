---
title: State Vector and CTRA Model
tags: [concept, ekf, ctra, conventions]
sourceRefs: [workspace:src/config.ts, workspace:src/ctra.ts, workspace:src/sr-ekf.ts]
lastReviewed: 2026-11-28
---

# State Vector and CTRA Model

## State (N = 8)

```
[x, y, v, ψ, β, a_bias_x, g_bias_z, magDeclination]
```

| Idx | Symbol | Meaning | Unit |
|---|---|---|---|
| 0 | `x` | East | m |
| 1 | `y` | North | m |
| 2 | `v` | Forward speed | m/s |
| 3 | `ψ` | Heading (yaw) | rad |
| 4 | `β` | Sideslip (velocity direction = ψ+β) | rad |
| 5 | `a_bias_x` | Forward accel bias | m/s² |
| 6 | `g_bias_z` | Yaw-rate bias | rad/s |
| 7 | `magDeclination` | True north − magnetic north | rad |

`a_bias_y` was removed: unobservable from forward acceleration and it hurt `a_bias_x` observability. Do not re-add without redesigning the model.

## Sign conventions (easy to get wrong)

- `ψ` is **ENU yaw**: counter-clockwise from +x (east). `ψ=0` = east, `π/2` = north.
- `courseRad` (7th `updateGps` arg) and compass bearings are **CW-from-north**. Convert with `ψ = wrapAngle(π/2 − course)`; never compare a course directly against `ψ`.
- Doppler direction from a fix is already in ψ-space: `atan2(vy, vx)` — do **not** apply the π/2 conversion to it.
- Consumer display headings (`psiDeg` in app logs) follow `heading_deg = 90 − ψ_deg`; a fixed offset between an app "heading" and `ψ` is expected.
- `v ≥ 0` always; `ψ` is the direction of motion. Negative `v` is reparameterized as `(−v, ψ+π, β+π)` with the V Cholesky row sign-flipped.

## CTRA prediction

```
α  = ψ + β                    (velocity direction)
v̅  = v + ½·a·dt               (mid-step velocity)
ω̅  = ½(ω_prev + ω_curr)       (trapezoidal rate)

|ω| > ε:
  x' = x + (v̅/ω)(sin(α+ω·dt) − sin α)
  y' = y + (v̅/ω)(cos α − cos(α+ω·dt))
else:
  x' = x + v̅·cos α·dt ;  y' = y + v̅·sin α·dt

v'  = max(0, v + a_forward·dt)
ψ'  = ψ + ω̅·dt·omegaScale
β'  = β·exp(−dt/τβ)
a_bias_x' = a_bias_x·exp(−dt/50)   when rawAccelEnergy < 0.05
```

- `omegaScale = vehMoving > 0 ? max(vehMoving, stillness) : 1`, `vehMoving = min(|v|/0.5, 1)` — damps heading integration at crawl speed but keeps full integration at rest so real rotations are tracked.
- `τβ = base·(1 − 0.6·angAccelNorm)·(1 − 0.5·stepEnergy)`, `base = |v|<0.3 ? 0.1 : (|ω|>ε ? 1.5 : max(0.5, 1.5 − (|v|−1.5)/3.5))`.
- Jacobians use the same `v̅`/`ω̅`. In the small-ω branch they include `∂x/∂g_bias_z = −½·v̅·sin α·dt²` and the y-symmetric term so position innovation can correct gyro bias on straights.

## Invariants

- `v` never negative after `predict()`.
- `ψ` wrapped after every update.
- `S` stays lower-triangular with positive diagonal (`P = S·Sᵀ`); see [[concepts/square-root-qr-filter]].

## Related

- [[entities/srekf]] · [[concepts/gps-fusion-pipeline]] · [[concepts/stillness-zupt-zaru]]
