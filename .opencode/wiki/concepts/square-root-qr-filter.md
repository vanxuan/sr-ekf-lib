---
title: Square-Root QR Filter
tags: [concept, ekf, numerics, qr]
sourceRefs: [workspace:src/sr-ekf.ts, workspace:src/math.ts]
lastReviewed: 2026-11-28
---

# Square-Root QR Filter

Covariance is stored as a lower-triangular Cholesky factor `S` with `P = S·Sᵀ` (never as `P`). Updates are QR transforms of pre-arrays, which keeps `S` well-conditioned and avoids explicit matrix inversion.

## Predict

`QR([F·S ; √Q]ᵀ)` yields the propagated factor `S⁻`. `Q` is built from the config process noise, scaled by [[concepts/adaptive-tuning|IMU energy]] and speed.

## Update (GPS and pseudo-measurements)

For an observation `H`, pre-array `[R_c, 0; H·S⁻, S⁻]`, then `S⁺ = R[m:, m:]ᵀ` from the QR result. The state step uses the standard gain `K = P⁻Hᵀ(HP⁻Hᵀ+R)⁻¹`, solved via Cholesky (`chol4x4`/`cholSolve4`) rather than a 4×4 inverse.

Scalar pseudo-measurements (ZUPT, ZARU, nonholonomic, lateral accel, coast priors, course re-anchor) use the same 9×9 pre-array layout (`MAG_PRE`), one per aid.

## Numerical guards — do not remove

- `ensurePosDiag` after every QR→S copy: negate columns with a negative diagonal. QR may return negative diagonals; column negation preserves `P = S·Sᵀ`.
- `safeguardState()` after prediction: NaN/Inf scan on state and `S`; invalid diagonals clamp to `1e-6`; sets `coasting` when the state is corrupted.
- `S[PSI][PSI]` floors: ≥ 0.05 rad after ZUPT so heading never locks during long stops; pre-loosened during course re-anchor (see [[concepts/gps-fusion-pipeline]]).

## Sizing and allocation

N=8, M=4. Predict QR is 16×8, GPS update 12×12, scalar updates 9×9 — all fixed size. `qrInPlace` is an in-place Householder transform. Every scratch buffer is allocated once in the constructor; `predict()`/`applyZupt()`/`magUpdateSingle()` must never allocate — this is a hard performance contract, not a style preference.

## Latency-compensation buffer

Flat `Float64Array` ring buffer, max 256 predict states: state, lower-triangular `S`, IMU inputs, `dt`, and orientation angles (so replay reconstructs the historical device→ENU rotation). On rewind the buffer truncates to the restored index but keeps prior history, enabling repeated rewind for successive delayed GPS fixes. See [[concepts/gps-fusion-pipeline]].

## Related

- [[concepts/state-and-ctra-model]] · [[concepts/testing-and-validation]]
