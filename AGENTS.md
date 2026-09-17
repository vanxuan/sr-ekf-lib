# Production-grade Square-Root Extended Kalman Filter (SR-EKF) v3

Modular TypeScript library (no runtime dependencies, entry `src/sr-ekf.ts`) for fusing IMU + GPS data using a 2D CTRA (Constant Turn Rate and Acceleration) motion model. Optimized for mobile — minimal allocations, fixed-size matrices, Float64Array-backed. Source is split across `src/config.ts` (types/constants/defaults), `src/math.ts`, `src/ctra.ts`, `src/diagnostics.ts`, `src/ring-buf.ts`, `src/heuristics.ts` (named thresholds and pure gate functions), and `src/sr-ekf.ts` (the `SrEkf` class).

## State Vector (8-state)

```
[x, y, v, ψ, β, a_bias_x, g_bias_z, magDeclination]
```

| Index | Symbol | Description | Unit |
|-------|--------|-------------|------|
| 0 | `x` | East position | m |
| 1 | `y` | North position | m |
| 2 | `v` | Forward speed | m/s |
| 3 | `ψ` | Heading (yaw) | rad |
| 4 | `β` | Sideslip angle (ψ+β = velocity direction) | rad |
| 5 | `a_bias_x` | Accelerometer x-bias (forward) | m/s² |
| 6 | `g_bias_z` | Gyroscope z-bias (yaw rate) | rad/s |
| 7 | `magDeclination` | Magnetic declination (true north − mag north) | rad |

Removed `a_bias_y` — unobservable from forward acceleration alone; removing improved observability of `a_bias_x`.

## Sensor Fusion Architecture

| Rate | Sensor | Mode |
|------|--------|------|
| High (50–400 Hz) | IMU (ax, ay, az, gx, gy, gz) | Predict — bias-corrected readings drive CTRA kinematics |
| Low (1–10 Hz) | GPS (x, y, vx, vy, accuracy) | Update — Mahalanobis-gated correction |
| Medium (10–100 Hz) | Magnetometer (bearing) | Update — heading observation + declination auto-calibration |
| On change | Device orientation (azimuth, pitch, roll) | Frame alignment — rotates IMU from device to ENU |
| On change | Barometer (altitude) | Coasting ramp speed — constrains v via vz = v × sin(pitch) on grade |

IMU readings are used as **control inputs** with on-line bias compensation:
- ω = gz − `g_bias_z` (turn rate)
- a_forward = ax − `a_bias_x` (forward acceleration)

## Core Algorithm

### Square-Root EKF (QR-based)

- **Covariance stored as lower-triangular Cholesky factor** `S` such that `P = S·Sᵀ`
- **Prediction**: QR decomposition of `[F·S ; √Q]ᵀ` gives the propagated square root `S⁻`
- **Update**: Pre-array QR `[R_c, 0; H·S⁻, S⁻]` → `Aᵀ = Q·R` → `S⁺ = R[m:m+n, m:m+n]ᵀ`
- **State update**: Standard EKF gain `K = P⁻·Hᵀ·(H·P⁻·Hᵀ + R)⁻¹` — computed via Cholesky solve (chol4x4 + cholSolve4) instead of explicit 4×4 Gaussian elimination inverse
- **Angle normalization**: Heading ψ wrapped to `(−π, π]` after every step
- **QR diagonal sign fix**: After every QR-to-S copy, columns with negative diagonal are negated (`ensurePosDiag`) — QR can produce negative diagonals in R, which becomes invalid Cholesky factors; column negation preserves `P = S·Sᵀ`
- **safeguardState()**: NaN/Inf detection on state and Cholesky factors after prediction; clamps invalid diagonals to 1e-6, sets coasting flag if corrupted

### CTRA Prediction Model

Velocity direction = ψ + β (heading + sideslip)

```
α = ψ + β  (velocity direction)
v̅ = v + ½·a·dt  (average velocity over the step — CTRA integral fix)

if |ω| > ε:
  x' = x + (v̅/ω)·( sin(α + ω·dt) − sin(α) )
  y' = y + (v̅/ω)·( −cos(α + ω·dt) + cos(α) )
else:
  x' = x + v̅·cos(α)·dt
  y' = y + v̅·sin(α)·dt

v'  = max(0, v + a_forward·dt)   (hard-clamped in predict)
ψ'  = ψ + ω̅·dt·omegaScale, where ω̅ = ½(ω_prev + ω_curr)
β'  = β · exp(−dt/τ)   (mean-reversion toward 0)
τ = base × (1 − 0.6 × angAccelNorm) × (1 − 0.5 × stepEnergy), where base = |v| < 0.3 ? 0.1 : (|ω| > ε ? 1.5 : max(0.5, 1.5 − (|v|−1.5) / 3.5)), angAccelNorm = min(smoothAngAccel / 3.0, 1)
a_bias_x' = a_bias_x · exp(−dt/50)   (mean-reversion when accelEnergy < 0.05)
g_bias_z' = g_bias_z   (random walk, corrected by ZARU during stationary)
magDeclination' = magDeclination   (random walk)
```

- **v̅ = v + ½·a·dt**: Uses the average velocity over the timestep (instead of start-of-step v) in the CTRA position deltas. For straight-line motion this makes the position integration exact for constant acceleration. Jacobian entries for position derivatives (`∂x/∂ψ`, `∂x/∂β`, `∂x/∂g_bias_z`, and y-sym) also use `v̅` and `ω̅` to match the forward model; `∂x/∂a_bias_x = -½·dt·∂x/∂v` and `∂y/∂a_bias_x = -½·dt·∂y/∂v` remain correct because `∂x/∂v = ∂x/∂v̅`.
 - **v ≥ 0 invariant with ψ = direction of motion**: `predict` hard-clamps `v' = max(0, v + a·dt)`, so IMU prediction can never drive v negative. The scalar-QR Kalman pseudo-measurements (lateral accel, nonholonomic, ZUPT, ZARU, coasting velocity prior/damping) never clamp v — they pull it naturally via the innovation. The GPS update maintains the invariant in two ways: (1) the 180° flip-recovery fires on anti-parallel GPS velocity whenever `v > 0.8` (no position-χ² gate needed), flipping ψ by π before v can go negative; and (2) a post-update backstop reparameterizes any residual `v < 0` into the equivalent `(−v, ψ+π, β+π)` branch (velocity vector unchanged), with the V row/column of the Cholesky factor sign-flipped. This eliminates the reported "U-turn → negative velocity / heading snaps to nose" symptom. All speed-dependent calculations consistently use `Math.abs(v)`: `speedScale`, `maxPlausibleSpeed`, β time constant `|v|<0.3`, lateral accel gate `|v|>0.2`, outlier guard, `speedRamp`, `stationaryWeight` hybrid speed, `vehMoving`, etc.
- **a_bias_x mean-reversion**: When the bias-INVARIANT raw-accel energy `rawAccelEnergy < 0.05` (near-zero dynamic acceleration on the RAW forward axis), the bias decays toward zero with a 50s time constant. The gate keys on `rawAccelEnergy` (EMA of `max(sqrt(varAx+varAy)/5, |ax|/5)` — bias-invariant) rather than `accelEnergy`: at cruise |ax|≈0 even with a badly wrong bias, so reversion stays ON and pulls the bias back. The old gate used the bias-corrected `|a_forward|`, which stayed large under a wrong bias → reversion locked OFF → a wrongly-learned bias (e.g. ZUPT engaged during the ambiguous creep window right after GPS init) was pinned in forever. Both the state (`x[A_BIAS_X] *= exp(−dt/50)`) AND the Jacobian `F[A_BIAS_X][A_BIAS_X] = exp(−dt/50)` implement the decay. Prevents unbounded bias drift during extended constant-speed travel, which would otherwise cause velocity overshoot during GPS outages.
- **Trapezoidal Heading Integration**: Heading ψ is integrated using the average turn rate `ω̅ = ½(ω_prev + ω_curr)` over the interval `dt`. This reduces heading lag and overshoot during angular transients (corner entry/exit) compared to forward-Euler integration. Position integration via `ctraDelta` also uses `ω̅` for consistency.
- **omegaScale heading damping**: `ψ' = ψ + ω̅·dt·omegaScale` where `omegaScale = vehMoving > 0 ? max(vehMoving, stillness) : 1` and `vehMoving = min(|v|/0.5, 1)`. Dampens heading integration at very low speed (0 < |v| < 0.5) when the device is not still, but keeps full integration when stationary (`vehMoving = 0` → `omegaScale = 1`) so rest rotations are still tracked.

### GPS Measurement Model

```
z = [x_gps, y_gps, vx_gps, vy_gps]
h(x) = [x, y, v·cos(ψ+β), v·sin(ψ+β)]
```

Jacobian H (4×8):
```
[[1, 0, 0,        0,           0,           0, 0, 0],
 [0, 1, 0,        0,           0,           0, 0, 0],
 [0, 0, cos(ψ+β), -v·sin(ψ+β), -v·sin(ψ+β), 0, 0, 0],
 [0, 0, sin(ψ+β),  v·cos(ψ+β),  v·cos(ψ+β), 0, 0, 0]]
```

### Direction-Aware Outlier Rejection

Decomposes the GPS position innovation into along-track (forward) and cross-track components relative to the velocity direction. Each component has its own plausibility threshold and inflation cap:
- **Forward**: `maxPlausibleSpeed = max(2v, 1) + 2`, threshold = `maxPlausibleSpeed × dtBase × 2`, cap at 5× — trusts forward motion more
- **Cross-track**: threshold = `maxPlausibleSpeed × dtBase × 0.5`, cap at 10× — cross-track jumps (typical GPS multipath) are penalized more aggressively

The guard inflates `posR` multiplicatively, widening the measurement uncertainty rather than rejecting the measurement outright. Both thresholds have posR-scaled floors — `minForward = max(posR·2, 1.0)`, `minCross = max(posR·0.5, 0.5)` — and each threshold is `max(plausible, floor)` so a high GPS accuracy (large posR) doesn't trigger inflation on every fix.

### Separate Position/Velocity χ² Gating

The 4-DOF joint Mahalanobis gate (`chiSq < gateThreshold`) is augmented with a 2-DOF position-only χ²: if position alone passes but velocity fails, the update is still accepted. This prevents noisy GPS velocity from blocking valid position corrections at low speeds where velocity error dominates. The position-only χ² uses the same anisotropic noise model (along-track 0.5·posR, cross-track 1.33·posR, heading-rotated) as the main update for gating consistency. **Note**: this separate gating is active when robust M-estimation is disabled (`!rw.enabled`) **or** the re-weighted total is heavily down-weighted (`totalWeight < 0.1`); otherwise the re-weighted chiSq is always accepted and the separate gate is bypassed. While coasting, a failing gate (whether the position sub-gate passes or both fail) forces a `resetFromGps()` instead of rejection, so the filter snaps to the first valid fix after GPS loss.

### GPS Course Heading Re-anchor

Refines ψ at turns. Taking the receiver's *smoothed course* (ground-track bearing, CW-from-north) as an optional 7th `updateGps()` argument (backward compatible — omitted by existing callers), the filter re-anchors heading toward it when the velocity domain is unreliable while position passes. During a low-speed turn/reversal the per-fix Doppler vector can flip ~180°, latching ψ onto the flipped branch in a Kalman state that is *self-consistent with the wrong heading* — the anti-parallel 180°-flip recovery cannot fire because the flipped components agree with ψ. The smoothed course stays correct through this (validated against the position path on field logs), so heading is re-anchored via a scalar QR pseudo-measurement `h(x) = ψ + β` (`H[PSI] = H[BETA] = 1`).

Firing conditions (all must hold):
- `courseRad` supplied and finite, course converted to math angle `coursePsi = wrapAngle(π/2 − courseRad)`
- Measured speed `spd = hypot(tmpZ[2], tmpZ[3]) > GPS_REANCHOR_MIN_V` (0.6 m/s — below this the course is too noisy to be a reference)
- GPS confirms motion (NOT `motionStillness > COAST_DAMP_STILL && lastGpsSpeed < 0.3` — at rest the course is meaningless)
- Position trusts its own reference: `chiSqPos` finite and `≤ posGateThreshold(gateThreshold)` — a wrong-branch position fix must not rotate heading
- Heading disagrees materially: `|wrapAngle(coursePsi − (ψ + β))| > GPS_REANCHOR_ANG_MIN` (0.5 rad ≈ 28°)
- Not coasting

Correction is bounded: `innovEff = sign(innov) · min(|innov|, GPS_REANCHOR_MAX_STEP)` (1.05 rad ≈ 60° per fix) so a single corrupt sample cannot yank ψ. Measurement std `r = measurementNoise.velocity / spd` (NOT the inflated `velR` — that describes the Doppler domain being corrected against), and `S[PSI][PSI]` is pre-loosened to `max(current, min(r, GPS_REANCHOR_PSI_STD))` (0.35 rad floor) so the fix can actually move ψ. After the re-anchor the caller recomputes H/innovation/chiSq (via `computeGpsPostFit`) so downstream robust-weight, gating, and state-update steps run against the post-re-anchor innovation. Scalar QR covariance update uses the same `MAG_PRE` pre-array layout as `applyNonholonomic()`.

Out-of-the-box behavior is unchanged when `courseRad` is omitted (`courseRad = null` → method returns false immediately). Field-log validation (270° increments, 4507 moving fix window): mean absolute heading error 3.32° → 2.64°, p99 ~28°, errors >90° cut 38 → 5, >60° cut 42 → 12 — the sustained 30–180° turn pins collapse to short bounded captures that converge over a few fixes.

### Anisotropic GPS Covariance

Position measurement noise is modeled as a 2×2 covariance rotated by heading:
- Along-track σ = `0.5 × posR` (trust forward motion)
- Cross-track σ = `1.33 × posR` (higher lateral uncertainty)

The Cholesky factor of this rotated covariance is computed inline and placed in the QR pre-array upper-left 2×2 block:

```
R_chol[0][0] = ra (cos-rotated)
R_chol[1][0] = 0
R_chol[0][1] = -sin-rotated * rc
R_chol[1][1] = rc (cos-rotated)
```

### Anisotropic Process Noise

Cross-track process noise is scaled to 0.3× the forward position Q. The 2×2 Cholesky factor is rotated by heading and placed in the prediction QR pre-array, preventing excessive cross-track covariance growth during straight-line motion.

### Nonholonomic Constraint

During straight-line driving (`|ω| < 0.1`, `|v| > 0.15`), a scalar QR pseudo-measurement injects `β ≈ 0` with noise `R = 0.1 rad`. This prevents sideslip drift on long straight segments where β is otherwise unobservable.

### GPS Latency Compensation (Rewind)

When GPS timestamps lag behind IMU time, the filter rewinds state to the GPS timestamp (via `rewindTo()`), processes the GPS update, then replays IMU predictions forward. This avoids temporal misalignment between IMU and GPS.

**Buffer**: Circular buffer of predict states (x, S, IMU inputs, dt, orientation angles). Saved on every `predict()` call, up to 256 entries. Orientation angles (azimuth, pitch, roll) are stored so that `replayFromScratch()` can reconstruct the historical rotation matrix for each replayed step, preventing state corruption if the device orientation changed during the latency window. On rewind, the buffer preserves prior history (`bufTail` unchanged, `bufLen` truncated to the restored index) rather than clearing entirely, enabling subsequent rewind operations for later delayed GPS measurements.

**Critical safeguard**: After rewind, if the position discrepancy between the restored state and the incoming GPS exceeds 10m (>100 m²), the GPS position is applied directly. If coasting at the time, v is re-initialized from the GPS speed and ψ/β from the GPS velocity direction — **but only when the measured speed exceeds `GPS_RESET_PSI_MIN_V` (1.0 m/s)**, the same zero-velocity heading guard as `resetFromGps()`: a stopped/creeping fix reports vx≈vy≈0 whose `atan2` is meaningless (and exactly 0 for a perfect zero, snapping the car icon heading toward the nose). Below that threshold the learned heading is preserved.

This handles the case where the buffer only contains pre-GPS-init states, preventing the filter from being stuck far from the true position with an inflated outlier guard.

### Small-ω Jacobian Continuity Fix

When `|ω| ≤ EPS`, the small-ω Jacobian now includes gyro bias derivatives so that position innovation can drive `g_bias_z` correction even during straight-line motion:

```
∂x'/∂g_bias_z = -0.5·v̅·sin(α)·dt²
∂y'/∂g_bias_z = 0.5·v̅·cos(α)·dt²
```

All position derivatives (`∂x/∂ψ`, `∂x/∂β`, `∂x/∂g_bias_z`, and y-sym) use `v̅ = v + ½·a·dt` in both the big-ω and small-ω branches, matching the CTRA position kinematics. Without these terms, `g_bias_z` was only correctable during turns, causing observability gaps during long straight segments.

## Advanced Features

### Adaptive Process Noise Scaling (replaces walking/driving auto-detection)

EMA-tracked IMU energy metrics dynamically scale process noise:
- `accelEnergy` — 0.9 EMA of `max(sqrt(max(varAx+varAy, 0)) / 5, |a_forward| / 5)`, clamped to [0, 5]  
  The `|a_forward|/5` term catches constant braking/deceleration where variance is zero but sustained acceleration is present
- `gyroEnergy` — 0.9 EMA of `max(sqrt(max(varGz, 0)), |ω| × 0.1) / 0.5`, clamped to [0, 5] (turn rate magnitude prevents Q-starvation during steady turns)
- `stepEnergy` — `min(stepFreq / 3.0, 1.0)` from step detection

Scales applied multiplicatively to process noise diagonals:
- Position: `1 + positionAccel × accelEnergy`
- Velocity: `1 + velocityAccel × accelEnergy + velocityStep × stepEnergy`
- Heading: `1 + headingGyro × gyroEnergy + headingStep × stepEnergy + 0.3 × accelEnergy + 1.5 × angAccelBoost + 0.3 × |ω|`
- Sideslip: `1 + sideslipGyro × gyroEnergy + sideslipStep × stepEnergy + 2.0 × angAccelBoost + 0.5 × |ω|`
- AccelBias: no scaling (pure random walk)
- GyroBias: `× (1 + 0.3 × gyroEnergy + 0.5 × angAccelBoost)`

Where `angAccelBoost = min(smoothAngAccel / 2.0, 1)` — ramps 0→1 for angular acceleration 0→2 rad/s². Zero on straights, full during corner entry/exit. `smoothAngAccel` is an EMA-sustained `|dω/dt|` (`smoothAngAccel = max(|dω/dt|, prev · exp(−dt/0.5))`), keeping the boost alive ~0.5s after a transient ends so corner-exit corrections aren't cut off abruptly.

Configurable via `adaptiveScaling` (defaults tuned for handheld/wearable):
```ts
{ positionAccel: 2.0, velocityAccel: 1.0, velocityStep: 2.5,
  headingGyro: 0.5, headingStep: 1.5, sideslipGyro: 0.5, sideslipStep: 1.8 }
```

### Fused Motion Stillness (`motionStillness`)

The velocity-domain consumers (ZUPT, coasting damping, GPS stationary-weight blend, stationary diagnostic) share a single fused `motionStillness ∈ [0,1]` metric that answers "is the vehicle stopped?" This is kept separate from the raw‑IMU `getStillness()` (device stillness) used by device-domain logic (mag adaptive noise, omegaScale at rest).

**Formula** (compute in `predict()`/`updateGps()`):

```
motionStillness = clamp(1 − max(speedEvidence, deviceMotion), 0, 1)
```

**Fresh branch** (GPS present, `!coasting`):
- `speedEvidence = max(0, smoothedSpeed − GPS_REST_NOISE) / MOTION_V_CUT` where `GPS_REST_NOISE = 1.0` and `MOTION_V_CUT = 1.0`
- `smoothedSpeed` = 3 s EMA of `hybridSpeed = max(lastGpsSpeed, 0.3⋅|v|)` — the GPS speed is primary; 30 % of EKF v is a fallback against RF dropouts where GPS briefly reads zero while the vehicle moves.
- At/below 1 m/s: `speedEvidence = 0` → vehicle reads as stopped regardless of GPS velocity noise.
- At ≥2 m/s: `speedEvidence ≥ 1` → reads as fully moving.

**Stale branch** (coasting, GPS lost):
- `speedEvidence = max(|v| / MOTION_V_CUT_STALE, 1 − fwdStillness)`, where `MOTION_V_CUT_STALE = 9.0` and
- `fwdStillness = exp(−(varAx + varAy) / 0.3²)` — a forward-axis proxy that reads a hand-held tunnel stop (mostly vertical tremor) as still, preventing the "car shoots forward" symptom where a 3D proxy would see movement and block ZUPT.
- A stale `v ≈ 6` still reads as still via the `|v|/9` term, letting ZUPT recover the corrupted velocity.

**Device-motion evidence** (both branches):
`deviceMotion = max(varEvidence, rawAxEvidence, gyroEvidence) × 8.0`
- Variance-gated: constant ax (tilted mount, bias projection) → zero variance → no false device motion.
- `rawAxEvidence` only activates when forward-axis variance exceeds `DEVICE_ACTIVITY_FLOOR` (0.01) — prevents ACC bias offset from counting as motion.

**Consumer routing**:
| Consumer | Metric | File location |
|---|---|---|
| ZUPT weight | `motionStillness × speedGate(|v|)` | `predict()` |
| Coasting velocity damping | `motionStillness > COAST_DAMP_STILL` | `predict()` |
| GPS stationary weight | `motionStillness` | `updateGps()` |
| Diagnostics `stationary` | `motionStillness > 0.7 && \|v\| < 3.0` | `getDiagnostics()` |
| Mag adaptive noise | `getStillness()` (raw IMU) | `magUpdateSingle()` |
| Rest-rotation omegaScale | `getStillness()` | `predict()` heading integration |

### Zero-Velocity Update (ZUPT)
- Stationary detection via fused `motionStillness` metric (velocity-domain), not raw IMU variance
- Hysteresis engagement (ZUPT_ON=0.15, ZUPT_OFF=0.05) prevents toggling
- Scalar QR update injects v=0 with 0.01 m/s noise → corrects biases through cross-covariance
- **Smooth engagement**: ZUPT weight = `motionStillness × speedGate(|v|) × gpsConfirmMoving()?0:1 × gpsStopFactor`, where `speedGate(|v|) = clamp((8.0 − |v|) / 4.0, 0, 1)` (full below 4 m/s, zero above 8 m/s) and `gpsStopFactor = clamp(1 − smoothedSpeed/GPS_REST_NOISE, 0, 1)` (before the first GPS fix `smoothedSpeed` is `undefined` → factor = 1, trust the stop). At a stop, motionStillness ≈ 1 and speedGate ≈ 1 → ZUPT engages whenever the vehicle is stopped. Chi-square innovation gate (threshold 9.0 = 3σ) rejects velocity innovations inconsistent with zero-velocity hypothesis. Continuous on/off transitions; measurement noise R = 0.01 / weight so ZUPT is precise when confident, loose when uncertain.
- **GPS-gated ZUPT**: ZUPT is suppressed when GPS has CONFIRMED sustained motion — `gpsConfirmMoving() = !coasting && smoothedSpeed > GPS_REST_NOISE` where `smoothedSpeed` is the 3s EMA of the GPS speed hybrid. Keying on the EMA (not the per-fix `lastGpsSpeed`) means a momentary GPS speed spike at a red light cannot trip it, while a genuine traffic-jam creep (~1.2 m/s = 4.3 km/h) drives the EMA past the 1.0 m/s floor within a few fixes. A soft `gpsStopFactor` additionally eases the ZUPT weight off proportionally as `smoothedSpeed` rises toward the floor. At a genuine stop GPS speed ≈ 0 (or decays to 0 during coasting), so the factor ≈ 1 and bias learning is unaffected. This resolves the IMU-only ambiguity between "constant accel bias at rest" and "genuine constant acceleration" — and prevents ZUPT from learning a ~1.2 m/s creep as bias (the corruption that pinned `aBiasX` and locked v near 0 in the traffic-jam scenario).
- **Continuous velR inflation**: Two-stage GPS velocity noise inflation. First, a speed ramp: `velR *= (1 + 2 × speedRamp)` where `speedRamp = max(0, 1 − |v|/10)` (1 at v=0, 0 at v≥10), preventing velocity jumps at moderate city speeds. The ramp is skipped entirely during GPS-confirmed creep (`gpsConfirmMoving() && |v| < 2.5`): the vehicle is genuinely creeping and the receiver keeps reporting ~1.2 m/s, so inflating velR 3× at v≈0.2 would leave the velocity update at ~2% gain and v stuck near 0. The ramp still applies at rest/ambiguity (a red-light speed spike must not drag v up) and at moderate speeds (5–10 m/s). Then, stationary-weight inflation: `velR *= (1 + min(4, 9 × stationaryWeight))` where `stationaryWeight = gpsConfirmMoving() ? 0 : motionStillness` — during confirmed sustained creep the metric deliberately stays ambiguous (0.5–0.9 in the 1–2 m/s band), so GPS velocity is trusted at full weight instead of z-blended to zero / inflated; at a genuine stop ms=1 → velR ×5; at cruise ms=0 → no inflation. A further ×4 inflation is applied when GPS Doppler opposes the IMU heading direction at low speed (`|v| < 2.5` and dot-product < 0), distrusts multipath-corrupted velocity directions in urban canyons
- **No velocity clamping**: `applyZupt()` does NOT force `v=0` — the Kalman update pulls v toward 0 naturally via `rVel = 0.01/weight`. This allows IMU acceleration to gradually build v during ZUPT, preventing the "stuck at red light" problem.
- **Disengagement uses hysteresis**: ZUPT disengages when `zuptWeight < ZUPT_OFF` (0.05), which occurs when motionStillness drops (motion begins) or speed rises above the speed gate. On the transition, V/PSI Cholesky rows are inflated (V=1.5, X/Y=3.0, PSI=0.3) to prevent first GPS after stop from overshooting.
- **`getStillness()` is variance-based ONLY**: `stillness = exp(−(accel3DVar / T_a² + gyro3DEnergy / T_w²))` where `T_a = 0.3` and `T_w = 0.05`, with `accel3DVar` = 3D (ax+ay+az) window variance and `gyro3DEnergy` = 3D (gx+gy+gz) mean energy. Returns 0.5 (neutral) when < 5 samples. A stationary device has near-zero 3D variance → stillness ≈ 1; motion drives variance up → stillness → 0. The magnitude term (`|a|/5`) is still used for adaptive process-noise scaling and `accelEnergy`-based ZUPT GPS-gating, but NOT for stillness. Note ZARU is **no longer** gated on `getStillness()` (see ZARU bullet) — it uses the filter's own `|ω|`.
- **Heading covariance floor**: After ZUPT QR update, `S[PSI][PSI]` is clamped to ≥ 0.05 rad — prevents heading from locking up during long stops
  - **ZARU (Zero Angular Rate Update)**: A scalar QR update injects `omega = 0` with noise `R = 0.01 / zaruGate` rad/s, making gyro bias (`g_bias_z`) observable when the device is not rotating — the filter drives `gBiasZ → gz` when the true angular rate is known to be zero, preventing gyro bias drift through stop-start cycles. ZARU is a **standalone method called directly from `predict()`**, gated on the filter's own bias-corrected rate `zaruGate = 1 − min(|ω|/0.2, 1)`, firing when `zaruGate > 0.5` (i.e. `|ω| < 0.1 rad/s`) — NOT on the raw-IMU `getStillness()` and NOT nested inside ZUPT. Being standalone means ZARU runs even when GPS confirms motion and ZUPT is disabled, so gyro bias is always corrected when the device isn't rotating. Rationale: on a real phone the gyro has high *variance* even at rest, so the variance-based `stillness` saturates to 0 → an IMU-stillness-gated ZARU never fires → gyro bias stays uncorrected → ψ integrates the residual rate → the **"large circle" drift** at rest. Gating on the bias-corrected rate `|ω|` (the exact quantity ψ integrates) is noise-amplitude-independent: when the device is truly still, `|ω|` is small whenever `gBiasZ` is even roughly right, and the update then pulls `gBiasZ` the rest of the way to `gz`. A lenient 0.1 rad/s threshold lets it bootstrap from a wrong initial bias (e.g. `gBiasZ=0`, true bias 0.0583 → `|ω|≈0.0583 < 0.1` → ZARU fires → bias learned).

### Magnetometer Integration
- `updateMag(bearing, timestampMs)` applies heading observation via scalar QR with observation model `h(x) = ψ − magDeclination`, so `H[PSI]=1, H[MAG_DECL]=-1`
- Mag declination is the 8th EKF state, calibrated via cross-covariance with heading. When GPS velocity direction and mag bearing disagree, the filter distributes the correction between ψ and magDeclination based on their relative uncertainties.
- Initial covariance default: `0.25 rad²` (~30° std), configurable via `initialCovariance.magDeclination`
- Process noise: random walk with `processNoise.magDeclination` (default `1e-4`, was `1e-6` — raised so declination is actually observable and absorbs bearing offsets via cross-covariance instead of freezing and yanking ψ)
- Heading auto-initialized from compass on first `updateMag()` call (before GPS init), gated on heading covariance still being near its initial value — never re-snaps an already GPS-learned heading
- Configurable `measurementNoise.heading` (default 0.1 rad)
- **Adaptive measurement noise**: For large innovations, `r = rBase × stillnessFactor × (1 + min(|innov|/0.175, 1))` where `stillnessFactor = max(0.5, 1 − stillness × 0.5)` — at rest (`stillness→1`), `r` drops to 0.5× the baseline so heading converges to the compass faster. A 10° innovation doubles `r` (reducing Kalman gain for smooth convergence); the `(1 + min(...))` term caps at 2× beyond ~10°, so overall `r` ranges 0.5×–2× baseline. Prevents heading jumps from abrupt bearing corrections

### Magnetometer ↔ GPS Heading Authority (speed-gated)
- The magnetometer has **no β term** in its observation model (`H[PSI]=1, H[MAG_DECL]=-1` only), so it observes the *body/nose* heading `ψ = bearing + magDeclination`. GPS observes the *velocity* direction `ψ+β` via `H[2:3][PSI]=H[2:3][BETA]`. When sideslip β ≠ 0 the two references disagree; if both updated ψ at speed they fight and ψ oscillates (the reported red-light / >10 km/h oscillation bug).
- `magUpdateSingle` computes `magHeadingTrust = max(0, 1 − magSpeed/2.5)` where `magSpeed = max(|v|, lastGpsSpeed)` (1 at rest, 0 at ≥ 2.5 m/s ≈ 9 km/h). When `magHeadingTrust < 0.2` the **entire mag update is skipped** (including the init snap), so at speed GPS owns live heading ψ and mag cannot oscillate it. The cutoff is 2.5 m/s (not 1.5) so the compass anchors ψ through the entire traffic-jam band (0–5 km/h: trust ≈ 0.44 at 5 km/h), handing full authority to GPS velocity direction only where Doppler heading is reliable (≥ 9 km/h) — still safely below the >10 km/h mag/GPS β-oscillation regime. The `gpsStale` term is used only to tighten the rejection gate, not to decide authority. **Keying the trust on the GPS-confirmed speed (not just filter v) matters at rest-exit**: ZUPT drags filter v toward 0 during a standstill, so on start-of-motion filter v lags the true speed for seconds — a misaligned compass would otherwise keep ψ pinned to the wrong bearing through the whole 0→2.5 m/s window. The moment GPS reports real motion, the compass cedes ψ to the GPS velocity direction immediately; mag keeps full authority whenever GPS has not confirmed motion (`lastGpsSpeed ≈ 0`, e.g. phone on a table, tunnel stop).
- Policy: **GPS owns ψ at speed; mag owns ψ at rest/low-speed and calibrates `magDeclination`**. Because mag is skipped above 5.4 km/h, `magDeclination` is calibrated only at low speed — it is a slow random walk, so this is sufficient. ψ correctly represents body heading at speed; the *moving direction* is `ψ+β` (read both states).
- The init snap (`ψ = wrapAngle(bearing + magDeclination)` when heading covariance is still near its initial value) is likewise gated by `magHeadingTrust < 0.2` so it never rotates ψ at speed. **Important**: the snap fires ONLY on `ψ` covariance being near-initial (true bootstrap before GPS init). It is deliberately NOT gated on mag-declination covariance — GPS init resets `S[MAG_DECL]` to its initial covariance, so an `||` on that condition would let the first low-speed compass reading override a GPS-learned heading with the raw (possibly uncalibrated) bearing and veer the car icon off the road. Mag declination is calibrated via the normal cross-covariance update instead of re-snapping an already-learned ψ.
- **Rest-rate cross-check (drifting-compass guard)**: `magUpdateSingle` runs an angular-rate cross-check at the very top (before the init snap / trust gate). It compares the compass's angular RATE between consecutive `updateMag()` calls against the bias-corrected gyro rate (`lastOmega`). At rest the gyro rate ≈ 0, so any compass rotation above a small margin is drift — uncalibrated mag, hard-iron, or table interference — NOT real motion. The margin is speed-dependent and mirrors the mag authority regime (`magHeadingTrust` cutoff): below `|v| < 2.5` m/s (crawl/traffic-jam band) the gyro yaw rate may be unavailable on some Android devices, so the margin widens to `gyroRate + 2.0` rad/s — a real 5–20 Hz compass with reading noise (consecutive-sample angular rate ≈ 0.3–1 rad/s) must not be rejected as drifting; at speed the standard tight margin is `gyroRate + 0.05` rad/s. **Gyro-active override (D2a)**: when the bias-corrected gyro rate is at/above `MAG_DRIFT_GYRO_ACTIVE` (0.05 rad/s) the gyro is LIVE and actively reporting rotation, so the tight `MAG_DRIFT_MARGIN_HIGH` margin applies **regardless of speed** — the wide low-speed margin exists only for devices whose gyro yaw rate is unavailable at rest, and must not excuse a compass that rotates while a live gyro proves the device is still (the logged 50–90° at-rest ψ jumps chased a roaming compass with a quiet gyro). Genuine turns pass because there the gyro rate is high and the compass rotation matches it (`magRate ≈ gyroRate`, not `> gyroRate + margin`). The check requires a valid prior call and a plausible inter-call `dtCall` (1ms–60s).
- **Gyro-confirmed rotation guard (stale/lagging-compass guard)**: After the drift cross-check, `magUpdateSingle` returns early whenever the bias-corrected gyro rate `|ω| = |lastOmega| > 0.05` rad/s, skipping ALL mag ψ-corrections (trust gate, init snap, blend, Kalman). Rationale: the drift cross-check only catches compasses that rotate MORE than the gyro (drifting), not ones that rotate LESS or not at all (stale/lagging — e.g. a frozen compass bearing from corner entry). During a real turn the gyro is the reliable reference; fusing the stale compass would yank ψ back toward the corner-entry direction. The v-based protections (magHeadingTrust speed gate, restMag blend, widened drift margin) are all defeated exactly when this matters most: during a crawl-speed corner the EKF velocity reads ≈0 (ZUPT drags v toward 0), so `magHeadingTrust ≈ 1` and the mag is fully active at the wrong moment. Gating on the gyro rate instead of velocity fixes it: while rotating, the gyro integrates the turn and GPS velocity direction corrects it at speed; once rotation stops the compass re-anchors. **Exception — GPS-confirmed stationary at rest**: when `|v| < 0.5` m/s AND `lastGpsSpeed < 0.3` m/s (e.g. a phone being turned on a table), the guard does NOT skip — the compass is the sole heading reference (GPS velocity carries no heading info at v=0) and a biased/scaled gyro would integrate a divergent ψ during the turn, so the at-rest blend below pulls ψ toward the compass instead. The corner-entry protection is unchanged wherever GPS has seen recent motion (`lastGpsSpeed ≥ 0.3`), which is the exact crawl-corner case the guard was built for. It fires only on genuine gyro rotation — at rest (`|ω| ≈ 0`) the mag keeps full authority, so phone-rotation tracking on a table (gyro+mag both rotate) is preserved.
- **At-rest heading hold (red-light interference veto)**: When stopped (`|v| < 0.5`), a valid recent `lastMovingPsi` (GPS speed confirmed > 2 m/s within 30 s), gyro quiet (`|lastOmega| < 0.1`), and the compass bearing disagrees with the last known good heading beyond `MAG_REST_HOLD_BAND` (0.1 rad ≈ 5.7°) **while the compass is static** (`|lastMagRate| < MAG_REST_STATIC_RATE` = 0.1 rad/s), the at-rest blend applies a **hard veto (`alpha = 0`)** — the corrupted compass may not drag ψ at all. This fixes the red-light chain reported from field logs (road ψ ≈ −93.5°, compass-sourced ψ ≈ −125.6°, an 18.7° one-step jump on the very first stopped update, then a continued slide over 8–30 s even though `magAlpha` read 0.08–0.2). The prior rate-damp (`alpha *= damp`) was structurally unable to stop the creep: innov is recomputed every `updateMag` call so `ψ += innov·alpha` still marched to the compass bearing, and on the FIRST stopped update `priorInnov ≈ 0` made the damp evaluate to 1 and let the full jump through. The veto keys on `priorDev = wrap(psiMag − lastMovingPsi)` (compass target vs road) so it engages immediately, and on `lastMagRate` (static = drift/interference) so genuine phone rotation at rest — where the bearing rotates between calls and `magRate > 0` — still passes and is tracked by the blend. The 30 s prior decay frees a long-held heading for a deliberate re-orientation. (Imported constants: `MAG_REST_HOLD_BAND`, `MAG_REST_STATIC_RATE` from `heuristics.ts`.)
- **Bounded at-rest blend step (`MAG_REST_MAX_STEP`)**: The at-rest blend computes `restStep = min(|innov|·alpha, MAG_REST_MAX_STEP)·sign(innov)` — alpha ramps to 1.0 for large innovations (fast phone-rotation catch-up), but a corrupted compass can serve up a large single-call innovation (the logged 50–93° at-rest ψ yanks). A genuine phone rotation moves the bearing incrementally between calls and never needs a big one-shot step, so capping at `MAG_REST_MAX_STEP` (0.35 rad ≈ 20°) bounds the damage one corrupt sample can do in a single update while still tracking rotations at up to 20°/call. `S[PSI][PSI]` is untouched here (blend path) so no covariance bookkeeping is needed.
- **Roaming-compass hold at rest**: The drift cross-check above only rejects rotation that EXCEEDS the gyro rate by the at-rest margin, so a compass that *wanders* degrees per sample while staying under that bound slips through it. On a device with a WORKING gyro, any genuine phone rotation at rest rotates the gyro too — so a **quiet gyro** (`|lastOmega| < MAG_DRIFT_GYRO_ACTIVE` = 0.05 rad/s) together with a **non-static compass** (`|lastMagRate| > MAG_REST_STATIC_RATE` = 0.1 rad/s) that is **materially disagreeing with ψ** (`|innov| > MAG_REST_HOLD_BAND` = 0.1 rad ≈ 5.7°) is interference, not motion: ψ is held (update returns) instead of marching toward the wandering bearing in `MAG_REST_MAX_STEP` increments — the logged 20°/step at-rest ψ spin after a long park, where the 30 s `lastMovingPsi` window had decayed and the red-light veto's `lastMovingPsi` hook was gone. Distinct orthogonally from the speed-dependent retreat: the drift cross-check, the veto above, and this hold each key on a different signature (rate-vs-gyro, static compass + recent road heading, roaming compass + quiet gyro), so genuine phone re-orientation still passes at least one gate and remains trackable.

### Sideslip Angle (β)
- 6th state captures the difference between vehicle heading (ψ) and velocity direction (ψ+β)
- Arises from tire slip during turns; GPS velocity direction vs gyro-integrated heading gives observability
- Mean-reversion toward 0 with speed/yaw-rate-dependent time constant: base `τ = |v| < 0.3 ? 0.1 : (|ω| > ε ? 1.5 : max(0.5, 1.5 − (|v|−1.5) / 3.5))` s, then multiplied by `(1 − 0.6 × angAccelNorm)` where `angAccelNorm = min(smoothAngAccel / 3.0, 1)` — at max angular acceleration (3 rad/s²), τ drops to 40% of its base value (e.g. 1.5s → 0.6s during turns). This allows β to track the rapidly changing slip angle at corner entry/exit instead of lagging and corrupting heading. Jacobian `computeJacobian()` uses the same modulated τ.
- Jacobian ∂/∂β = ∂/∂ψ (ψ and β appear symmetrically in position/velocity kinematics)
- Process noise scaled by IMU energy and angular acceleration (via adaptive scaling)

### Angular Acceleration Tracking (corner entry/exit transient detection)

Tracks `|dω/dt|` (angular acceleration magnitude) by differencing consecutive bias-corrected gyro rates. Clamped to [0, 10] rad/s². Drives three mechanisms that prevent heading from "getting stuck" at corner transitions:

1. **Q boost** (`angAccelBoost = min(smoothAngAccel/2, 1)`): Inflates heading Q by ×(1+1.5·boost), sideslip Q by ×(1+2·boost), and gyro bias Q by ×(1+0.5·boost) during transients. Zero on straights, full at 2 rad/s². Allows faster state correction when the CTRA model is least accurate.
2. **Faster β adaptation**: Modulates sideslip time constant by `(1 − 0.6·angAccelNorm)` where `angAccelNorm = min(smoothAngAccel/3, 1)`. At max angular acceleration, β converges 2.5× faster (τ=0.6s vs 1.5s), preventing sideslip lag from corrupting heading during corner entry.
3. **Gyro bias Q boost**: Extra process noise on gyro bias during transients allows GPS velocity direction to correct accumulated bias errors that would otherwise cause heading overshoot at corner exit.

### Speed-Scaled Process Noise
- Position and velocity Q-diagonal entries auto-scale with speed:
  `speedScale = min(sqrt(max(|v|, 0.05) / 5.0), 2)`
- At 5 m/s: scale = 1.0 (baseline). Capped at 2.0 for |v| ≥ 20 m/s to prevent excessive covariance growth at highway speeds.
- Heading, bias, and sideslip noise are not speed-scaled

### Frame Alignment
- `setOrientation(azimuth, pitch, roll)` sets device-to-ENU rotation matrix using Z-X-Y Euler sequence (matches W3C DeviceOrientation convention): pitch around X-axis (front-to-back), roll around Y-axis (left-to-right), azimuth clockwise-positive around Z (compass heading)
- When orientation is set, a **6-axis IMU (including az) is required** — omitting `az` throws an `Error` ("6-axis IMU required when device orientation is set") as a guard against gravity leakage
- Bias reset (a_bias_x, g_bias_z → 0 with fresh covariance) only triggers when the device orientation changes **relative to the vehicle** (`(trace−1)/2 < 0.996`, i.e. >5° rotation of the device in the device-to-vehicle frame on any `setOrientation()` call, factoring out heading changes). This prevents vehicle turns from destroying learned bias calibration
- Orientation angles are stored alongside raw IMU in the latency compensation buffer, so rewind/replay correctly reconstructs the historical rotation matrix for each buffered step

### Low-Speed Jump Protection (Urban Multipath)

Two defenses prevent position/heading jumps from noisy GPS in low-speed city environments:

1. **Tighter position outlier guard**: Uses `maxPlausibleSpeed = max(2·|v|, 1) + 2` (instead of `max(v, 5) + 20`) with `×2` multiplier (instead of `×5`), capping inflation at 5× forward and 10× cross-track. At walking speed and 1 Hz GPS, a 5m jump inflates posR by 1.7×; a 20m jump inflates by 8.3×
2. **Smooth heading gating**: GPS velocity heading correction ramps from 0 at v=0.3 to full via `headingGain = gainSpeed < 0.3 ? 0 : min((gainSpeed − 0.3 + gyroEnergy × 0.5 + stepEnergy × 1.5 + smoothAngAccel × 0.5) / 3.6, 1)`, where `gainSpeed = max(|v|, lastGpsSpeed)` — the ramp keys on the GPS-confirmed speed, NOT just filter v, so the velocity-direction columns (`H[2:3, PSI/BETA]`) activate the moment GPS reports real motion even while filter v is still ZUPT-held near 0 at rest-exit. Applied to `H[2:3, PSI/BETA]`. The denominator was raised 2.8 → 3.6 (full authority at ~3.9 m/s instead of 3.0) so Doppler direction — the least reliable heading reference below ~2 m/s — holds less sway through the traffic-jam band (~31% at 1.4 m/s, was 43%), while the non-trivial floor at v≈1 m/s is kept for magnetic-declination calibration. The gyroEnergy and stepEnergy terms allow faster convergence when the device is actively turning or walking (confirms real motion). During the first 30 seconds after GPS initialization, an adaptive init boost further increases headingGain by up to 2× when heading uncertainty is high (`psiStd > 0.3 rad`), accelerating convergence from a cold start. Prevents hard-threshold discontinuity while still avoiding heading corruption from noisy GPS direction at near-zero speed. Position innovation still corrects heading through position-heading cross-covariance at all speeds
3. **GPS heading init gate lowered** (line 357): `spd > 0.1` — catches even very slow movement for heading initialization from GPS velocity direction
 4. **180° flip recovery gate relaxed** (src/sr-ekf.ts `gpsUpdateSingle`): now fires on anti-parallel GPS velocity (`dot < -0.5·v²`, measured speed > 1 m/s) whenever `v > 0.8`, with **no position-χ² gate requirement** (previously required `chiSq > gateThreshold`). The strict anti-parallel dot-product check still prevents misfire on 90° pedestrian turns (which only trigger at >120° separation). This catches pure velocity-direction reversals — e.g. urban Doppler multipath or a U-turn where position stays consistent but velocity flips — which previously were not corrected and resolved into a negative-v state. A post-update backstop then reparameterizes any residual `v < 0` into the `(−v, ψ+π, β+π)` branch so `v ≥ 0` always holds with `ψ` = direction of motion. The backstop only reparameterizes when `|v| ≥ 0.5 m/s`; at negligible speed (stationary device) it merely clamps `v` to 0 without flipping ψ. Otherwise, GPS velocity *noise* at rest drives `v` to tiny negative values and the π-flip would make the heading shake 180° every step.
5. **Rest-weighted velocity H blocking**: When IMU energy is near zero (`accelEnergy + gyroEnergy < 0.05`) **and GPS does not confirm motion** (`lastGpsSpeed < 0.3`), the GPS velocity heading columns (`H[2:3][PSI/BETA]`) are smoothly reduced by a speed-dependent factor `(1 − restW)` where `restW = clamp((1.5 − |v|) / 1.0, 0, 1)`. At rest this completely blocks GPS velocity from rotating ψ, handing authority to the magnetometer. At speed the blocking fades, allowing GPS velocity direction to own heading. The `lastGpsSpeed` gate prevents a start-of-motion fix from being blocked (which would freeze heading at the rest bearing) just because filter v and IMU energy are momentarily still low.
6. **Rest-exit heading re-snap** (`updateGps`): During a long standstill ZUPT drags filter v toward 0, so on the first motion fixes the GPS velocity innovation cannot rotate ψ — `H[2:3][PSI/BETA] ∝ v ≈ 0` and the stationary decoupling (`S[PSI][X/Y/V] → 0`) has not re-coupled. A misaligned compass (which owns ψ at rest) would otherwise keep heading pinned to the wrong bearing for many seconds until position cross-covariance slowly rebuilds (the reported "heading stuck after standing still" symptom). When GPS confirms genuine motion — `lastGpsSpeed > 2.5` m/s (direction std ≈ velR/spd ≤ 0.2 rad), the filter still reads near-stopped (`|v| < 0.5` **or** `motionStillness > 0.5` — the EMA-keyed `gpsStopFactor`/`gpsConfirmMoving` delay ZUPT disengagement by ~1s at rest-exit, so filter v can already be past 0.5 while the velocity-domain metric still reads stopped; motionStillness is 0 during genuine steady low-speed driving, so the widened gate never fires in stop-and-go creep), `|lastOmega| < 0.1` (not mid-turn, excluding low-speed parking maneuvers where gyro heading is authoritative), position gap < 20 m (car started from here), and the GPS direction disagrees with the compass heading by >15° (0.26 rad, a genuine contradiction rather than GPS noise) — ψ is re-derived from `atan2(vy, vx)`, β zeroed, and `S[PSI][PSI]` inflated to `max(current, min(velR/spd, 0.5))` so GPS can refine it. Not applied while coasting (the coast-recovery reset handles that path).

### Lateral Acceleration Constraint
- During turns (`|ω| > 0.1`, `|v| > 0.2`), uses `ay ≈ v·ω` as a pseudo-measurement to estimate sideslip from centripetal acceleration mismatch — higher omega gate prevents body sway (0.3–0.8 m/s²) from corrupting heading during straight-line walking. `ay` is projected into the vehicle body frame before this check (forward/lateral decomposition), so the constraint works correctly regardless of whether device orientation alignment is active
- Enabled by default (`useLateralAccel: true`)
- Measurement noise `r = 1.0 m/s²`

### Robust M-Estimation (Cauchy/Huber)
- Replaces binary Mahalanobis gate with a smooth weight function when enabled
- **Cauchy**: `w = 1 / (1 + (χ²/threshold)²)` — heavy-tailed
- **Huber**: `w = threshold / max(χ², threshold)` — linear penalty
- Config: `robustWeight.enabled`, `.type` ('cauchy'|'huber'), `.threshold` (default 9.488)
- **Per-component velocity robustness** (noisy city GPS heading/speed): GPS heading is inferred from Doppler velocity via `H[2:3][ψ,β]`. In urban canyons multipath corrupts velocity while position stays usable. The joint 4-DOF weight above conflates the two — a bad velocity would down-weight the good position fix, and moderate velocity noise below the joint gate passes through at full strength and jitters heading. A **velocity-only** weight `velRobustW` is derived from the 2-DOF velocity χ² (`chiSqVel`, threshold scaled 4-DOF→2-DOF by `0.63 = χ²₀.₉₅,₂/χ²₀.₉₅,₄`) and applied to `velR` alone (`velR /= √(totalWeight·velRobustW)`), so noisy Doppler is distrusted for heading without sacrificing position. No-op on clean GPS (`velRobustW = 1`); `robustWeight` diagnostic still reports the joint weight. Reduces heading RMS jitter ~40% under ±1.8 m/s cross-velocity multipath with position tracking unchanged.

### Adaptive Noise Scaling
- EMA tracks `innov² / S_innov` ratio across GPS updates
- When ratio > 1, inflates R by adaptive scale factor
- Config: `adaptiveNoise.enabled`, `.smoothing` (0–1, default 0.1), `.maxScale` (default 3)

### GPS Initialization

On the first `updateGps()` call after `reset()`, the filter snaps position directly to the GPS fix (no Kalman update). Heading and velocity are initialized from GPS velocity direction when `|v| > 0.1` m/s (low threshold catches slow-walking pedestrians). **Heading init-snap is gated on direction reliability and whether a compass has already learned the heading**: the snap fires only when `psiUnlearned` (ψ covariance still near its initial value) OR the Doppler direction is reliable (`dirStd = velR/spd < 0.2` rad). At creep speeds (e.g. spd = 0.86 m/s → dirStd ≈ 0.58 rad ≈ 33°) the Doppler direction is far too noisy to override a compass-learned ψ — the traffic-jam case where the vehicle enters GPS coverage already creeping and the mag owns ψ. At speed the Doppler direction IS authoritative and snaps regardless. Without a compass the heading is still unlearned at init, so the pedestrian bootstrap is preserved. **Covariance is tightened** to reflect GPS-derived knowledge — position σ set to `min(current, max(accuracyMeters/3, 1))` (default 3m if no accuracy reported; floored at 1m), velocity σ capped at 0.5 m/s, heading σ capped at 0.3 rad (~17°) when velocity-initialized. Without this, the default `initialCovariance.position=100` (σ=10m) persists after init, letting IMU drift accumulate rapidly between GPS fixes and causing the direction-aware guard to reject valid subsequent fixes.

### Coast Recovery
- When coasting and GPS gate rejects, `resetFromGps()` resets state + Cholesky from GPS fix directly; position σ capped at 5m via `min(current, 5)`
- **Biases preserved across GPS re-acquisition**: `resetFromGps()` keeps the learned `aBiasX`, `gBiasZ`, and `magDeclination` values and their covariances — only kinematic states (x, y, v, ψ, β) are reset. This prevents tunnel exit from discarding the bias calibration learned during coasting via ZUPT/ZARU, eliminating the "fresh drift" symptom after GPS recovery.
- **Zero-velocity heading preserved on reset**: `resetFromGps()` re-initializes ψ/β from the GPS velocity direction only when the measured speed exceeds `GPS_RESET_PSI_MIN_V` (1.0 m/s). Below that the velocity direction is too noisy to be directional (dirStd = velR/gpsV ≈ 0.5 rad ≈ 29° at 1.0 m/s) — and a perfectly-stopped fix reports vx=vy=0 whose `atan2` is exactly 0, snapping the car icon heading toward the nose on every parked/poor-accuracy reset (logged "ψ → 0° at v≈0" bug). The learned heading (gyro/mag) and sideslip are preserved; ψ covariance is likewise kept at its current (≥ prior) value instead of being reset by the GPS direction.
- Deduplicated from 3 copies into single private method
- **Guard-inflation-masking reset**: If the outlier guard inflates `posR` by >3× (`posR / preGuardPosR > 3`) and the position jump is physically plausible (`dxNorm < dtSinceLastGps × 50 + 2`), the GPS fix is accepted directly via `resetFromGps()` if the device is moving (`|v| > 0.5 m/s`) or the jump is large (`dxNorm > 15m`). This prevents the inflated R from reducing Kalman gain to near-zero, which previously caused minute-long convergence ("stuck car" symptom).
- **Auto-divergence detection**: When NOT coasting and the previous GPS gate failed (or was heavily down-weighted by Huber, `robustWeight < 0.05`), if position error exceeds 100m (10000 m²), the filter force-enters coasting to trigger a full reset on the next GPS fix — catches cases where the state has clearly diverged (e.g. basement exit).
- **Post-update large position reset**: After a successful GPS update, if the resulting position error exceeds 10km² (1e8 m²), a hard reset from GPS is applied — catches catastrophic Cholesky corruption
- **Robustness in Coasting**: In `gpsUpdateSingle`, if `coasting` is true, a `resetFromGps()` is triggered if the GPS innovation is statistically implausible (`chiSq > gateThreshold`), even when Huber robust weighting is enabled. This ensures the filter snaps to the first valid GPS after a gap rather than stalling with a low Huber weight.

### Tunnel Navigation (GPS-Denied Dead Reckoning)

When GPS is lost (tunnel, parking garage, urban canyon), the filter transitions to pure IMU prediction with these aids:

- **ZARU** continues firing during coasting — corrects gyro bias when the car is stopped or driving straight (`|ω| < 0.1`), maintaining heading accuracy through long tunnels
- **Nonholonomic constraint** constrains β→0 during straight driving; **lateral acceleration constraint** constrains velocity during turns — both fire inside `predict()` regardless of GPS state
- **Magnetometer** provides heading corrections at low speed (`|v| < 1.5` m/s) when stopped in a tunnel — `updateMag()` is independent of GPS
- **Coasting Q reduction**: During coasting, position/velocity process noise is scaled to 30% (`COAST_Q_FACTOR = 0.3`) — without GPS corrections, bias-driven position error is already captured in P via cross-covariance; adding full Q over-inflates uncertainty. Heading/bias Q remain at full strength since ZARU/Mag still provide corrections
- **Coast covariance cap**: Position σ capped at 500m, velocity σ at 50 m/s during coasting — prevents unbounded growth in very long tunnels (2+ minutes)
- **Stale GPS speed decay**: `lastGpsSpeed` decays immediately (no delay) toward 0 with 2s time constant during coasting — enables ZUPT to engage within ~2 seconds if the car stops in a basement/tunnel (previously blocked for ~25s after highway-speed GPS loss)
- **Velocity damping during coasting**: When GPS is lost for >3s and the car appears stationary (`motionStillness > COAST_DAMP_STILL`, where `COAST_DAMP_STILL = 0.5`), a scalar QR pseudo-measurement injects `v ≈ 0` with measurement noise that tightens over time (`R = max(0.05, 10/coastTimeS)`) — prevents the "car icon shoots forward" symptom where uncorrected accel bias integrates into persistent forward velocity. Genuine motion is preserved because the pseudo-measurement only fires when the velocity-domain metric says stopped (the stale-branch forward-axis proxy reads a hand-held tunnel stop as still).
- **Velocity prior during coasting**: When GPS is lost and the car is moving (not stopped), a soft scalar QR pseudo-measurement pulls `v` toward `coastSpeed` (the speed captured at GPS loss). Measurement noise grows linearly with coast time (`R = 2 + coastTimeS × 0.6`, capped at 20) — tight anchor at onset (strong velocity constraint), loose after ~30s (car may have turned/stopped). Prevents accel bias from drifting velocity during continuous-motion multi-basement driving where the car never stops long enough for ZUPT to engage. Only fires when IMU energy > 0.05 or |v| > 0.5 m/s (excludes stationary). `coastSpeed` is captured once when coasting begins and reset when GPS re-acquires
- **Barometric speed estimation** (`updateBaro(altitude, timestampMs)`): Uses the phone barometer to constrain forward speed on ramps via `vz = v × sin(pitch)`. When |sin(pitch)| > 0.03 (≥ 1.7° grade, typical parking ramps) and coasting, a scalar QR pseudo-measurement injects `v = vz_measured / sin(pitch)` with noise `max(0.5, |vz| × 0.1)` reflecting barometer accuracy + pitch uncertainty. Chi-square gate (threshold 11.3 = 3σ) rejects implausible innovations. Requires device orientation to be set (`deviceToEnu !== null`) for pitch estimate. On flat ground (|sin(pitch)| ≤ 0.03) the update is skipped — no speed information from barometer. Addresses ramp driving where continuous altitude change provides an independent speed observable not available from IMU alone

## Configuration

```ts
interface EkfConfig {
  dt?: number
  processNoise?: {
    position?: number           // σ per √s (default 5.0)
    velocity?: number           // σ per √s (default 0.5)
    heading?: number            // σ per √s (default 0.10)
    sideslip?: number           // σ per √s (default 0.1)
    accelBias?: number          // σ per √s (default 1e-4)
    gyroBias?: number           // σ per √s (default 5e-5)
    magDeclination?: number     // σ per √s (default 1e-4)
  }
  measurementNoise?: {
    position?: number           // σ for GPS position (default 3.0)
    velocity?: number           // σ for GPS velocity (default 0.5)
    heading?: number            // σ for magnetometer heading (default 0.1)
  }
  magneticDeclination?: number  // initial mag-to-true north offset (default 0)
  initialCovariance?: {
    position?: number           // σ² (default 100)
    velocity?: number           // σ² (default 10)
    heading?: number            // σ² (default π²)
    sideslip?: number           // σ² (default 0.25)
    accelBias?: number          // σ² (default 0.1)
    gyroBias?: number           // σ² (default 0.01)
    magDeclination?: number     // σ² (default 0.25)
  }
  gateThreshold?: number        // Mahalanobis chi-square threshold (default 9.488)
  coastTimeoutMs?: number       // GPS timeout before divergence flag (default 5000)
  gpsTimeOffsetMs?: number      // GNSS→local clock offset (default 0)
  useLateralAccel?: boolean     // enable centripetal sideslip constraint (default true)
  robustWeight?: {
    enabled?: boolean
    type?: 'cauchy' | 'huber'
    threshold?: number
  }
  adaptiveNoise?: {
    enabled?: boolean
    smoothing?: number
    maxScale?: number
  }
  adaptiveScaling?: {
    positionAccel?: number
    velocityAccel?: number
    velocityStep?: number
    headingGyro?: number
    headingStep?: number
    sideslipGyro?: number
    sideslipStep?: number
  }
}
```

## API Surface

```ts
class SrEkf {
  constructor(config?: EkfConfig)

  predict(ax: number, ay: number, gz: number, dt: number,
          timestampMs: number, az?: number, gx?: number, gy?: number): void

  updateGps(x: number, y: number, vx: number, vy: number,
            timestampMs: number, accuracyMeters?: number, courseRad?: number): boolean

  updateMag(bearing: number, timestampMs: number): void

  updateBaro(altitude: number, timestampMs: number): void

  setOrientation(azimuth: number, pitch: number, roll: number): void

  coast(timeoutMs: number, currentTimeMs: number): boolean

  isGpsInitialized(): boolean   // true once the first GPS fix has initialized the filter

  getState(): NavigationSolution

  getStateInto(out: NavigationSolution): void   // zero-allocation state read

  getStillness(): number   // 0 = in motion, 1 = at rest (IMU 3D-variance based)

  getImuStats(): { n: number; meanAxRel: number; stdAx: number;
                   meanGzRel: number; stdGz: number; lastOmega: number }

  getDebug(): { stillness: number; aBiasX: number; gBiasZ: number; v: number;
                psiDeg: number; zuptWeight: number; speedGate: number; accelGate: number;
                n: number; magRejectCount: number; magTrust: number; magInnovDeg: number;
                gateThreshDeg: number; magAlpha: number }

  getDiagnostics(): EkfDiagnostics

  reset(x: number, y: number, v: number, psi: number): void

  resetBiases(aBiasX?: number, gBiasZ?: number): void

  inflateCovariance(params: { position?: number; heading?: number }): void
}

interface NavigationSolution {
  x: number; y: number;
  v: number; psi: number;
  beta: number;
  aBiasX: number;
  gBiasZ: number;
  magDeclination: number;
  p: Float64Array[];             // full covariance (8×8)
}

interface EkfDiagnostics {
  trace: number;
  gpsInnovation: number[];
  gpsChiSq: number;
  gatePassed: boolean;
  coasting: boolean;
  lastGpsTimeMs: number;
  lastImuTimeMs: number;
  stationary: boolean;   // true iff motionStillness > 0.7 AND |v| < 3.0 (matches ZUPT engagement)
  motionStillness: number;
  magDeclination: number;
  robustWeight: number;
  adaNoiseScale: number;
}
```

## Determinism

Fully deterministic — no `Date.now()` calls. All timestamps are explicit parameters.

## Mobile Performance

Designed for 50–400 Hz IMU and 1–10 Hz GPS on resource-constrained devices:

- **Zero allocations on the predict() hot path** — all working matrices (`tmpF`, `tmpQR`, `tmpPreA`, etc.) are preallocated `Float64Array`s created once in the constructor. `predict()`/`applyZupt()`/`magUpdateSingle()` never `new` anything.
- **Zero-allocation state read**: use `getStateInto(out)` with a caller-owned `NavigationSolution` buffer on the render loop instead of `getState()` (which allocates a fresh 8×8 covariance matrix each call). `getDiagnostics()` is allocation-free (reuses an internal `Float64Array(4)` for `gpsInnovation`).
- **Latency compensation buffer** is a flat `Float64Array` (stride `N` for state, `N·(N+1)/2` for the lower-triangular Cholesky factor) — no object-per-entry garbage. On rewind it preserves **all 8 states** including `magDeclination`.
- **Fixed-size matrix math**: N=8 / M=4. The prediction QR is 16×8, GPS update QR is 12×12, scalar updates 9×9 — all O(N³) with no dynamic sizing.
- **In-place Householder QR** (`qrInPlace`) operates directly on the pre-array, avoiding copies.

## Validation

```bash
npm test                 # 136 tests (9 QR verification + 127 unit)
npm run test:watch       # watch mode
```
