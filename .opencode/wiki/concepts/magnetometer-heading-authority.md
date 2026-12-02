---
title: Magnetometer Heading Authority
tags: [concept, magnetometer, heading, guards]
sourceRefs: [workspace:src/sr-ekf.ts, workspace:src/heuristics.ts]
lastReviewed: 2026-11-28
---

# Magnetometer Heading Authority

`updateMag(bearing, t)` observes body heading `ψ = bearing + magDeclination` (the compass has **no β term**), while GPS observes velocity direction `ψ+β`. Policy: **GPS owns ψ at speed; the mag owns ψ at rest/low speed** and calibrates `magDeclination`.

`magDeclination` is the 8th state, a slow random walk absorbing mounting/declination offset via cross-covariance. It is calibrated only while the mag is active (low speed) — by design.

## Authority

`magHeadingTrust = max(0, 1 − magSpeed/2.5)`, `magSpeed = max(|v|, lastGpsSpeed)`. Below `trust 0.2` (≈ 2.5 m/s) the **entire** update is skipped, including the init snap. Keying on GPS-confirmed speed (not just filter `v`) matters at rest-exit, where ZUPT holds `v` near 0 for ~1 s while the car is already moving.

The init snap (`ψ = bearing + magDeclination` when ψ covariance is still near-initial) is gated the same way and deliberately not keyed on declination covariance — otherwise the first low-speed reading could override a GPS-learned heading.

## Guards (all in `magUpdateSingle`)

- **Drift cross-check**: compares compass angular rate between calls with `|lastOmega|`. Below 2.5 m/s the margin widens to `gyroRate + 2.0` rad/s (some Android gyros are unavailable at rest); at speed it is `gyroRate + 0.05`. A live gyro (`|lastOmega| ≥ MAG_DRIFT_GYRO_ACTIVE` = 0.05) forces the tight margin regardless of speed.
- **Gyro-confirmed rotation guard**: `|lastOmega| > 0.05` skips all mag ψ-corrections — a rotating device's gyro is authoritative, and a stale compass must not pull ψ back. Exception: GPS-confirmed stationary (`|v| < 0.5` and `lastGpsSpeed < 0.3`), e.g. a phone turned on a table, keeps the at-rest blend.
- **At-rest heading hold**: stopped (`|v| < 0.5`), recent GPS-validated `lastMovingPsi` (speed > 2 m/s within 30 s), quiet gyro (`|lastOmega| < 0.1`), static compass (`|lastMagRate| < 0.1`), and disagreement > `MAG_REST_HOLD_BAND` (0.1 rad) → `alpha = 0`, a hard veto.
- **Bounded at-rest step**: `restStep = min(|innov|·alpha, MAG_REST_MAX_STEP)·sign(innov)`, cap 0.35 rad (~20°) per call.
- **Roaming-compass hold**: quiet gyro + non-static compass (`|lastMagRate| > 0.1`) + disagreement > 0.1 rad → hold ψ (interference, not rotation).
- **At-rest wander low-pass** (field log 2026-12-02): on a phone lying still the compass steps 1–5° every ~0.6 s (10° range in 6 min) while GPS is exactly stationary and the gyro is quiet. The roaming hold misses it (each step's innovation is under the 5.7° band) and the rest blend would copy every step. While at rest + GPS stationary + quiet gyro, the blend is fed a low-passed bearing (`MAG_REST_WANDER_TAU_S` = 15 s) as long as the compass keeps moving (`|Δ| > MAG_REST_STABLE_STEP` = 0.86°). Once the compass has been quiet for `MAG_REST_STABLE_HOLD_S` = 5 s the raw bearing is used again (a stable offset is a real reference), and a raw-vs-filtered jump > `MAG_REST_WANDER_SNAP` = 28.6° snaps the filter so a genuine re-orientation is never smeared. Log replay: heading range 10.4° → 2.4°.
- **Mag course veto** (new): with a fresh fix (≤ `MAG_COURSE_VETO_FRESH_S` = 2.0 s) and `lastGpsSpeed > GPS_REANCHOR_MIN_V` (0.6 m/s), if the compass target disagrees with the cached Doppler direction by > `MAG_COURSE_VETO_ANG` (1.5 rad ≈ 90°), skip the update (before the init snap). Breaks the self-consistent mag↔ψ loop; see [[concepts/low-speed-heading-corruption]].
- **Latch guard** (new): in `updateGps`, `lastMovingPsi` is seeded only when the Doppler direction agrees with ψ within `MAG_LATCH_ANG_MAX` (1.05 rad ≈ 60°). A corrupted heading must never become the at-rest prior.

## Why the gates are orthogonal

Each guard keys on a different signature - compass rate vs gyro, static compass + recent road heading, roaming compass + quiet gyro, compass wander vs a quiet stationary IMU, Doppler vs compass while moving - so genuine phone re-orientation passes at least one path while corrupt samples are rejected.

## Related

- [[concepts/gps-fusion-pipeline]] · [[concepts/stillness-zupt-zaru]] · [[sources/field-log-2026-11-28]]
