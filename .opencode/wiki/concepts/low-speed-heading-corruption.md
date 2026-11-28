---
title: Low-Speed Heading Corruption
tags: [concept, heading, magnetometer, failure-mode]
sourceRefs: [workspace:src/sr-ekf.ts, workspace:src/heuristics.ts, workspace:tests/mag-course-veto.test.ts]
lastReviewed: 2026-11-28
---

# Low-Speed Heading Corruption

Failure mode found in the 2026-11-28 field log ([[sources/field-log-2026-11-28]]): at creep speed a disturbed compass replaced a GPS-validated heading, persisted ~30 s, then got corrected by a violent 115° snap.

## Mechanism (three stages)

1. **Corruption (~1 s).** With a correct, GPS-validated heading (ψ≈181°, course 179°) the compass was ~130° off. It was initially rejected, but the lockout-recovery covariance inflation — which assumes "ψ drifted, the compass is right" — reopened the gate to ~150° after 10 rejections. The moving-path mag Kalman gain then applied ~60°/call with no step cap (ψ 181°→298° in ~1 s at 1.3 m/s).
2. **Lock-in (~30 s).** The mag gate compares the compass against ψ itself, and at creep speed the mag *owns* ψ (trust 0.6–0.9). Once ψ ≈ compass, the innovation is ~0 and the gate passes forever. GPS velocity direction is too weak at ~1 m/s (heading gain ∝ v) to resist, and the low-speed "Doppler opposes heading" guard even multiplied `velR` ×4 against the *correct* Doppler. Meanwhile `lastMovingPsi` latched the corrupted ψ (gpsSpeed 0.99 > 0.5 seed threshold), so `MAG_REST_HOLD_BAND` defended the wrong heading during the following stop.
3. **Snap (~1 s).** At rest-exit, when GPS speed crossed 2.5 m/s, the rest-exit re-snap re-derived ψ from Doppler in one uncapped 115° jump (ψ 155.6° → −89.0°).

## Fixes

- **Mag course veto** — while a fresh fix (≤ 2 s) confirms motion above the 0.6 m/s course-reliability floor, skip the mag update when the compass disagrees with the Doppler direction by > 90°. This is the independent reference the gate lacked. It fails open when GPS is stale or not confirming motion, so at-rest/coasting behaviour is unchanged.
- **Latch guard** — seed `lastMovingPsi` only when the Doppler direction agrees with ψ within 60°.

Constants live in `src/heuristics.ts`: `MAG_COURSE_VETO_ANG`, `MAG_COURSE_VETO_FRESH_S`, `MAG_LATCH_ANG_MAX`.

## Validation

- Against the log: veto would engage in **41/41** moving records of the corruption window and would block 1,077 creep-band mag updates; it is a no-op above 2.5 m/s where trust already skips mag.
- Regression suite `tests/mag-course-veto.test.ts` (4 tests): 3 fail on the pre-fix code, all pass after.
- The rest-exit re-snap remains as a last-resort corrector; the veto prevents errors from reaching it.

## Related

- [[concepts/magnetometer-heading-authority]] · [[concepts/gps-fusion-pipeline]] · [[concepts/testing-and-validation]]
