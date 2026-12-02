---
title: Wiki Log
tags: [log]
sourceRefs: [workspace:AGENTS.md]
lastReviewed: 2026-11-28
---

# Wiki Log

## [2026-11-28] seed | initial wiki from AGENTS.md spec

Migrated the full SR-EKF technical spec out of `AGENTS.md` (which is now a compact agent guide) into focused pages: state/CTRA, square-root QR, GPS pipeline, magnetometer authority, stillness/ZUPT, coasting, adaptive tuning, frame alignment, testing.

## [2026-11-28] ingest | low-speed heading corruption + mag course veto

Added [[concepts/low-speed-heading-corruption]] and [[sources/field-log-2026-11-28]] documenting the field-log failure chain (disturbed compass at creep speed → ~60°/call drag → 30 s lock-in → 115° rest-exit snap) and the two new guards: `MAG_COURSE_VETO_*` and `MAG_LATCH_ANG_MAX`.

## [2026-11-28] update | removed `conductor/` planning docs

Deleted the untracked `conductor/` planning directory and its `.gitignore` entry; dropped the `conductor/` pointer from `AGENTS.md`. Executable sources (`package.json`, `tsconfig.json`, Vitest configs, CI) remain the command reference.

## [2026-12-02] ingest | at-rest compass wander low-pass

On-device debug session with the phone on a table: compass steps 1–5° every ~0.6 s at HIGH accuracy, GPS exactly stationary, gyro quiet; ψ copied the steps (10.4° range / 6 min). Added `MAG_REST_STABLE_STEP`, `MAG_REST_STABLE_HOLD_S`, `MAG_REST_WANDER_TAU_S`, `MAG_REST_WANDER_SNAP` and an EMA target for the at-rest blend; log replay reduces the heading range to 2.4°. The EMA reference is kept across brief gyro spikes (only a stop/start or a settled compass resets it) and snaps only beyond 28.6°, so a 16° compass jump on a still phone is smoothed, not followed. On-device (4.4 min on a table): after the initial settle the heading stayed within 0.72–1.6° while the compass wandered 11–13.6°. Regression suite `tests/mag-rest-wander.test.ts`.

