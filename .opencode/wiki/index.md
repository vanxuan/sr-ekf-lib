---
title: Project Wiki Index
tags: [index]
sourceRefs: [workspace:README.md, workspace:package.json]
lastReviewed: 2026-11-28
---

# sr-ekf Project Wiki

Persistent knowledge for the `sr-ekf` square-root EKF library. Start here; each page is one concept or entity.

## Entities

- [[entities/srekf]] — the `SrEkf` class: public API, configuration, determinism, allocation rules.

## Concepts

- [[concepts/state-and-ctra-model]] — 8-state vector, sign conventions, CTRA prediction, Jacobians.
- [[concepts/square-root-qr-filter]] — `P = S·Sᵀ`, QR predict/update, invariants, safeguards.
- [[concepts/gps-fusion-pipeline]] — GPS measurement model, gating, outlier guards, re-anchor, rewind, resets.
- [[concepts/magnetometer-heading-authority]] — speed-gated mag/GPS authority and every compass guard.
- [[concepts/stillness-zupt-zaru]] — fused motionStillness, ZUPT, ZARU, velocity-noise inflation.
- [[concepts/coasting-and-gps-denied]] — coast recovery, tunnel dead reckoning, barometric speed.
- [[concepts/adaptive-tuning]] — IMU-energy process-noise scaling, robust M-estimation, adaptive R.
- [[concepts/frame-alignment]] — device-to-ENU rotation and bias-reset rules.
- [[concepts/low-speed-heading-corruption]] — field-log failure mode: disturbed compass at creep speed, and the course veto that fixes it.
- [[concepts/testing-and-validation]] — commands, suite inventory, determinism, benchmarks.

## Sources

- [[sources/field-log-2026-11-28]] — telemetry analysis behind the low-speed heading fix.
