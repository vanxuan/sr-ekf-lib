---
title: Frame Alignment
tags: [concept, orientation, imu]
sourceRefs: [workspace:src/sr-ekf.ts]
lastReviewed: 2026-11-28
---

# Frame Alignment

`setOrientation(azimuth, pitch, roll)` sets the device→ENU rotation using the W3C Z-X-Y sequence: pitch about X (front-to-back), roll about Y (left-to-right), azimuth clockwise-positive about Z.

- With orientation active a **6-axis IMU is mandatory** — omitting `az` in `predict()` throws `Error("6-axis IMU required when device orientation is set")`. This guards against gravity leaking into the horizontal accelerations.
- Bias reset (`a_bias_x`, `g_bias_z` → 0 with fresh covariance) fires only when the device rotates **relative to the vehicle** — `(trace−1)/2 < 0.996` (>5° in the device-to-vehicle frame across a `setOrientation()` call). Vehicle turns therefore cannot destroy learned biases.
- Orientation angles are stored with each latency-buffer entry so replay reconstructs the historical rotation matrix.

## Related

- [[concepts/state-and-ctra-model]] · [[concepts/square-root-qr-filter]]
