---
title: Testing and Validation
tags: [concept, testing, ci, benchmarks]
sourceRefs: [workspace:package.json, workspace:vitest.config.ts, workspace:vitest.benchmark.ts, workspace:.github/workflows/ci.yml, workspace:tests]
lastReviewed: 2026-11-28
---

# Testing and Validation

## Commands

```bash
npm ci                                  # reproducible install
npm test                                # full suite (vitest run)
npx vitest run tests/<name>.test.ts     # one file
npm run build                           # tsc → dist/ (type-check + emit)
npm run benchmark                       # vitest.benchmark.ts, separate from npm test
```

No lint/formatter script exists. CI runs `npm ci` + `npm test` on Node 18, 20, and 22.

## Suite inventory (145 tests)

| File | Focus |
|---|---|
| `tests/sr-ekf.test.ts` (94) | Behaviour: bias learning, stillness, mag authority, U-turn, rest-exit, jump protection, rewind, etc. |
| `tests/qr-verification.test.ts` (9) | Numerical QR/Cholesky invariants. |
| `tests/spd-property.test.ts` (5) | Symmetric positive-definiteness of `P`. |
| `tests/math.test.ts` (6) | Matrix primitives, angle wrapping. |
| `tests/ctra.test.ts` (7) | Prediction kinematics/Jacobians. |
| `tests/diagnostics.test.ts` (8) | Diagnostic fields. |
| `tests/ring-buf.test.ts` (8) | Latency ring buffer. |
| `tests/mag-course-veto.test.ts` (4) | Low-speed compass corruption regression ([[concepts/low-speed-heading-corruption]]). |
| `tests/mag-rest-wander.test.ts` (4) | At-rest compass wander smoothing and stable-offset adoption. |

## Conventions

- Simulations are deterministic; the library never calls `Date.now()` or `Math.random()`. Tests may inject synthetic jitter/noise, but the filter itself must stay deterministic.
- Numerical invariants (`P` symmetric PD, lower-triangular `S`, positive diagonal) are as important as behavioural assertions. `tests/spd-property.test.ts` and `tests/qr-verification.test.ts` are the guard rails.
- When changing filter math, add a focused test that fails before the fix (verify by stashing `src/`), then run `npm test` and `npm run build`. Use `npm run benchmark` when touching `predict()`.

## Related

- [[concepts/square-root-qr-filter]] · [[sources/field-log-2026-11-28]]
