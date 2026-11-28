# Agent Guide

Zero-runtime-dependency TypeScript square-root EKF for IMU+GPS fusion (2D CTRA). Public entry `src/sr-ekf.ts`; supporting modules by concern in `src/`; `tsc` emits to `dist/`.

## Commands

- `npm ci` — reproducible install.
- `npm test` — full Vitest suite; one file: `npx vitest run tests/<name>.test.ts`.
- `npm run build` — type-check and emit `dist/` (build output is not the source of truth).
- `npm run benchmark` — local-only: `vitest.benchmark.ts` and `tests/benchmark.bench.ts` are gitignored; not part of `npm test` or CI.
- No lint/formatter script. CI runs `npm ci` + `npm test` on Node 18/20/22.

## Rules

- Keep `predict()`/`applyZupt()`/`magUpdateSingle()` allocation-free (preallocated scratch buffers, never `new`) and preserve the fixed-size `Float64Array` matrices.
- Keep the 8-state order, angle wrapping, and `P = S·Sᵀ` / QR invariants unless the API and tests change together.
- No `Date.now()` or `Math.random()` in `src/` — the filter is deterministic; all timestamps are explicit parameters.
- Put tuning constants in `src/heuristics.ts` as named, unit-testable values — not inline magic numbers.
- Algorithm changes: add a focused test that fails before the fix, then run `npm test` and `npm run build`; run `npm run benchmark` when touching `predict()`.
- Update `README.md` when public behavior or configuration changes.

## Docs

- `README.md` — public API and usage.
- `.opencode/wiki/index.md` — architecture deep-dives: state/CTRA conventions, square-root QR, GPS pipeline, magnetometer authority, ZUPT, coasting, adaptive tuning, low-speed heading failures, test inventory.

Trust `package.json`, `tsconfig.json`, the Vitest configs, and CI for commands.

