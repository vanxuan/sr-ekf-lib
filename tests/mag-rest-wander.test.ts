import { describe, it, expect } from 'vitest'
import { SrEkf } from '../src/sr-ekf'
import { MAG_REST_STABLE_HOLD_S } from '../src/heuristics'

const wrap = (a: number) => {
  while (a > Math.PI) a -= 2 * Math.PI
  while (a < -Math.PI) a += 2 * Math.PI
  return a
}

function stationaryEkf() {
  const ekf = new SrEkf({ measurementNoise: { position: 3.0, velocity: 0.5, heading: 0.1 } })
  ekf.reset(0, 0, 0, 0)
  ekf.updateGps(0, 0, 0, 0, 0, 5) // stationary init: GPS confirms v=0
  return ekf
}

describe('at-rest compass wander', () => {
  it('smooths compass step noise while the device is still', () => {
    // Field signature (phone on a table, 2026-12-02): the compass steps 1-5°
    // every ~0.6 s while the gyro and accelerometer show a perfectly still
    // device. Before the wander low-pass, ψ followed every step (measured range
    // ~9.5°); the wobble must be filtered down to a couple of degrees.
    const ekf = stationaryEkf()
    const dt = 0.2
    let t = 0
    let maxDev = 0
    for (let i = 0; i < 300; i++) {
      t += dt * 1000
      ekf.predict(0, 0, 0, dt, t)
      const bearing = 0.105 * Math.sin(i * 0.35) // ±6° steps, zero mean
      ekf.updateMag(bearing, t)
      maxDev = Math.max(maxDev, Math.abs(wrap(ekf.getState().psi)))
    }
    expect(maxDev).toBeLessThan(0.05) // < ~2.9°; pre-fix it tracks the full ±6°
  })

  it('still absorbs a stable compass offset once the compass has settled', () => {
    // The low-pass must release when the bearing stops moving: a stable 11.5°
    // offset is a real heading reference, not interference.
    const ekf = stationaryEkf()
    const dt = 0.2
    let t = 0
    // Warm-up at 0 so the init snap is spent (ψ and its covariance are learned).
    for (let i = 0; i < 10; i++) {
      t += dt * 1000
      ekf.predict(0, 0, 0, dt, t)
      ekf.updateMag(0, t)
    }
    const offset = 0.2 // rad (~11.5°)
    for (let i = 0; i < 40; i++) {
      t += dt * 1000
      ekf.predict(0, 0, 0, dt, t)
      ekf.updateMag(offset, t)
    }
    // > MAG_REST_STABLE_HOLD_S with a constant bearing: the raw compass is used
    // and ψ must converge to it.
    expect(t / 1000).toBeGreaterThan(MAG_REST_STABLE_HOLD_S)
    expect(Math.abs(wrap(ekf.getState().psi - offset))).toBeLessThan(0.05)
  })

  it('follows a slowly accumulated re-orientation', () => {
    // A real re-orientation can arrive slower than the 0.1 rad/s rate guard,
    // which then ignores it. The low-pass must keep following the accumulated
    // bearing instead of freezing ψ permanently.
    const ekf = stationaryEkf()
    let t = 0
    let bearing = 0
    for (let i = 0; i < 10; i++) {
      t += 200
      ekf.predict(0, 0, 0, 0.2, t)
      ekf.updateMag(0, t)
    }
    // 0.02 rad per 0.3 s ≈ 0.067 rad/s: below MAG_REST_STATIC_RATE.
    for (let i = 0; i < 30; i++) {
      t += 300
      bearing += 0.02
      ekf.predict(0, 0, 0, 0.3, t)
      ekf.updateMag(bearing, t)
    }
    // The low-pass lags a sustained ramp (expected), but once the bearing stops
    // moving it must settle on the new heading instead of staying frozen.
    for (let i = 0; i < 35; i++) {
      t += 300
      ekf.predict(0, 0, 0, 0.3, t)
      ekf.updateMag(bearing, t)
    }
    expect(Math.abs(wrap(ekf.getState().psi - bearing))).toBeLessThan(0.05)
  })

  it('tracks a genuine gyro rotation while the compass is still noisy', () => {
    // The low-pass keys on a quiet gyro: during a real phone rotation the gyro
    // is active, smoothing is disabled, and ψ follows the rotation (the compass
    // also moves in step with the gyro here).
    const ekf = stationaryEkf()
    const dt = 0.2
    const omega = 0.4 // rad/s, well above MAG_DRIFT_GYRO_ACTIVE
    let t = 0
    let psi = 0
    for (let i = 0; i < 25; i++) {
      t += dt * 1000
      psi += omega * dt
      ekf.predict(0, 0, omega, dt, t)
      ekf.updateMag(psi + 0.02 * Math.sin(i * 0.9), t)
    }
    expect(Math.abs(wrap(ekf.getState().psi - psi))).toBeLessThan(0.1)
  })
})
