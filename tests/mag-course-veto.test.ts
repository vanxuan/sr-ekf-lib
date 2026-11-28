import { describe, it, expect } from 'vitest'
import { SrEkf } from '../src/sr-ekf'

/**
 * Regression tests for the low-speed heading corruption seen in
 * srekfnav_logs_2026-11-28_17-01-07.json:
 *
 * While GPS confirms creep-speed motion (0.6–2.5 m/s) the magnetometer keeps
 * non-trivial trust (1 − v/2.5) and its innovation gate compares the compass
 * against ψ itself — which the mag already owns in that band. A compass
 * disturbed by ~130° first got rejected, then the lockout-recovery covariance
 * inflation reopened the gate and the un-capped moving-path gain yanked ψ
 * onto the corrupted bearing (~60°/call, 181°→298° in ~1 s). The corrupted
 * heading then persisted ~30 s of creep (GPS velocity direction too weak at
 * 1 m/s to resist, lastMovingPsi latching the corrupted ψ) until the
 * rest-exit snap corrected it in one violent 115° jump.
 *
 * Fix: skip mag updates whenever a fresh GPS fix above GPS_REANCHOR_MIN_V
 * shows a Doppler direction contradicting the compass by > MAG_COURSE_VETO_ANG
 * (the "mag course veto"), and never latch lastMovingPsi from a ψ the Doppler
 * direction contradicts (the "latch guard").
 */

const DT = 0.02
const CREEP_V = 1.3 // m/s — inside the mag-trust band, above the 0.6 course floor
const CORRUPT_BEARING = (180 * Math.PI) / 180 // compass 180° off the true eastward heading

/** Drive east at CREEP_V with 1 Hz GPS fixes and a compass sampled at magHz. */
function driveCreep(
  ekf: SrEkf,
  tStart: number,
  durationS: number,
  bearing: number,
  magHz = 5,
): number {
  let t = tStart
  let lastGps = -Infinity
  const gpsEvery = Math.round(1 / DT) // 1 Hz
  const magEvery = Math.max(1, Math.round(1 / (magHz * DT)))
  let i = 0
  for (; t < tStart + durationS; t += DT, i++) {
    const ts = Math.round(t * 1000)
    ekf.predict(0, 0, 0, DT, ts)
    if (i % magEvery === 0) ekf.updateMag(bearing, ts)
    if (i % gpsEvery === 0) {
      lastGps = ts
      ekf.updateGps(CREEP_V * t, 0, CREEP_V, 0, ts, 5)
    }
  }
  void lastGps
  return t
}

function wrapPi(a: number): number {
  return Math.abs(((a + Math.PI) % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI) - Math.PI)
}

describe('mag course veto (low-speed heading corruption)', () => {
  it('must not drag a GPS-validated heading onto a disturbed compass during creep', () => {
    // Field-log replay: correct eastward heading established at speed, then a
    // compass ~130° off while creeping at 1.3 m/s. Pre-fix, ψ converged to the
    // corrupt bearing within ~1 s (59°+30°+28° steps).
    const ekf = new SrEkf({ measurementNoise: { position: 3.0, velocity: 0.5, heading: 0.1 } })
    ekf.reset(0, 0, 5, 0)
    // Phase 1: 3s at 5 m/s — GPS owns ψ, heading locked east.
    let t = driveCreep(ekf, 0, 3, 0, 0) // no mag at speed (trust=0 anyway)
    void t
    // Phase 2: creep at 1.3 m/s with a compass 130° off the true heading.
    const corrupt = (130 * Math.PI) / 180
    driveCreep(ekf, 3, 10, corrupt)
    const s = ekf.getState()
    // ψ must stay within 30° of the true (east) heading — the corrupt compass
    // may not own ψ while GPS Doppler contradicts it by >90°.
    expect(wrapPi(s.psi)).toBeLessThan(0.52)
  })

  it('must not latch a mag-corrupted ψ as the at-rest heading prior', () => {
    // Latch guard regression: during creep with a disturbed compass the old
    // code latched lastMovingPsi = corrupted ψ (gpsSpeed 0.99 > 0.5 seed
    // threshold), so the MAG_REST_HOLD_BAND then defended the corrupted
    // bearing for the whole subsequent stop.
    const ekf = new SrEkf({ measurementNoise: { position: 3.0, velocity: 0.5, heading: 0.1 } })
    ekf.reset(0, 0, 5, 0)
    driveCreep(ekf, 0, 3, 0, 0)
    // Corrupt-compass creep — ψ must survive this (veto), and the latch must
    // refuse to capture ψ as "GPS-validated" while the Doppler contradicts it.
    // Simulate a ψ that IS corrupted (as if pre-veto code ran) by feeding a
    // wrong compass at rest-trust… instead, verify behaviorally: stop with the
    // corrupt compass. The rest-hold prior must reference the TRUE heading, so
    // ψ stays near east through the stop.
    driveCreep(ekf, 3, 6, CORRUPT_BEARING)
    // Decelerate to a stop, GPS reports stationary fixes.
    let t = 9
    let i = 0
    for (; t < 25; t += 0.2, i++) {
      const ts = Math.round(t * 1000)
      ekf.predict(0, 0, 0, 0.2, ts)
      ekf.updateMag(CORRUPT_BEARING, ts)
      ekf.updateGps(CREEP_V * 9, 0, 0, 0, ts, 5)
    }
    const s = ekf.getState()
    expect(Math.abs(s.v)).toBeLessThan(0.5) // precondition: at rest
    // ψ must still be near east, not dragged to the corrupt 180° bearing.
    expect(wrapPi(s.psi)).toBeLessThan(0.52)
  })

  it('keeps mag heading learning at creep speed when the compass agrees with Doppler', () => {
    // Control: a good compass must keep working in the creep band — the veto
    // only fires on ≥90° compass-vs-Doppler disagreement.
    const ekf = new SrEkf({ measurementNoise: { position: 3.0, velocity: 0.5, heading: 0.1 } })
    ekf.reset(0, 0, 5, 0)
    driveCreep(ekf, 0, 3, 0, 0)
    // Creep with a compass 10° off the Doppler direction (east): the veto must
    // not fire and heading must stay at the Doppler/compass consensus.
    const target = (10 * Math.PI) / 180
    driveCreep(ekf, 3, 8, target)
    const s = ekf.getState()
    expect(wrapPi(s.psi)).toBeLessThan(0.2)
  })

  it('re-engages the mag once the disturbed compass recovers', () => {
    const ekf = new SrEkf({ measurementNoise: { position: 3.0, velocity: 0.5, heading: 0.1 } })
    ekf.reset(0, 0, 5, 0)
    driveCreep(ekf, 0, 3, 0, 0)
    driveCreep(ekf, 3, 6, CORRUPT_BEARING) // veto active
    // Compass recovers to true (east) → veto lifts → mag keeps confirming.
    driveCreep(ekf, 9, 4, 0.05)
    const s = ekf.getState()
    expect(wrapPi(s.psi - 0.05)).toBeLessThan(0.1)
  })
})
