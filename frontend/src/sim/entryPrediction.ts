/**
 * Observatory-only Entry Interface (`121.92 km`) trajectory forecast under Earth–Moon 3-body gravity.
 *
 * Strictly read-only display telemetry for the observatory UI / event log (vacuum perigee, entry
 * gamma, post-separation ETA). Neither the flight computers nor the scripted crew (`src/crew/`)
 * can import or consult this forecast for flight decisions.
 */

import {
  CM_REENTRY_SPEC,
  DEFAULT_PERTURBATIONS,
  EARTH_MU,
  EARTH_OMEGA,
  EARTH_RADIUS,
  RAD_TO_DEG,
  type PerturbationConfig,
  type Vec3,
} from "../contracts";
import {
  clamp,
  computeCislunarGravityEci,
  getMoonStateEci,
  rk4CombineVec3,
  vecAddScaled,
  vecCross,
  vecDistance,
  vecDot,
  vecNorm,
  vecSub,
} from "../physics";

const EARTH_OMEGA_VEC_ECI: Vec3 = [0, 0, EARTH_OMEGA];
const EI_RADIUS_M = EARTH_RADIUS + CM_REENTRY_SPEC.entryInterfaceAltM;

function isFiniteVec3(v: Vec3): boolean {
  return Number.isFinite(v[0]) && Number.isFinite(v[1]) && Number.isFinite(v[2]);
}

function finiteOr(value: number, fallback: number): number {
  return Number.isFinite(value) ? value : fallback;
}

function finiteNonNeg(value: number): number {
  return Number.isFinite(value) && value > 0 ? value : 0;
}

function rk4Step3BodyEci(
  pos: Vec3,
  vel: Vec3,
  t: number,
  h: number,
  pert: Pick<PerturbationConfig, "j2Gravity">
): { readonly pos: Vec3; readonly vel: Vec3 } {
  const halfH = 0.5 * h;

  const a1 = computeCislunarGravityEci(pos, t, pert);
  const p2 = vecAddScaled(pos, vel, halfH);
  const v2 = vecAddScaled(vel, a1, halfH);
  const a2 = computeCislunarGravityEci(p2, t + halfH, pert);

  const p3 = vecAddScaled(pos, v2, halfH);
  const v3 = vecAddScaled(vel, a2, halfH);
  const a3 = computeCislunarGravityEci(p3, t + halfH, pert);

  const p4 = vecAddScaled(pos, v3, h);
  const v4 = vecAddScaled(vel, a3, h);
  const a4 = computeCislunarGravityEci(p4, t + h, pert);

  return {
    pos: rk4CombineVec3(pos, vel, v2, v3, v4, h),
    vel: rk4CombineVec3(vel, a1, a2, a3, a4, h),
  };
}

/** Predicted Earth Entry Interface (`121.92 km`) & vacuum perigee arrival metrics. */
export interface EntryInterfacePrediction {
  readonly reachesEntryInterface: boolean;
  readonly entryTimeSec: number | null;
  readonly timeToEntrySec: number | null;
  readonly entryPosEciM: Vec3 | null;
  readonly entryVelEciMps: Vec3 | null;
  /** Inertial Earth-centered speed at Entry Interface (`~11,030 m/s`, m / s). */
  readonly entrySpeedMps: number | null;
  /** Inertial flight-path angle at Entry Interface (`~-6.48 deg`, negative descending). */
  readonly entryGammaDeg: number | null;
  /** Earth-relative speed at Entry Interface (`~10,600 m/s`, m / s). */
  readonly entryRelSpeedMps: number | null;
  /** Earth-relative flight-path angle at Entry Interface (deg, negative descending). */
  readonly entryRelGammaDeg: number | null;
  /** Vacuum Earth perigee altitude (`r_p - EARTH_RADIUS`, m). */
  readonly vacuumPerigeeAltM: number;
  /** Mission time of vacuum Earth perigee (s). */
  readonly vacuumPerigeeTimeSec: number;
  /** True when Earth arrival angular momentum is prograde (`h_earth · LUNAR_EQUATOR_FRAME.basisZ > 0`). */
  readonly isProgradeEarthArrival: boolean;
}

function computeFlightPathAngleDeg(posEci: Vec3, velEci: Vec3): number {
  const r = vecNorm(posEci);
  const v = vecNorm(velEci);
  if (r < 1e-3 || v < 1e-3) return 0;
  return Math.asin(clamp(vecDot(posEci, velEci) / (r * v), -1, 1)) * RAD_TO_DEG;
}

function computeOsculatingEarthPerigeeAltM(posEci: Vec3, velEci: Vec3): number {
  const r = vecNorm(posEci);
  const v = vecNorm(velEci);
  if (r < 1e3) return -EARTH_RADIUS;
  const eps = 0.5 * v * v - EARTH_MU / r;
  const h = vecNorm(vecCross(posEci, velEci));
  const e2 = Math.max(0, 1 + (2 * eps * h * h) / (EARTH_MU * EARTH_MU));
  const e = Math.sqrt(e2);
  const p = (h * h) / EARTH_MU;
  const rp = p / Math.max(1e-9, 1 + e);
  return rp - EARTH_RADIUS;
}

/**
 * Propagate an ECI state forward under Earth–Moon 3-body gravity up to `maxHorizonSec`
 * to predict Entry Interface (`121.92 km`) arrival time, velocity, flight-path angle,
 * and Earth vacuum perigee altitude.
 */
export function predictEntryInterfaceEci(
  posEciM: Vec3,
  velEciMps: Vec3,
  tSec: number,
  maxHorizonSec: number = 84 * 3600,
  perturbations: Pick<PerturbationConfig, "j2Gravity"> = DEFAULT_PERTURBATIONS
): EntryInterfacePrediction {
  const safeT0 = finiteOr(tSec, 0);
  const safeHorizon = clamp(finiteNonNeg(maxHorizonSec), 1, 160 * 3600);
  if (!isFiniteVec3(posEciM) || !isFiniteVec3(velEciMps) || vecNorm(posEciM) < 1e5) {
    return {
      reachesEntryInterface: false,
      entryTimeSec: null,
      timeToEntrySec: null,
      entryPosEciM: null,
      entryVelEciMps: null,
      entrySpeedMps: null,
      entryGammaDeg: null,
      entryRelSpeedMps: null,
      entryRelGammaDeg: null,
      vacuumPerigeeAltM: Number.POSITIVE_INFINITY,
      vacuumPerigeeTimeSec: safeT0,
      isProgradeEarthArrival: false,
    };
  }

  let pos = posEciM;
  let vel = velEciMps;
  let t = safeT0;
  const tEnd = safeT0 + safeHorizon;

  let minEarthR = vecNorm(pos);
  let minState = { pos, vel, t };
  let prevR = minEarthR;
  let prevState = { pos, vel, t };
  let entryCross: { pos: Vec3; vel: Vec3; t: number } | null = null;

  if (minEarthR <= EI_RADIUS_M && vecDot(pos, vel) < 0) {
    entryCross = { pos, vel, t };
  }

  const maxSteps = 2_400;
  for (let step = 0; step < maxSteps && t < tEnd; step++) {
    const rE = vecNorm(pos);
    const rM = vecDistance(pos, getMoonStateEci(t).positionEciM);

    let h =
      rE < 8_000_000
        ? 4.0
        : rE < 20_000_000
          ? 20.0
          : rE < 60_000_000
            ? 90.0
            : rM < 6_000_000
              ? 15.0
              : rM < 25_000_000
                ? 60.0
                : 300.0;
    if (t + h > tEnd) h = tEnd - t;
    if (h <= 1e-6) break;

    const next = rk4Step3BodyEci(pos, vel, t, h, perturbations);
    const nextT = t + h;
    const nextR = vecNorm(next.pos);

    if (!entryCross && rE > EI_RADIUS_M && nextR <= EI_RADIUS_M) {
      let lo = 0;
      let hi = h;
      let crossState = { pos: next.pos, vel: next.vel, t: nextT };
      for (let b = 0; b < 22; b++) {
        const mid = 0.5 * (lo + hi);
        const sMid = rk4Step3BodyEci(pos, vel, t, mid, perturbations);
        if (vecNorm(sMid.pos) > EI_RADIUS_M) {
          lo = mid;
        } else {
          hi = mid;
          crossState = { pos: sMid.pos, vel: sMid.vel, t: t + mid };
        }
      }
      entryCross = crossState;
    }

    if (nextR < minEarthR) {
      minEarthR = nextR;
      minState = { pos: next.pos, vel: next.vel, t: nextT };
    }

    if (nextR < EARTH_RADIUS * 0.85) {
      minEarthR = nextR;
      minState = { pos: next.pos, vel: next.vel, t: nextT };
      break;
    }
    if (entryCross && nextR < EARTH_RADIUS) {
      break;
    }
    if (step >= 3 && rE < prevR && nextR > rE && rE < 200_000_000) {
      let fPos = prevState.pos;
      let fVel = prevState.vel;
      let fT = prevState.t;
      const span = Math.max(0.5, nextT - prevState.t);
      const subH = Math.max(0.25, span / 32);
      while (fT < nextT + 1e-6) {
        const dtF = Math.min(subH, nextT - fT);
        if (dtF <= 1e-6) break;
        const s = rk4Step3BodyEci(fPos, fVel, fT, dtF, perturbations);
        const sT = fT + dtF;
        const sR = vecNorm(s.pos);
        if (sR < minEarthR) {
          minEarthR = sR;
          minState = { pos: s.pos, vel: s.vel, t: sT };
        }
        fPos = s.pos;
        fVel = s.vel;
        fT = sT;
      }
      break;
    }

    prevR = rE;
    prevState = { pos, vel, t };
    pos = next.pos;
    vel = next.vel;
    t = nextT;
  }

  const refState = entryCross ?? minState;
  const hEarth = vecCross(refState.pos, refState.vel);
  const isProgradeEarthArrival = hEarth[2] > 0;

  const vacuumPerigeeAltM = entryCross
    ? computeOsculatingEarthPerigeeAltM(entryCross.pos, entryCross.vel)
    : minEarthR - EARTH_RADIUS;

  if (!entryCross) {
    return {
      reachesEntryInterface: false,
      entryTimeSec: null,
      timeToEntrySec: null,
      entryPosEciM: null,
      entryVelEciMps: null,
      entrySpeedMps: null,
      entryGammaDeg: null,
      entryRelSpeedMps: null,
      entryRelGammaDeg: null,
      vacuumPerigeeAltM,
      vacuumPerigeeTimeSec: minState.t,
      isProgradeEarthArrival,
    };
  }

  const entrySpeedMps = vecNorm(entryCross.vel);
  const entryGammaDeg = computeFlightPathAngleDeg(entryCross.pos, entryCross.vel);
  const entryRelVel = vecSub(entryCross.vel, vecCross(EARTH_OMEGA_VEC_ECI, entryCross.pos));
  const entryRelSpeedMps = vecNorm(entryRelVel);
  const entryRelGammaDeg = computeFlightPathAngleDeg(entryCross.pos, entryRelVel);
  const rMag = Math.max(1, vecNorm(entryCross.pos));
  const rDot = vecDot(entryCross.pos, entryCross.vel) / rMag;
  const rDdot = Math.max(
    0.5,
    (entrySpeedMps * entrySpeedMps - rDot * rDot) / rMag - EARTH_MU / (rMag * rMag)
  );
  const vacuumPerigeeTimeSec = entryCross.t + Math.max(0, -rDot / rDdot);

  return {
    reachesEntryInterface: true,
    entryTimeSec: entryCross.t,
    timeToEntrySec: Math.max(0, entryCross.t - safeT0),
    entryPosEciM: entryCross.pos,
    entryVelEciMps: entryCross.vel,
    entrySpeedMps,
    entryGammaDeg,
    entryRelSpeedMps,
    entryRelGammaDeg,
    vacuumPerigeeAltM,
    vacuumPerigeeTimeSec,
    isProgradeEarthArrival,
  };
}
