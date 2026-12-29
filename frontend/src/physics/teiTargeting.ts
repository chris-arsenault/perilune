/**
 * Transearth trajectory prediction to the Entry Interface (EI), and the invertible
 * `EARTH_INERTIAL <-> EARTH_RECOVERY_ENU` rotating-Earth frame transforms.
 *
 * Architecture & Invariants:
 * - 100% pure float64 TypeScript with zero React or DOM dependencies.
 * - Strict SI units throughout (m, kg, s, rad, m/s, N).
 * - Zero velocity teleports or propellant refills: TEI and MCC burns are verified
 *   with real finite-thrust AJ10-137 SPS integration burning real carried propellant
 *   under full Earth-Moon 3-body gravity (`computeCislunarGravityEci`).
 * - Exact analytical inverse for `eciToRecoveryEnu <-> recoveryEnuToEci`
 *   (`< 1e-6 m`, `< 1e-9 m/s`, `< 1e-12` quaternion dot).
 */

import {
  CM_REENTRY_SPEC,
  CSM_SPEC,
  DEFAULT_PERTURBATIONS,
  DEG_TO_RAD,
  EARTH_MU,
  EARTH_OMEGA,
  EARTH_RADIUS,
  PACIFIC_RECOVERY_FRAME,
  RAD_TO_DEG,
  STANDARD_G0,
  ZERO_VEC3,
  type Mat3,
  type PerturbationConfig,
  type Quat,
  type Vec3,
} from "../contracts";
import { computeCislunarGravityEci } from "./cislunarPhysics";
import { getMoonStateEci, GREENWICH_SIDEREAL_ANGLE_AT_LIFTOFF_RAD } from "./ephemeris";
import { createGravityFrame, type GravityFrame } from "./gravity";
import { rk4CombineVec3 } from "./integrator";
import {
  clamp,
  mat3MulVec,
  mat3Transpose,
  quatConj,
  quatFromBasisEnu,
  quatMul,
  quatNormalize,
  vecAdd,
  vecAddScaled,
  vecCross,
  vecDistance,
  vecDot,
  vecNorm,
  vecNormalize,
  vecScale,
  vecSub,
} from "./vecMath";

// ---------------------------------------------------------------------------
// Constants & Domain Guards
// ---------------------------------------------------------------------------

/** Nominal Apollo 11 AJ10-137 SPS vacuum mass flow rate (kg / s). */
const SPS_MDOT_KG_S = CSM_SPEC.spsThrustVacN / (CSM_SPEC.spsIspVacSec * STANDARD_G0);

/** Effective exhaust velocity `Isp * g0` of the AJ10-137 SPS (m / s). */
const SPS_VE_MPS = CSM_SPEC.spsIspVacSec * STANDARD_G0;

/** Earth sidereal spin vector in `EARTH_INERTIAL` (rad / s). */
const EARTH_OMEGA_VEC_ECI: Vec3 = [0, 0, EARTH_OMEGA];

/** Structural dry mass of the Service Module excluding SM RCS propellants (kg). */
const SM_STRUCT_DRY_KG = CSM_SPEC.smDryMassKg - CSM_SPEC.smRcsPropellantInitialKg;

function isFiniteVec3(v: Vec3): boolean {
  return Number.isFinite(v[0]) && Number.isFinite(v[1]) && Number.isFinite(v[2]);
}

function finiteOr(value: number, fallback: number): number {
  return Number.isFinite(value) ? value : fallback;
}

function finiteNonNeg(value: number): number {
  return Number.isFinite(value) && value > 0 ? value : 0;
}

/** Solo CSM-107 dry+RCS mass after LM Ascent Stage jettison (excluding SPS propellant, kg). */
export function computeSoloCsmDryMassKg(
  smRcsPropKg: number = CSM_SPEC.smRcsPropellantInitialKg
): number {
  const safeRcs = clamp(finiteNonNeg(smRcsPropKg), 0, CSM_SPEC.smRcsPropellantInitialKg);
  return CSM_SPEC.cmDryMassKg + SM_STRUCT_DRY_KG + safeRcs;
}

// ---------------------------------------------------------------------------
// Rotating-Earth Pacific Recovery Site Frame (EARTH_INERTIAL <-> EARTH_RECOVERY_ENU)
// ---------------------------------------------------------------------------

/** Anchored Earth surface recovery frame (USS Hornet CV-12 beacon) rotating at `EARTH_OMEGA`. */
export interface RecoverySiteFrame {
  /** Planetocentric latitude of the recovery target (rad). */
  readonly latRad: number;
  /** Planetocentric ECI longitude of the recovery target at `missionTimeSec = 0` (rad). */
  readonly epochLonRad: number;
  /** Planetocentric latitude of the recovery target (deg). */
  readonly latDeg: number;
  /** Nominal Earth-fixed recovery longitude label (deg). */
  readonly lonDeg: number;
}

/** Instantaneous `EARTH_RECOVERY_ENU` tangent-frame origin & rotation basis in `EARTH_INERTIAL`. */
export interface RecoveryEnuBasisEci {
  readonly originEciM: Vec3;
  readonly eastEci: Vec3;
  readonly northEci: Vec3;
  readonly upEci: Vec3;
  /** Row-major 3x3 orthogonal matrix mapping vectors `EARTH_RECOVERY_ENU -> EARTH_INERTIAL`. */
  readonly rotMatEnuToEci: Mat3;
}

/** USS Hornet at the Apollo 11 splashdown point, `13.3167 N, 169.15 W`. */
export const PACIFIC_RECOVERY_SITE: RecoverySiteFrame = Object.freeze({
  latRad: PACIFIC_RECOVERY_FRAME.latDeg * DEG_TO_RAD,
  epochLonRad: GREENWICH_SIDEREAL_ANGLE_AT_LIFTOFF_RAD + PACIFIC_RECOVERY_FRAME.lonDeg * DEG_TO_RAD,
  latDeg: PACIFIC_RECOVERY_FRAME.latDeg,
  lonDeg: PACIFIC_RECOVERY_FRAME.lonDeg,
});

/** Gravity on the axes of the recovery frame. */
export const RECOVERY_GRAVITY_FRAME: GravityFrame = createGravityFrame({
  id: "EARTH_RECOVERY_ENU",
  bodyId: "EARTH",
  kind: "LOCAL_ENU",
  originLatDeg: PACIFIC_RECOVERY_SITE.latDeg,
  originLonDeg: PACIFIC_RECOVERY_SITE.lonDeg,
  label: "Pacific Recovery ENU (USS Hornet)",
});

/**
 * Compute the exact `EARTH_RECOVERY_ENU` origin and orthonormal basis in `EARTH_INERTIAL`
 * at mission time `tSec` accounting for sidereal Earth rotation (`EARTH_OMEGA`).
 */
export function getRecoveryEnuBasisEci(tSec: number): RecoveryEnuBasisEci {
  const t = finiteOr(tSec, 0);
  const { latRad, epochLonRad } = PACIFIC_RECOVERY_SITE;
  const lon = epochLonRad + EARTH_OMEGA * t;

  const sinLat = Math.sin(latRad);
  const cosLat = Math.cos(latRad);
  const cosLon = Math.cos(lon);
  const sinLon = Math.sin(lon);

  const eastEci: Vec3 = [-sinLon, cosLon, 0];
  const northEci: Vec3 = [-sinLat * cosLon, -sinLat * sinLon, cosLat];
  const upEci: Vec3 = [cosLat * cosLon, cosLat * sinLon, sinLat];
  const originEciM: Vec3 = [
    EARTH_RADIUS * upEci[0],
    EARTH_RADIUS * upEci[1],
    EARTH_RADIUS * upEci[2],
  ];

  const rotMatEnuToEci: Mat3 = [
    eastEci[0],
    northEci[0],
    upEci[0],
    eastEci[1],
    northEci[1],
    upEci[1],
    eastEci[2],
    northEci[2],
    upEci[2],
  ];

  return { originEciM, eastEci, northEci, upEci, rotMatEnuToEci };
}

/**
 * Exact rigid/rotating-frame transform from `EARTH_INERTIAL` (ECI) to `EARTH_RECOVERY_ENU(t)`.
 * Preserves exact physical position, surface-relative velocity (`v_rel = v_eci - omega_E x r`),
 * and unit quaternion attitude (`body -> ENU`).
 */
export function eciToRecoveryEnu(
  posEciM: Vec3,
  velEciMps: Vec3,
  attEci: Quat,
  tSec: number
): {
  readonly positionEnuM: Vec3;
  readonly velocityEnuMps: Vec3;
  readonly attitudeEnu: Quat;
} {
  const safePos: Vec3 = isFiniteVec3(posEciM) ? posEciM : [EARTH_RADIUS, 0, 0];
  const safeVel: Vec3 = isFiniteVec3(velEciMps) ? velEciMps : ZERO_VEC3;
  const basis = getRecoveryEnuBasisEci(tSec);
  const rotEciToEnu = mat3Transpose(basis.rotMatEnuToEci);

  const positionEnuM = mat3MulVec(rotEciToEnu, vecSub(safePos, basis.originEciM));
  const velCorotEci = vecSub(safeVel, vecCross(EARTH_OMEGA_VEC_ECI, safePos));
  const velocityEnuMps = mat3MulVec(rotEciToEnu, velCorotEci);
  const qEnuToEci = quatFromBasisEnu(basis.eastEci, basis.northEci, basis.upEci);
  const attitudeEnu = quatNormalize(quatMul(quatConj(qEnuToEci), quatNormalize(attEci)));

  return { positionEnuM, velocityEnuMps, attitudeEnu };
}

/**
 * Exact analytical inverse of `eciToRecoveryEnu`: converts `EARTH_RECOVERY_ENU(t)` state
 * back into `EARTH_INERTIAL` (ECI).
 */
export function recoveryEnuToEci(
  posEnuM: Vec3,
  velEnuMps: Vec3,
  attBodyToEnu: Quat,
  tSec: number
): {
  readonly positionEciM: Vec3;
  readonly velocityEciMps: Vec3;
  readonly attitudeEci: Quat;
} {
  const safePos: Vec3 = isFiniteVec3(posEnuM) ? posEnuM : ZERO_VEC3;
  const safeVel: Vec3 = isFiniteVec3(velEnuMps) ? velEnuMps : ZERO_VEC3;
  const basis = getRecoveryEnuBasisEci(tSec);

  const positionEciM = vecAdd(basis.originEciM, mat3MulVec(basis.rotMatEnuToEci, safePos));
  const velRotEci = mat3MulVec(basis.rotMatEnuToEci, safeVel);
  const velocityEciMps = vecAdd(velRotEci, vecCross(EARTH_OMEGA_VEC_ECI, positionEciM));
  const qEnuToEci = quatFromBasisEnu(basis.eastEci, basis.northEci, basis.upEci);
  const attitudeEci = quatNormalize(quatMul(qEnuToEci, quatNormalize(attBodyToEnu)));

  return { positionEciM, velocityEciMps, attitudeEci };
}

// ---------------------------------------------------------------------------
// 3-Body RK4 Propagator & Real Finite-Thrust AJ10-137 SPS Burn Simulator
// ---------------------------------------------------------------------------

function rk4Step3BodyEci(
  pos: Vec3,
  vel: Vec3,
  t: number,
  h: number,
  pert: Pick<PerturbationConfig, "j2Gravity">,
  thrustAccelFn?: (p: Vec3, v: Vec3, tEval: number) => Vec3
): { readonly pos: Vec3; readonly vel: Vec3 } {
  const halfH = 0.5 * h;

  const g1 = computeCislunarGravityEci(pos, t, pert);
  const a1 = thrustAccelFn ? vecAdd(g1, thrustAccelFn(pos, vel, t)) : g1;

  const p2 = vecAddScaled(pos, vel, halfH);
  const v2 = vecAddScaled(vel, a1, halfH);
  const g2 = computeCislunarGravityEci(p2, t + halfH, pert);
  const a2 = thrustAccelFn ? vecAdd(g2, thrustAccelFn(p2, v2, t + halfH)) : g2;

  const p3 = vecAddScaled(pos, v2, halfH);
  const v3 = vecAddScaled(vel, a2, halfH);
  const g3 = computeCislunarGravityEci(p3, t + halfH, pert);
  const a3 = thrustAccelFn ? vecAdd(g3, thrustAccelFn(p3, v3, t + halfH)) : g3;

  const p4 = vecAddScaled(pos, v3, h);
  const v4 = vecAddScaled(vel, a3, h);
  const g4 = computeCislunarGravityEci(p4, t + h, pert);
  const a4 = thrustAccelFn ? vecAdd(g4, thrustAccelFn(p4, v4, t + h)) : g4;

  return {
    pos: rk4CombineVec3(pos, vel, v2, v3, v4, h),
    vel: rk4CombineVec3(vel, a1, a2, a3, a4, h),
  };
}

/** Propagate an ECI state ballistically under 3-body gravity for `durationSec`. */
export function propagateReturn3BodyEci(
  pos0: Vec3,
  vel0: Vec3,
  t0: number,
  durationSec: number,
  pert: Pick<PerturbationConfig, "j2Gravity"> = DEFAULT_PERTURBATIONS
): { readonly pos: Vec3; readonly vel: Vec3; readonly t: number } {
  let pos: Vec3 = isFiniteVec3(pos0) ? pos0 : [EARTH_RADIUS + 200_000, 0, 0];
  let vel: Vec3 = isFiniteVec3(vel0) ? vel0 : ZERO_VEC3;
  let t = finiteOr(t0, 0);
  let rem = finiteNonNeg(durationSec);

  while (rem > 1e-9) {
    const rE = vecNorm(pos);
    const rM = vecDistance(pos, getMoonStateEci(t).positionEciM);
    const maxH =
      rM < 4_000_000
        ? 4.0
        : rM < 15_000_000
          ? 20.0
          : rE < 12_000_000
            ? 5.0
            : rE < 45_000_000
              ? 30.0
              : 180.0;
    const h = Math.min(rem, maxH);
    const next = rk4Step3BodyEci(pos, vel, t, h, pert);
    pos = next.pos;
    vel = next.vel;
    t += h;
    rem -= h;
  }

  return { pos, vel, t };
}

/** Result of a real finite-thrust AJ10-137 SPS burn integrated under 3-body gravity. */
export interface FiniteSpsBurnResult {
  readonly posEciM: Vec3;
  readonly velEciMps: Vec3;
  readonly tEndSec: number;
  readonly burnDurationSec: number;
  readonly achievedDvMps: number;
  readonly spsPropUsedKg: number;
  readonly spsPropRemainingKg: number;
}

/**
 * Simulate a real finite-thrust AJ10-137 SPS burn (`91.188 kN`, `314.5 s` Isp) burning real
 * carried `spsPropKg` on solo CSM-107 Columbia under full Earth–Moon 3-body gravity.
 *
 * When `fixedThrustDirEci` is omitted, steers prograde along Moon-relative velocity (for TEI).
 * When `fixedThrustDirEci` is provided, holds that inertial thrust unit vector (for MCC).
 */
export function simulateFiniteSpsBurnEci(
  posEci0: Vec3,
  velEci0: Vec3,
  t0: number,
  spsPropKg0: number,
  targetDvMps: number,
  smRcsPropKg: number = CSM_SPEC.smRcsPropellantInitialKg,
  pert: Pick<PerturbationConfig, "j2Gravity"> = DEFAULT_PERTURBATIONS,
  fixedThrustDirEci?: Vec3
): FiniteSpsBurnResult {
  let pos: Vec3 = isFiniteVec3(posEci0) ? posEci0 : [EARTH_RADIUS + 200_000, 0, 0];
  let vel: Vec3 = isFiniteVec3(velEci0) ? velEci0 : ZERO_VEC3;
  let t = finiteOr(t0, 0);
  const startProp = finiteNonNeg(spsPropKg0);
  let prop = startProp;
  const targetDv = finiteNonNeg(targetDvMps);
  const csmDryKg = computeSoloCsmDryMassKg(smRcsPropKg);
  const fixedDir =
    fixedThrustDirEci && isFiniteVec3(fixedThrustDirEci) && vecNorm(fixedThrustDirEci) > 1e-9
      ? vecNormalize(fixedThrustDirEci)
      : null;

  let dv = 0;
  let burnSec = 0;
  const maxStep = 1.0;

  while (dv < targetDv - 1e-6 && prop > 1e-6 && burnSec < 600) {
    const massNow = csmDryKg + prop;
    const dvRem = targetDv - dv;
    const maxPropTime = prop / SPS_MDOT_KG_S;
    const exactRemTime = (massNow / SPS_MDOT_KG_S) * (1 - Math.exp(-dvRem / SPS_VE_MPS));
    const h = Math.min(maxStep, maxPropTime, exactRemTime);
    if (h <= 1e-7) break;

    const dm = Math.min(prop, SPS_MDOT_KG_S * h);
    const massMid = massNow - 0.5 * dm;
    const accelMid = CSM_SPEC.spsThrustVacN / massMid;

    const next = rk4Step3BodyEci(pos, vel, t, h, pert, (_pEval, vEval, tEval) => {
      if (fixedDir) {
        return vecScale(fixedDir, accelMid);
      }
      const moon = getMoonStateEci(tEval);
      const vMci = vecSub(vEval, moon.velocityEciMps);
      return vecScale(vecNormalize(vMci, [1, 0, 0]), accelMid);
    });

    pos = next.pos;
    vel = next.vel;
    t += h;
    const massEnd = Math.max(csmDryKg, massNow - dm);
    dv += SPS_VE_MPS * Math.log(massNow / massEnd);
    prop = Math.max(0, prop - dm);
    burnSec += h;
  }

  return {
    posEciM: pos,
    velEciMps: vel,
    tEndSec: t,
    burnDurationSec: burnSec,
    achievedDvMps: dv,
    spsPropUsedKg: Math.max(0, startProp - prop),
    spsPropRemainingKg: prop,
  };
}

// ---------------------------------------------------------------------------
// Entry Interface Prediction (3-Body Propagator)
// ---------------------------------------------------------------------------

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

const EI_RADIUS_M = EARTH_RADIUS + CM_REENTRY_SPEC.entryInterfaceAltM;

function computeFlightPathAngleDeg(posEci: Vec3, velEci: Vec3): number {
  const r = vecNorm(posEci);
  const v = vecNorm(velEci);
  if (r < 1e-3 || v < 1e-3) return 0;
  return Math.asin(clamp(vecDot(posEci, velEci) / (r * v), -1, 1)) * RAD_TO_DEG;
}

/**
 * Compute osculating vacuum Earth perigee radius (m) from a close-to-Earth ECI state.
 */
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

  // Immediate check if already at or below EI descending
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

    // Detect downward crossing of 121.92 km Entry Interface and bisect cleanly to < 1 ms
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

    // Stop once we pass close Earth perigee (or hit sub-surface after recording EI)
    if (nextR < EARTH_RADIUS * 0.85) {
      minEarthR = nextR;
      minState = { pos: next.pos, vel: next.vel, t: nextT };
      break;
    }
    if (entryCross && nextR < EARTH_RADIUS) {
      // Already crossed EI and heading below datum; osculating vacuum perigee at EI is exact
      break;
    }
    if (step >= 3 && rE < prevR && nextR > rE && rE < 200_000_000) {
      // Passed closest Earth approach; refine minimum inside [prevState.t, nextT]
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

  // Use exact osculating vacuum perigee at EI when trajectory dives below surface, else tracked minimum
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
