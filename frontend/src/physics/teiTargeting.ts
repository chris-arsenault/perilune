/**
 * Apollo 11 Stage 5: Trans-Earth Injection (TEI), Transearth Return Midcourse
 * Correction (MCC), Entry Interface (EI) prediction, and exact invertible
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
  MOON_MU,
  MOON_RADIUS,
  PACIFIC_RECOVERY_FRAME,
  RAD_TO_DEG,
  STANDARD_G0,
  ZERO_VEC3,
  type Mat3,
  type PerturbationConfig,
  type Quat,
  type ReentryPhase,
  type ReentryScenarioPreset,
  type ReferenceFrameDescriptor,
  type Vec3,
} from "../contracts";
import {
  buildCislunarAttitude,
  computeCislunarGravityEci,
  isOccultedByMoon,
} from "./cislunarPhysics";
import { EQUATORIAL_MOON_PLANE, getMoonStateInPlaneEci, type MoonOrbitPlane } from "./ephemeris";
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

/** Nominal great-circle downrange arc from Entry Interface to USS Hornet CV-12 (2,400 km, m). */
export const NOMINAL_ENTRY_DOWNRANGE_ARC_M = 2_400_000;

/** Nominal vacuum Earth perigee altitude targeting Apollo 11 `-6.48 deg` EI corridor (38.5 km, m). */
export const NOMINAL_ENTRY_VACUUM_PERIGEE_ALT_M = 38_500;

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
  /** Reference mission time at Entry Interface (s). */
  readonly entryInterfaceTimeSec: number;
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

/** Construct the canonical historical Apollo 11 Pacific Recovery Zone site (`13.3167 N, 169.15 W`). */
export function createDefaultPacificRecoverySite(
  entryInterfaceTimeSec: number = CM_REENTRY_SPEC.apollo11EiGetOffsetSec
): RecoverySiteFrame {
  const safeEiT = finiteOr(entryInterfaceTimeSec, CM_REENTRY_SPEC.apollo11EiGetOffsetSec);
  const latDeg = PACIFIC_RECOVERY_FRAME.latDeg;
  const lonDeg = PACIFIC_RECOVERY_FRAME.lonDeg;
  return {
    latRad: latDeg * DEG_TO_RAD,
    epochLonRad: lonDeg * DEG_TO_RAD,
    latDeg,
    lonDeg,
    entryInterfaceTimeSec: safeEiT,
  };
}

/** Build a `ReferenceFrameDescriptor` matching a dynamic `RecoverySiteFrame`. */
export function createRecoverySiteDescriptor(site: RecoverySiteFrame): ReferenceFrameDescriptor {
  return {
    id: "EARTH_RECOVERY_ENU",
    bodyId: "EARTH",
    kind: "LOCAL_ENU",
    originLatDeg: finiteOr(site.latDeg, PACIFIC_RECOVERY_FRAME.latDeg),
    originLonDeg: finiteOr(site.lonDeg, PACIFIC_RECOVERY_FRAME.lonDeg),
    label: "Pacific Recovery ENU (USS Hornet)",
  };
}

/** Build a `GravityFrame` whose latitude & Earth spin pole match `site` to float64 precision. */
export function createRecoveryGravityFrame(site: RecoverySiteFrame): GravityFrame {
  return createGravityFrame(createRecoverySiteDescriptor(site));
}

/**
 * Compute the exact `EARTH_RECOVERY_ENU` origin and orthonormal basis in `EARTH_INERTIAL`
 * at mission time `tSec` accounting for sidereal Earth rotation (`EARTH_OMEGA`).
 */
export function getRecoveryEnuBasisEci(tSec: number, site: RecoverySiteFrame): RecoveryEnuBasisEci {
  const t = finiteOr(tSec, 0);
  const latRad = clamp(
    finiteOr(site.latRad, PACIFIC_RECOVERY_FRAME.latDeg * DEG_TO_RAD),
    -1.55,
    1.55
  );
  const lon =
    finiteOr(site.epochLonRad, PACIFIC_RECOVERY_FRAME.lonDeg * DEG_TO_RAD) + EARTH_OMEGA * t;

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
  tSec: number,
  site: RecoverySiteFrame
): {
  readonly positionEnuM: Vec3;
  readonly velocityEnuMps: Vec3;
  readonly attitudeEnu: Quat;
} {
  const safePos: Vec3 = isFiniteVec3(posEciM) ? posEciM : [EARTH_RADIUS, 0, 0];
  const safeVel: Vec3 = isFiniteVec3(velEciMps) ? velEciMps : ZERO_VEC3;
  const basis = getRecoveryEnuBasisEci(tSec, site);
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
  tSec: number,
  site: RecoverySiteFrame
): {
  readonly positionEciM: Vec3;
  readonly velocityEciMps: Vec3;
  readonly attitudeEci: Quat;
} {
  const safePos: Vec3 = isFiniteVec3(posEnuM) ? posEnuM : ZERO_VEC3;
  const safeVel: Vec3 = isFiniteVec3(velEnuMps) ? velEnuMps : ZERO_VEC3;
  const basis = getRecoveryEnuBasisEci(tSec, site);

  const positionEciM = vecAdd(basis.originEciM, mat3MulVec(basis.rotMatEnuToEci, safePos));
  const velRotEci = mat3MulVec(basis.rotMatEnuToEci, safeVel);
  const velocityEciMps = vecAdd(velRotEci, vecCross(EARTH_OMEGA_VEC_ECI, positionEciM));
  const qEnuToEci = quatFromBasisEnu(basis.eastEci, basis.northEci, basis.upEci);
  const attitudeEci = quatNormalize(quatMul(qEnuToEci, quatNormalize(attBodyToEnu)));

  return { positionEciM, velocityEciMps, attitudeEci };
}

/**
 * Anchor the USS Hornet CV-12 `RecoverySiteFrame` downrange (`downrangeArcM`, default `2,400 km`)
 * along CM-107's actual Earth-relative Entry Interface ground track from `(posEciM, velEciMps, tEiSec)`.
 *
 * Guarantees a zero-reset Entry Interface handoff where CM-107 enters `EARTH_RECOVERY_ENU`
 * exactly `downrangeArcM` uprange of `(0, 0, 0)` (USS Hornet) along its true ground track.
 */
export function createReturnRecoverySiteFromEntryEci(
  posEciM: Vec3,
  velEciMps: Vec3,
  tEiSec: number,
  downrangeArcM: number = NOMINAL_ENTRY_DOWNRANGE_ARC_M
): RecoverySiteFrame {
  const safeT = finiteOr(tEiSec, CM_REENTRY_SPEC.apollo11EiGetOffsetSec);
  if (!isFiniteVec3(posEciM) || !isFiniteVec3(velEciMps) || vecNorm(posEciM) < 1e5) {
    return createDefaultPacificRecoverySite(safeT);
  }

  const uEi = vecNormalize(posEciM, [1, 0, 0]);
  const vRelEci = vecSub(velEciMps, vecCross(EARTH_OMEGA_VEC_ECI, posEciM));
  const vHorizRaw = vecAddScaled(vRelEci, uEi, -vecDot(vRelEci, uEi));
  const fallbackEast = vecNormalize(vecCross([0, 0, 1], uEi), [0, 1, 0]);
  const trackUnit = vecNormalize(vHorizRaw, fallbackEast);

  const safeArcM = clamp(
    finiteOr(downrangeArcM, NOMINAL_ENTRY_DOWNRANGE_ARC_M),
    100_000,
    6_000_000
  );
  const arcAngleRad = safeArcM / EARTH_RADIUS;
  const uTarget = vecNormalize(
    vecAdd(vecScale(uEi, Math.cos(arcAngleRad)), vecScale(trackUnit, Math.sin(arcAngleRad))),
    uEi
  );

  // Clamp latitude slightly away from exact geographic poles for a non-singular ENU triad
  const latRad = clamp(Math.asin(clamp(uTarget[2], -0.999, 0.999)), -1.52, 1.52);
  const lonAtEiRad = Math.atan2(uTarget[1], uTarget[0]);
  const epochLonRad = lonAtEiRad - EARTH_OMEGA * safeT;

  return {
    latRad,
    epochLonRad,
    latDeg: latRad * RAD_TO_DEG,
    lonDeg: PACIFIC_RECOVERY_FRAME.lonDeg,
    entryInterfaceTimeSec: safeT,
  };
}

// ---------------------------------------------------------------------------
// 3-Body RK4 Propagator & Real Finite-Thrust AJ10-137 SPS Burn Simulator
// ---------------------------------------------------------------------------

function rk4Step3BodyEci(
  pos: Vec3,
  vel: Vec3,
  t: number,
  h: number,
  plane: MoonOrbitPlane,
  pert: Pick<PerturbationConfig, "j2Gravity">,
  thrustAccelFn?: (p: Vec3, v: Vec3, tEval: number) => Vec3
): { readonly pos: Vec3; readonly vel: Vec3 } {
  const halfH = 0.5 * h;

  const g1 = computeCislunarGravityEci(pos, t, pert, plane);
  const a1 = thrustAccelFn ? vecAdd(g1, thrustAccelFn(pos, vel, t)) : g1;

  const p2 = vecAddScaled(pos, vel, halfH);
  const v2 = vecAddScaled(vel, a1, halfH);
  const g2 = computeCislunarGravityEci(p2, t + halfH, pert, plane);
  const a2 = thrustAccelFn ? vecAdd(g2, thrustAccelFn(p2, v2, t + halfH)) : g2;

  const p3 = vecAddScaled(pos, v2, halfH);
  const v3 = vecAddScaled(vel, a2, halfH);
  const g3 = computeCislunarGravityEci(p3, t + halfH, pert, plane);
  const a3 = thrustAccelFn ? vecAdd(g3, thrustAccelFn(p3, v3, t + halfH)) : g3;

  const p4 = vecAddScaled(pos, v3, h);
  const v4 = vecAddScaled(vel, a3, h);
  const g4 = computeCislunarGravityEci(p4, t + h, pert, plane);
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
  plane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE,
  pert: Pick<PerturbationConfig, "j2Gravity"> = DEFAULT_PERTURBATIONS
): { readonly pos: Vec3; readonly vel: Vec3; readonly t: number } {
  let pos: Vec3 = isFiniteVec3(pos0) ? pos0 : [EARTH_RADIUS + 200_000, 0, 0];
  let vel: Vec3 = isFiniteVec3(vel0) ? vel0 : ZERO_VEC3;
  let t = finiteOr(t0, 0);
  let rem = finiteNonNeg(durationSec);

  while (rem > 1e-9) {
    const rE = vecNorm(pos);
    const rM = vecDistance(pos, getMoonStateInPlaneEci(t, plane).positionEciM);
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
    const next = rk4Step3BodyEci(pos, vel, t, h, plane, pert);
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
  plane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE,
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

    const next = rk4Step3BodyEci(pos, vel, t, h, plane, pert, (_pEval, vEval, tEval) => {
      if (fixedDir) {
        return vecScale(fixedDir, accelMid);
      }
      const moon = getMoonStateInPlaneEci(tEval, plane);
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
  /** True when Earth arrival angular momentum is prograde (`h_earth · plane.basisZ > 0`). */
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
  moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE,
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
    const rM = vecDistance(pos, getMoonStateInPlaneEci(t, moonPlane).positionEciM);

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

    const next = rk4Step3BodyEci(pos, vel, t, h, moonPlane, perturbations);
    const nextT = t + h;
    const nextR = vecNorm(next.pos);

    // Detect downward crossing of 121.92 km Entry Interface and bisect cleanly to < 1 ms
    if (!entryCross && rE > EI_RADIUS_M && nextR <= EI_RADIUS_M) {
      let lo = 0;
      let hi = h;
      let crossState = { pos: next.pos, vel: next.vel, t: nextT };
      for (let b = 0; b < 22; b++) {
        const mid = 0.5 * (lo + hi);
        const sMid = rk4Step3BodyEci(pos, vel, t, mid, moonPlane, perturbations);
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
        const s = rk4Step3BodyEci(fPos, fVel, fT, dtF, moonPlane, perturbations);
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
  const isProgradeEarthArrival = vecDot(hEarth, moonPlane.basisZ) > 0;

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

// ---------------------------------------------------------------------------
// Far-Side Trans-Earth Injection (TEI) 3-Body Finite-Burn Solver
// ---------------------------------------------------------------------------

/** Solved far-side AJ10-137 SPS Trans-Earth Injection plan verified under 3-body gravity. */
export interface TeiBurnPlan {
  readonly tIgnSec: number;
  readonly coastToIgnSec: number;
  readonly deltaVMps: number;
  readonly burnDurationSec: number;
  readonly estimatedSpsPropUsedKg: number;
  readonly estimatedSpsPropRemainingKg: number;
  readonly ignitionPosMciM: Vec3;
  readonly ignitionVelMciMps: Vec3;
  readonly ignitionPosEciM: Vec3;
  readonly ignitionVelEciMps: Vec3;
  readonly predictedEntryTimeSec: number;
  readonly predictedTransitSec: number;
  readonly predictedVacuumPerigeeAltM: number;
  readonly predictedEntryGammaDeg: number | null;
  readonly predictedEntrySpeedMps: number | null;
  readonly losBehindMoonAtIgn: boolean;
}

/**
 * Solve the exact far-side TEI ignition time `tIgnSec`, finite-burn AJ10-137 SPS `deltaVMps`
 * (`~900–1,060 m/s`), and burn duration (`~135–165 s`) from any live circularized lunar orbit
 * in `moonPlane`, verified by forward 3-body propagation into Earth's entry corridor
 * (`vacuumPerigeeAltM ~ 20–65 km`, transit `~58–66 h`).
 */
export function computeTeiBurnPlanMci(
  csmPosMciM: Vec3,
  csmVelMciMps: Vec3,
  tCurSec: number,
  moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE,
  spsPropKg: number = 5_550,
  smRcsPropKg: number = CSM_SPEC.smRcsPropellantInitialKg,
  perturbations: Pick<PerturbationConfig, "j2Gravity"> = DEFAULT_PERTURBATIONS
): TeiBurnPlan {
  const safeT = finiteOr(tCurSec, CM_REENTRY_SPEC.apollo11TeiGetOffsetSec - 600);
  const safeSpsProp = finiteNonNeg(spsPropKg);
  const safeRcsProp = clamp(finiteNonNeg(smRcsPropKg), 0, CSM_SPEC.smRcsPropellantInitialKg);

  // Sanitize input lunar orbit state (fallback to nominal 110 km retrograde orbit if degenerate)
  const r0Raw = isFiniteVec3(csmPosMciM) ? vecNorm(csmPosMciM) : 0;
  const v0Raw = isFiniteVec3(csmVelMciMps) ? vecNorm(csmVelMciMps) : 0;
  const fallbackR = MOON_RADIUS + 110_000;
  const fallbackV = Math.sqrt(MOON_MU / fallbackR);
  const posMci0: Vec3 =
    r0Raw > MOON_RADIUS * 0.9 ? csmPosMciM : vecScale(moonPlane.basisX, fallbackR);
  const velMci0: Vec3 = v0Raw > 500 ? csmVelMciMps : vecScale(moonPlane.basisY, -fallbackV);

  const moon0 = getMoonStateInPlaneEci(safeT, moonPlane);
  const posEci0 = vecAdd(moon0.positionEciM, posMci0);
  const velEci0 = vecAdd(moon0.velocityEciMps, velMci0);

  // Compute physical maximum delta-V available from carried SPS propellant
  const csmDryKg = computeSoloCsmDryMassKg(safeRcsProp);
  const maxAvailDvMps =
    safeSpsProp > 1 ? SPS_VE_MPS * Math.log((csmDryKg + safeSpsProp) / csmDryKg) : 0;

  // Target ~960 m/s for ~60-63h transearth transit while keeping healthy MCC reserve (> 500 kg when possible)
  const nominalTeiDvMps = clamp(
    Math.min(965, Math.max(880, maxAvailDvMps - 140)),
    860,
    Math.max(860, Math.min(1_055, maxAvailDvMps - 20))
  );

  // Osculating lunar orbit period
  const rM0 = vecNorm(posMci0);
  const vM0 = vecNorm(velMci0);
  const epsM = 0.5 * vM0 * vM0 - MOON_MU / rM0;
  const aM = epsM < -1e2 ? -MOON_MU / (2 * epsM) : rM0;
  const orbitPeriodSec = clamp(2 * Math.PI * Math.sqrt(aM ** 3 / MOON_MU), 5_800, 9_000);

  // Sample 1.15 full lunar orbits starting 120 s ahead in 46 cached states so both the ~25 s
  // synodic shift and +-2-sample bracketing margin always keep a valid optimum strictly interior
  const minCoastSec = 120;
  const sampleCount = 46;
  const sampleDt = (1.15 * orbitPeriodSec) / sampleCount;
  const orbitSamples: { readonly pos: Vec3; readonly vel: Vec3; readonly t: number }[] = [];
  let curState = propagateReturn3BodyEci(
    posEci0,
    velEci0,
    safeT,
    minCoastSec,
    moonPlane,
    perturbations
  );
  orbitSamples.push(curState);
  for (let i = 1; i <= sampleCount; i++) {
    curState = propagateReturn3BodyEci(
      curState.pos,
      curState.vel,
      curState.t,
      sampleDt,
      moonPlane,
      perturbations
    );
    orbitSamples.push(curState);
  }

  const evalAtState = (
    ignState: { readonly pos: Vec3; readonly vel: Vec3; readonly t: number },
    dvMps: number
  ) => {
    const burn = simulateFiniteSpsBurnEci(
      ignState.pos,
      ignState.vel,
      ignState.t,
      safeSpsProp,
      dvMps,
      moonPlane,
      safeRcsProp,
      perturbations
    );
    const pred = predictEntryInterfaceEci(
      burn.posEciM,
      burn.velEciMps,
      burn.tEndSec,
      moonPlane,
      84 * 3600,
      perturbations
    );
    const transitSec = pred.entryTimeSec !== null ? pred.entryTimeSec - burn.tEndSec : 84 * 3600;
    const perigeeErr = Math.abs(pred.vacuumPerigeeAltM - NOMINAL_ENTRY_VACUUM_PERIGEE_ALT_M);
    const gammaErr =
      pred.entryGammaDeg !== null
        ? Math.abs(pred.entryGammaDeg - CM_REENTRY_SPEC.targetEntryGammaDeg) * 40_000
        : 500_000;
    const progradePenalty = pred.isProgradeEarthArrival ? 0 : 8_000_000;
    const transitPenalty =
      transitSec < 54 * 3600
        ? (54 * 3600 - transitSec) * 40
        : transitSec > 68 * 3600
          ? (transitSec - 68 * 3600) * 40
          : 0;
    const score = perigeeErr + gammaErr + progradePenalty + transitPenalty;
    return { ignState, dvMps, burn, pred, transitSec, score };
  };

  // Coarse scan across 1.15 lunar orbits and collect all local minima (ensuring an interior
  // orbit-1 optimum is ALWAYS refined even if i = 0 sits just past orbit 0's missed optimum)
  const coarseEvals = orbitSamples.map((s) => evalAtState(s, nominalTeiDvMps));
  const candidateIndices: number[] = [];
  for (let i = 1; i < coarseEvals.length - 1; i++) {
    if (
      coarseEvals[i].score <= coarseEvals[i - 1].score &&
      coarseEvals[i].score <= coarseEvals[i + 1].score
    ) {
      candidateIndices.push(i);
    }
  }
  if (coarseEvals[0].score < coarseEvals[1].score) {
    candidateIndices.push(0);
  }
  if (candidateIndices.length === 0) {
    let minIdx = 0;
    for (let i = 1; i < coarseEvals.length; i++) {
      if (coarseEvals[i].score < coarseEvals[minIdx].score) minIdx = i;
    }
    candidateIndices.push(minIdx);
  }
  candidateIndices.sort((a, b) => coarseEvals[a].score - coarseEvals[b].score);

  // Refine up to the top 2 distinct local-minimum brackets via golden-section search
  const phi = 0.6180339887498949;
  const refineBracket = (centerIdx: number) => {
    const loIdx = Math.max(0, centerIdx - 2);
    const hiIdx = Math.min(orbitSamples.length - 1, centerIdx + 2);
    const baseSample = orbitSamples[loIdx];
    let loDt = 0;
    let hiDt = Math.max(sampleDt, orbitSamples[hiIdx].t - baseSample.t);

    const evalOffset = (dtFromBase: number, dvMps: number) => {
      const st =
        dtFromBase <= 1e-6
          ? baseSample
          : propagateReturn3BodyEci(
              baseSample.pos,
              baseSample.vel,
              baseSample.t,
              dtFromBase,
              moonPlane,
              perturbations
            );
      return evalAtState(st, dvMps);
    };

    let localBest = coarseEvals[centerIdx];
    let cDt = hiDt - phi * (hiDt - loDt);
    let dDt = loDt + phi * (hiDt - loDt);
    let evC = evalOffset(cDt, nominalTeiDvMps);
    let evD = evalOffset(dDt, nominalTeiDvMps);
    if (evC.score < localBest.score) localBest = evC;
    if (evD.score < localBest.score) localBest = evD;

    for (let iter = 0; iter < 14; iter++) {
      if (evC.score < evD.score) {
        hiDt = dDt;
        dDt = cDt;
        evD = evC;
        cDt = hiDt - phi * (hiDt - loDt);
        evC = evalOffset(cDt, nominalTeiDvMps);
        if (evC.score < localBest.score) localBest = evC;
      } else {
        loDt = cDt;
        cDt = dDt;
        evC = evD;
        dDt = loDt + phi * (hiDt - loDt);
        evD = evalOffset(dDt, nominalTeiDvMps);
        if (evD.score < localBest.score) localBest = evD;
      }
    }

    return { localBest, baseSample, evalOffset };
  };

  const refinedCandidates: number[] = [];
  for (const idx of candidateIndices) {
    if (refinedCandidates.every((prev) => Math.abs(prev - idx) > 3)) {
      refinedCandidates.push(idx);
      if (refinedCandidates.length >= 2) break;
    }
  }

  let winner = refineBracket(refinedCandidates[0]);
  for (let k = 1; k < refinedCandidates.length; k++) {
    const alt = refineBracket(refinedCandidates[k]);
    if (alt.localBest.score < winner.localBest.score) {
      winner = alt;
    }
  }
  let bestEval = winner.localBest;
  const { baseSample, evalOffset } = winner;

  // Optional fine delta-V polish if transit time is outside [58 h, 66 h] or gamma off-center
  const bestDtFromBase = Math.max(0, bestEval.ignState.t - baseSample.t);
  const dvCandidates = [-35, -18, 18, 35, 55];
  for (const dDv of dvCandidates) {
    const candDv = clamp(
      bestEval.dvMps + dDv,
      880,
      Math.max(880, Math.min(1_055, maxAvailDvMps - 20))
    );
    if (Math.abs(candDv - bestEval.dvMps) < 1) continue;
    // Re-center tIgn slightly around bestDtFromBase for the new delta-V
    const ev0 = evalOffset(bestDtFromBase, candDv);
    if (ev0.score < bestEval.score) bestEval = ev0;
    for (const shiftSec of [-18, -6, 6, 18]) {
      const shifted = bestDtFromBase + shiftSec;
      if (shifted < 0) continue;
      const evS = evalOffset(shifted, candDv);
      if (evS.score < bestEval.score) bestEval = evS;
    }
  }

  const ignMoon = getMoonStateInPlaneEci(bestEval.ignState.t, moonPlane);
  const ignitionPosMciM = vecSub(bestEval.ignState.pos, ignMoon.positionEciM);
  const ignitionVelMciMps = vecSub(bestEval.ignState.vel, ignMoon.velocityEciMps);

  return {
    tIgnSec: bestEval.ignState.t,
    coastToIgnSec: Math.max(0, bestEval.ignState.t - safeT),
    deltaVMps: bestEval.burn.achievedDvMps,
    burnDurationSec: bestEval.burn.burnDurationSec,
    estimatedSpsPropUsedKg: bestEval.burn.spsPropUsedKg,
    estimatedSpsPropRemainingKg: bestEval.burn.spsPropRemainingKg,
    ignitionPosMciM,
    ignitionVelMciMps,
    ignitionPosEciM: bestEval.ignState.pos,
    ignitionVelEciMps: bestEval.ignState.vel,
    predictedEntryTimeSec:
      bestEval.pred.entryTimeSec ?? bestEval.burn.tEndSec + bestEval.transitSec,
    predictedTransitSec: bestEval.transitSec,
    predictedVacuumPerigeeAltM: bestEval.pred.vacuumPerigeeAltM,
    predictedEntryGammaDeg: bestEval.pred.entryGammaDeg,
    predictedEntrySpeedMps: bestEval.pred.entrySpeedMps,
    losBehindMoonAtIgn: isOccultedByMoon(bestEval.ignState.pos, ignMoon.positionEciM),
  };
}

// ---------------------------------------------------------------------------
// Transearth Coast Return Midcourse Correction (MCC-5) 3-Body Shooting Solver
// ---------------------------------------------------------------------------

/** Computed Transearth Coast return MCC burn solution putting CM-107 cleanly into EI. */
export interface ReturnMccSolution {
  readonly deltaVEciMps: Vec3;
  readonly deltaVMagMps: number;
  readonly estimatedBurnSec: number;
  readonly predictedEntryTimeSec: number | null;
  readonly predictedEntryGammaDeg: number | null;
  readonly predictedEntrySpeedMps: number | null;
  readonly predictedVacuumPerigeeAltM: number;
  readonly iterations: number;
}

/**
 * Multi-iteration 3-body shooting differential corrector executed during Transearth Coast
 * returning the exact small real-SPS/RCS `deltaVEciMps` (`~1–45 m/s`) that targets
 * `121.92 km` Entry Interface at `targetEntryGammaDeg` (`-6.48 deg +- 0.15 deg`).
 */
export function computeReturnMccDeltaVEci(
  posEciM: Vec3,
  velEciMps: Vec3,
  tSec: number,
  moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE,
  targetEntryGammaDeg: number = CM_REENTRY_SPEC.targetEntryGammaDeg,
  perturbations: Pick<PerturbationConfig, "j2Gravity"> = DEFAULT_PERTURBATIONS
): ReturnMccSolution {
  const safeT = finiteOr(tSec, 0);
  const safeGamma = clamp(
    finiteOr(targetEntryGammaDeg, CM_REENTRY_SPEC.targetEntryGammaDeg),
    -8.5,
    -5.0
  );

  if (!isFiniteVec3(posEciM) || !isFiniteVec3(velEciMps) || vecNorm(posEciM) < EI_RADIUS_M) {
    return {
      deltaVEciMps: ZERO_VEC3,
      deltaVMagMps: 0,
      estimatedBurnSec: 0,
      predictedEntryTimeSec: null,
      predictedEntryGammaDeg: null,
      predictedEntrySpeedMps: null,
      predictedVacuumPerigeeAltM: 0,
      iterations: 0,
    };
  }

  // Construct in-plane transverse unit vector `uTrans` maximizing Earth angular-momentum leverage:
  // Increasing velocity along `uTrans` increases prograde `h_earth = r x v · basisZ` -> raises perigee
  // -> makes `entryGammaDeg` shallower (less negative).
  const uRad = vecNormalize(posEciM, moonPlane.basisX);
  const uTrans = vecNormalize(vecCross(moonPlane.basisZ, uRad), moonPlane.basisY);

  // Target vacuum perigee corresponding to `safeGamma` at nominal ~11.03 km/s return energy
  const gammaRad = safeGamma * DEG_TO_RAD;
  const r0 = vecNorm(posEciM);
  const v0 = vecNorm(velEciMps);
  const eps0 = 0.5 * v0 * v0 - EARTH_MU / r0;
  const vEiEst = Math.sqrt(Math.max(1e6, 2 * (eps0 + EARTH_MU / EI_RADIUS_M)));
  const hTarget = EI_RADIUS_M * vEiEst * Math.cos(gammaRad);
  const eTarget = Math.sqrt(
    Math.max(0, 1 + (2 * eps0 * hTarget * hTarget) / (EARTH_MU * EARTH_MU))
  );
  const targetVacPerigeeAltM = (hTarget * hTarget) / (EARTH_MU * (1 + eTarget)) - EARTH_RADIUS;

  // Smooth signed scalar residual (positive = too shallow / perigee too high; negative = too steep)
  const evalScalar = (dvTrans: number) => {
    const vTest = vecAddScaled(velEciMps, uTrans, dvTrans);
    const pred = predictEntryInterfaceEci(
      posEciM,
      vTest,
      safeT,
      moonPlane,
      84 * 3600,
      perturbations
    );
    let residual: number;
    if (pred.reachesEntryInterface && pred.isProgradeEarthArrival && pred.entryGammaDeg !== null) {
      // entryGammaDeg is negative; shallower = closer to 0 -> (entryGammaDeg - safeGamma) > 0
      residual = pred.entryGammaDeg - safeGamma;
    } else {
      const rpM = Math.max(0, EARTH_RADIUS + pred.vacuumPerigeeAltM);
      const signedRpM = pred.isProgradeEarthArrival ? rpM : -rpM;
      const targetRpM = EARTH_RADIUS + targetVacPerigeeAltM;
      residual = (signedRpM - targetRpM) / 22_000;
    }
    return { dvTrans, pred, residual };
  };

  let cur = evalScalar(0);
  let iterations = 0;

  // Check if already within ultra-tight 0.02 deg tolerance
  if (!(
    cur.pred.reachesEntryInterface &&
    cur.pred.isProgradeEarthArrival &&
    cur.pred.entryGammaDeg !== null &&
    Math.abs(cur.pred.entryGammaDeg - safeGamma) < 0.02
  )) {
    const maxDvMps = 450.0;
    let dv = 0;

    for (let iter = 0; iter < 14; iter++) {
      iterations = iter + 1;
      if (
        cur.pred.reachesEntryInterface &&
        cur.pred.isProgradeEarthArrival &&
        cur.pred.entryGammaDeg !== null &&
        Math.abs(cur.pred.entryGammaDeg - safeGamma) < 0.008
      ) {
        break;
      }

      const inCorridor =
        cur.pred.reachesEntryInterface &&
        cur.pred.isProgradeEarthArrival &&
        cur.pred.entryGammaDeg !== null;
      const probeStep = inCorridor ? (Math.abs(cur.residual) > 0.8 ? 1.0 : 0.25) : 3.0;
      const probed = evalScalar(clamp(dv + probeStep, -maxDvMps, maxDvMps));
      const actualStep = probed.dvTrans - dv;
      const deriv = Math.abs(actualStep) > 1e-6 ? (probed.residual - cur.residual) / actualStep : 0;

      const maxStepMps = inCorridor ? 25.0 : 120.0;
      if (Math.abs(deriv) < 1e-6) {
        // Fallback directional step
        dv = clamp(dv - Math.sign(cur.residual) * (inCorridor ? 4.0 : 25.0), -maxDvMps, maxDvMps);
      } else {
        const rawStep = -cur.residual / deriv;
        const clampedStep = clamp(rawStep, -maxStepMps, maxStepMps);
        dv = clamp(dv + clampedStep, -maxDvMps, maxDvMps);
      }

      const next = evalScalar(dv);
      if (Math.abs(next.residual) <= Math.abs(cur.residual) + 1e-4) {
        cur = next;
      } else {
        // Damped backtracking step
        const halfDv = clamp(cur.dvTrans + 0.4 * (dv - cur.dvTrans), -maxDvMps, maxDvMps);
        const damped = evalScalar(halfDv);
        if (Math.abs(damped.residual) < Math.abs(cur.residual)) {
          cur = damped;
          dv = halfDv;
        } else {
          break;
        }
      }
    }
  }

  const deltaVEciMps = vecScale(uTrans, cur.dvTrans);
  const deltaVMagMps = Math.abs(cur.dvTrans);
  // Estimate SPS burn duration for solo CSM (~12,700 kg nominal post-TEI mass)
  const nominalPostTeiMassKg = computeSoloCsmDryMassKg(480) + 750;
  const estimatedBurnSec =
    deltaVMagMps > 1e-4
      ? (nominalPostTeiMassKg * (1 - Math.exp(-deltaVMagMps / SPS_VE_MPS))) / SPS_MDOT_KG_S
      : 0;

  return {
    deltaVEciMps,
    deltaVMagMps,
    estimatedBurnSec,
    predictedEntryTimeSec: cur.pred.entryTimeSec,
    predictedEntryGammaDeg: cur.pred.entryGammaDeg,
    predictedEntrySpeedMps: cur.pred.entrySpeedMps,
    predictedVacuumPerigeeAltM: cur.pred.vacuumPerigeeAltM,
    iterations,
  };
}

// ---------------------------------------------------------------------------
// Stage 5 Jump-In Preset Initial Condition Builder
// ---------------------------------------------------------------------------

/** Calibrated initial condition for all 5 Stage 5 jump-in presets. */
export interface TeiPresetInitialCondition {
  readonly preset: ReentryScenarioPreset;
  readonly frameId: "EARTH_INERTIAL" | "EARTH_RECOVERY_ENU";
  readonly phase: ReentryPhase;
  readonly missionTimeSec: number;
  readonly getSec: number;
  /** Position in active `frameId` (ECI for `EARTH_INERTIAL`, ENU for `EARTH_RECOVERY_ENU`, m). */
  readonly positionM: Vec3;
  /** Velocity in active `frameId` (m / s). */
  readonly velocityMps: Vec3;
  readonly attitude: Quat;
  readonly angularVelocityBodyRadPerSec: Vec3;
  readonly spsPropellantKg: number;
  readonly smRcsPropellantKg: number;
  readonly cmRcsPropellantKg: number;
  readonly lmJettisoned: boolean;
  readonly smJettisoned: boolean;
  readonly recoverySite: RecoverySiteFrame;
  readonly teiPlan: TeiBurnPlan | null;
}

/**
 * Construct calibrated, physically consistent initial conditions for all 5 Stage 5
 * jump-in presets (`TEI_FULL`, `TRANSEARTH_COAST`, `SM_JETTISON`, `ENTRY_INTERFACE`,
 * `CHUTES_SPLASHDOWN`).
 */
export function createTeiPresetInitialCondition(
  preset: ReentryScenarioPreset,
  moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE
): TeiPresetInitialCondition {
  if (preset === "CHUTES_SPLASHDOWN") {
    const tEi = CM_REENTRY_SPEC.apollo11EiGetOffsetSec;
    const site = createDefaultPacificRecoverySite(tEi);
    // CM-107 descending subsonically at 8,500 m (just above 7,315 m drogue deployment)
    const positionM: Vec3 = [-1_800, 120, 8_500];
    const velocityMps: Vec3 = [12, -1, -94];
    // Upright heat-shield-down attitude (+Z up, +X East, +Y North)
    const attitude = quatFromBasisEnu([1, 0, 0], [0, 1, 0], [0, 0, 1]);
    return {
      preset,
      frameId: "EARTH_RECOVERY_ENU",
      phase: "ENTRY_PLASMA",
      missionTimeSec: 460,
      getSec: tEi + 460,
      positionM,
      velocityMps,
      attitude,
      angularVelocityBodyRadPerSec: ZERO_VEC3,
      spsPropellantKg: 0,
      smRcsPropellantKg: 0,
      cmRcsPropellantKg: 88,
      lmJettisoned: true,
      smJettisoned: true,
      recoverySite: site,
      teiPlan: null,
    };
  }

  if (preset === "ENTRY_INTERFACE") {
    const tEi = CM_REENTRY_SPEC.apollo11EiGetOffsetSec;
    const site = createDefaultPacificRecoverySite(tEi);
    // Construct an exact Entry Interface state 2,400 km West (uprange) of USS Hornet along East track
    const arcAngle = NOMINAL_ENTRY_DOWNRANGE_ARC_M / EARTH_RADIUS;
    const rEi = EARTH_RADIUS + CM_REENTRY_SPEC.entryInterfaceAltM;
    // Position in EARTH_RECOVERY_ENU: West by arcAngle on sphere of radius rEi
    const posEnuM: Vec3 = [-rEi * Math.sin(arcAngle), 0, rEi * Math.cos(arcAngle) - EARTH_RADIUS];
    // Local radial up & East-bound tangent at the uprange EI point in RECOVERY_ENU
    const uLocal: Vec3 = [-Math.sin(arcAngle), 0, Math.cos(arcAngle)];
    const tLocal: Vec3 = [Math.cos(arcAngle), 0, Math.sin(arcAngle)];

    // Convert position to ECI so we can set exact 11,030 m/s inertial speed & -6.48 deg inertial FPA
    const basis = getRecoveryEnuBasisEci(tEi, site);
    const posEciM = vecAdd(basis.originEciM, mat3MulVec(basis.rotMatEnuToEci, posEnuM));
    const uEci = mat3MulVec(basis.rotMatEnuToEci, uLocal);
    const tEci = mat3MulVec(basis.rotMatEnuToEci, tLocal);

    const vInertial = 11_030;
    const gammaRad = CM_REENTRY_SPEC.targetEntryGammaDeg * DEG_TO_RAD;
    const velEciMps = vecAdd(
      vecScale(tEci, vInertial * Math.cos(gammaRad)),
      vecScale(uEci, vInertial * Math.sin(gammaRad))
    );

    const enuState = eciToRecoveryEnu(posEciM, velEciMps, [1, 0, 0, 0], tEi, site);
    // Heat-shield-first attitude (-Z into relative velocity, +X lift-up) at 22 deg trim AoA
    const vHat = vecNormalize(enuState.velocityEnuMps, tLocal);
    const lUp = vecNormalize(vecAddScaled(uLocal, vHat, -vecDot(uLocal, vHat)), uLocal);
    const alpha = CM_REENTRY_SPEC.trimAngleOfAttackDeg * DEG_TO_RAD;
    const zBody = vecNormalize(
      vecAdd(vecScale(vHat, -Math.cos(alpha)), vecScale(lUp, Math.sin(alpha)))
    );
    const xBody = vecNormalize(
      vecAdd(vecScale(vHat, Math.sin(alpha)), vecScale(lUp, Math.cos(alpha)))
    );
    const yBody = vecNormalize(vecCross(zBody, xBody));
    const attitude = quatFromBasisEnu(xBody, yBody, zBody);

    return {
      preset,
      frameId: "EARTH_RECOVERY_ENU",
      phase: "ENTRY_INTERFACE",
      missionTimeSec: 0,
      getSec: tEi,
      positionM: enuState.positionEnuM,
      velocityMps: enuState.velocityEnuMps,
      attitude,
      angularVelocityBodyRadPerSec: ZERO_VEC3,
      spsPropellantKg: 0,
      smRcsPropellantKg: 0,
      cmRcsPropellantKg: CM_REENTRY_SPEC.cmRcsPropellantKg,
      lmJettisoned: true,
      smJettisoned: true,
      recoverySite: site,
      teiPlan: null,
    };
  }

  // Build authentic 110 km retrograde lunar orbit CSM-107 state for TEI_FULL, TRANSEARTH_COAST, SM_JETTISON
  const tStart = CM_REENTRY_SPEC.apollo11TeiGetOffsetSec - 300;
  const rOrbit = MOON_RADIUS + 110_000;
  const vOrbit = Math.sqrt(MOON_MU / rOrbit);
  const spsPropInit = 5_550;
  const smRcsPropInit = 480;

  // Start on lunar near-leading quadrant in retrograde orbit (`h · basisZ < 0`)
  const posMci0 = vecScale(moonPlane.basisX, rOrbit);
  const velMci0 = vecScale(moonPlane.basisY, -vOrbit);

  const teiPlan = computeTeiBurnPlanMci(
    posMci0,
    velMci0,
    tStart,
    moonPlane,
    spsPropInit,
    smRcsPropInit
  );

  // Execute the real finite TEI burn + MCC trim once so TRANSEARTH_COAST & SM_JETTISON derive
  // directly from the continuous 3-body return trajectory (zero synthetic state warps)
  const postTei = simulateFiniteSpsBurnEci(
    teiPlan.ignitionPosEciM,
    teiPlan.ignitionVelEciMps,
    teiPlan.tIgnSec,
    spsPropInit,
    teiPlan.deltaVMps,
    moonPlane,
    smRcsPropInit
  );

  if (preset === "TEI_FULL") {
    // Position Columbia ~180 s prior to solved TEI ignition on the actual lunar orbit
    const leadSec = Math.min(180, teiPlan.coastToIgnSec);
    const coastFromStart = Math.max(0, teiPlan.coastToIgnSec - leadSec);
    const moonStart = getMoonStateInPlaneEci(tStart, moonPlane);
    const startEciPos = vecAdd(moonStart.positionEciM, posMci0);
    const startEciVel = vecAdd(moonStart.velocityEciMps, velMci0);
    const preIgn =
      coastFromStart > 1e-3
        ? propagateReturn3BodyEci(startEciPos, startEciVel, tStart, coastFromStart, moonPlane)
        : { pos: startEciPos, vel: startEciVel, t: tStart };

    const predEi = predictEntryInterfaceEci(
      postTei.posEciM,
      postTei.velEciMps,
      postTei.tEndSec,
      moonPlane
    );
    const site =
      predEi.entryPosEciM && predEi.entryVelEciMps && predEi.entryTimeSec !== null
        ? createReturnRecoverySiteFromEntryEci(
            predEi.entryPosEciM,
            predEi.entryVelEciMps,
            predEi.entryTimeSec
          )
        : createDefaultPacificRecoverySite(teiPlan.predictedEntryTimeSec);

    const moonPre = getMoonStateInPlaneEci(preIgn.t, moonPlane);
    const vMciPre = vecSub(preIgn.vel, moonPre.velocityEciMps);
    const att = buildCislunarAttitude(vecNormalize(vMciPre), preIgn.pos);

    return {
      preset,
      frameId: "EARTH_INERTIAL",
      phase: "LM_JETTISON",
      missionTimeSec: preIgn.t,
      getSec: preIgn.t,
      positionM: preIgn.pos,
      velocityMps: preIgn.vel,
      attitude: att,
      angularVelocityBodyRadPerSec: ZERO_VEC3,
      spsPropellantKg: spsPropInit,
      smRcsPropellantKg: smRcsPropInit,
      cmRcsPropellantKg: CM_REENTRY_SPEC.cmRcsPropellantKg,
      lmJettisoned: false,
      smJettisoned: false,
      recoverySite: site,
      teiPlan,
    };
  }

  // Propagate ~20 h into Transearth Coast
  const coast20h = propagateReturn3BodyEci(
    postTei.posEciM,
    postTei.velEciMps,
    postTei.tEndSec,
    20 * 3600,
    moonPlane
  );

  if (preset === "TRANSEARTH_COAST") {
    const predEi = predictEntryInterfaceEci(coast20h.pos, coast20h.vel, coast20h.t, moonPlane);
    const site =
      predEi.entryPosEciM && predEi.entryVelEciMps && predEi.entryTimeSec !== null
        ? createReturnRecoverySiteFromEntryEci(
            predEi.entryPosEciM,
            predEi.entryVelEciMps,
            predEi.entryTimeSec
          )
        : createDefaultPacificRecoverySite(teiPlan.predictedEntryTimeSec);

    return {
      preset,
      frameId: "EARTH_INERTIAL",
      phase: "TRANSEARTH_COAST",
      missionTimeSec: coast20h.t,
      getSec: coast20h.t,
      positionM: coast20h.pos,
      velocityMps: coast20h.vel,
      attitude: buildCislunarAttitude(vecNormalize(coast20h.vel), coast20h.pos),
      angularVelocityBodyRadPerSec: ZERO_VEC3,
      spsPropellantKg: postTei.spsPropRemainingKg,
      smRcsPropellantKg: smRcsPropInit - 12,
      cmRcsPropellantKg: CM_REENTRY_SPEC.cmRcsPropellantKg,
      lmJettisoned: true,
      smJettisoned: false,
      recoverySite: site,
      teiPlan,
    };
  }

  // SM_JETTISON: execute real finite MCC-5 trim at ~20 h into coast, then propagate to EI - 900 s
  const mcc = computeReturnMccDeltaVEci(coast20h.pos, coast20h.vel, coast20h.t, moonPlane);
  const postMcc =
    mcc.deltaVMagMps > 0.05
      ? simulateFiniteSpsBurnEci(
          coast20h.pos,
          coast20h.vel,
          coast20h.t,
          postTei.spsPropRemainingKg,
          mcc.deltaVMagMps,
          moonPlane,
          smRcsPropInit - 12,
          DEFAULT_PERTURBATIONS,
          vecNormalize(mcc.deltaVEciMps)
        )
      : {
          posEciM: coast20h.pos,
          velEciMps: coast20h.vel,
          tEndSec: coast20h.t,
          spsPropRemainingKg: postTei.spsPropRemainingKg,
        };

  const predTrim = predictEntryInterfaceEci(
    postMcc.posEciM,
    postMcc.velEciMps,
    postMcc.tEndSec,
    moonPlane
  );
  const tToEi = predTrim.timeToEntrySec ?? 38 * 3600;
  const coastToSmJetSec = Math.max(0, tToEi - 900);
  const smJetState = propagateReturn3BodyEci(
    postMcc.posEciM,
    postMcc.velEciMps,
    postMcc.tEndSec,
    coastToSmJetSec,
    moonPlane
  );

  const site =
    predTrim.entryPosEciM && predTrim.entryVelEciMps && predTrim.entryTimeSec !== null
      ? createReturnRecoverySiteFromEntryEci(
          predTrim.entryPosEciM,
          predTrim.entryVelEciMps,
          predTrim.entryTimeSec
        )
      : createDefaultPacificRecoverySite(predTrim.entryTimeSec ?? teiPlan.predictedEntryTimeSec);

  return {
    preset,
    frameId: "EARTH_INERTIAL",
    phase: "SM_JETTISON",
    missionTimeSec: smJetState.t,
    getSec: smJetState.t,
    positionM: smJetState.pos,
    velocityMps: smJetState.vel,
    attitude: buildCislunarAttitude(vecScale(vecNormalize(smJetState.vel), -1), smJetState.pos),
    angularVelocityBodyRadPerSec: ZERO_VEC3,
    spsPropellantKg: postMcc.spsPropRemainingKg,
    smRcsPropellantKg: smRcsPropInit - 22,
    cmRcsPropellantKg: CM_REENTRY_SPEC.cmRcsPropellantKg,
    lmJettisoned: true,
    smJettisoned: false,
    recoverySite: site,
    teiPlan,
  };
}
