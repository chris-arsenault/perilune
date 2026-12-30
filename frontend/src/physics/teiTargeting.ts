/**
 * Invertible `EARTH_INERTIAL <-> EARTH_RECOVERY_ENU` rotating-Earth frame transforms and
 * solo CSM dry+RCS mass accounting.
 *
 * Architecture & Invariants:
 * - 100% pure float64 TypeScript with zero React or DOM dependencies.
 * - Strict SI units throughout (m, kg, s, rad, m/s, N).
 * - Exact analytical inverse for `eciToRecoveryEnu <-> recoveryEnuToEci`
 *   (`< 1e-6 m`, `< 1e-9 m/s`, `< 1e-12` quaternion dot).
 */

import {
  CSM_SPEC,
  DEG_TO_RAD,
  EARTH_OMEGA,
  EARTH_RADIUS,
  PACIFIC_RECOVERY_FRAME,
  ZERO_VEC3,
  type Mat3,
  type Quat,
  type Vec3,
} from "../contracts";
import { GREENWICH_SIDEREAL_ANGLE_AT_LIFTOFF_RAD } from "./ephemeris";
import { createGravityFrame, type GravityFrame } from "./gravity";
import {
  clamp,
  mat3MulVec,
  mat3Transpose,
  quatConj,
  quatFromBasisEnu,
  quatMul,
  quatNormalize,
  vecAdd,
  vecCross,
  vecSub,
} from "./vecMath";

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
