/**
 * Exact invertible 3D multi-body ephemeris and rotating-frame coordinate transforms
 * for Perilune's continuous Apollo 11 mission (`EARTH_KSC_ENU <-> EARTH_INERTIAL <->
 * MOON_INERTIAL <-> MOON_TRANQUILITY_ENU`).
 *
 * Architecture & Invariants:
 * - 100% pure float64 TypeScript with zero React or DOM dependencies.
 * - Strict SI units throughout (m, s, rad, m/s).
 * - Every frame transform preserves exact physical position, inertial/rotating velocity,
 *   and right-handed quaternion attitude (`body -> frame`) with exact analytical inverses
 *   (round-trip precision `< 1e-6 m`, `< 1e-9 m/s`, `< 1e-12` quaternion dot).
 */

import {
  DEG_TO_RAD,
  EARTH_OMEGA,
  EARTH_RADIUS,
  KSC_LC39A_FRAME,
  MOON_OMEGA,
  MOON_RADIUS,
  TRANQUILITY_LAT_DEG,
  TRANQUILITY_LON_DEG,
  type CislunarBodyState,
  type Mat3,
  type Quat,
  type Vec3,
} from "../contracts";
import {
  mat3MulVec,
  mat3Transpose,
  quatConj,
  quatFromBasisEnu,
  quatMul,
  quatNormalize,
  vecAdd,
  vecCross,
  vecNormalize,
  vecScale,
  vecSub,
} from "./vecMath";

// ---------------------------------------------------------------------------
// The fixed Earth–Moon world, July 16–24, 1969
// ---------------------------------------------------------------------------
//
// Everything here is a function of mission time only. Time zero is the Apollo 11 liftoff,
// 1969-07-16 13:32:00 UT. `EARTH_INERTIAL` is the mean equator and equinox of that date.
// Nothing may move the Moon, the launch pad, the landing site or the recovery ship to suit a
// trajectory: a vehicle that misses has missed.

/** Greenwich mean sidereal angle at liftoff (rad): the inertial longitude of Greenwich at `t = 0`. */
export const GREENWICH_SIDEREAL_ANGLE_AT_LIFTOFF_RAD = 137.211028909 * DEG_TO_RAD;

/**
 * Kepler ellipse fitted to the JPL DE441 geocentric Moon for liftoff through splashdown.
 * It stays within 870 km (rms 320 km) of DE441 over those 196 hours.
 */
export const MOON_ORBIT_ELEMENTS = {
  semiMajorAxisM: 380_612_265.7,
  eccentricity: 0.06092112536,
  inclinationRad: 0.49780224382,
  ascendingNodeRad: -0.02463682411,
  argPerigeeRad: 5.31889321908,
  meanAnomalyAtLiftoffRad: -2.9077177879,
  meanMotionRadPerSec: 2.70962290754e-6,
} as const;

/** Orthonormal inertial axes of the Moon's orbit: toward perigee, along perigee velocity, normal. */
const MOON_ORBIT_AXES = (() => {
  const { inclinationRad: i, ascendingNodeRad: node, argPerigeeRad: arg } = MOON_ORBIT_ELEMENTS;
  const [cO, sO, ci, si, cw, sw] = [
    Math.cos(node),
    Math.sin(node),
    Math.cos(i),
    Math.sin(i),
    Math.cos(arg),
    Math.sin(arg),
  ];
  const perigee: Vec3 = [cO * cw - sO * sw * ci, sO * cw + cO * sw * ci, sw * si];
  const transverse: Vec3 = [-cO * sw - sO * cw * ci, -sO * sw + cO * cw * ci, cw * si];
  const normal: Vec3 = [sO * si, -cO * si, ci];
  return { perigee, transverse, normal };
})();

/** Unit angular momentum of the Moon's orbit about the Earth. */
export const MOON_ORBIT_NORMAL_ECI: Vec3 = MOON_ORBIT_AXES.normal;

/** The Moon's position and velocity in `EARTH_INERTIAL` at `missionTimeSec` after liftoff. */
export function getMoonStateEci(missionTimeSec: number): CislunarBodyState {
  const t = Number.isFinite(missionTimeSec) ? missionTimeSec : 0;
  const {
    semiMajorAxisM: a,
    eccentricity: e,
    meanAnomalyAtLiftoffRad,
    meanMotionRadPerSec: n,
  } = MOON_ORBIT_ELEMENTS;
  const meanAnomaly = meanAnomalyAtLiftoffRad + n * t;
  let eccAnomaly = meanAnomaly + e * Math.sin(meanAnomaly);
  for (let k = 0; k < 5; k++) {
    eccAnomaly -=
      (eccAnomaly - e * Math.sin(eccAnomaly) - meanAnomaly) / (1 - e * Math.cos(eccAnomaly));
  }
  const cosE = Math.cos(eccAnomaly);
  const sinE = Math.sin(eccAnomaly);
  const b = a * Math.sqrt(1 - e * e);
  const eccRate = n / (1 - e * cosE);
  const x = a * (cosE - e);
  const y = b * sinE;
  const vx = -a * sinE * eccRate;
  const vy = b * cosE * eccRate;
  const { perigee: p, transverse: q } = MOON_ORBIT_AXES;
  return {
    positionEciM: [x * p[0] + y * q[0], x * p[1] + y * q[1], x * p[2] + y * q[2]],
    velocityEciMps: [vx * p[0] + vy * q[0], vx * p[1] + vy * q[1], vx * p[2] + vy * q[2]],
    radiusM: MOON_RADIUS,
  };
}

declare const lunarFrameBrand: unique symbol;

/**
 * Inertial axes of the Moon's equator at liftoff, from the IAU lunar pole and prime meridian:
 * - `basisX`: the prime meridian at `t = 0`
 * - `basisY`: 90 degrees East of it
 * - `basisZ`: the lunar north pole, about which the Moon turns at `MOON_OMEGA`
 *
 * The lunar equator is tilted 6.65 degrees to the Moon's orbit. The type is branded so that
 * `LUNAR_EQUATOR_FRAME` is the only value of it.
 */
export interface LunarEquatorFrame {
  readonly basisX: Vec3;
  readonly basisY: Vec3;
  readonly basisZ: Vec3;
  readonly [lunarFrameBrand]: true;
}

/** Fixed angle from the equator's ascending node to the prime meridian at liftoff (rad). */
const LUNAR_PRIME_MERIDIAN_AT_LIFTOFF_RAD = -0.728640301;

export const LUNAR_EQUATOR_FRAME: LunarEquatorFrame = (() => {
  const basisZ = vecNormalize([0.00224560015, -0.373154214861, 0.927766613546]);
  const node = vecNormalize(vecCross([0, 0, 1], basisZ));
  const east = vecCross(basisZ, node);
  const c = Math.cos(LUNAR_PRIME_MERIDIAN_AT_LIFTOFF_RAD);
  const s = Math.sin(LUNAR_PRIME_MERIDIAN_AT_LIFTOFF_RAD);
  const basisX = vecAdd(vecScale(node, c), vecScale(east, s));
  const basisY = vecCross(basisZ, basisX);
  return Object.freeze({ basisX, basisY, basisZ }) as LunarEquatorFrame;
})();

/** Inertial longitude (rad, from `basisX`) of a point at Moon-fixed longitude `lonRad`. */
export function lunarInertialLongitudeRad(lonRad: number, missionTimeSec: number): number {
  return lonRad + MOON_OMEGA * missionTimeSec;
}

// ---------------------------------------------------------------------------
// Exact Rotating Earth Transform: EARTH_KSC_ENU(t) <-> EARTH_INERTIAL (ECI)
// ---------------------------------------------------------------------------

/** Instantaneous KSC LC-39A ENU tangent-frame origin & rotation basis in `EARTH_INERTIAL`. */
export interface KscEnuBasisEci {
  readonly originEciM: Vec3;
  readonly eastEci: Vec3;
  readonly northEci: Vec3;
  readonly upEci: Vec3;
  /** Row-major 3x3 orthogonal rotation matrix mapping vectors `EARTH_KSC_ENU -> EARTH_INERTIAL`. */
  readonly rotMatEnuToEci: Mat3;
}

const KSC_LAT_RAD = KSC_LC39A_FRAME.latDeg * DEG_TO_RAD;
const KSC_LON0_RAD = GREENWICH_SIDEREAL_ANGLE_AT_LIFTOFF_RAD + KSC_LC39A_FRAME.lonDeg * DEG_TO_RAD;
const KSC_SIN_LAT = Math.sin(KSC_LAT_RAD);
const KSC_COS_LAT = Math.cos(KSC_LAT_RAD);
const EARTH_OMEGA_VEC_ECI: Vec3 = [0, 0, EARTH_OMEGA];

/**
 * Compute the exact KSC LC-39A local ENU origin and orthonormal basis in `EARTH_INERTIAL`
 * at mission time `tSec` accounting for sidereal Earth rotation (`EARTH_OMEGA`).
 */
export function getKscEnuBasisEci(tSec: number): KscEnuBasisEci {
  const t = Number.isFinite(tSec) ? tSec : 0;
  const lon = KSC_LON0_RAD + EARTH_OMEGA * t;
  const cosLon = Math.cos(lon);
  const sinLon = Math.sin(lon);

  const eastEci: Vec3 = [-sinLon, cosLon, 0];
  const northEci: Vec3 = [-KSC_SIN_LAT * cosLon, -KSC_SIN_LAT * sinLon, KSC_COS_LAT];
  const upEci: Vec3 = [KSC_COS_LAT * cosLon, KSC_COS_LAT * sinLon, KSC_SIN_LAT];
  const originEciM: Vec3 = [
    EARTH_RADIUS * upEci[0],
    EARTH_RADIUS * upEci[1],
    EARTH_RADIUS * upEci[2],
  ];

  // Columns are [eastEci, northEci, upEci]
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
 * Exact rigid/rotating-frame transform from `EARTH_KSC_ENU(t)` to `EARTH_INERTIAL` (ECI):
 * - `r_ECI = r_KSC(t) + R(t) * posEnu`
 * - `v_ECI = R(t) * velEnu + omega_E x r_ECI`
 * - `att_ECI = q_enuToEci(t) (*) att_bodyToEnu`
 */
export function kscEnuToEci(
  posEnuM: Vec3,
  velEnuMps: Vec3,
  attBodyToEnu: Quat,
  tSec: number
): {
  readonly positionEciM: Vec3;
  readonly velocityEciMps: Vec3;
  readonly attitudeEci: Quat;
} {
  const basis = getKscEnuBasisEci(tSec);
  const positionEciM = vecAdd(basis.originEciM, mat3MulVec(basis.rotMatEnuToEci, posEnuM));
  const velRotEci = mat3MulVec(basis.rotMatEnuToEci, velEnuMps);
  const velocityEciMps = vecAdd(velRotEci, vecCross(EARTH_OMEGA_VEC_ECI, positionEciM));
  const qEnuToEci = quatFromBasisEnu(basis.eastEci, basis.northEci, basis.upEci);
  const attitudeEci = quatNormalize(quatMul(qEnuToEci, quatNormalize(attBodyToEnu)));

  return { positionEciM, velocityEciMps, attitudeEci };
}

/**
 * Exact analytical inverse of `kscEnuToEci`: converts `EARTH_INERTIAL` (ECI) position,
 * velocity, and attitude (`body -> ECI`) back into `EARTH_KSC_ENU(t)`.
 */
export function eciToKscEnu(
  posEciM: Vec3,
  velEciMps: Vec3,
  attEci: Quat,
  tSec: number
): {
  readonly positionEnuM: Vec3;
  readonly velocityEnuMps: Vec3;
  readonly attitudeEnu: Quat;
} {
  const basis = getKscEnuBasisEci(tSec);
  const rotEciToEnu = mat3Transpose(basis.rotMatEnuToEci);
  const positionEnuM = mat3MulVec(rotEciToEnu, vecSub(posEciM, basis.originEciM));
  const velCorotEci = vecSub(velEciMps, vecCross(EARTH_OMEGA_VEC_ECI, posEciM));
  const velocityEnuMps = mat3MulVec(rotEciToEnu, velCorotEci);
  const qEnuToEci = quatFromBasisEnu(basis.eastEci, basis.northEci, basis.upEci);
  const attitudeEnu = quatNormalize(quatMul(quatConj(qEnuToEci), quatNormalize(attEci)));

  return { positionEnuM, velocityEnuMps, attitudeEnu };
}

// ---------------------------------------------------------------------------
// Exact Rotating Moon Transform: MOON_INERTIAL (MCI) <-> MOON_TRANQUILITY_ENU(t)
// ---------------------------------------------------------------------------

/** Instantaneous Statio Tranquillitatis ENU tangent-frame origin & basis in `MOON_INERTIAL`. */
export interface TranquilityBasisMci {
  readonly originMciM: Vec3;
  readonly eastMci: Vec3;
  readonly northMci: Vec3;
  readonly upMci: Vec3;
  /** Row-major 3x3 orthogonal rotation matrix mapping vectors `MOON_TRANQUILITY_ENU -> MOON_INERTIAL`. */
  readonly rotMatEnuToMci: Mat3;
}

const TRANQUILITY_LAT_RAD = TRANQUILITY_LAT_DEG * DEG_TO_RAD;
const TRANQUILITY_LON_RAD = TRANQUILITY_LON_DEG * DEG_TO_RAD;
const TRANQUILITY_SIN_LAT = Math.sin(TRANQUILITY_LAT_RAD);
const TRANQUILITY_COS_LAT = Math.cos(TRANQUILITY_LAT_RAD);

/**
 * Compute the exact Statio Tranquillitatis local ENU origin and orthonormal basis in
 * `MOON_INERTIAL` (MCI) at mission time `tSec` for a Moon spinning prograde about
 * its fixed pole at `MOON_OMEGA`.
 */
export function getTranquilityBasisMci(tSec: number): TranquilityBasisMci {
  const t = Number.isFinite(tSec) ? tSec : 0;
  const lon = lunarInertialLongitudeRad(TRANQUILITY_LON_RAD, t);
  const cosLon = Math.cos(lon);
  const sinLon = Math.sin(lon);

  const [bx0, bx1, bx2] = LUNAR_EQUATOR_FRAME.basisX;
  const [by0, by1, by2] = LUNAR_EQUATOR_FRAME.basisY;
  const [bz0, bz1, bz2] = LUNAR_EQUATOR_FRAME.basisZ;

  // East = -sin(lon)*bx + cos(lon)*by
  const eastMci: Vec3 = [
    -sinLon * bx0 + cosLon * by0,
    -sinLon * bx1 + cosLon * by1,
    -sinLon * bx2 + cosLon * by2,
  ];

  // North = -sin(lat)*cos(lon)*bx - sin(lat)*sin(lon)*by + cos(lat)*bz
  const nX = -TRANQUILITY_SIN_LAT * cosLon;
  const nY = -TRANQUILITY_SIN_LAT * sinLon;
  const nZ = TRANQUILITY_COS_LAT;
  const northMci: Vec3 = [
    nX * bx0 + nY * by0 + nZ * bz0,
    nX * bx1 + nY * by1 + nZ * bz1,
    nX * bx2 + nY * by2 + nZ * bz2,
  ];

  // Up = cos(lat)*cos(lon)*bx + cos(lat)*sin(lon)*by + sin(lat)*bz
  const uX = TRANQUILITY_COS_LAT * cosLon;
  const uY = TRANQUILITY_COS_LAT * sinLon;
  const uZ = TRANQUILITY_SIN_LAT;
  const upMci: Vec3 = [
    uX * bx0 + uY * by0 + uZ * bz0,
    uX * bx1 + uY * by1 + uZ * bz1,
    uX * bx2 + uY * by2 + uZ * bz2,
  ];

  const originMciM: Vec3 = [MOON_RADIUS * upMci[0], MOON_RADIUS * upMci[1], MOON_RADIUS * upMci[2]];

  const rotMatEnuToMci: Mat3 = [
    eastMci[0],
    northMci[0],
    upMci[0],
    eastMci[1],
    northMci[1],
    upMci[1],
    eastMci[2],
    northMci[2],
    upMci[2],
  ];

  return { originMciM, eastMci, northMci, upMci, rotMatEnuToMci };
}

/**
 * Exact rigid/rotating-frame transform from `MOON_INERTIAL` (MCI) to `MOON_TRANQUILITY_ENU(t)`.
 * A retrograde lunar orbit (`h · LUNAR_EQUATOR_FRAME.basisZ < 0`) transforms directly into an East-to-West
 * (`-X`) orbital pass over Statio Tranquillitatis.
 */
export function moonInertialToTranquilityEnu(
  posMciM: Vec3,
  velMciMps: Vec3,
  attMci: Quat,
  tSec: number
): {
  readonly positionEnuM: Vec3;
  readonly velocityEnuMps: Vec3;
  readonly attitudeEnu: Quat;
} {
  const basis = getTranquilityBasisMci(tSec);
  const rotMciToEnu = mat3Transpose(basis.rotMatEnuToMci);
  const positionEnuM = mat3MulVec(rotMciToEnu, vecSub(posMciM, basis.originMciM));
  const omegaMoonMci = vecScale(LUNAR_EQUATOR_FRAME.basisZ, MOON_OMEGA);
  const velCorotMci = vecSub(velMciMps, vecCross(omegaMoonMci, posMciM));
  const velocityEnuMps = mat3MulVec(rotMciToEnu, velCorotMci);
  const qEnuToMci = quatFromBasisEnu(basis.eastMci, basis.northMci, basis.upMci);
  const attitudeEnu = quatNormalize(quatMul(quatConj(qEnuToMci), quatNormalize(attMci)));

  return { positionEnuM, velocityEnuMps, attitudeEnu };
}

/**
 * Exact analytical inverse of `moonInertialToTranquilityEnu`: transforms
 * `MOON_TRANQUILITY_ENU(t)` state back into `MOON_INERTIAL` (MCI).
 */
export function tranquilityEnuToMoonInertial(
  posEnuM: Vec3,
  velEnuMps: Vec3,
  attEnu: Quat,
  tSec: number
): {
  readonly positionMciM: Vec3;
  readonly velocityMciMps: Vec3;
  readonly attitudeMci: Quat;
} {
  const basis = getTranquilityBasisMci(tSec);
  const positionMciM = vecAdd(basis.originMciM, mat3MulVec(basis.rotMatEnuToMci, posEnuM));
  const omegaMoonMci = vecScale(LUNAR_EQUATOR_FRAME.basisZ, MOON_OMEGA);
  const velRotMci = mat3MulVec(basis.rotMatEnuToMci, velEnuMps);
  const velocityMciMps = vecAdd(velRotMci, vecCross(omegaMoonMci, positionMciM));
  const qEnuToMci = quatFromBasisEnu(basis.eastMci, basis.northMci, basis.upMci);
  const attitudeMci = quatNormalize(quatMul(qEnuToMci, quatNormalize(attEnu)));

  return { positionMciM, velocityMciMps, attitudeMci };
}
