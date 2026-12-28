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
  APOLLO11_LAUNCH_AZIMUTH_DEG,
  DEG_TO_RAD,
  EARTH_MOON_DISTANCE_M,
  EARTH_OMEGA,
  EARTH_RADIUS,
  KSC_LC39A_FRAME,
  MOON_OMEGA,
  MOON_ORBIT_OMEGA_RAD_S,
  MOON_RADIUS,
  TRANQUILITY_LAT_DEG,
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
// 3D Lunar Orbital Plane & Multi-Body Ephemeris
// ---------------------------------------------------------------------------

/**
 * Calibrated initial Moon phase angle at `t = 0` (`02:44:06` GET for standalone `TLI_FULL`, rad).
 * Preserved identically for `EQUATORIAL_MOON_PLANE` so standalone cislunar trajectories remain
 * bit-identical.
 */
export const MOON_INITIAL_PHASE_RAD = -0.67236125;

/**
 * Orthonormal right-handed 3D basis defining the Moon's circular orbital plane in `EARTH_INERTIAL`:
 * - `basisX`, `basisY`: orthonormal axes spanning the Moon's orbital plane
 * - `basisZ`: orbital angular momentum normal (`basisX x basisY = basisZ`), also serving as
 *   the Moon's prograde spin pole (so retrograde lunar orbits travel in the `-basisZ` sense,
 *   i.e., East-to-West over Statio Tranquillitatis just like Apollo 11).
 * - `initialPhaseRad`: Moon orbital angle from `+basisX` toward `+basisY` at `missionTimeSec = 0`.
 */
export interface MoonOrbitPlane {
  readonly basisX: Vec3;
  readonly basisY: Vec3;
  readonly basisZ: Vec3;
  readonly initialPhaseRad: number;
}

/**
 * Equatorial XY Moon orbital plane matching Perilune's standalone `CISLUNAR_LOI` stage
 * bit-for-bit (`basisX = +X`, `basisY = +Y`, `basisZ = +Z`, `initialPhaseRad = MOON_INITIAL_PHASE_RAD`).
 */
export const EQUATORIAL_MOON_PLANE: MoonOrbitPlane = {
  basisX: [1, 0, 0],
  basisY: [0, 1, 0],
  basisZ: [0, 0, 1],
  initialPhaseRad: MOON_INITIAL_PHASE_RAD,
};

/**
 * Construct the authentic 3D inclined Apollo 11 Moon orbital plane coplanar with KSC LC-39A's
 * `72 deg` launch azimuth (`lat = 28.608389 deg`, `lon = -80.604333 deg` at `t = 0`,
 * inclination `~33.39 deg`).
 *
 * - `basisX`: KSC LC-39A zenith unit vector at `t = 0` (`up_0`)
 * - `basisY`: KSC LC-39A `72 deg` launch azimuth unit vector at `t = 0` (`downrange_0`)
 * - `basisZ`: `basisX x basisY` (orbital angular momentum normal, inclined `~33.39 deg` to Earth equator)
 */
export function createApollo11InclinedMoonPlane(
  initialPhaseRad: number = MOON_INITIAL_PHASE_RAD
): MoonOrbitPlane {
  const ksc0 = getKscEnuBasisEci(0);
  const azRad = APOLLO11_LAUNCH_AZIMUTH_DEG * DEG_TO_RAD;
  const sinAz = Math.sin(azRad);
  const cosAz = Math.cos(azRad);

  const downrange0: Vec3 = vecNormalize([
    sinAz * ksc0.eastEci[0] + cosAz * ksc0.northEci[0],
    sinAz * ksc0.eastEci[1] + cosAz * ksc0.northEci[1],
    sinAz * ksc0.eastEci[2] + cosAz * ksc0.northEci[2],
  ]);

  const basisX = vecNormalize(ksc0.upEci);
  const basisZ = vecNormalize(vecCross(basisX, downrange0));
  const basisY = vecNormalize(vecCross(basisZ, basisX));

  return {
    basisX,
    basisY,
    basisZ,
    initialPhaseRad: Number.isFinite(initialPhaseRad) ? initialPhaseRad : MOON_INITIAL_PHASE_RAD,
  };
}

/**
 * Evaluate the Moon's exact circular 3D Keplerian state in `EARTH_INERTIAL` (ECI) inside `plane`
 * at `missionTimeSec` (radius `EARTH_MOON_DISTANCE_M = 384,400 km`, angular rate `MOON_ORBIT_OMEGA_RAD_S`).
 */
export function getMoonStateInPlaneEci(
  missionTimeSec: number,
  plane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE
): CislunarBodyState {
  const t = Number.isFinite(missionTimeSec) ? missionTimeSec : 0;
  const theta = plane.initialPhaseRad + MOON_ORBIT_OMEGA_RAD_S * t;
  const cosT = Math.cos(theta);
  const sinT = Math.sin(theta);
  const r = EARTH_MOON_DISTANCE_M;
  const v = EARTH_MOON_DISTANCE_M * MOON_ORBIT_OMEGA_RAD_S;

  if (plane === EQUATORIAL_MOON_PLANE) {
    return {
      positionEciM: [r * cosT, r * sinT, 0],
      velocityEciMps: [-v * sinT, v * cosT, 0],
      radiusM: MOON_RADIUS,
    };
  }

  const [bx0, bx1, bx2] = plane.basisX;
  const [by0, by1, by2] = plane.basisY;
  const rx = r * (cosT * bx0 + sinT * by0);
  const ry = r * (cosT * bx1 + sinT * by1);
  const rz = r * (cosT * bx2 + sinT * by2);
  const vx = v * (-sinT * bx0 + cosT * by0);
  const vy = v * (-sinT * bx1 + cosT * by1);
  const vz = v * (-sinT * bx2 + cosT * by2);

  return {
    positionEciM: [rx, ry, rz],
    velocityEciMps: [vx, vy, vz],
    radiusM: MOON_RADIUS,
  };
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
const KSC_LON0_RAD = KSC_LC39A_FRAME.lonDeg * DEG_TO_RAD;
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
  attEnuToBody: Quat,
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
  const attitudeEci = quatNormalize(quatMul(qEnuToEci, quatNormalize(attEnuToBody)));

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
const TRANQUILITY_SIN_LAT = Math.sin(TRANQUILITY_LAT_RAD);
const TRANQUILITY_COS_LAT = Math.cos(TRANQUILITY_LAT_RAD);

/**
 * Compute the exact Statio Tranquillitatis local ENU origin and orthonormal basis in
 * `MOON_INERTIAL` (MCI) at mission time `tSec` for a Moon spinning prograde about
 * `plane.basisZ` at `MOON_OMEGA` with selenographic site longitude `siteEpochLonRad` at `t = 0`.
 */
export function getTranquilityBasisMci(
  tSec: number,
  plane: MoonOrbitPlane,
  siteEpochLonRad: number
): TranquilityBasisMci {
  const t = Number.isFinite(tSec) ? tSec : 0;
  const lon0 = Number.isFinite(siteEpochLonRad) ? siteEpochLonRad : 0;
  const lon = lon0 + MOON_OMEGA * t;
  const cosLon = Math.cos(lon);
  const sinLon = Math.sin(lon);

  const [bx0, bx1, bx2] = plane.basisX;
  const [by0, by1, by2] = plane.basisY;
  const [bz0, bz1, bz2] = plane.basisZ;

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
 * A retrograde lunar orbit (`h · plane.basisZ < 0`) transforms directly into an East-to-West
 * (`-X`) orbital pass over Statio Tranquillitatis.
 */
export function moonInertialToTranquilityEnu(
  posMciM: Vec3,
  velMciMps: Vec3,
  attMci: Quat,
  tSec: number,
  plane: MoonOrbitPlane,
  siteEpochLonRad: number
): {
  readonly positionEnuM: Vec3;
  readonly velocityEnuMps: Vec3;
  readonly attitudeEnu: Quat;
} {
  const basis = getTranquilityBasisMci(tSec, plane, siteEpochLonRad);
  const rotMciToEnu = mat3Transpose(basis.rotMatEnuToMci);
  const positionEnuM = mat3MulVec(rotMciToEnu, vecSub(posMciM, basis.originMciM));
  const omegaMoonMci = vecScale(plane.basisZ, MOON_OMEGA);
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
  tSec: number,
  plane: MoonOrbitPlane,
  siteEpochLonRad: number
): {
  readonly positionMciM: Vec3;
  readonly velocityMciMps: Vec3;
  readonly attitudeMci: Quat;
} {
  const basis = getTranquilityBasisMci(tSec, plane, siteEpochLonRad);
  const positionMciM = vecAdd(basis.originMciM, mat3MulVec(basis.rotMatEnuToMci, posEnuM));
  const omegaMoonMci = vecScale(plane.basisZ, MOON_OMEGA);
  const velRotMci = mat3MulVec(basis.rotMatEnuToMci, velEnuMps);
  const velocityMciMps = vecAdd(velRotMci, vecCross(omegaMoonMci, positionMciM));
  const qEnuToMci = quatFromBasisEnu(basis.eastMci, basis.northMci, basis.upMci);
  const attitudeMci = quatNormalize(quatMul(qEnuToMci, quatNormalize(attEnu)));

  return { positionMciM, velocityMciMps, attitudeMci };
}
