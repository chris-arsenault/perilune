/** How two craft in lunar orbit stand to each other, for the displays and the log. */

import { MOON_MU, MOON_RADIUS, RAD_TO_DEG, ZERO_VEC3, type Vec3 } from "../contracts";
import { LUNAR_EQUATOR_FRAME } from "./ephemeris";
import {
  clamp,
  vecAddScaled,
  vecCross,
  vecDot,
  vecNorm,
  vecNormalize,
  vecScale,
  vecSub,
  wrapAngleRad,
} from "./vecMath";

function isFiniteVec3(v: Vec3): boolean {
  return Number.isFinite(v[0]) && Number.isFinite(v[1]) && Number.isFinite(v[2]);
}

function sanitizeVec3(v: Vec3, fallback: Vec3 = ZERO_VEC3): Vec3 {
  return isFiniteVec3(v) ? v : fallback;
}

/** Osculating 2-body selenocentric orbital elements in `MOON_INERTIAL` (MCI). */
export interface LunarOrbitalElementsMci {
  readonly semiMajorAxisM: number;
  readonly eccentricity: number;
  readonly periluneAltM: number;
  readonly apoluneAltM: number;
  readonly periodSec: number;
  readonly specificEnergyJPerKg: number;
  readonly angularMomentumMci: Vec3;
  readonly isRetrograde: boolean;
  readonly radialSpeedMps: number;
  readonly horizontalSpeedMps: number;
  readonly altitudeM: number;
}

/** Relative rendezvous radar, LOS, elevation, phase, and orbital geometry in `MOON_INERTIAL`. */
export interface RendezvousGeometryMci {
  readonly csmRangeM: number;
  readonly csmRangeRateMps: number;
  readonly csmElevationDeg: number;
  readonly csmPhaseAngleDeg: number;
  readonly csmAltitudeM: number;
  readonly eagleAltitudeM: number;
  readonly deltaAltitudeM: number;
  readonly losClearOfMoon: boolean;
  readonly relativeInclinationDeg: number;
  readonly eagleOrbit: LunarOrbitalElementsMci;
  readonly csmOrbit: LunarOrbitalElementsMci;
}

/** Compute osculating 2-body selenocentric orbital elements in `MOON_INERTIAL` (MCI). */
export function computeLunarOrbitalElementsMci(
  posMciM: Vec3,
  velMciMps: Vec3
): LunarOrbitalElementsMci {
  const pos = sanitizeVec3(posMciM, [MOON_RADIUS + 100_000, 0, 0]);
  const vel = sanitizeVec3(velMciMps, ZERO_VEC3);
  const r = Math.max(vecNorm(pos), 1e3);
  const v = vecNorm(vel);
  const uR = vecScale(pos, 1 / r);
  const radialSpeedMps = vecDot(vel, uR);
  const vHorizVec = vecAddScaled(vel, uR, -radialSpeedMps);
  const horizontalSpeedMps = vecNorm(vHorizVec);

  const specificEnergyJPerKg = 0.5 * v * v - MOON_MU / r;
  const hVec = vecCross(pos, vel);
  const hMag = vecNorm(hVec);

  // Eccentricity vector: e = (v x h)/mu - r/||r||
  const eVec = vecSub(vecScale(vecCross(vel, hVec), 1 / MOON_MU), uR);
  const eccentricity = vecNorm(eVec);

  let semiMajorAxisM: number;
  let periluneAltM: number;
  let apoluneAltM: number;
  let periodSec: number;

  if (specificEnergyJPerKg < -1) {
    semiMajorAxisM = -MOON_MU / (2 * specificEnergyJPerKg);
    periluneAltM = semiMajorAxisM * (1 - eccentricity) - MOON_RADIUS;
    apoluneAltM = semiMajorAxisM * (1 + eccentricity) - MOON_RADIUS;
    periodSec = 2 * Math.PI * Math.sqrt(Math.max(1, semiMajorAxisM) ** 3 / MOON_MU);
  } else {
    semiMajorAxisM = Number.POSITIVE_INFINITY;
    const p = (hMag * hMag) / MOON_MU;
    periluneAltM = p / (1 + eccentricity) - MOON_RADIUS;
    apoluneAltM = Number.POSITIVE_INFINITY;
    periodSec = Number.POSITIVE_INFINITY;
  }

  return {
    semiMajorAxisM,
    eccentricity,
    periluneAltM,
    apoluneAltM,
    periodSec,
    specificEnergyJPerKg,
    angularMomentumMci: hVec,
    isRetrograde: vecDot(hVec, LUNAR_EQUATOR_FRAME.basisZ) < 0,
    radialSpeedMps,
    horizontalSpeedMps,
    altitudeM: r - MOON_RADIUS,
  };
}

/** Check whether the straight line segment between two MCI points stays clear of the lunar sphere. */
export function isLunarLosClear(posAMciM: Vec3, posBMciM: Vec3): boolean {
  if (!isFiniteVec3(posAMciM) || !isFiniteVec3(posBMciM)) {
    return false;
  }
  const rA = vecNorm(posAMciM);
  const rB = vecNorm(posBMciM);
  const ab = vecSub(posBMciM, posAMciM);
  const abLenSq = vecDot(ab, ab);
  if (abLenSq < 1e-6) {
    return Number.isFinite(rA) && rA > 0;
  }
  const occultRadiusM = Math.min(MOON_RADIUS, rA, rB) - 1;
  const s = clamp(-vecDot(posAMciM, ab) / abLenSq, 0, 1);
  const closest = vecAddScaled(posAMciM, ab, s);
  return vecNorm(closest) > occultRadiusM;
}

/** Inertial longitude about the lunar pole (rad). */
function getPlaneLonRad(posMciM: Vec3): number {
  return Math.atan2(
    vecDot(posMciM, LUNAR_EQUATOR_FRAME.basisY),
    vecDot(posMciM, LUNAR_EQUATOR_FRAME.basisX)
  );
}

/**
 * Compute exact relative rendezvous geometry between LM-5 Eagle and CSM-107 Columbia
 * in `MOON_INERTIAL` (MCI): range, range rate, LOS elevation angle above Eagle's local
 * horizontal, retrograde orbital phase angle, altitude separation, radar lock, and orbits.
 */
export function computeRendezvousGeometryMci(
  lmPosMci: Vec3,
  lmVelMci: Vec3,
  csmPosMci: Vec3,
  csmVelMci: Vec3
): RendezvousGeometryMci {
  const pLm = sanitizeVec3(lmPosMci, [MOON_RADIUS + 82_000, 0, 0]);
  const vLm = sanitizeVec3(lmVelMci, ZERO_VEC3);
  const pCsm = sanitizeVec3(csmPosMci, [MOON_RADIUS + 110_000, 0, 0]);
  const vCsm = sanitizeVec3(csmVelMci, ZERO_VEC3);

  const relPos = vecSub(pCsm, pLm);
  const relVel = vecSub(vCsm, vLm);
  const csmRangeM = vecNorm(relPos);
  const csmRangeRateMps = csmRangeM > 1e-6 ? vecDot(relPos, relVel) / csmRangeM : 0;

  const eagleOrbit = computeLunarOrbitalElementsMci(pLm, vLm);
  const csmOrbit = computeLunarOrbitalElementsMci(pCsm, vCsm);

  const eagleAltitudeM = eagleOrbit.altitudeM;
  const csmAltitudeM = csmOrbit.altitudeM;
  const deltaAltitudeM = csmAltitudeM - eagleAltitudeM;

  // Local radial Up and in-plane forward horizontal unit vectors at Eagle.
  // When horizontal speed is small (e.g. SURFACE_STAY or early VERTICAL_RISE where lunar rotation
  // is slightly Eastward), anchor forward to Columbia's orbital plane so elevation stays continuous.
  const uR = vecNormalize(pLm, LUNAR_EQUATOR_FRAME.basisX);
  const vHoriz = vecAddScaled(vLm, uR, -vecDot(vLm, uR));
  const hLmHat = vecNormalize(
    eagleOrbit.angularMomentumMci,
    vecScale(LUNAR_EQUATOR_FRAME.basisZ, -1)
  );
  const hCsmHat = vecNormalize(
    csmOrbit.angularMomentumMci,
    vecScale(LUNAR_EQUATOR_FRAME.basisZ, -1)
  );
  const fallbackFwd = vecNormalize(
    vecCross(vecScale(LUNAR_EQUATOR_FRAME.basisZ, -1), uR),
    LUNAR_EQUATOR_FRAME.basisY
  );
  const csmPlaneFwd = vecNormalize(vecCross(hCsmHat, uR), fallbackFwd);
  const uFwd = vecNorm(vHoriz) >= 50 ? vecNormalize(vHoriz, csmPlaneFwd) : csmPlaneFwd;

  const losUp = vecDot(relPos, uR);
  const losFwd = vecDot(relPos, uFwd);
  const csmElevationDeg = csmRangeM > 1e-6 ? Math.atan2(losUp, losFwd) * RAD_TO_DEG : 0;

  // Phase angle of Columbia ahead of Eagle in the orbital plane (positive = Columbia ahead)
  const lonLm = getPlaneLonRad(pLm);
  const lonCsm = getPlaneLonRad(pCsm);
  const phaseRad = csmOrbit.isRetrograde
    ? wrapAngleRad(lonLm - lonCsm)
    : wrapAngleRad(lonCsm - lonLm);
  const csmPhaseAngleDeg = phaseRad * RAD_TO_DEG;

  const losClearOfMoon = isLunarLosClear(pLm, pCsm);

  const relativeInclinationDeg = Math.acos(clamp(vecDot(hLmHat, hCsmHat), -1, 1)) * RAD_TO_DEG;

  return {
    csmRangeM,
    csmRangeRateMps,
    csmElevationDeg,
    csmPhaseAngleDeg,
    csmAltitudeM,
    eagleAltitudeM,
    deltaAltitudeM,
    losClearOfMoon,
    relativeInclinationDeg,
    eagleOrbit,
    csmOrbit,
  };
}
