/**
 * Lunar gravitational field and rotating-frame apparent accelerations in Local
 * Statio Tranquillitatis ENU coordinates.
 *
 * Geometry:
 * - Origin `(0, 0, 0)` sits on the mean lunar sphere (`MOON_RADIUS = 1,737,400 m`)
 *   at Statio Tranquillitatis (`TRANQUILITY_LAT_DEG = 0.67408 deg N`).
 * - Moon center sits at `(0, 0, -MOON_RADIUS)` in ENU.
 * - For any ENU position `p = (x, y, z)`, the planetocentric radius vector is
 *   `r = (x, y, z + MOON_RADIUS)` and altitude above the lunar sphere datum is
 *   `||r|| - MOON_RADIUS`.
 * - Moon's North spin axis expressed in Tranquility Base ENU is
 *   `k_pole = (0, cos(lat), sin(lat))`.
 */

import {
  DEG_TO_RAD,
  MOON_J2,
  MOON_MU,
  MOON_OMEGA,
  MOON_RADIUS,
  TRANQUILITY_LAT_DEG,
  ZERO_VEC3,
  type PerturbationConfig,
  type Vec3,
} from "../contracts";
import { vecAdd, vecCross, vecDot, vecNorm, vecNormSq, vecScale } from "./vecMath";

const SITE_LAT_RAD = TRANQUILITY_LAT_DEG * DEG_TO_RAD;

/** Moon center coordinates in Local Tranquility Base ENU frame (m). */
export const MOON_CENTER_ENU: Vec3 = [0, 0, -MOON_RADIUS];

/** Unit vector along the Moon's North rotation axis expressed in Tranquility Base ENU. */
export const MOON_POLE_UNIT_ENU: Vec3 = [0, Math.cos(SITE_LAT_RAD), Math.sin(SITE_LAT_RAD)];

/** Lunar sidereal angular velocity vector `Omega` in Tranquility Base ENU (rad / s). */
export const MOON_OMEGA_VEC_ENU: Vec3 = vecScale(MOON_POLE_UNIT_ENU, MOON_OMEGA);

/** Planetocentric radial vector `r` from Moon center to ENU position `posEnu` (m). */
export function getRadialVectorFromMoonCenter(posEnu: Vec3): Vec3 {
  return [posEnu[0], posEnu[1], posEnu[2] + MOON_RADIUS];
}

/** Radial altitude above the spherical lunar datum (`||r|| - MOON_RADIUS`, m). */
export function getAltitudeAboveDatum(posEnu: Vec3): number {
  const rx = posEnu[0];
  const ry = posEnu[1];
  const rz = posEnu[2] + MOON_RADIUS;
  return Math.hypot(rx, ry, rz) - MOON_RADIUS;
}

/** Local radial upward unit vector `r / ||r||` at ENU position `posEnu`. */
export function getLocalUpUnitEnu(posEnu: Vec3): Vec3 {
  const rx = posEnu[0];
  const ry = posEnu[1];
  const rz = posEnu[2] + MOON_RADIUS;
  const r = Math.hypot(rx, ry, rz);
  if (r < 1e-6) return [0, 0, 1];
  const invR = 1 / r;
  return [rx * invR, ry * invR, rz * invR];
}

/** Point-mass spherical lunar gravitational acceleration `-mu / r^3 * r` (m / s^2). */
export function computePointMassGravityEnu(posEnu: Vec3): Vec3 {
  const rx = posEnu[0];
  const ry = posEnu[1];
  const rz = posEnu[2] + MOON_RADIUS;
  const r2 = rx * rx + ry * ry + rz * rz;
  const r = Math.sqrt(r2);
  if (r < 1e-3) return ZERO_VEC3;
  const factor = -MOON_MU / (r2 * r);
  return [rx * factor, ry * factor, rz * factor];
}

/**
 * Lunar J2 zonal oblateness gravitational acceleration perturbation in Local ENU (m / s^2):
 *   `g_J2 = -(3/2) * J2 * (mu * R^2 / r^5) * [ (1 - 5*(z_p/r)^2) * r + 2 * z_p * k_pole ]`
 * where `z_p = r · k_pole`.
 */
export function computeJ2GravityEnu(posEnu: Vec3): Vec3 {
  const rx = posEnu[0];
  const ry = posEnu[1];
  const rz = posEnu[2] + MOON_RADIUS;
  const r2 = rx * rx + ry * ry + rz * rz;
  const r = Math.sqrt(r2);
  if (r < 1e-3) return ZERO_VEC3;

  const r5 = r2 * r2 * r;
  const zp = rx * MOON_POLE_UNIT_ENU[0] + ry * MOON_POLE_UNIT_ENU[1] + rz * MOON_POLE_UNIT_ENU[2];
  const sinLatSq = (zp * zp) / r2;
  const coeff = -1.5 * MOON_J2 * ((MOON_MU * MOON_RADIUS * MOON_RADIUS) / r5);
  const radialScale = 1 - 5 * sinLatSq;
  const poleScale = 2 * zp;

  return [
    coeff * (radialScale * rx + poleScale * MOON_POLE_UNIT_ENU[0]),
    coeff * (radialScale * ry + poleScale * MOON_POLE_UNIT_ENU[1]),
    coeff * (radialScale * rz + poleScale * MOON_POLE_UNIT_ENU[2]),
  ];
}

/**
 * Rotating-Moon apparent acceleration (Coriolis + centrifugal) in Local ENU (m / s^2):
 *   `a_rot = -2 * (Omega × v) - Omega × (Omega × r)`.
 */
export function computeCoriolisAndCentrifugalEnu(posEnu: Vec3, velEnu: Vec3): Vec3 {
  const r = getRadialVectorFromMoonCenter(posEnu);
  const coriolis = vecScale(vecCross(MOON_OMEGA_VEC_ENU, velEnu), -2);
  const omegaCrossR = vecCross(MOON_OMEGA_VEC_ENU, r);
  const centrifugal = vecScale(vecCross(MOON_OMEGA_VEC_ENU, omegaCrossR), -1);
  return vecAdd(coriolis, centrifugal);
}

/**
 * Total gravitational + optional rotating-frame acceleration in Local Tranquility Base ENU (m / s^2).
 */
export function computeLunarGravityEnu(
  posEnu: Vec3,
  velEnu: Vec3,
  perturbations: Pick<PerturbationConfig, "j2Gravity" | "coriolisAndCentrifugal">
): Vec3 {
  let acc = computePointMassGravityEnu(posEnu);
  if (perturbations.j2Gravity) {
    acc = vecAdd(acc, computeJ2GravityEnu(posEnu));
  }
  if (perturbations.coriolisAndCentrifugal) {
    acc = vecAdd(acc, computeCoriolisAndCentrifugalEnu(posEnu, velEnu));
  }
  return acc;
}

/**
 * Specific orbital mechanical energy `E = 0.5 * ||v||^2 + V(r)` (J / kg = m^2 / s^2)
 * for non-rotating gravitational field (useful for verifying RK4 orbital energy conservation).
 */
export function computeSpecificOrbitalEnergy(
  posEnu: Vec3,
  velEnu: Vec3,
  includeJ2 = false
): number {
  const rVec = getRadialVectorFromMoonCenter(posEnu);
  const r = vecNorm(rVec);
  const kinetic = 0.5 * vecNormSq(velEnu);
  let potential = -MOON_MU / r;
  if (includeJ2) {
    const zp = vecDot(rVec, MOON_POLE_UNIT_ENU);
    const sinLatSq = (zp * zp) / (r * r);
    const ratio = MOON_RADIUS / r;
    potential += (MOON_MU / r) * MOON_J2 * ratio * ratio * 0.5 * (3 * sinLatSq - 1);
  }
  return kinetic + potential;
}
