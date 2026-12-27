/**
 * Body-agnostic gravitational field and rotating-frame apparent accelerations across
 * local surface ENU (`LOCAL_ENU`) and body-centered inertial (`BODY_INERTIAL`) frames.
 *
 * Geometry:
 * - For `LOCAL_ENU` frames anchored on a spherical body of radius `R`, body center sits at
 *   `(0, 0, -R)` so the planetocentric radial vector is `r = (x, y, z + R)` and the body's
 *   North spin pole unit vector is `k_pole = (0, cos(lat), sin(lat))`.
 * - For `BODY_INERTIAL` frames, body center sits at `(0, 0, 0)` so `r = (x, y, z)`,
 *   `k_pole = (0, 0, 1)`, and rotating-frame Coriolis/centrifugal terms are identically zero.
 */

import {
  DEG_TO_RAD,
  EARTH_INERTIAL_FRAME_DESCRIPTOR,
  EARTH_KSC_FRAME_DESCRIPTOR,
  getCelestialBody,
  MOON_INERTIAL_FRAME_DESCRIPTOR,
  MOON_RADIUS,
  MOON_TRANQUILITY_FRAME_DESCRIPTOR,
  ZERO_VEC3,
  type CelestialBodyConstants,
  type PerturbationConfig,
  type ReferenceFrameDescriptor,
  type Vec3,
} from "../contracts";
import { vecAdd, vecCross, vecDot, vecNorm, vecNormSq, vecScale } from "./vecMath";

/**
 * Precomputed gravitational frame descriptor with cached spin-pole and angular velocity
 * vectors so hot physics RK4 inner loops perform zero per-step trigonometry.
 */
export interface GravityFrame {
  readonly frame: ReferenceFrameDescriptor;
  readonly body: CelestialBodyConstants;
  readonly isInertial: boolean;
  /** Body North spin pole unit vector in this frame's basis. */
  readonly poleUnit: Vec3;
  /** Body sidereal angular velocity vector `omega * poleUnit` (rad / s), or `ZERO_VEC3` for inertial frames. */
  readonly omegaVec: Vec3;
}

/** Precompute a reusable `GravityFrame` for any `ReferenceFrameDescriptor`. */
export function createGravityFrame(frame: ReferenceFrameDescriptor): GravityFrame {
  const body = getCelestialBody(frame.bodyId);
  if (frame.kind === "BODY_INERTIAL") {
    return {
      frame,
      body,
      isInertial: true,
      poleUnit: [0, 0, 1],
      omegaVec: ZERO_VEC3,
    };
  }
  const latRad = frame.originLatDeg * DEG_TO_RAD;
  const poleY = Math.cos(latRad);
  const poleZ = Math.sin(latRad);
  const poleUnit: Vec3 = [0, poleY, poleZ];
  const omegaVec: Vec3 = [0, body.omegaRadPerSec * poleY, body.omegaRadPerSec * poleZ];
  return {
    frame,
    body,
    isInertial: false,
    poleUnit,
    omegaVec,
  };
}

/** Precomputed GravityFrame for Apollo 11 Tranquility Base Local ENU (`MOON_TRANQUILITY_ENU`). */
export const MOON_TRANQUILITY_GRAVITY_FRAME: GravityFrame = createGravityFrame(
  MOON_TRANQUILITY_FRAME_DESCRIPTOR
);

/** Precomputed GravityFrame for KSC LC-39A Local ENU (`EARTH_KSC_ENU`). */
export const EARTH_KSC_GRAVITY_FRAME: GravityFrame = createGravityFrame(EARTH_KSC_FRAME_DESCRIPTOR);

/** Precomputed GravityFrame for Earth-Centered Inertial (`EARTH_INERTIAL`). */
export const EARTH_INERTIAL_GRAVITY_FRAME: GravityFrame = createGravityFrame(
  EARTH_INERTIAL_FRAME_DESCRIPTOR
);

/** Precomputed GravityFrame for Moon-Centered Inertial (`MOON_INERTIAL`). */
export const MOON_INERTIAL_GRAVITY_FRAME: GravityFrame = createGravityFrame(
  MOON_INERTIAL_FRAME_DESCRIPTOR
);

/** Moon center coordinates in Local Tranquility Base ENU frame (m). */
export const MOON_CENTER_ENU: Vec3 = [0, 0, -MOON_RADIUS];

/** Earth North spin pole unit vector in `EARTH_KSC_ENU`. */
export const EARTH_POLE_UNIT_ENU: Vec3 = EARTH_KSC_GRAVITY_FRAME.poleUnit;

/** Earth sidereal angular velocity vector in `EARTH_KSC_ENU` (rad / s). */
export const EARTH_OMEGA_VEC_ENU: Vec3 = EARTH_KSC_GRAVITY_FRAME.omegaVec;

// ---------------------------------------------------------------------------
// Body-Agnostic Spherical Geometry, Gravity & Surface Velocity Decomposition
// ---------------------------------------------------------------------------

/** Planetocentric radial vector `r` from body center to `pos` in `gf` (m). */
export function getRadialVector(pos: Vec3, gf: GravityFrame): Vec3 {
  if (gf.isInertial) {
    return [pos[0], pos[1], pos[2]];
  }
  return [pos[0], pos[1], pos[2] + gf.body.radiusM];
}

/**
 * Radial altitude above the primary body's mean spherical datum (`||r|| - R`, m).
 * Defaults to `MOON_TRANQUILITY_GRAVITY_FRAME` for existing lunar callers.
 */
export function getAltitudeAboveDatum(
  pos: Vec3,
  gf: GravityFrame = MOON_TRANQUILITY_GRAVITY_FRAME
): number {
  const rx = pos[0];
  const ry = pos[1];
  const rz = gf.isInertial ? pos[2] : pos[2] + gf.body.radiusM;
  return Math.hypot(rx, ry, rz) - gf.body.radiusM;
}

/** Local radial upward unit vector `r / ||r||` at `pos` in `gf`. */
export function getLocalUpUnit(pos: Vec3, gf: GravityFrame): Vec3 {
  const rx = pos[0];
  const ry = pos[1];
  const rz = gf.isInertial ? pos[2] : pos[2] + gf.body.radiusM;
  const r = Math.hypot(rx, ry, rz);
  if (r < 1e-6) return [0, 0, 1];
  const invR = 1 / r;
  return [rx * invR, ry * invR, rz * invR];
}

/** Great-circle ground arc distance from the local frame origin `(0, 0, 0)` on the spherical body (m). */
export function getDownrangeArcM(pos: Vec3, gf: GravityFrame): number {
  const horiz = Math.hypot(pos[0], pos[1]);
  const rz = gf.isInertial ? pos[2] : pos[2] + gf.body.radiusM;
  return gf.body.radiusM * Math.atan2(horiz, rz);
}

/** Point-mass spherical gravitational acceleration `-mu / r^3 * r` in `gf` (m / s^2). */
export function computePointMassGravity(pos: Vec3, gf: GravityFrame): Vec3 {
  const rx = pos[0];
  const ry = pos[1];
  const rz = gf.isInertial ? pos[2] : pos[2] + gf.body.radiusM;
  const r2 = rx * rx + ry * ry + rz * rz;
  const r = Math.sqrt(r2);
  if (r < 1e-3) return ZERO_VEC3;
  const factor = -gf.body.muM3PerS2 / (r2 * r);
  return [rx * factor, ry * factor, rz * factor];
}

/**
 * Zonal J2 oblateness gravitational acceleration perturbation in `gf` (m / s^2):
 *   `g_J2 = -(3/2) * J2 * (mu * R^2 / r^5) * [ (1 - 5*(z_p/r)^2) * r + 2 * z_p * k_pole ]`
 * where `z_p = r · k_pole`.
 */
export function computeJ2Gravity(pos: Vec3, gf: GravityFrame): Vec3 {
  const rx = pos[0];
  const ry = pos[1];
  const rz = gf.isInertial ? pos[2] : pos[2] + gf.body.radiusM;
  const r2 = rx * rx + ry * ry + rz * rz;
  const r = Math.sqrt(r2);
  if (r < 1e-3) return ZERO_VEC3;

  const r5 = r2 * r2 * r;
  const [px, py, pz] = gf.poleUnit;
  const zp = rx * px + ry * py + rz * pz;
  const sinLatSq = (zp * zp) / r2;
  const coeff = -1.5 * gf.body.j2 * ((gf.body.muM3PerS2 * gf.body.radiusM * gf.body.radiusM) / r5);
  const radialScale = 1 - 5 * sinLatSq;
  const poleScale = 2 * zp;

  return [
    coeff * (radialScale * rx + poleScale * px),
    coeff * (radialScale * ry + poleScale * py),
    coeff * (radialScale * rz + poleScale * pz),
  ];
}

/**
 * Rotating-frame apparent acceleration (Coriolis + centrifugal) in `gf` (m / s^2):
 *   `a_rot = -2 * (Omega × v) - Omega × (Omega × r)`.
 * Identically zero for `BODY_INERTIAL` frames.
 */
export function computeCoriolisAndCentrifugal(pos: Vec3, vel: Vec3, gf: GravityFrame): Vec3 {
  if (gf.isInertial) {
    return ZERO_VEC3;
  }
  const r = getRadialVector(pos, gf);
  const coriolis = vecScale(vecCross(gf.omegaVec, vel), -2);
  const omegaCrossR = vecCross(gf.omegaVec, r);
  const centrifugal = vecScale(vecCross(gf.omegaVec, omegaCrossR), -1);
  return vecAdd(coriolis, centrifugal);
}

/**
 * Total gravitational + optional J2 + optional rotating-frame acceleration in `gf` (m / s^2).
 */
export function computeGravity(
  pos: Vec3,
  vel: Vec3,
  gf: GravityFrame,
  perturbations: Pick<PerturbationConfig, "j2Gravity" | "coriolisAndCentrifugal">
): Vec3 {
  let acc = computePointMassGravity(pos, gf);
  if (perturbations.j2Gravity) {
    acc = vecAdd(acc, computeJ2Gravity(pos, gf));
  }
  if (!gf.isInertial && perturbations.coriolisAndCentrifugal) {
    acc = vecAdd(acc, computeCoriolisAndCentrifugal(pos, vel, gf));
  }
  return acc;
}

/**
 * Decompose velocity `vel` at position `pos` in `gf` into local radial (vertical) and
 * tangential (horizontal) components relative to the spherical body surface.
 */
export function decomposeSurfaceVelocity(
  pos: Vec3,
  vel: Vec3,
  gf: GravityFrame
): {
  readonly localUp: Vec3;
  readonly verticalSpeedMps: number;
  readonly horizontalSpeedMps: number;
  readonly horizontalVel: Vec3;
} {
  const localUp = getLocalUpUnit(pos, gf);
  const verticalSpeedMps = vecDot(vel, localUp);
  const horizontalVel: Vec3 = [
    vel[0] - verticalSpeedMps * localUp[0],
    vel[1] - verticalSpeedMps * localUp[1],
    vel[2] - verticalSpeedMps * localUp[2],
  ];
  const horizontalSpeedMps = vecNorm(horizontalVel);
  return { localUp, verticalSpeedMps, horizontalSpeedMps, horizontalVel };
}

/**
 * Specific orbital mechanical energy `E = 0.5 * ||v||^2 + V(r)` (J / kg = m^2 / s^2)
 * for non-rotating gravitational field (useful for verifying RK4 orbital energy conservation).
 */
export function computeSpecificOrbitalEnergy(
  pos: Vec3,
  vel: Vec3,
  includeJ2 = false,
  gf: GravityFrame = MOON_TRANQUILITY_GRAVITY_FRAME
): number {
  const rVec = getRadialVector(pos, gf);
  const r = vecNorm(rVec);
  const kinetic = 0.5 * vecNormSq(vel);
  let potential = -gf.body.muM3PerS2 / r;
  if (includeJ2) {
    const zp = vecDot(rVec, gf.poleUnit);
    const sinLatSq = (zp * zp) / (r * r);
    const ratio = gf.body.radiusM / r;
    potential += (gf.body.muM3PerS2 / r) * gf.body.j2 * ratio * ratio * 0.5 * (3 * sinLatSq - 1);
  }
  return kinetic + potential;
}

// ---------------------------------------------------------------------------
// Lunar Tranquility Base ENU Delegating Helpers
// ---------------------------------------------------------------------------

/** Planetocentric radial vector `r` from Moon center to ENU position `posEnu` (m). */
export function getRadialVectorFromMoonCenter(posEnu: Vec3): Vec3 {
  return getRadialVector(posEnu, MOON_TRANQUILITY_GRAVITY_FRAME);
}

/** Radial altitude above the spherical lunar datum (`||r|| - MOON_RADIUS`, m). */
export function getAltitudeAboveSphere(posEnu: Vec3): number {
  return getAltitudeAboveDatum(posEnu, MOON_TRANQUILITY_GRAVITY_FRAME);
}

/** Local radial upward unit vector `r / ||r||` at ENU position `posEnu`. */
export function getLocalUpUnitEnu(posEnu: Vec3): Vec3 {
  return getLocalUpUnit(posEnu, MOON_TRANQUILITY_GRAVITY_FRAME);
}

/** Point-mass spherical lunar gravitational acceleration `-mu / r^3 * r` (m / s^2). */
export function computePointMassGravityEnu(posEnu: Vec3): Vec3 {
  return computePointMassGravity(posEnu, MOON_TRANQUILITY_GRAVITY_FRAME);
}

/** Lunar J2 zonal oblateness gravitational acceleration perturbation in Local ENU (m / s^2). */
export function computeJ2GravityEnu(posEnu: Vec3): Vec3 {
  return computeJ2Gravity(posEnu, MOON_TRANQUILITY_GRAVITY_FRAME);
}

/** Rotating-Moon apparent acceleration (Coriolis + centrifugal) in Local ENU (m / s^2). */
export function computeCoriolisAndCentrifugalEnu(posEnu: Vec3, velEnu: Vec3): Vec3 {
  return computeCoriolisAndCentrifugal(posEnu, velEnu, MOON_TRANQUILITY_GRAVITY_FRAME);
}

/** Total gravitational + optional rotating-frame acceleration in Local Tranquility Base ENU (m / s^2). */
export function computeLunarGravityEnu(
  posEnu: Vec3,
  velEnu: Vec3,
  perturbations: Pick<PerturbationConfig, "j2Gravity" | "coriolisAndCentrifugal">
): Vec3 {
  return computeGravity(posEnu, velEnu, MOON_TRANQUILITY_GRAVITY_FRAME, perturbations);
}

// ---------------------------------------------------------------------------
// Earth KSC LC-39A ENU Delegating Helpers
// ---------------------------------------------------------------------------

/** Geocentric radial vector `r` from Earth center to `posEnu` in `EARTH_KSC_ENU` (m). */
export function getEarthRadialVector(posEnu: Vec3): Vec3 {
  return getRadialVector(posEnu, EARTH_KSC_GRAVITY_FRAME);
}

/** Exact spherical altitude `||r_earth|| - EARTH_RADIUS` above mean Earth datum (m). */
export function getEarthAltitudeM(posEnu: Vec3): number {
  return getAltitudeAboveDatum(posEnu, EARTH_KSC_GRAVITY_FRAME);
}

/** Local radial upward unit vector `r / ||r||` at `posEnu` in `EARTH_KSC_ENU`. */
export function getEarthLocalUpUnitEnu(posEnu: Vec3): Vec3 {
  return getLocalUpUnit(posEnu, EARTH_KSC_GRAVITY_FRAME);
}

/** Great-circle ground arc distance downrange from KSC LC-39A origin `(0, 0, 0)` (m). */
export function getEarthDownrangeM(posEnu: Vec3): number {
  return getDownrangeArcM(posEnu, EARTH_KSC_GRAVITY_FRAME);
}

/**
 * Total Earth gravitational + optional J2 oblateness + optional rotating-Earth Coriolis &
 * centrifugal acceleration in `EARTH_KSC_ENU` (m / s^2).
 */
export function computeEarthGravityEnu(
  posEnu: Vec3,
  velEnu: Vec3,
  perturbations: Pick<PerturbationConfig, "j2Gravity" | "coriolisAndCentrifugal">
): Vec3 {
  return computeGravity(posEnu, velEnu, EARTH_KSC_GRAVITY_FRAME, perturbations);
}
