/**
 * Apollo-specific procedural geometry helpers + re-exports of canonical
 * generic 3D primitives from `../../vector-engine`.
 *
 * Zero DOM, WebGL, or React dependencies.
 */

import type { Vec3 } from "../../contracts";
import type { Vec3Mut } from "../math";

export {
  addSolidBox,
  addSolidFrustum,
  pushWireBox,
  pushWireFrustumZ,
  type WireFrustumZOptions,
} from "../../vector-engine";

/**
 * Rotate a nozzle/engine-local vector by `R_y(pitchAboutYRad) * R_x(lateralAboutXRad)`.
 *
 * Used identically by both the LM-5 TRW LMDE gimbal (pitch about +Y, roll about +X)
 * and Saturn V F-1 / J-2 gimbals (pitch about +Y, yaw about +X).
 */
export function applyGimbalRotation(
  localVec: Vec3,
  pitchAboutYRad: number,
  lateralAboutXRad: number
): Vec3Mut {
  const cx = Math.cos(lateralAboutXRad);
  const sx = Math.sin(lateralAboutXRad);
  const cy = Math.cos(pitchAboutYRad);
  const sy = Math.sin(pitchAboutYRad);

  // First rotate around +X
  const x1 = localVec[0];
  const y1 = localVec[1] * cx - localVec[2] * sx;
  const z1 = localVec[1] * sx + localVec[2] * cx;

  // Then rotate around +Y
  return [x1 * cy + z1 * sy, y1, -x1 * sy + z1 * cy];
}

/**
 * Exact spherical curvature vertical drop (m, `<= 0`) relative to a local ENU
 * tangent plane at `(0, 0)` for a celestial body of mean radius `radiusM`.
 */
export function sphericalCurvatureDropM(
  x: number,
  y: number,
  radiusM: number,
  maxRadiusFraction = 0.99995
): number {
  const rSq = x * x + y * y;
  const r0Sq = radiusM * radiusM;
  const maxR = radiusM * maxRadiusFraction;
  const maxRSq = maxR * maxR;
  const clampedRSq = rSq < maxRSq ? rSq : maxRSq;
  return Math.sqrt(Math.max(0, r0Sq - clampedRSq)) - radiusM;
}
