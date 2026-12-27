/**
 * Reusable pure-TypeScript procedural wireframe & solid-occluder geometry
 * primitives shared across LM-5 Eagle, Saturn V, KSC LC-39A, and planetary
 * terrain builders.
 *
 * Zero DOM, WebGL, or React dependencies.
 */

import type { Vec3 } from "../../contracts";
import type { LineSegmentBatch, SolidMeshBuilder } from "../lineBuffer";
import type { Vec3Mut } from "../math";
import type { Rgba } from "../palette";

/** Options for building a Z-aligned circular frustum or cylinder wireframe. */
export interface WireFrustumZOptions {
  readonly cx?: number;
  readonly cy?: number;
  readonly zBottom: number;
  readonly zTop: number;
  readonly rBottom: number;
  readonly rTop: number;
  readonly ringSegments: number;
  readonly ribCount: number;
  readonly hoopFracs?: readonly number[];
  readonly ringColor: Rgba;
  readonly ribColor?: Rgba;
  readonly ringWidthPx: number;
  readonly ribWidthPx?: number;
  readonly glowWeight?: number;
  readonly ribGlowScale?: number;
}

/**
 * Push a clean axis-aligned 3D wireframe box (12 edges, zero diagonals).
 */
export function pushWireBox(
  batch: LineSegmentBatch,
  minX: number,
  maxX: number,
  minY: number,
  maxY: number,
  minZ: number,
  maxZ: number,
  color: Rgba,
  widthPx: number,
  glowWeight = 0
): void {
  const b: Vec3[] = [
    [minX, minY, minZ],
    [maxX, minY, minZ],
    [maxX, maxY, minZ],
    [minX, maxY, minZ],
  ];
  const t: Vec3[] = [
    [minX, minY, maxZ],
    [maxX, minY, maxZ],
    [maxX, maxY, maxZ],
    [minX, maxY, maxZ],
  ];
  batch.pushPolyline(b, color, widthPx, glowWeight, true);
  batch.pushPolyline(t, color, widthPx, glowWeight, true);
  for (let i = 0; i < 4; i++) {
    batch.pushSegment(b[i], t[i], color, widthPx, glowWeight);
  }
}

/**
 * Push a clean Z-aligned circular frustum or cylinder wireframe
 * (horizontal hoops + meridional ribs, zero diagonals).
 */
export function pushWireFrustumZ(batch: LineSegmentBatch, opts: WireFrustumZOptions): void {
  const cx = opts.cx ?? 0;
  const cy = opts.cy ?? 0;
  const { zBottom, zTop, rBottom, rTop, ringSegments, ribCount, ringColor, ringWidthPx } = opts;
  const hoopFracs = opts.hoopFracs ?? [0, 1];
  const ribColor = opts.ribColor ?? ringColor;
  const ribWidthPx = opts.ribWidthPx ?? ringWidthPx * 0.85;
  const glowWeight = opts.glowWeight ?? 0;
  const ribGlow = glowWeight * (opts.ribGlowScale ?? 0.6);

  for (let h = 0; h < hoopFracs.length; h++) {
    const f = hoopFracs[h];
    const z = zBottom + (zTop - zBottom) * f;
    const r = rBottom + (rTop - rBottom) * f;
    const isEnd = h === 0 || h === hoopFracs.length - 1;
    batch.pushCircle(
      [cx, cy, z],
      [1, 0, 0],
      [0, 1, 0],
      r,
      ringSegments,
      ringColor,
      isEnd ? ringWidthPx : ringWidthPx * 0.78,
      glowWeight
    );
  }

  for (let i = 0; i < ribCount; i++) {
    const a = (i / ribCount) * Math.PI * 2;
    const ca = Math.cos(a);
    const sa = Math.sin(a);
    batch.pushSegment(
      [cx + ca * rBottom, cy + sa * rBottom, zBottom],
      [cx + ca * rTop, cy + sa * rTop, zTop],
      ribColor,
      ribWidthPx,
      ribGlow
    );
  }
}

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
 * Add a watertight axis-aligned solid box prism to a `SolidMeshBuilder`
 * (used for Pass 1 matte-void depth occluders).
 */
export function addSolidBox(
  builder: SolidMeshBuilder,
  minX: number,
  maxX: number,
  minY: number,
  maxY: number,
  minZ: number,
  maxZ: number
): void {
  const b: Vec3[] = [
    [minX, minY, minZ],
    [maxX, minY, minZ],
    [maxX, maxY, minZ],
    [minX, maxY, minZ],
  ];
  const t: Vec3[] = [
    [minX, minY, maxZ],
    [maxX, minY, maxZ],
    [maxX, maxY, maxZ],
    [minX, maxY, maxZ],
  ];
  builder.addClosedPrism(b, t);
}

/**
 * Add a watertight Z-aligned circular frustum or cylinder solid prism to a
 * `SolidMeshBuilder` (used for Pass 1 matte-void depth occluders).
 */
export function addSolidFrustum(
  builder: SolidMeshBuilder,
  zBottom: number,
  zTop: number,
  rBottom: number,
  rTop: number,
  segs = 18,
  cx = 0,
  cy = 0
): void {
  const bot: Vec3[] = [];
  const top: Vec3[] = [];
  for (let i = 0; i < segs; i++) {
    const a = (i / segs) * Math.PI * 2;
    const ca = Math.cos(a);
    const sa = Math.sin(a);
    bot.push([cx + ca * rBottom, cy + sa * rBottom, zBottom]);
    top.push([cx + ca * rTop, cy + sa * rTop, zTop]);
  }
  builder.addClosedPrism(bot, top);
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
