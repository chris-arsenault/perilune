/**
 * Generic pure-TypeScript 3D wireframe & solid-mesh geometry primitives for
 * `perilune/vector`. Zero DOM, WebGL, or React dependencies.
 */

import type { LineSegmentBatch, SolidMeshBuilder } from "./lineBuffer";
import type { Rgba, Vec3 } from "./types";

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
  const b: [Vec3, Vec3, Vec3, Vec3] = [
    [minX, minY, minZ],
    [maxX, minY, minZ],
    [maxX, maxY, minZ],
    [minX, maxY, minZ],
  ];
  const t: [Vec3, Vec3, Vec3, Vec3] = [
    [minX, minY, maxZ],
    [maxX, minY, maxZ],
    [maxX, maxY, maxZ],
    [minX, maxY, maxZ],
  ];
  batch.pushPolyline(b, color, widthPx, glowWeight, true);
  batch.pushPolyline(t, color, widthPx, glowWeight, true);
  batch.pushSegment(b[0], t[0], color, widthPx, glowWeight);
  batch.pushSegment(b[1], t[1], color, widthPx, glowWeight);
  batch.pushSegment(b[2], t[2], color, widthPx, glowWeight);
  batch.pushSegment(b[3], t[3], color, widthPx, glowWeight);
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
    if (f === undefined) {
      continue;
    }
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
 * Add a watertight axis-aligned solid box prism to a `SolidMeshBuilder`.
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
 * `SolidMeshBuilder`.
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
