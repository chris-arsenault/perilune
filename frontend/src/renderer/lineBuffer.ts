/**
 * Dynamic instanced line-segment batch builder and solid depth-occluder mesh
 * containers. Pure TypeScript (zero WebGL / DOM dependencies).
 *
 * Each line segment instance packs 12 float32 values (48 bytes):
 *   [0..2]  p0 (x, y, z)
 *   [3..5]  p1 (x, y, z)
 *   [6..9]  color (r, g, b, a)
 *   [10]    widthPx (nominal screen-space thickness in CSS pixels)
 *   [11]    glowWeight (0 = crisp non-bloom wireframe, >0 = HDR bloom intensity)
 */

import type { Quat, Vec3 } from "../contracts";
import { vec3Add, vec3Cross, vec3Length, vec3Normalize, vec3Scale, vec3Sub } from "./math";
import type { Rgba } from "./palette";

/** Number of float32 attributes per instanced line segment. */
export const LINE_INSTANCE_STRIDE_FLOATS = 12;

/** Byte stride per instanced line segment. */
export const LINE_INSTANCE_STRIDE_BYTES = LINE_INSTANCE_STRIDE_FLOATS * 4;

/** Solid triangle mesh used strictly for Pass 1 hidden-line depth pre-pass. */
export interface SolidMeshData {
  /** Interleaved `x, y, z` vertex positions in the mesh's local coordinate frame. */
  positions: Float32Array;
  /** Triangle vertex indices (3 per triangle). */
  indices: Uint32Array;
}

/**
 * Reusable auto-growing float32 buffer of instanced line segments.
 */
export class LineSegmentBatch {
  private buffer: Float32Array;
  private count = 0;

  constructor(initialCapacitySegments = 2048) {
    this.buffer = new Float32Array(
      Math.max(16, initialCapacitySegments) * LINE_INSTANCE_STRIDE_FLOATS
    );
  }

  /** Reset segment count to zero without reallocating backing memory. */
  reset(): void {
    this.count = 0;
  }

  /** Number of segments currently stored. */
  get segmentCount(): number {
    return this.count;
  }

  /** Tight float32 view of populated segment data for GPU upload. */
  getDataView(): Float32Array {
    return this.buffer.subarray(0, this.count * LINE_INSTANCE_STRIDE_FLOATS);
  }

  private ensureCapacity(extraSegments: number): void {
    const required = this.count + extraSegments;
    const capacity = this.buffer.length / LINE_INSTANCE_STRIDE_FLOATS;
    if (required <= capacity) {
      return;
    }
    let nextCapacity = Math.max(capacity * 2, 256);
    while (nextCapacity < required) {
      nextCapacity *= 2;
    }
    const next = new Float32Array(nextCapacity * LINE_INSTANCE_STRIDE_FLOATS);
    next.set(this.buffer.subarray(0, this.count * LINE_INSTANCE_STRIDE_FLOATS));
    this.buffer = next;
  }

  /** Push a single line segment `(p0 -> p1)`. */
  pushSegment(p0: Vec3, p1: Vec3, color: Rgba, widthPx = 1.4, glowWeight = 0): void {
    this.ensureCapacity(1);
    const o = this.count * LINE_INSTANCE_STRIDE_FLOATS;
    const b = this.buffer;
    b[o] = p0[0];
    b[o + 1] = p0[1];
    b[o + 2] = p0[2];
    b[o + 3] = p1[0];
    b[o + 4] = p1[1];
    b[o + 5] = p1[2];
    b[o + 6] = color[0];
    b[o + 7] = color[1];
    b[o + 8] = color[2];
    b[o + 9] = color[3];
    b[o + 10] = widthPx;
    b[o + 11] = glowWeight;
    this.count += 1;
  }

  /** Push an open or closed polyline of connected segments. */
  pushPolyline(
    points: readonly Vec3[],
    color: Rgba,
    widthPx = 1.4,
    glowWeight = 0,
    closed = false
  ): void {
    const n = points.length;
    if (n < 2) {
      return;
    }
    const segCount = closed ? n : n - 1;
    this.ensureCapacity(segCount);
    for (let i = 0; i < n - 1; i++) {
      this.pushSegment(points[i], points[i + 1], color, widthPx, glowWeight);
    }
    if (closed && n >= 3) {
      this.pushSegment(points[n - 1], points[0], color, widthPx, glowWeight);
    }
  }

  /**
   * Push a dashed polyline with uniform dash & gap lengths (in meters).
   *
   * Uses an explicit `(drawing, remaining)` state machine rather than
   * floating-point `phase % cycle` arithmetic so IEEE 754 ULP rounding can
   * never stall cursor advancement.
   */
  pushDashedPolyline(
    points: readonly Vec3[],
    color: Rgba,
    widthPx: number,
    glowWeight: number,
    dashLengthM: number,
    gapLengthM: number
  ): void {
    if (
      points.length < 2 ||
      !Number.isFinite(dashLengthM) ||
      dashLengthM <= 1e-6 ||
      !Number.isFinite(gapLengthM)
    ) {
      return;
    }
    const safeGap = Math.max(gapLengthM, 0);
    const maxSegmentsPerCall = 4096;
    let emitted = 0;
    let drawing = true;
    let remaining = dashLengthM;

    for (let i = 0; i < points.length - 1; i++) {
      if (emitted >= maxSegmentsPerCall) {
        break;
      }
      const a = points[i];
      const b = points[i + 1];
      const d = vec3Sub(b, a);
      const len = vec3Length(d);
      if (!Number.isFinite(len) || len <= 1e-6) {
        continue;
      }
      const dir = vec3Scale(d, 1 / len);
      let cursor = 0;
      const eps = Math.max(1e-9, len * 1e-12);

      while (cursor < len - eps && emitted < maxSegmentsPerCall) {
        const step = Math.min(remaining, len - cursor);
        if (step <= 0) {
          drawing = !drawing;
          remaining = drawing ? dashLengthM : safeGap;
          if (remaining <= 0) {
            drawing = true;
            remaining = dashLengthM;
          }
          continue;
        }
        if (drawing) {
          const p0 = vec3Add(a, vec3Scale(dir, cursor));
          const p1 = vec3Add(a, vec3Scale(dir, cursor + step));
          this.pushSegment(p0, p1, color, widthPx, glowWeight);
          emitted += 1;
        }
        cursor += step;
        remaining -= step;
        if (remaining <= 1e-9) {
          drawing = !drawing;
          remaining = drawing ? dashLengthM : safeGap;
          if (!drawing && remaining <= 1e-9) {
            // Zero-gap degenerate case: remain drawing continuously
            drawing = true;
            remaining = dashLengthM;
          }
        }
      }
    }
  }

  /** Push a circle lying in the plane spanned by orthonormal `(axisU, axisV)`. */
  pushCircle(
    center: Vec3,
    axisU: Vec3,
    axisV: Vec3,
    radius: number,
    segments: number,
    color: Rgba,
    widthPx = 1.3,
    glowWeight = 0
  ): void {
    if (segments < 3 || radius <= 1e-6) {
      return;
    }
    this.ensureCapacity(segments);
    const step = (Math.PI * 2) / segments;
    let prevX = center[0] + axisU[0] * radius;
    let prevY = center[1] + axisU[1] * radius;
    let prevZ = center[2] + axisU[2] * radius;

    for (let i = 1; i <= segments; i++) {
      const ang = i * step;
      const c = Math.cos(ang) * radius;
      const s = Math.sin(ang) * radius;
      const nx = center[0] + axisU[0] * c + axisV[0] * s;
      const ny = center[1] + axisU[1] * c + axisV[1] * s;
      const nz = center[2] + axisU[2] * c + axisV[2] * s;
      this.pushSegment([prevX, prevY, prevZ], [nx, ny, nz], color, widthPx, glowWeight);
      prevX = nx;
      prevY = ny;
      prevZ = nz;
    }
  }

  /** Push a 3D vector arrow with a 4-fin crisp wireframe arrowhead. */
  pushArrow(
    origin: Vec3,
    tip: Vec3,
    color: Rgba,
    widthPx = 2.0,
    glowWeight = 0.35,
    headFraction = 0.18
  ): void {
    const delta = vec3Sub(tip, origin);
    const len = vec3Length(delta);
    if (len <= 1e-5) {
      return;
    }
    this.pushSegment(origin, tip, color, widthPx, glowWeight);

    const dir = vec3Scale(delta, 1 / len);
    const ref: Vec3 = Math.abs(dir[2]) < 0.85 ? [0, 0, 1] : [1, 0, 0];
    const u = vec3Normalize(vec3Cross(dir, ref));
    const v = vec3Cross(dir, u);

    const headLen = Math.max(0.25, len * headFraction);
    const headRad = headLen * 0.34;
    const base = vec3Add(tip, vec3Scale(dir, -headLen));

    const offsets: Vec3[] = [
      vec3Scale(u, headRad),
      vec3Scale(u, -headRad),
      vec3Scale(v, headRad),
      vec3Scale(v, -headRad),
    ];
    for (const off of offsets) {
      const corner = vec3Add(base, off);
      this.pushSegment(tip, corner, color, widthPx * 0.9, glowWeight);
    }
    // Crisp collar ring connecting the 4 fin tips
    const ring = offsets.map((off) => vec3Add(base, off));
    this.pushPolyline(ring, color, widthPx * 0.7, glowWeight * 0.6, true);
  }

  /** Push a flat horizontal crosshair reticle on the XY plane (Z = center[2]). */
  pushHorizontalCrosshair(
    center: Vec3,
    innerRadius: number,
    outerRadius: number,
    color: Rgba,
    widthPx = 1.4,
    glowWeight = 0.35
  ): void {
    const [cx, cy, cz] = center;
    this.pushSegment(
      [cx + innerRadius, cy, cz],
      [cx + outerRadius, cy, cz],
      color,
      widthPx,
      glowWeight
    );
    this.pushSegment(
      [cx - innerRadius, cy, cz],
      [cx - outerRadius, cy, cz],
      color,
      widthPx,
      glowWeight
    );
    this.pushSegment(
      [cx, cy + innerRadius, cz],
      [cx, cy + outerRadius, cz],
      color,
      widthPx,
      glowWeight
    );
    this.pushSegment(
      [cx, cy - innerRadius, cz],
      [cx, cy - outerRadius, cz],
      color,
      widthPx,
      glowWeight
    );
  }

  /**
   * Transform segments `[startIndex, segmentCount)` in-place with zero heap allocations:
   * applies `p' = offset + R(attitudeQuat) * (scale * p)` and optional color/width/glow tinting.
   */
  transformSegments(
    startIndex: number,
    offset: Vec3,
    attitudeQuat?: Quat,
    scale = 1,
    colorTint?: Rgba,
    colorMix = 0,
    widthScale = 1,
    glowBoost = 0
  ): void {
    const start = Number.isFinite(startIndex)
      ? Math.max(0, Math.min(Math.trunc(startIndex), this.count))
      : this.count;
    if (start >= this.count) {
      return;
    }

    const b = this.buffer;
    const ox = Number.isFinite(offset[0]) ? offset[0] : 0;
    const oy = Number.isFinite(offset[1]) ? offset[1] : 0;
    const oz = Number.isFinite(offset[2]) ? offset[2] : 0;
    const safeScale = Number.isFinite(scale) ? scale : 1;
    const hasRot = attitudeQuat !== undefined;
    let r00 = 1,
      r01 = 0,
      r02 = 0;
    let r10 = 0,
      r11 = 1,
      r12 = 0;
    let r20 = 0,
      r21 = 0,
      r22 = 1;

    if (hasRot) {
      const len = Math.hypot(attitudeQuat[0], attitudeQuat[1], attitudeQuat[2], attitudeQuat[3]);
      const inv = Number.isFinite(len) && len > 1e-12 ? 1 / len : 0;
      const w = inv > 0 ? attitudeQuat[0] * inv : 1;
      const qx = inv > 0 ? attitudeQuat[1] * inv : 0;
      const qy = inv > 0 ? attitudeQuat[2] * inv : 0;
      const qz = inv > 0 ? attitudeQuat[3] * inv : 0;
      const xx = qx * qx;
      const yy = qy * qy;
      const zz = qz * qz;
      const xy = qx * qy;
      const xz = qx * qz;
      const yz = qy * qz;
      const wx = w * qx;
      const wy = w * qy;
      const wz = w * qz;
      r00 = 1 - 2 * (yy + zz);
      r01 = 2 * (xy - wz);
      r02 = 2 * (xz + wy);
      r10 = 2 * (xy + wz);
      r11 = 1 - 2 * (xx + zz);
      r12 = 2 * (yz - wx);
      r20 = 2 * (xz - wy);
      r21 = 2 * (yz + wx);
      r22 = 1 - 2 * (xx + yy);
    }

    const rawMix = Number.isFinite(colorMix) ? colorMix : 0;
    const mix = colorTint ? Math.max(0, Math.min(1, rawMix)) : 0;
    const invMix = 1 - mix;
    const tr = colorTint && Number.isFinite(colorTint[0]) ? colorTint[0] : 0;
    const tg = colorTint && Number.isFinite(colorTint[1]) ? colorTint[1] : 0;
    const tb = colorTint && Number.isFinite(colorTint[2]) ? colorTint[2] : 0;
    const ta = colorTint && Number.isFinite(colorTint[3]) ? colorTint[3] : 1;
    const applyTint = colorTint !== undefined && (mix > 0 || ta !== 1);
    const safeWidthScale = Number.isFinite(widthScale) ? widthScale : 1;
    const safeGlowBoost = Number.isFinite(glowBoost) ? glowBoost : 0;

    for (let i = start; i < this.count; i++) {
      const o = i * LINE_INSTANCE_STRIDE_FLOATS;
      const x0 = b[o] * safeScale;
      const y0 = b[o + 1] * safeScale;
      const z0 = b[o + 2] * safeScale;
      const x1 = b[o + 3] * safeScale;
      const y1 = b[o + 4] * safeScale;
      const z1 = b[o + 5] * safeScale;

      if (hasRot) {
        b[o] = r00 * x0 + r01 * y0 + r02 * z0 + ox;
        b[o + 1] = r10 * x0 + r11 * y0 + r12 * z0 + oy;
        b[o + 2] = r20 * x0 + r21 * y0 + r22 * z0 + oz;
        b[o + 3] = r00 * x1 + r01 * y1 + r02 * z1 + ox;
        b[o + 4] = r10 * x1 + r11 * y1 + r12 * z1 + oy;
        b[o + 5] = r20 * x1 + r21 * y1 + r22 * z1 + oz;
      } else {
        b[o] = x0 + ox;
        b[o + 1] = y0 + oy;
        b[o + 2] = z0 + oz;
        b[o + 3] = x1 + ox;
        b[o + 4] = y1 + oy;
        b[o + 5] = z1 + oz;
      }

      if (applyTint) {
        b[o + 6] = b[o + 6] * invMix + tr * mix;
        b[o + 7] = b[o + 7] * invMix + tg * mix;
        b[o + 8] = b[o + 8] * invMix + tb * mix;
        b[o + 9] = b[o + 9] * ta;
      }
      if (safeWidthScale !== 1) {
        b[o + 10] *= safeWidthScale;
      }
      if (safeGlowBoost !== 0) {
        b[o + 11] = Math.max(0, Math.min(1.5, b[o + 11] + safeGlowBoost));
      }
    }
  }
}

/**
 * Helper for assembling watertight solid triangle meshes (Pass 1 depth occluders).
 */
export class SolidMeshBuilder {
  private readonly positions: number[] = [];
  private readonly indices: number[] = [];

  addVertex(x: number, y: number, z: number): number {
    const idx = this.positions.length / 3;
    this.positions.push(x, y, z);
    return idx;
  }

  addTriangle(i0: number, i1: number, i2: number): void {
    this.indices.push(i0, i1, i2);
  }

  addQuad(i0: number, i1: number, i2: number, i3: number): void {
    this.indices.push(i0, i1, i2, i0, i2, i3);
  }

  /** Add a closed convex prism between two planar N-gons (bottom -> top, CCW viewed from +Z). */
  addClosedPrism(bottomRing: readonly Vec3[], topRing: readonly Vec3[]): void {
    const n = bottomRing.length;
    if (n < 3 || topRing.length !== n) {
      return;
    }
    const bStart = this.positions.length / 3;
    for (let i = 0; i < n; i++) {
      this.addVertex(bottomRing[i][0], bottomRing[i][1], bottomRing[i][2]);
    }
    const tStart = this.positions.length / 3;
    for (let i = 0; i < n; i++) {
      this.addVertex(topRing[i][0], topRing[i][1], topRing[i][2]);
    }

    // Side faces
    for (let i = 0; i < n; i++) {
      const next = (i + 1) % n;
      this.addQuad(bStart + i, bStart + next, tStart + next, tStart + i);
    }

    // Top cap fan (CCW)
    for (let i = 1; i < n - 1; i++) {
      this.addTriangle(tStart, tStart + i, tStart + i + 1);
    }

    // Bottom cap fan (CW from +Z = outward -Z)
    for (let i = 1; i < n - 1; i++) {
      this.addTriangle(bStart, bStart + i + 1, bStart + i);
    }
  }

  build(): SolidMeshData {
    return {
      positions: new Float32Array(this.positions),
      indices: new Uint32Array(this.indices),
    };
  }
}
