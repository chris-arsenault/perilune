/**
 * Dynamic instanced line-segment batch builder, per-vertex colored triangle
 * fill batch builder, and solid triangle mesh containers with normal &
 * silhouette extraction. Pure TypeScript (zero WebGL / DOM / React dependencies).
 *
 * Each line segment instance packs 12 float32 values (48 bytes):
 *   [0..2]  p0 (x, y, z)
 *   [3..5]  p1 (x, y, z)
 *   [6..9]  color (r, g, b, a)
 *   [10]    widthPx (nominal screen-space thickness in CSS pixels)
 *   [11]    glowWeight (0 = crisp non-bloom wireframe, >0 = HDR bloom intensity)
 *
 * Each `FillBatch` triangle vertex packs 8 float32 values (32 bytes):
 *   [0..2]  position (x, y, z)
 *   [3..6]  color (r, g, b, a)
 *   [7]     glowWeight (0 = flat non-bloom fill, >0 = HDR bloom intensity)
 */

import { vec3Add, vec3Cross, vec3Length, vec3Normalize, vec3Scale, vec3Sub } from "./math";
import type { Quat, Rgba, Vec2, Vec3 } from "./types";

/** Number of float32 attributes per instanced line segment. */
export const LINE_INSTANCE_STRIDE_FLOATS = 12;

/** Byte stride per instanced line segment. */
export const LINE_INSTANCE_STRIDE_BYTES = LINE_INSTANCE_STRIDE_FLOATS * 4;

/** Number of float32 attributes per instanced silhouette edge (`p0, p1, nA, nB`). */
export const SILHOUETTE_INSTANCE_STRIDE_FLOATS = 12;

/** Byte stride per instanced silhouette edge (48 bytes). */
export const SILHOUETTE_INSTANCE_STRIDE_BYTES = SILHOUETTE_INSTANCE_STRIDE_FLOATS * 4;

/** Number of float32 attributes per `FillBatch` triangle vertex (`pos.xyz, color.rgba, glow`). */
export const FILL_VERTEX_STRIDE_FLOATS = 8;

/** Byte stride per `FillBatch` triangle vertex (32 bytes). */
export const FILL_VERTEX_STRIDE_BYTES = FILL_VERTEX_STRIDE_FLOATS * 4;

/** Solid triangle mesh used for lit surfaces & hidden-line depth occlusion. */
export interface SolidMeshData {
  /** Interleaved `x, y, z` vertex positions in the mesh's local coordinate frame. */
  positions: Float32Array;
  /** Triangle vertex indices (3 per triangle). */
  indices: Uint32Array;
  /** Optional precomputed unit vertex normals (same length as `positions`). */
  normals?: Float32Array;
}

/**
 * Reusable auto-growing float32 buffer of instanced 2D/3D line segments.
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

  private writeSegmentRaw(
    x0: number,
    y0: number,
    z0: number,
    x1: number,
    y1: number,
    z1: number,
    color: Rgba,
    widthPx: number,
    glowWeight: number
  ): void {
    this.ensureCapacity(1);
    const o = this.count * LINE_INSTANCE_STRIDE_FLOATS;
    const b = this.buffer;
    b[o] = x0;
    b[o + 1] = y0;
    b[o + 2] = z0;
    b[o + 3] = x1;
    b[o + 4] = y1;
    b[o + 5] = z1;
    b[o + 6] = color[0];
    b[o + 7] = color[1];
    b[o + 8] = color[2];
    b[o + 9] = color[3];
    b[o + 10] = widthPx;
    b[o + 11] = glowWeight;
    this.count += 1;
  }

  /** Push a single 3D line segment `(p0 -> p1)`. */
  pushSegment(p0: Vec3, p1: Vec3, color: Rgba, widthPx = 1.4, glowWeight = 0): void {
    this.writeSegmentRaw(p0[0], p0[1], p0[2], p1[0], p1[1], p1[2], color, widthPx, glowWeight);
  }

  /** Push a single 2D line segment `(p0 -> p1)` at plane `z` (default `0`). */
  pushSegment2D(p0: Vec2, p1: Vec2, color: Rgba, widthPx = 1.4, glowWeight = 0, z = 0): void {
    this.writeSegmentRaw(p0[0], p0[1], z, p1[0], p1[1], z, color, widthPx, glowWeight);
  }

  /** Push an open or closed 3D polyline of connected segments. */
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
      const a = points[i];
      const b = points[i + 1];
      if (a && b) {
        this.pushSegment(a, b, color, widthPx, glowWeight);
      }
    }
    if (closed && n >= 3) {
      const last = points[n - 1];
      const first = points[0];
      if (last && first) {
        this.pushSegment(last, first, color, widthPx, glowWeight);
      }
    }
  }

  /** Push an open or closed 2D polyline of connected segments at plane `z` (default `0`). */
  pushPolyline2D(
    points: readonly Vec2[],
    color: Rgba,
    widthPx = 1.4,
    glowWeight = 0,
    closed = false,
    z = 0
  ): void {
    const n = points.length;
    if (n < 2) {
      return;
    }
    const segCount = closed ? n : n - 1;
    this.ensureCapacity(segCount);
    for (let i = 0; i < n - 1; i++) {
      const a = points[i];
      const b = points[i + 1];
      if (a && b) {
        this.writeSegmentRaw(a[0], a[1], z, b[0], b[1], z, color, widthPx, glowWeight);
      }
    }
    if (closed && n >= 3) {
      const last = points[n - 1];
      const first = points[0];
      if (last && first) {
        this.writeSegmentRaw(
          last[0],
          last[1],
          z,
          first[0],
          first[1],
          z,
          color,
          widthPx,
          glowWeight
        );
      }
    }
  }

  /**
   * Push a 3D dashed polyline with uniform dash & gap lengths (in world units).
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
      if (!a || !b) {
        continue;
      }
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

  /** Push a 2D dashed polyline with uniform dash & gap lengths at plane `z` (default `0`). */
  pushDashedPolyline2D(
    points: readonly Vec2[],
    color: Rgba,
    widthPx: number,
    glowWeight: number,
    dashLength: number,
    gapLength: number,
    z = 0
  ): void {
    if (
      points.length < 2 ||
      !Number.isFinite(dashLength) ||
      dashLength <= 1e-6 ||
      !Number.isFinite(gapLength)
    ) {
      return;
    }
    const safeGap = Math.max(gapLength, 0);
    const maxSegmentsPerCall = 4096;
    let emitted = 0;
    let drawing = true;
    let remaining = dashLength;

    for (let i = 0; i < points.length - 1; i++) {
      if (emitted >= maxSegmentsPerCall) {
        break;
      }
      const a = points[i];
      const b = points[i + 1];
      if (!a || !b) {
        continue;
      }
      const dx = b[0] - a[0];
      const dy = b[1] - a[1];
      const len = Math.hypot(dx, dy);
      if (!Number.isFinite(len) || len <= 1e-6) {
        continue;
      }
      const invLen = 1 / len;
      const dirX = dx * invLen;
      const dirY = dy * invLen;
      let cursor = 0;
      const eps = Math.max(1e-9, len * 1e-12);

      while (cursor < len - eps && emitted < maxSegmentsPerCall) {
        const step = Math.min(remaining, len - cursor);
        if (step <= 0) {
          drawing = !drawing;
          remaining = drawing ? dashLength : safeGap;
          if (remaining <= 0) {
            drawing = true;
            remaining = dashLength;
          }
          continue;
        }
        if (drawing) {
          this.writeSegmentRaw(
            a[0] + dirX * cursor,
            a[1] + dirY * cursor,
            z,
            a[0] + dirX * (cursor + step),
            a[1] + dirY * (cursor + step),
            z,
            color,
            widthPx,
            glowWeight
          );
          emitted += 1;
        }
        cursor += step;
        remaining -= step;
        if (remaining <= 1e-9) {
          drawing = !drawing;
          remaining = drawing ? dashLength : safeGap;
          if (!drawing && remaining <= 1e-9) {
            drawing = true;
            remaining = dashLength;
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
      this.writeSegmentRaw(prevX, prevY, prevZ, nx, ny, nz, color, widthPx, glowWeight);
      prevX = nx;
      prevY = ny;
      prevZ = nz;
    }
  }

  /** Push a 2D circle in the XY plane at `z` (default `0`). */
  pushCircle2D(
    center: Vec2,
    radius: number,
    segments: number,
    color: Rgba,
    widthPx = 1.3,
    glowWeight = 0,
    z = 0
  ): void {
    if (segments < 3 || !Number.isFinite(radius) || radius <= 1e-6) {
      return;
    }
    this.ensureCapacity(segments);
    const step = (Math.PI * 2) / segments;
    const cx = center[0];
    const cy = center[1];
    let prevX = cx + radius;
    let prevY = cy;

    for (let i = 1; i <= segments; i++) {
      const ang = i * step;
      const nx = cx + Math.cos(ang) * radius;
      const ny = cy + Math.sin(ang) * radius;
      this.writeSegmentRaw(prevX, prevY, z, nx, ny, z, color, widthPx, glowWeight);
      prevX = nx;
      prevY = ny;
    }
  }

  /** Push an axis-aligned 2D rectangle outline at plane `z` (default `0`). */
  pushRect2D(
    x: number,
    y: number,
    width: number,
    height: number,
    color: Rgba,
    widthPx = 1.4,
    glowWeight = 0,
    z = 0
  ): void {
    if (!Number.isFinite(width) || !Number.isFinite(height)) {
      return;
    }
    const x1 = x + width;
    const y1 = y + height;
    this.ensureCapacity(4);
    this.writeSegmentRaw(x, y, z, x1, y, z, color, widthPx, glowWeight);
    this.writeSegmentRaw(x1, y, z, x1, y1, z, color, widthPx, glowWeight);
    this.writeSegmentRaw(x1, y1, z, x, y1, z, color, widthPx, glowWeight);
    this.writeSegmentRaw(x, y1, z, x, y, z, color, widthPx, glowWeight);
  }

  /** Push a closed 2D polygon outline at plane `z` (default `0`). */
  pushPolygon2D(points: readonly Vec2[], color: Rgba, widthPx = 1.4, glowWeight = 0, z = 0): void {
    this.pushPolyline2D(points, color, widthPx, glowWeight, true, z);
  }

  /** Push a 2D circular arc from `startAngleRad` to `endAngleRad` at plane `z` (default `0`). */
  pushArc2D(
    center: Vec2,
    radius: number,
    startAngleRad: number,
    endAngleRad: number,
    segments: number,
    color: Rgba,
    widthPx = 1.3,
    glowWeight = 0,
    z = 0
  ): void {
    const segCount = Math.floor(segments);
    if (
      segCount < 1 ||
      !Number.isFinite(radius) ||
      radius <= 1e-6 ||
      !Number.isFinite(startAngleRad) ||
      !Number.isFinite(endAngleRad)
    ) {
      return;
    }
    const span = endAngleRad - startAngleRad;
    if (Math.abs(span) <= 1e-9) {
      return;
    }
    this.ensureCapacity(segCount);
    const step = span / segCount;
    const cx = center[0];
    const cy = center[1];
    let prevX = cx + Math.cos(startAngleRad) * radius;
    let prevY = cy + Math.sin(startAngleRad) * radius;

    for (let i = 1; i <= segCount; i++) {
      const ang = startAngleRad + i * step;
      const nx = cx + Math.cos(ang) * radius;
      const ny = cy + Math.sin(ang) * radius;
      this.writeSegmentRaw(prevX, prevY, z, nx, ny, z, color, widthPx, glowWeight);
      prevX = nx;
      prevY = ny;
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
    this.writeSegmentRaw(
      cx + innerRadius,
      cy,
      cz,
      cx + outerRadius,
      cy,
      cz,
      color,
      widthPx,
      glowWeight
    );
    this.writeSegmentRaw(
      cx - innerRadius,
      cy,
      cz,
      cx - outerRadius,
      cy,
      cz,
      color,
      widthPx,
      glowWeight
    );
    this.writeSegmentRaw(
      cx,
      cy + innerRadius,
      cz,
      cx,
      cy + outerRadius,
      cz,
      color,
      widthPx,
      glowWeight
    );
    this.writeSegmentRaw(
      cx,
      cy - innerRadius,
      cz,
      cx,
      cy - outerRadius,
      cz,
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
    let r00 = 1;
    let r01 = 0;
    let r02 = 0;
    let r10 = 0;
    let r11 = 1;
    let r12 = 0;
    let r20 = 0;
    let r21 = 0;
    let r22 = 1;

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
      const x0 = (b[o] ?? 0) * safeScale;
      const y0 = (b[o + 1] ?? 0) * safeScale;
      const z0 = (b[o + 2] ?? 0) * safeScale;
      const x1 = (b[o + 3] ?? 0) * safeScale;
      const y1 = (b[o + 4] ?? 0) * safeScale;
      const z1 = (b[o + 5] ?? 0) * safeScale;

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
        b[o + 6] = (b[o + 6] ?? 0) * invMix + tr * mix;
        b[o + 7] = (b[o + 7] ?? 0) * invMix + tg * mix;
        b[o + 8] = (b[o + 8] ?? 0) * invMix + tb * mix;
        b[o + 9] = (b[o + 9] ?? 0) * ta;
      }
      if (safeWidthScale !== 1) {
        b[o + 10] = (b[o + 10] ?? 0) * safeWidthScale;
      }
      if (safeGlowBoost !== 0) {
        b[o + 11] = Math.max(0, Math.min(1.5, (b[o + 11] ?? 0) + safeGlowBoost));
      }
    }
  }
}

/**
 * Reusable auto-growing float32 buffer of per-vertex colored 2D/3D triangles
 * with optional per-vertex `glowWeight` for HDR bloom extraction (ideal for
 * crisp 2D cells, harmonic fields, gradients, and soft backdrops).
 */
export class FillBatch {
  private buffer: Float32Array;
  private count = 0;

  constructor(initialCapacityVertices = 2048) {
    this.buffer = new Float32Array(
      Math.max(24, initialCapacityVertices) * FILL_VERTEX_STRIDE_FLOATS
    );
  }

  /** Reset vertex count to zero without reallocating backing memory. */
  reset(): void {
    this.count = 0;
  }

  /** Number of vertices currently stored. */
  get vertexCount(): number {
    return this.count;
  }

  /** Number of complete triangles currently stored. */
  get triangleCount(): number {
    return Math.floor(this.count / 3);
  }

  /** Tight float32 view of populated vertex data for GPU upload. */
  getDataView(): Float32Array {
    return this.buffer.subarray(0, this.count * FILL_VERTEX_STRIDE_FLOATS);
  }

  private ensureCapacity(extraVertices: number): void {
    const required = this.count + extraVertices;
    const capacity = this.buffer.length / FILL_VERTEX_STRIDE_FLOATS;
    if (required <= capacity) {
      return;
    }
    let nextCapacity = Math.max(capacity * 2, 256);
    while (nextCapacity < required) {
      nextCapacity *= 2;
    }
    const next = new Float32Array(nextCapacity * FILL_VERTEX_STRIDE_FLOATS);
    next.set(this.buffer.subarray(0, this.count * FILL_VERTEX_STRIDE_FLOATS));
    this.buffer = next;
  }

  private writeVertex(x: number, y: number, z: number, color: Rgba, glowWeight: number): void {
    const o = this.count * FILL_VERTEX_STRIDE_FLOATS;
    const b = this.buffer;
    b[o] = x;
    b[o + 1] = y;
    b[o + 2] = z;
    b[o + 3] = color[0];
    b[o + 4] = color[1];
    b[o + 5] = color[2];
    b[o + 6] = color[3];
    b[o + 7] = glowWeight;
    this.count += 1;
  }

  /** Push a uniformly colored 3D triangle. */
  pushTriangle(p0: Vec3, p1: Vec3, p2: Vec3, color: Rgba, glowWeight = 0): void {
    this.ensureCapacity(3);
    this.writeVertex(p0[0], p0[1], p0[2], color, glowWeight);
    this.writeVertex(p1[0], p1[1], p1[2], color, glowWeight);
    this.writeVertex(p2[0], p2[1], p2[2], color, glowWeight);
  }

  /** Push a 3D triangle with independent per-vertex colors and glow weights. */
  pushTriangleColors(
    p0: Vec3,
    c0: Rgba,
    p1: Vec3,
    c1: Rgba,
    p2: Vec3,
    c2: Rgba,
    g0 = 0,
    g1 = 0,
    g2 = 0
  ): void {
    this.ensureCapacity(3);
    this.writeVertex(p0[0], p0[1], p0[2], c0, g0);
    this.writeVertex(p1[0], p1[1], p1[2], c1, g1);
    this.writeVertex(p2[0], p2[1], p2[2], c2, g2);
  }

  /** Push a uniformly colored 2D triangle at plane `z` (default `0`). */
  pushTriangle2D(p0: Vec2, p1: Vec2, p2: Vec2, color: Rgba, glowWeight = 0, z = 0): void {
    this.ensureCapacity(3);
    this.writeVertex(p0[0], p0[1], z, color, glowWeight);
    this.writeVertex(p1[0], p1[1], z, color, glowWeight);
    this.writeVertex(p2[0], p2[1], z, color, glowWeight);
  }

  /** Push a 2D quad `(p0, p1, p2, p3)` split into two triangles at plane `z` (default `0`). */
  pushQuad2D(p0: Vec2, p1: Vec2, p2: Vec2, p3: Vec2, color: Rgba, glowWeight = 0, z = 0): void {
    this.ensureCapacity(6);
    this.writeVertex(p0[0], p0[1], z, color, glowWeight);
    this.writeVertex(p1[0], p1[1], z, color, glowWeight);
    this.writeVertex(p2[0], p2[1], z, color, glowWeight);
    this.writeVertex(p0[0], p0[1], z, color, glowWeight);
    this.writeVertex(p2[0], p2[1], z, color, glowWeight);
    this.writeVertex(p3[0], p3[1], z, color, glowWeight);
  }

  /** Push an axis-aligned filled 2D rectangle at plane `z` (default `0`). */
  pushRect2D(
    x: number,
    y: number,
    width: number,
    height: number,
    color: Rgba,
    glowWeight = 0,
    z = 0
  ): void {
    if (!Number.isFinite(width) || !Number.isFinite(height)) {
      return;
    }
    const x1 = x + width;
    const y1 = y + height;
    this.ensureCapacity(6);
    this.writeVertex(x, y, z, color, glowWeight);
    this.writeVertex(x1, y, z, color, glowWeight);
    this.writeVertex(x1, y1, z, color, glowWeight);
    this.writeVertex(x, y, z, color, glowWeight);
    this.writeVertex(x1, y1, z, color, glowWeight);
    this.writeVertex(x, y1, z, color, glowWeight);
  }

  /** Push a filled 2D disc (triangle fan around `center`) at plane `z` (default `0`). */
  pushCircle2D(
    center: Vec2,
    radius: number,
    segments: number,
    color: Rgba,
    glowWeight = 0,
    z = 0
  ): void {
    const segCount = Math.floor(segments);
    if (segCount < 3 || !Number.isFinite(radius) || radius <= 1e-6) {
      return;
    }
    this.ensureCapacity(segCount * 3);
    const step = (Math.PI * 2) / segCount;
    const cx = center[0];
    const cy = center[1];
    let prevX = cx + radius;
    let prevY = cy;

    for (let i = 1; i <= segCount; i++) {
      const ang = i * step;
      const nx = cx + Math.cos(ang) * radius;
      const ny = cy + Math.sin(ang) * radius;
      this.writeVertex(cx, cy, z, color, glowWeight);
      this.writeVertex(prevX, prevY, z, color, glowWeight);
      this.writeVertex(nx, ny, z, color, glowWeight);
      prevX = nx;
      prevY = ny;
    }
  }

  /** Push a filled convex 2D polygon (triangle fan from `points[0]`) at plane `z` (default `0`). */
  pushPolygon2D(points: readonly Vec2[], color: Rgba, glowWeight = 0, z = 0): void {
    const n = points.length;
    if (n < 3) {
      return;
    }
    const anchor = points[0];
    if (!anchor) {
      return;
    }
    this.ensureCapacity((n - 2) * 3);
    for (let i = 1; i < n - 1; i++) {
      const p1 = points[i];
      const p2 = points[i + 1];
      if (!p1 || !p2) {
        continue;
      }
      this.writeVertex(anchor[0], anchor[1], z, color, glowWeight);
      this.writeVertex(p1[0], p1[1], z, color, glowWeight);
      this.writeVertex(p2[0], p2[1], z, color, glowWeight);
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
      const v = bottomRing[i];
      if (v) {
        this.addVertex(v[0], v[1], v[2]);
      }
    }
    const tStart = this.positions.length / 3;
    for (let i = 0; i < n; i++) {
      const v = topRing[i];
      if (v) {
        this.addVertex(v[0], v[1], v[2]);
      }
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

/**
 * Compute smooth area-weighted unit vertex normals for a `SolidMeshData` triangle mesh.
 *
 * Accumulates unnormalized cross products (`2 * area * unitNormal`) across all
 * triangles sharing each vertex and normalizes safely (falling back to `[0, 0, 1]`
 * on degenerate or isolated vertices so zero `NaN`s can ever occur).
 */
export function computeSolidMeshNormals(data: SolidMeshData): Float32Array {
  const { positions, indices } = data;
  const normals = new Float32Array(positions.length);
  const vertCount = Math.floor(positions.length / 3);
  const triCount = Math.floor(indices.length / 3);

  for (let t = 0; t < triCount; t++) {
    const ti = t * 3;
    const i0 = indices[ti] ?? vertCount;
    const i1 = indices[ti + 1] ?? vertCount;
    const i2 = indices[ti + 2] ?? vertCount;
    if (i0 >= vertCount || i1 >= vertCount || i2 >= vertCount) {
      continue;
    }

    const o0 = i0 * 3;
    const o1 = i1 * 3;
    const o2 = i2 * 3;

    const x0 = positions[o0] ?? 0;
    const y0 = positions[o0 + 1] ?? 0;
    const z0 = positions[o0 + 2] ?? 0;

    const e1x = (positions[o1] ?? 0) - x0;
    const e1y = (positions[o1 + 1] ?? 0) - y0;
    const e1z = (positions[o1 + 2] ?? 0) - z0;

    const e2x = (positions[o2] ?? 0) - x0;
    const e2y = (positions[o2 + 1] ?? 0) - y0;
    const e2z = (positions[o2 + 2] ?? 0) - z0;

    // Area-weighted face normal = e1 x e2
    const nx = e1y * e2z - e1z * e2y;
    const ny = e1z * e2x - e1x * e2z;
    const nz = e1x * e2y - e1y * e2x;

    const lenSq = nx * nx + ny * ny + nz * nz;
    if (!Number.isFinite(lenSq) || lenSq <= 1e-24) {
      continue;
    }

    normals[o0] = (normals[o0] ?? 0) + nx;
    normals[o0 + 1] = (normals[o0 + 1] ?? 0) + ny;
    normals[o0 + 2] = (normals[o0 + 2] ?? 0) + nz;
    normals[o1] = (normals[o1] ?? 0) + nx;
    normals[o1 + 1] = (normals[o1 + 1] ?? 0) + ny;
    normals[o1 + 2] = (normals[o1 + 2] ?? 0) + nz;
    normals[o2] = (normals[o2] ?? 0) + nx;
    normals[o2 + 1] = (normals[o2 + 1] ?? 0) + ny;
    normals[o2 + 2] = (normals[o2 + 2] ?? 0) + nz;
  }

  for (let v = 0; v < vertCount; v++) {
    const o = v * 3;
    const nx = normals[o] ?? 0;
    const ny = normals[o + 1] ?? 0;
    const nz = normals[o + 2] ?? 0;
    const len = Math.hypot(nx, ny, nz);
    if (Number.isFinite(len) && len > 1e-12) {
      const inv = 1 / len;
      normals[o] = nx * inv;
      normals[o + 1] = ny * inv;
      normals[o + 2] = nz * inv;
    } else {
      normals[o] = 0;
      normals[o + 1] = 0;
      normals[o + 2] = 1;
    }
  }

  return normals;
}

interface SilhouetteEdgeEntry {
  p0Idx: number;
  p1Idx: number;
  nAx: number;
  nAy: number;
  nAz: number;
  nBx: number;
  nBy: number;
  nBz: number;
  faceCount: number;
}

/**
 * Extract view-dependent silhouette-candidate edges from a `SolidMeshData`
 * triangle mesh using quantized spatial vertex matching (`1e-4` tolerance).
 *
 * Returns packed float32 instance data (`[p0.xyz, p1.xyz, nA.xyz, nB.xyz]`,
 * 12 floats / 48 bytes per edge):
 * - Flat coplanar interior quad diagonals (`dot(nA, nB) > 0.9998`) are skipped.
 * - Curved & crease edges store both adjacent unit face normals `nA` and `nB`.
 * - Open boundary edges (1 adjacent face) store `nB = -nA` so they always render
 *   as clean contours when visible to the camera.
 */
export function extractSilhouetteEdges(data: SolidMeshData, maxEdges = 16_384): Float32Array {
  const { positions, indices } = data;
  const vertCount = Math.floor(positions.length / 3);
  const triCount = Math.floor(indices.length / 3);
  if (vertCount < 3 || triCount < 1 || maxEdges <= 0) {
    return new Float32Array(0);
  }

  // Quantize vertices to a 1e-4 spatial grid so seam-duplicated vertices match neighbors
  const posKeyToCanon = new Map<string, number>();
  const canonOfVert = new Int32Array(vertCount);
  let nextCanon = 0;
  for (let v = 0; v < vertCount; v++) {
    const o = v * 3;
    const qx = Math.round((positions[o] ?? 0) * 1e4);
    const qy = Math.round((positions[o + 1] ?? 0) * 1e4);
    const qz = Math.round((positions[o + 2] ?? 0) * 1e4);
    const key = `${qx},${qy},${qz}`;
    let cid = posKeyToCanon.get(key);
    if (cid === undefined) {
      cid = nextCanon++;
      posKeyToCanon.set(key, cid);
    }
    canonOfVert[v] = cid;
  }

  const edgeMap = new Map<string, SilhouetteEdgeEntry>();

  const recordEdge = (v0: number, v1: number, fnx: number, fny: number, fnz: number): void => {
    const c0 = canonOfVert[v0] ?? -1;
    const c1 = canonOfVert[v1] ?? -1;
    if (c0 === c1) {
      return;
    }
    const edgeKey = c0 < c1 ? `${c0}:${c1}` : `${c1}:${c0}`;
    const existing = edgeMap.get(edgeKey);
    if (!existing) {
      edgeMap.set(edgeKey, {
        p0Idx: v0,
        p1Idx: v1,
        nAx: fnx,
        nAy: fny,
        nAz: fnz,
        nBx: -fnx,
        nBy: -fny,
        nBz: -fnz,
        faceCount: 1,
      });
    } else if (existing.faceCount === 1) {
      existing.nBx = fnx;
      existing.nBy = fny;
      existing.nBz = fnz;
      existing.faceCount = 2;
    } else {
      existing.faceCount += 1;
    }
  };

  for (let t = 0; t < triCount; t++) {
    const ti = t * 3;
    const i0 = indices[ti] ?? vertCount;
    const i1 = indices[ti + 1] ?? vertCount;
    const i2 = indices[ti + 2] ?? vertCount;
    if (i0 >= vertCount || i1 >= vertCount || i2 >= vertCount) {
      continue;
    }

    const o0 = i0 * 3;
    const o1 = i1 * 3;
    const o2 = i2 * 3;

    const x0 = positions[o0] ?? 0;
    const y0 = positions[o0 + 1] ?? 0;
    const z0 = positions[o0 + 2] ?? 0;

    const e1x = (positions[o1] ?? 0) - x0;
    const e1y = (positions[o1 + 1] ?? 0) - y0;
    const e1z = (positions[o1 + 2] ?? 0) - z0;

    const e2x = (positions[o2] ?? 0) - x0;
    const e2y = (positions[o2 + 1] ?? 0) - y0;
    const e2z = (positions[o2 + 2] ?? 0) - z0;

    const nx = e1y * e2z - e1z * e2y;
    const ny = e1z * e2x - e1x * e2z;
    const nz = e1x * e2y - e1y * e2x;
    const len = Math.hypot(nx, ny, nz);
    if (!Number.isFinite(len) || len <= 1e-12) {
      continue;
    }
    const inv = 1 / len;
    const fnx = nx * inv;
    const fny = ny * inv;
    const fnz = nz * inv;

    recordEdge(i0, i1, fnx, fny, fnz);
    recordEdge(i1, i2, fnx, fny, fnz);
    recordEdge(i2, i0, fnx, fny, fnz);
  }

  // Count non-coplanar candidate edges first so we allocate a single exact Float32Array
  let kept = 0;
  for (const e of edgeMap.values()) {
    if (kept >= maxEdges) {
      break;
    }
    if (e.faceCount >= 2) {
      const dot = e.nAx * e.nBx + e.nAy * e.nBy + e.nAz * e.nBz;
      if (dot > 0.9998) {
        continue;
      }
    }
    kept += 1;
  }

  const out = new Float32Array(kept * SILHOUETTE_INSTANCE_STRIDE_FLOATS);
  let writeIdx = 0;
  for (const e of edgeMap.values()) {
    if (writeIdx >= kept) {
      break;
    }
    if (e.faceCount >= 2) {
      const dot = e.nAx * e.nBx + e.nAy * e.nBy + e.nAz * e.nBz;
      if (dot > 0.9998) {
        continue;
      }
    }
    const p0 = e.p0Idx * 3;
    const p1 = e.p1Idx * 3;
    const o = writeIdx * SILHOUETTE_INSTANCE_STRIDE_FLOATS;
    out[o] = positions[p0] ?? 0;
    out[o + 1] = positions[p0 + 1] ?? 0;
    out[o + 2] = positions[p0 + 2] ?? 0;
    out[o + 3] = positions[p1] ?? 0;
    out[o + 4] = positions[p1 + 1] ?? 0;
    out[o + 5] = positions[p1 + 2] ?? 0;
    out[o + 6] = e.nAx;
    out[o + 7] = e.nAy;
    out[o + 8] = e.nAz;
    out[o + 9] = e.nBx;
    out[o + 10] = e.nBy;
    out[o + 11] = e.nBz;
    writeIdx += 1;
  }

  return out;
}
