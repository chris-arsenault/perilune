/**
 * Pure-TypeScript camera-relative float64 -> float32 3D linear algebra and 2D
 * orthographic viewport projection helpers for the `perilune/vector` WebGL2
 * super-HD vector engine.
 *
 * Coordinate conventions:
 * - For large 3D worlds, world-space positions subtract `cameraPos` in float64
 *   on CPU before narrowing to float32 for GPU matrices and vertex buffers.
 * - Matrices are stored in column-major order matching WebGL2 / GLSL `mat4`.
 * - Clip Z maps to WebGL2 NDC `[-1, 1]`.
 */

import type { Mat4, Quat, Vec2, Vec2Mut, Vec3, Vec3Mut } from "./types";

export function vec3Add(a: Vec3, b: Vec3): Vec3Mut {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

export function vec3Sub(a: Vec3, b: Vec3): Vec3Mut {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

export function vec3Scale(v: Vec3, s: number): Vec3Mut {
  return [v[0] * s, v[1] * s, v[2] * s];
}

export function vec3Dot(a: Vec3, b: Vec3): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

export function vec3Cross(a: Vec3, b: Vec3): Vec3Mut {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

export function vec3LengthSq(v: Vec3): number {
  return v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
}

export function vec3Length(v: Vec3): number {
  return Math.hypot(v[0], v[1], v[2]);
}

export function vec3Normalize(v: Vec3, fallback: Vec3 = [0, 0, 1]): Vec3Mut {
  const len = Math.hypot(v[0], v[1], v[2]);
  if (len <= 1e-12) {
    return [fallback[0], fallback[1], fallback[2]];
  }
  const inv = 1 / len;
  return [v[0] * inv, v[1] * inv, v[2] * inv];
}

export function vec3Lerp(a: Vec3, b: Vec3, t: number): Vec3Mut {
  const omt = 1 - t;
  return [a[0] * omt + b[0] * t, a[1] * omt + b[1] * t, a[2] * omt + b[2] * t];
}

export function clamp(x: number, min: number, max: number): number {
  return x < min ? min : x > max ? max : x;
}

/**
 * Subtract `cameraPos` from `worldPos` in float64, returning a camera-relative
 * displacement vector ready for float32 upload with sub-mm precision near the
 * camera even at orbital distances.
 */
export function worldToCameraRelative(worldPos: Vec3, cameraPos: Vec3): Vec3Mut {
  return [worldPos[0] - cameraPos[0], worldPos[1] - cameraPos[1], worldPos[2] - cameraPos[2]];
}

/**
 * Subtract `cameraPos` in float64 and explicitly round to IEEE-754 float32
 * (`Math.fround`), useful for precision verification and buffer writing.
 */
export function worldToCameraRelativeF32(worldPos: Vec3, cameraPos: Vec3): Vec3Mut {
  return [
    Math.fround(worldPos[0] - cameraPos[0]),
    Math.fround(worldPos[1] - cameraPos[1]),
    Math.fround(worldPos[2] - cameraPos[2]),
  ];
}

/** Normalize a Hamilton quaternion `[w, x, y, z]`. */
export function quatNormalize(q: Quat): [number, number, number, number] {
  const len = Math.hypot(q[0], q[1], q[2], q[3]);
  if (len <= 1e-12) {
    return [1, 0, 0, 0];
  }
  const inv = 1 / len;
  return [q[0] * inv, q[1] * inv, q[2] * inv, q[3] * inv];
}

/** Rotate vector `v` by unit Hamilton quaternion `q = [w, x, y, z]` (`body -> world`). */
export function quatRotateVec3(q: Quat, v: Vec3): Vec3Mut {
  const [w, qx, qy, qz] = q;
  const [vx, vy, vz] = v;
  // t = 2 * cross(q.xyz, v)
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  return [
    vx + w * tx + (qy * tz - qz * ty),
    vy + w * ty + (qz * tx - qx * tz),
    vz + w * tz + (qx * ty - qy * tx),
  ];
}

/** Construct a unit quaternion from a unit axis and rotation angle (rad). */
export function quatFromAxisAngle(axis: Vec3, angleRad: number): [number, number, number, number] {
  const n = vec3Normalize(axis);
  const half = angleRad * 0.5;
  const s = Math.sin(half);
  return [Math.cos(half), n[0] * s, n[1] * s, n[2] * s];
}

/** Hamilton quaternion product `a * b`. */
export function quatMultiply(a: Quat, b: Quat): [number, number, number, number] {
  const [aw, ax, ay, az] = a;
  const [bw, bx, by, bz] = b;
  return [
    aw * bw - ax * bx - ay * by - az * bz,
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
  ];
}

/** Transform a point from a local body frame into camera-relative world coordinates in float64. */
export function bodyPointToCamRel(
  pointBody: Vec3,
  bodyOriginWorld: Vec3,
  attitude: Quat,
  cameraPosWorld: Vec3
): Vec3Mut {
  const rotated = quatRotateVec3(attitude, pointBody);
  return [
    bodyOriginWorld[0] - cameraPosWorld[0] + rotated[0],
    bodyOriginWorld[1] - cameraPosWorld[1] + rotated[1],
    bodyOriginWorld[2] - cameraPosWorld[2] + rotated[2],
  ];
}

/** Transform a point from a local body frame into world coordinates (float64). */
export function bodyPointToWorldEnu(
  pointBody: Vec3,
  bodyOriginWorld: Vec3,
  attitude: Quat
): Vec3Mut {
  const rotated = quatRotateVec3(attitude, pointBody);
  return [
    bodyOriginWorld[0] + rotated[0],
    bodyOriginWorld[1] + rotated[1],
    bodyOriginWorld[2] + rotated[2],
  ];
}

/** Create a 4x4 column-major identity matrix. */
export function mat4Identity(out: Mat4 = new Float32Array(16)): Mat4 {
  out.fill(0);
  out[0] = 1;
  out[5] = 1;
  out[10] = 1;
  out[15] = 1;
  return out;
}

/** Multiply two column-major 4x4 matrices: `out = a * b`. */
export function mat4Multiply(a: Mat4, b: Mat4, out: Mat4 = new Float32Array(16)): Mat4 {
  const a00 = a[0] ?? 0;
  const a01 = a[1] ?? 0;
  const a02 = a[2] ?? 0;
  const a03 = a[3] ?? 0;
  const a10 = a[4] ?? 0;
  const a11 = a[5] ?? 0;
  const a12 = a[6] ?? 0;
  const a13 = a[7] ?? 0;
  const a20 = a[8] ?? 0;
  const a21 = a[9] ?? 0;
  const a22 = a[10] ?? 0;
  const a23 = a[11] ?? 0;
  const a30 = a[12] ?? 0;
  const a31 = a[13] ?? 0;
  const a32 = a[14] ?? 0;
  const a33 = a[15] ?? 0;

  for (let col = 0; col < 4; col++) {
    const o = col * 4;
    const b0 = b[o] ?? 0;
    const b1 = b[o + 1] ?? 0;
    const b2 = b[o + 2] ?? 0;
    const b3 = b[o + 3] ?? 0;
    out[o] = a00 * b0 + a10 * b1 + a20 * b2 + a30 * b3;
    out[o + 1] = a01 * b0 + a11 * b1 + a21 * b2 + a31 * b3;
    out[o + 2] = a02 * b0 + a12 * b1 + a22 * b2 + a32 * b3;
    out[o + 3] = a03 * b0 + a13 * b1 + a23 * b2 + a33 * b3;
  }
  return out;
}

/** Right-handed OpenGL/WebGL2 perspective projection matrix (column-major, clip Z in [-1, 1]). */
export function mat4Perspective(
  fovYRad: number,
  aspect: number,
  near: number,
  far: number,
  out: Mat4 = new Float32Array(16)
): Mat4 {
  const f = 1 / Math.tan(fovYRad * 0.5);
  const nf = 1 / (near - far);

  out.fill(0);
  out[0] = f / Math.max(aspect, 1e-4);
  out[5] = f;
  out[10] = (far + near) * nf;
  out[11] = -1;
  out[14] = 2 * far * near * nf;
  return out;
}

/**
 * Right-handed OpenGL/WebGL2 orthographic projection matrix (column-major,
 * clip Z in `[-1, 1]`).
 *
 * Maps `x in [left, right] -> [-1, 1]`, `y in [bottom, top] -> [-1, 1]`, and
 * `z in [-near, -far] -> [-1, 1]`. Passing `bottom > top` yields a top-down
 * CSS/Canvas2D pixel coordinate system (`(0, 0)` at top-left, `+Y` down).
 */
export function mat4Ortho(
  left: number,
  right: number,
  bottom: number,
  top: number,
  near = -1,
  far = 1,
  out: Mat4 = new Float32Array(16)
): Mat4 {
  const rl = right - left;
  const tb = top - bottom;
  const fn = far - near;

  out.fill(0);
  if (Math.abs(rl) <= 1e-12 || Math.abs(tb) <= 1e-12 || Math.abs(fn) <= 1e-12) {
    out[0] = 1;
    out[5] = 1;
    out[10] = 1;
    out[15] = 1;
    return out;
  }

  out[0] = 2 / rl;
  out[5] = 2 / tb;
  out[10] = -2 / fn;
  out[12] = -(right + left) / rl;
  out[13] = -(top + bottom) / tb;
  out[14] = -(far + near) / fn;
  out[15] = 1;
  return out;
}

/** Configuration for a 2D orthographic viewport projection. */
export interface Ortho2DViewportOptions {
  /** Viewport width in logical/CSS pixels (clamped to `>= 1`). */
  readonly width: number;
  /** Viewport height in logical/CSS pixels (clamped to `>= 1`). */
  readonly height: number;
  /**
   * World-space reference point:
   * - `"center"`: world coordinate mapped to viewport center (default `[0, 0]`).
   * - `"top-left"` / `"bottom-left"`: world coordinate mapped to the chosen corner origin.
   */
  readonly center?: Vec2;
  /** Zoom scale in logical pixels per world unit (default `1`, clamped to `> 0`). */
  readonly zoom?: number;
  /**
   * Coordinate origin & Y-axis convention:
   * - `"top-left"`: CSS/Canvas2D space (`(0, 0)` top-left, `+Y` down; default).
   * - `"bottom-left"`: Cartesian (`(0, 0)` bottom-left, `+Y` up).
   * - `"center"`: Centered Cartesian (`(0, 0)` at viewport center, `+Y` up).
   */
  readonly origin?: "top-left" | "bottom-left" | "center";
  /** Near clip plane (default `-1`). */
  readonly near?: number;
  /** Far clip plane (default `1`). */
  readonly far?: number;
}

/** Precomputed 2D orthographic viewport matrix and screen/world conversion helpers. */
export interface Ortho2DViewport {
  readonly matrix: Mat4;
  readonly left: number;
  readonly right: number;
  readonly bottom: number;
  readonly top: number;
  readonly width: number;
  readonly height: number;
  readonly zoom: number;
  /** Convert a 2D world coordinate into top-left CSS pixel coordinates `[px, py]`. */
  worldToScreen(point: Vec2): Vec2Mut;
  /** Convert top-left CSS pixel coordinates `[px, py]` into a 2D world coordinate. */
  screenToWorld(pixel: Vec2): Vec2Mut;
}

function resolveOrtho2DBounds(options: Ortho2DViewportOptions): {
  width: number;
  height: number;
  zoom: number;
  left: number;
  right: number;
  bottom: number;
  top: number;
  near: number;
  far: number;
} {
  const width = Number.isFinite(options.width) && options.width > 0 ? options.width : 1;
  const height = Number.isFinite(options.height) && options.height > 0 ? options.height : 1;
  const zoom =
    options.zoom !== undefined && Number.isFinite(options.zoom) && options.zoom > 1e-6
      ? options.zoom
      : 1;
  const cx = options.center && Number.isFinite(options.center[0]) ? options.center[0] : 0;
  const cy = options.center && Number.isFinite(options.center[1]) ? options.center[1] : 0;
  const origin = options.origin ?? "top-left";
  const near = options.near ?? -1;
  const far = options.far ?? 1;

  const spanX = width / zoom;
  const spanY = height / zoom;

  if (origin === "center") {
    const halfX = spanX * 0.5;
    const halfY = spanY * 0.5;
    return {
      width,
      height,
      zoom,
      left: cx - halfX,
      right: cx + halfX,
      bottom: cy - halfY,
      top: cy + halfY,
      near,
      far,
    };
  }
  if (origin === "bottom-left") {
    return {
      width,
      height,
      zoom,
      left: cx,
      right: cx + spanX,
      bottom: cy,
      top: cy + spanY,
      near,
      far,
    };
  }
  // "top-left": CSS pixel convention (+Y down)
  return {
    width,
    height,
    zoom,
    left: cx,
    right: cx + spanX,
    bottom: cy + spanY,
    top: cy,
    near,
    far,
  };
}

/**
 * Build a 2D orthographic viewport projection matrix from logical viewport
 * dimensions, zoom, pan center, and coordinate origin convention.
 */
export function mat4OrthoViewport(
  options: Ortho2DViewportOptions,
  out: Mat4 = new Float32Array(16)
): Mat4 {
  const b = resolveOrtho2DBounds(options);
  return mat4Ortho(b.left, b.right, b.bottom, b.top, b.near, b.far, out);
}

/**
 * Create a 2D orthographic viewport descriptor bundling the column-major
 * projection matrix, world bounds, and exact `worldToScreen` / `screenToWorld`
 * transforms (always using CSS top-left pixel coordinates on the screen side).
 */
export function createOrtho2DViewport(
  options: Ortho2DViewportOptions,
  out: Mat4 = new Float32Array(16)
): Ortho2DViewport {
  const b = resolveOrtho2DBounds(options);
  const matrix = mat4Ortho(b.left, b.right, b.bottom, b.top, b.near, b.far, out);
  const dx = b.right - b.left;
  const dyTopToBottom = b.top - b.bottom;

  return {
    matrix,
    left: b.left,
    right: b.right,
    bottom: b.bottom,
    top: b.top,
    width: b.width,
    height: b.height,
    zoom: b.zoom,
    worldToScreen(point: Vec2): Vec2Mut {
      const px = ((point[0] - b.left) / dx) * b.width;
      const py = ((b.top - point[1]) / dyTopToBottom) * b.height;
      return [px, py];
    },
    screenToWorld(pixel: Vec2): Vec2Mut {
      const wx = b.left + (pixel[0] / b.width) * dx;
      const wy = b.top - (pixel[1] / b.height) * dyTopToBottom;
      return [wx, wy];
    },
  };
}

/**
 * Build a camera-relative view matrix where the camera eye sits at the origin `[0, 0, 0]`
 * and looks toward `targetRel` (`targetWorld - cameraPosWorld` computed in float64).
 *
 * Because translation is zero in camera-relative coordinates, the view matrix is purely
 * orthonormal rotation with zero catastrophic float32 cancellation.
 */
export function mat4LookAtCameraRelative(
  targetRel: Vec3,
  upHint: Vec3,
  out: Mat4 = new Float32Array(16)
): Mat4 {
  const f = vec3Normalize(targetRel, [1, 0, 0]); // camera forward (+look)
  let s = vec3Cross(f, upHint); // camera right (+X)
  if (vec3LengthSq(s) <= 1e-10) {
    // Fallback if looking nearly parallel to upHint
    const altUp: Vec3 = Math.abs(f[2]) < 0.9 ? [0, 0, 1] : [0, 1, 0];
    s = vec3Cross(f, altUp);
  }
  s = vec3Normalize(s, [1, 0, 0]);
  const u = vec3Cross(s, f); // camera true up (+Y)

  // Column-major view matrix mapping world-rel -> camera space (-f is +Z_cam)
  out[0] = s[0];
  out[1] = u[0];
  out[2] = -f[0];
  out[3] = 0;

  out[4] = s[1];
  out[5] = u[1];
  out[6] = -f[1];
  out[7] = 0;

  out[8] = s[2];
  out[9] = u[2];
  out[10] = -f[2];
  out[11] = 0;

  out[12] = 0;
  out[13] = 0;
  out[14] = 0;
  out[15] = 1;
  return out;
}

/**
 * Build a column-major camera-relative translation matrix `T(originWorld - cameraPosWorld)`
 * subtracting in float64 before narrowing to float32.
 */
export function mat4CameraRelativeTranslation(
  originWorld: Vec3,
  cameraPosWorld: Vec3,
  out: Mat4 = new Float32Array(16)
): Mat4 {
  mat4Identity(out);
  out[12] = Math.fround(originWorld[0] - cameraPosWorld[0]);
  out[13] = Math.fround(originWorld[1] - cameraPosWorld[1]);
  out[14] = Math.fround(originWorld[2] - cameraPosWorld[2]);
  return out;
}

/**
 * Build a column-major camera-relative rigid transform from a local body frame
 * (`originWorld`, `attitude`) to camera-relative world coordinates.
 * Subtraction `originWorld - cameraPosWorld` happens strictly in float64.
 */
export function mat4ModelBodyToCamRel(
  originWorld: Vec3,
  attitude: Quat,
  cameraPosWorld: Vec3,
  out: Mat4 = new Float32Array(16)
): Mat4 {
  const [w, x, y, z] = quatNormalize(attitude);
  const xx = x * x;
  const yy = y * y;
  const zz = z * z;
  const xy = x * y;
  const xz = x * z;
  const yz = y * z;
  const wx = w * x;
  const wy = w * y;
  const wz = w * z;

  // Column 0 (rotated +X basis)
  out[0] = 1 - 2 * (yy + zz);
  out[1] = 2 * (xy + wz);
  out[2] = 2 * (xz - wy);
  out[3] = 0;

  // Column 1 (rotated +Y basis)
  out[4] = 2 * (xy - wz);
  out[5] = 1 - 2 * (xx + zz);
  out[6] = 2 * (yz + wx);
  out[7] = 0;

  // Column 2 (rotated +Z basis)
  out[8] = 2 * (xz + wy);
  out[9] = 2 * (yz - wx);
  out[10] = 1 - 2 * (xx + yy);
  out[11] = 0;

  // Column 3 (camera-relative translation computed in float64)
  out[12] = Math.fround(originWorld[0] - cameraPosWorld[0]);
  out[13] = Math.fround(originWorld[1] - cameraPosWorld[1]);
  out[14] = Math.fround(originWorld[2] - cameraPosWorld[2]);
  out[15] = 1;

  return out;
}

/**
 * Transform a 3D point by a column-major 4x4 matrix and return `[x, y, z, w]`.
 */
export function mat4TransformPoint4(m: Mat4, p: Vec3): [number, number, number, number] {
  const x = p[0];
  const y = p[1];
  const z = p[2];
  return [
    (m[0] ?? 0) * x + (m[4] ?? 0) * y + (m[8] ?? 0) * z + (m[12] ?? 0),
    (m[1] ?? 0) * x + (m[5] ?? 0) * y + (m[9] ?? 0) * z + (m[13] ?? 0),
    (m[2] ?? 0) * x + (m[6] ?? 0) * y + (m[10] ?? 0) * z + (m[14] ?? 0),
    (m[3] ?? 0) * x + (m[7] ?? 0) * y + (m[11] ?? 0) * z + (m[15] ?? 0),
  ];
}

/**
 * Project a camera-relative 3D point through `viewProj` into NDC `[-1, 1]^3`,
 * returning `null` if behind the camera (`w <= 1e-6`).
 */
export function projectCamRelToNdc(viewProj: Mat4, pCamRel: Vec3): Vec3Mut | null {
  const [cx, cy, cz, cw] = mat4TransformPoint4(viewProj, pCamRel);
  if (cw <= 1e-6) {
    return null;
  }
  return [cx / cw, cy / cw, cz / cw];
}
