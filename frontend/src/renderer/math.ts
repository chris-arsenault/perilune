/**
 * Pure-TypeScript camera-relative float64 -> float32 linear algebra for the
 * Perilune WebGL2 super-HD wireframe renderer.
 *
 * Coordinate conventions:
 * - World coordinates are in Local Landing Site ENU frame (meters, float64),
 *   spanning up to ~480,000 m uprange at Powered Descent Initiation (PDI).
 * - To eliminate float32 vertex jitter near the lunar surface and at orbital
 *   range, ALL world-space positions subtract `cameraPosEnuM` in float64 on CPU
 *   before narrowing to float32 for GPU matrices and vertex buffers.
 * - Matrices are stored in column-major order matching WebGL2 / GLSL `mat4`.
 */

import type { Quat, Vec3 } from "../contracts";

/** Mutable 3-vector in float64 precision. */
export type Vec3Mut = [number, number, number];

/** 4x4 column-major matrix stored in a 16-element Float32Array for WebGL2. */
export type Mat4 = Float32Array;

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
 * Subtract `cameraPosEnuM` from `worldPosEnuM` in float64, returning a
 * camera-relative displacement vector ready for float32 upload with sub-mm
 * precision near the camera even at 480 km uprange.
 */
export function worldToCameraRelative(worldPosEnuM: Vec3, cameraPosEnuM: Vec3): Vec3Mut {
  return [
    worldPosEnuM[0] - cameraPosEnuM[0],
    worldPosEnuM[1] - cameraPosEnuM[1],
    worldPosEnuM[2] - cameraPosEnuM[2],
  ];
}

/**
 * Subtract `cameraPosEnuM` in float64 and explicitly round to IEEE-754 float32
 * (`Math.fround`), useful for precision verification and buffer writing.
 */
export function worldToCameraRelativeF32(worldPosEnuM: Vec3, cameraPosEnuM: Vec3): Vec3Mut {
  return [
    Math.fround(worldPosEnuM[0] - cameraPosEnuM[0]),
    Math.fround(worldPosEnuM[1] - cameraPosEnuM[1]),
    Math.fround(worldPosEnuM[2] - cameraPosEnuM[2]),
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

/** Rotate vector `v` by unit Hamilton quaternion `q = [w, x, y, z]` (`body -> enu`). */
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

/** Transform a point from LM Body frame into camera-relative ENU coordinates in float64. */
export function bodyPointToCamRel(
  pointBodyM: Vec3,
  vehiclePosEnuM: Vec3,
  attitude: Quat,
  cameraPosEnuM: Vec3
): Vec3Mut {
  const rotated = quatRotateVec3(attitude, pointBodyM);
  return [
    vehiclePosEnuM[0] - cameraPosEnuM[0] + rotated[0],
    vehiclePosEnuM[1] - cameraPosEnuM[1] + rotated[1],
    vehiclePosEnuM[2] - cameraPosEnuM[2] + rotated[2],
  ];
}

/** Transform a point from LM Body frame into world ENU coordinates (float64). */
export function bodyPointToWorldEnu(
  pointBodyM: Vec3,
  vehiclePosEnuM: Vec3,
  attitude: Quat
): Vec3Mut {
  const rotated = quatRotateVec3(attitude, pointBodyM);
  return [
    vehiclePosEnuM[0] + rotated[0],
    vehiclePosEnuM[1] + rotated[1],
    vehiclePosEnuM[2] + rotated[2],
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
  const a00 = a[0],
    a01 = a[1],
    a02 = a[2],
    a03 = a[3];
  const a10 = a[4],
    a11 = a[5],
    a12 = a[6],
    a13 = a[7];
  const a20 = a[8],
    a21 = a[9],
    a22 = a[10],
    a23 = a[11];
  const a30 = a[12],
    a31 = a[13],
    a32 = a[14],
    a33 = a[15];

  for (let col = 0; col < 4; col++) {
    const o = col * 4;
    const b0 = b[o],
      b1 = b[o + 1],
      b2 = b[o + 2],
      b3 = b[o + 3];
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
 * Build a camera-relative view matrix where the camera eye sits at the origin `[0, 0, 0]`
 * and looks toward `targetRel` (`targetEnuM - cameraPosEnuM` computed in float64).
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
 * Build a column-major camera-relative translation matrix `T(originEnuM - cameraPosEnuM)`
 * subtracting in float64 before narrowing to float32.
 */
export function mat4CameraRelativeTranslation(
  originEnuM: Vec3,
  cameraPosEnuM: Vec3,
  out: Mat4 = new Float32Array(16)
): Mat4 {
  mat4Identity(out);
  out[12] = Math.fround(originEnuM[0] - cameraPosEnuM[0]);
  out[13] = Math.fround(originEnuM[1] - cameraPosEnuM[1]);
  out[14] = Math.fround(originEnuM[2] - cameraPosEnuM[2]);
  return out;
}

/**
 * Build a column-major camera-relative rigid transform from a local body frame
 * (`originEnuM`, `attitude`) to camera-relative ENU coordinates.
 * Subtraction `originEnuM - cameraPosEnuM` happens strictly in float64.
 */
export function mat4ModelBodyToCamRel(
  originEnuM: Vec3,
  attitude: Quat,
  cameraPosEnuM: Vec3,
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
  out[12] = Math.fround(originEnuM[0] - cameraPosEnuM[0]);
  out[13] = Math.fround(originEnuM[1] - cameraPosEnuM[1]);
  out[14] = Math.fround(originEnuM[2] - cameraPosEnuM[2]);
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
    m[0] * x + m[4] * y + m[8] * z + m[12],
    m[1] * x + m[5] * y + m[9] * z + m[13],
    m[2] * x + m[6] * y + m[10] * z + m[14],
    m[3] * x + m[7] * y + m[11] * z + m[15],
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

/**
 * Compute the LM structural body origin in Local ENU from the physics
 * center-of-mass position (`vehicle.positionEnuM`) and instantaneous CG offset
 * (`vehicle.mass.cgBodyM`), matching `physics/landingGear.ts` so footpads sit
 * flush on the lunar surface as propellant burns and CG migrates.
 */
export function lmStructuralOriginEnu(cgPosEnuM: Vec3, attitude: Quat, cgBodyM: Vec3): Vec3Mut {
  const cgEnuOffset = quatRotateVec3(attitude, cgBodyM);
  return [
    cgPosEnuM[0] - cgEnuOffset[0],
    cgPosEnuM[1] - cgEnuOffset[1],
    cgPosEnuM[2] - cgEnuOffset[2],
  ];
}
