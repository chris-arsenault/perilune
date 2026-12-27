/**
 * High-precision float64 vector, Hamilton quaternion, and 3x3 matrix mathematics
 * for the 6-DOF Apollo 11 Lunar Module (LM-5 Eagle) simulation.
 *
 * Conventions:
 * - All vectors are 3-element Cartesian tuples `[x, y, z]` in SI units.
 * - Quaternions are unit Hamilton quaternions `[w, x, y, z]` mapping LM Body -> Local ENU.
 * - Euler angles `[roll, pitch, yaw]` use intrinsic Z-Y-X (`yaw` about +Z,
 *   `pitch` about body +Y, `roll` about body +X).
 * - 3x3 matrices are row-major 9-element tuples `[m00, m01, m02, m10, m11, m12, m20, m21, m22]`.
 * - Inertia tensor uses direct symmetric matrix entries `[Ixx, Ixy, Ixz; Ixy, Iyy, Iyz; Ixz, Iyz, Izz]`
 *   where off-diagonal entries are `I_ab = -integral(a * b dm)`.
 */

import { IDENTITY_QUAT, TWO_PI, type Mat3, type Quat, type Vec3 } from "../contracts";

const EPS = 1e-12;

/** Clamp scalar `value` to `[min, max]`. */
export function clamp(value: number, min: number, max: number): number {
  if (value < min) return min;
  if (value > max) return max;
  return value;
}

/** Linear interpolation between two scalars `a` and `b` at factor `t`. */
export function lerp(a: number, b: number, t: number): number {
  return a + (b - a) * t;
}

/** Wrap angle in radians into `(-pi, pi]`. */
export function wrapAngleRad(angleRad: number): number {
  let a = (angleRad + Math.PI) % TWO_PI;
  if (a <= 0) a += TWO_PI;
  return a - Math.PI;
}

/** Construct a Vec3 tuple. */
export function vec3(x: number, y: number, z: number): Vec3 {
  return [x, y, z];
}

/** Vector addition `a + b`. */
export function vecAdd(a: Vec3, b: Vec3): Vec3 {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

/** Vector subtraction `a - b`. */
export function vecSub(a: Vec3, b: Vec3): Vec3 {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

/** Scalar multiplication `s * v`. */
export function vecScale(v: Vec3, s: number): Vec3 {
  return [v[0] * s, v[1] * s, v[2] * s];
}

/** Fused multiply-add `a + s * b`. */
export function vecAddScaled(a: Vec3, b: Vec3, s: number): Vec3 {
  return [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
}

/** Vector negation `-v`. */
export function vecNeg(v: Vec3): Vec3 {
  return [-v[0], -v[1], -v[2]];
}

/** Dot product `a · b`. */
export function vecDot(a: Vec3, b: Vec3): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

/** Right-handed 3D cross product `a × b`. */
export function vecCross(a: Vec3, b: Vec3): Vec3 {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

/** Squared Euclidean norm `||v||^2`. */
export function vecNormSq(v: Vec3): number {
  return v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
}

/** Euclidean norm `||v||`. */
export function vecNorm(v: Vec3): number {
  return Math.hypot(v[0], v[1], v[2]);
}

/** Euclidean distance `||a - b||`. */
export function vecDistance(a: Vec3, b: Vec3): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
}

/** Normalize `v` to unit length; returns `fallback` if `||v|| < 1e-12`. */
export function vecNormalize(v: Vec3, fallback: Vec3 = [0, 0, 1]): Vec3 {
  const n = Math.hypot(v[0], v[1], v[2]);
  if (n < EPS) return fallback;
  const inv = 1 / n;
  return [v[0] * inv, v[1] * inv, v[2] * inv];
}

/** Component-wise linear interpolation between two vectors. */
export function vecLerp(a: Vec3, b: Vec3, t: number): Vec3 {
  return [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];
}

/** Hamilton quaternion product `a ⊗ b`. */
export function quatMul(a: Quat, b: Quat): Quat {
  const [aw, ax, ay, az] = a;
  const [bw, bx, by, bz] = b;
  return [
    aw * bw - ax * bx - ay * by - az * bz,
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
  ];
}

/** Quaternion conjugate `[w, -x, -y, -z]` (equals inverse for unit quaternions). */
export function quatConj(q: Quat): Quat {
  return [q[0], -q[1], -q[2], -q[3]];
}

/** Add two 4-component quaternions `a + s * b` (unnormalized intermediate RK4 helper). */
export function quatAddScaled(a: Quat, b: Quat, s: number): Quat {
  return [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s, a[3] + b[3] * s];
}

/** Normalize a quaternion to unit length; returns identity if degenerate. */
export function quatNormalize(q: Quat): Quat {
  const n = Math.hypot(q[0], q[1], q[2], q[3]);
  if (n < EPS) return IDENTITY_QUAT;
  const inv = 1 / n;
  return [q[0] * inv, q[1] * inv, q[2] * inv, q[3] * inv];
}

/**
 * Rotate vector `v` from LM Body frame into Local ENU frame using unit quaternion `q`:
 *   `v_enu = q ⊗ [0, v_body] ⊗ conj(q)`.
 */
export function quatRotateVec(q: Quat, v: Vec3): Vec3 {
  const [w, qx, qy, qz] = q;
  const [vx, vy, vz] = v;
  // t = 2 * cross(q_vec, v)
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  return [
    vx + w * tx + (qy * tz - qz * ty),
    vy + w * ty + (qz * tx - qx * tz),
    vz + w * tz + (qx * ty - qy * tx),
  ];
}

/**
 * Inverse-rotate vector `v` from Local ENU frame into LM Body frame using unit quaternion `q`:
 *   `v_body = conj(q) ⊗ [0, v_enu] ⊗ q`.
 */
export function quatInvRotateVec(q: Quat, v: Vec3): Vec3 {
  const [w, qx, qy, qz] = q;
  const [vx, vy, vz] = v;
  // Using conj(q) = [w, -qx, -qy, -qz]
  const tx = 2 * (-qy * vz + qz * vy);
  const ty = 2 * (-qz * vx + qx * vz);
  const tz = 2 * (-qx * vy + qy * vx);
  return [
    vx + w * tx + (-qy * tz + qz * ty),
    vy + w * ty + (-qz * tx + qx * tz),
    vz + w * tz + (-qx * ty + qy * tx),
  ];
}

/**
 * Time derivative of attitude quaternion `q` (body -> enu) given body-frame angular velocity
 * `omegaBody = [p, q, r]` (rad/s):
 *   `q_dot = 0.5 * q ⊗ [0, p, q, r]`.
 */
export function quatDerivative(q: Quat, omegaBody: Vec3): Quat {
  const [w, x, y, z] = q;
  const [ox, oy, oz] = omegaBody;
  return [
    0.5 * (-x * ox - y * oy - z * oz),
    0.5 * (w * ox + y * oz - z * oy),
    0.5 * (w * oy - x * oz + z * ox),
    0.5 * (w * oz + x * oy - y * ox),
  ];
}

/** Construct a unit quaternion from a rotation axis and angle (rad). */
export function quatFromAxisAngle(axis: Vec3, angleRad: number): Quat {
  const u = vecNormalize(axis, [0, 0, 1]);
  const half = 0.5 * angleRad;
  const s = Math.sin(half);
  return [Math.cos(half), u[0] * s, u[1] * s, u[2] * s];
}

/**
 * Construct intrinsic Z-Y-X Tait-Bryan Euler angles `[roll, pitch, yaw]` (rad) into unit quaternion
 * mapping Body -> ENU (`q = qz(yaw) ⊗ qy(pitch) ⊗ qx(roll)`).
 */
export function eulerZYXToQuat(rollRad: number, pitchRad: number, yawRad: number): Quat {
  const cr = Math.cos(0.5 * rollRad);
  const sr = Math.sin(0.5 * rollRad);
  const cp = Math.cos(0.5 * pitchRad);
  const sp = Math.sin(0.5 * pitchRad);
  const cy = Math.cos(0.5 * yawRad);
  const sy = Math.sin(0.5 * yawRad);

  return quatNormalize([
    cr * cp * cy + sr * sp * sy,
    sr * cp * cy - cr * sp * sy,
    cr * sp * cy + sr * cp * sy,
    cr * cp * sy - sr * sp * cy,
  ]);
}

/**
 * Extract intrinsic Z-Y-X Tait-Bryan Euler angles `[roll, pitch, yaw]` (rad) from unit quaternion
 * mapping Body -> ENU.
 */
export function quatToEulerZYX(q: Quat): Vec3 {
  const [w, x, y, z] = quatNormalize(q);

  const sinPitch = 2 * (w * y - x * z);
  if (Math.abs(sinPitch) >= 1 - 1e-12) {
    // Gimbal lock at pitch = +-90 deg: set roll = 0 and extract yaw from rotation matrix
    const pitch = Math.sign(sinPitch) * (Math.PI * 0.5);
    const r01 = 2 * (x * y - w * z);
    const r11 = 1 - 2 * (x * x + z * z);
    const yaw = Math.atan2(-r01, r11);
    return [0, pitch, yaw];
  }

  const pitch = Math.asin(clamp(sinPitch, -1, 1));
  const roll = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
  const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
  return [roll, pitch, yaw];
}

/**
 * Construct shortest-arc unit quaternion rotating vector `from` onto vector `to`.
 * Handles both aligned and anti-parallel vectors safely.
 */
export function quatFromVectors(from: Vec3, to: Vec3): Quat {
  const u = vecNormalize(from);
  const v = vecNormalize(to);
  const dot = clamp(vecDot(u, v), -1, 1);

  if (dot > 1 - EPS) {
    return IDENTITY_QUAT;
  }
  if (dot < -1 + EPS) {
    // Pick an arbitrary axis orthogonal to `u`
    const orthoRef: Vec3 = Math.abs(u[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
    const axis = vecNormalize(vecCross(u, orthoRef));
    return [0, axis[0], axis[1], axis[2]];
  }

  const cross = vecCross(u, v);
  return quatNormalize([1 + dot, cross[0], cross[1], cross[2]]);
}

/**
 * Construct unit quaternion (body -> enu) from an orthonormal triad of body axes
 * expressed in ENU: `[bodyXEnu, bodyYEnu, bodyZEnu]`.
 */
export function quatFromBasisEnu(bodyXEnu: Vec3, bodyYEnu: Vec3, bodyZEnu: Vec3): Quat {
  // Columns of rotation matrix R (body -> enu) are bodyXEnu, bodyYEnu, bodyZEnu
  const m00 = bodyXEnu[0];
  const m01 = bodyYEnu[0];
  const m02 = bodyZEnu[0];
  const m10 = bodyXEnu[1];
  const m11 = bodyYEnu[1];
  const m12 = bodyZEnu[1];
  const m20 = bodyXEnu[2];
  const m21 = bodyYEnu[2];
  const m22 = bodyZEnu[2];

  const trace = m00 + m11 + m22;
  if (trace > 0) {
    const s = 0.5 / Math.sqrt(trace + 1);
    return quatNormalize([0.25 / s, (m21 - m12) * s, (m02 - m20) * s, (m10 - m01) * s]);
  }
  if (m00 > m11 && m00 > m22) {
    const s = 2 * Math.sqrt(1 + m00 - m11 - m22);
    return quatNormalize([(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s]);
  }
  if (m11 > m22) {
    const s = 2 * Math.sqrt(1 + m11 - m00 - m22);
    return quatNormalize([(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s]);
  }
  const s = 2 * Math.sqrt(1 + m22 - m00 - m11);
  return quatNormalize([(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s]);
}

/** Convert unit quaternion `q` (body -> enu) to row-major 3x3 rotation matrix. */
export function quatToMat3(q: Quat): Mat3 {
  const [w, x, y, z] = quatNormalize(q);
  const xx = x * x;
  const yy = y * y;
  const zz = z * z;
  const xy = x * y;
  const xz = x * z;
  const yz = y * z;
  const wx = w * x;
  const wy = w * y;
  const wz = w * z;

  return [
    1 - 2 * (yy + zz),
    2 * (xy - wz),
    2 * (xz + wy),
    2 * (xy + wz),
    1 - 2 * (xx + zz),
    2 * (yz - wx),
    2 * (xz - wy),
    2 * (yz + wx),
    1 - 2 * (xx + yy),
  ];
}

/** Multiply 3x3 row-major matrix `m` by column vector `v`. */
export function mat3MulVec(m: Mat3, v: Vec3): Vec3 {
  return [
    m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
    m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
    m[6] * v[0] + m[7] * v[1] + m[8] * v[2],
  ];
}

/** Multiply two 3x3 row-major matrices `a * b`. */
export function mat3Mul(a: Mat3, b: Mat3): Mat3 {
  return [
    a[0] * b[0] + a[1] * b[3] + a[2] * b[6],
    a[0] * b[1] + a[1] * b[4] + a[2] * b[7],
    a[0] * b[2] + a[1] * b[5] + a[2] * b[8],
    a[3] * b[0] + a[4] * b[3] + a[5] * b[6],
    a[3] * b[1] + a[4] * b[4] + a[5] * b[7],
    a[3] * b[2] + a[4] * b[5] + a[5] * b[8],
    a[6] * b[0] + a[7] * b[3] + a[8] * b[6],
    a[6] * b[1] + a[7] * b[4] + a[8] * b[7],
    a[6] * b[2] + a[7] * b[5] + a[8] * b[8],
  ];
}

/** Transpose of a 3x3 row-major matrix. */
export function mat3Transpose(m: Mat3): Mat3 {
  return [m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]];
}

/** Determinant of a 3x3 row-major matrix. */
export function mat3Det(m: Mat3): number {
  return (
    m[0] * (m[4] * m[8] - m[5] * m[7]) -
    m[1] * (m[3] * m[8] - m[5] * m[6]) +
    m[2] * (m[3] * m[7] - m[4] * m[6])
  );
}

/**
 * Exact 3x3 matrix inverse via cofactors/adjugate.
 * Throws if the matrix is singular (`|det| < 1e-18`).
 */
export function invertMat3(m: Mat3): Mat3 {
  const c00 = m[4] * m[8] - m[5] * m[7];
  const c01 = -(m[3] * m[8] - m[5] * m[6]);
  const c02 = m[3] * m[7] - m[4] * m[6];

  const c10 = -(m[1] * m[8] - m[2] * m[7]);
  const c11 = m[0] * m[8] - m[2] * m[6];
  const c12 = -(m[0] * m[7] - m[1] * m[6]);

  const c20 = m[1] * m[5] - m[2] * m[4];
  const c21 = -(m[0] * m[5] - m[2] * m[3]);
  const c22 = m[0] * m[4] - m[1] * m[3];

  const det = m[0] * c00 + m[1] * c01 + m[2] * c02;
  if (Math.abs(det) < 1e-18) {
    throw new Error(`invertMat3: singular matrix (det=${det})`);
  }
  const invDet = 1 / det;

  return [
    c00 * invDet,
    c10 * invDet,
    c20 * invDet,
    c01 * invDet,
    c11 * invDet,
    c21 * invDet,
    c02 * invDet,
    c12 * invDet,
    c22 * invDet,
  ];
}

/**
 * Assemble full symmetric 3x3 inertia tensor from principal diagonal `[Ixx, Iyy, Izz]`
 * and off-diagonal tensor components `[Ixy, Ixz, Iyz]` (where `I_ab = -integral(a * b dm)`).
 */
export function buildInertiaMatrix(diag: Vec3, products: Vec3): Mat3 {
  const [ixx, iyy, izz] = diag;
  const [ixy, ixz, iyz] = products;
  return [ixx, ixy, ixz, ixy, iyy, iyz, ixz, iyz, izz];
}

/**
 * Euler's rotational equations of motion for a rigid body with full 3x3 inertia tensor:
 *   `I * omega_dot + omega × (I * omega) = torque`
 *   `omega_dot = I^-1 * (torque - omega × (I * omega))`.
 */
export function eulerAngularAccel(
  inertia: Mat3,
  invInertia: Mat3,
  omegaBody: Vec3,
  torqueBody: Vec3
): Vec3 {
  const angularMomentum = mat3MulVec(inertia, omegaBody);
  const gyroscopicTorque = vecCross(omegaBody, angularMomentum);
  const netTorque = vecSub(torqueBody, gyroscopicTorque);
  return mat3MulVec(invInertia, netTorque);
}
