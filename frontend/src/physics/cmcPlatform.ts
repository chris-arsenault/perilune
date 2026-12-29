/** The CMC's stable platform: how it is aligned, how it is torqued, and the gimbal angles it reads. */

import { DEG_TO_RAD, type Mat3, type Quat, type Vec3 } from "../contracts";
import { LUNAR_EQUATOR_FRAME } from "./ephemeris";
import { clamp, mat3Mul, quatFromBasisEnu, quatRotateVec, vecDot, vecNormalize } from "./vecMath";

/** One gyro torquing pulse (rad): 2^21 to the turn. */
export const GYRO_PULSE_RAD = (2 * Math.PI) / 2 ** 21;
/** Torquing rate at 3200 pulses per second (deg/s). */
export const GYRO_TORQUE_RATE_DPS = (3_200 * 360) / 2 ** 21;

/**
 * Alignment (REF -> ECI) the platform has when the CMC starts. `Y_ref` is the lunar north pole,
 * so attitudes in the Moon's equatorial plane are pure `CDUY` pitch, clear of gimbal lock.
 */
export const CISLUNAR_CMC_REFSMMAT: Mat3 = (() => {
  const { basisX: x, basisY: y, basisZ: z } = LUNAR_EQUATOR_FRAME;
  return [x[0], z[0], -y[0], x[1], z[1], -y[1], x[2], z[2], -y[2]];
})();

/**
 * Extract orbital-plane CMC IMU gimbal angles `[yawX, pitchY, rollZ]` (rad) from body->ECI
 * quaternion without gimbal-lock singularity across 360-degree pitch flips AND 360-degree PTC roll.
 *
 * Sign convention matches `CislunarPhysicsEngine` body rates:
 * - `+omega_x` (body yaw) -> increases `yawX` (`CDUX`)
 * - `+omega_y` (body pitch) -> increases `pitchY` (`CDUY`)
 * - `+omega_z` (body roll) -> increases `rollZ` (`CDUZ`)
 */
export function computeCislunarCmcGimbalAngles(
  attitude: Quat,
  platform: Mat3 = CISLUNAR_CMC_REFSMMAT
): {
  readonly gimbalAnglesRad: Vec3;
  readonly gimbalLockWarning: boolean;
} {
  const bX = quatRotateVec(attitude, [1, 0, 0]);
  const bY = quatRotateVec(attitude, [0, 1, 0]);
  const bZ = quatRotateVec(attitude, [0, 0, 1]);

  const [refX, refYAxis, refZ] = platformAxes(platform);
  const zPz = vecDot(bZ, refYAxis);

  const pitchY = Math.atan2(vecDot(bZ, refX), vecDot(bZ, refZ));
  const elev = Math.asin(clamp(zPz, -1, 1));
  const yawX = -elev;

  const refYRaw: Vec3 = [
    refYAxis[0] - zPz * bZ[0],
    refYAxis[1] - zPz * bZ[1],
    refYAxis[2] - zPz * bZ[2],
  ];
  const refY = vecNormalize(refYRaw, refYAxis);
  const rollZ = Math.atan2(vecDot(bX, refY), vecDot(bY, refY));

  return {
    gimbalAnglesRad: [yawX, pitchY, rollZ],
    gimbalLockWarning: Math.abs(elev) > (70 * Math.PI) / 180,
  };
}

/** The attitude (body to ECI) those gimbal angles stand for: `R_y(pitch) R_x(yaw) R_z(roll)`. */
export function cmcGimbalAnglesToAttitude(angles: Vec3, platform: Mat3): Quat {
  const [yaw, pitch, roll] = angles;
  const [sx, cx] = [Math.sin(yaw), Math.cos(yaw)];
  const [sy, cy] = [Math.sin(pitch), Math.cos(pitch)];
  const [sz, cz] = [Math.sin(roll), Math.cos(roll)];
  const axes = mat3Mul(platform, [
    cy * cz + sy * sx * sz,
    -cy * sz + sy * sx * cz,
    sy * cx,
    cx * sz,
    cx * cz,
    -sx,
    -sy * cz + cy * sx * sz,
    sy * sz + cy * sx * cz,
    cy * cx,
  ]);
  return quatFromBasisEnu(...platformAxes(axes));
}

/** The platform's X, Y and Z axes on inertial axes. */
export function platformAxes(platform: Mat3): readonly [Vec3, Vec3, Vec3] {
  const column = (i: 0 | 1 | 2): Vec3 => [platform[i], platform[i + 3], platform[i + 6]];
  return [column(0), column(1), column(2)];
}

/** The alignment after turning the platform by `angleRad` about one of its own axes. */
export function turnPlatform(platform: Mat3, axis: 0 | 1 | 2, angleRad: number): Mat3 {
  const c = Math.cos(angleRad);
  const s = Math.sin(angleRad);
  const turn: Mat3 =
    axis === 0
      ? [1, 0, 0, 0, c, -s, 0, s, c]
      : axis === 1
        ? [c, 0, s, 0, 1, 0, -s, 0, c]
        : [c, -s, 0, s, c, 0, 0, 0, 1];
  return mat3Mul(platform, turn);
}

/** The alignment after the CMC torques by these angles (deg), in its order: Y, then Z, then X. */
export function torquePlatform(platform: Mat3, [x, y, z]: Vec3): Mat3 {
  const afterY = turnPlatform(platform, 1, y * DEG_TO_RAD);
  return turnPlatform(turnPlatform(afterY, 2, z * DEG_TO_RAD), 0, x * DEG_TO_RAD);
}

/**
 * Torquing angles (deg about X, Y, Z) that bring the platform's Y axis to `yAxisEci`, or its
 * opposite if that is nearer. Thrust at right angles to `Y_ref` needs no middle gimbal at all.
 */
export function torqueToYAxis(platform: Mat3, yAxisEci: Vec3): Vec3 {
  const [refX, refY, refZ] = platformAxes(platform);
  const side = vecDot(yAxisEci, refY) < 0 ? -1 : 1;
  const z = Math.atan2(-side * vecDot(yAxisEci, refX), side * vecDot(yAxisEci, refY));
  const x = Math.asin(clamp(side * vecDot(yAxisEci, refZ), -1, 1));
  return [x / DEG_TO_RAD, 0, z / DEG_TO_RAD];
}
