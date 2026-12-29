/** How the CMC's stable platform is aligned, and the gimbal angles an attitude reads on it. */

import type { Mat3, Quat, Vec3 } from "../contracts";
import { LUNAR_EQUATOR_FRAME } from "./ephemeris";
import { clamp, quatRotateVec, vecDot, vecNormalize } from "./vecMath";

/**
 * Inertial orientation of the CMC stable platform (REF -> ECI). `Y_ref` is the lunar north pole,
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
export function computeCislunarCmcGimbalAngles(attitude: Quat): {
  readonly gimbalAnglesRad: Vec3;
  readonly gimbalLockWarning: boolean;
} {
  const bX = quatRotateVec(attitude, [1, 0, 0]);
  const bY = quatRotateVec(attitude, [0, 1, 0]);
  const bZ = quatRotateVec(attitude, [0, 0, 1]);

  const zPx = vecDot(bZ, LUNAR_EQUATOR_FRAME.basisX);
  const zPy = vecDot(bZ, LUNAR_EQUATOR_FRAME.basisY);
  const zPz = vecDot(bZ, LUNAR_EQUATOR_FRAME.basisZ);

  const pitchY = Math.atan2(zPx, -zPy);
  const elev = Math.asin(clamp(zPz, -1, 1));
  const yawX = -elev;

  const refYRaw: Vec3 = [
    LUNAR_EQUATOR_FRAME.basisZ[0] - zPz * bZ[0],
    LUNAR_EQUATOR_FRAME.basisZ[1] - zPz * bZ[1],
    LUNAR_EQUATOR_FRAME.basisZ[2] - zPz * bZ[2],
  ];
  const refY = vecNormalize(refYRaw, LUNAR_EQUATOR_FRAME.basisZ);
  const rollZ = Math.atan2(vecDot(bX, refY), vecDot(bY, refY));

  return {
    gimbalAnglesRad: [yawX, pitchY, rollZ],
    gimbalLockWarning: Math.abs(elev) > (70 * Math.PI) / 180,
  };
}
