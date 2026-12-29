/** The lunar module's stable platform, aligned with the landing site. */

import { DPS_NOZZLE_PIVOT_BODY_M, type Mat3, type Quat, type Vec3 } from "../contracts";
import { buildCislunarAttitude } from "./cislunarPhysics";
import { getTranquilityBasisMci } from "./ephemeris";
import { computeCduGimbalAngles } from "./sensors";
import { quatFromVectors, quatMul, vecScale, vecSub } from "./vecMath";

/**
 * Landing-site alignment for a landing at `tSec`, as the rotation from inertial axes to platform
 * axes: X west along the approach, Y south, Z up at the site. It then stays fixed in space.
 */
export function landingSitePlatform(tSec: number): Mat3 {
  const { eastMci: e, northMci: n, upMci: u } = getTranquilityBasisMci(tSec);
  return [-e[0], -e[1], -e[2], -n[0], -n[1], -n[2], u[0], u[1], u[2]];
}

/**
 * Attitude with the descent engine pushing along `thrustEci`, turned to spare the middle gimbal.
 * The engine is trimmed to push through the centre of mass, which is not straight above it.
 */
export function lmBurnAttitude(thrustEci: Vec3, platform: Mat3, cgBodyM: Vec3): Quat {
  const thrustBody = vecSub(cgBodyM, DPS_NOZZLE_PIVOT_BODY_M);
  return quatMul(
    buildCislunarAttitude(thrustEci, [platform[3], platform[4], platform[5]]),
    quatFromVectors(thrustBody, [0, 0, 1])
  );
}

/** Outer, inner and middle gimbal angles (rad) at an attitude. */
export function lmGimbalAngles(attitude: Quat, platform: Mat3): Vec3 {
  return computeCduGimbalAngles(attitude, platform).gimbalAnglesRad;
}

/** Unit vector opposite to a velocity. */
export function retrograde(velocity: Vec3): Vec3 {
  return vecScale(velocity, -1 / Math.max(Math.hypot(...velocity), 1e-9));
}
