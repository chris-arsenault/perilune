import { describe, expect, it } from "vitest";
import type { Vec3 } from "../contracts";
import {
  buildCislunarAttitude,
  CISLUNAR_CMC_REFSMMAT,
  computeCislunarCmcGimbalAngles,
  platformAxes,
  torquePlatform,
  torqueToYAxis,
  vecCross,
  vecDot,
  vecNormalize,
} from ".";

describe("CMC stable platform", () => {
  const burns: readonly Vec3[] = [
    [0.1, 0.2, 0.97],
    [-0.4, 0.1, -0.9],
    [0.9, 0.1, 0.3],
  ];

  it("turns so that a burn at right angles to the new Y axis needs no middle gimbal", () => {
    for (const raw of burns) {
      const burn = vecNormalize(raw);
      const yAxis = vecNormalize(vecCross(burn, [0.3, -0.8, 0.2]));
      const torque = torqueToYAxis(CISLUNAR_CMC_REFSMMAT, yAxis);
      const platform = torquePlatform(CISLUNAR_CMC_REFSMMAT, torque);
      const newY = platformAxes(platform)[1];
      expect(Math.abs(vecDot(newY, yAxis))).toBeCloseTo(1, 9);
      const [yaw, , roll] = computeCislunarCmcGimbalAngles(
        buildCislunarAttitude(burn, newY),
        platform
      ).gimbalAnglesRad;
      expect(yaw).toBeCloseTo(0, 6);
      expect(roll).toBeCloseTo(0, 6);
      expect(Math.max(...torque.map(Math.abs))).toBeLessThanOrEqual(90);
    }
  });
});
