import { describe, expect, it } from "vitest";
import type { Vec3 } from "../contracts";
import { landingSitePlatform, lmBurnAttitude } from "./lgcPlatform";
import { computeLmMassProperties } from "./massProperties";
import { computeDpsForceAndTorque } from "./propulsion";
import { quatRotateVec, vecDot, vecNorm, vecNormalize } from "./vecMath";

describe("lmBurnAttitude", () => {
  it("points the trimmed engine's thrust, not the hull, along the burn", () => {
    const { cgBodyM } = computeLmMassProperties(3_154, 5_046, 287);
    const direction = vecNormalize([0.3, -0.8, 0.5]);
    const attitude = lmBurnAttitude(direction, landingSitePlatform(369_940), cgBodyM);
    const offDeg = (body: Vec3) =>
      (Math.acos(Math.min(1, vecDot(quatRotateVec(attitude, body), direction))) * 180) / Math.PI;

    // Gimbal angles at which the engine pushes through the centre of mass
    const armM = cgBodyM[2] + 0.82;
    const dps = {
      thrustN: 18_000,
      gimbalPitchRad: Math.atan2(cgBodyM[0], armM),
      gimbalRollRad: Math.atan2(-cgBodyM[1], Math.hypot(cgBodyM[0], armM)),
    };
    const { forceBodyN, torqueBodyNm } = computeDpsForceAndTorque(dps, cgBodyM);
    expect(vecNorm(torqueBodyNm)).toBeLessThan(1);
    expect(offDeg(vecNormalize(forceBodyN))).toBeLessThan(0.01);
    expect(offDeg([0, 0, 1])).toBeGreaterThan(1);
  });
});
