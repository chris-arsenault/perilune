import { describe, expect, it } from "vitest";
import type { Quat, Vec3 } from "../contracts";
import {
  CSM_COLLAR_BODY_M,
  dockingGeometry,
  LM_DOCKED_TO_CSM,
  LM_DROGUE_BODY_M,
  lookThroughDockingSight,
  meetDrogue,
  type DockingBody,
} from "./docking";
import { quatFromAxisAngle, quatMul, quatRotateVec, vecSub } from "./vecMath";

const STILL = { omegaBody: [0, 0, 0], cgBodyM: [0, 0, 0] } as const;

/** Columbia at the origin; Eagle `gapM` ahead and `lateralM` aside, coming on at `closingMps`. */
function approach(
  gapM: number,
  closingMps: number,
  lateralM = 0,
  turn: Quat = [1, 0, 0, 0]
): [DockingBody, DockingBody] {
  const attitude = quatMul(LM_DOCKED_TO_CSM, turn);
  const drogue: Vec3 = [lateralM, 0, CSM_COLLAR_BODY_M[2] + gapM];
  return [
    { ...STILL, originM: [0, 0, 0], velocityMps: [0, 0, 0], attitude: [1, 0, 0, 0] },
    {
      ...STILL,
      originM: vecSub(drogue, quatRotateVec(attitude, LM_DROGUE_BODY_M)),
      velocityMps: [0, 0, -closingMps],
      attitude,
    },
  ];
}

const contact = (...args: Parameters<typeof approach>) =>
  meetDrogue(dockingGeometry(...approach(...args)), 0);

describe("docking probe and drogue", () => {
  it("measures gap, offset, closing speed and misalignment", () => {
    const g = dockingGeometry(...approach(4, 0.2, 0.5, quatFromAxisAngle([1, 0, 0], 0.1)));
    expect(g.gapM).toBeCloseTo(4 * Math.cos(0.1), 6);
    expect(Math.hypot(...g.lateralM)).toBeCloseTo(Math.hypot(0.5, 4 * Math.sin(0.1)), 6);
    expect(g.closingMps).toBeCloseTo(0.2 * Math.cos(0.1), 6);
    expect(Math.hypot(...g.attitudeErrorRad)).toBeCloseTo(0.1, 6);
  });

  it("captures within the probe's limits and not outside them", () => {
    expect(contact(0, 0.1).captured).toBe(true);
    expect(contact(0, 0.01).captured).toBe(false); // Too gentle to trip the latches
    expect(contact(0, 0.6).captured).toBe(false);
    expect(contact(0, 0.1, 0.4).captured).toBe(false);
    expect(contact(0, 0.1, 0, quatFromAxisAngle([0, 1, 0], 0.3)).captured).toBe(false);
  });

  it("shows range, range rate and direction only while the target is in the window", () => {
    const sight = lookThroughDockingSight(...approach(10, 0.3))!;
    expect(sight.rangeM).toBeCloseTo(10, 1);
    expect(sight.rangeRateMps).toBeCloseTo(-0.3, 3);
    expect(Math.hypot(...sight.lineOfSightRad)).toBeLessThan(0.02);

    const [csm, lm] = approach(10, 0.3);
    expect(lookThroughDockingSight({ ...csm, attitude: [0, 1, 0, 0] }, lm)).toBeNull();
  });
});
