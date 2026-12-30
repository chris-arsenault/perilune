import { describe, expect, it } from "vitest";
import { expectNominalDescent, flyScenarioToLanding } from "./flight.test-helper";

// The 8x and 16x comparisons live in separate files so that they run in parallel.
describe("Full powered descent at 8x", () => {
  it("flies PDI_FULL to LANDED_NOMINAL identically at 1x (0.016 s) and 8x (0.128 s) with zero boomerang", async () => {
    const run1x = await flyScenarioToLanding("PDI_FULL", 800, 0.016);
    const run8x = await flyScenarioToLanding("PDI_FULL", 800, 0.128);
    expectNominalDescent(run1x);
    expectNominalDescent(run8x);

    expect(run1x.touchdownTimeSec).not.toBeNull();
    expect(run8x.touchdownTimeSec).not.toBeNull();
    expect(run1x.touchdownPosEnuM).not.toBeNull();
    expect(run8x.touchdownPosEnuM).not.toBeNull();
    expect(Math.abs((run1x.touchdownTimeSec ?? 0) - (run8x.touchdownTimeSec ?? 0))).toBeLessThan(
      0.2
    );

    const pos1 = run1x.touchdownPosEnuM!;
    const posN = run8x.touchdownPosEnuM!;
    expect(Math.hypot(pos1[0] - posN[0], pos1[1] - posN[1])).toBeLessThan(2.0);
    expect(
      Math.abs(
        (run1x.finalSnap.vehicle.touchdownVerticalSpeedMps ?? 0) -
          (run8x.finalSnap.vehicle.touchdownVerticalSpeedMps ?? 0)
      )
    ).toBeLessThan(0.05);
    expect(
      Math.abs(
        run1x.finalSnap.vehicle.propellant.dpsPropellantTotalKg -
          run8x.finalSnap.vehicle.propellant.dpsPropellantTotalKg
      )
    ).toBeLessThan(1.0);
  }, 120_000);
});
