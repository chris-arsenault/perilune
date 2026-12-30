import { describe, expect, it } from "vitest";
import { expectNominalDescent, flyScenarioToLanding } from "./flight.test-helper";

// The 8x and 16x comparisons live in separate files so that they run in parallel.
describe("Full powered descent at 16x", () => {
  it("flies PDI_FULL to LANDED_NOMINAL identically at 1x (0.016 s) and 16x (0.256 s) with zero boomerang", async () => {
    const run1x = await flyScenarioToLanding("PDI_FULL", 800, 0.016);
    const run16x = await flyScenarioToLanding("PDI_FULL", 800, 0.256);
    expectNominalDescent(run1x);
    expectNominalDescent(run16x);

    expect(run1x.touchdownTimeSec).not.toBeNull();
    expect(run16x.touchdownTimeSec).not.toBeNull();
    expect(run1x.touchdownPosEnuM).not.toBeNull();
    expect(run16x.touchdownPosEnuM).not.toBeNull();
    expect(Math.abs((run1x.touchdownTimeSec ?? 0) - (run16x.touchdownTimeSec ?? 0))).toBeLessThan(
      0.3
    );

    const pos1 = run1x.touchdownPosEnuM!;
    const posN = run16x.touchdownPosEnuM!;
    expect(Math.hypot(pos1[0] - posN[0], pos1[1] - posN[1])).toBeLessThan(2.0);
    expect(
      Math.abs(
        (run1x.finalSnap.vehicle.touchdownVerticalSpeedMps ?? 0) -
          (run16x.finalSnap.vehicle.touchdownVerticalSpeedMps ?? 0)
      )
    ).toBeLessThan(0.05);
    expect(
      Math.abs(
        run1x.finalSnap.vehicle.propellant.dpsPropellantTotalKg -
          run16x.finalSnap.vehicle.propellant.dpsPropellantTotalKg
      )
    ).toBeLessThan(1.0);
  }, 120_000);
});
