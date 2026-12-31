import { describe, expect, it } from "vitest";
import { EARTH_MU, EARTH_RADIUS, SATURN_V_STAGES } from "../../../contracts";
import { compareStaging, peakAltitudeM } from "./staging";

const [first, second] = SATURN_V_STAGES;

describe("empty stage comparison", () => {
  it("agrees with an independent fourth-order integration for the full second-stage burn", () => {
    // Reference peaks from 0.1 s RK4 steps, in metres. Allow 2 m for the 1 s midpoint steps.
    const result = compareStaging(first.dryMassKg, second.propellantMassKg);
    expect(Math.abs(result.attachedM - 731_447.75)).toBeLessThan(2);
    expect(Math.abs(result.droppedM - 1_338_273.46)).toBeLessThan(2);
    expect(Math.abs(result.matchedBurnKg - 344_094.83)).toBeLessThan(1);
  });

  it("coasts to the same height with no burn, regardless of mass", () => {
    const coast = 1 / (1 / (EARTH_RADIUS + 60_000) - 1_500 ** 2 / (2 * EARTH_MU)) - EARTH_RADIUS;
    expect(compareStaging(first.dryMassKg, 0)).toEqual({
      attachedM: coast,
      droppedM: coast,
      matchedBurnKg: 0,
    });
  });

  it("eliminates both differences when the empty stage weighs nothing", () => {
    const result = compareStaging(0, 200_000);
    expect(result.attachedM).toBe(result.droppedM);
    expect(result.matchedBurnKg).toBe(200_000);
  });

  it("isolates the retained mass and matches the lower peak by cutting off early", () => {
    for (const fuel of [100, 100_000, 350_000, second.propellantMassKg]) {
      const nominal = compareStaging(first.dryMassKg, fuel);
      const heavy = compareStaging(200_000, fuel);
      expect(heavy.droppedM).toBe(nominal.droppedM);
      expect(heavy.attachedM).toBeLessThan(nominal.attachedM);
      expect(nominal.attachedM).toBeLessThan(nominal.droppedM);
      expect(nominal.matchedBurnKg).toBeLessThan(fuel);
      expect(heavy.matchedBurnKg).toBeLessThan(nominal.matchedBurnKg);
      expect(Math.abs(peakAltitudeM(0, nominal.matchedBurnKg) - nominal.attachedM)).toBeLessThan(1);
    }
  });
});
