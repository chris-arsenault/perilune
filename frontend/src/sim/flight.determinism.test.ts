import { describe, expect, it } from "vitest";
import type { ObservatorySnapshot } from "../contracts";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

describe("LOI-1 flown at different frame rates", () => {
  it("is bit-identical at 0.016 s and 0.128 s per frame", async () => {
    // Stop during the burn: the coast that follows advances by whole frames, not by 25 ms ticks.
    const flyLoi = async (frameSec: number): Promise<ObservatorySnapshot> => {
      const sim = new UnifiedMissionSimulation("LOI_BURN");
      const frames = Math.round(960 / frameSec);
      let snap = sim.getSnapshot();
      for (let i = 0; i < frames; i++) {
        snap = sim.step(frameSec);
        if (i % 1_000 === 0) await new Promise<void>((resolve) => setTimeout(resolve, 0));
      }
      return snap;
    };
    const slow = await flyLoi(0.016);
    const fast = await flyLoi(0.128);

    expect(slow.phase).toBe("LOI_BURN");
    expect(slow.cislunar!.engineIgnited).toBe(true);
    expect(slow.lvdc!.mode).toBe("DETACHED");
    expect(fast.vehicle.positionEnuM).toEqual(slow.vehicle.positionEnuM);
    expect(fast.vehicle.velocityEnuMps).toEqual(slow.vehicle.velocityEnuMps);
    expect(fast.cislunar!.spsPropellantKg).toBe(slow.cislunar!.spsPropellantKg);
    expect(fast.agc.registers.cycles).toBe(slow.agc.registers.cycles);
  }, 180_000);
});
