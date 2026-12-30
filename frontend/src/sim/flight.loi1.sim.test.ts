import { afterEach, describe, expect, it, vi } from "vitest";
import type { ManeuverPad } from "../contracts";
import { AutomatedCrew, PadBook } from "../crew";
import { RadioLink } from "../radio";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

/** Fly from five minutes before LOI-1 until it is over, one way or another. */
function flyLoi1() {
  const sim = new UnifiedMissionSimulation("LOI_BURN");
  let snap = sim.getSnapshot();
  let sawEngine = false;
  for (let s = 0; s < 800 && snap.phase === "LOI_BURN"; s++) {
    snap = sim.step(1);
    sawEngine ||= snap.cislunar?.engineIgnited ?? false;
  }
  return { titles: snap.events.map((e) => e.title), phase: snap.phase, sawEngine };
}

/** Change the LOI-1 PAD the crew has in hand. */
function alterLoi1Pad(change: Partial<ManeuverPad> | null): void {
  const real = PadBook.prototype.pad;
  vi.spyOn(PadBook.prototype, "pad").mockImplementation(function (this: PadBook, burn) {
    const pad = real.call(this, burn);
    return burn === "LOI1" ? pad && change && { ...pad, ...change } : pad;
  });
}

describe("LOI-1 is flown by the CMC from what the crew keys in", () => {
  afterEach(() => vi.restoreAllMocks());

  it("captures into lunar orbit with the right PAD", () => {
    const { titles, phase } = flyLoi1();
    expect(titles).toContain("LOI-1 CUTOFF");
    expect(phase).toBe("LUNAR_ORBIT");
  }, 60_000);

  it("burns too little with a wrong PAD, and is not captured", () => {
    alterLoi1Pad({ deltaVMps: 100 });
    const { titles, phase } = flyLoi1();
    expect(titles).toContain("LOI-1 CUTOFF");
    expect(titles).toContain("NOT CAPTURED BY THE MOON");
    expect(phase).toBe("TRANSLUNAR_COAST");
  }, 60_000);

  it("does not burn without a PAD", () => {
    alterLoi1Pad(null);
    const { sawEngine, phase } = flyLoi1();
    expect(sawEngine).toBe(false);
    expect(phase).toBe("TRANSLUNAR_COAST");
  }, 60_000);

  it("does not burn when the crew keys nothing", () => {
    vi.spyOn(AutomatedCrew.prototype, "scheduleProcedure").mockImplementation(() => {});
    const { titles, sawEngine } = flyLoi1();
    expect(titles).toContain("LOI-1 NOT FLOWN");
    expect(sawEngine).toBe(false);
  }, 60_000);

  it("flies past the Moon when the radio is dead on the way there", () => {
    vi.spyOn(RadioLink.prototype, "receive").mockReturnValue([]);
    const sim = new UnifiedMissionSimulation("TRANSLUNAR_COAST");
    let snap = sim.step(0);
    while (snap.vehicle.missionTimeSec < 77 * 3600) {
      snap = sim.step(snap.timeScale > 16 ? snap.timeScale * 0.016 : 0.25);
      expect(snap.cislunar?.engineIgnited).toBe(false);
    }
    expect(snap.events.map((e) => e.title)).toContain("LOI-1 NOT FLOWN");
    expect(snap.phase).toBe("TRANSLUNAR_COAST");
  }, 60_000);
});
