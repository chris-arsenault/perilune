import { afterEach, describe, expect, it, vi } from "vitest";
import type { ManeuverPad } from "../contracts";
import { AutomatedCrew, PadBook } from "../crew";
import { flightPlanPad } from "../mission-control";
import { quatRotateVec, vecDot } from "../physics";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

/** Fly from lunar orbit until ten seconds after TEI is over, one way or another. */
function flyTei() {
  const sim = new UnifiedMissionSimulation("TEI_FULL");
  let snap = sim.getSnapshot();
  let sawEngine = false;
  let pointing = -1;
  const { directionEci } = flightPlanPad("TEI");
  for (let s = 0; s < 640; s++) {
    snap = sim.step(1);
    const lit = snap.reentry?.spsIgnited ?? false;
    if (lit && !sawEngine) {
      pointing = vecDot(quatRotateVec(snap.vehicle.attitude, [0, 0, 1]), directionEci);
    }
    sawEngine ||= lit;
  }
  const lmMassAboard = snap.vehicle.mass.totalMassKg > 20_000;
  return {
    titles: snap.events.map((e) => e.title),
    phase: snap.phase,
    sawEngine,
    pointing,
    lmMassAboard,
  };
}

function alterTeiPad(change: Partial<ManeuverPad> | null): void {
  const real = PadBook.prototype.pad;
  vi.spyOn(PadBook.prototype, "pad").mockImplementation(function (this: PadBook, burn) {
    const pad = real.call(this, burn);
    return burn === "TEI" ? pad && change && { ...pad, ...change } : pad;
  });
}

describe("TEI is flown by the CMC from what the crew keys in", () => {
  afterEach(() => vi.restoreAllMocks());

  it("leaves for Earth with the right PAD, pointed within a degree", () => {
    const { titles, phase, pointing, lmMassAboard } = flyTei();
    expect(titles).toContain("TEI IGNITION — AJ10-137 SPS");
    expect(titles).toContain("TEI CUTOFF — TRANSEARTH COAST INITIATED");
    expect(phase).toBe("TRANSEARTH_COAST");
    expect(pointing).toBeGreaterThan(Math.cos(Math.PI / 180));
    // The CMC's docking command must not bring a lunar module back.
    expect(lmMassAboard).toBe(false);
  }, 60_000);

  it("stays in lunar orbit when the PAD asks for too little", () => {
    alterTeiPad({ deltaVMps: 50 });
    const { titles, phase } = flyTei();
    expect(titles).toContain("TEI CUTOFF — STILL IN LUNAR ORBIT");
    expect(phase).toBe("LM_JETTISON");
  }, 60_000);

  it("does not burn without a PAD", () => {
    alterTeiPad(null);
    const { titles, sawEngine } = flyTei();
    expect(titles).toContain("TEI NOT FLOWN");
    expect(sawEngine).toBe(false);
  }, 60_000);

  it("does not burn when the crew keys nothing", () => {
    vi.spyOn(AutomatedCrew.prototype, "scheduleProcedure").mockImplementation(() => {});
    const { titles, sawEngine, phase } = flyTei();
    expect(titles).toContain("TEI NOT FLOWN");
    expect(sawEngine).toBe(false);
    expect(phase).toBe("LM_JETTISON");
  }, 60_000);
});
