import { describe, expect, it } from "vitest";
import { maneuverPadKeys } from "../crew";
import type { PadBook } from "../crew";
import type { CislunarComputerHarness } from "./cislunarComputerHarness";
import type { LuminaryLgcHarness } from "./computerHarness";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

const insides = (sim: UnifiedMissionSimulation) =>
  sim as unknown as {
    activeLeg: string;
    crewPads: PadBook;
    cislunarMode: string;
    returnLmJettisoned: boolean;
    cislunarComputer: CislunarComputerHarness;
    descentComputer: LuminaryLgcHarness;
  };

const nowSec = (sim: UnifiedMissionSimulation) => sim.getSnapshot().vehicle.missionTimeSec;

/** Step as the page does while it goes on. */
function flyWhile(sim: UnifiedMissionSimulation, goOn: () => boolean): void {
  let snap = sim.getSnapshot();
  while (goOn()) snap = sim.step(snap.timeScale > 16 ? snap.timeScale * 0.05 : 1);
}

/** Take the ship over, and key a burn in at the attitude on this PAD, 400 s from now. */
function keyBurn(sim: UnifiedMissionSimulation, like: "DOI" | "TEI", deltaVMps: number): number {
  const pad = insides(sim).crewPads.pad(like)!;
  sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
  sim.handleCommand({ type: "SET_CONTROL_MODE", mode: "PGNS_AUTO" });
  const tIgnSec = Math.round(nowSec(sim)) + 400;
  for (const key of maneuverPadKeys({ ...pad, tIgnSec, deltaVMps })) {
    sim.handleCommand({ type: "DSKY_KEY", key });
    sim.step(0.3);
  }
  return tIgnSec;
}

describe("a flight that included undocking", () => {
  it("gives attitude hold in the descent, and a whole burn by hand before TEI", () => {
    const sim = new UnifiedMissionSimulation("LUNAR_ORBIT_DOI");
    const inside = insides(sim);
    flyWhile(sim, () => inside.activeLeg === "CISLUNAR");
    expect(inside.activeLeg).toBe("DESCENT");
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    // Attitude held, with the rate-of-descent switch: not the raw jets of MANUAL_DIRECT
    expect(sim.getSnapshot().controlMode).toBe("P66_ROD");
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });

    flyWhile(sim, () => !inside.returnLmJettisoned);
    const tIgnSec = keyBurn(sim, "TEI", 400);
    while (nowSec(sim) < tIgnSec + 150) {
      sim.handleCommand({ type: "SET_TIME_SCALE", timeScale: 64 });
      sim.step(3.2);
    }
    expect(sim.getSnapshot().cislunar!.engineIgnited).toBe(false);
    expect(Math.abs(inside.cislunarComputer.readAccumulatedDeltaVMps() - 400)).toBeLessThan(1);
  }, 240_000);

  it("gives Eagle all of a second burn after DOI, at real time", () => {
    const sim = new UnifiedMissionSimulation("LUNAR_ORBIT_DOI");
    const inside = insides(sim);
    flyWhile(sim, () => inside.cislunarMode !== "DOI_COAST_TO_PDI");
    const tIgnSec = keyBurn(sim, "DOI", 60);
    sim.handleCommand({ type: "SET_AUTO_TIME_SCALE", enabled: true });
    let fastestLit = 0;
    flyWhile(sim, () => {
      const { vehicle, timeScale } = sim.getSnapshot();
      if (vehicle.dps.thrustN > 0) fastestLit = Math.max(fastestLit, timeScale);
      return vehicle.missionTimeSec < tIgnSec + 200;
    });
    expect(fastestLit).toBe(1);
    expect(sim.getSnapshot().vehicle.dps.thrustN).toBe(0);
    const { gainedMps } = inside.descentComputer.readOrbitBurn();
    expect(Math.abs(gainedMps - 60)).toBeLessThan(1);
  }, 120_000);
});
