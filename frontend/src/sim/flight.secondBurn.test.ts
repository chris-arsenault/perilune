import { describe, expect, it } from "vitest";
import type { DskyKey } from "../contracts";
import { maneuverPadKeys, type PadBook } from "../crew";
import type { CislunarComputerHarness } from "./cislunarComputerHarness";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

const insides = (sim: UnifiedMissionSimulation) =>
  sim as unknown as {
    crewPads: PadBook;
    cislunarComputer: CislunarComputerHarness;
  };

/** Fly on with automatic warp, collecting what is logged, until `isOver` or the time given. */
function fly(sim: UnifiedMissionSimulation, untilSec: number, isOver?: (title: string) => boolean) {
  const seen = new Map<string, { title: string; detail: string }>();
  let snap = sim.getSnapshot();
  let over = false;
  while (!over && snap.vehicle.missionTimeSec < untilSec) {
    snap = sim.step(snap.timeScale > 16 ? snap.timeScale * 0.05 : 0.5);
    for (const { id, title, detail } of snap.events) {
      if (!seen.has(id)) over ||= isOver?.(title) ?? false;
      seen.set(id, { title, detail });
    }
  }
  return { all: (title: string) => [...seen.values()].filter((e) => e.title === title), snap };
}

function press(sim: UnifiedMissionSimulation, keys: readonly DskyKey[]): void {
  for (const key of keys) {
    const { timeScale } = sim.handleCommand({ type: "DSKY_KEY", key });
    sim.step(0.25 * timeScale);
  }
}

function takeOver(sim: UnifiedMissionSimulation): void {
  sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
  sim.handleCommand({ type: "SET_CONTROL_MODE", mode: "PGNS_AUTO" });
}

describe("a burn still waiting in Columbia at undocking", () => {
  it.each(["MANUAL", "AUTO"] as const)(
    "is logged and taken out of her computer in %s",
    (mode) => {
      const sim = new UnifiedMissionSimulation("LOI_BURN");
      const { crewPads } = insides(sim);
      fly(sim, 90 * 3600, (title) => title === "DOI PAD RECEIVED");
      const doi = crewPads.pad("DOI")!;
      fly(sim, doi.tIgnSec - 1_500);
      takeOver(sim);
      press(sim, maneuverPadKeys({ ...crewPads.pad("LOI2")!, tIgnSec: doi.tIgnSec + 3_600 }));
      expect(insides(sim).cislunarComputer.readPendingBurn()?.armed).toBe(true);
      sim.handleCommand({ type: "SET_OPERATION_MODE", mode });
      const { all } = fly(sim, doi.tIgnSec - 550);
      expect(all("LM-5 EAGLE UNDOCKING — COLUMBIA & EAGLE SEPARATE")).toHaveLength(1);
      expect(all("COLUMBIA'S BURN WILL NOT BE FLOWN")).toHaveLength(1);
      // The crew does it in AUTO; in MANUAL the log says that the simulator did
      expect(all("COLUMBIA'S BURN WILL NOT BE FLOWN")[0].detail).toMatch(
        mode === "AUTO" ? /the crew puts/ : /the simulator puts/
      );
      const { cislunarComputer } = insides(sim);
      expect(cislunarComputer.readPendingBurn()).toBeNull();
      expect(cislunarComputer.readDsky().prog).toBe("00");
    },
    180_000
  );
});
