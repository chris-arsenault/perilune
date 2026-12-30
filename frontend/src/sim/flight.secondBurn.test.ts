import { describe, expect, it } from "vitest";
import { RAD_TO_DEG, type DskyKey, type ManeuverPad } from "../contracts";
import { maneuverPadKeys, type PadBook } from "../crew";
import { FLIGHT_PLAN } from "../mission-control";
import { coastTo } from "../mission-control/propagation";
import { DOI_ENGINE } from "../mission-control/referenceMission";
import { targetDescentOrbit } from "../mission-control/targeting";
import { landingSitePlatform, lmBurnAttitude, lmGimbalAngles } from "../physics";
import type { LmOrbitPhysicsEngine } from "../physics";
import type { CislunarComputerHarness } from "./cislunarComputerHarness";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

const insides = (sim: UnifiedMissionSimulation) =>
  sim as unknown as {
    crewPads: PadBook;
    lmOrbit: LmOrbitPhysicsEngine;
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

/** A burn on the next revolution that puts perilune back where descent can start. */
function correction(sim: UnifiedMissionSimulation, like: ManeuverPad): ManeuverPad {
  const { missionTimeSec: tSec, positionEciM, velocityEciMps, mass } = insides(sim).lmOrbit.state;
  const here = { tSec, posEciM: positionEciM, velEciMps: velocityEciMps };
  const plan = targetDescentOrbit(coastTo(here, tSec + 3_500), DOI_ENGINE, mass.totalMassKg)!;
  const platform = landingSitePlatform(FLIGHT_PLAN.landingSec);
  const attitude = lmBurnAttitude(plan.directionEci, platform, mass.cgBodyM);
  const [roll, pitch, yaw] = lmGimbalAngles(attitude, platform).map(
    (rad) => (rad * RAD_TO_DEG + 360) % 360
  );
  return { ...like, ...plan, gimbalDeg: [roll, pitch, yaw], perilune: undefined };
}

describe("Eagle burning again after DOI", () => {
  it.each([
    ["too high", 200, 0, /1\d\.\d km up where descent has to start, too high/],
    ["too low", 0, 3.4, /0\.\d km up where descent has to start, too low/],
  ])(
    "is logged, and gets descent data for the new orbit when the first was %s",
    (problem, lateSec, extraMps, refusal) => {
      const sim = new UnifiedMissionSimulation("LUNAR_ORBIT_DOI");
      takeOver(sim);
      const pad = insides(sim).crewPads.pad("DOI")!;
      const wrong = {
        ...pad,
        tIgnSec: pad.tIgnSec + lateSec,
        deltaVMps: pad.deltaVMps + extraMps,
      };
      // Keyed at automatic warp this takes three minutes, and then Eagle has to turn
      fly(sim, pad.tIgnSec - 400);
      press(sim, maneuverPadKeys(wrong));
      const first = fly(sim, pad.tIgnSec + 4_000, (title) => title === "NO POWERED DESCENT");
      expect(first.all("NO POWERED DESCENT").map((e) => e.detail)).toEqual([
        expect.stringMatching(refusal),
      ]);
      expect(insides(sim).crewPads.descent).toBeNull();

      const fix = correction(sim, pad);
      fly(sim, fix.tIgnSec - 500);
      press(sim, maneuverPadKeys(fix));
      const burn = fly(sim, fix.tIgnSec + fix.burnSec + 60);
      expect(burn.all("UNSCHEDULED BURN IGNITION — LM-5 EAGLE DPS")).toHaveLength(1);
      expect(burn.all("UNSCHEDULED BURN CUTOFF")).toHaveLength(1);
      expect(burn.all("DOI IGNITION — LM-5 EAGLE DPS")).toHaveLength(1);

      sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });
      const next = fly(sim, fix.tIgnSec + 4_500, (title) =>
        problem === "too low" ? /HAS LANDED|CRASH/.test(title) : title === "PDI PAD RECEIVED"
      );
      expect(next.all("PDI PAD RECEIVED")).toHaveLength(1);
      expect(insides(sim).crewPads.descent!.altitudeM).toBeGreaterThan(14_500);
      expect(insides(sim).crewPads.descent!.altitudeM).toBeLessThan(15_700);
      if (problem === "too low") {
        expect(next.snap.vehicle.touchdownStatus).toBe("LANDED_NOMINAL");
      }
    },
    240_000
  );
});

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
