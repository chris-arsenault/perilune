import { describe, expect, it, vi } from "vitest";
import type { DskyKey, ManeuverPad } from "../contracts";
import { maneuverPadKeys, platformTorqueKeys } from "../crew";
import type { PadBook } from "../crew";
import type { CislunarComputerHarness } from "./cislunarComputerHarness";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

const insides = (sim: UnifiedMissionSimulation) =>
  sim as unknown as { crewPads: PadBook; cislunarComputer: CislunarComputerHarness };

/** Fly on with automatic warp, as the page does, and return when each event was logged. */
function flyWhile(sim: UnifiedMissionSimulation, goOn: (tSec: number) => boolean) {
  const seen = new Map<string, number>();
  let snap = sim.getSnapshot();
  while (goOn(snap.vehicle.missionTimeSec)) {
    snap = sim.step(snap.timeScale > 16 ? snap.timeScale * 0.05 : 1);
    for (const e of snap.events) {
      if (!seen.has(e.title)) seen.set(e.title, snap.vehicle.missionTimeSec);
    }
  }
  return seen;
}

/** Fly until this burn's PAD is aboard, then put the ship in somebody's hands at the page. */
function takeOverFor(burn: "MCC2" | "LOI1" | "LOI2") {
  const sim = new UnifiedMissionSimulation(burn === "MCC2" ? "TDE_DOCKING" : "LOI_BURN");
  const { crewPads } = insides(sim);
  flyWhile(sim, (t) => !crewPads.pad(burn) && t < 90 * 3600);
  sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
  sim.handleCommand({ type: "SET_CONTROL_MODE", mode: "PGNS_AUTO" });
  return { sim, pad: crewPads.pad(burn)! };
}

/** Press keys at a person's pace on the wall clock, whatever the warp is. */
function press(sim: UnifiedMissionSimulation, keys: readonly DskyKey[]): void {
  for (const key of keys) {
    const { timeScale } = sim.handleCommand({ type: "DSKY_KEY", key });
    sim.step(0.25 * timeScale);
  }
}

/** Key a PAD in by hand at the page, turning the platform first if it says so. */
function keyIn(sim: UnifiedMissionSimulation, pad: ManeuverPad): void {
  if (pad.gyroTorqueDeg) press(sim, platformTorqueKeys(pad.gyroTorqueDeg));
  while (insides(sim).cislunarComputer.isTorquingPlatform()) sim.step(1);
  press(sim, maneuverPadKeys(pad));
}

const NAMES = { MCC2: "MCC-2", LOI1: "LOI-1", LOI2: "LOI-2" } as const;

describe("a burn on the way to the Moon, keyed for later than the PAD says", () => {
  it.each([
    ["MCC2", 200],
    ["LOI1", 200],
    ["LOI2", 200],
  ] as const)(
    "flies %s %i s late, through to its cutoff",
    (burn, lateSec) => {
      const { sim, pad } = takeOverFor(burn);
      const tIgnSec = pad.tIgnSec + lateSec;
      flyWhile(sim, (t) => t < pad.tIgnSec - 500);
      keyIn(sim, { ...pad, tIgnSec });
      const seen = flyWhile(sim, (t) => t < tIgnSec + pad.burnSec + 60);
      const titles = [...seen.keys()];
      expect(titles).not.toContain(`${NAMES[burn]} NOT FLOWN`);
      expect(seen.get(`${NAMES[burn]} IGNITION — AJ10-137 SPS`)).toBeCloseTo(tIgnSec, -1);
      expect(titles).toContain(`${NAMES[burn]} CUTOFF`);
    },
    180_000
  );

  it("is not flown if P40 refused it, and is still followed if keyed again after that", () => {
    const { sim, pad } = takeOverFor("LOI2");
    flyWhile(sim, (t) => t < pad.tIgnSec - 200);
    // Gone by before the last key
    keyIn(sim, { ...pad, tIgnSec: pad.tIgnSec - 195 });
    expect([...flyWhile(sim, (t) => t < pad.tIgnSec + 60).keys()]).toContain("LOI-2 NOT FLOWN");

    const tIgnSec = pad.tIgnSec + 600;
    keyIn(sim, { ...pad, tIgnSec });
    const seen = flyWhile(sim, (t) => t < tIgnSec + pad.burnSec + 60);
    expect(seen.get("LOI-2 IGNITION — AJ10-137 SPS")).toBeCloseTo(tIgnSec, -1);
    expect([...seen.keys()]).toContain("LOI-2 CUTOFF");
    expect(sim.getSnapshot().phase).toBe("LUNAR_ORBIT");
    expect(seen.has("LUNAR ORBIT NOT CIRCULARIZED")).toBe(true);
  }, 180_000);

  it("ends when the keying is abandoned, and the flight goes on to the LOI-1 PAD", () => {
    // Nobody has been at the DSKY for five minutes
    const proto = UnifiedMissionSimulation.prototype as unknown as { isBurnInHand(): boolean };
    const inHand = proto.isBurnInHand;
    const spy = vi.spyOn(proto, "isBurnInHand").mockImplementation(function (this: unknown) {
      const { lastKeypress, cislunarStep } = this as {
        lastKeypress: { missionTimeSec: number } | null;
        cislunarStep: { state: { missionTimeSec: number } };
      };
      const idleSec = cislunarStep.state.missionTimeSec - (lastKeypress?.missionTimeSec ?? 0);
      return idleSec < 300 && inHand.call(this);
    });
    const { sim, pad } = takeOverFor("MCC2");
    flyWhile(sim, (t) => t < pad.tIgnSec - 200);
    press(sim, maneuverPadKeys(pad).slice(0, 25)); // P30, and half of the ignition time

    const missed = new Set<number>();
    let fastest = 0;
    let snap = sim.getSnapshot();
    while (snap.vehicle.missionTimeSec < 74 * 3600 && !insides(sim).crewPads.pad("LOI1")) {
      snap = sim.step(snap.timeScale > 16 ? snap.timeScale * 0.05 : 1);
      fastest = Math.max(fastest, snap.timeScale);
      for (const e of snap.events) {
        if (e.title === "MCC-2 NOT FLOWN") missed.add(e.missionTimeSec);
      }
    }
    spy.mockRestore();
    expect(insides(sim).cislunarComputer.readPendingBurn()).toMatchObject({ tIgnSec: null });
    expect([...missed]).toHaveLength(1);
    expect([...missed][0] - pad.tIgnSec).toBeLessThan(400);
    expect(fastest).toBe(4_096);
    expect(insides(sim).crewPads.pad("LOI1")).not.toBeNull();
  }, 180_000);
});

describe("automatic warp while somebody keys a burn in", () => {
  it("drops from 4096x at the first key and stops for the ignition they keyed", () => {
    const sim = new UnifiedMissionSimulation("TRANSLUNAR_COAST");
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    sim.handleCommand({ type: "SET_CONTROL_MODE", mode: "PGNS_AUTO" });
    let snap = sim.getSnapshot();
    while (snap.timeScale < 4_096) snap = sim.step(snap.timeScale * 0.05);
    const startSec = snap.vehicle.missionTimeSec;
    const tIgnSec = Math.round(startSec) + 1_500;
    const pad: ManeuverPad = {
      kind: "MANEUVER_PAD",
      burn: "MCC2",
      tIgnSec,
      deltaVMps: 5,
      gimbalDeg: [0, 30, 20],
      directionEci: [1, 0, 0],
      burnSec: 4,
      onTarget: true,
    };
    keyIn(sim, { ...pad, gyroTorqueDeg: [-3, 0, 5] });
    snap = sim.getSnapshot();
    expect(snap.agc.dsky.lamps.oprErr).toBe(false);
    expect(insides(sim).cislunarComputer.readPendingBurn()?.tIgnSec).toBe(tIgnSec);
    expect(snap.vehicle.missionTimeSec - startSec).toBeLessThan(400);
    while (!snap.cislunar?.engineIgnited && snap.vehicle.missionTimeSec < tIgnSec + 30) {
      snap = sim.step(snap.timeScale * 0.05);
    }
    expect(snap.timeScale).toBe(1);
    expect(Math.abs(snap.vehicle.missionTimeSec - tIgnSec)).toBeLessThan(0.5);
  }, 120_000);
});
