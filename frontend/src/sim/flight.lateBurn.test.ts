import { describe, expect, it } from "vitest";
import type { ManeuverPad, Vec3 } from "../contracts";
import { maneuverPadKeys, platformTorqueKeys } from "../crew";
import type { PadBook } from "../crew";
import type { CislunarComputerHarness } from "./cislunarComputerHarness";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

const insides = (sim: UnifiedMissionSimulation) =>
  sim as unknown as {
    crewPads: PadBook;
    cislunarComputer: CislunarComputerHarness;
    keyedBurn: object | null;
    returnMode: string;
  };

/** Give the page the keyboard, and leave the jets with the CMC. */
function takeOver(sim: UnifiedMissionSimulation): void {
  sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
  sim.handleCommand({ type: "SET_CONTROL_MODE", mode: "PGNS_AUTO" });
}

function start(preset: "TRANSEARTH_COAST" | "TEI_FULL"): UnifiedMissionSimulation {
  const sim = new UnifiedMissionSimulation(preset);
  takeOver(sim);
  return sim;
}

function waitForPad(sim: UnifiedMissionSimulation, burn: "MCC5" | "TEI"): ManeuverPad {
  for (let i = 0; i < 900 && !insides(sim).crewPads.pad(burn); i++) sim.step(1);
  return insides(sim).crewPads.pad(burn)!;
}

function press(sim: UnifiedMissionSimulation, keys: ReturnType<typeof maneuverPadKeys>): void {
  for (const key of keys) {
    sim.handleCommand({ type: "DSKY_KEY", key });
    sim.step(0.2);
  }
}

function turnPlatform(sim: UnifiedMissionSimulation, deg: Vec3 | undefined): void {
  if (deg) press(sim, platformTorqueKeys(deg));
  while (insides(sim).cislunarComputer.isTorquingPlatform()) sim.step(1);
}

/** Key a PAD in by hand at the page, turning the platform first if it says so. */
function keyIn(sim: UnifiedMissionSimulation, pad: ManeuverPad): void {
  turnPlatform(sim, pad.gyroTorqueDeg);
  press(sim, maneuverPadKeys(pad));
}

/** The PAD's keys without the last `V37E40E`. */
function withoutP40(pad: ManeuverPad): ReturnType<typeof maneuverPadKeys> {
  const keys = maneuverPadKeys(pad);
  return keys.slice(0, keys.lastIndexOf("VERB"));
}

/** Fly on with automatic warp, as the page does, and return when each event was logged. */
function flyUntil(sim: UnifiedMissionSimulation, tSec: number): Map<string, number> {
  const seen = new Map<string, number>();
  let snap = sim.getSnapshot();
  while (snap.vehicle.missionTimeSec < tSec) {
    snap = sim.step(snap.timeScale > 16 ? snap.timeScale * 0.05 : 1);
    for (const e of snap.events) {
      if (!seen.has(e.title)) seen.set(e.title, snap.vehicle.missionTimeSec);
    }
  }
  return seen;
}

describe("a burn keyed for later than the PAD says", () => {
  it.each([60, 200, 1_500])(
    "flies MCC-5 %i s late",
    (lateSec) => {
      const sim = start("TRANSEARTH_COAST");
      const pad = waitForPad(sim, "MCC5");
      const tIgnSec = pad.tIgnSec + lateSec;
      keyIn(sim, { ...pad, deltaVMps: 3, tIgnSec });
      const seen = flyUntil(sim, tIgnSec + 60);
      expect(seen.get("MCC-5 IGNITION — AJ10-137 SPS")).toBeCloseTo(tIgnSec, -1);
      expect([...seen.keys()]).toContain("MCC-5 COMPLETE");
      expect([...seen.keys()]).not.toContain("CONTINUING WITHOUT MCC-5");
    },
    180_000
  );

  it("still flies MCC-5 if it is only keyed in once the coast has gone on without it", () => {
    const sim = start("TRANSEARTH_COAST");
    const pad = waitForPad(sim, "MCC5");
    const seen = flyUntil(sim, pad.tIgnSec + 60);
    expect([...seen.keys()]).toContain("CONTINUING WITHOUT MCC-5");
    const tIgnSec = sim.getSnapshot().vehicle.missionTimeSec + 900;
    keyIn(sim, { ...pad, deltaVMps: 3, tIgnSec });
    const later = flyUntil(sim, tIgnSec + 60);
    expect(later.get("MCC-5 IGNITION — AJ10-137 SPS")).toBeCloseTo(tIgnSec, -1);
  }, 180_000);

  it("goes on without MCC-5 once the CMC has refused the ignition", () => {
    const sim = start("TRANSEARTH_COAST");
    const pad = waitForPad(sim, "MCC5");
    const tooSoonSec = sim.getSnapshot().vehicle.missionTimeSec + 45; // No time to turn the ship
    keyIn(sim, { ...pad, gyroTorqueDeg: undefined, deltaVMps: 3, tIgnSec: tooSoonSec });
    const seen = flyUntil(sim, pad.tIgnSec + 60);
    expect([...seen.keys()]).toContain("CONTINUING WITHOUT MCC-5");
    expect([...seen.keys()]).not.toContain("MCC-5 IGNITION — AJ10-137 SPS");
  }, 180_000);

  it.each(["keyed by hand", "keyed again over the crew's entry"])(
    "flies TEI 200 s late, %s",
    (how) => {
      const sim = start("TEI_FULL");
      const pad = waitForPad(sim, "TEI");
      if (how !== "keyed by hand") {
        sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });
        flyUntil(sim, pad.tIgnSec - 150);
        takeOver(sim);
      }
      const tIgnSec = pad.tIgnSec + 200;
      keyIn(sim, { ...pad, gyroTorqueDeg: undefined, tIgnSec });
      const seen = flyUntil(sim, tIgnSec + 20);
      expect(seen.get("TEI IGNITION — AJ10-137 SPS")).toBeCloseTo(tIgnSec, -1);
      expect([...seen.keys()]).not.toContain("TEI NOT FLOWN");
    },
    180_000
  );

  it("lights at its time though the page holds 4096x after the coast went on without it", () => {
    const sim = start("TRANSEARTH_COAST");
    const pad = waitForPad(sim, "MCC5");
    flyUntil(sim, pad.tIgnSec + 60);
    sim.handleCommand({ type: "SET_TIME_SCALE", timeScale: 4096 });
    const tIgnSec = sim.getSnapshot().vehicle.missionTimeSec + 5_000;
    keyIn(sim, { ...pad, gyroTorqueDeg: undefined, deltaVMps: 3, tIgnSec });
    let snap = sim.getSnapshot();
    while (snap.vehicle.missionTimeSec < tIgnSec + 60) {
      sim.handleCommand({ type: "SET_TIME_SCALE", timeScale: 4096 });
      snap = sim.step(100);
    }
    expect(snap.events.map((e) => e.title)).toContain("MCC-5 COMPLETE");
  }, 180_000);

  it.each([
    ["the PAD's turn begun after the ignition time", 10, undefined],
    // Longer than a key press is remembered: only the turning platform shows somebody is at it
    ["a turn of 200 degrees", -320, [80, 60, 60] as Vec3],
  ])(
    "does not go on without MCC-5 around %s",
    (_, startSec, turnDeg) => {
      const sim = start("TRANSEARTH_COAST");
      const pad = waitForPad(sim, "MCC5");
      const seen = flyUntil(sim, pad.tIgnSec + startSec);
      turnPlatform(sim, turnDeg ?? pad.gyroTorqueDeg);
      const turnedSec = sim.getSnapshot().vehicle.missionTimeSec;
      expect(turnedSec).toBeGreaterThan(pad.tIgnSec + 40);
      const gap = flyUntil(sim, turnedSec + 60);
      const tIgnSec = turnedSec + 400;
      keyIn(sim, { ...pad, gyroTorqueDeg: undefined, deltaVMps: 3, tIgnSec });
      const titles = [...seen.keys(), ...gap.keys(), ...flyUntil(sim, tIgnSec + 60).keys()];
      expect(titles).toContain("MCC-5 COMPLETE");
      expect(titles).not.toContain("CONTINUING WITHOUT MCC-5");
    },
    180_000
  );
});

describe("a burn begun and then left", () => {
  const abandon: Readonly<Record<string, (sim: UnifiedMissionSimulation) => ManeuverPad>> = {
    "half the PAD keyed": (sim) => {
      takeOver(sim);
      const pad = waitForPad(sim, "MCC5");
      turnPlatform(sim, pad.gyroTorqueDeg);
      press(sim, maneuverPadKeys(pad).slice(0, 20));
      return pad;
    },
    "the whole PAD keyed and P40 never called": (sim) => {
      takeOver(sim);
      const pad = waitForPad(sim, "MCC5");
      turnPlatform(sim, pad.gyroTorqueDeg);
      press(sim, withoutP40(pad));
      return pad;
    },
    "the crew stopped while keying": (sim) => {
      const pad = waitForPad(sim, "MCC5");
      while (!insides(sim).keyedBurn) sim.step(1);
      sim.step(6);
      takeOver(sim);
      expect(insides(sim).cislunarComputer.readPendingBurn()).toEqual({
        tIgnSec: null,
        armed: false,
      });
      return pad;
    },
    "the crew stopped while turning the platform": (sim) => {
      const pad = waitForPad(sim, "MCC5");
      while (!insides(sim).cislunarComputer.isTorquingPlatform()) sim.step(0.2);
      takeOver(sim);
      expect(insides(sim).keyedBurn).toBeNull();
      return pad;
    },
  };

  it.each(Object.keys(abandon))(
    "goes on without MCC-5 and gets the entry PAD: %s",
    (how) => {
      const sim = new UnifiedMissionSimulation("TRANSEARTH_COAST");
      const pad = abandon[how](sim);
      const ids = new Set<string>();
      let snap = sim.getSnapshot();
      let wentOnSec = 0;
      const arrived = () => insides(sim).crewPads.entryPad() !== null;
      for (let i = 0; i < 6_000 && !arrived(); i++) {
        snap = sim.step(snap.timeScale > 16 ? snap.timeScale * 0.05 : 1);
        for (const e of snap.events) {
          if (e.title !== "CONTINUING WITHOUT MCC-5") continue;
          ids.add(e.id);
          wentOnSec ||= snap.vehicle.missionTimeSec;
        }
      }
      expect(ids.size).toBe(1);
      expect(wentOnSec).toBeLessThan(pad.tIgnSec + 600);
      expect(insides(sim).returnMode).toBe("TRANSEARTH_COAST");
      expect(arrived()).toBe(true);
      snap = sim.step(60);
      expect(snap.events.map((e) => e.title)).toContain("STATE VECTOR UPLINKED");
    },
    180_000
  );

  it.each([
    ["200 h ahead", 200 * 3600, 0],
    ["200 s late", 200, 200],
  ])(
    "does not wait past entry for a PAD left in P30: %s",
    (_, lateSec, waitsSec) => {
      const sim = start("TRANSEARTH_COAST");
      const pad = waitForPad(sim, "MCC5");
      turnPlatform(sim, pad.gyroTorqueDeg);
      press(sim, withoutP40({ ...pad, tIgnSec: pad.tIgnSec + lateSec }));
      expect(insides(sim).cislunarComputer.readPendingBurn()).toEqual({
        tIgnSec: expect.closeTo(pad.tIgnSec + lateSec, 1) as number,
        armed: false,
      });
      const seen = flyUntil(sim, pad.tIgnSec + 500);
      const missedSec = seen.get("CONTINUING WITHOUT MCC-5")! - pad.tIgnSec;
      expect(missedSec).toBeGreaterThan(waitsSec);
      expect(missedSec).toBeLessThan(400);
      // Either way the coast goes on, and the entry PAD comes up
      let snap = sim.getSnapshot();
      for (let i = 0; i < 3_000 && !insides(sim).crewPads.entryPad(); i++) {
        snap = sim.step(snap.timeScale > 16 ? snap.timeScale * 0.05 : 1);
      }
      expect(insides(sim).crewPads.entryPad()).not.toBeNull();
    },
    180_000
  );

  it("reports TEI not flown when somebody half keys it over the crew's entry", () => {
    const sim = new UnifiedMissionSimulation("TEI_FULL");
    const pad = waitForPad(sim, "TEI");
    flyUntil(sim, pad.tIgnSec - 150);
    takeOver(sim);
    press(sim, maneuverPadKeys(pad).slice(0, 20));
    const seen = flyUntil(sim, pad.tIgnSec + 600);
    expect(seen.has("TEI NOT FLOWN")).toBe(true);
    expect(insides(sim).returnMode).toBe("LM_JETTISON");
  }, 180_000);

  it("reports TEI not flown at its time when the PAD in P30 is for 200 h later", () => {
    const sim = start("TEI_FULL");
    const pad = waitForPad(sim, "TEI");
    const keys = maneuverPadKeys({ ...pad, tIgnSec: pad.tIgnSec + 200 * 3600 });
    press(sim, keys.slice(0, keys.lastIndexOf("VERB")));
    const seen = flyUntil(sim, pad.tIgnSec + 600);
    expect(seen.get("TEI NOT FLOWN")! - pad.tIgnSec).toBeLessThan(400);
  }, 180_000);

  it("does not key TEI in when the crew takes over after its time", () => {
    const sim = start("TEI_FULL");
    const pad = waitForPad(sim, "TEI");
    flyUntil(sim, pad.tIgnSec - 20);
    press(sim, ["VERB"]); // Still at the keys, so the burn is not given up yet
    flyUntil(sim, pad.tIgnSec + 100);
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });
    const seen = flyUntil(sim, pad.tIgnSec + 200);
    expect(seen.has("TEI NOT FLOWN")).toBe(true);
    expect(seen.has("KEYING IN TEI")).toBe(false);
    expect(sim.getSnapshot().events.filter((e) => e.title === "TEI NOT FLOWN")).toHaveLength(1);
  }, 180_000);
});
