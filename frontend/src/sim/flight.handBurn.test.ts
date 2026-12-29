import { describe, expect, it, vi } from "vitest";
import type { ManeuverPad, SimScenarioPreset } from "../contracts";
import { maneuverPadKeys, START_PTC_KEYS } from "../crew";
import type { PadBook } from "../crew";
import { computeCislunarCmcGimbalAngles } from "../physics";
import type { CislunarPhysicsEngine } from "../physics";
import type { CislunarComputerHarness } from "./cislunarComputerHarness";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

const DEG = 180 / Math.PI;

const insides = (sim: UnifiedMissionSimulation) =>
  sim as unknown as {
    crewPads: PadBook;
    cislunarComputer: CislunarComputerHarness;
    cislunarPhysics: CislunarPhysicsEngine;
    cislunarMode: string;
    coastBurns: string[];
  };

const nowSec = (sim: UnifiedMissionSimulation) => sim.getSnapshot().vehicle.missionTimeSec;

/** Take the ship over at the page, and leave the jets with the CMC. */
function takeOver(sim: UnifiedMissionSimulation): void {
  sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
  sim.handleCommand({ type: "SET_CONTROL_MODE", mode: "PGNS_AUTO" });
}

/** Step as the page does while it goes on, at `heldWarp` or automatic warp. */
function flyWhile(
  sim: UnifiedMissionSimulation,
  goOn: (tSec: number) => boolean,
  heldWarp?: number
): Set<string> {
  const titles = new Set<string>();
  let snap = sim.getSnapshot();
  while (goOn(snap.vehicle.missionTimeSec)) {
    if (heldWarp) sim.handleCommand({ type: "SET_TIME_SCALE", timeScale: heldWarp });
    snap = sim.step(heldWarp ? heldWarp / 60 : snap.timeScale > 16 ? snap.timeScale * 0.05 : 1);
    for (const e of snap.events) titles.add(e.title);
  }
  return titles;
}

/** Key a burn in by hand, some degrees of pitch away from where the ship now points. */
function keyBurn(
  sim: UnifiedMissionSimulation,
  tIgnSec: number,
  deltaVMps: number,
  pitchDeg = 0
): void {
  const { attitude } = sim.getSnapshot().vehicle;
  const platform = insides(sim).cislunarComputer.readPlatform();
  const [inner, middle, outer] = computeCislunarCmcGimbalAngles(
    attitude,
    platform
  ).gimbalAnglesRad.map((a) => (a * DEG + 360) % 360);
  const pad: ManeuverPad = {
    kind: "MANEUVER_PAD",
    burn: "MCC2",
    tIgnSec,
    deltaVMps,
    gimbalDeg: [outer, middle, (inner + pitchDeg) % 360],
    directionEci: [0, 0, 1],
    burnSec: 0,
    onTarget: true,
  };
  sim.handleCommand({ type: "SET_TIME_SCALE", timeScale: 1 });
  for (const key of maneuverPadKeys(pad)) {
    sim.handleCommand({ type: "DSKY_KEY", key });
    sim.step(0.25);
  }
  expect(insides(sim).cislunarComputer.readPendingBurn()?.armed).toBe(true);
}

/** Coast in this preset until the CMC has settled into it, then take over. */
function byHand(preset: SimScenarioPreset, inMode?: string): UnifiedMissionSimulation {
  const sim = new UnifiedMissionSimulation(preset);
  if (inMode) flyWhile(sim, () => insides(sim).cislunarMode !== inMode);
  else sim.step(20);
  takeOver(sim);
  return sim;
}

describe("a long burn keyed by hand", () => {
  it.each<[string, SimScenarioPreset, string | undefined, number | undefined]>([
    ["waiting for LOI-2, at 4096x", "LOI_BURN", "LOI2_COAST", 4_096],
    ["waiting for LOI-2, at automatic warp", "LOI_BURN", "LOI2_COAST", undefined],
    ["in the parking orbit, at 4096x", "LOI_BURN", "CIRCULAR_ORBIT", 4_096],
    ["on the way out, at 4096x", "TRANSLUNAR_COAST", undefined, 4_096],
    ["on the way home, at 4096x", "TRANSEARTH_COAST", undefined, 4_096],
    ["on the way home, at automatic warp", "TRANSEARTH_COAST", undefined, undefined],
  ])(
    "gives all its velocity %s",
    (_, preset, mode, heldWarp) => {
      const sim = byHand(preset, mode);
      const tIgnSec = Math.round(nowSec(sim)) + 420;
      keyBurn(sim, tIgnSec, 100);
      if (!heldWarp) sim.handleCommand({ type: "SET_AUTO_TIME_SCALE", enabled: true });
      const lit = () => sim.getSnapshot().cislunar!.engineIgnited;
      const warps: number[] = [];
      const titles = flyWhile(
        sim,
        (t) => {
          if (lit()) warps.push(sim.getSnapshot().timeScale);
          return t < tIgnSec + 120;
        },
        heldWarp
      );
      const flownMps = insides(sim).cislunarComputer.readAccumulatedDeltaVMps();
      expect(Math.abs(flownMps - 100)).toBeLessThan(0.5);
      if (!heldWarp) expect(Math.max(...warps)).toBe(1);
      expect(titles).toContain("UNSCHEDULED BURN IGNITION — AJ10-137 SPS");
      expect(titles).toContain("UNSCHEDULED BURN CUTOFF");
    },
    180_000
  );
});

describe("a trim that is on nobody's timetable", () => {
  it("is not taken for LOI-1, which the crew still flies once back in AUTO", () => {
    const sim = new UnifiedMissionSimulation("TRANSLUNAR_COAST");
    const { crewPads } = insides(sim);
    flyWhile(sim, () => !crewPads.pad("LOI1"));
    const pad = crewPads.pad("LOI1")!;
    flyWhile(sim, (t) => t < pad.tIgnSec - 3_300);
    takeOver(sim);
    const tIgnSec = Math.round(pad.tIgnSec) - 46 * 60;
    keyBurn(sim, tIgnSec, 3);
    sim.handleCommand({ type: "SET_AUTO_TIME_SCALE", enabled: true });
    const trim = flyWhile(sim, (t) => t < tIgnSec + 60);
    expect(trim).toContain("UNSCHEDULED BURN CUTOFF");
    expect(trim).not.toContain("LOI-1 IGNITION — AJ10-137 SPS");
    expect(insides(sim).coastBurns).toEqual(["LOI1"]);

    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });
    const seen = flyWhile(sim, (t) => t < pad.tIgnSec + pad.burnSec + 60);
    expect(seen).toContain("LOI-1 CUTOFF");
    expect(seen).toContain("LUNAR ORBIT ACHIEVED");
  }, 180_000);

  it("is not taken for TEI either, which stays on the list", () => {
    const sim = new UnifiedMissionSimulation("TEI_FULL");
    flyWhile(sim, () => !insides(sim).crewPads.pad("TEI"));
    const pad = insides(sim).crewPads.pad("TEI")!;
    takeOver(sim);
    const tIgnSec = Math.ceil(nowSec(sim)) + 100;
    expect(pad.tIgnSec - tIgnSec).toBeGreaterThan(60);
    keyBurn(sim, tIgnSec, 3);
    const seen = flyWhile(sim, (t) => t < tIgnSec + 10);
    expect(seen).toContain("UNSCHEDULED BURN CUTOFF");
    expect(seen).not.toContain("TEI IGNITION — AJ10-137 SPS");
    expect(insides(sim).coastBurns).toEqual(["TEI"]);
    expect(sim.getSnapshot().phase).toBe("LM_JETTISON");
  }, 60_000);
});

describe("a trim of 4 m/s before an MCC-5 of 7.4 m/s", () => {
  it("leaves MCC-5 on the list", () => {
    const sim = byHand("TRANSEARTH_COAST");
    const { crewPads } = insides(sim);
    flyWhile(sim, () => !crewPads.pad("MCC5"));
    const pad = { ...crewPads.pad("MCC5")!, deltaVMps: 7.4 };
    crewPads.copy(pad);
    const tIgnSec = Math.round(nowSec(sim)) + 90;
    expect(pad.tIgnSec - tIgnSec).toBeGreaterThan(60);
    keyBurn(sim, tIgnSec, 4);
    const seen = flyWhile(sim, (t) => t < tIgnSec + 10);
    expect(seen).toContain("UNSCHEDULED BURN CUTOFF");
    expect(seen).not.toContain("MCC-5 COMPLETE");
    expect(insides(sim).coastBurns).toEqual(["MCC5"]);
  }, 60_000);
});

describe("a burn keyed over the one the crew had keyed", () => {
  /** LOI-1 keyed by the crew, and then a burn by hand, lit this long before or after its time. */
  const keyOverLoi1 = (afterSec: number, deltaVMps: number) => {
    const sim = new UnifiedMissionSimulation("LOI_BURN");
    const pad = insides(sim).crewPads.pad("LOI1")!;
    flyWhile(sim, (t) => t < pad.tIgnSec - 240);
    takeOver(sim);
    keyBurn(sim, Math.round(pad.tIgnSec) + afterSec, deltaVMps);
    sim.handleCommand({ type: "SET_AUTO_TIME_SCALE", enabled: true });
    return { sim, pad };
  };
  const detailOf = (sim: UnifiedMissionSimulation, title: string) =>
    sim.getSnapshot().events.find((e) => e.title === title)?.detail;
  const toAuto = (sim: UnifiedMissionSimulation) =>
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });

  it.each([
    ["before it lights", true],
    ["after its cutoff", false],
  ])(
    "leaves the crew to key LOI-1 again, given the ship back %s",
    (_, early) => {
      const { sim, pad } = keyOverLoi1(-150, 3);
      if (early) toAuto(sim);
      flyWhile(sim, (t) => t < pad.tIgnSec - 140);
      expect(detailOf(sim, "UNSCHEDULED BURN CUTOFF")).toContain(
        early ? "The crew keys that in again." : "That has to be keyed in again."
      );
      if (!early) toAuto(sim);
      const seen = flyWhile(sim, (t) => t < pad.tIgnSec + pad.burnSec + 60);
      expect(seen).toContain("LOI-1 IGNITION — AJ10-137 SPS");
      expect(seen).toContain("LUNAR ORBIT ACHIEVED");
      expect(seen).not.toContain("LOI-1 NOT FLOWN");
    },
    120_000
  );

  it("is not needed for that: LOI-1 half keyed by the crew is keyed from the start", () => {
    const sim = new UnifiedMissionSimulation("LOI_BURN");
    const pad = insides(sim).crewPads.pad("LOI1")!;
    sim.step(5);
    takeOver(sim);
    sim.step(20);
    expect(insides(sim).cislunarComputer.readPendingBurn()?.armed).not.toBe(true);
    toAuto(sim);
    const seen = flyWhile(sim, (t) => t < pad.tIgnSec + 5);
    expect(seen).toContain("LOI-1 IGNITION — AJ10-137 SPS");
  }, 60_000);

  it("is keyed again after an alarm that a burn by hand has left lit", () => {
    const sim = new UnifiedMissionSimulation("LOI_BURN");
    const pad = insides(sim).crewPads.pad("LOI1")!;
    flyWhile(sim, (t) => t < pad.tIgnSec - 240);
    // With the jets on the stick nothing turns the ship, so P40 refuses the burn
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    keyBurn(sim, Math.round(pad.tIgnSec) - 180, 3, 60);
    const isLampLit = () => insides(sim).cislunarComputer.isProgLampLit();
    flyWhile(sim, (t) => t < pad.tIgnSec - 130 && !isLampLit(), 1);
    expect(isLampLit()).toBe(true);
    toAuto(sim);
    const seen = flyWhile(sim, (t) => t < pad.tIgnSec + 5);
    expect(seen).toContain("LOI-1 IGNITION — AJ10-137 SPS");
  }, 60_000);

  it("is reported at once when the CMC holds a later burn", () => {
    const { sim, pad } = keyOverLoi1(400, 3);
    toAuto(sim);
    expect(nowSec(sim)).toBeLessThan(pad.tIgnSec);
    expect(detailOf(sim, "LOI-1 IS NOT IN THE CMC")).toContain("400 s after LOI-1");
  }, 60_000);

  it("says so when it is too late for that", () => {
    const { sim, pad } = keyOverLoi1(-36, 30);
    toAuto(sim);
    const seen = flyWhile(sim, (t) => t < pad.tIgnSec);
    expect(seen).toContain("UNSCHEDULED BURN CUTOFF");
    expect(detailOf(sim, "UNSCHEDULED BURN CUTOFF")).toContain("too late to key that in again");
    expect(flyWhile(sim, (t) => t < pad.tIgnSec + 40)).toContain("LOI-1 NOT FLOWN");
  }, 60_000);

  it("is not logged as LOI-1 not flown while its engine runs, 120 s late", () => {
    const { sim, pad } = keyOverLoi1(120, 100);
    const lit = () => sim.getSnapshot().cislunar!.engineIgnited;
    flyWhile(sim, (t) => !lit() && t < pad.tIgnSec + 130);
    expect(lit()).toBe(true);
    for (let i = 0; i < 200 && lit(); i++) {
      expect(detailOf(sim, "LOI-1 NOT FLOWN")).toBeUndefined();
      sim.step(0.5);
    }
    expect(detailOf(sim, "UNSCHEDULED BURN CUTOFF")).toBeDefined();
    expect(flyWhile(sim, (t) => t < pad.tIgnSec + 200)).toContain("LOI-1 NOT FLOWN");
  }, 60_000);
});

describe("a burn keyed hours ahead", () => {
  it.each<[string, SimScenarioPreset]>([
    ["out", "TRANSLUNAR_COAST"],
    ["home", "TRANSEARTH_COAST"],
  ])(
    "lets the way %s go by in long steps once the ship has turned, and lights on time",
    (_, preset) => {
      const sim = byHand(preset);
      const tIgnSec = Math.round(nowSec(sim)) + 3 * 3_600;
      const ticks = vi.spyOn(insides(sim).cislunarPhysics, "step");
      keyBurn(sim, tIgnSec, 3, 40);
      const { cislunarComputer } = insides(sim);
      let turnedSec = 0;
      flyWhile(
        sim,
        (t) => {
          if (!turnedSec && cislunarComputer.isAtBurnAttitude()) turnedSec = t;
          return t < tIgnSec - 300;
        },
        4_096
      );
      expect(turnedSec).toBeGreaterThan(0);
      expect(cislunarComputer.isAtBurnAttitude()).toBe(true);
      // The keying, the turn and one page step, out of 10,500 s
      expect(ticks.mock.calls.length * 0.025).toBeLessThan(700);
      const lit = () => sim.getSnapshot().cislunar!.engineIgnited;
      flyWhile(sim, (t) => !lit() && t < tIgnSec + 40, 1);
      expect(Math.abs(nowSec(sim) - tIgnSec)).toBeLessThan(0.5);
    },
    120_000
  );
});

describe("a ship the CMC cannot steady", () => {
  /** Out of its PTC roll, which the CMC still has on: too slow, and turning across it. */
  const upset = (mode: "PGNS_AUTO" | "MANUAL_DIRECT", rcsEmpty: boolean) => {
    const sim = byHand("TRANSLUNAR_COAST");
    for (const key of START_PTC_KEYS) {
      sim.handleCommand({ type: "DSKY_KEY", key });
      sim.step(0.3);
    }
    sim.step(30);
    sim.handleCommand({ type: "SET_CONTROL_MODE", mode: "MANUAL_DIRECT" });
    sim.handleCommand({ type: "SET_MANUAL_INPUT", input: { pitchRateCmd: 1 } });
    sim.step(20);
    sim.handleCommand({ type: "SET_MANUAL_INPUT", input: { pitchRateCmd: 0 } });
    sim.handleCommand({ type: "SET_CONTROL_MODE", mode });
    if (rcsEmpty) {
      const physics = insides(sim).cislunarPhysics as unknown as { smRcsPropKg: number };
      physics.smRcsPropKg = 0;
    }
    return sim;
  };

  it.each([
    ["in CMC FREE", "MANUAL_DIRECT", false],
    ["with no RCS propellant", "PGNS_AUTO", true],
  ] as const)("does not hold the warp down %s, and keeps its turn", (_, mode, rcsEmpty) => {
    const sim = upset(mode, rcsEmpty);
    sim.step(1);
    const before = sim.getSnapshot().vehicle.angularVelocityBodyRadPerSec;
    expect(Math.abs(before[1]) * DEG).toBeGreaterThan(0.4);
    const t0 = nowSec(sim);
    sim.handleCommand({ type: "SET_AUTO_TIME_SCALE", enabled: true });
    flyWhile(sim, (t) => t < t0 + 1_500);
    expect(sim.getSnapshot().timeScale).toBeGreaterThan(16);
    const after = sim.getSnapshot().vehicle.angularVelocityBodyRadPerSec;
    expect(Math.abs(after[1]) * DEG).toBeGreaterThan(0.4);
  });

  it.each([
    ["in CMC FREE", false],
    ["with no RCS propellant", true],
  ])("takes long steps %s though PTC is on and the ship hardly rolls", (_, rcsEmpty) => {
    const sim = byHand("TRANSLUNAR_COAST");
    sim.handleCommand({ type: "SET_CONTROL_MODE", mode: "MANUAL_DIRECT" });
    const rollDegPerSec = () => sim.getSnapshot().vehicle.angularVelocityBodyRadPerSec[2] * DEG;
    sim.handleCommand({ type: "SET_AUTO_TIME_SCALE", enabled: false });
    sim.handleCommand({ type: "SET_TIME_SCALE", timeScale: 1 });
    sim.handleCommand({ type: "SET_MANUAL_INPUT", input: { rollRateCmd: -1 } });
    for (let i = 0; i < 400 && rollDegPerSec() > 0.1; i++) sim.step(0.1);
    sim.handleCommand({ type: "SET_MANUAL_INPUT", input: { rollRateCmd: 0 } });
    if (rcsEmpty) {
      const physics = insides(sim).cislunarPhysics as unknown as { smRcsPropKg: number };
      physics.smRcsPropKg = 0;
      sim.handleCommand({ type: "SET_CONTROL_MODE", mode: "PGNS_AUTO" });
    }
    for (const key of START_PTC_KEYS) {
      sim.handleCommand({ type: "DSKY_KEY", key });
      sim.step(0.3);
    }
    expect(insides(sim).cislunarComputer.isRollingForPtc()).toBe(true);
    expect(rollDegPerSec()).toBeLessThan(0.2);
    const ticks = vi.spyOn(insides(sim).cislunarPhysics, "step");
    const t0 = nowSec(sim);
    flyWhile(sim, (t) => t < t0 + 1_000, 4_096);
    expect(ticks.mock.calls.length).toBeLessThan(1_000);
  });
});
