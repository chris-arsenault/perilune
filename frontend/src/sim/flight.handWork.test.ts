import { describe, expect, it } from "vitest";
import type { DskyKey, EntryPad, ManeuverPad, Mat3, Vec3 } from "../contracts";
import {
  maneuverPadKeys,
  MONITOR_N93_KEYS,
  platformTorqueKeys,
  SELECT_P40_KEYS,
  type PadBook,
} from "../crew";
import { platformAxes, torquePlatform, vecDot } from "../physics";
import type { CislunarComputerHarness } from "./cislunarComputerHarness";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

const insides = (sim: UnifiedMissionSimulation) =>
  sim as unknown as {
    crewPads: PadBook;
    cislunarComputer: CislunarComputerHarness;
    returnEntryStep: string;
  };
const cmc = (sim: UnifiedMissionSimulation) => insides(sim).cislunarComputer;
const nowSec = (sim: UnifiedMissionSimulation) => sim.getSnapshot().vehicle.missionTimeSec;

const setMode = (sim: UnifiedMissionSimulation, mode: "AUTO" | "MANUAL") => {
  sim.handleCommand({ type: "SET_OPERATION_MODE", mode });
  if (mode === "MANUAL") sim.handleCommand({ type: "SET_CONTROL_MODE", mode: "PGNS_AUTO" });
};

function press(sim: UnifiedMissionSimulation, keys: readonly DskyKey[]): void {
  for (const key of keys) {
    sim.handleCommand({ type: "DSKY_KEY", key });
    sim.step(0.2);
  }
}

/** Step as the page does, on automatic warp, until `done`. Returns every event logged. */
function fly(sim: UnifiedMissionSimulation, done: () => boolean, maxSteps = 6_000): string[] {
  const titles = new Map<string, string>();
  let snap = sim.getSnapshot();
  for (let i = 0; i < maxSteps && !done(); i++) {
    snap = sim.step(snap.timeScale > 16 ? snap.timeScale * 0.05 : 1);
    for (const e of snap.events) titles.set(e.id, e.title);
  }
  expect(done()).toBe(true);
  return [...titles.values()];
}

const until = (sim: UnifiedMissionSimulation, tSec: number) => fly(sim, () => nowSec(sim) >= tSec);

function waitForPad(sim: UnifiedMissionSimulation): ManeuverPad {
  for (let i = 0; i < 900 && !insides(sim).crewPads.pad("MCC5"); i++) sim.step(1);
  return insides(sim).crewPads.pad("MCC5")!;
}

/** The PAD's keys without the last `V37E40E`. */
function withoutP40(pad: ManeuverPad): readonly DskyKey[] {
  const keys = maneuverPadKeys(pad);
  return keys.slice(0, keys.lastIndexOf("VERB"));
}

/** Angle between two platforms (deg). */
function apartDeg(a: Mat3, b: Mat3): number {
  const [p, q] = [platformAxes(a), platformAxes(b)];
  const trace = p.reduce((sum, axis, i) => sum + vecDot(axis, q[i]), 0);
  return (Math.acos(Math.min(1, (trace - 1) / 2)) * 180) / Math.PI;
}

/** Coast in MANUAL until the entry PAD and the state vector are up, after `leave` at MCC-5's PAD. */
function coastToEntryPad(leave: (sim: UnifiedMissionSimulation, pad: ManeuverPad) => void) {
  const sim = new UnifiedMissionSimulation("TRANSEARTH_COAST");
  setMode(sim, "MANUAL");
  leave(sim, waitForPad(sim));
  fly(sim, () => insides(sim).crewPads.entryPad() !== null);
  sim.step(60);
  const pad = insides(sim).crewPads.entryPad()!;
  const wanted = torquePlatform(cmc(sim).readPlatform(), pad.gyroTorqueDeg);
  return { sim, pad, offDeg: () => apartDeg(cmc(sim).readPlatform(), wanted) };
}

const P61_DUE_SEC = 420;
const separate = (sim: UnifiedMissionSimulation, pad: EntryPad) =>
  until(sim, pad.tSeparationSec + 5);

const STILL_OFF = "PLATFORM STILL NOT ALIGNED";
const NOT_ALIGNED = "PLATFORM NOT ALIGNED FOR ENTRY";
const SIGHTING = "STAR SIGHTING";
const P62 = "PROGRAM 62 — CM/SM SEPARATION PREP";
const TURNING = "TURNING THE PLATFORM FOR ENTRY";
const count = (titles: string[], title: string) => titles.filter((t) => t === title).length;

describe("turning the platform for entry", () => {
  it("is not spoilt by an MCC-5 PAD left half keyed, and is sighted before and after", () => {
    const { sim, pad, offDeg } = coastToEntryPad((s, mcc5) =>
      press(s, maneuverPadKeys(mcc5).slice(0, 27))
    );
    expect(offDeg()).toBeGreaterThan(30);
    setMode(sim, "AUTO");
    const titles = separate(sim, pad);
    expect(offDeg()).toBeLessThan(0.02);
    expect(titles.filter((t) => t === SIGHTING || t === TURNING)).toEqual([
      SIGHTING,
      TURNING,
      SIGHTING,
    ]);
    expect(titles).not.toContain(STILL_OFF);
    expect(titles).not.toContain(NOT_ALIGNED);
  }, 180_000);

  it("is finished by the crew if somebody took the keyboard from them in the middle", () => {
    const { sim, pad, offDeg } = coastToEntryPad(() => undefined);
    setMode(sim, "AUTO");
    fly(sim, () => cmc(sim).readDsky().verb === "25");
    sim.step(1);
    setMode(sim, "MANUAL");
    sim.step(5);
    setMode(sim, "AUTO");
    // They sight again at once, not when the turn they did not get to key would have been over
    until(sim, pad.tSeparationSec - P61_DUE_SEC);
    expect(offDeg()).toBeLessThan(0.02);
  }, 180_000);

  it("is not done again when somebody has done it by hand, whatever N93 shows", () => {
    const { sim, pad, offDeg } = coastToEntryPad(() => undefined);
    press(sim, platformTorqueKeys(pad.gyroTorqueDeg));
    while (cmc(sim).isTorquingPlatform()) sim.step(1);
    press(sim, ["VERB", "4", "2", "ENTR"]); // Nothing is loaded: N93 goes to zero
    expect(offDeg()).toBeLessThan(0.02);
    setMode(sim, "AUTO");
    const titles = separate(sim, pad);
    expect(offDeg()).toBeLessThan(0.02);
    expect(titles).not.toContain(TURNING);
  }, 180_000);

  /** Lose the ENTR of the next `times` V42s on their way to the CMC. */
  function loseV42(sim: UnifiedMissionSimulation, times: number): void {
    const { cpu } = cmc(sim);
    const pressKey = cpu.pressDskyKey.bind(cpu);
    let left = times;
    cpu.pressDskyKey = (key) => {
      if (key === "ENTR" && left > 0 && cmc(sim).readDsky().verb === "42") left--;
      else pressKey(key);
    };
  }

  it("is seen not to have happened, logged, and keyed again", () => {
    const { sim, pad, offDeg } = coastToEntryPad(() => undefined);
    setMode(sim, "AUTO");
    loseV42(sim, 1);
    const titles = separate(sim, pad);
    expect(count(titles, STILL_OFF)).toBe(1);
    expect(titles).not.toContain(NOT_ALIGNED);
    expect(offDeg()).toBeLessThan(0.02);
  }, 180_000);

  it("is given up, with an alarm in the log, when there is no more time", () => {
    const { sim, pad, offDeg } = coastToEntryPad(() => undefined);
    setMode(sim, "AUTO");
    loseV42(sim, Infinity);
    const titles = separate(sim, pad);
    expect(count(titles, NOT_ALIGNED)).toBe(1);
    expect(count(titles, STILL_OFF)).toBe(1);
    expect(count(titles, SIGHTING)).toBe(2);
    expect(titles).toContain(P62);
    expect(offDeg()).toBeGreaterThan(30);
  }, 180_000);

  it("is still made if the crew only gets the ship back after P61 was due", () => {
    const { sim, pad, offDeg } = coastToEntryPad(() => undefined);
    until(sim, pad.tSeparationSec - P61_DUE_SEC + 60);
    setMode(sim, "AUTO");
    separate(sim, pad);
    expect(offDeg()).toBeLessThan(0.02);
  }, 180_000);

  it.each([
    [250, [0, 0, 0]],
    [200, [0, 0, 0]],
    [140, [0, 0, 0]],
    [900, [0, 0, 60]],
  ] as [number, Vec3][])(
    "is sighted before P62 turns the ship, and separation is on time: %i s to go, turned %j by hand",
    (leadSec, byHand) => {
      const { sim, pad, offDeg } = coastToEntryPad(() => undefined);
      press(sim, platformTorqueKeys(byHand));
      until(sim, pad.tSeparationSec - leadSec);
      expect(offDeg()).toBeGreaterThan(30);
      setMode(sim, "AUTO");
      const titles = separate(sim, pad);
      expect(offDeg()).toBeLessThan(0.02);
      expect(titles.indexOf(SIGHTING)).toBeLessThan(titles.indexOf(P62));
      expect(titles).not.toContain(NOT_ALIGNED);
      expect(sim.getSnapshot().reentry?.smJettisoned).toBe(true);
    },
    180_000
  );

  it("is sighted again if somebody had the ship after the crew had found it aligned", () => {
    const { sim, pad, offDeg } = coastToEntryPad(() => undefined);
    press(sim, platformTorqueKeys(pad.gyroTorqueDeg));
    while (cmc(sim).isTorquingPlatform()) sim.step(1);
    setMode(sim, "AUTO");
    until(sim, pad.tSeparationSec - P61_DUE_SEC + 20);
    setMode(sim, "MANUAL");
    press(sim, platformTorqueKeys([0, 0, 10]));
    while (cmc(sim).isTorquingPlatform()) sim.step(1);
    expect(offDeg()).toBeGreaterThan(9);
    setMode(sim, "AUTO");
    separate(sim, pad);
    expect(offDeg()).toBeLessThan(0.02);
  }, 180_000);
});

describe("somebody at the page with the keyboard", () => {
  it("has every key taken though the page holds 4096x", () => {
    const sim = new UnifiedMissionSimulation("TRANSEARTH_COAST");
    setMode(sim, "MANUAL");
    const pad = waitForPad(sim);
    until(sim, pad.tIgnSec + 400);
    const fast = (steps: number) => {
      for (let i = 0; i < steps; i++) {
        sim.handleCommand({ type: "SET_TIME_SCALE", timeScale: 4096 });
        sim.step(100);
      }
    };
    fast(4);
    for (const key of MONITOR_N93_KEYS) {
      sim.handleCommand({ type: "DSKY_KEY", key });
      fast(1);
    }
    const { verb, noun } = cmc(sim).readDsky();
    expect([verb, noun]).toEqual(["16", "93"]);
  }, 180_000);

  it("gets the answer to a key at once though the coast was on automatic warp", () => {
    const { sim } = coastToEntryPad((s, pad) => {
      until(s, pad.tIgnSec + 400);
      press(s, platformTorqueKeys([8, 0, -15]));
      fly(s, () => !cmc(s).isTorquingPlatform());
    });
    let snap = sim.getSnapshot();
    expect(snap.timeScale).toBeGreaterThan(64);
    const frames = (n: number) => {
      for (let i = 0; i < n; i++) snap = sim.step(Math.max(0.05, snap.timeScale * 0.05));
    };
    for (const key of MONITOR_N93_KEYS) {
      sim.handleCommand({ type: "DSKY_KEY", key });
      frames(3);
    }
    const { noun, r1, r3 } = cmc(sim).readDsky();
    expect([noun, r1.sign, r3.sign]).toEqual(["93", "+", "-"]);
    expect(Math.abs(Number(r1.digits) - 800)).toBeLessThanOrEqual(2);
    expect(Math.abs(Number(r3.digits) - 1500)).toBeLessThanOrEqual(2);
  }, 180_000);

  it("is not rushed by automatic warp while keying, though ignition is hours away", () => {
    const sim = new UnifiedMissionSimulation("TRANSEARTH_COAST");
    setMode(sim, "MANUAL");
    const pad = waitForPad(sim);
    press(sim, withoutP40({ ...pad, deltaVMps: 3, tIgnSec: pad.tIgnSec + 20_000 }));
    expect(sim.step(1).timeScale).toBeLessThanOrEqual(16);
    until(sim, nowSec(sim) + 400);
    expect(sim.step(1).timeScale).toBeGreaterThan(64);
  }, 180_000);

  it("may key a whole PAD early and call P40 only shortly before ignition", () => {
    const sim = new UnifiedMissionSimulation("TRANSEARTH_COAST");
    setMode(sim, "MANUAL");
    const pad = waitForPad(sim);
    const tIgnSec = pad.tIgnSec + 2_000;
    press(sim, withoutP40({ ...pad, tIgnSec }));
    const titles = until(sim, tIgnSec - 290);
    expect(nowSec(sim)).toBeLessThan(tIgnSec - 200);
    press(sim, SELECT_P40_KEYS);
    titles.push(...until(sim, tIgnSec + 60));
    expect(titles).toContain("MCC-5 COMPLETE");
    expect(titles).not.toContain("CONTINUING WITHOUT MCC-5");
  }, 180_000);

  it("does not keep the crew waiting for a PAD left in P30 once they have the ship", () => {
    const sim = new UnifiedMissionSimulation("TRANSEARTH_COAST");
    setMode(sim, "MANUAL");
    const pad = waitForPad(sim);
    until(sim, pad.tIgnSec + 60);
    press(sim, withoutP40({ ...pad, tIgnSec: pad.tIgnSec + 1_500 }));
    setMode(sim, "AUTO");
    sim.step(1);
    expect(sim.step(1).timeScale).toBeGreaterThan(64);
    // The crew is not at P40 when that time comes: nothing lights, and the coast goes on
    until(sim, pad.tIgnSec + 1_600);
    expect(sim.step(1).timeScale).toBeGreaterThan(64);
  }, 180_000);
});
