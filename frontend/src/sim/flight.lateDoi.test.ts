import { describe, expect, it } from "vitest";
import { MOON_RADIUS, PDI_MAX_ALTITUDE_M, type DskyKey, type ManeuverPad } from "../contracts";
import { maneuverPadKeys, type PadBook } from "../crew";
import { FSW_ERASABLE } from "../fsw";
import type { LuminaryLgcHarness } from "./computerHarness";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

const insides = (sim: UnifiedMissionSimulation) =>
  sim as unknown as {
    crewPads: PadBook;
    cislunarMode: string;
    descentComputer: LuminaryLgcHarness;
    pdiEstimatedTimeSec: number | null;
  };

const IGNITION = "DOI IGNITION — LM-5 EAGLE DPS";
const CUTOFF = "DOI CUTOFF — DESCENT TRANSFER ORBIT";
const NOT_FLOWN = "DOI NOT FLOWN";

/** Eagle just undocked, with somebody at the page and the jets left with the LGC. */
function takeOver() {
  const sim = new UnifiedMissionSimulation("LUNAR_ORBIT_DOI");
  sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
  sim.handleCommand({ type: "SET_CONTROL_MODE", mode: "PGNS_AUTO" });
  return { sim, pad: insides(sim).crewPads.pad("DOI")! };
}

/** Fly on with automatic warp, as the page does. Collects each event with its time and text. */
function flyWhile(sim: UnifiedMissionSimulation, goOn: (tSec: number) => boolean) {
  const seen = new Map<string, { title: string; detail: string; tSec: number }>();
  let snap = sim.getSnapshot();
  let fastest = 0;
  while (goOn(snap.vehicle.missionTimeSec)) {
    snap = sim.step(snap.timeScale > 16 ? snap.timeScale * 0.05 : 0.5);
    fastest = Math.max(fastest, snap.timeScale);
    for (const { id, title, detail } of snap.events) {
      if (!seen.has(id)) seen.set(id, { title, detail, tSec: snap.vehicle.missionTimeSec });
    }
  }
  const all = (title: string) => [...seen.values()].filter((e) => e.title === title);
  return { all, fastest, snap };
}

/** Press keys at a person's pace on the wall clock, and return the warp at each key. */
function press(sim: UnifiedMissionSimulation, keys: readonly DskyKey[]): number[] {
  return keys.map((key) => {
    const { timeScale } = sim.handleCommand({ type: "DSKY_KEY", key });
    sim.step(0.25 * timeScale);
    return timeScale;
  });
}

const laterKeys = (pad: ManeuverPad, lateSec: number) =>
  maneuverPadKeys({ ...pad, tIgnSec: pad.tIgnSec + lateSec });

describe("DOI keyed for another time than the PAD says", () => {
  it.each([
    ["45 s late, before its perilune", 45, 200],
    ["190 s early, climbing from its perilune", -190, 480],
  ])(
    "flies %s, and descent lands from just under the highest start",
    (_, offSec, keyedSec) => {
      const { sim, pad } = takeOver();
      flyWhile(sim, (t) => t < pad.tIgnSec - keyedSec);
      press(sim, laterKeys(pad, offSec));
      const burn = flyWhile(sim, (t) => t < pad.tIgnSec + 200);
      expect(burn.all(NOT_FLOWN)).toEqual([]);
      expect(burn.all(IGNITION)[0].tSec).toBeCloseTo(pad.tIgnSec + offSec, -1);
      expect(burn.all(CUTOFF)).toHaveLength(1);
      // Perilune is where this burn put it, not where the PAD had it
      const laterSec = insides(sim).pdiEstimatedTimeSec! - pad.perilune!.tSec;
      expect(laterSec / offSec).toBeGreaterThan(0.3);
      expect(laterSec / offSec).toBeLessThan(1.5);

      sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });
      let highestWord = 0;
      const { snap } = flyWhile(sim, (t) => {
        const { mission, vehicle } = sim.getSnapshot();
        if (mission!.activeLeg === "DESCENT") {
          const word = insides(sim).descentComputer.cpu.memory.erasable[FSW_ERASABLE.NAV_ALT];
          highestWord = Math.max(highestWord, word);
        }
        const down = /LANDED|CRASHED/.test(vehicle.touchdownStatus);
        return !down && t < pad.tIgnSec + 6_000;
      });
      const startM = insides(sim).crewPads.descent!.altitudeM;
      expect(startM).toBeLessThan(PDI_MAX_ALTITUDE_M);
      expect(startM).toBeGreaterThan(PDI_MAX_ALTITUDE_M - 150);
      expect(highestWord).toBeGreaterThan(15_000);
      expect(highestWord).toBeLessThan(16_384 - 400); // It overflows at 16,384
      expect(snap.vehicle.touchdownStatus).toBe("LANDED_NOMINAL");
    },
    180_000
  );

  it("lands though it climbs past the most that the LGC's altitude word can hold", () => {
    const { sim, pad } = takeOver();
    // Perilune is well behind the ignition point, so Eagle is climbing at 10 m/s there
    press(sim, maneuverPadKeys({ ...pad, tIgnSec: pad.tIgnSec - 542, deltaVMps: 23.7 }));
    flyWhile(sim, (t) => t < pad.tIgnSec - 400);
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });
    let highestM = 0;
    const wordsUpHigh: number[] = [];
    const { snap } = flyWhile(sim, (t) => {
      const { mission, vehicle } = sim.getSnapshot();
      if (mission!.activeLeg === "DESCENT") {
        const [east, north, up] = vehicle.positionEnuM;
        const heightM = Math.hypot(east, north, up + MOON_RADIUS) - MOON_RADIUS;
        highestM = Math.max(highestM, heightM);
        const word = insides(sim).descentComputer.cpu.memory.erasable[FSW_ERASABLE.NAV_ALT];
        if (heightM > 16_000) wordsUpHigh.push(word);
      }
      const down = /LANDED|CRASHED/.test(vehicle.touchdownStatus);
      return !down && t < pad.tIgnSec + 6_000;
    });
    expect(highestM).toBeGreaterThan(16_384 + 100);
    expect(Math.max(...wordsUpHigh)).toBe(16_383);
    expect(Math.min(...wordsUpHigh)).toBeGreaterThan(15_000); // It used to start again from 0
    expect(snap.vehicle.touchdownStatus).toBe("LANDED_NOMINAL");
  }, 180_000);

  it("flies 200 s late, and is told that descent would start too high", () => {
    const { sim, pad } = takeOver();
    flyWhile(sim, (t) => t < pad.tIgnSec - 200);
    press(sim, laterKeys(pad, 200));
    const { all } = flyWhile(sim, (t) => t < pad.tIgnSec + 5_000);
    expect(all(NOT_FLOWN)).toEqual([]);
    expect(all(IGNITION)[0].tSec).toBeCloseTo(pad.tIgnSec + 200, -1);
    expect(all(CUTOFF)).toHaveLength(1);
    expect(all("NO POWERED DESCENT").map((e) => e.detail)).toEqual([
      expect.stringMatching(/17\.\d km up where descent has to start, too high/),
    ]);
    expect(insides(sim).cislunarMode).toBe("LM_ORBIT");
  }, 180_000);

  it("is followed when it is keyed before the crew's own entry", () => {
    const { sim, pad } = takeOver();
    press(sim, laterKeys(pad, -350));
    const { all } = flyWhile(sim, (t) => t < pad.tIgnSec + 60);
    expect(all(IGNITION)).toHaveLength(1);
    expect(all(CUTOFF)).toHaveLength(1);
    expect(all(NOT_FLOWN)).toEqual([]);
  }, 120_000);

  it("is followed when keyed after it was given up, with warp slowed for keys and ignition", () => {
    const { sim, pad } = takeOver();
    const missed = flyWhile(sim, (t) => t < pad.tIgnSec + 600);
    expect(missed.all(NOT_FLOWN)).toHaveLength(1);
    expect(missed.all(NOT_FLOWN)[0].tSec - pad.tIgnSec).toBeLessThan(40);
    expect(missed.snap.timeScale).toBe(128);

    const tIgnSec = pad.tIgnSec + 1_500;
    const warps = press(sim, laterKeys(pad, 1_500));
    // The last key hands the burn to P40, which has a long wait ahead
    expect(Math.max(...warps.slice(0, -1))).toBeLessThanOrEqual(8);
    expect(insides(sim).descentComputer.readPendingBurn()).toMatchObject({ armed: true });
    let snap = sim.getSnapshot();
    while (!snap.vehicle.dps.ignited && snap.vehicle.missionTimeSec < tIgnSec + 30) {
      snap = sim.step(snap.timeScale * 0.05);
    }
    expect(snap.timeScale).toBe(1);
    expect(Math.abs(snap.vehicle.missionTimeSec - tIgnSec)).toBeLessThan(0.5);

    const after = flyWhile(sim, (t) => t < pad.tIgnSec + 6_000);
    expect(after.all(CUTOFF)).toHaveLength(1);
    // Too far round for descent, and the reason given is the true one
    expect(after.all("NO POWERED DESCENT")[0].detail).toMatch(/too high/);
  }, 180_000);

  it("lights at its time though the page holds 128x", () => {
    const { sim, pad } = takeOver();
    flyWhile(sim, (t) => t < pad.tIgnSec + 60);
    press(sim, laterKeys(pad, 1_000));
    let snap = sim.getSnapshot();
    while (snap.vehicle.missionTimeSec < pad.tIgnSec + 1_060) {
      sim.handleCommand({ type: "SET_TIME_SCALE", timeScale: 128 });
      snap = sim.step(6.4);
    }
    expect(snap.events.map((e) => e.title)).toContain(CUTOFF);
  }, 120_000);
});

describe("DOI begun and then left", () => {
  it.each([
    ["half the PAD keyed", (keys: DskyKey[]) => keys.slice(0, 25), 0],
    [
      "the whole PAD keyed and P40 never called",
      (keys: DskyKey[]) => keys.slice(0, keys.lastIndexOf("VERB")),
      200,
    ],
    [
      "a PAD for 200 h ahead left in P30",
      (keys: DskyKey[]) => keys.slice(0, keys.lastIndexOf("VERB")),
      0,
      200 * 3600,
    ],
    ["P40 armed for 200 h ahead", (keys: DskyKey[]) => keys, 0, 200 * 3600],
  ])(
    "is given up once, and the flight goes on in orbit: %s",
    (_, part, keyedLateSec, lateSec = 200) => {
      const { sim, pad } = takeOver();
      flyWhile(sim, (t) => t < pad.tIgnSec - 200);
      press(sim, part([...laterKeys(pad, lateSec)]));
      const { all, fastest } = flyWhile(sim, (t) => t < pad.tIgnSec + 1_500);
      const missed = all(NOT_FLOWN);
      expect(missed).toHaveLength(1);
      expect(missed[0].tSec).toBeGreaterThan(pad.tIgnSec + keyedLateSec);
      expect(missed[0].tSec).toBeLessThan(pad.tIgnSec + 300);
      expect(all(IGNITION)).toEqual([]);
      expect(insides(sim).cislunarMode).toBe("LM_ORBIT");
      const armed = insides(sim).descentComputer.readPendingBurn()?.armed ?? false;
      expect(fastest).toBe(armed ? 64 : 128); // P40 has to be kept running
      expect(missed[0].detail).toMatch(armed ? /P40 is holding for ignition at/ : /did not light/);
    },
    120_000
  );
});

describe("automatic warp in orbit after a missed burn", () => {
  it.each([
    ["LOI2", "LOI_BURN", "LOI-2 NOT FLOWN"],
    ["TEI", "TEI_FULL", "TEI NOT FLOWN"],
  ] as const)(
    "carries on after %s, and slows down for keys",
    (burn, preset, title) => {
      const sim = new UnifiedMissionSimulation(preset);
      const { crewPads } = insides(sim);
      flyWhile(sim, (t) => !crewPads.pad(burn) && t < 200 * 3600);
      sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
      sim.handleCommand({ type: "SET_CONTROL_MODE", mode: "PGNS_AUTO" });
      const pad = crewPads.pad(burn)!;
      const { all, snap } = flyWhile(sim, (t) => t < pad.tIgnSec + 4_000);
      expect(all(title)).toHaveLength(1);
      expect(snap.timeScale).toBe(128);

      const tIgnSec = snap.vehicle.missionTimeSec + 1_500;
      const warps = press(sim, maneuverPadKeys({ ...pad, tIgnSec }));
      // The first key comes at cruising warp, and the last one hands the burn to P40
      expect(Math.max(...warps.slice(1, -1))).toBeLessThanOrEqual(8);
      let now = sim.getSnapshot();
      let warpBefore = now.timeScale;
      while (!now.cislunar?.engineIgnited && !now.reentry?.spsIgnited) {
        expect(now.vehicle.missionTimeSec).toBeLessThan(tIgnSec + 30);
        warpBefore = now.timeScale;
        now = sim.step(now.timeScale * 0.05);
      }
      expect(warpBefore).toBe(1);
      expect(Math.abs(now.vehicle.missionTimeSec - tIgnSec)).toBeLessThan(0.5);
    },
    180_000
  );
});
