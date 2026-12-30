import { beforeAll, describe, expect, it } from "vitest";
import { fromAgc15 } from "../agc";
import { AgcChannelIds, type DskyKey, type ManeuverPad, type Vec3 } from "../contracts";
import {
  ignitionTimeKeys,
  maneuverPadKeys,
  SELECT_P00_KEYS,
  SELECT_P63_KEYS,
  SELECT_P68_KEYS,
} from "../crew";
import { FSW_ERASABLE, ORBIT_NAV_ERASABLE } from "../fsw";
import { columbiaAt, FLIGHT_PLAN } from "../mission-control";
import { descentPad } from "../mission-control/descentTargeting";
import { coastTo, relativeToMoon } from "../mission-control/propagation";
import { referenceMission } from "../mission-control/referenceMission";
import { createInitialImuState, getTranquilityBasisMci, landingSitePlatform } from "../physics";
import { mat3Mul } from "../physics/vecMath";
import { LgcBench } from "./lgcBench.test-helper";

/** One guidance cycle (200 ms) and the sweep's step, in memory cycle times. */
const CYCLE_MCT = 17_067;
const SWEEP_STEP_MCT = 97;
/** Far more than any case needs, for a busy machine. */
const TIMEOUT_MS = 180_000;

const { cutoff } = referenceMission().doi;
const descentOrbit = (tSec: number) => relativeToMoon(coastTo(cutoff, tSec));
const pad = descentPad(coastTo(cutoff, cutoff.tSec + 2_400));
if (pad.kind !== "DESCENT_PAD") throw new Error("no descent PAD");
const { tIgnSec } = pad;

/** P63 selected and counting down, `beforeSec` before ignition. */
function inP63(beforeSec: number, alignSec: number = FLIGHT_PLAN.landingSec): LgcBench {
  const startSec = Math.floor(tIgnSec) - 900;
  const b = new LgcBench(descentOrbit, startSec, alignSec);
  b.send(b.uplink(startSec - 2));
  b.key(ignitionTimeKeys(tIgnSec));
  b.coastTo(tIgnSec - 180);
  b.key(SELECT_P63_KEYS);
  b.run(tIgnSec - beforeSec - b.clockSec);
  return b;
}

/** P40 loaded and counting down, `beforeSec` before ignition. */
function inP40(beforeSec: number): LgcBench {
  const ignSec = 365_800;
  const b = new LgcBench(columbiaAt, ignSec - 100, FLIGHT_PLAN.landingSec);
  const burn: Partial<ManeuverPad> = { tIgnSec: ignSec, gimbalDeg: [10, 20, 0], deltaVMps: 22 };
  b.key(maneuverPadKeys(burn as ManeuverPad));
  b.run(ignSec - beforeSec - b.clockSec);
  return b;
}

/**
 * Key V37E00E with the last key at each point of two guidance cycles around ignition. Either the
 * LGC leaves the program with the engine off, or it refuses and the engine burns as planned.
 */
function sweepQuit(b: LgcBench, program: number): { quit: number; refused: number } {
  const lead: DskyKey[] = [...SELECT_P00_KEYS.slice(0, -1)];
  b.key(lead);
  const goBack = b.checkpoint();
  const result = { quit: 0, refused: 0 };
  for (let offset = 0; offset < 2 * CYCLE_MCT; offset += SWEEP_STEP_MCT) {
    goBack();
    b.sense();
    b.lgc.advanceMcts(offset + 1);
    b.lgc.pressDskyKey("ENTR");
    b.run(0.7);
    const { progId } = b.lgc.readProgramState();
    const lit = b.memory[FSW_ERASABLE.DPS_IGN_FLG] !== 0;
    expect([offset, b.engineOn, lit]).toEqual([offset, progId === program, progId === program]);
    if (progId === program) {
      expect(b.memory[FSW_ERASABLE.DSKY_OPRERR]).not.toBe(0);
      result.refused++;
    } else {
      expect(progId).toBe(0);
      result.quit++;
    }
  }
  return result;
}

describe("the LGC and the descent engine around ignition", () => {
  // Getting to P63 takes seconds of computing, so it is done once and each case starts from a copy.
  let b: LgcBench;
  let toCountdown: () => void;
  let toBurn: () => void;

  beforeAll(() => {
    b = inP63(1.4);
    toCountdown = b.checkpoint();
    b.run(3.4);
    toBurn = b.checkpoint();
  }, TIMEOUT_MS);

  it(
    "lights the engine on its own clock",
    () => {
      toCountdown();
      b.run(0.4);
      expect(b.engineOn).toBe(false);
      b.run(1.5);
      expect(b.engineOn).toBe(true);
    },
    TIMEOUT_MS
  );

  it(
    "never lights the engine for P63 after the crew has left it",
    () => {
      toCountdown();
      const { quit, refused } = sweepQuit(b, 63);
      expect(quit).toBeGreaterThan(50);
      expect(refused).toBeGreaterThan(50);
    },
    TIMEOUT_MS
  );

  it(
    "never lights the engine for P40 after the crew has left it",
    () => {
      const { quit, refused } = sweepQuit(inP40(1.4), 40);
      expect(quit).toBeGreaterThan(50);
      expect(refused).toBeGreaterThan(50);
    },
    TIMEOUT_MS
  );

  it.each([0, 30, 40, 63, 64, 65, 66, 68, 12, 32])(
    "obeys ENGINE STOP in P%i",
    (program) => {
      toBurn();
      expect(b.engineOn).toBe(true);
      b.memory[FSW_ERASABLE.PROG_ID] = program;
      b.lgc.switches.input.engineStop = true;
      b.run(0.5);
      expect(b.engineOn).toBe(false);
      expect(b.memory[FSW_ERASABLE.DPS_IGN_FLG]).toBe(0);
    },
    TIMEOUT_MS
  );

  it(
    "takes V37E68E only once a landing probe has touched the ground",
    () => {
      toBurn();
      const speedMps = () => Math.hypot(...b.lgc.readNavigation().velEnuMps);
      expect(speedMps()).toBeGreaterThan(1_000);
      b.key(SELECT_P68_KEYS);
      expect(b.lgc.readProgramState().progId).toBe(63);
      expect(b.memory[ORBIT_NAV_ERASABLE.LANDED_OK]).toBe(0);
      expect(b.memory[FSW_ERASABLE.DSKY_OPRERR]).not.toBe(0);
      expect(b.engineOn).toBe(true);
      expect(speedMps()).toBeGreaterThan(1_000);

      b.contactLight = true;
      b.key(SELECT_P68_KEYS);
      b.run(0.5);
      expect(b.lgc.readProgramState().progId).toBe(68);
      expect(b.memory[ORBIT_NAV_ERASABLE.LANDED_OK]).not.toBe(0);
      expect(b.memory[FSW_ERASABLE.DSKY_OPRERR]).toBe(0);
      expect(b.engineOn).toBe(false);
    },
    TIMEOUT_MS
  );
});

describe("the LGC lights the engine only when Eagle points the right way", () => {
  /** Each gimbal in turn off by `deg`, the others on target. */
  const oneOff = (deg: number): Vec3[] => [
    [deg, 0, 0],
    [0, deg, 0],
    [0, 0, deg],
  ];

  it.each([
    { program: 40, start: () => inP40(1.4) },
    { program: 63, start: () => inP63(1.4) },
  ])(
    "to 5 degrees on every gimbal in P$program",
    ({ program, start }) => {
      const b = start();
      const goBack = b.checkpoint();
      /** Hold Eagle this far off until it is 3 s too late. Were the jets on at any time? */
      const wait = (offDeg: Vec3): boolean => {
        goBack();
        b.gimbalOffDeg = offDeg;
        let turning = false;
        for (let i = 0; i < 52; i++) {
          b.run(0.1);
          turning ||= b.cpu.getChannel(AgcChannelIds.CHAN_PYJETS) !== 0;
          turning ||= b.cpu.getChannel(AgcChannelIds.CHAN_ROLLJETS) !== 0;
          if (b.engineOn) break;
        }
        return turning;
      };
      for (const offDeg of [
        [4.5, 4.5, 4.5],
        [-4.5, -4.5, -4.5],
      ] as const) {
        wait(offDeg);
        expect([offDeg, b.engineOn]).toEqual([offDeg, true]);
        expect(b.lgc.readProgramState().progId).toBe(program);
      }
      // 180 degrees is as far as an angle goes, and one count more than a word holds
      for (const offDeg of [...oneOff(6), ...oneOff(-6), ...oneOff(180), [180, 180, 0] as Vec3]) {
        const turning = wait(offDeg);
        const { alarmCode } = b.lgc.readProgramState();
        expect([offDeg, b.engineOn, alarmCode, turning]).toEqual([offDeg, false, 0o1703, true]);
      }
    },
    TIMEOUT_MS
  );
});

describe("the DSKY takes keys as fast as they come", () => {
  it(
    "whatever the computer is doing when the first one is pressed",
    () => {
      const b = new LgcBench(columbiaAt, 365_800, FLIGHT_PLAN.landingSec);
      b.run(1);
      const goBack = b.checkpoint();
      const lost: number[] = [];
      for (let offset = 0; offset < CYCLE_MCT; offset += SWEEP_STEP_MCT) {
        goBack();
        b.lgc.advanceMcts(offset + 1);
        for (const key of ["VERB", "1", "6", "NOUN", "3", "2"] as const) b.lgc.pressDskyKey(key);
        b.run(0.1);
        const { DSKY_VERB, DSKY_NOUN } = FSW_ERASABLE;
        if (b.memory[DSKY_VERB] !== 16 || b.memory[DSKY_NOUN] !== 32) lost.push(offset);
      }
      expect(lost).toEqual([]);
    },
    TIMEOUT_MS
  );
});

describe("the platform stays fixed among the stars while the landing site turns", () => {
  it(
    "keeps count of the angle between them",
    () => {
      for (const early of [40_000, 3_400, 0]) {
        const alignSec = FLIGHT_PLAN.landingSec + early;
        const b = inP63(5, alignSec);
        // The same attitude, seen from a platform that follows the site and from this one.
        const { rotMatEnuToMci } = getTranquilityBasisMci(b.clockSec);
        const site = createInitialImuState([1, 0, 0, 0], [0, 0, 0]);
        const fixed = createInitialImuState(
          [1, 0, 0, 0],
          [0, 0, 0],
          mat3Mul(landingSitePlatform(alignSec), rotMatEnuToMci)
        );
        const turnRad = site.gimbalAnglesRad[1] - fixed.gimbalAnglesRad[1];
        const drift = fromAgc15(b.memory[ORBIT_NAV_ERASABLE.PLAT_DRIFT]);
        expect(Math.abs(turnRad)).toBeGreaterThan(early * 2e-6);
        expect(Math.abs(drift - (turnRad * 32_768) / (2 * Math.PI))).toBeLessThan(2);
      }
    },
    TIMEOUT_MS
  );

  // The LGC's turn is a small-angle one. Its error grows with the square of the angle: under 1 m for
  // the 3,400 s of a real descent, about 8 m for the 10,000 s here, over 100 m for 40,000 s.
  it(
    "flies the same descent whenever the platform was aligned",
    () => {
      const [near, far] = [0, 10_000].map((early) => {
        const b = inP63(-0.5, FLIGHT_PLAN.landingSec + early);
        b.run(30, [0, 0, 5]);
        const drift = fromAgc15(b.memory[ORBIT_NAV_ERASABLE.PLAT_DRIFT]);
        const pitch = b.memory[FSW_ERASABLE.CDUY_CMD] + drift;
        return { ...b.lgc.readNavigation(), drift, pitch };
      });
      expect(Math.abs(far.drift - near.drift)).toBeGreaterThan(100);
      expect(Math.abs(far.pitch - near.pitch)).toBeLessThan(10);
      for (let i = 0; i < 3; i++) {
        expect(Math.abs(far.velEnuMps[i] - near.velEnuMps[i])).toBeLessThan(0.3);
        expect(Math.abs(far.posEnuM[i] - near.posEnuM[i])).toBeLessThan(15);
      }
    },
    TIMEOUT_MS
  );
});
