import { describe, expect, it } from "vitest";
import { fromAgc15 } from "../agc";
import type { DskyKey, ManeuverPad } from "../contracts";
import { ignitionTimeKeys, maneuverPadKeys, SELECT_P00_KEYS, SELECT_P63_KEYS } from "../crew";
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
  it("lights the engine on its own clock", () => {
    const b = inP63(1);
    expect(b.engineOn).toBe(false);
    b.run(1.5);
    expect(b.engineOn).toBe(true);
  }, 30_000);

  it("never lights the engine for P63 after the crew has left it", () => {
    const { quit, refused } = sweepQuit(inP63(1.4), 63);
    expect(quit).toBeGreaterThan(50);
    expect(refused).toBeGreaterThan(50);
  }, 120_000);

  it("never lights the engine for P40 after the crew has left it", () => {
    const { quit, refused } = sweepQuit(inP40(1.4), 40);
    expect(quit).toBeGreaterThan(50);
    expect(refused).toBeGreaterThan(50);
  }, 120_000);

  it.each([0, 30, 40, 63, 64, 65, 66, 68, 12, 32])(
    "obeys ENGINE STOP in P%i",
    (program) => {
      const b = inP63(-2);
      expect(b.engineOn).toBe(true);
      b.memory[FSW_ERASABLE.PROG_ID] = program;
      b.lgc.switches.input.engineStop = true;
      b.run(0.5);
      expect(b.engineOn).toBe(false);
      expect(b.memory[FSW_ERASABLE.DPS_IGN_FLG]).toBe(0);
    },
    30_000
  );
});

describe("the platform stays fixed among the stars while the landing site turns", () => {
  it("keeps count of the angle between them", () => {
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
  }, 60_000);

  // The LGC's turn is a small-angle one. Its error grows with the square of the angle: under 1 m for
  // the 3,400 s of a real descent, about 8 m for the 10,000 s here, over 100 m for 40,000 s.
  it("flies the same descent whenever the platform was aligned", () => {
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
  }, 60_000);
});
