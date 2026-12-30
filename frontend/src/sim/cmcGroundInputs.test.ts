import { describe, expect, it } from "vitest";
import { AgcCpu } from "../agc";
import { ZERO_VEC3, type AgcWord, type ImuState, type Vec3 } from "../contracts";
import { platformTorqueKeys } from "../crew";
import {
  buildColossusCislunarRom,
  CISLUNAR_ERASABLE,
  CISLUNAR_SUBPHASE,
  encodeStateUplink,
  ENTRY_ERASABLE,
} from "../fsw";
import { returnCheckpoint, stateUplink } from "../mission-control";
import { CISLUNAR_CMC_REFSMMAT, platformAxes, torquePlatform, vecDot } from "../physics";
import { CislunarVehicleInterface } from "./cislunarInterface";

const rom = buildColossusCislunarRom();
const atRest = {
  gimbalAnglesRad: ZERO_VEC3,
  gimbalLockWarning: false,
} as unknown as ImuState;

function coasting() {
  const cpu = new AgcCpu();
  const io = new CislunarVehicleInterface(cpu);
  cpu.loadRom(rom);
  cpu.memory.erasable[CISLUNAR_ERASABLE.SUBPHASE] = CISLUNAR_SUBPHASE.COAST;
  cpu.advanceMcts(50_000);
  return { cpu, io };
}

describe("turning the platform with the gyros", () => {
  const turn: Vec3 = [11.5, -9.25, 10.125];
  const PASS_MCTS = 1_024_000 / 12 / 10;

  /** Largest error of any platform axis (deg) after the keyed turn, sampling every `tickMcts`. */
  function turnError(tickMcts: number): number {
    const { cpu, io } = coasting();
    for (const key of platformTorqueKeys(turn)) {
      io.pressDskyKey(key);
      cpu.advanceMcts(PASS_MCTS);
    }
    let owed = 0;
    for (let mcts = 0; mcts < 75 * 10 * PASS_MCTS; mcts += tickMcts) {
      owed += tickMcts;
      owed -= cpu.advanceMcts(Math.floor(owed)).mctsAdvanced;
      io.pushEntrySensors(atRest, ZERO_VEC3);
    }
    const got = platformAxes(io.readPlatform());
    const wanted = platformAxes(torquePlatform(CISLUNAR_CMC_REFSMMAT, turn));
    const errors = got.map((axis, i) => Math.acos(Math.min(1, vecDot(axis, wanted[i]))));
    return (Math.max(...errors) * 180) / Math.PI;
  }

  // The gyros are looked at four times in each of the CMC's 0.1 s passes. A period this little
  // longer slides the looks by 4 MCT a pass, so one turn tries every offset between the two.
  it("loses no pulse wherever the hardware looks between two instructions", () => {
    expect(turnError(PASS_MCTS / 4 + 1)).toBeLessThan(0.01);
  }, 60_000);

  it("turns as far when the looks keep one offset", () => {
    expect(turnError(PASS_MCTS / 4)).toBeLessThan(0.01);
  }, 60_000);
});

describe("the state-vector uplink", () => {
  const { positionM, velocityMps, missionTimeSec } = returnCheckpoint("SM_JETTISON");
  const good = encodeStateUplink(
    stateUplink(
      { tSec: missionTimeSec, posEciM: positionM, velEciMps: velocityMps },
      CISLUNAR_CMC_REFSMMAT
    )
  );
  const { cpu, io } = coasting();
  const { erasable } = cpu.memory;
  const accepted = (words: readonly AgcWord[]): boolean => {
    erasable[ENTRY_ERASABLE.UL_READY] = 0;
    erasable[ENTRY_ERASABLE.EN_STATE] = 0;
    io.uplink(words);
    return erasable[ENTRY_ERASABLE.UL_READY] !== 0 || erasable[ENTRY_ERASABLE.EN_STATE] !== 0;
  };

  it("takes a whole one", () => expect(accepted(good)).toBe(true));

  it("refuses one with any single character lost, or repeated where that changes it", () => {
    // VERB twice only starts the verb again, and an ENTR after the end means nothing
    const harmless = ["0 twice", "160 twice", "163 twice"];
    const taken = good.flatMap((word, i) => [
      ...(accepted(good.filter((_, at) => at !== i)) ? [`${i} lost`] : []),
      ...(accepted(good.toSpliced(i, 0, word)) ? [`${i} twice`] : []),
    ]);
    expect(taken).toEqual(harmless);
  }, 60_000);

  it("takes one whatever is half typed on the DSKY", () => {
    for (const keys of [["VERB"], ["VERB", "3", "7", "ENTR"], ["VERB", "2", "5"]] as const) {
      keys.forEach((key) => {
        io.pressDskyKey(key);
        cpu.advanceMcts(10_000);
      });
      expect(accepted(good)).toBe(true);
    }
    io.pressDskyKey("KEY_REL");
    cpu.advanceMcts(10_000);
  });

  it("takes a good one after a bad one", () => {
    expect(accepted(good.slice(0, 50))).toBe(false);
    expect(accepted(good)).toBe(true);
  });
});
