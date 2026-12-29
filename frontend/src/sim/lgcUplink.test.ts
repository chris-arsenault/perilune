import { describe, expect, it, vi } from "vitest";
import { ignitionTimeKeys, SELECT_P63_KEYS } from "../crew";
import { FSW_ERASABLE } from "../fsw";
import { columbiaAt, FLIGHT_PLAN } from "../mission-control";
import { LgcBench } from "./lgcBench.test-helper";

const START_SEC = 367_000;

// Far more than any case needs, for a busy machine.
vi.setConfig({ testTimeout: 60_000 });

const bench = () => new LgcBench(columbiaAt, START_SEC, FLIGHT_PLAN.landingSec);

describe("the LGC's digital uplink and orbital navigation", () => {
  it("takes in a state vector and carries it forward through a coast", () => {
    const b = bench();
    expect(b.lgc.readDescentPreparation().hasStateVector).toBe(false);
    b.send(b.uplink(START_SEC - 2));
    expect(b.lgc.readDescentPreparation()).toMatchObject({
      hasStateVector: true,
      hasLandingSite: true,
    });
    b.lgc.runClockOnly(600);
    b.run(60);
    const error = b.navError();
    expect(error.tSec).toBeGreaterThan(START_SEC + 670);
    expect(error.posM).toBeLessThan(20);
    expect(error.velMps).toBeLessThan(0.02);
  });

  it("throws out a block with a garbled word and lights OPR ERR", () => {
    const b = bench();
    b.send(b.uplink(START_SEC - 2), (word, n) => (n === 40 ? word ^ 0b100 : word));
    expect(b.lgc.readDescentPreparation().hasLandingSite).toBe(false);
    expect(b.memory[FSW_ERASABLE.DSKY_OPRERR]).not.toBe(0);
  });

  it("refuses P63 without a state vector and landing site", () => {
    const b = bench();
    b.key(ignitionTimeKeys(START_SEC + 400));
    b.key(SELECT_P63_KEYS);
    expect(b.lgc.readProgramState().progId).toBe(30);
    expect(b.memory[FSW_ERASABLE.DSKY_OPRERR]).not.toBe(0);
  });

  it("raises alarm 1410 instead of flying P63 from the wrong part of the orbit", () => {
    const b = bench();
    b.send(b.uplink(START_SEC - 2));
    b.key(ignitionTimeKeys(START_SEC + 400));
    b.key(SELECT_P63_KEYS);
    b.run(30);
    expect(b.lgc.readDescentPreparation().inP63).toBe(false);
    expect(b.lgc.readProgramState().alarmCode).toBe(0o1410);
    expect(b.engineOn).toBe(false);
  });
});
