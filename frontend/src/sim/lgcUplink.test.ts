import { describe, expect, it, vi } from "vitest";
import { ignitionTimeKeys, SELECT_P63_KEYS } from "../crew";
import { P63_MAX_ALTITUDE_M } from "../contracts";
import { FSW_ERASABLE } from "../fsw";
import { columbiaAt, FLIGHT_PLAN } from "../mission-control";
import { descentPad } from "../mission-control/descentTargeting";
import { coastTo, lunarAltitudeM, relativeToMoon } from "../mission-control/propagation";
import { referenceMission } from "../mission-control/referenceMission";
import { getMoonStateEci, vecAddScaled, vecNormalize, vecSub } from "../physics";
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

  it.each([
    ["accepts", -40],
    ["refuses", 40],
  ])("%s P63 when ignition would be %i m from the highest start", (does, offM) => {
    const { cutoff } = referenceMission().doi;
    const pad = descentPad(coastTo(cutoff, cutoff.tSec + 2_400));
    if (pad.kind !== "DESCENT_PAD") throw new Error("no descent PAD");
    const { tIgnSec } = pad;
    const startSec = Math.floor(tIgnSec) - 400;
    // The nominal orbit, raised until it is this high at ignition
    const nominal = coastTo(cutoff, startSec - 10);
    const { positionEciM } = getMoonStateEci(nominal.tSec);
    const up = vecNormalize(vecSub(nominal.posEciM, positionEciM));
    const highestM = P63_MAX_ALTITUDE_M + offM;
    let start = nominal;
    for (let i = 0; i < 4; i++) {
      const missingM = highestM - lunarAltitudeM(coastTo(start, tIgnSec));
      start = { ...start, posEciM: vecAddScaled(start.posEciM, up, missingM) };
    }
    expect(Math.abs(lunarAltitudeM(coastTo(start, tIgnSec)) - highestM)).toBeLessThan(1);
    const b = new LgcBench(
      (t) => relativeToMoon(coastTo(start, t)),
      startSec,
      FLIGHT_PLAN.landingSec
    );
    b.send(b.uplink(startSec - 2));
    b.key(ignitionTimeKeys(tIgnSec));
    b.key(SELECT_P63_KEYS);
    b.run(60);
    expect(b.lgc.readDescentPreparation().inP63).toBe(does === "accepts");
    expect(b.lgc.readProgramState().alarmCode).toBe(does === "accepts" ? null : 0o1410);
  });
});
