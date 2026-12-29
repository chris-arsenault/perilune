import { describe, expect, it } from "vitest";
import { fromAgcDP } from "../agc";
import type { DskyKey, LgcUplink, VehicleState6Dof } from "../contracts";
import { ignitionTimeKeys, SELECT_P63_KEYS } from "../crew";
import { FSW_ERASABLE, ORBIT_NAV_ERASABLE, ORBIT_NAV_SCALES } from "../fsw";
import { columbiaAt, FLIGHT_PLAN } from "../mission-control";
import { landingSitePlatform, LmPhysicsEngine, mat3MulVec, vecDistance } from "../physics";
import { LuminaryLgcHarness } from "./computerHarness";
import { UplinkReceiver } from "./uplinkReceiver";

const PLATFORM = landingSitePlatform(FLIGHT_PLAN.landingSec);
const START_SEC = 367_000;
const TICK = 0.1;

/** The orbit Columbia flies, on platform axes. */
function truth(tSec: number) {
  const { posMciM, velMciMps } = columbiaAt(tSec);
  return { posM: mat3MulVec(PLATFORM, posMciM), velMps: mat3MulVec(PLATFORM, velMciMps) };
}

function uplink(): LgcUplink {
  const tSec = START_SEC - 2;
  return {
    kind: "LGC_UPLINK",
    stateVector: { tSec, ...truth(tSec) },
    landingSite: { alignSec: FLIGHT_PLAN.landingSec, posM: [0, 0, 1_737_400], lmMassKg: 15_000 },
  };
}

/** An LGC on its own, coasting in orbit. */
class Bench {
  readonly lgc = new LuminaryLgcHarness();
  readonly #receiver = new UplinkReceiver();
  #vehicle: VehicleState6Dof;

  constructor() {
    const state = new LmPhysicsEngine().loadPreset("PDI_FULL");
    this.#vehicle = { ...state, missionTimeSec: START_SEC };
    this.lgc.powerUpInOrbit(this.#vehicle);
  }

  get memory() {
    return this.lgc.cpu.memory.erasable;
  }

  run(seconds: number, garble: (word: number, n: number) => number = (w) => w): void {
    let n = 0;
    for (let t = 0; t < seconds - 1e-9; t += TICK) {
      this.lgc.pushSensors(this.#vehicle, [0, 0, 0]);
      const word = this.#receiver.step(TICK);
      if (word !== null) this.lgc.receiveUplinkWord(garble(word, n++));
      this.lgc.advanceMcts(Math.round((TICK * 256_000) / 3));
    }
  }

  send(message: LgcUplink, garble?: (word: number, n: number) => number): void {
    this.#receiver.accept(message);
    this.run(20, garble);
  }

  key(keys: readonly DskyKey[]): void {
    for (const key of keys) {
      this.lgc.pressDskyKey(key);
      this.run(0.2);
    }
  }

  /** How far the LGC's position and velocity are from the truth at the time it gives them for. */
  navError() {
    const read = (addr: number) => fromAgcDP(this.memory[addr], this.memory[addr + 1]);
    const O = ORBIT_NAV_ERASABLE;
    const { POS_LO_PER_M, VEL_LO_PER_MPS } = ORBIT_NAV_SCALES;
    const tSec = read(O.OS_T) / 100;
    const at = truth(tSec);
    return {
      tSec,
      posM: vecDistance(
        [read(O.OS_RX) / POS_LO_PER_M, read(O.OS_RY) / POS_LO_PER_M, read(O.OS_RZ) / POS_LO_PER_M],
        at.posM
      ),
      velMps: vecDistance(
        [
          read(O.OS_VX) / VEL_LO_PER_MPS,
          read(O.OS_VY) / VEL_LO_PER_MPS,
          read(O.OS_VZ) / VEL_LO_PER_MPS,
        ],
        at.velMps
      ),
    };
  }
}

describe("the LGC's digital uplink and orbital navigation", () => {
  it("takes in a state vector and carries it forward through a coast", () => {
    const bench = new Bench();
    expect(bench.lgc.readDescentPreparation().hasStateVector).toBe(false);
    bench.send(uplink());
    expect(bench.lgc.readDescentPreparation()).toMatchObject({
      hasStateVector: true,
      hasLandingSite: true,
    });
    bench.lgc.runClockOnly(600);
    bench.run(60);
    const error = bench.navError();
    expect(error.tSec).toBeGreaterThan(START_SEC + 670);
    expect(error.posM).toBeLessThan(20);
    expect(error.velMps).toBeLessThan(0.02);
  });

  it("throws out a block with a garbled word and lights OPR ERR", () => {
    const bench = new Bench();
    bench.send(uplink(), (word, n) => (n === 40 ? word ^ 0b100 : word));
    expect(bench.lgc.readDescentPreparation().hasLandingSite).toBe(false);
    expect(bench.memory[FSW_ERASABLE.DSKY_OPRERR]).not.toBe(0);
  });

  it("refuses P63 without a state vector and landing site", () => {
    const bench = new Bench();
    bench.key(ignitionTimeKeys(START_SEC + 400));
    bench.key(SELECT_P63_KEYS);
    expect(bench.lgc.readProgramState().progId).toBe(30);
    expect(bench.memory[FSW_ERASABLE.DSKY_OPRERR]).not.toBe(0);
  });

  it("raises an alarm instead of flying P63 from the wrong part of the orbit", () => {
    const bench = new Bench();
    bench.send(uplink());
    bench.key(ignitionTimeKeys(START_SEC + 400));
    bench.key(SELECT_P63_KEYS);
    bench.run(30);
    expect(bench.lgc.readDescentPreparation().averageG).toBe(false);
    expect(bench.lgc.readProgramState().alarmCode).not.toBeNull();
    expect(bench.lgc.readActuators().dpsIgnited).toBe(false);
  });
});
