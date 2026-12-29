/** An LGC on its own in lunar orbit, with a ship turned the way it commands, or off by a fixed angle. */

import { fromAgcDP, type AgcCpu } from "../agc";
import type { DskyKey, LgcUplink, Vec3, VehicleState6Dof } from "../contracts";
import { FSW_ERASABLE, ORBIT_NAV_ERASABLE, ORBIT_NAV_SCALES } from "../fsw";
import { landingSitePlatform, LmPhysicsEngine, mat3MulVec, vecDistance } from "../physics";
import { LuminaryLgcHarness } from "./computerHarness";
import { UplinkReceiver } from "./uplinkReceiver";

const TICK_SEC = 0.1;

export interface MoonState {
  readonly posMciM: Vec3;
  readonly velMciMps: Vec3;
}

type Fields = Record<string, unknown>;

/** Copies of the plain data in an object, for putting it back as it was. */
function saveFields(target: object): Fields {
  const saved: Fields = {};
  for (const [key, value] of Object.entries(target)) {
    if (ArrayBuffer.isView(value)) saved[key] = (value as Uint16Array).slice();
    else if (Array.isArray(value)) saved[key] = [...(value as unknown[])];
    else if (value instanceof Set) saved[key] = new Set(value as Set<unknown>);
    else if (typeof value !== "object" && typeof value !== "function") saved[key] = value;
  }
  return saved;
}

function restoreFields(target: object, saved: Fields): void {
  const fields = target as Fields;
  for (const [key, value] of Object.entries(saved)) {
    if (ArrayBuffer.isView(value)) (fields[key] as Uint16Array).set(value as Uint16Array);
    else if (Array.isArray(value)) fields[key] = [...(value as unknown[])];
    else if (value instanceof Set) fields[key] = new Set(value as Set<unknown>);
    else fields[key] = value;
  }
}

export class LgcBench {
  readonly lgc = new LuminaryLgcHarness();
  readonly #receiver = new UplinkReceiver();
  readonly #vehicle: VehicleState6Dof;
  /** A landing probe has touched the ground. */
  contactLight = false;
  /** How far the outer, inner and middle gimbals stay from where the LGC wants them (deg). */
  gimbalOffDeg: Vec3 = [0, 0, 0];

  /** `orbit` gives the true state; the platform is aligned with the landing site at `alignSec`. */
  constructor(
    readonly orbit: (tSec: number) => MoonState,
    startSec: number,
    readonly alignSec: number
  ) {
    this.#vehicle = { ...new LmPhysicsEngine().loadPreset("PDI_FULL"), missionTimeSec: startSec };
    this.lgc.powerUpInOrbit(this.#vehicle);
  }

  get cpu(): AgcCpu {
    return this.lgc.cpu;
  }

  get memory(): Uint16Array {
    return this.cpu.memory.erasable;
  }

  get clockSec(): number {
    return this.#double(0o24, 16_384) / 100;
  }

  /** The descent engine's command on its output channel. */
  get engineOn(): boolean {
    return this.lgc.readActuators().dpsIgnited;
  }

  #double(addr: number, base?: number): number {
    const e = this.memory;
    return base ? e[addr] * base + e[addr + 1] : fromAgcDP(e[addr], e[addr + 1]);
  }

  /** True state on platform axes. */
  truth(tSec: number): { posM: Vec3; velMps: Vec3 } {
    const platform = landingSitePlatform(this.alignSec);
    const { posMciM, velMciMps } = this.orbit(tSec);
    return { posM: mat3MulVec(platform, posMciM), velMps: mat3MulVec(platform, velMciMps) };
  }

  uplink(tSec: number): LgcUplink {
    return {
      kind: "LGC_UPLINK",
      stateVector: { tSec, ...this.truth(tSec) },
      landingSite: { alignSec: this.alignSec, posM: [0, 0, 1_737_400], lmMassKg: 15_000 },
    };
  }

  /** Give the LGC its inputs: gimbals where it wants them, and accelerometer pulses. */
  sense(pipaPulses: Vec3 = [0, 0, 0]): void {
    const angle = (addr: number) => (this.memory[addr] * 2 * Math.PI) / 32_768;
    const { CDUX_CMD, CDUY_CMD, CDUZ_CMD } = FSW_ERASABLE;
    const [offX, offY, offZ] = this.gimbalOffDeg.map((deg) => (deg * Math.PI) / 180);
    const gimbalAnglesRad: Vec3 = [
      angle(CDUX_CMD) + offX,
      angle(CDUY_CMD) + offY,
      angle(CDUZ_CMD) + offZ,
    ];
    const { imu } = this.#vehicle;
    const { contactLight } = this;
    this.lgc.pushSensors(
      { ...this.#vehicle, contactLight, imu: { ...imu, gimbalAnglesRad } },
      pipaPulses
    );
  }

  run(
    seconds: number,
    pipaPulses?: Vec3,
    garble: (word: number, n: number) => number = (w) => w
  ): void {
    let n = 0;
    for (let t = 0; t < seconds - 1e-9; t += TICK_SEC) {
      this.sense(pipaPulses);
      const word = this.#receiver.step(TICK_SEC);
      if (word !== null) this.lgc.receiveUplinkWord(garble(word, n++));
      this.lgc.advanceMcts(Math.round((TICK_SEC * 256_000) / 3));
    }
  }

  /** Coast to a time on the clock alone, then let the navigation catch up. */
  coastTo(tSec: number): void {
    const settleSec = 20;
    this.lgc.runClockOnly(tSec - settleSec - this.clockSec);
    this.run(tSec - this.clockSec);
  }

  send(message: LgcUplink, garble?: (word: number, n: number) => number): void {
    this.#receiver.accept(message);
    this.run(20, undefined, garble);
  }

  key(keys: readonly DskyKey[]): void {
    for (const key of keys) {
      this.lgc.pressDskyKey(key);
      this.run(0.2);
    }
  }

  /** Remember the computer and its inputs as they are; the returned function goes back to that. */
  checkpoint(): () => void {
    const cpu = saveFields(this.cpu);
    const memory = saveFields(this.cpu.memory);
    const { contactLight, gimbalOffDeg } = this;
    const { engineStop } = this.lgc.switches.input;
    return () => {
      this.contactLight = contactLight;
      this.gimbalOffDeg = gimbalOffDeg;
      this.lgc.switches.input.engineStop = engineStop;
      restoreFields(this.cpu, cpu);
      restoreFields(this.cpu.memory, memory);
    };
  }

  /** How far the LGC's position and velocity are from the truth at the time it gives them for. */
  navError(): { tSec: number; posM: number; velMps: number } {
    const O = ORBIT_NAV_ERASABLE;
    const { POS_LO_PER_M, VEL_LO_PER_MPS } = ORBIT_NAV_SCALES;
    const vector = (x: number, y: number, z: number, scale: number): Vec3 => [
      this.#double(x) / scale,
      this.#double(y) / scale,
      this.#double(z) / scale,
    ];
    const tSec = this.#double(O.OS_T) / 100;
    const at = this.truth(tSec);
    return {
      tSec,
      posM: vecDistance(vector(O.OS_RX, O.OS_RY, O.OS_RZ, POS_LO_PER_M), at.posM),
      velMps: vecDistance(vector(O.OS_VX, O.OS_VY, O.OS_VZ, VEL_LO_PER_MPS), at.velMps),
    };
  }
}
