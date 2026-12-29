/**
 * Catches anything that changes the memory of Columbia's or Eagle's computer other than that
 * computer's own program. One guard for both, so that they cannot disagree about what is allowed.
 */

import { AgcAddr, AgcCpu } from "../agc";

export interface AgcMemoryGuard {
  /** Octal addresses of memory changed from outside, or of counters driven in a way no sensor does. */
  readonly outsideWrites: Set<string>;
  /** Counters given the simulator's own altitude, speed, range or countdown, for displays. */
  readonly displayFeeds: Set<string>;
  /** Times the computer was switched on or restarted with cleared memory. */
  powerUps: number;
  /** Forget everything seen so far, and take its memory as it is now. */
  startOver(): void;
  remove(): void;
}

/** What tells one ship's computer from the other's, and which counters its hardware drives. */
interface GuardedComputer {
  readonly romName: string;
  /** Counters that hardware sets to a value. */
  readonly setByHardware: ReadonlySet<number>;
  /** Counters that only take pulses. */
  readonly pulsedByHardware: ReadonlySet<number>;
  /** What the simulator still tells the computer, for displays. */
  readonly displayFeeds: ReadonlySet<number>;
}

const GIMBALS_UPLINK_AND_STICK = [
  AgcAddr.CDUX,
  AgcAddr.CDUY,
  AgcAddr.CDUZ,
  AgcAddr.INLINK,
  AgcAddr.P_RHC,
  AgcAddr.Q_RHC,
  AgcAddr.R_RHC,
];
const ACCELEROMETERS = [AgcAddr.PIPAX, AgcAddr.PIPAY, AgcAddr.PIPAZ];

const CMC: GuardedComputer = {
  romName: "COLOSSUS",
  setByHardware: new Set([...GIMBALS_UPLINK_AND_STICK, AgcAddr.GYROCMD]),
  pulsedByHardware: new Set(ACCELEROMETERS),
  displayFeeds: new Set([
    AgcAddr.OPTX,
    AgcAddr.OPTY,
    AgcAddr.RNRAD,
    AgcAddr.RADARVEL,
    AgcAddr.ALTM,
  ]),
};

/** Eagle's radars set counters, and the rendezvous radar's antenna angles come as pulses. */
const LGC: GuardedComputer = {
  romName: "LUMINARY",
  setByHardware: new Set([
    ...GIMBALS_UPLINK_AND_STICK,
    AgcAddr.RNRAD,
    AgcAddr.RADARVEL,
    AgcAddr.ALTM,
  ]),
  pulsedByHardware: new Set([...ACCELEROMETERS, AgcAddr.OPTX, AgcAddr.OPTY]),
  displayFeeds: new Set(),
};

export const guardCmcMemory = (): AgcMemoryGuard => guardMemory(CMC);
export const guardLgcMemory = (): AgcMemoryGuard => guardMemory(LGC);

/**
 * Watch every such computer that is switched on from now until `remove()`. Put it in place before the
 * simulation is built, so that it also sees what listeners on the output channels do.
 *
 * A write that leaves the old value in place cannot be seen.
 */
function guardMemory(ship: GuardedComputer): AgcMemoryGuard {
  const proto = AgcCpu.prototype;

  const {
    loadRom,
    advanceMcts,
    stepInstruction,
    runClockOnly,
    setInputCounter,
    pulseInputCounter,
    onChannelWrite,
  } = proto;
  /** Memory as the computer or a permitted input last left it. */
  const expected = new Map<AgcCpu, Uint16Array>();
  let running = false;

  const check = (cpu: AgcCpu, before: Uint16Array): void => {
    const now = cpu.memory.erasable;
    for (let i = 0; i < now.length; i++) {
      if (now[i] !== before[i]) guard.outsideWrites.add(i.toString(8));
    }
  };

  /** Let the computer run, after checking that its memory is as it left it. */
  const watch = <T>(cpu: AgcCpu, run: () => T): T => {
    const before = expected.get(cpu);
    if (running || !before) return run();
    check(cpu, before);
    running = true;
    try {
      return run();
    } finally {
      running = false;
      before.set(cpu.memory.erasable);
    }
  };

  /** An input to a counter: expected if hardware can do it to that counter. */
  const input = (cpu: AgcCpu, addr: number, allowed: ReadonlySet<number>, write: () => void) => {
    const before = expected.get(cpu);
    // Before the input hides it: has the cell been changed since it was last seen?
    if (before && cpu.memory.erasable[addr] !== before[addr]) {
      guard.outsideWrites.add(addr.toString(8));
    }
    write();
    if (!before) return;
    if (ship.displayFeeds.has(addr)) guard.displayFeeds.add(addr.toString(8));
    else if (!allowed.has(addr)) guard.outsideWrites.add(addr.toString(8));
    before[addr] = cpu.memory.erasable[addr];
  };

  const guard: AgcMemoryGuard = {
    outsideWrites: new Set(),
    displayFeeds: new Set(),
    powerUps: 0,
    startOver: () => {
      guard.outsideWrites.clear();
      guard.displayFeeds.clear();
      guard.powerUps = 0;
      for (const [cpu, before] of expected) before.set(cpu.memory.erasable);
    },
    remove: () =>
      Object.assign(proto, {
        loadRom,
        advanceMcts,
        stepInstruction,
        runClockOnly,
        setInputCounter,
        pulseInputCounter,
        onChannelWrite,
      }),
  };
  proto.loadRom = function (rom) {
    loadRom.call(this, rom);
    if (!rom.name.includes(ship.romName)) return;
    guard.powerUps++;
    expected.set(this, this.memory.erasable.slice());
  };
  proto.advanceMcts = function (...args) {
    return watch(this, () => advanceMcts.apply(this, args));
  };
  proto.runClockOnly = function (seconds) {
    watch(this, () => runClockOnly.call(this, seconds));
  };
  proto.stepInstruction = function () {
    return running ? stepInstruction.call(this) : watch(this, () => stepInstruction.call(this));
  };
  proto.setInputCounter = function (addr, value) {
    input(this, addr, ship.setByHardware, () => setInputCounter.call(this, addr, value));
  };
  proto.pulseInputCounter = function (addr, pulses) {
    input(this, addr, ship.pulsedByHardware, () => pulseInputCounter.call(this, addr, pulses));
  };
  // Listeners run in the middle of an instruction, so what they change is checked on the spot.
  proto.onChannelWrite = function (listener) {
    return onChannelWrite.call(this, (event) => {
      const before = expected.get(this);
      before?.set(this.memory.erasable);
      listener(event);
      if (before) check(this, before);
    });
  };
  return guard;
}
