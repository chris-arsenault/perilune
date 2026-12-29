/** Catches anything that changes the LGC's memory other than the LGC's own program. */

import { AgcAddr, AgcCpu } from "../agc";

export interface LgcMemoryGuard {
  /** Octal addresses of memory changed from outside, or of counters driven in a way no sensor does. */
  readonly outsideWrites: Set<string>;
  /** Times an LGC was switched on or restarted with cleared memory. */
  powerUps: number;
  remove(): void;
}

/** Counters that hardware sets to a value: gimbal angles, radar, uplink, hand controller. */
const SET_BY_HARDWARE: ReadonlySet<number> = new Set([
  AgcAddr.CDUX,
  AgcAddr.CDUY,
  AgcAddr.CDUZ,
  AgcAddr.RNRAD,
  AgcAddr.RADARVEL,
  AgcAddr.ALTM,
  AgcAddr.INLINK,
  AgcAddr.P_RHC,
  AgcAddr.Q_RHC,
  AgcAddr.R_RHC,
]);
/** Counters that only take pulses: the accelerometers and the rendezvous radar's antenna angles. */
const PULSED_BY_HARDWARE: ReadonlySet<number> = new Set([
  AgcAddr.PIPAX,
  AgcAddr.PIPAY,
  AgcAddr.PIPAZ,
  AgcAddr.OPTX,
  AgcAddr.OPTY,
]);

/**
 * Watch every LGC that is switched on from now until `remove()`. Put it in place before the
 * simulation is built, so that it also sees what listeners on the output channels do.
 *
 * A write that leaves the old value in place cannot be seen.
 */
export function guardLgcMemory(): LgcMemoryGuard {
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
  const expected = new WeakMap<AgcCpu, Uint16Array>();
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
    if (!allowed.has(addr)) guard.outsideWrites.add(addr.toString(8));
    before[addr] = cpu.memory.erasable[addr];
  };

  const guard: LgcMemoryGuard = {
    outsideWrites: new Set(),
    powerUps: 0,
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
    if (!rom.name.includes("LUMINARY")) return;
    guard.powerUps++;
    expected.set(this, this.memory.erasable.slice());
  };
  proto.advanceMcts = function (mcts, until) {
    return watch(this, () => advanceMcts.call(this, mcts, until));
  };
  proto.runClockOnly = function (seconds) {
    watch(this, () => runClockOnly.call(this, seconds));
  };
  proto.stepInstruction = function () {
    return running ? stepInstruction.call(this) : watch(this, () => stepInstruction.call(this));
  };
  proto.setInputCounter = function (addr, value) {
    input(this, addr, SET_BY_HARDWARE, () => setInputCounter.call(this, addr, value));
  };
  proto.pulseInputCounter = function (addr, pulses) {
    input(this, addr, PULSED_BY_HARDWARE, () => pulseInputCounter.call(this, addr, pulses));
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
