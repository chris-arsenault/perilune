/** Catches anything that changes the LGC's memory other than the LGC's own program. */

import { AgcAddr, AgcCpu } from "../agc";

export interface LgcMemoryGuard {
  /** Octal addresses of memory changed from outside. Hardware counter cells do not count. */
  readonly outsideWrites: Set<string>;
  /** Times an LGC was switched on or restarted with cleared memory. */
  powerUps: number;
  remove(): void;
}

/** Watch every LGC that is switched on from now until `remove()`. */
export function guardLgcMemory(): LgcMemoryGuard {
  const proto = AgcCpu.prototype;

  const { loadRom, advanceMcts, stepInstruction, runClockOnly } = proto;
  const lastSeen = new WeakMap<AgcCpu, Uint16Array>();
  let running = false;

  /** Let the computer run, after checking that its memory is as it left it. */
  const watch = <T>(cpu: AgcCpu, run: () => T): T => {
    const before = lastSeen.get(cpu);
    if (running || !before) return run();
    const now = cpu.memory.erasable;
    for (let i = 0; i < now.length; i++) {
      const isCounter = i >= AgcAddr.TIME2 && i <= AgcAddr.ALTM;
      if (now[i] !== before[i] && !isCounter) guard.outsideWrites.add(i.toString(8));
    }
    running = true;
    try {
      return run();
    } finally {
      running = false;
      before.set(now);
    }
  };

  const guard: LgcMemoryGuard = {
    outsideWrites: new Set(),
    powerUps: 0,
    remove: () => Object.assign(proto, { loadRom, advanceMcts, stepInstruction, runClockOnly }),
  };
  proto.loadRom = function (rom) {
    loadRom.call(this, rom);
    if (!rom.name.includes("LUMINARY")) return;
    guard.powerUps++;
    lastSeen.set(this, this.memory.erasable.slice());
  };
  proto.advanceMcts = function (mcts) {
    return watch(this, () => advanceMcts.call(this, mcts));
  };
  proto.runClockOnly = function (seconds) {
    watch(this, () => runClockOnly.call(this, seconds));
  };
  proto.stepInstruction = function () {
    return running ? stepInstruction.call(this) : watch(this, () => stepInstruction.call(this));
  };
  return guard;
}
