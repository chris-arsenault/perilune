import { onTestFinished } from "vitest";
import { AgcCpu } from "../agc";

/** Ways the hardware outside a computer moves it on, or feeds its counters. */
const DOORS = [
  "stepInstruction",
  "advanceMcts",
  "pressDskyKey",
  "releaseDskyProceed",
  "runClockOnly",
  "setInputCounter",
  "pulseInputCounter",
];

/**
 * Watch every flight computer made from here on: its memory may change only through the calls
 * above. Anything else that writes to it is caught at the next call or by `result`, and a write
 * by the hardware that answers an output channel, while the computer runs, is caught as it ends.
 */
export function guardErasable() {
  const writes = new Set<string>();
  const lastSeen = new Map<AgcCpu, Uint16Array>(); // Eagle's computer is a second one
  let watching = false;
  let running = 0;
  let loads = 0;

  const compare = (before: Uint16Array, now: Uint16Array): void => {
    for (let a = 0; a < now.length; a++) {
      if (now[a] !== before[a]) writes.add(`0o${a.toString(8)}`);
    }
  };
  const remember = (cpu: AgcCpu): void => {
    const copy = lastSeen.get(cpu);
    if (copy) copy.set(cpu.memory.erasable);
    else lastSeen.set(cpu, Uint16Array.from(cpu.memory.erasable));
  };

  // Patched directly: a spy would keep a record of every instruction.
  const proto = AgcCpu.prototype as unknown as Record<string, (...args: unknown[]) => unknown>;
  const patch = (
    name: string,
    wrap: (cpu: AgcCpu, run: (...args: unknown[]) => unknown, args: unknown[]) => unknown
  ): void => {
    const real = proto[name];
    proto[name] = function (this: AgcCpu, ...args: unknown[]) {
      return wrap(this, (...given) => real.apply(this, given), args);
    };
    onTestFinished(() => {
      proto[name] = real;
    });
  };
  for (const name of DOORS) {
    patch(name, (cpu, run, args) => {
      if (!watching || running > 0) return run(...args);
      const seen = lastSeen.get(cpu);
      if (seen) compare(seen, cpu.memory.erasable);
      running += 1;
      const result = run(...args);
      running -= 1;
      remember(cpu);
      return result;
    });
  }
  patch("onChannelWrite", (cpu, run, [listener]) => {
    const answer = listener as (...args: unknown[]) => void;
    return run((...args: unknown[]) => {
      if (!watching) return answer(...args);
      const before = Uint16Array.from(cpu.memory.erasable);
      answer(...args);
      compare(before, cpu.memory.erasable);
    });
  });
  for (const name of ["loadRom", "reset"]) {
    patch(name, (_cpu, run, args) => {
      if (watching) loads += 1;
      return run(...args);
    });
  }
  const result = () => {
    for (const [cpu, seen] of lastSeen) compare(seen, cpu.memory.erasable);
    return { writes: [...writes], loads };
  };
  return {
    start: () => {
      watching = true;
    },
    result,
    /** The result, and an end to watching. */
    stop: () => {
      const found = result();
      watching = false;
      return found;
    },
  };
}
