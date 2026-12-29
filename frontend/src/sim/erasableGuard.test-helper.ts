/** Catches anything but the AGC's own instructions and hardware inputs changing its erasable. */

import type { AgcCpu } from "../agc";

const HARDWARE = [
  "stepInstruction",
  "advanceMcts",
  "runClockOnly",
  "setInputCounter",
  "pulseInputCounter",
  "setExternalChannel",
  "requestInterrupt",
  "injectCycleSteal",
  "pressDskyKey",
  "releaseDskyProceed",
] as const;

/**
 * Compare erasable memory on every entry to the CPU with how the CPU last left it. Returns the
 * addresses written behind its back, and how often the program was loaded again.
 */
export function guardErasable(cpu: AgcCpu): {
  readonly writes: ReadonlySet<number>;
  reloads(): number;
} {
  const { memory } = cpu;
  const writes = new Set<number>();
  let left = Uint16Array.from(memory.erasable);
  let depth = 0;
  let reloads = 0;
  const target = cpu as unknown as Record<string, (...args: unknown[]) => unknown>;
  for (const name of HARDWARE) {
    const real = target[name].bind(cpu);
    target[name] = (...args) => {
      if (depth === 0) {
        for (let i = 0; i < left.length; i++) if (memory.erasable[i] !== left[i]) writes.add(i);
      }
      depth++;
      try {
        return real(...args);
      } finally {
        depth--;
        if (depth === 0) left = Uint16Array.from(memory.erasable);
      }
    };
  }
  const load = target.loadRom.bind(cpu);
  target.loadRom = (...args) => {
    reloads++;
    return load(...args);
  };
  return { writes, reloads: () => reloads };
}
