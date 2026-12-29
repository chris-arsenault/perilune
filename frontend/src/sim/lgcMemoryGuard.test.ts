import { describe, expect, it, onTestFinished } from "vitest";
import { AgcAddr } from "../agc";
import { FSW_ERASABLE } from "../fsw";
import { columbiaAt, FLIGHT_PLAN } from "../mission-control";
import { LgcBench } from "./lgcBench.test-helper";
import { guardCmcMemory, guardLgcMemory } from "./memoryGuard.test-helper";

const RUN_MCT = 50_000;

function guarded() {
  const guard = guardLgcMemory();
  onTestFinished(() => guard.remove());
  const { cpu } = new LgcBench(columbiaAt, 367_000, FLIGHT_PLAN.landingSec);
  expect(guard.powerUps).toBe(1);
  cpu.advanceMcts(RUN_MCT);
  guard.outsideWrites.clear();
  return { guard, cpu };
}

describe("the guard on the LGC's memory", () => {
  it("accepts the program's own writes and the sensors' counters", () => {
    const { guard, cpu } = guarded();
    cpu.pulseInputCounter(AgcAddr.PIPAX, 5);
    cpu.setInputCounter(AgcAddr.CDUX, 123);
    cpu.advanceMcts(RUN_MCT);
    cpu.runClockOnly(3);
    cpu.advanceMcts(RUN_MCT);
    expect([...guard.outsideWrites]).toEqual([]);
  });

  it("sees a write between runs", () => {
    const { guard, cpu } = guarded();
    cpu.memory.erasable[FSW_ERASABLE.VG_HI] ^= 1;
    cpu.advanceMcts(RUN_MCT);
    expect([...guard.outsideWrites]).toEqual([FSW_ERASABLE.VG_HI.toString(8)]);
  });

  it("sees a write made while the computer runs, from a channel listener", () => {
    const { guard, cpu } = guarded();
    let writes = 0;
    cpu.onChannelWrite(() => {
      if (writes++ === 0) cpu.memory.erasable[FSW_ERASABLE.VG_HI] ^= 1;
    });
    cpu.advanceMcts(10 * RUN_MCT);
    expect(writes).toBeGreaterThan(0);
    expect(guard.outsideWrites).toContain(FSW_ERASABLE.VG_HI.toString(8));
  });

  it.each([AgcAddr.PIPAX, AgcAddr.CDUX, AgcAddr.TIME2])(
    "sees a counter written directly: %i",
    (counter) => {
      const { guard, cpu } = guarded();
      cpu.memory.erasable[counter] ^= 1;
      cpu.advanceMcts(RUN_MCT);
      expect(guard.outsideWrites).toContain(counter.toString(8));
    }
  );

  it("sees a counter written directly just before a permitted input", () => {
    const { guard, cpu } = guarded();
    cpu.memory.erasable[AgcAddr.PIPAX] ^= 1;
    cpu.pulseInputCounter(AgcAddr.PIPAX, 5);
    cpu.memory.erasable[AgcAddr.CDUX] ^= 1;
    cpu.setInputCounter(AgcAddr.CDUX, 123);
    cpu.advanceMcts(RUN_MCT);
    expect(guard.outsideWrites).toContain(AgcAddr.PIPAX.toString(8));
    expect(guard.outsideWrites).toContain(AgcAddr.CDUX.toString(8));
  });

  it("sees an accelerometer counter set to a value instead of pulsed", () => {
    const { guard, cpu } = guarded();
    cpu.setInputCounter(AgcAddr.PIPAX, 7);
    expect(guard.outsideWrites).toContain(AgcAddr.PIPAX.toString(8));
  });

  it("lets the computer stop early when a guard on Columbia's is in place too", () => {
    const { cpu } = guarded();
    const other = guardCmcMemory();
    onTestFinished(() => other.remove());
    const from = cpu.getCycles();
    cpu.advanceMcts(RUN_MCT, () => true);
    expect(cpu.getCycles() - from).toBeLessThan(RUN_MCT);
  });
});
