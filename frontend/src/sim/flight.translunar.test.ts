import { afterEach, describe, expect, it, onTestFinished, vi } from "vitest";
import { AgcCpu } from "../agc";
import type { GroundMessage, ObservatorySnapshot, SimCommand } from "../contracts";
import { DockingPilot } from "../crew";
import { RadioLink } from "../radio";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

/** Every event title seen, and its detail. */
type Log = Map<string, string>;

function fly(
  sim: UnifiedMissionSimulation,
  done: (snap: ObservatorySnapshot) => boolean,
  untilSec: number
): { snap: ObservatorySnapshot; log: Log } {
  const log: Log = new Map();
  let snap = sim.getSnapshot();
  while (snap.simTimeSec < untilSec && !done(snap)) {
    snap = sim.step(snap.timeScale > 16 ? snap.timeScale * 0.25 : 0.5);
    for (const e of snap.events) log.set(e.title, e.detail);
  }
  return { snap, log };
}

/** Change what the radio delivers. */
function alterRadio(change: (message: GroundMessage) => GroundMessage | null): void {
  const real = RadioLink.prototype.receive;
  vi.spyOn(RadioLink.prototype, "receive").mockImplementation(function (this: RadioLink, t, pos) {
    return real.call(this, t, pos).flatMap((sent) => {
      const message = change(sent.message);
      return message ? [{ ...sent, message }] : [];
    });
  });
}

/** Watch Columbia's computer: its memory may change only while it runs, or in a counter cell. */
function guardErasable() {
  const LAST_COUNTER = 0o60;
  const writes = new Set<string>();
  let watching = false;
  let running = 0;
  let loads = 0;
  const lastSeen = new WeakMap<AgcCpu, Uint16Array>(); // Eagle's computer is a second one
  const look = (cpu: AgcCpu): void => {
    const now = cpu.memory.erasable;
    const seen = lastSeen.get(cpu);
    for (let a = LAST_COUNTER + 1; seen && a < now.length; a++) {
      if (now[a] !== seen[a]) writes.add(`0o${a.toString(8)}`);
    }
  };
  // Patched directly: a spy would keep a record of every instruction.
  const proto = AgcCpu.prototype as unknown as Record<string, (...args: unknown[]) => unknown>;
  const patch = (name: string, wrap: (cpu: AgcCpu, run: () => unknown) => unknown): void => {
    const real = proto[name];
    proto[name] = function (this: AgcCpu, ...args: unknown[]) {
      return wrap(this, () => real.apply(this, args));
    };
    onTestFinished(() => {
      proto[name] = real;
    });
  };
  for (const name of [
    "stepInstruction",
    "advanceMcts",
    "pressDskyKey",
    "releaseDskyProceed",
    "runClockOnly",
  ]) {
    patch(name, (cpu, run) => {
      if (!watching || running > 0) return run();
      look(cpu);
      running += 1;
      const result = run();
      running -= 1;
      lastSeen.set(cpu, Uint16Array.from(cpu.memory.erasable));
      return result;
    });
  }
  for (const name of ["loadRom", "reset"]) {
    patch(name, (_cpu, run) => {
      if (watching) loads += 1;
      return run();
    });
  }
  return {
    start: () => {
      watching = true;
    },
    result: () => ({ writes: [...writes], loads }),
  };
}

describe("from the pad to translunar coast", () => {
  afterEach(() => vi.restoreAllMocks());

  it("flies on one computer that nothing outside it writes to", () => {
    const guard = guardErasable();
    const sim = new UnifiedMissionSimulation("FULL_MISSION");
    guard.start();
    const { snap, log } = fly(sim, (s) => s.phase === "TRANSLUNAR_COAST", 11_500);

    expect(guard.result()).toEqual({ writes: [], loads: 0 });
    expect(snap.phase).toBe("TRANSLUNAR_COAST");
    expect(snap.cislunar?.stackConfig).toBe("CSM_LM_DOCKED");
    expect(snap.agc.restartCount).toBe(0);
    expect(snap.agc.dsky.lamps.oprErr).toBe(false);
    for (const title of [
      "TLI TARGET UPLINKED TO LVDC",
      "TLI PAD RECEIVED",
      "SECO-2 — TRANSLUNAR INJECTION",
      "CSM SEPARATION & SLA DEPLOY",
      "LM-5 EAGLE HARD-DOCKED",
      "EAGLE EXTRACTED FROM THE S-IVB",
    ]) {
      expect(log.has(title), title).toBe(true);
    }
    expect(log.get("MISSION CONTROL — INJECTION TRACKED")).toMatch(/^0\.\d m\/s/);
  }, 240_000);
});

describe("the guard on the computer's memory", () => {
  it("notices a write from outside", () => {
    const guard = guardErasable();
    const cpu = new AgcCpu();
    guard.start();
    cpu.runClockOnly(1);
    cpu.memory.erasable[0o600] = 5;
    cpu.runClockOnly(1);
    expect(guard.result().writes).toEqual(["0o600"]);
  });
});

describe("translunar injection is flown from the target the LVDC received", () => {
  afterEach(() => vi.restoreAllMocks());
  const flyInjection = () =>
    fly(
      new UnifiedMissionSimulation("ORBIT_INSERT"),
      (s) => s.events.some((e) => /^MISSION CONTROL — INJECTION|^TLI NOT FLOWN/.test(e.title)),
      10_500
    );

  it("cuts off where a wrong target says", () => {
    alterRadio((m) => (m.kind === "LVDC_INJECTION_COMMAND" ? { ...m, deltaVMps: 2_000 } : m));
    const { snap, log } = flyInjection();
    expect(log.get("GO FOR TLI — 10-SECOND COUNTDOWN")).toContain("2000.0 m/s");
    expect(log.get("MISSION CONTROL — INJECTION TRACKED")).toMatch(/^1\d{3}\.\d m\/s below/);
    expect(snap.cislunar!.s4bPropellantKg).toBeGreaterThan(15_000);
  }, 120_000);

  it("never lights the S-IVB when no target arrives, though the crew has its PAD", () => {
    alterRadio((m) => (m.kind === "LVDC_INJECTION_COMMAND" ? null : m));
    const { snap, log } = flyInjection();
    expect(log.has("TLI PAD RECEIVED")).toBe(true);
    expect(log.has("TLI NOT FLOWN — NO TARGET IN THE LVDC")).toBe(true);
    expect(log.has("TLI IGNITION — S-IVB J-2")).toBe(false);
    expect(snap.phase).toBe("EARTH_ORBIT");
    expect(snap.cislunar!.stackConfig).toBe("SIVB_STACK");
  }, 120_000);

  it("refuses a target whose ignition time has passed", () => {
    alterRadio((m) => (m.kind === "LVDC_INJECTION_COMMAND" ? { ...m, tIgnSec: 100 } : m));
    const { log } = flyInjection();
    expect(log.has("LVDC REFUSED THE TLI TARGET")).toBe(true);
    expect(log.has("TLI IGNITION — S-IVB J-2")).toBe(false);
  }, 120_000);
});

describe("docking is flown by hand", () => {
  afterEach(() => vi.restoreAllMocks());
  const docked = (s: ObservatorySnapshot) => s.cislunar!.lmDocked;

  /** Fly from the approach checkpoint without some of the crew's inputs. */
  function dockWithout(blocked: SimCommand["type"], seconds: number) {
    const real = DockingPilot.prototype.step;
    vi.spyOn(DockingPilot.prototype, "step").mockImplementation(function (
      this: DockingPilot,
      seen
    ) {
      return real.call(this, seen).filter((action) => action.type !== blocked);
    });
    const sim = new UnifiedMissionSimulation("TDE_DOCKING");
    return fly(sim, () => false, sim.getSnapshot().simTimeSec + seconds);
  }

  it("does not happen without the translation controller", () => {
    const { snap, log } = dockWithout("SET_TRANSLATION", 400);
    expect(docked(snap)).toBe(false);
    expect(log.has("LM-5 EAGLE HARD-DOCKED")).toBe(false);
  }, 60_000);

  it("leaves Eagle in the S-IVB until the crew throws the switch", () => {
    const { snap } = dockWithout("OPERATE_SWITCH", 200);
    expect(docked(snap)).toBe(true);
    expect(snap.cislunar!.stackConfig).toBe("CSM_FREE_TDE");
  }, 60_000);

  it("can be flown by a person at the controls", () => {
    const sim = new UnifiedMissionSimulation("TDE_DOCKING");
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    const start = sim.getSnapshot().simTimeSec;
    sim.handleCommand({ type: "SET_TRANSLATION", translation: [0, 0, 1] });
    sim.step(3);
    sim.handleCommand({ type: "SET_TRANSLATION", translation: [0, 0, 0] });
    expect(docked(fly(sim, docked, start + 120).snap)).toBe(true);
    sim.handleCommand({ type: "OPERATE_SWITCH", switch: "SIVB_LM_SEP" });
    expect(sim.step(1).cislunar!.stackConfig).toBe("CSM_LM_DOCKED");
  }, 60_000);

  it("fails visibly when the approach is too fast", () => {
    const sim = new UnifiedMissionSimulation("TDE_DOCKING");
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    const start = sim.getSnapshot().simTimeSec;
    sim.handleCommand({ type: "SET_TRANSLATION", translation: [0, 0, 1] });
    const bounced = (s: ObservatorySnapshot) =>
      s.events.some((e) => e.title.startsWith("NO CAPTURE"));
    const { snap } = fly(sim, bounced, start + 60);
    expect(bounced(snap)).toBe(true);
    expect(docked(snap)).toBe(false);
  }, 60_000);
});
