import { afterEach, describe, expect, it, vi } from "vitest";
import { AgcAddr, AgcCpu } from "../agc";
import type { DskyKey, GroundMessage, ObservatorySnapshot, SimCommand } from "../contracts";
import { DockingPilot } from "../crew";
import { buildColossusCislunarRom } from "../fsw";
import { SaturnVLvdc } from "../lvdc";
import { quatRotateVec, vecDot, vecNorm, vecNormalize } from "../physics";
import { RadioLink } from "../radio";
import { guardErasable } from "./cmcMemoryGuard.test-helper";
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

  it("notices one in a counter or register cell, and one with no call after it", () => {
    const guard = guardErasable();
    const cpu = new AgcCpu();
    guard.start();
    cpu.setInputCounter(AgcAddr.PIPAZ, 7);
    expect(guard.result().writes).toEqual([]);
    cpu.memory.erasable[AgcAddr.TIME1] = 9;
    expect(guard.result().writes).toEqual(["0o25"]);
  });

  it("notices one made while the computer runs", () => {
    const guard = guardErasable();
    const cpu = new AgcCpu();
    cpu.loadRom(buildColossusCislunarRom());
    let answered = 0;
    cpu.onChannelWrite(() => {
      if (answered++ === 0) cpu.memory.erasable[0o777] = 5;
    });
    guard.start();
    cpu.advanceMcts(20_000);
    expect(answered).toBeGreaterThan(0);
    expect(guard.result().writes).toContain("0o777");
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

describe("a person has the S-IVB in parking orbit", () => {
  afterEach(() => vi.restoreAllMocks());
  const ignited = (s: ObservatorySnapshot) => s.cislunar?.engineIgnited ?? false;
  const RAD = 180 / Math.PI;

  /** In parking orbit, `leadSec` before the PAD's ignition, with the injection PAD in hand. */
  function beforeInjection(leadSec: number) {
    let tIgn = 0;
    alterRadio((m) => {
      if (m.kind === "MANEUVER_PAD" && m.burn === "TLI") tIgn = m.tIgnSec;
      return m;
    });
    const sim = new UnifiedMissionSimulation("ORBIT_INSERT");
    fly(sim, (s) => tIgn > 0 && s.simTimeSec > tIgn - 200, 10_500);
    sim.handleCommand({ type: "SET_AUTO_TIME_SCALE", enabled: false });
    sim.handleCommand({ type: "SET_TIME_SCALE", timeScale: 1 });
    fly(sim, () => false, tIgn - leadSec);
    return { sim, tIgn };
  }
  const key = (sim: UnifiedMissionSimulation, keys: readonly DskyKey[]) => {
    for (const k of keys) {
      sim.handleCommand({ type: "DSKY_KEY", key: k });
      sim.step(0.3);
    }
  };

  it("injects on the CMC, from the numbers the crew keyed", () => {
    const { sim, tIgn } = beforeInjection(30);
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    const lit = fly(sim, ignited, tIgn + 5).snap;
    expect(ignited(lit)).toBe(true);
    expect(lit.agc.dsky.prog).toBe("15");
    const { log } = fly(
      sim,
      (s) => s.events.some((e) => e.title.startsWith("MISSION CONTROL — INJECTION")),
      tIgn + 700
    );
    const missed = /^([\d.]+) m\/s/.exec(log.get("MISSION CONTROL — INJECTION TRACKED") ?? "")?.[1];
    expect(Number(missed)).toBeLessThan(12);
    expect(log.has("SECO-2 — TRANSLUNAR INJECTION")).toBe(true);
  }, 120_000);

  it("misses the injection, and says why, with P15 selected and no data in it", () => {
    const { sim, tIgn } = beforeInjection(1_500);
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    key(sim, ["VERB", "3", "7", "ENTR", "1", "5", "ENTR"]);
    const { log, snap } = fly(sim, ignited, tIgn + 60);
    expect(ignited(snap)).toBe(false);
    expect(log.has("TLI NOT FLOWN — CMC HAD THE S-IVB")).toBe(true);
    expect(log.get("GO FOR TLI — 10-SECOND COUNTDOWN")).toContain("will not relight it");
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });
    expect(ignited(fly(sim, ignited, tIgn + 120).snap)).toBe(false);
  }, 120_000);

  it("keeps turning the ship it turned, once it is off the S-IVB", () => {
    const { sim } = beforeInjection(3_000);
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    sim.handleCommand({ type: "OPERATE_SWITCH", switch: "CSM_LV_SEP" });
    sim.step(1);
    key(sim, ["VERB", "3", "7", "ENTR", "2", "0", "ENTR"]);
    sim.handleCommand({ type: "SET_CONTROL_MODE", mode: "MANUAL_DIRECT" });
    sim.handleCommand({ type: "SET_MANUAL_INPUT", input: { pitchRateCmd: 1 } });
    sim.step(5);
    sim.handleCommand({ type: "SET_MANUAL_INPUT", input: { pitchRateCmd: 0 } });
    sim.step(1);
    const rate = () => vecNorm(sim.getSnapshot().vehicle.angularVelocityBodyRadPerSec) * RAD;
    const before = rate();
    expect(before).toBeGreaterThan(1);
    sim.handleCommand({ type: "SET_TIME_SCALE", timeScale: 100 });
    sim.step(60);
    expect(rate()).toBeCloseTo(before, 1);
  }, 120_000);

  it("shows a parking-orbit attitude loop that has died", () => {
    const noseOffDeg = () => {
      const sim = new UnifiedMissionSimulation("ORBIT_INSERT");
      const { snap } = fly(sim, (s) => s.stage.id === "CISLUNAR_LOI" && s.timeScale > 16, 3_000);
      const { attitude, velocityEnuMps } = fly(sim, () => false, snap.simTimeSec + 900).snap
        .vehicle;
      const nose = quatRotateVec(attitude, [0, 0, 1]);
      return Math.acos(Math.min(1, vecDot(nose, vecNormalize(velocityEnuMps)))) * RAD;
    };
    expect(noseOffDeg()).toBeLessThan(1);
    const real = SaturnVLvdc.prototype.stepOrbit;
    vi.spyOn(SaturnVLvdc.prototype, "stepOrbit").mockImplementation(function (
      this: SaturnVLvdc,
      ...args
    ) {
      return { ...real.apply(this, args), rcsTorqueCmdBodyNm: [0, 0, 0] };
    });
    expect(noseOffDeg()).toBeGreaterThan(5);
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

  it("holds the attitude a person leaves it in", () => {
    const sim = new UnifiedMissionSimulation("TDE_DOCKING");
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    const rate = () => Math.abs(sim.getSnapshot().vehicle.angularVelocityBodyRadPerSec[1]) * 57.3;
    sim.handleCommand({ type: "SET_MANUAL_INPUT", input: { pitchRateCmd: 1 } });
    sim.step(20);
    expect(rate()).toBeGreaterThan(1);
    expect(rate()).toBeLessThan(2.5);
    sim.handleCommand({ type: "SET_MANUAL_INPUT", input: { pitchRateCmd: 0 } });
    sim.step(20);
    expect(rate()).toBeLessThan(0.3);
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
