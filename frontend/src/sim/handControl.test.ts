import { describe, expect, it } from "vitest";
import type { DskyKey, ManualControlInput, Quat, SimScenarioPreset } from "../contracts";
import { START_PTC_KEYS } from "../crew";
import { dockingProgram } from "../ui/dockingProgram";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

const DEG = 180 / Math.PI;

const turnDeg = (a: Quat, b: Quat): number =>
  2 * DEG * Math.acos(Math.min(1, Math.abs(a.reduce((sum, x, i) => sum + x * b[i], 0))));

/** Take over a preset by hand, in whatever mode MANUAL gives. */
function byHand(preset: SimScenarioPreset, ...keys: DskyKey[]): UnifiedMissionSimulation {
  const sim = new UnifiedMissionSimulation(preset);
  sim.handleCommand({ type: "SET_AUTO_TIME_SCALE", enabled: false });
  sim.handleCommand({ type: "SET_TIME_SCALE", timeScale: 1 });
  sim.step(1);
  sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
  for (const key of keys) {
    sim.handleCommand({ type: "DSKY_KEY", key });
    sim.step(0.3);
  }
  return sim;
}

const push = (sim: UnifiedMissionSimulation, input: Partial<ManualControlInput>) =>
  sim.handleCommand({ type: "SET_MANUAL_INPUT", input });

const rateDegPerSec = (sim: UnifiedMissionSimulation) =>
  sim.getSnapshot().vehicle.angularVelocityBodyRadPerSec.map((w) => w * DEG);

describe("Columbia's stick in MANUAL", { timeout: 30_000 }, () => {
  it.each<[string, SimScenarioPreset, DskyKey[], string]>([
    ["P00 in its PTC roll", "TRANSLUNAR_COAST", [], "00"],
    ["P30", "TRANSLUNAR_COAST", ["VERB", "3", "7", "ENTR", "3", "0", "ENTR"], "30"],
  ])("sets a rate in %s, and the ship holds where it is let go", (_, preset, keys, prog) => {
    const sim = byHand(preset, ...keys);
    const start = sim.step(0.5);
    expect(start.controlMode).toBe("PGNS_ATT_HOLD");
    expect(start.agc.dsky.prog).toBe(prog);

    push(sim, { pitchRateCmd: 1 });
    const turned = sim.step(8);
    expect(rateDegPerSec(sim)[1]).toBeGreaterThan(0.4);
    expect(turnDeg(start.vehicle.attitude, turned.vehicle.attitude)).toBeGreaterThan(2);

    push(sim, { pitchRateCmd: 0 });
    const held = sim.step(20);
    const later = sim.step(60);
    expect(Math.max(...rateDegPerSec(sim).map(Math.abs))).toBeLessThan(0.3);
    expect(turnDeg(held.vehicle.attitude, later.vehicle.attitude)).toBeLessThan(5);
  });

  it.each(["20", "30"])(
    "turns the ship about its own axes in P%s, however far it has rolled",
    (prog) => {
      const sim = byHand(
        "TRANSLUNAR_COAST",
        "VERB",
        "3",
        "7",
        "ENTR",
        prog[0] as DskyKey,
        "0",
        "ENTR"
      );
      push(sim, { rollRateCmd: 1 });
      sim.step(60); // Rolled about 100 degrees: the gimbals of pitch and yaw have changed places
      push(sim, { rollRateCmd: 0 });
      sim.step(20);
      expect(sim.getSnapshot().agc.dsky.prog).toBe(prog);
      push(sim, { pitchRateCmd: 1 });
      sim.step(20);
      const [yaw, pitch, roll] = rateDegPerSec(sim);
      expect(pitch).toBeGreaterThan(1.2);
      expect(Math.abs(yaw)).toBeLessThan(0.25);
      expect(Math.abs(roll)).toBeLessThan(0.25);
      push(sim, { pitchRateCmd: 0, yawRateCmd: 1 });
      sim.step(30);
      const after = rateDegPerSec(sim);
      expect(after[0]).toBeGreaterThan(1.2);
      expect(Math.abs(after[1])).toBeLessThan(0.25);
      push(sim, { yawRateCmd: 0 });
      sim.step(40);
      expect(Math.max(...rateDegPerSec(sim).map(Math.abs))).toBeLessThan(0.3);
    }
  );

  it.each<SimScenarioPreset>(["TRANSLUNAR_COAST", "LOI_BURN"])(
    "leaves the CMC to stop the turn when AUTO comes back in P00 of %s",
    (preset) => {
      const sim = byHand(preset);
      push(sim, { pitchRateCmd: 1 });
      sim.step(12);
      push(sim, { pitchRateCmd: 0 });
      // LOI-1 is due in one of these. The crew would key it in again, and P40 turn the ship.
      (sim as unknown as { keyedBurn: null }).keyedBurn = null;
      sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });
      expect(rateDegPerSec(sim)[1]).toBeGreaterThan(1);
      const held = sim.step(60);
      expect(held.agc.dsky.prog).toBe("00");
      const later = sim.step(60);
      expect(Math.max(...rateDegPerSec(sim).map(Math.abs))).toBeLessThan(0.15);
      expect(turnDeg(held.vehicle.attitude, later.vehicle.attitude)).toBeLessThan(2);
      expect(later.cislunar!.ptcRollActive).toBe(false);
    }
  );

  it("holds the attitude it is left in after a turn on direct jets, not the one before it", () => {
    const sim = byHand("LOI_BURN");
    (sim as unknown as { keyedBurn: null }).keyedBurn = null;
    // Hold here first, on the program's own account
    sim.handleCommand({ type: "SET_CONTROL_MODE", mode: "PGNS_AUTO" });
    const start = sim.step(5).vehicle.attitude;
    sim.handleCommand({ type: "SET_CONTROL_MODE", mode: "MANUAL_DIRECT" });
    push(sim, { pitchRateCmd: 1 });
    sim.step(10);
    push(sim, { pitchRateCmd: 0 });
    const left = sim.step(30).vehicle.attitude;
    expect(turnDeg(start, left)).toBeGreaterThan(20);
    sim.handleCommand({ type: "SET_CONTROL_MODE", mode: "PGNS_AUTO" });
    const held = sim.step(90);
    expect(held.agc.dsky.prog).toBe("00");
    expect(turnDeg(left, held.vehicle.attitude)).toBeLessThan(10);
    expect(turnDeg(held.vehicle.attitude, sim.step(30).vehicle.attitude)).toBeLessThan(2);
  });

  it("does not let a long step stop the turn, and PTC comes back when it is keyed", () => {
    const sim = byHand("TRANSLUNAR_COAST");
    push(sim, { pitchRateCmd: 1 });
    sim.step(12);
    push(sim, { pitchRateCmd: 0 });
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });
    const before = sim.getSnapshot();
    sim.handleCommand({ type: "SET_TIME_SCALE", timeScale: 4_096 });
    sim.step(4);
    expect(rateDegPerSec(sim)[1]).toBeGreaterThan(0.4);
    const stopped = sim.step(600);
    expect(
      before.cislunar!.smRcsPropellantKg - stopped.cislunar!.smRcsPropellantKg
    ).toBeGreaterThan(2);
    expect(Math.max(...rateDegPerSec(sim).map(Math.abs))).toBeLessThan(0.15);

    sim.handleCommand({ type: "SET_TIME_SCALE", timeScale: 1 });
    for (const key of START_PTC_KEYS) {
      sim.handleCommand({ type: "DSKY_KEY", key });
      sim.step(0.3);
    }
    sim.step(20);
    sim.handleCommand({ type: "SET_TIME_SCALE", timeScale: 4_096 });
    const rolling = sim.step(600);
    expect(rolling.cislunar!.ptcRollActive).toBe(true);
    expect(rateDegPerSec(sim)[2]).toBeGreaterThan(0.2);
  });

  it("turns the S-IVB's thrust in P15, and P15 burns on from there", () => {
    const attitudeAfter = (pitchRateCmd: number) => {
      const sim = byHand("TLI_BURN");
      push(sim, { pitchRateCmd });
      sim.step(5);
      push(sim, { pitchRateCmd: 0 });
      const snap = sim.step(15);
      expect(snap.cislunar!.engineIgnited).toBe(true);
      expect(Math.max(...rateDegPerSec(sim).map(Math.abs))).toBeLessThan(0.3);
      return snap.vehicle.attitude;
    };
    const turned = turnDeg(attitudeAfter(0), attitudeAfter(1));
    expect(turned).toBeGreaterThan(3);
    expect(turned).toBeLessThan(9);
  });

  it("brings an automatic time warp down to real time while it is off centre", () => {
    const sim = new UnifiedMissionSimulation("TRANSLUNAR_COAST");
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    for (let i = 0; i < 40 && sim.getSnapshot().timeScale <= 16; i++) sim.step(5);
    expect(sim.getSnapshot().timeScale).toBeGreaterThan(16);
    push(sim, { pitchRateCmd: 1 });
    sim.step(1);
    expect(sim.step(1).timeScale).toBe(1);
  });
});

describe("the docking controls", { timeout: 30_000 }, () => {
  it("are offered from the end of injection until Eagle is out, and not before or after", () => {
    expect(dockingProgram(null)).toBeUndefined();
    for (const preset of ["TLI_FULL", "TLI_BURN", "TRANSLUNAR_COAST"] as const) {
      const sim = new UnifiedMissionSimulation(preset);
      expect(dockingProgram(sim.step(0.5)), preset).toBeUndefined();
    }
    const docking = new UnifiedMissionSimulation("TDE_DOCKING");
    let snap = docking.step(0.5);
    expect(dockingProgram(snap)).toBe("20");
    for (let i = 0; i < 1_000 && snap.cislunar?.stackConfig !== "CSM_LM_DOCKED"; i++) {
      snap = docking.step(0.5);
      if (snap.cislunar?.stackConfig === "CSM_FREE_TDE") {
        expect(dockingProgram(snap)).toBeDefined();
      }
    }
    expect(snap.cislunar?.stackConfig).toBe("CSM_LM_DOCKED");
    expect(dockingProgram(docking.step(0.5))).toBeUndefined();
  });
});

describe("MANUAL -> AUTO out-of-alignment notice", () => {
  it("logs AUTO RESUMED OUT OF ALIGNMENT when resuming AUTO off-program without crashing", () => {
    const sim = byHand("TRANSLUNAR_COAST", "VERB", "3", "7", "ENTR", "3", "0", "ENTR");
    expect(sim.getSnapshot().agc.dsky.prog).toBe("30");
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });
    const snap = sim.step(1);
    const notice = snap.events.find((e) => e.title === "AUTO RESUMED OUT OF ALIGNMENT");
    expect(notice).toBeDefined();
    expect(notice?.severity).toBe("warn");
    expect(notice?.detail).toContain("P30");
  });
});
