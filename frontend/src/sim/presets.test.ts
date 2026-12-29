import { describe, expect, it } from "vitest";
import { STAGE_DESCRIPTORS, type SimScenarioPreset } from "../contracts";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

const PRESETS = Object.values(STAGE_DESCRIPTORS).flatMap(
  (stage) => stage.presets as readonly SimScenarioPreset[]
);

/** A few steps in AUTO, then in MANUAL with a stick over, each at high warp. */
function fly(sim: UnifiedMissionSimulation): void {
  for (const mode of ["AUTO", "MANUAL"] as const) {
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode });
    if (mode === "MANUAL") {
      const input = { rollRateCmd: 0.5, pitchRateCmd: 0, yawRateCmd: 0 };
      sim.handleCommand({ type: "SET_MANUAL_INPUT", input });
    }
    for (const timeScale of [64, 4_096]) {
      let snap = sim.handleCommand({ type: "SET_TIME_SCALE", timeScale });
      for (let i = 0; i < 3; i++) snap = sim.step(Math.min(1, snap.timeScale * 0.02));
      expect(snap.vehicle.positionEnuM.every(Number.isFinite)).toBe(true);
    }
  }
}

describe("every preset", () => {
  it("covers every stage", () => {
    expect(PRESETS.length).toBeGreaterThan(20);
    expect(new Set(PRESETS).size).toBe(PRESETS.length);
  });

  it.each(PRESETS)(
    "%s loads and flies on, in AUTO and in MANUAL",
    (preset) => {
      fly(new UnifiedMissionSimulation(preset));
    },
    30_000
  );

  // A new simulation each time: one that has flown other legs already has state to fall back on
  it.each(PRESETS)(
    "%s does so when loaded from the launch pad",
    (preset) => {
      const sim = new UnifiedMissionSimulation("FULL_MISSION");
      sim.handleCommand({ type: "LOAD_PRESET", preset });
      fly(sim);
    },
    30_000
  );
});
