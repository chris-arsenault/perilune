import { describe, expect, it } from "vitest";
import type { SimScenarioPreset } from "../contracts";
import { createPresetInitialState, IDLE_ACTUATOR_COMMAND, LmPhysicsEngine } from "./lmPhysics";
import { LM5_PDI_TOTAL_MASS_KG } from "./massProperties";
import { vecNorm } from "./vecMath";

describe("lmPhysics — integrated 6-DOF Apollo 11 scenarios & RK4 stability", () => {
  it("initializes all 5 Apollo 11 scenario presets with authentic altitudes, speeds, and masses", () => {
    const pdiEngine = new LmPhysicsEngine("PDI_FULL");
    const pdi = pdiEngine.getSnapshot();
    expect(pdi.altitudeM).toBeCloseTo(15_240, 0);
    expect(pdi.horizontalSpeedMps).toBeCloseTo(1_695, 1);
    expect(pdi.mass.totalMassKg).toBeCloseTo(LM5_PDI_TOTAL_MASS_KG, 1);
    expect(pdi.downrangeToTargetM).toBeGreaterThan(450_000);
    expect(pdi.missionTimeSec).toBe(0);

    const presets: readonly {
      id: SimScenarioPreset;
      altRange: readonly [number, number];
      speedRange: readonly [number, number];
    }[] = [
      { id: "ALARM_1202", altRange: [9_500, 11_000], speedRange: [850, 980] },
      { id: "HIGH_GATE_P64", altRange: [2_100, 2_500], speedRange: [130, 180] },
      { id: "LOW_GATE_P66", altRange: [130, 175], speedRange: [15, 30] },
      { id: "FINAL_HOVER", altRange: [35, 45], speedRange: [2, 8] },
    ];

    for (const p of presets) {
      const init = createPresetInitialState(p.id);
      const engine = new LmPhysicsEngine(init);
      const snap = engine.getSnapshot();
      expect(snap.altitudeM).toBeGreaterThanOrEqual(p.altRange[0]);
      expect(snap.altitudeM).toBeLessThanOrEqual(p.altRange[1]);
      expect(snap.horizontalSpeedMps).toBeGreaterThanOrEqual(p.speedRange[0]);
      expect(snap.horizontalSpeedMps).toBeLessThanOrEqual(p.speedRange[1]);
      expect(snap.touchdownStatus).toBe("IN_FLIGHT");
      // Quaternion stays unit length
      expect(
        Math.hypot(snap.attitude[0], snap.attitude[1], snap.attitude[2], snap.attitude[3])
      ).toBeCloseTo(1, 10);
    }
  });

  it("propagates powered braking from PDI_FULL cleanly with propellant consumption and zero NaNs", () => {
    const engine = new LmPhysicsEngine("PDI_FULL");
    const s0 = engine.getSnapshot();

    // Burn at 100% FTP for 10 seconds
    for (let i = 0; i < 200; i++) {
      engine.step(0.05, {
        ...IDLE_ACTUATOR_COMMAND,
        dpsIgnited: true,
        dpsThrottleCmd: 1.0,
        radarAntennaPos: 1,
      });
    }

    const s1 = engine.getSnapshot();
    expect(s1.missionTimeSec).toBeCloseTo(10, 8);
    // Retrograde burn must reduce horizontal speed and consume ~140-150 kg of DPS propellant
    expect(s1.horizontalSpeedMps).toBeLessThan(s0.horizontalSpeedMps - 20);
    expect(s0.propellant.dpsPropellantTotalKg - s1.propellant.dpsPropellantTotalKg).toBeGreaterThan(
      130
    );
    expect(s1.mass.totalMassKg).toBeLessThan(s0.mass.totalMassKg - 130);
    // PIPA must have accumulated positive Z pulses from DPS thrust
    expect(s1.imu.pipaPulsesTotal[2]).toBeGreaterThan(400);
    // All state numbers finite
    expect(Number.isFinite(vecNorm(s1.positionEnuM))).toBe(true);
    expect(Number.isFinite(vecNorm(s1.velocityEnuMps))).toBe(true);
    expect(Number.isFinite(vecNorm(s1.angularVelocityBodyRadPerSec))).toBe(true);
  });

  it("supports live perturbation toggles and hover radar lock in FINAL_HOVER", () => {
    const engine = new LmPhysicsEngine("FINAL_HOVER", { radarNoise: false });
    const res = engine.step(0.05, {
      ...IDLE_ACTUATOR_COMMAND,
      dpsIgnited: true,
      dpsThrottleCmd: 0.27,
      radarPowered: true,
      radarAntennaPos: 2,
    });

    expect(res.radar.dataGood).toBe(true);
    expect(res.radar.altitudeM).not.toBeNull();
    expect(res.radar.velocityBodyMps).not.toBeNull();

    engine.setPerturbations({ cgShiftWithBurn: false, sloshDamping: false });
    const afterToggle = engine.getSnapshot();
    expect(afterToggle.mass.cgBodyM[0]).toBe(0);
    expect(afterToggle.mass.cgBodyM[1]).toBe(0);
  });

  it("resets deterministic radar noise RNG on loadPreset / resetFromInitialCondition", () => {
    const engine = new LmPhysicsEngine("FINAL_HOVER", { radarNoise: true }, 0x19690720);
    const run1 = engine.step(0.05, {
      ...IDLE_ACTUATOR_COMMAND,
      dpsIgnited: true,
      dpsThrottleCmd: 0.27,
    });

    engine.loadPreset("FINAL_HOVER");
    const run2 = engine.step(0.05, {
      ...IDLE_ACTUATOR_COMMAND,
      dpsIgnited: true,
      dpsThrottleCmd: 0.27,
    });

    expect(run2.radar.altitudeM).toBe(run1.radar.altitudeM);
    expect(run2.radar.velocityBodyMps).toEqual(run1.radar.velocityBodyMps);
  });
});
