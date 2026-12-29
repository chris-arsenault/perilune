import { describe, expect, it } from "vitest";
import { DEG_TO_RAD, LM_ASCENT_SPEC, MOON_RADIUS } from "../contracts";
import {
  APS_FIXED_THRUST_N,
  APS_ISP_VAC_SEC,
  APS_MASS_FLOW_KG_S,
  computeApsForceAndTorque,
  computeLmAscentMassProperties,
  stepApsEngine,
} from "./ascentPhysics";
import { isLunarLosClear } from "./rendezvousGeometry";
import { vecDistance, vecNorm } from "./vecMath";

describe("the ascent stage", () => {
  it("models authentic Grumman Ascent Stage mass, CG shift, and fixed non-gimbaled RS-18 APS", () => {
    expect(APS_FIXED_THRUST_N).toBe(15_570);
    expect(APS_ISP_VAC_SEC).toBe(311);
    expect(APS_MASS_FLOW_KG_S).toBeCloseTo(5.1051, 3);

    const preStageMass = computeLmAscentMassProperties(2_319, 245, false, true, 350);
    const postStageMass = computeLmAscentMassProperties(2_319, 245, true, true, 350);
    expect(preStageMass.totalMassKg - postStageMass.totalMassKg).toBeCloseTo(
      LM_ASCENT_SPEC.descentStageLeftBehindDryMassKg + 350,
      4
    );
    expect(postStageMass.dryMassKg).toBe(2_360);
    expect(postStageMass.totalMassKg).toBeCloseTo(2_360 + 2_319 + 245, 4);

    // CG shifts cleanly as APS propellant burns from full (2,319 kg) to reserve (140 kg)
    const emptyApsMass = computeLmAscentMassProperties(140, 210, true, true, 0);
    expect(vecDistance(postStageMass.cgBodyM, emptyApsMass.cgBodyM)).toBeGreaterThan(0.01);

    // Fixed RS-18 APS produces constant 15,570 N along +Z and non-zero CG-offset torque
    let aps = stepApsEngine(
      {
        armed: true,
        ignited: false,
        thrustFraction: 0,
        thrustN: 0,
        massFlowKgPerSec: 0,
        ispSec: 311,
        chamberTempK: 290,
      },
      true,
      true,
      2_319,
      1.0
    );
    expect(aps.ignited).toBe(true);
    expect(aps.thrustN).toBeCloseTo(15_570, 0);
    const ft = computeApsForceAndTorque(aps, postStageMass.cgBodyM);
    expect(ft.forceBodyN[0]).toBe(0);
    expect(ft.forceBodyN[1]).toBe(0);
    expect(ft.forceBodyN[2]).toBeCloseTo(15_570, 0);
    // Authentic CG offset produces pitch/roll disturbance torque compensated by RCS
    expect(vecNorm(ft.torqueBodyNm)).toBeGreaterThan(50);
    expect(vecNorm(ft.torqueBodyNm)).toBeLessThan(800);

    // Depleting APS propellant cleanly cuts off thrust
    aps = stepApsEngine(aps, true, true, 0, 1.0);
    expect(aps.ignited).toBe(false);
    expect(aps.thrustN).toBe(0);
  });
});

describe("line of sight past the Moon", () => {
  const rLow = MOON_RADIUS - 500;
  const rCsm = MOON_RADIUS + 110_000;

  it("is clear overhead, even from ground below the datum", () => {
    expect(isLunarLosClear([rLow, 0, 0], [rCsm, 0, 0])).toBe(true);
    expect(isLunarLosClear([rLow, 0, 0], [rLow, 0, 0])).toBe(true);
  });

  it("is blocked beyond the horizon", () => {
    const at = (deg: number): [number, number, number] => [
      rCsm * Math.cos(deg * DEG_TO_RAD),
      rCsm * Math.sin(deg * DEG_TO_RAD),
      0,
    ];
    expect(isLunarLosClear([rLow, 0, 0], at(40))).toBe(false);
    expect(isLunarLosClear([rLow, 0, 0], at(180))).toBe(false);
  });
});
