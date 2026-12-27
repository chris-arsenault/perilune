import { describe, expect, it } from "vitest";
import { IDENTITY_QUAT, ZERO_VEC3 } from "../contracts";
import { IDLE_ACTUATOR_COMMAND, LmPhysicsEngine } from "./lmPhysics";
import {
  buildInertiaAndInverse,
  computeLmMassProperties,
  computeSloshDerivative,
  computeSloshTorqueBody,
  LM5_DPS_FUEL_INITIAL_KG,
  LM5_DPS_OXIDIZER_INITIAL_KG,
  LM5_PDI_TOTAL_MASS_KG,
  LM5_RCS_PROP_INITIAL_KG,
} from "./massProperties";
import {
  computeDpsForceAndTorque,
  createInitialDpsState,
  DPS_NOZZLE_PIVOT_BODY_M,
  RCS_COUPLE_MASKS,
} from "./propulsion";
import { mat3Mul } from "./vecMath";

describe("massProperties — LM-5 Eagle component mass, CG shift, 3x3 inertia & slosh", () => {
  it("matches real Apollo 11 LM-5 PDI mass (~15,095 kg) and shifts CG upward & reduces inertia on burn", () => {
    const pdi = computeLmMassProperties(
      LM5_DPS_FUEL_INITIAL_KG,
      LM5_DPS_OXIDIZER_INITIAL_KG,
      LM5_RCS_PROP_INITIAL_KG,
      true
    );
    expect(pdi.totalMassKg).toBeCloseTo(LM5_PDI_TOTAL_MASS_KG, 6);
    expect(pdi.totalMassKg).toBeCloseTo(15_095, 1);

    // Near touchdown: ~92% of DPS propellant burned (e.g., 650 kg remaining)
    const landing = computeLmMassProperties(250, 400, 230, true);
    expect(landing.totalMassKg).toBeLessThan(pdi.totalMassKg - 7_500);

    // Burning heavy lower Descent Stage tanks shifts overall vehicle CG significantly UPWARD (+Z)
    expect(landing.cgBodyM[2]).toBeGreaterThan(pdi.cgBodyM[2] + 0.5);

    // All principal moments of inertia strictly decrease as fuel burns away
    expect(landing.inertiaDiagKgM2[0]).toBeLessThan(pdi.inertiaDiagKgM2[0]);
    expect(landing.inertiaDiagKgM2[1]).toBeLessThan(pdi.inertiaDiagKgM2[1]);
    expect(landing.inertiaDiagKgM2[2]).toBeLessThan(pdi.inertiaDiagKgM2[2]);

    // Full 3x3 inertia matrix including off-diagonal products is invertible
    const { inertia, invInertia } = buildInertiaAndInverse(landing);
    const id = mat3Mul(inertia, invInertia);
    expect(id[0]).toBeCloseTo(1, 12);
    expect(id[4]).toBeCloseTo(1, 12);
    expect(id[8]).toBeCloseTo(1, 12);
    expect(Math.abs(landing.inertiaProductsKgM2[0])).toBeGreaterThan(1);
    expect(Math.abs(landing.inertiaProductsKgM2[1])).toBeGreaterThan(10);
  });

  it("models realistic ~2-4 cm lateral CG asymmetry that generates DPS thrust-offset torque", () => {
    const landing = computeLmMassProperties(250, 400, 230, true);
    const lateralOffsetM = Math.hypot(landing.cgBodyM[0], landing.cgBodyM[1]);
    expect(lateralOffsetM).toBeGreaterThan(0.015);
    expect(lateralOffsetM).toBeLessThan(0.06);

    // Centered DPS at full thrust produces real non-zero disturbance torque from lateral CG offset
    const dps = createInitialDpsState(true, 1.0);
    const { torqueBodyNm } = computeDpsForceAndTorque(dps, landing.cgBodyM);
    expect(Math.hypot(torqueBodyNm[0], torqueBodyNm[1])).toBeGreaterThan(500);

    // Aiming slow trim gimbal toward CG nulls the thrust-offset torque!
    const dz = landing.cgBodyM[2] - DPS_NOZZLE_PIVOT_BODY_M[2];
    const trimPitch = Math.atan2(landing.cgBodyM[0], dz);
    const trimRoll = Math.atan2(-landing.cgBodyM[1], Math.hypot(landing.cgBodyM[0], dz));
    const trimmed = computeDpsForceAndTorque(
      { thrustN: dps.thrustN, gimbalPitchRad: trimPitch, gimbalRollRad: trimRoll },
      landing.cgBodyM
    );
    expect(Math.hypot(trimmed.torqueBodyNm[0], trimmed.torqueBodyNm[1])).toBeLessThan(1e-6);

    // With cgShiftWithBurn = false, lateral CG and off-diagonal products are zero
    const sym = computeLmMassProperties(250, 400, 230, false);
    expect(sym.cgBodyM[0]).toBe(0);
    expect(sym.cgBodyM[1]).toBe(0);
    expect(sym.inertiaProductsKgM2).toEqual([0, 0, 0]);
  });

  it("excites propellant slosh pendulum under lateral & angular acceleration and strictly decays when coupled", () => {
    const cgBody: readonly [number, number, number] = [0, 0, 0.2];
    const slosh0 = { angleRad: [0, 0] as const, rateRadPerSec: [0, 0] as const };

    // Lateral +X specific acceleration excites +thetaY; -Y excites +thetaX
    const dLat = computeSloshDerivative(slosh0, 4_000, cgBody, [1.5, -0.8, 3.0], [0, 0, 0], true);
    expect(dLat.rateDotRadPerSec2[1]).toBeGreaterThan(0);
    expect(dLat.rateDotRadPerSec2[0]).toBeGreaterThan(0);

    // Positive roll (+X) and pitch (+Y) angular acceleration drives lower-tank fluid bob negative (lagging)
    const dAng = computeSloshDerivative(slosh0, 4_000, cgBody, [0, 0, 3.0], [0.5, 0.5, 0], true);
    expect(dAng.rateDotRadPerSec2[0]).toBeLessThan(0);
    expect(dAng.rateDotRadPerSec2[1]).toBeLessThan(0);

    // Deflected slosh exerts non-zero disturbance torque when enabled, zero when disabled
    const deflected = { angleRad: [0.08, -0.05] as const, rateRadPerSec: [0.02, 0] as const };
    const tauOn = computeSloshTorqueBody(deflected, 4_000, cgBody, [0, 0, 3.0], true);
    const tauOff = computeSloshTorqueBody(deflected, 4_000, cgBody, [0, 0, 3.0], false);
    expect(Math.abs(tauOn[0])).toBeGreaterThan(20);
    expect(Math.abs(tauOn[1])).toBeGreaterThan(20);
    expect(tauOff).toEqual([0, 0, 0]);

    // Coupled vehicle + slosh free oscillation under symmetric DPS thrust must strictly decay
    const engine = new LmPhysicsEngine(
      {
        missionTimeSec: 0,
        getSec: 369_185,
        positionEnuM: [0, 0, 10_000],
        velocityEnuMps: ZERO_VEC3,
        attitude: IDENTITY_QUAT,
        angularVelocityBodyRadPerSec: ZERO_VEC3,
        dpsFuelKg: 1_500,
        dpsOxidizerKg: 2_400,
        rcsPropellantKg: 250,
        dpsIgnited: true,
        dpsThrottle: 0.5,
        radarAntennaPos: 2,
      },
      {
        cgShiftWithBurn: false,
        sloshDamping: true,
        j2Gravity: false,
        coriolisAndCentrifugal: false,
        radarNoise: false,
      }
    );

    // Apply a brief 0.4 s RCS pitch impulse to excite slosh, then let the coupled system coast freely
    for (let i = 0; i < 8; i++) {
      engine.step(0.05, {
        ...IDLE_ACTUATOR_COMMAND,
        dpsIgnited: true,
        dpsThrottleCmd: 0.5,
        rcsChannel5: RCS_COUPLE_MASKS.CH5_PITCH_POS_4JET,
        radarPowered: false,
      });
    }

    const freeCmd = {
      ...IDLE_ACTUATOR_COMMAND,
      dpsIgnited: true,
      dpsThrottleCmd: 0.5,
      radarPowered: false,
    };

    // Sample peak slosh amplitude across early free-decay window (0..4 s) vs late window (20..24 s)
    let earlyPeakSlosh = 0;
    let latePeakSlosh = 0;
    const earlyRates: number[] = [];
    const lateRates: number[] = [];

    for (let i = 0; i < 480; i++) {
      const res = engine.step(0.05, freeCmd);
      const t = (i + 1) * 0.05;
      const sloshMag = Math.hypot(
        res.state.propellant.sloshAngleRad[0],
        res.state.propellant.sloshAngleRad[1]
      );
      const omegaMag = Math.hypot(
        res.state.angularVelocityBodyRadPerSec[0],
        res.state.angularVelocityBodyRadPerSec[1]
      );
      if (t <= 4) {
        if (sloshMag > earlyPeakSlosh) earlyPeakSlosh = sloshMag;
        earlyRates.push(omegaMag);
      } else if (t >= 20) {
        if (sloshMag > latePeakSlosh) latePeakSlosh = sloshMag;
        lateRates.push(omegaMag);
      }
    }

    // Slosh must be excited initially and strictly decay over 24 seconds (never growing)
    expect(earlyPeakSlosh).toBeGreaterThan(5e-3);
    expect(latePeakSlosh).toBeLessThan(earlyPeakSlosh * 0.15);
    const maxEarlyOmega = Math.max(...earlyRates);
    const maxLateOmega = Math.max(...lateRates);
    expect(maxLateOmega).toBeLessThanOrEqual(maxEarlyOmega + 1e-4);
  });
});
