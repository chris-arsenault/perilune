import { describe, expect, it } from "vitest";
import {
  AgcChannelIds,
  DEG_TO_RAD,
  DPS_GIMBAL_MAX_RAD,
  IDENTITY_QUAT,
  STANDARD_G0,
  ZERO_VEC3,
} from "../contracts";
import { IDLE_ACTUATOR_COMMAND, LmPhysicsEngine } from "./lmPhysics";
import {
  LM5_DPS_FUEL_INITIAL_KG,
  LM5_DPS_OXIDIZER_INITIAL_KG,
  LM5_RCS_PROP_INITIAL_KG,
} from "./massProperties";
import {
  composeRcsChannelWords,
  computeDpsThrustDirBody,
  computeRcsForceAndTorque,
  createInitialDpsState,
  createInitialRcsJets,
  decodeRcsChannelBits,
  DPS_GIMBAL_RATE_RAD_PER_SEC,
  DPS_MAX_THRUST_N,
  RCS_COUPLE_MASKS,
  RCS_MASS_FLOW_PER_JET_KG_S,
  RCS_MIN_IMPULSE_SEC,
  stepDpsEngine,
  stepRcsJets,
} from "./propulsion";

describe("propulsion — TRW LMDE DPS engine, slow trim gimbal & 16-jet RCS channels 0o5/0o6", () => {
  it("models DPS thrust, first-order lag, Isp variation, mass flow, and 0.2 deg/s +-6 deg gimbal", () => {
    let dps = createInitialDpsState(false, 0);
    // Step from 0 to 100% FTP over 0.12 s (= 1 time constant -> ~63.2% actual throttle)
    dps = stepDpsEngine(dps, true, true, 1.0, 10 * DEG_TO_RAD, -10 * DEG_TO_RAD, 8_000, 0.12);
    expect(dps.throttleActual).toBeCloseTo(1 - Math.exp(-1), 3);
    expect(dps.thrustN).toBeCloseTo(DPS_MAX_THRUST_N * dps.throttleActual, 1);
    expect(dps.massFlowKgPerSec).toBeCloseTo(dps.thrustN / (dps.ispSec * STANDARD_G0), 6);

    // Gimbal slew must be rate-limited at 0.2 deg/s
    expect(dps.gimbalPitchRad).toBeCloseTo(DPS_GIMBAL_RATE_RAD_PER_SEC * 0.12, 8);
    expect(dps.gimbalRollRad).toBeCloseTo(-DPS_GIMBAL_RATE_RAD_PER_SEC * 0.12, 8);

    // After 60 seconds of commanding +-10 deg, gimbal clamps strictly at +-6 deg
    dps = stepDpsEngine(dps, true, true, 1.0, 10 * DEG_TO_RAD, -10 * DEG_TO_RAD, 8_000, 60);
    expect(dps.gimbalPitchRad).toBeCloseTo(DPS_GIMBAL_MAX_RAD, 8);
    expect(dps.gimbalRollRad).toBeCloseTo(-DPS_GIMBAL_MAX_RAD, 8);
    expect(dps.ispSec).toBeCloseTo(311, 2);

    // Gimbal rotation directions match body +Y (Pitch) and +X (Roll) conventions
    const dirPitchPos = computeDpsThrustDirBody(5 * DEG_TO_RAD, 0);
    expect(dirPitchPos[0]).toBeGreaterThan(0);
    expect(dirPitchPos[1]).toBeCloseTo(0, 12);
    const dirRollPos = computeDpsThrustDirBody(0, 5 * DEG_TO_RAD);
    expect(dirRollPos[0]).toBeCloseTo(0, 12);
    expect(dirRollPos[1]).toBeLessThan(0);
  });

  it("initializes 16 unique RCS jets mapped to Block II channels 0o5 and 0o6", () => {
    const jets = createInitialRcsJets();
    expect(jets).toHaveLength(16);

    const ch5Jets = jets.filter((j) => j.channel === AgcChannelIds.CHAN_PYJETS);
    const ch6Jets = jets.filter((j) => j.channel === AgcChannelIds.CHAN_ROLLJETS);
    expect(ch5Jets).toHaveLength(8);
    expect(ch6Jets).toHaveLength(8);

    const flags = decodeRcsChannelBits(0o377, 0o000);
    expect(flags.filter(Boolean)).toHaveLength(8);
  });

  it("produces exact right-handed Pitch (+Y), Roll (+X), and Yaw (+Z) torques with zero net force", () => {
    const baseJets = createInitialRcsJets();
    const symCg = [0, 0, 0] as const;

    const cases: readonly {
      label: string;
      ch5: number;
      ch6: number;
      axis: 0 | 1 | 2;
      sign: 1 | -1;
    }[] = [
      { label: "+Pitch (+Y)", ch5: RCS_COUPLE_MASKS.CH5_PITCH_POS_4JET, ch6: 0, axis: 1, sign: 1 },
      { label: "-Pitch (-Y)", ch5: RCS_COUPLE_MASKS.CH5_PITCH_NEG_4JET, ch6: 0, axis: 1, sign: -1 },
      { label: "+Roll (+X)", ch5: RCS_COUPLE_MASKS.CH5_ROLL_POS_4JET, ch6: 0, axis: 0, sign: 1 },
      { label: "-Roll (-X)", ch5: RCS_COUPLE_MASKS.CH5_ROLL_NEG_4JET, ch6: 0, axis: 0, sign: -1 },
      { label: "+Yaw (+Z)", ch5: 0, ch6: RCS_COUPLE_MASKS.CH6_YAW_POS_4JET, axis: 2, sign: 1 },
      { label: "-Yaw (-Z)", ch5: 0, ch6: RCS_COUPLE_MASKS.CH6_YAW_NEG_4JET, axis: 2, sign: -1 },
    ];

    for (const tc of cases) {
      const { jets, totalMassFlowKgPerSec } = stepRcsJets(baseJets, tc.ch5, tc.ch6, 200, 0.05);
      expect(totalMassFlowKgPerSec).toBeGreaterThan(0);

      const { forceBodyN, torqueBodyNm } = computeRcsForceAndTorque(jets, symCg);

      // Pure rotational couple: zero net translational force
      expect(forceBodyN[0]).toBeCloseTo(0, 8);
      expect(forceBodyN[1]).toBeCloseTo(0, 8);
      expect(forceBodyN[2]).toBeCloseTo(0, 8);

      // Primary axis torque has exact right-handed sign; off-axes are zero
      expect(torqueBodyNm[tc.axis] * tc.sign).toBeGreaterThan(2_000);
      for (const other of [0, 1, 2] as const) {
        if (other !== tc.axis) {
          expect(torqueBodyNm[other]).toBeCloseTo(0, 8);
        }
      }
    }
  });

  it("produces right-handed Pitch, Roll, and Yaw angular acceleration in integrated 6-DOF physics", () => {
    const testAxis = (ch5: number, ch6: number, axis: 0 | 1 | 2, sign: 1 | -1) => {
      const engine = new LmPhysicsEngine(
        {
          missionTimeSec: 0,
          getSec: 369_185,
          positionEnuM: [0, 0, 5_000],
          velocityEnuMps: ZERO_VEC3,
          attitude: IDENTITY_QUAT,
          angularVelocityBodyRadPerSec: ZERO_VEC3,
          dpsFuelKg: LM5_DPS_FUEL_INITIAL_KG,
          dpsOxidizerKg: LM5_DPS_OXIDIZER_INITIAL_KG,
          rcsPropellantKg: LM5_RCS_PROP_INITIAL_KG,
          dpsIgnited: false,
          dpsThrottle: 0,
          radarAntennaPos: 2,
        },
        { cgShiftWithBurn: false, sloshDamping: false, radarNoise: false }
      );

      engine.step(0.2, {
        ...IDLE_ACTUATOR_COMMAND,
        rcsChannel5: ch5,
        rcsChannel6: ch6,
      });

      const snap = engine.getSnapshot();
      expect(snap.angularVelocityBodyRadPerSec[axis] * sign).toBeGreaterThan(0.01);
      for (const other of [0, 1, 2] as const) {
        if (other !== axis) {
          expect(Math.abs(snap.angularVelocityBodyRadPerSec[other])).toBeLessThan(1e-5);
        }
      }
    };

    testAxis(RCS_COUPLE_MASKS.CH5_ROLL_POS_4JET, 0, 0, 1);
    testAxis(RCS_COUPLE_MASKS.CH5_ROLL_NEG_4JET, 0, 0, -1);
    testAxis(RCS_COUPLE_MASKS.CH5_PITCH_POS_4JET, 0, 1, 1);
    testAxis(RCS_COUPLE_MASKS.CH5_PITCH_NEG_4JET, 0, 1, -1);
    testAxis(0, RCS_COUPLE_MASKS.CH6_YAW_POS_4JET, 2, 1);
    testAxis(0, RCS_COUPLE_MASKS.CH6_YAW_NEG_4JET, 2, -1);

    // Combined +Pitch & +Roll U/V diagonal jet selection via composeRcsChannelWords
    const { ch5, ch6 } = composeRcsChannelWords(1, 1, 1);
    const { jets } = stepRcsJets(createInitialRcsJets(), ch5, ch6, 200, 0.05);
    const { forceBodyN, torqueBodyNm } = computeRcsForceAndTorque(jets, [0, 0, 0]);
    expect(forceBodyN[0]).toBeCloseTo(0, 8);
    expect(forceBodyN[1]).toBeCloseTo(0, 8);
    expect(forceBodyN[2]).toBeCloseTo(0, 8);
    expect(torqueBodyNm[0]).toBeGreaterThan(1_000);
    expect(torqueBodyNm[1]).toBeGreaterThan(1_000);
    expect(torqueBodyNm[2]).toBeGreaterThan(1_000);
  });

  it("tracks RCS minimum-impulse credit without overcharging continuous 400 Hz firing", () => {
    // 1. Continuous 400 Hz firing for 0.10 s (40 substeps at 2.5 ms) must burn exact steady-state mass
    const creditCont = new Float64Array(16);
    let jets = createInitialRcsJets();
    let burnedContKg = 0;
    const dtFine = 0.0025;
    for (let i = 0; i < 40; i++) {
      const step = stepRcsJets(
        jets,
        RCS_COUPLE_MASKS.CH5_PITCH_POS_2JET,
        0,
        200,
        dtFine,
        creditCont
      );
      jets = step.jets;
      burnedContKg += step.totalMassFlowKgPerSec * dtFine;
    }
    const expectedSteadyKg = 2 * RCS_MASS_FLOW_PER_JET_KG_S * 0.1;
    expect(burnedContKg).toBeCloseTo(expectedSteadyKg, 8);

    // 2. Premature shutoff after a single 2.5 ms tick must charge the full 14 ms min-impulse bit
    const creditPulse = new Float64Array(16);
    let pulseJets = createInitialRcsJets();
    let burnedPulseKg = 0;
    const onStep = stepRcsJets(
      pulseJets,
      RCS_COUPLE_MASKS.CH5_PITCH_POS_2JET,
      0,
      200,
      dtFine,
      creditPulse
    );
    pulseJets = onStep.jets;
    burnedPulseKg += onStep.totalMassFlowKgPerSec * dtFine;

    const offStep = stepRcsJets(pulseJets, 0, 0, 200, dtFine, creditPulse);
    burnedPulseKg += offStep.totalMassFlowKgPerSec * dtFine;

    const expectedMinBitKg = 2 * RCS_MASS_FLOW_PER_JET_KG_S * RCS_MIN_IMPULSE_SEC;
    expect(burnedPulseKg).toBeCloseTo(expectedMinBitKg, 8);
  });
});
