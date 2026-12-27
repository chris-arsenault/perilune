import { describe, expect, it } from "vitest";
import { AGC_PIPA_PULSE_MPS, DEG_TO_RAD, RADAR_MOUNT_BODY_M, ZERO_VEC3 } from "../contracts";
import { IDLE_ACTUATOR_COMMAND, LmPhysicsEngine } from "./lmPhysics";
import {
  LM5_DPS_FUEL_INITIAL_KG,
  LM5_DPS_OXIDIZER_INITIAL_KG,
  LM5_RCS_PROP_INITIAL_KG,
} from "./massProperties";
import {
  cduAnglesToQuat,
  computeCduGimbalAngles,
  createInitialImuState,
  DeterministicNoiseRng,
  evaluateLandingRadar,
  LUNAR_REFSMMAT_TRANSPOSE,
  stepImu,
} from "./sensors";
import { LAUNCH_REFSMMAT_TRANSPOSE } from "./saturnVPhysics";
import { getSurfaceEnuZ } from "./terrain";
import { eulerZYXToQuat, mat3Transpose, quatInvRotateVec } from "./vecMath";

describe("sensors — closed-loop IMU (PIPA/CDU) & 4-beam Landing Radar", () => {
  it("quantizes a 10 m/s burn into round(10 / 0.0585) = 171 +- 1 PIPA pulses", () => {
    const qHover = eulerZYXToQuat(0, 0, Math.PI);
    let imu = createInitialImuState(qHover, ZERO_VEC3);
    let totalPulsesZ = 0;

    // Constant 2.0 m/s^2 upward specific force for 5.0 s => exact 10.0 m/s delta-V
    const steps = 500;
    const dt = 0.01;
    for (let i = 0; i < steps; i++) {
      const res = stepImu(imu, [0, 0, 2.0], qHover, ZERO_VEC3, dt);
      imu = res.imu;
      totalPulsesZ += res.pipaDeltaPulses[2];
    }

    const expected = Math.round(10 / AGC_PIPA_PULSE_MPS); // 171
    expect(Math.abs(totalPulsesZ - expected)).toBeLessThanOrEqual(1);
    expect(imu.pipaPulsesTotal[2]).toBe(totalPulsesZ);
    expect(imu.pipaPulsesTotal[0]).toBe(0);
    expect(imu.pipaPulsesTotal[1]).toBe(0);

    // Also verify end-to-end through LmPhysicsEngine burning DPS to achieve ~10 m/s delta-V
    const engine = new LmPhysicsEngine(
      {
        missionTimeSec: 0,
        getSec: 369_185,
        positionEnuM: [0, 0, 10_000],
        velocityEnuMps: ZERO_VEC3,
        attitude: qHover,
        angularVelocityBodyRadPerSec: ZERO_VEC3,
        dpsFuelKg: LM5_DPS_FUEL_INITIAL_KG,
        dpsOxidizerKg: LM5_DPS_OXIDIZER_INITIAL_KG,
        rcsPropellantKg: LM5_RCS_PROP_INITIAL_KG,
        dpsIgnited: true,
        dpsThrottle: 1.0,
        radarAntennaPos: 2,
      },
      { cgShiftWithBurn: false, sloshDamping: false, radarNoise: false }
    );

    // Integrate until cumulative non-gravitational delta-V reaches 10.0 m/s
    let dvAccum = 0;
    let pulsesZ = 0;
    while (dvAccum < 10.0) {
      const stepRes = engine.step(0.01, {
        ...IDLE_ACTUATOR_COMMAND,
        dpsIgnited: true,
        dpsThrottleCmd: 1.0,
      });
      dvAccum += stepRes.state.imu.sensedAccelBodyMps2[2] * 0.01;
      pulsesZ += stepRes.pipaDeltaPulses[2];
    }

    const expectedEnginePulses = Math.round(dvAccum / AGC_PIPA_PULSE_MPS);
    expect(Math.abs(pulsesZ - expectedEnginePulses)).toBeLessThanOrEqual(1);

    // Negative sub-threshold specific force must normalize -0 to +0 in pipaDeltaPulses
    const tinyNeg = stepImu(
      createInitialImuState(qHover, ZERO_VEC3),
      [-0.1, -0.1, -0.1],
      qHover,
      ZERO_VEC3,
      0.01
    );
    expect(Object.is(tinyNeg.pipaDeltaPulses[0], -0)).toBe(false);
    expect(Object.is(tinyNeg.pipaDeltaPulses[1], -0)).toBe(false);
    expect(Object.is(tinyNeg.pipaDeltaPulses[2], -0)).toBe(false);
  });

  it("computes CDU gimbal angles without lock during 85 deg braking pitch, but warns past 70 deg yaw", () => {
    // Facing West (yaw = pi) and pitched 85 deg backward (inner gimbal pitch) -> MGA ~ 0, no lock!
    const qBraking = eulerZYXToQuat(0, -85 * DEG_TO_RAD, Math.PI);
    const cduBraking = computeCduGimbalAngles(qBraking);
    expect(Math.abs(cduBraking.gimbalAnglesRad[2])).toBeLessThan(1e-6);
    expect(cduBraking.gimbalLockWarning).toBe(false);

    // Yawed 75 deg out of landing plane from West -> |middleZ| = 75 deg > 70 deg -> gimbal lock warning!
    const qOutOfPlane = eulerZYXToQuat(0, 0, Math.PI + 75 * DEG_TO_RAD);
    const cduLocked = computeCduGimbalAngles(qOutOfPlane);
    expect(Math.abs(cduLocked.gimbalAnglesRad[2])).toBeCloseTo(75 * DEG_TO_RAD, 6);
    expect(cduLocked.gimbalLockWarning).toBe(true);

    // Round-trip cduAnglesToQuat <-> computeCduGimbalAngles for both Lunar and Launch REFSMMATs
    const testAngles: readonly [number, number, number] = [
      18 * DEG_TO_RAD,
      -52 * DEG_TO_RAD,
      14 * DEG_TO_RAD,
    ];
    const qLunar = cduAnglesToQuat(testAngles, LUNAR_REFSMMAT_TRANSPOSE);
    const backLunar = computeCduGimbalAngles(qLunar, LUNAR_REFSMMAT_TRANSPOSE);
    expect(backLunar.gimbalAnglesRad[0]).toBeCloseTo(testAngles[0], 11);
    expect(backLunar.gimbalAnglesRad[1]).toBeCloseTo(testAngles[1], 11);
    expect(backLunar.gimbalAnglesRad[2]).toBeCloseTo(testAngles[2], 11);

    const launchRefsmmat = mat3Transpose(LAUNCH_REFSMMAT_TRANSPOSE);
    const qLaunch = cduAnglesToQuat(testAngles, launchRefsmmat);
    const backLaunch = computeCduGimbalAngles(qLaunch, LAUNCH_REFSMMAT_TRANSPOSE);
    expect(backLaunch.gimbalAnglesRad[0]).toBeCloseTo(testAngles[0], 11);
    expect(backLaunch.gimbalAnglesRad[1]).toBeCloseTo(testAngles[1], 11);
    expect(backLaunch.gimbalAnglesRad[2]).toBeCloseTo(testAngles[2], 11);

    // Parameterized createInitialImuState & stepImu forward custom refsmmatTranspose
    const initLaunchImu = createInitialImuState(qLaunch, ZERO_VEC3, LAUNCH_REFSMMAT_TRANSPOSE);
    expect(initLaunchImu.gimbalAnglesRad[1]).toBeCloseTo(testAngles[1], 11);
    const steppedLaunchImu = stepImu(
      initLaunchImu,
      [0, 0, 10],
      qLaunch,
      ZERO_VEC3,
      0.1,
      LAUNCH_REFSMMAT_TRANSPOSE
    );
    expect(steppedLaunchImu.imu.gimbalAnglesRad[1]).toBeCloseTo(testAngles[1], 11);
    expect(steppedLaunchImu.pipaDeltaPulses[2]).toBe(Math.trunc(1.0 / AGC_PIPA_PULSE_MPS));
  });

  it("reconstructs exact altitude and 3D body velocity over Tranquility Base & West Crater", () => {
    const rng = new DeterministicNoiseRng(42);
    const qHover = eulerZYXToQuat(0, 0, Math.PI); // facing West, upright
    const cgBody: readonly [number, number, number] = [0, 0, 0.2];

    // 1. Over Tranquility Base (0, 0)
    const z0 = getSurfaceEnuZ(0, 0, false);
    const posHover: readonly [number, number, number] = [0, 0, z0 + 180];
    const velEnu: readonly [number, number, number] = [-14.5, 2.3, -4.8];
    const trueVelBody = quatInvRotateVec(qHover, velEnu);

    const lrClean = evaluateLandingRadar(
      posHover,
      velEnu,
      qHover,
      cgBody,
      true,
      2,
      false,
      false,
      rng
    );

    expect(lrClean.rangeLock).toBe(true);
    expect(lrClean.velocityLock).toBe(true);
    expect(lrClean.dataGood).toBe(true);
    expect(lrClean.beams).toHaveLength(4);
    expect(lrClean.beams.every((b) => b.locked)).toBe(true);

    // Antenna mount is at z = -1.75 relative to origin, cg at z = 0.2 -> mount is 1.95 m below CG
    const expectedRange0 = 180 + (RADAR_MOUNT_BODY_M[2] - cgBody[2]);
    expect(lrClean.altitudeM!).toBeCloseTo(expectedRange0, 1);
    expect(lrClean.velocityBodyMps![0]).toBeCloseTo(trueVelBody[0], 8);
    expect(lrClean.velocityBodyMps![1]).toBeCloseTo(trueVelBody[1], 8);
    expect(lrClean.velocityBodyMps![2]).toBeCloseTo(trueVelBody[2], 8);

    // 2. Over West Crater bowl [390, -15] — radar sees the ~27 m deeper floor!
    const zWest = getSurfaceEnuZ(390, -15, false);
    const lrWest = evaluateLandingRadar(
      [390, -15, 180],
      velEnu,
      qHover,
      cgBody,
      true,
      2,
      false,
      false,
      rng
    );
    expect(lrWest.dataGood).toBe(true);
    expect(lrWest.altitudeM!).toBeCloseTo(180 - zWest + (RADAR_MOUNT_BODY_M[2] - cgBody[2]), 1);
    expect(lrWest.altitudeM!).toBeGreaterThan(lrClean.altitudeM! + 20);

    // 3. Deterministic noise adds bounded error while keeping lock
    const lrNoisy = evaluateLandingRadar(
      posHover,
      velEnu,
      qHover,
      cgBody,
      true,
      2,
      true,
      false,
      new DeterministicNoiseRng(1234)
    );
    expect(lrNoisy.dataGood).toBe(true);
    expect(Math.abs(lrNoisy.altitudeM! - lrClean.altitudeM!)).toBeLessThan(8);
    expect(Math.abs(lrNoisy.velocityBodyMps![2] - trueVelBody[2])).toBeLessThan(1.5);

    // 4. Above 15,000 m range envelope -> radar loses lock
    const lrOutOfRange = evaluateLandingRadar(
      [0, 0, z0 + 18_000],
      velEnu,
      qHover,
      cgBody,
      true,
      2,
      false,
      false,
      rng
    );
    expect(lrOutOfRange.rangeLock).toBe(false);
    expect(lrOutOfRange.velocityLock).toBe(false);
    expect(lrOutOfRange.dataGood).toBe(false);

    // 5. Two-position antenna tilt changes beam 0 direction between Pos 1 and Pos 2
    const lrPos1 = evaluateLandingRadar(
      posHover,
      velEnu,
      qHover,
      cgBody,
      true,
      1,
      false,
      false,
      rng
    );
    expect(lrPos1.antennaPosition).toBe(1);
    expect(
      Math.abs(lrPos1.beams[0].directionEnu[0] - lrClean.beams[0].directionEnu[0])
    ).toBeGreaterThan(0.35);

    // 6. ALARM_1202 scenario (~10.2 km altitude, 76 deg braking pitch) acquires radar lock in Position 1
    const alarmEngine = new LmPhysicsEngine("ALARM_1202", { radarNoise: false });
    const alarmSnap = alarmEngine.getSnapshot();
    expect(alarmSnap.radar.antennaPosition).toBe(1);
    expect(alarmSnap.radar.rangeLock).toBe(true);
    expect(alarmSnap.radar.velocityLock).toBe(true);
    expect(alarmSnap.radar.dataGood).toBe(true);
    expect(alarmSnap.radar.altitudeM).not.toBeNull();
    expect(alarmSnap.radar.altitudeM!).toBeCloseTo(alarmSnap.altitudeM, -2);
  });
});
