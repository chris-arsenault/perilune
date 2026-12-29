import { describe, expect, it } from "vitest";
import {
  AGC_PIPA_PULSE_MPS,
  APOLLO_STACK_ORBIT_PAYLOAD_MASS_KG,
  DEG_TO_RAD,
  EARTH_KSC_FRAME_DESCRIPTOR,
  EARTH_RADIUS,
  localEnuToBodyInertial,
  SATURN_V_INTERSTAGE_MASS_KG,
  SATURN_V_LES_MASS_KG,
  SATURN_V_LIFTOFF_MASS_KG,
  SATURN_V_STAGES,
  STANDARD_G0,
  type LaunchScenarioPreset,
  type Vec3,
} from "../contracts";
import {
  evaluateAeroAsymmetryTorqueBodyNm,
  evaluateLaunchWindEnuMps,
  evaluateSaturnVCd,
  evaluateSaturnVCnAlpha,
  evaluateUs76Atmosphere,
} from "./atmosphere";
import {
  computeEarthGravityEnu,
  getEarthAltitudeM,
  getEarthDownrangeM,
  getEarthLocalUpUnitEnu,
} from "./gravity";
import {
  createSaturnVPresetInitialCondition,
  IDLE_SATURN_V_ACTUATOR_COMMAND,
  SaturnVPhysicsEngine,
  type SaturnVActuatorCommand,
} from "./saturnVPhysics";
import { clamp, quatInvRotateVec, quatRotateVec, vecDot, vecNorm, vecSub } from "./vecMath";

describe("US Standard Atmosphere 1976, Wind Profile & Saturn V Aerodynamics", () => {
  it("matches US-76 reference values at sea level, tropopause (11 km), stratopause (47 km), mesopause (86 km), 100 km, and vacuum (200 km)", () => {
    const sl = evaluateUs76Atmosphere(0);
    expect(sl.temperatureK).toBeCloseTo(288.15, 2);
    expect(sl.pressurePa).toBeCloseTo(101_325, 1);
    expect(sl.densityKgM3).toBeCloseTo(1.225, 3);
    expect(sl.speedOfSoundMps).toBeCloseTo(340.29, 1);

    // 11 km geometric (~10,981 m geopotential): T ~ 216.77 K, P ~ 22.70 kPa, rho ~ 0.365 kg/m^3
    const trop = evaluateUs76Atmosphere(11_000);
    expect(trop.temperatureK).toBeGreaterThan(216.0);
    expect(trop.temperatureK).toBeLessThan(217.5);
    expect(trop.pressurePa).toBeGreaterThan(22_400);
    expect(trop.pressurePa).toBeLessThan(22_900);
    expect(trop.densityKgM3).toBeGreaterThan(0.36);
    expect(trop.densityKgM3).toBeLessThan(0.37);

    // 47 km geometric (Stratopause): T ~ 270 K, P ~ 110..118 Pa
    const strat = evaluateUs76Atmosphere(47_000);
    expect(strat.temperatureK).toBeGreaterThan(268.5);
    expect(strat.temperatureK).toBeLessThan(271.5);
    expect(strat.pressurePa).toBeGreaterThan(105);
    expect(strat.pressurePa).toBeLessThan(122);

    // 86 km geometric (Mesopause): T ~ 186.9 K, P ~ 0.37 Pa
    const meso = evaluateUs76Atmosphere(86_000);
    expect(meso.temperatureK).toBeGreaterThan(185);
    expect(meso.temperatureK).toBeLessThan(189);
    expect(meso.pressurePa).toBeGreaterThan(0.32);
    expect(meso.pressurePa).toBeLessThan(0.45);

    // 100 km (Karman line): near-vacuum (~5.6e-7 kg/m^3, ~0.03 Pa)
    const karman = evaluateUs76Atmosphere(100_000);
    expect(karman.densityKgM3).toBeGreaterThan(1e-7);
    expect(karman.densityKgM3).toBeLessThan(2e-6);
    expect(karman.pressurePa).toBeGreaterThan(0.005);
    expect(karman.pressurePa).toBeLessThan(0.08);

    // 200 km+: exact vacuum
    const vac = evaluateUs76Atmosphere(200_000);
    expect(vac.densityKgM3).toBe(0);
    expect(vac.pressurePa).toBe(0);
    const orbit = evaluateUs76Atmosphere(250_000);
    expect(orbit.densityKgM3).toBe(0);
    expect(orbit.pressurePa).toBe(0);

    // Monotonically decreasing pressure & density from 0 to 200 km
    let prevP = sl.pressurePa;
    let prevRho = sl.densityKgM3;
    for (let h = 2_000; h <= 200_000; h += 2_000) {
      const s = evaluateUs76Atmosphere(h);
      expect(s.pressurePa).toBeLessThanOrEqual(prevP);
      expect(s.densityKgM3).toBeLessThanOrEqual(prevRho);
      prevP = s.pressurePa;
      prevRho = s.densityKgM3;
    }
  });

  it("models Cape Canaveral jet-stream wind peaking near 11-13 km and vanishing above 30 km", () => {
    const padWind = evaluateLaunchWindEnuMps(0);
    expect(padWind[0]).toBeGreaterThan(2.0);
    expect(padWind[0]).toBeLessThan(4.5);
    expect(padWind[2]).toBe(0);

    const jetWind = evaluateLaunchWindEnuMps(12_000);
    const jetSpeed = vecNorm(jetWind);
    expect(jetSpeed).toBeGreaterThan(25);
    expect(jetSpeed).toBeLessThan(32);
    // East-Northeast direction: East > North > 0
    expect(jetWind[0]).toBeGreaterThan(jetWind[1]);
    expect(jetWind[1]).toBeGreaterThan(5);

    const highWind = evaluateLaunchWindEnuMps(30_000);
    expect(highWind).toEqual([0, 0, 0]);
    expect(evaluateLaunchWindEnuMps(50_000)).toEqual([0, 0, 0]);
  });

  it("models transonic Saturn V drag rise, normal-force slope, and q-scaled aero asymmetry torque", () => {
    const cdSub = evaluateSaturnVCd(0.4, 1);
    const cdPeak = evaluateSaturnVCd(1.1, 1);
    const cdSuper = evaluateSaturnVCd(5.0, 1);

    expect(cdSub).toBeCloseTo(0.28, 2);
    expect(cdPeak).toBeCloseTo(0.58, 2);
    expect(cdSuper).toBeCloseTo(0.22, 2);
    expect(cdPeak).toBeGreaterThan(cdSub * 1.8);
    expect(cdPeak).toBeGreaterThan(cdSuper * 2.0);

    const cnPeak = evaluateSaturnVCnAlpha(1.1, 1);
    expect(cnPeak).toBeGreaterThan(evaluateSaturnVCnAlpha(0.4, 1));
    expect(cnPeak).toBeGreaterThan(evaluateSaturnVCnAlpha(4.0, 1));

    const torqueMaxQ = evaluateAeroAsymmetryTorqueBodyNm(33_000, 1.15, 1);
    expect(vecNorm(torqueMaxQ)).toBeGreaterThan(1e6);
    expect(Math.abs(torqueMaxQ[1])).toBeGreaterThan(1e6);
    expect(evaluateAeroAsymmetryTorqueBodyNm(0, 5.0, 1)).toEqual([0, 0, 0]);
  });
});

describe("SaturnVPhysicsEngine - Liftoff, Gravity, Presets & Sensors", () => {
  it("initializes LAUNCH_FULL at exact SA-506 liftoff mass (2,948,300 kg), TWR ~ 1.17, and lifts vertically off LC-39A", () => {
    const engine = new SaturnVPhysicsEngine("LAUNCH_FULL");
    const init = engine.getSnapshot();

    expect(init.state.mass.totalMassKg).toBeCloseTo(SATURN_V_LIFTOFF_MASS_KG, 0);
    expect(init.state.mass.totalMassKg).toBe(2_948_300);
    expect(init.state.altitudeM).toBeCloseTo(0, 6);
    expect(init.launch.activeStage).toBe(1);
    expect(init.launch.holdDownReleased).toBe(false);
    expect(init.launch.towerCleared).toBe(false);

    // Liftoff TWR check
    const seaLevelThrust = SATURN_V_STAGES[0].thrustSeaLevelN;
    const twr = seaLevelThrust / (init.state.mass.totalMassKg * STANDARD_G0);
    expect(twr).toBeGreaterThan(1.16);
    expect(twr).toBeLessThan(1.18);

    // Idle on pad: remains clamped, velocity stays zero, IMU senses ~+1g upward reaction
    const idleStep = engine.step(0.5, IDLE_SATURN_V_ACTUATOR_COMMAND);
    expect(idleStep.state.altitudeM).toBeCloseTo(0, 6);
    expect(idleStep.state.verticalSpeedMps).toBeCloseTo(0, 6);
    expect(idleStep.launch.holdDownReleased).toBe(false);
    expect(idleStep.state.imu.sensedAccelBodyMps2[2]).toBeGreaterThan(9.7);
    expect(idleStep.state.imu.sensedAccelBodyMps2[2]).toBeLessThan(9.9);

    // Full F-1 ignition: releases hold-down clamps and climbs cleanly past 120 m LUT tower
    const liftoffCmd: SaturnVActuatorCommand = {
      ...IDLE_SATURN_V_ACTUATOR_COMMAND,
      enginesIgnited: true,
      throttleCmd: 1.0,
    };

    const after1s = engine.step(1.0, liftoffCmd);
    expect(after1s.launch.holdDownReleased).toBe(true);
    expect(after1s.launch.enginesActive).toBe(5);
    expect(after1s.launch.engineThrustN).toBeCloseTo(seaLevelThrust, -4);
    expect(after1s.state.altitudeM).toBeGreaterThan(0.5);
    expect(after1s.state.verticalSpeedMps).toBeGreaterThan(1.5);
    expect(after1s.launch.axialGLoad).toBeGreaterThan(1.15);

    // Advance to T+12 s: clears the 120 m LUT tower
    let snap = after1s;
    for (let i = 0; i < 110; i++) {
      snap = engine.step(0.1, liftoffCmd);
    }
    expect(snap.launch.towerCleared).toBe(true);
    expect(snap.state.altitudeM).toBeGreaterThan(120);
    expect(snap.state.verticalSpeedMps).toBeGreaterThan(20);
  });

  it("computes spherical Earth altitude accurately far downrange and respects J2 and rotating-Earth perturbations", () => {
    // 2,000 km downrange East along curved Earth at 185,200 m altitude
    const arc = 2_000_000;
    const alt = 185_200;
    const phi = arc / EARTH_RADIUS;
    const r = EARTH_RADIUS + alt;
    const pos: Vec3 = [r * Math.sin(phi), 0, r * Math.cos(phi) - EARTH_RADIUS];

    // Flat-Earth z would be ~-127 km, but spherical altitude must be exact 185,200 m
    expect(pos[2]).toBeLessThan(-100_000);
    expect(getEarthAltitudeM(pos)).toBeCloseTo(alt, 5);
    expect(getEarthDownrangeM(pos)).toBeCloseTo(arc, 3);

    const vel: Vec3 = [7_300, 0, 0];
    const gBase = computeEarthGravityEnu(pos, vel, {
      j2Gravity: false,
      coriolisAndCentrifugal: false,
    });
    const gJ2 = computeEarthGravityEnu(pos, vel, {
      j2Gravity: true,
      coriolisAndCentrifugal: false,
    });
    const gRot = computeEarthGravityEnu(pos, vel, {
      j2Gravity: false,
      coriolisAndCentrifugal: true,
    });

    expect(vecNorm(vecSub(gJ2, gBase))).toBeGreaterThan(1e-3);
    expect(vecNorm(vecSub(gRot, gBase))).toBeGreaterThan(0.5);
  });

  it("loads all 5 launch scenario presets with authentic stage, altitude, speed, and propellant states", () => {
    const presets: readonly LaunchScenarioPreset[] = [
      "LAUNCH_FULL",
      "MAX_Q",
      "STAGING_S1C",
      "SII_BURN",
      "ORBIT_INSERT",
    ];
    const engine = new SaturnVPhysicsEngine();

    for (const preset of presets) {
      const snap = engine.loadPreset(preset);
      expect(snap.state.touchdownStatus).toBe("IN_FLIGHT");
      expect(snap.state.mass.totalMassKg).toBeGreaterThan(100_000);
      expect(Number.isFinite(snap.state.altitudeM)).toBe(true);
    }

    const maxQ = engine.loadPreset("MAX_Q");
    expect(maxQ.state.missionTimeSec).toBeCloseTo(68, 1);
    expect(maxQ.state.altitudeM).toBeCloseTo(9_600, 0);
    expect(maxQ.launch.activeStage).toBe(1);
    expect(maxQ.launch.stagePropellantKg).toBeCloseTo(1_240_000, 0);

    const sii = engine.loadPreset("SII_BURN");
    expect(sii.launch.activeStage).toBe(2);
    expect(sii.launch.interstageAttached).toBe(true);
    expect(sii.launch.lesAttached).toBe(true);
    expect(sii.state.altitudeM).toBeCloseTo(78_000, 0);

    const orbitInsert = engine.loadPreset("ORBIT_INSERT");
    expect(orbitInsert.launch.activeStage).toBe(3);
    expect(orbitInsert.launch.interstageAttached).toBe(false);
    expect(orbitInsert.launch.lesAttached).toBe(false);
    expect(orbitInsert.state.altitudeM).toBeCloseTo(185_280, 0); // As the flight from the pad has it
  });

  it("quantizes specific force into PIPA pulses during burn and emits zero PIPA pulses in vacuum free-fall", () => {
    const engine = new SaturnVPhysicsEngine("ORBIT_INSERT");

    // Coast in vacuum (engines off): specific force = 0 -> zero PIPA pulses!
    const coastCmd: SaturnVActuatorCommand = {
      ...IDLE_SATURN_V_ACTUATOR_COMMAND,
      commandedStage: 3,
      enginesIgnited: false,
      throttleCmd: 0,
    };
    const coastRes = engine.step(2.0, coastCmd);
    expect(coastRes.pipaDeltaPulses).toEqual([0, 0, 0]);
    expect(vecNorm(coastRes.state.imu.sensedAccelBodyMps2)).toBeLessThan(1e-4);

    // Burn S-IVB J-2 in vacuum for 1.0 s: PIPA Z pulses match delta-V / 0.0585
    const burnCmd: SaturnVActuatorCommand = {
      ...coastCmd,
      enginesIgnited: true,
      throttleCmd: 1.0,
    };
    const m0 = engine.getSnapshot().state.mass.totalMassKg;
    const burnRes = engine.step(1.0, burnCmd);
    const m1 = burnRes.state.mass.totalMassKg;
    const expectedDv = SATURN_V_STAGES[2].ispVacSec * STANDARD_G0 * Math.log(m0 / m1);
    const measuredDv = burnRes.pipaDeltaPulses[2] * AGC_PIPA_PULSE_MPS;
    expect(burnRes.pipaDeltaPulses[2]).toBeGreaterThan(100);
    expect(Math.abs(measuredDv - expectedDv)).toBeLessThan(2 * AGC_PIPA_PULSE_MPS);
  });

  it("applies right-handed TVC gimbal pitch/yaw and roll torques cleanly", () => {
    const engine = new SaturnVPhysicsEngine("ORBIT_INSERT");
    const baseCmd: SaturnVActuatorCommand = {
      ...IDLE_SATURN_V_ACTUATOR_COMMAND,
      commandedStage: 3,
      enginesIgnited: true,
      throttleCmd: 1.0,
    };

    const pitchRes = engine.step(0.2, { ...baseCmd, gimbalPitchRad: 0.05 });
    expect(pitchRes.state.angularVelocityBodyRadPerSec[1]).toBeGreaterThan(0.005);

    engine.loadPreset("ORBIT_INSERT");
    const yawRes = engine.step(0.2, { ...baseCmd, gimbalYawRad: 0.05 });
    expect(yawRes.state.angularVelocityBodyRadPerSec[0]).toBeGreaterThan(0.005);
    expect(yawRes.launch.gimbalYawRad).toBeCloseTo(0.05, 8);
    expect(yawRes.state.dps.gimbalRollRad).toBe(0);
    expect(yawRes.state.dps.gimbalRollCmdRad).toBe(0);

    engine.loadPreset("ORBIT_INSERT");
    const rollRes = engine.step(0.2, { ...baseCmd, rollTorqueCmd: 1.0 });
    expect(rollRes.state.angularVelocityBodyRadPerSec[2]).toBeGreaterThan(0.001);
  });

  it("preserves angular velocity and angular momentum cleanly during unpowered vacuum coast", () => {
    const base = createSaturnVPresetInitialCondition("ORBIT_INSERT");
    // Place vehicle in pure vacuum (> 200 km) with non-zero initial body spin rate
    const r = EARTH_RADIUS + 210_000;
    const initOmega: Vec3 = [0.02, -0.03, 0.05];
    const engine = new SaturnVPhysicsEngine({
      ...base,
      activeStage: 4,
      positionEnuM: [0, 0, r - EARTH_RADIUS],
      velocityEnuMps: [7_380, 0, 0],
      angularVelocityBodyRadPerSec: initOmega,
      enginesIgnited: false,
    });

    const before = engine.getSnapshot();
    const diag = before.state.mass.inertiaDiagKgM2;
    const angMomBefore = Math.hypot(
      diag[0] * initOmega[0],
      diag[1] * initOmega[1],
      diag[2] * initOmega[2]
    );

    const coastCmd: SaturnVActuatorCommand = {
      ...IDLE_SATURN_V_ACTUATOR_COMMAND,
      commandedStage: 4,
      enginesIgnited: false,
      throttleCmd: 0,
    };

    // Coast for 20 s in vacuum with sloshDamping perturbation enabled
    const after = engine.step(20.0, coastCmd);
    const omegaAfter = after.state.angularVelocityBodyRadPerSec;
    const angMomAfter = Math.hypot(
      diag[0] * omegaAfter[0],
      diag[1] * omegaAfter[1],
      diag[2] * omegaAfter[2]
    );

    // Axisymmetric torque-free motion conserves |omega_z|, |omega_xy|, and |L| = |I * omega|
    expect(omegaAfter[2]).toBeCloseTo(initOmega[2], 8);
    expect(Math.hypot(omegaAfter[0], omegaAfter[1])).toBeCloseTo(
      Math.hypot(initOmega[0], initOmega[1]),
      8
    );
    expect(angMomAfter).toBeCloseTo(angMomBefore, 2);
  });

  it("tracks great-circle downrange smoothly past 90 degrees around Earth without saturating", () => {
    const r = EARTH_RADIUS + 185_200;
    for (const deg of [90, 120, 150]) {
      const phi = deg * DEG_TO_RAD;
      const pos: Vec3 = [r * Math.sin(phi), 0, r * Math.cos(phi) - EARTH_RADIUS];
      expect(getEarthDownrangeM(pos)).toBeCloseTo(EARTH_RADIUS * phi, 3);
    }
  });

  it("safely guards against NaN and Infinity in dtSec, actuator commands, wind, and aero asymmetry", () => {
    expect(evaluateLaunchWindEnuMps(Number.NaN)).toEqual([0, 0, 0]);
    expect(evaluateLaunchWindEnuMps(Number.POSITIVE_INFINITY)).toEqual([0, 0, 0]);
    expect(evaluateAeroAsymmetryTorqueBodyNm(Number.NaN, 1.1, 1)).toEqual([0, 0, 0]);
    expect(evaluateAeroAsymmetryTorqueBodyNm(Number.POSITIVE_INFINITY, 1.1, 1)).toEqual([0, 0, 0]);
    const finiteMachFallback = evaluateAeroAsymmetryTorqueBodyNm(30_000, Number.NaN, 1);
    expect(finiteMachFallback.every((v) => Number.isFinite(v))).toBe(true);

    const engine = new SaturnVPhysicsEngine("MAX_Q");
    const before = engine.getSnapshot();

    // Non-finite dtSec must return cleanly without hanging or mutating state
    const infStep = engine.step(Number.POSITIVE_INFINITY, IDLE_SATURN_V_ACTUATOR_COMMAND);
    expect(infStep.state.missionTimeSec).toBe(before.state.missionTimeSec);
    const nanStep = engine.step(Number.NaN, IDLE_SATURN_V_ACTUATOR_COMMAND);
    expect(nanStep.state.missionTimeSec).toBe(before.state.missionTimeSec);

    // Non-finite actuator fields must be sanitized to finite zeros
    const badCmd: SaturnVActuatorCommand = {
      enginesIgnited: true,
      throttleCmd: Number.NaN,
      centerEngineCutoff: false,
      commandedStage: 1,
      jettisonInterstage: false,
      jettisonLes: false,
      gimbalPitchRad: Number.POSITIVE_INFINITY,
      gimbalYawRad: Number.NEGATIVE_INFINITY,
      rollTorqueCmd: Number.NaN,
    };
    const afterBad = engine.step(0.1, badCmd);
    expect(Number.isFinite(afterBad.launch.engineThrustN)).toBe(true);
    expect(afterBad.launch.engineThrustN).toBe(0);
    expect(afterBad.launch.gimbalPitchRad).toBe(0);
    expect(afterBad.launch.gimbalYawRad).toBe(0);
    expect(afterBad.state.positionEnuM.every((v) => Number.isFinite(v))).toBe(true);
    expect(afterBad.state.velocityEnuMps.every((v) => Number.isFinite(v))).toBe(true);
    expect(afterBad.state.attitude.every((v) => Number.isFinite(v))).toBe(true);
    expect(afterBad.state.angularVelocityBodyRadPerSec.every((v) => Number.isFinite(v))).toBe(true);
  });
});

describe("SaturnVPhysicsEngine - Staging, Mass Flow Conservation & Companion Bodies", () => {
  it("conserves choked-nozzle mass flow and drops exact stage/interstage/LES masses while spawning ballistic CompanionBodyState objects", () => {
    const engine = new SaturnVPhysicsEngine("STAGING_S1C");
    const beforeBurn = engine.getSnapshot();
    const s1Spec = SATURN_V_STAGES[0];
    const s2Spec = SATURN_V_STAGES[1];

    // 1. Verify exact 5-engine & 4-engine (IECO) S-IC mass flow conservation
    const burn5Cmd: SaturnVActuatorCommand = {
      ...IDLE_SATURN_V_ACTUATOR_COMMAND,
      commandedStage: 1,
      enginesIgnited: true,
      throttleCmd: 1.0,
      centerEngineCutoff: false,
    };
    const after5 = engine.step(2.0, burn5Cmd);
    const expectedMdot5 = s1Spec.thrustVacN / (s1Spec.ispVacSec * STANDARD_G0);
    const consumed5 = beforeBurn.launch.stagePropellantKg - after5.launch.stagePropellantKg;
    expect(consumed5).toBeCloseTo(expectedMdot5 * 2.0, 1);

    const after4 = engine.step(2.0, { ...burn5Cmd, centerEngineCutoff: true });
    expect(after4.launch.enginesActive).toBe(4);
    const consumed4 = after5.launch.stagePropellantKg - after4.launch.stagePropellantKg;
    expect(consumed4).toBeCloseTo(expectedMdot5 * 0.8 * 2.0, 1);

    // 2. Stage 1 -> Stage 2 separation drops S-IC dry mass + remaining S-IC prop and spawns s1c-spent
    const massBeforeS1Sep = after4.state.mass.totalMassKg;
    const remS1Prop = after4.launch.stagePropellantKg;
    const afterS1Sep = engine.step(0.1, {
      ...burn5Cmd,
      commandedStage: 2,
      enginesIgnited: false,
      throttleCmd: 0,
    });
    expect(afterS1Sep.launch.activeStage).toBe(2);
    expect(massBeforeS1Sep - afterS1Sep.state.mass.totalMassKg).toBeCloseTo(
      s1Spec.dryMassKg + remS1Prop,
      1
    );
    expect(afterS1Sep.companionBodies.length).toBe(1);
    expect(afterS1Sep.companionBodies[0].id).toBe("s1c-spent");
    expect(afterS1Sep.companionBodies[0].docked).toBe(false);

    // Verify S-IC retro separation impulse (~3 m/s aft along -Z body)
    const relVelS1 = vecSub(
      afterS1Sep.companionBodies[0].velocityMps,
      afterS1Sep.state.velocityEnuMps
    );
    const relVelBody = quatInvRotateVec(afterS1Sep.state.attitude, relVelS1);
    expect(relVelBody[2]).toBeCloseTo(-3.0, 0);

    // 3. Interstage jettison drops exact 5,200 kg & spawns interstage-ring
    const massBeforeInterstage = afterS1Sep.state.mass.totalMassKg;
    const afterInterstage = engine.step(0.1, {
      ...IDLE_SATURN_V_ACTUATOR_COMMAND,
      commandedStage: 2,
      jettisonInterstage: true,
    });
    expect(afterInterstage.launch.interstageAttached).toBe(false);
    expect(massBeforeInterstage - afterInterstage.state.mass.totalMassKg).toBeCloseTo(
      SATURN_V_INTERSTAGE_MASS_KG,
      1
    );
    expect(afterInterstage.companionBodies.some((c) => c.id === "interstage-ring")).toBe(true);

    // 4. LES jettison drops exact 4,170 kg & spawns les-tower
    const massBeforeLes = afterInterstage.state.mass.totalMassKg;
    const afterLes = engine.step(0.1, {
      ...IDLE_SATURN_V_ACTUATOR_COMMAND,
      commandedStage: 2,
      jettisonInterstage: true,
      jettisonLes: true,
    });
    expect(afterLes.launch.lesAttached).toBe(false);
    expect(massBeforeLes - afterLes.state.mass.totalMassKg).toBeCloseTo(SATURN_V_LES_MASS_KG, 1);
    expect(afterLes.companionBodies.some((c) => c.id === "les-tower")).toBe(true);

    // 5. Stage 2 -> Stage 3 separation drops S-II dry mass + S-II prop and spawns s2-spent
    const massBeforeS2Sep = afterLes.state.mass.totalMassKg;
    const remS2Prop = afterLes.launch.stagePropellantKg;
    const afterS2Sep = engine.step(0.1, {
      ...IDLE_SATURN_V_ACTUATOR_COMMAND,
      commandedStage: 3,
      jettisonInterstage: true,
      jettisonLes: true,
    });
    expect(afterS2Sep.launch.activeStage).toBe(3);
    expect(massBeforeS2Sep - afterS2Sep.state.mass.totalMassKg).toBeCloseTo(
      s2Spec.dryMassKg + remS2Prop,
      1
    );
    expect(afterS2Sep.companionBodies.some((c) => c.id === "s2-spent")).toBe(true);

    // Confirm remaining Stage 3 mass equals S-IVB dry + full S-IVB prop + orbital payload
    const expectedS3Total =
      SATURN_V_STAGES[2].dryMassKg +
      SATURN_V_STAGES[2].propellantMassKg +
      APOLLO_STACK_ORBIT_PAYLOAD_MASS_KG;
    expect(afterS2Sep.state.mass.totalMassKg).toBeCloseTo(expectedS3Total, 1);

    // Propagate 5 seconds and confirm companion stages drift further behind and tumble
    const s1PosBefore = afterS2Sep.companionBodies[0].positionM;
    const s1AttBefore = afterS2Sep.companionBodies[0].attitude;
    const later = engine.step(5.0, {
      ...IDLE_SATURN_V_ACTUATOR_COMMAND,
      commandedStage: 3,
      enginesIgnited: true,
      throttleCmd: 1.0,
      jettisonInterstage: true,
      jettisonLes: true,
    });
    const s1Later = later.companionBodies.find((c) => c.id === "s1c-spent");
    expect(s1Later).toBeDefined();
    expect(vecNorm(vecSub(s1Later!.positionM, s1PosBefore))).toBeGreaterThan(1_000);
    expect(vecNorm(vecSub(s1Later!.positionM, later.state.positionEnuM))).toBeGreaterThan(120);
    // Attitude changed due to tumble
    const dotQ =
      s1AttBefore[0] * s1Later!.attitude[0] +
      s1AttBefore[1] * s1Later!.attitude[1] +
      s1AttBefore[2] * s1Later!.attitude[2] +
      s1AttBefore[3] * s1Later!.attitude[3];
    expect(Math.abs(dotQ)).toBeLessThan(0.999);
  });
});

describe("SaturnVPhysicsEngine - Max-Q & Full 3-Stage Open-Loop Ascent to Earth Parking Orbit", () => {
  /**
   * Minimal open-loop attitude-tracking TVC PD controller used purely by the test harness
   * to follow a realistic SA-506 pitch-profile table along 72 deg launch azimuth from pad
   * to 185 km Earth parking orbit, verifying Max-Q loads, aero asymmetry torque, and total
   * 3-stage delta-V / S-IVB TLI propellant margin.
   */
  it("passes through Max-Q (25-42 kPa near Mach 1.3-2.0) with non-zero aero asymmetry torque and reaches > 7,800 m/s orbital speed with > 50,000 kg S-IVB margin", () => {
    const engine = new SaturnVPhysicsEngine("LAUNCH_FULL");

    const azRad = 72.0 * DEG_TO_RAD;
    const downrange0: Vec3 = [Math.sin(azRad), Math.cos(azRad), 0];
    const port0: Vec3 = [-Math.cos(azRad), Math.sin(azRad), 0];

    // Simple piecewise-linear open-loop SA-506 pitch schedule (angle from local vertical, deg)
    // Includes authentic Saturn V S-II lofting while S-II TWR is ~0.78 before leveling off into orbit
    const pitchTable: readonly (readonly [number, number])[] = [
      [0, 0],
      [12, 0],
      [25, 4.0],
      [45, 13.0],
      [75, 28.0],
      [105, 43.0],
      [135, 54.0],
      [162, 58.0],
      [220, 60.0],
      [340, 68.0],
      [460, 78.0],
      [548, 84.0],
      [620, 88.0],
      [700, 90.0],
    ];

    const samplePitchDeg = (t: number): number => {
      if (t <= pitchTable[0][0]) return pitchTable[0][1];
      for (let i = 0; i < pitchTable.length - 1; i++) {
        const [t0, p0] = pitchTable[i];
        const [t1, p1] = pitchTable[i + 1];
        if (t >= t0 && t <= t1) {
          return p0 + ((p1 - p0) * (t - t0)) / (t1 - t0);
        }
      }
      return pitchTable[pitchTable.length - 1][1];
    };

    const dt = 0.1;
    let maxQPa = 0;
    let machAtMaxQ = 0;
    let altAtMaxQ = 0;
    let asymTorqueAtMaxQ = 0;
    let snap = engine.getSnapshot();

    // Fly up to T+760 s (stopping as soon as inertial speed >= 7,850 m/s in S-IVB burn)
    for (let step = 0; step < 7600; step++) {
      const t = snap.state.missionTimeSec;
      const stage: 1 | 2 | 3 | 4 = t < 161.6 ? 1 : t < 546.8 ? 2 : 3;
      const centerCutoff = (stage === 1 && t >= 135.2) || (stage === 2 && t >= 460.6);
      const jettisonInterstage = t >= 191.6;
      const jettisonLes = t >= 197.9;
      // 0.8 s staging coast between S-IC/S-II and S-II/S-IVB
      const inStagingCoast = (t >= 161.6 && t < 162.4) || (t >= 546.8 && t < 547.8);

      // Desired nose direction in ENU along local curved 72 deg azimuth vertical plane
      const localUp = getEarthLocalUpUnitEnu(snap.state.positionEnuM);
      // Local downrange unit orthogonal to localUp in the 72 deg azimuth plane
      const dotUpDown = vecDot(downrange0, localUp);
      const localDownRaw: Vec3 = [
        downrange0[0] - dotUpDown * localUp[0],
        downrange0[1] - dotUpDown * localUp[1],
        downrange0[2] - dotUpDown * localUp[2],
      ];
      const localDownNorm = vecNorm(localDownRaw);
      const localDown: Vec3 = [
        localDownRaw[0] / localDownNorm,
        localDownRaw[1] / localDownNorm,
        localDownRaw[2] / localDownNorm,
      ];

      const targetPitchRad = samplePitchDeg(t) * DEG_TO_RAD;
      const targetZEnu: Vec3 = [
        Math.cos(targetPitchRad) * localUp[0] + Math.sin(targetPitchRad) * localDown[0],
        Math.cos(targetPitchRad) * localUp[1] + Math.sin(targetPitchRad) * localDown[1],
        Math.cos(targetPitchRad) * localUp[2] + Math.sin(targetPitchRad) * localDown[2],
      ];

      // Express target nose vector in current body frame to derive pitch/yaw attitude error
      const targetZBody = quatInvRotateVec(snap.state.attitude, targetZEnu);
      // Pitch error (+Y): desired +Z tilted toward +X means targetZBody[0] > 0
      const pitchErr = Math.atan2(targetZBody[0], Math.max(targetZBody[2], 0.1));
      // Yaw error (+X): desired +Z tilted toward -Y means targetZBody[1] < 0
      const yawErr = Math.atan2(-targetZBody[1], Math.max(targetZBody[2], 0.1));

      // Roll alignment to 72 deg azimuth after T+10 s (align body +Y with port0)
      const bodyYEnu = quatRotateVec(snap.state.attitude, [0, 1, 0]);
      const bodyXEnu = quatRotateVec(snap.state.attitude, [1, 0, 0]);
      const rollErr =
        t < 10 ? 0 : Math.atan2(-vecDot(bodyXEnu, port0), Math.max(vecDot(bodyYEnu, port0), -1));

      const omega = snap.state.angularVelocityBodyRadPerSec;
      const kp = stage === 1 ? 0.6 : 0.45;
      const kd = stage === 1 ? 1.4 : 1.1;

      const gimbalPitchRad = clamp(kp * pitchErr - kd * omega[1], -0.085, 0.085);
      const gimbalYawRad = clamp(kp * yawErr - kd * omega[0], -0.085, 0.085);
      const rollTorqueCmd = clamp(1.2 * rollErr - 2.0 * omega[2], -1, 1);

      snap = engine.step(dt, {
        enginesIgnited: !inStagingCoast,
        throttleCmd: inStagingCoast ? 0 : 1.0,
        centerEngineCutoff: centerCutoff,
        commandedStage: stage,
        jettisonInterstage,
        jettisonLes,
        gimbalPitchRad,
        gimbalYawRad,
        rollTorqueCmd,
      });

      if (snap.launch.aero.dynamicPressurePa > maxQPa) {
        maxQPa = snap.launch.aero.dynamicPressurePa;
        machAtMaxQ = snap.launch.aero.machNumber;
        altAtMaxQ = snap.state.altitudeM;
        asymTorqueAtMaxQ = vecNorm(snap.launch.aero.aeroAsymmetryTorqueBodyNm);
      }

      if (stage === 3) {
        const inertial = localEnuToBodyInertial(
          snap.state.positionEnuM,
          snap.state.velocityEnuMps,
          EARTH_KSC_FRAME_DESCRIPTOR
        );
        if (vecNorm(inertial.vInertialMps) >= 7_850) {
          break;
        }
      }
    }

    // 1. Verify realistic Max-Q flight regime & non-zero instrumentation aero asymmetry torque
    expect(maxQPa).toBeGreaterThan(25_000);
    expect(maxQPa).toBeLessThan(42_000);
    expect(machAtMaxQ).toBeGreaterThan(1.2);
    expect(machAtMaxQ).toBeLessThan(2.1);
    expect(altAtMaxQ).toBeGreaterThan(10_000);
    expect(altAtMaxQ).toBeLessThan(17_000);
    expect(asymTorqueAtMaxQ).toBeGreaterThan(1e6);

    // 2. Verify orbital insertion speed (> 7,800 m/s inertial) & > 50,000 kg S-IVB TLI margin
    const finalInertial = localEnuToBodyInertial(
      snap.state.positionEnuM,
      snap.state.velocityEnuMps,
      EARTH_KSC_FRAME_DESCRIPTOR
    );
    const vInertial = vecNorm(finalInertial.vInertialMps);
    expect(vInertial).toBeGreaterThan(7_800);
    expect(snap.state.altitudeM).toBeGreaterThan(140_000);
    expect(snap.launch.activeStage).toBe(3);
    expect(snap.launch.stagePropellantKg).toBeGreaterThan(50_000);
    expect(snap.companionBodies.length).toBe(4); // s1c-spent, interstage-ring, les-tower, s2-spent
  });
});
