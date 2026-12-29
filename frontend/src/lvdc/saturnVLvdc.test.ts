import { describe, expect, it } from "vitest";
import {
  EARTH_KSC_FRAME_DESCRIPTOR,
  EARTH_MU,
  EARTH_RADIUS,
  RAD_TO_DEG,
  ZERO_VEC3,
  localEnuToBodyInertial,
  type LaunchScenarioPreset,
  type LvdcSnapshot,
  type LvdcAuthority,
  type St124mReading,
  type Vec3,
} from "../contracts";
import {
  CislunarPhysicsEngine,
  SaturnVPhysicsEngine,
  clamp,
  kscEnuToEci,
  quatMul,
  quatRotateVec,
  st124mAxes,
  vecCross,
  vecDot,
  vecNorm,
  type SaturnVActuatorCommand,
  type SaturnVStepResult,
} from "../physics";
import { cislunarCheckpoint } from "../mission-control";
import { launchTargets } from "../mission-control/launchTargets";
import { referenceMission } from "../mission-control/referenceMission";
import { InstrumentUnit } from "../sim/instrumentUnit";
import {
  LVDC_ROLL_TORQUE_FULL_SCALE_NM,
  SaturnVLvdc,
  type LvdcCheckpoint,
  type LvdcLaunchCommand,
  type LvdcLaunchSensors,
  type LvdcOrbitSensors,
} from "./index";

const FIXED_TICK_SEC = 0.025;

interface EarthOrbitElements {
  readonly peKm: number;
  readonly apKm: number;
  readonly inclinationDeg: number;
  readonly eccentricity: number;
  readonly inertialSpeedMps: number;
  readonly altitudeKm: number;
}

function computeEarthOrbitElements(step: SaturnVStepResult): EarthOrbitElements {
  const {
    rInertialM: r,
    vInertialMps: v,
    spinPoleUnit: pole,
  } = localEnuToBodyInertial(
    step.state.positionEnuM,
    step.state.velocityEnuMps,
    EARTH_KSC_FRAME_DESCRIPTOR
  );

  const rMag = vecNorm(r);
  const vMag = vecNorm(v);
  const hVec = vecCross(r, v);
  const hMag = vecNorm(hVec);
  const eps = 0.5 * vMag * vMag - EARTH_MU / rMag;
  const a = -EARTH_MU / (2 * eps);

  const vxh = vecCross(v, hVec);
  const ecc = Math.hypot(
    vxh[0] / EARTH_MU - r[0] / rMag,
    vxh[1] / EARTH_MU - r[1] / rMag,
    vxh[2] / EARTH_MU - r[2] / rMag
  );

  const peKm = (a * (1 - ecc) - EARTH_RADIUS) / 1_000;
  const apKm = (a * (1 + ecc) - EARTH_RADIUS) / 1_000;
  const cosInc = clamp(vecDot(hVec, pole) / Math.max(hMag, 1e-6), -1, 1);
  const inclinationDeg = Math.acos(cosInc) * RAD_TO_DEG;

  return {
    peKm,
    apKm,
    inclinationDeg,
    eccentricity: ecc,
    inertialSpeedMps: vMag,
    altitudeKm: step.state.altitudeM / 1_000,
  };
}

/** Platform at rest with the vehicle upright on the launch axes. */
const LEVEL: St124mReading = {
  gimbalAnglesRad: ZERO_VEC3,
  velocityPulses: ZERO_VEC3,
  bodyRatesRadPerSec: ZERO_VEC3,
};

const S1C_SENSORS: LvdcLaunchSensors = {
  missionTimeSec: 70,
  activeStage: 1,
  stagePropellantKg: 1_200_000,
  stagePropellantPct: 55,
  inertial: LEVEL,
  holdDownReleased: true,
  interstageAttached: true,
  lesAttached: true,
  centerEngineCutoff: false,
  engineStopDiscrete: false,
};

const ORBIT_SENSORS: LvdcOrbitSensors = {
  missionTimeSec: 1_200,
  stackConfig: "SIVB_STACK",
  s4bPropellantKg: 68_000,
  inertial: LEVEL,
  engineStopDiscrete: false,
};

const PARKING_RADIUS_M = EARTH_RADIUS + 185_200;

/** In parking orbit at `missionTimeSec`. */
function parkingOrbit(missionTimeSec: number): LvdcCheckpoint {
  return {
    missionTimeSec,
    stage: 4,
    positionEciM: [PARKING_RADIUS_M, 0, 0],
    velocityEciMps: [0, Math.sqrt(EARTH_MU / PARKING_RADIUS_M), 0],
  };
}

function lvdcToSaturnVActuator(
  cmd: LvdcLaunchCommand,
  lvdcSnap: LvdcSnapshot
): SaturnVActuatorCommand {
  return {
    enginesIgnited: cmd.ignited,
    throttleCmd: cmd.throttleCmd,
    centerEngineCutoff: cmd.centerEngineCutoff,
    commandedStage: lvdcSnap.activeStage,
    jettisonInterstage: cmd.jettisonInterstage,
    jettisonLes: cmd.jettisonLes,
    gimbalPitchRad: cmd.gimbalPitchRad,
    gimbalYawRad: cmd.gimbalYawRad,
    rollTorqueCmd: clamp(cmd.rcsTorqueCmdBodyNm[2] / LVDC_ROLL_TORQUE_FULL_SCALE_NM, -1, 1),
  };
}

function flyLaunchClosedLoop(
  preset: LaunchScenarioPreset,
  totalSec: number,
  callerDtSec: number
): {
  readonly physics: SaturnVPhysicsEngine;
  readonly unit: InstrumentUnit;
  readonly finalStep: SaturnVStepResult;
  readonly secoStep: SaturnVStepResult | null;
  readonly maxQPa: number;
  readonly maxQTimeSec: number;
  readonly aoaAtMaxQDeg: number;
  readonly milestones: {
    sawHoldDownHold: boolean;
    sawHoldDownRelease: boolean;
    sawIeco: boolean;
    sawS1cSep: boolean;
    sawInterstageJett: boolean;
    sawLesJett: boolean;
    sawCeco: boolean;
    sawS2Sep: boolean;
    sawSeco1: boolean;
  };
} {
  const physics = new SaturnVPhysicsEngine(preset);
  let stepRes = physics.getSnapshot();
  const unit = new InstrumentUnit();
  if (preset === "LAUNCH_FULL") unit.prepareForLaunch(stepRes.state);
  else unit.loadLaunchCheckpoint(stepRes.state, stepRes.launch.activeStage);

  let maxQPa = 0;
  let maxQTimeSec = 0;
  let aoaAtMaxQDeg = 0;
  let secoStep: SaturnVStepResult | null = null;

  const milestones = {
    sawHoldDownHold: !stepRes.launch.holdDownReleased,
    sawHoldDownRelease: stepRes.launch.holdDownReleased,
    sawIeco: false,
    sawS1cSep: false,
    sawInterstageJett: !stepRes.launch.interstageAttached,
    sawLesJett: !stepRes.launch.lesAttached,
    sawCeco: false,
    sawS2Sep: false,
    sawSeco1: false,
  };

  let residual = 0;
  const outerSteps = Math.round(totalSec / callerDtSec);

  for (let outer = 0; outer < outerSteps; outer++) {
    residual += callerDtSec;
    while (residual >= FIXED_TICK_SEC - 1e-12) {
      residual = Math.max(0, residual - FIXED_TICK_SEC);
      const { missionTimeSec } = stepRes.state;
      const cmd = unit.stepLaunch(
        FIXED_TICK_SEC,
        missionTimeSec,
        stepRes.launch,
        false,
        "LVDC_PRIMARY"
      );
      const lvdcSnap = unit.getSnapshot("LVDC_PRIMARY");
      const act = lvdcToSaturnVActuator(cmd, lvdcSnap);
      stepRes = physics.step(FIXED_TICK_SEC, act);
      unit.senseLaunch(FIXED_TICK_SEC, stepRes.state);

      const l = stepRes.launch;
      if (l.aero.dynamicPressurePa > maxQPa) {
        maxQPa = l.aero.dynamicPressurePa;
        maxQTimeSec = stepRes.state.missionTimeSec;
        aoaAtMaxQDeg = l.aero.angleOfAttackDeg;
      }
      if (l.holdDownReleased) milestones.sawHoldDownRelease = true;
      if (l.activeStage === 1 && l.centerEngineCutoff) milestones.sawIeco = true;
      if (l.activeStage >= 2) milestones.sawS1cSep = true;
      if (!l.interstageAttached) milestones.sawInterstageJett = true;
      if (!l.lesAttached) milestones.sawLesJett = true;
      if (l.activeStage === 2 && l.centerEngineCutoff) milestones.sawCeco = true;
      if (l.activeStage >= 3) milestones.sawS2Sep = true;
      if (l.activeStage === 4 && secoStep === null) {
        milestones.sawSeco1 = true;
        secoStep = stepRes;
      }
    }
  }

  return {
    physics,
    unit,
    finalStep: stepRes,
    secoStep,
    maxQPa,
    maxQTimeSec,
    aoaAtMaxQDeg,
    milestones,
  };
}

function flyTliAndCoastToPerilune(preset: "TLI_FULL" | "TLI_BURN"): {
  readonly sawPreIgnHold: boolean;
  readonly sawTliBurn: boolean;
  readonly seco2TimeSec: number;
  readonly seco2SpeedMps: number;
  readonly integratedDvMps: number;
  readonly minMoonAltKm: number;
  readonly sawFarSideLos: boolean;
  readonly losAtPerilune: boolean;
  readonly postSecoSnap: LvdcSnapshot;
} {
  const physics = new CislunarPhysicsEngine(cislunarCheckpoint(preset));
  let stepRes = physics.getSnapshot();
  const { tli } = referenceMission();
  const unit = new InstrumentUnit();
  unit.loadOrbitCheckpoint(stepRes.state.attitude, {
    missionTimeSec: stepRes.state.missionTimeSec,
    stage: 4,
    positionEciM: stepRes.state.positionEnuM,
    velocityEciMps: stepRes.state.velocityEnuMps,
    injection: { tIgnSec: tli.tIgnSec, deltaVMps: tli.deltaVMps },
  });

  let sawPreIgnHold = false;
  let sawTliBurn = false;
  let seco2TimeSec = -1;
  let seco2SpeedMps = 0;
  let integratedDvMps = 0;

  for (let i = 0; i < Math.round(345 / FIXED_TICK_SEC); i++) {
    const aMag = vecNorm(stepRes.state.imu.sensedAccelBodyMps2);
    if (sawTliBurn && seco2TimeSec < 0 && aMag > 0.5) {
      integratedDvMps += aMag * FIXED_TICK_SEC;
    }

    const cmd = unit.stepOrbit(FIXED_TICK_SEC, stepRes, false, "LVDC_PRIMARY");
    const snap = unit.getSnapshot("LVDC_PRIMARY");

    if (snap.mode === "ORBIT_HOLD" && !cmd.seco2Complete) sawPreIgnHold = true;
    if (snap.mode === "TLI_IGM" && cmd.ignited && cmd.engineId === "J2_TLI") {
      sawTliBurn = true;
    }

    stepRes = physics.step(FIXED_TICK_SEC, {
      engineId: cmd.engineId,
      ignited: cmd.ignited,
      gimbalPitchRad: cmd.gimbalPitchRad,
      gimbalYawRad: cmd.gimbalYawRad,
      rcsTorqueCmdBodyNm: cmd.rcsTorqueCmdBodyNm,
      rcsTranslationCmdBodyN: ZERO_VEC3,
      vgoMps: snap.velocityToGoMps,
    });
    unit.senseOrbit(FIXED_TICK_SEC, stepRes.state);

    if (cmd.seco2Complete && seco2TimeSec < 0) {
      seco2TimeSec = stepRes.state.missionTimeSec;
      seco2SpeedMps = stepRes.cislunar.earthSpeedMps;
      break;
    }
  }

  const postSecoSnap = unit.getSnapshot("LVDC_PRIMARY");

  let minMoonAltM = Number.POSITIVE_INFINITY;
  let losAtPerilune = false;
  let sawFarSideLos = false;

  for (let step = 0; step < 30_000; step++) {
    stepRes = physics.stepCoast(10.0, { ptcRollActive: true });
    const altM = stepRes.cislunar.moonAltitudeM;
    if (stepRes.cislunar.losBehindMoon) {
      sawFarSideLos = true;
    }
    if (altM < minMoonAltM) {
      minMoonAltM = altM;
      losAtPerilune = stepRes.cislunar.losBehindMoon;
    }
    if (minMoonAltM < 5_000_000 && altM > minMoonAltM + 250_000) {
      break;
    }
    if (stepRes.state.missionTimeSec > 95 * 3_600) break;
  }

  return {
    sawPreIgnHold,
    sawTliBurn,
    seco2TimeSec,
    seco2SpeedMps,
    integratedDvMps,
    minMoonAltKm: minMoonAltM / 1_000,
    sawFarSideLos,
    losAtPerilune,
    postSecoSnap,
  };
}

describe("IBM Saturn V LVDC & ST-124M Inertial Platform (pure-TS)", () => {
  it("flies LAUNCH_FULL closed-loop with SaturnVPhysicsEngine into circular 160–235 km Earth Parking Orbit", () => {
    const run = flyLaunchClosedLoop("LAUNCH_FULL", 740, 1.0);

    expect(run.secoStep).not.toBeNull();
    const orbit = computeEarthOrbitElements(run.secoStep!);
    const lvdcSnap = run.unit.getSnapshot("LVDC_PRIMARY");

    // 1. All Apollo 11 Saturn V launch milestones fired autonomously
    expect(run.milestones.sawHoldDownHold).toBe(true);
    expect(run.milestones.sawHoldDownRelease).toBe(true);
    expect(run.milestones.sawIeco).toBe(true);
    expect(run.milestones.sawS1cSep).toBe(true);
    expect(run.milestones.sawInterstageJett).toBe(true);
    expect(run.milestones.sawLesJett).toBe(true);
    expect(run.milestones.sawCeco).toBe(true);
    expect(run.milestones.sawS2Sep).toBe(true);
    expect(run.milestones.sawSeco1).toBe(true);

    // 2. Max-Q atmospheric regime with low AoA load relief
    expect(run.maxQPa).toBeGreaterThan(20_000);
    expect(run.maxQPa).toBeLessThan(45_000);
    expect(Math.abs(run.aoaAtMaxQDeg)).toBeLessThan(5.0);

    // 3. Circular Earth Parking Orbit & > 50,000 kg S-IVB TLI propellant margin
    expect(orbit.peKm).toBeGreaterThanOrEqual(160);
    expect(orbit.apKm).toBeLessThanOrEqual(235);
    expect(orbit.inclinationDeg).toBeGreaterThanOrEqual(30);
    expect(orbit.inclinationDeg).toBeLessThanOrEqual(35);
    expect(run.secoStep!.launch.stagePropellantKg).toBeGreaterThan(50_000);
    expect(run.finalStep.launch.activeStage).toBe(4);
    expect(run.finalStep.launch.enginesActive).toBe(0);

    // 4. The orbit lies in the planned plane, and the LVDC knows where it is without being told
    expect(lvdcSnap.mode).toBe("ORBIT_HOLD");
    expect(lvdcSnap.authority).toBe("LVDC_PRIMARY");
    expect(lvdcSnap.activeStage).toBe(4);
    expect(lvdcSnap.discreteFlags.engineCutoff).toBe(true);
    expect(lvdcSnap.velocityToGoMps).toBe(0);
    expect(lvdcSnap.timeToCutoffSec).toBe(0);
    expect(Math.abs(lvdcSnap.navAltitudeM - run.finalStep.state.altitudeM)).toBeLessThan(200);
    const finalOrbit = computeEarthOrbitElements(run.finalStep);
    expect(Math.abs(lvdcSnap.navSpeedMps - finalOrbit.inertialSpeedMps)).toBeLessThan(0.5);
    const { state } = run.finalStep;
    const eci = kscEnuToEci(
      state.positionEnuM,
      state.velocityEnuMps,
      state.attitude,
      state.missionTimeSec
    );
    const { inclinationRad: inc, ascendingNodeRad: node } = launchTargets();
    const target: Vec3 = [
      Math.sin(inc) * Math.sin(node),
      -Math.sin(inc) * Math.cos(node),
      Math.cos(inc),
    ];
    const h = vecCross(eci.positionEciM, eci.velocityEciMps);
    const planeErrorDeg = Math.acos(Math.min(1, vecDot(h, target) / vecNorm(h))) * RAD_TO_DEG;
    expect(planeErrorDeg).toBeLessThan(0.05);
  });

  it("flies all mid-flight Launch presets (MAX_Q, STAGING_S1C, SII_BURN, ORBIT_INSERT) into circular 160–235 km EPO", () => {
    const cases: readonly { preset: LaunchScenarioPreset; durationSec: number }[] = [
      { preset: "MAX_Q", durationSec: 690 },
      { preset: "STAGING_S1C", durationSec: 630 },
      { preset: "SII_BURN", durationSec: 570 },
      { preset: "ORBIT_INSERT", durationSec: 150 },
    ];

    for (const { preset, durationSec } of cases) {
      const run = flyLaunchClosedLoop(preset, durationSec, 1.0);
      expect(run.secoStep, `${preset} should reach SECO-1`).not.toBeNull();
      const orbit = computeEarthOrbitElements(run.secoStep!);
      expect(orbit.peKm, `${preset} perigee`).toBeGreaterThanOrEqual(160);
      expect(orbit.apKm, `${preset} apogee`).toBeLessThanOrEqual(235);
      expect(orbit.inclinationDeg, `${preset} inclination`).toBeGreaterThanOrEqual(30);
      expect(orbit.inclinationDeg, `${preset} inclination`).toBeLessThanOrEqual(35);
      expect(run.secoStep!.launch.stagePropellantKg, `${preset} S-IVB margin`).toBeGreaterThan(
        50_000
      );
      expect(run.finalStep.launch.activeStage).toBe(4);
    }
  });

  it("is bit-deterministic on LAUNCH_FULL: 1x (0.016 s) vs 8x (0.128 s) produces bit-identical orbit", () => {
    const run1x = flyLaunchClosedLoop("LAUNCH_FULL", 736, 0.016);
    const run8x = flyLaunchClosedLoop("LAUNCH_FULL", 736, 0.128);

    expect(run1x.secoStep).not.toBeNull();
    expect(run8x.secoStep).not.toBeNull();
    expect(run8x.finalStep.state.positionEnuM).toEqual(run1x.finalStep.state.positionEnuM);
    expect(run8x.finalStep.state.velocityEnuMps).toEqual(run1x.finalStep.state.velocityEnuMps);
    expect(run8x.finalStep.launch.stagePropellantKg).toBe(run1x.finalStep.launch.stagePropellantKg);
    expect(run8x.unit.getSnapshot("LVDC_PRIMARY").cycleCount).toBe(
      run1x.unit.getSnapshot("LVDC_PRIMARY").cycleCount
    );
  });

  it("flies TLI_FULL and TLI_BURN closed-loop strictly via ST-124M nav -> SECO-2 -> a pass close enough to the Moon for a midcourse correction to fix", () => {
    const tliFull = flyTliAndCoastToPerilune("TLI_FULL");
    expect(tliFull.sawPreIgnHold).toBe(true);
    expect(tliFull.sawTliBurn).toBe(true);
    const { tli } = referenceMission();
    expect(Math.abs(tliFull.seco2TimeSec - tli.cutoff.tSec)).toBeLessThan(1);
    expect(tliFull.integratedDvMps).toBeGreaterThan(tli.deltaVMps - 5);
    expect(tliFull.integratedDvMps).toBeLessThan(tli.deltaVMps + 5);
    expect(tliFull.seco2SpeedMps).toBeGreaterThan(10_840);
    expect(tliFull.seco2SpeedMps).toBeLessThan(10_910);
    expect(tliFull.postSecoSnap.mode).toBe("ORBIT_HOLD");
    expect(tliFull.postSecoSnap.discreteFlags.engineCutoff).toBe(true);
    expect(tliFull.postSecoSnap.velocityToGoMps).toBe(0);
    expect(tliFull.minMoonAltKm).toBeLessThan(3_000);

    // TLI_BURN ignites immediately (no 10 s pre-ignition hold) and passes close to the Moon
    const tliBurn = flyTliAndCoastToPerilune("TLI_BURN");
    expect(tliBurn.sawPreIgnHold).toBe(false);
    expect(tliBurn.sawTliBurn).toBe(true);
    expect(tliBurn.integratedDvMps).toBeGreaterThan(tli.deltaVMps - 5);
    expect(tliBurn.integratedDvMps).toBeLessThan(tli.deltaVMps + 5);
    expect(tliBurn.minMoonAltKm).toBeLessThan(3_000);
  });

  it("stays detached once the spacecraft has left, and on DETACHED authority", () => {
    const lvdc = new SaturnVLvdc(launchTargets());

    lvdc.loadCheckpoint(launchTargets(), { ...parkingOrbit(20_000), detached: true });
    expect(lvdc.getSnapshot("LVDC_PRIMARY").mode).toBe("DETACHED");
    expect(lvdc.getSnapshot("LVDC_PRIMARY").authority).toBe("DETACHED");
    expect(lvdc.getSnapshot("LVDC_PRIMARY").discreteFlags.engineCutoff).toBe(true);

    lvdc.loadCheckpoint(launchTargets(), parkingOrbit(1_200));
    expect(lvdc.stepOrbit(FIXED_TICK_SEC, ORBIT_SENSORS, "LVDC_PRIMARY").seco2Complete).toBe(false);
    for (const stackConfig of ["CSM_FREE_TDE", "SIVB_STACK"] as const) {
      const cmd = lvdc.stepOrbit(FIXED_TICK_SEC, { ...ORBIT_SENSORS, stackConfig }, "LVDC_PRIMARY");
      expect(cmd).toEqual({
        engineId: "NONE",
        ignited: false,
        gimbalPitchRad: 0,
        gimbalYawRad: 0,
        rcsTorqueCmdBodyNm: ZERO_VEC3,
        seco2Complete: true,
      });
      expect(lvdc.getSnapshot("LVDC_PRIMARY").mode).toBe("DETACHED");
    }

    lvdc.resetForLaunch(launchTargets());
    const launchDetached = lvdc.stepLaunch(FIXED_TICK_SEC, S1C_SENSORS, "DETACHED");
    expect(launchDetached.ignited).toBe(false);
    expect(launchDetached.throttleCmd).toBe(0);
    expect(launchDetached.rcsTorqueCmdBodyNm).toEqual(ZERO_VEC3);
    expect(launchDetached.stageSeparate).toBe(false);
    expect(lvdc.getSnapshot("LVDC_PRIMARY").mode).toBe("DETACHED");
  });

  it("starts with clean TVC integrators when it takes over again from the CMC", () => {
    const offsetPitch = (reading: St124mReading): St124mReading => ({
      ...reading,
      gimbalAnglesRad: [reading.gimbalAnglesRad[0] - 0.05, 0, 0],
    });
    const lvdc = new SaturnVLvdc(launchTargets());
    const windUpAndResume = (step: (authority: LvdcAuthority) => { gimbalPitchRad: number }) => {
      for (let i = 0; i < 100; i++) step("LVDC_PRIMARY");
      const woundUp = step("LVDC_PRIMARY").gimbalPitchRad;
      for (let i = 0; i < 100; i++) step("CMC_BACKUP");
      expect(lvdc.getSnapshot("CMC_BACKUP").authority).toBe("CMC_BACKUP");
      const backup = step("CMC_BACKUP").gimbalPitchRad;
      const resumed = step("LVDC_PRIMARY").gimbalPitchRad;
      expect(Math.abs(woundUp - backup)).toBeGreaterThan(0.01);
      expect(Math.abs(resumed - backup)).toBeLessThan(0.002);
    };

    // S-II, three degrees off the pitch it asks for
    const physics = new SaturnVPhysicsEngine("SII_BURN");
    const { state } = physics.getSnapshot();
    const eci = kscEnuToEci(
      state.positionEnuM,
      state.velocityEnuMps,
      state.attitude,
      state.missionTimeSec
    );
    lvdc.loadCheckpoint(launchTargets(), {
      missionTimeSec: state.missionTimeSec,
      stage: 2,
      positionEciM: eci.positionEciM,
      velocityEciMps: eci.velocityEciMps,
    });
    const s2: LvdcLaunchSensors = {
      ...S1C_SENSORS,
      missionTimeSec: state.missionTimeSec,
      activeStage: 2,
      stagePropellantKg: 300_000,
    };
    lvdc.stepLaunch(FIXED_TICK_SEC, s2, "LVDC_PRIMARY");
    const [upAtPad, rightOfPad, downrange] = st124mAxes(launchTargets());
    const radial = vecDot(eci.positionEciM, upAtPad) / vecNorm(eci.positionEciM);
    const along = vecDot(eci.positionEciM, downrange) / vecNorm(eci.positionEciM);
    expect(rightOfPad).toHaveLength(3);
    const pitchRad =
      Math.atan2(along, radial) + lvdc.getSnapshot("LVDC_PRIMARY").igmPitchCmdDeg / RAD_TO_DEG;
    const offset = offsetPitch({ ...LEVEL, gimbalAnglesRad: [pitchRad, 0, 0] });
    windUpAndResume((authority) =>
      lvdc.stepLaunch(FIXED_TICK_SEC, { ...s2, inertial: offset }, authority)
    );

    // The injection burn, three degrees off the velocity vector
    lvdc.loadCheckpoint(launchTargets(), parkingOrbit(1_200));
    expect(lvdc.commandInjection({ tIgnSec: 1_200, deltaVMps: 3_000 })).toBe(true);
    const held = lvdc.orbitAttitudeCommand();
    const [up, , down] = st124mAxes(launchTargets());
    const nose = quatRotateVec(held, [0, 0, 1]);
    const alongVelocity = Math.atan2(vecDot(nose, down), vecDot(nose, up));
    const tli = {
      ...ORBIT_SENSORS,
      inertial: offsetPitch({ ...LEVEL, gimbalAnglesRad: [alongVelocity, 0, 0] }),
    };
    windUpAndResume((authority) => {
      const command = lvdc.stepOrbit(FIXED_TICK_SEC, tli, authority);
      expect(command.ignited).toBe(true);
      return command;
    });
  });

  it("obeys the engine stop at once, in ascent and in the injection burn", () => {
    const lvdc = new SaturnVLvdc(launchTargets());
    const stopped = lvdc.stepLaunch(
      FIXED_TICK_SEC,
      { ...S1C_SENSORS, engineStopDiscrete: true },
      "LVDC_PRIMARY"
    );
    expect([stopped.ignited, stopped.throttleCmd]).toEqual([false, 0]);
    expect([stopped.gimbalPitchRad, stopped.gimbalYawRad]).toEqual([0, 0]);
    expect(lvdc.getSnapshot("LVDC_PRIMARY").discreteFlags.engineCutoff).toBe(true);

    lvdc.loadCheckpoint(launchTargets(), {
      ...parkingOrbit(1_200),
      injection: { tIgnSec: 1_200, deltaVMps: 3_170 },
    });
    expect(lvdc.stepOrbit(FIXED_TICK_SEC, ORBIT_SENSORS, "LVDC_PRIMARY").ignited).toBe(true);
    const cmd = lvdc.stepOrbit(
      FIXED_TICK_SEC,
      { ...ORBIT_SENSORS, engineStopDiscrete: true },
      "LVDC_PRIMARY"
    );
    expect([cmd.engineId, cmd.ignited]).toEqual(["NONE", false]);
    expect(lvdc.getSnapshot("LVDC_PRIMARY").discreteFlags.engineCutoff).toBe(true);
  });

  it("gives finite commands whatever its sensors read", () => {
    const badVec: Vec3 = [Number.NaN, Number.POSITIVE_INFINITY, Number.NEGATIVE_INFINITY];
    const bad: St124mReading = {
      gimbalAnglesRad: badVec,
      velocityPulses: badVec,
      bodyRatesRadPerSec: badVec,
    };
    const lvdc = new SaturnVLvdc(launchTargets());
    const expectFinite = () => {
      const snap = lvdc.getSnapshot("LVDC_PRIMARY");
      for (const value of [
        snap.navAltitudeM,
        snap.navSpeedMps,
        snap.velocityToGoMps,
        snap.timeToCutoffSec,
        snap.igmPitchCmdDeg,
      ]) {
        expect(Number.isFinite(value)).toBe(true);
      }
    };

    const launchCmd = lvdc.stepLaunch(
      Number.NaN,
      { ...S1C_SENSORS, missionTimeSec: Number.POSITIVE_INFINITY, inertial: bad },
      "LVDC_PRIMARY"
    );
    expect(Number.isFinite(launchCmd.throttleCmd)).toBe(true);
    expect(Number.isFinite(launchCmd.gimbalPitchRad)).toBe(true);
    expect(Number.isFinite(launchCmd.gimbalYawRad)).toBe(true);
    expect(launchCmd.rcsTorqueCmdBodyNm.every(Number.isFinite)).toBe(true);
    expectFinite();

    lvdc.loadCheckpoint(launchTargets(), {
      missionTimeSec: Number.NaN,
      stage: 4,
      positionEciM: badVec,
      velocityEciMps: badVec,
    });
    const orbitCmd = lvdc.stepOrbit(
      Number.POSITIVE_INFINITY,
      { ...ORBIT_SENSORS, missionTimeSec: Number.NaN, inertial: bad },
      "LVDC_PRIMARY"
    );
    expect(Number.isFinite(orbitCmd.gimbalPitchRad)).toBe(true);
    expect(orbitCmd.rcsTorqueCmdBodyNm.every(Number.isFinite)).toBe(true);
    expectFinite();
  });

  it("relights only on an uplinked target, at the uplinked time", () => {
    const lvdc = new SaturnVLvdc(launchTargets());
    lvdc.loadCheckpoint(launchTargets(), parkingOrbit(1_200));

    const quiet = lvdc.stepOrbit(2, { ...ORBIT_SENSORS, missionTimeSec: 90_000 }, "LVDC_PRIMARY");
    expect([quiet.ignited, quiet.seco2Complete]).toEqual([false, false]);
    expect(lvdc.getSnapshot("LVDC_PRIMARY").injectionTimeSec).toBeNull();

    lvdc.loadCheckpoint(launchTargets(), parkingOrbit(1_200));
    expect(lvdc.commandInjection({ tIgnSec: 1_000, deltaVMps: 3_170 })).toBe(false);
    expect(lvdc.commandInjection({ tIgnSec: 5_400, deltaVMps: Number.NaN })).toBe(false);
    expect(lvdc.commandInjection({ tIgnSec: 5_400, deltaVMps: 3_120 })).toBe(true);
    expect(lvdc.commandInjection({ tIgnSec: 5_500, deltaVMps: 3_145 })).toBe(true);
    expect(lvdc.getSnapshot("LVDC_PRIMARY").injectionTimeSec).toBe(5_500);

    const at = (missionTimeSec: number) =>
      lvdc.stepOrbit(FIXED_TICK_SEC, { ...ORBIT_SENSORS, missionTimeSec }, "LVDC_PRIMARY");
    expect(at(5_499.9).ignited).toBe(false);
    const ignition = at(5_500);
    expect([ignition.engineId, ignition.ignited]).toEqual(["J2_TLI", true]);
    expect(lvdc.getSnapshot("LVDC_PRIMARY").mode).toBe("TLI_IGM");
    expect(lvdc.commandInjection({ tIgnSec: 9_000, deltaVMps: 100 })).toBe(false);
  });

  it("does not light more than a few seconds late, whoever had the engine meanwhile", () => {
    const targeted = () => {
      const lvdc = new SaturnVLvdc(launchTargets());
      lvdc.loadCheckpoint(launchTargets(), parkingOrbit(1_200));
      expect(lvdc.commandInjection({ tIgnSec: 5_500, deltaVMps: 3_145 })).toBe(true);
      return (missionTimeSec: number, authority: "LVDC_PRIMARY" | "CMC_BACKUP") =>
        lvdc.stepOrbit(FIXED_TICK_SEC, { ...ORBIT_SENSORS, missionTimeSec }, authority);
    };
    const late = targeted();
    late(5_499, "CMC_BACKUP");
    late(5_504, "CMC_BACKUP");
    expect(late(5_504.9, "LVDC_PRIMARY").ignited).toBe(true);

    const tooLate = targeted();
    tooLate(5_499, "CMC_BACKUP");
    tooLate(5_505.1, "CMC_BACKUP");
    for (const t of [5_505.2, 5_520, 5_703]) {
      expect(tooLate(t, "LVDC_PRIMARY").ignited, `${t} s`).toBe(false);
    }
  });

  it.each([FIXED_TICK_SEC, 2])(
    "swings the nose back to the velocity vector and stops it there, in steps of %d s",
    (dtSec) => {
      const init = cislunarCheckpoint("TLI_FULL");
      const half = (4 * Math.PI) / 180;
      const physics = new CislunarPhysicsEngine({
        ...init,
        attitude: quatMul(init.attitude, [Math.cos(half), 0, Math.sin(half), 0]),
      });
      let step = physics.getSnapshot();
      const unit = new InstrumentUnit();
      unit.loadOrbitCheckpoint(step.state.attitude, {
        missionTimeSec: step.state.missionTimeSec,
        stage: 4,
        positionEciM: step.state.positionEnuM,
        velocityEciMps: step.state.velocityEnuMps,
      });
      const offDeg = () => {
        const nose = quatRotateVec(step.state.attitude, [0, 0, 1]);
        const along = vecDot(nose, step.state.velocityEnuMps) / vecNorm(step.state.velocityEnuMps);
        return (Math.acos(Math.min(1, along)) * 180) / Math.PI;
      };
      expect(offDeg()).toBeGreaterThan(5);
      const start = step.state.missionTimeSec;
      let lowest = Infinity;
      let rebound = 0;
      while (step.state.missionTimeSec < start + 900) {
        const cmd = unit.stepOrbit(dtSec, step, false, "LVDC_PRIMARY");
        step = physics.stepCoast(dtSec, {
          ptcRollActive: false,
          holdTorqueBodyNm: cmd.rcsTorqueCmdBodyNm,
        });
        unit.senseOrbit(dtSec, step.state);
        lowest = Math.min(lowest, offDeg());
        rebound = Math.max(rebound, offDeg() - lowest);
      }
      expect(offDeg()).toBeLessThan(0.3);
      expect(rebound).toBeLessThan(1);
    }
  );
});
