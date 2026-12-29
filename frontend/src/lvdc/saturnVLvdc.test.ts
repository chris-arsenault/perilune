import { describe, expect, it } from "vitest";
import {
  EARTH_KSC_FRAME_DESCRIPTOR,
  EARTH_MU,
  EARTH_RADIUS,
  IDENTITY_QUAT,
  RAD_TO_DEG,
  ZERO_VEC3,
  localEnuToBodyInertial,
  type CislunarScenarioPreset,
  type LaunchScenarioPreset,
  type LvdcSnapshot,
  type SaturnVStageIndex,
  type Vec3,
} from "../contracts";
import {
  CislunarPhysicsEngine,
  SaturnVPhysicsEngine,
  clamp,
  quatFromAxisAngle,
  quatMul,
  vecCross,
  vecDot,
  vecNorm,
  type CislunarStepResult,
  type SaturnVActuatorCommand,
  type SaturnVStepResult,
} from "../physics";
import { cislunarCheckpoint } from "../mission-control";
import { referenceMission } from "../mission-control/referenceMission";
import {
  LVDC_DEFAULT_TLI_VGO_MPS,
  LVDC_ROLL_TORQUE_FULL_SCALE_NM,
  SaturnVLvdc,
  type LvdcLaunchCommand,
  type LvdcLaunchSensors,
  type LvdcTliSensors,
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

function buildLaunchSensors(step: SaturnVStepResult, engineStop = false): LvdcLaunchSensors {
  return {
    missionTimeSec: step.state.missionTimeSec,
    activeStage: step.launch.activeStage,
    stagePropellantKg: step.launch.stagePropellantKg,
    stagePropellantPct: step.launch.stagePropellantPct,
    attitude: step.state.attitude,
    angularVelocityBodyRadPerSec: step.state.angularVelocityBodyRadPerSec,
    sensedSpecificForceBodyMps2: step.state.imu.sensedAccelBodyMps2,
    holdDownReleased: step.launch.holdDownReleased,
    interstageAttached: step.launch.interstageAttached,
    lesAttached: step.launch.lesAttached,
    centerEngineCutoff: step.launch.centerEngineCutoff,
    engineStopDiscrete: engineStop,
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

function buildTliSensors(step: CislunarStepResult, engineStop = false): LvdcTliSensors {
  return {
    missionTimeSec: step.state.missionTimeSec,
    stackConfig: step.cislunar.stackConfig,
    s4bPropellantKg: step.cislunar.s4bPropellantKg,
    attitude: step.state.attitude,
    angularVelocityBodyRadPerSec: step.state.angularVelocityBodyRadPerSec,
    sensedSpecificForceBodyMps2: step.state.imu.sensedAccelBodyMps2,
    engineStopDiscrete: engineStop,
  };
}

function flyLaunchClosedLoop(
  preset: LaunchScenarioPreset,
  totalSec: number,
  callerDtSec: number
): {
  readonly physics: SaturnVPhysicsEngine;
  readonly lvdc: SaturnVLvdc;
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
  const lvdc = new SaturnVLvdc();
  lvdc.resetForLaunch(
    preset,
    stepRes.state.positionEnuM,
    stepRes.state.velocityEnuMps,
    stepRes.launch.activeStage
  );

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
      const sensors = buildLaunchSensors(stepRes);
      const cmd = lvdc.stepLaunch(FIXED_TICK_SEC, sensors, "LVDC_PRIMARY");
      const lvdcSnap = lvdc.getSnapshot("LVDC_PRIMARY");
      const act = lvdcToSaturnVActuator(cmd, lvdcSnap);
      stepRes = physics.step(FIXED_TICK_SEC, act);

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
    lvdc,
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
  const lvdc = new SaturnVLvdc();
  lvdc.resetForTli(
    preset,
    stepRes.state.positionEnuM,
    stepRes.state.velocityEnuMps,
    tli.deltaVMps,
    { burnStartTimeSec: tli.tIgnSec, currentMissionTimeSec: stepRes.state.missionTimeSec }
  );

  let sawPreIgnHold = false;
  let sawTliBurn = false;
  let seco2TimeSec = -1;
  let seco2SpeedMps = 0;
  let integratedDvMps = 0;

  for (let i = 0; i < Math.round(345 / FIXED_TICK_SEC); i++) {
    const sensors = buildTliSensors(stepRes);
    const aMag = vecNorm(sensors.sensedSpecificForceBodyMps2);
    if (sawTliBurn && seco2TimeSec < 0 && aMag > 0.5) {
      integratedDvMps += aMag * FIXED_TICK_SEC;
    }

    const cmd = lvdc.stepTli(FIXED_TICK_SEC, sensors, "LVDC_PRIMARY");
    const snap = lvdc.getSnapshot("LVDC_PRIMARY");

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

    if (cmd.seco2Complete && seco2TimeSec < 0) {
      seco2TimeSec = stepRes.state.missionTimeSec;
      seco2SpeedMps = stepRes.cislunar.earthSpeedMps;
      break;
    }
  }

  const postSecoSnap = lvdc.getSnapshot("LVDC_PRIMARY");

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
    const lvdcSnap = run.lvdc.getSnapshot("LVDC_PRIMARY");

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

    // 4. Independent ST-124M navigation tracks truth closely and LVDC snapshot is crisp
    expect(lvdcSnap.mode).toBe("ORBIT_HOLD");
    expect(lvdcSnap.authority).toBe("LVDC_PRIMARY");
    expect(lvdcSnap.activeStage).toBe(4);
    expect(lvdcSnap.discreteFlags.engineCutoff).toBe(true);
    expect(lvdcSnap.velocityToGoMps).toBe(0);
    expect(lvdcSnap.timeToCutoffSec).toBe(0);
    expect(Math.abs(lvdcSnap.navAltitudeM - run.finalStep.state.altitudeM)).toBeLessThan(2_500);
    expect(Math.abs(lvdcSnap.navSpeedMps - orbit.inertialSpeedMps)).toBeLessThan(40);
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
    const run1x = flyLaunchClosedLoop("LAUNCH_FULL", 720, 0.016);
    const run8x = flyLaunchClosedLoop("LAUNCH_FULL", 720, 0.128);

    expect(run1x.secoStep).not.toBeNull();
    expect(run8x.secoStep).not.toBeNull();
    expect(run8x.finalStep.state.positionEnuM).toEqual(run1x.finalStep.state.positionEnuM);
    expect(run8x.finalStep.state.velocityEnuMps).toEqual(run1x.finalStep.state.velocityEnuMps);
    expect(run8x.finalStep.launch.stagePropellantKg).toBe(run1x.finalStep.launch.stagePropellantKg);
    expect(run8x.lvdc.getSnapshot("LVDC_PRIMARY").cycleCount).toBe(
      run1x.lvdc.getSnapshot("LVDC_PRIMARY").cycleCount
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

  it("enforces sticky DETACHED state on non-SIVB presets, stack separation, and DETACHED authority", () => {
    const lvdc = new SaturnVLvdc();

    // TDE_DOCKING, TRANSLUNAR_COAST, and LOI_BURN initialize directly into DETACHED
    const detachedPresets: readonly CislunarScenarioPreset[] = [
      "TDE_DOCKING",
      "TRANSLUNAR_COAST",
      "LOI_BURN",
    ];
    for (const preset of detachedPresets) {
      lvdc.resetForTli(preset, [100_000_000, 0, 0], [0, 1_500, 0]);
      const snap = lvdc.getSnapshot("LVDC_PRIMARY");
      expect(snap.mode, `${preset} mode`).toBe("DETACHED");
      expect(snap.authority, `${preset} authority`).toBe("DETACHED");
      expect(snap.discreteFlags.engineCutoff).toBe(true);
    }

    // Active TLI transitions to sticky DETACHED once stackConfig !== "SIVB_STACK"
    lvdc.resetForTli("TLI_BURN", [-6_556_208, 0, 0], [0, -7_795, 0], LVDC_DEFAULT_TLI_VGO_MPS);
    expect(lvdc.getSnapshot("LVDC_PRIMARY").mode).toBe("TLI_IGM");

    const detachedCmd = lvdc.stepTli(
      FIXED_TICK_SEC,
      {
        missionTimeSec: 1_800,
        stackConfig: "CSM_FREE_TDE",
        s4bPropellantKg: 0,
        attitude: IDENTITY_QUAT,
        angularVelocityBodyRadPerSec: ZERO_VEC3,
        sensedSpecificForceBodyMps2: ZERO_VEC3,
        engineStopDiscrete: false,
      },
      "LVDC_PRIMARY"
    );
    expect(detachedCmd.engineId).toBe("NONE");
    expect(detachedCmd.ignited).toBe(false);
    expect(detachedCmd.seco2Complete).toBe(true);
    expect(detachedCmd.gimbalPitchRad).toBe(0);
    expect(detachedCmd.gimbalYawRad).toBe(0);

    // Sticky: stays DETACHED even if a subsequent call passes stackConfig === "SIVB_STACK"
    const stickyCmd = lvdc.stepTli(
      FIXED_TICK_SEC,
      {
        missionTimeSec: 1_801,
        stackConfig: "SIVB_STACK",
        s4bPropellantKg: 10_000,
        attitude: IDENTITY_QUAT,
        angularVelocityBodyRadPerSec: ZERO_VEC3,
        sensedSpecificForceBodyMps2: ZERO_VEC3,
        engineStopDiscrete: false,
      },
      "LVDC_PRIMARY"
    );
    expect(stickyCmd.engineId).toBe("NONE");
    expect(stickyCmd.ignited).toBe(false);
    expect(stickyCmd.seco2Complete).toBe(true);
    expect(lvdc.getSnapshot("LVDC_PRIMARY").mode).toBe("DETACHED");
    expect(lvdc.getSnapshot("LVDC_PRIMARY").authority).toBe("DETACHED");

    // stepLaunch emits quiescent zero commands when authority === "DETACHED"
    lvdc.resetForLaunch("MAX_Q", [2_800, 0, 9_600], [300, 100, 340], 1);
    const launchDetached = lvdc.stepLaunch(
      FIXED_TICK_SEC,
      {
        missionTimeSec: 70,
        activeStage: 1,
        stagePropellantKg: 1_200_000,
        stagePropellantPct: 55,
        attitude: IDENTITY_QUAT,
        angularVelocityBodyRadPerSec: ZERO_VEC3,
        sensedSpecificForceBodyMps2: [0, 0, 22],
        holdDownReleased: true,
        interstageAttached: true,
        lesAttached: true,
        centerEngineCutoff: false,
        engineStopDiscrete: false,
      },
      "DETACHED"
    );
    expect(launchDetached.ignited).toBe(false);
    expect(launchDetached.throttleCmd).toBe(0);
    expect(launchDetached.gimbalPitchRad).toBe(0);
    expect(launchDetached.gimbalYawRad).toBe(0);
    expect(launchDetached.rcsTorqueCmdBodyNm).toEqual(ZERO_VEC3);
    expect(launchDetached.stageSeparate).toBe(false);
    expect(lvdc.getSnapshot("LVDC_PRIMARY").mode).toBe("DETACHED");
    expect(lvdc.getSnapshot("LVDC_PRIMARY").authority).toBe("DETACHED");
  });

  it("prevents TVC integrator windup across LVDC_PRIMARY -> CMC_BACKUP -> LVDC_PRIMARY transitions", () => {
    const smallPitchOffset = quatFromAxisAngle([0, 1, 0], (-3 * Math.PI) / 180);

    // 1. Launch authority handoff: settle closed-loop onto IGM attitude, then inject unsaturated 3 deg offset
    const launchPhys = new SaturnVPhysicsEngine("ORBIT_INSERT");
    let launchStep = launchPhys.getSnapshot();
    const lvdcLaunch = new SaturnVLvdc();
    lvdcLaunch.resetForLaunch(
      "ORBIT_INSERT",
      launchStep.state.positionEnuM,
      launchStep.state.velocityEnuMps,
      launchStep.launch.activeStage
    );
    for (let i = 0; i < 200; i++) {
      const cmd = lvdcLaunch.stepLaunch(
        FIXED_TICK_SEC,
        buildLaunchSensors(launchStep),
        "LVDC_PRIMARY"
      );
      launchStep = launchPhys.step(
        FIXED_TICK_SEC,
        lvdcToSaturnVActuator(cmd, lvdcLaunch.getSnapshot("LVDC_PRIMARY"))
      );
    }

    const launchExcursionSensors: LvdcLaunchSensors = {
      ...buildLaunchSensors(launchStep),
      attitude: quatMul(launchStep.state.attitude, smallPitchOffset),
      angularVelocityBodyRadPerSec: ZERO_VEC3,
    };

    // Wind up integral trim for 2.5 s under LVDC_PRIMARY, then hold 2.5 s under CMC_BACKUP
    for (let i = 0; i < 100; i++) {
      lvdcLaunch.stepLaunch(FIXED_TICK_SEC, launchExcursionSensors, "LVDC_PRIMARY");
    }
    const woundUpCmd = lvdcLaunch.stepLaunch(
      FIXED_TICK_SEC,
      launchExcursionSensors,
      "LVDC_PRIMARY"
    );
    for (let i = 0; i < 100; i++) {
      lvdcLaunch.stepLaunch(FIXED_TICK_SEC, launchExcursionSensors, "CMC_BACKUP");
    }
    expect(lvdcLaunch.getSnapshot("CMC_BACKUP").authority).toBe("CMC_BACKUP");

    // Switching back to LVDC_PRIMARY must start with zeroed integrators (no windup kick)
    const backupCmd = lvdcLaunch.stepLaunch(FIXED_TICK_SEC, launchExcursionSensors, "CMC_BACKUP");
    const resumedCmd = lvdcLaunch.stepLaunch(
      FIXED_TICK_SEC,
      launchExcursionSensors,
      "LVDC_PRIMARY"
    );
    expect(Math.abs(woundUpCmd.gimbalPitchRad - backupCmd.gimbalPitchRad)).toBeGreaterThan(0.015);
    expect(Math.abs(resumedCmd.gimbalPitchRad - backupCmd.gimbalPitchRad)).toBeLessThan(0.002);
    expect(Math.abs(resumedCmd.gimbalYawRad - backupCmd.gimbalYawRad)).toBeLessThan(0.002);

    // 2. TLI authority handoff: unsaturated 3 deg pitch offset across LVDC_PRIMARY -> CMC_BACKUP -> LVDC_PRIMARY
    const tliPhys = new CislunarPhysicsEngine(cislunarCheckpoint("TLI_BURN"));
    const tliSnap0 = tliPhys.getSnapshot();
    const lvdcTli = new SaturnVLvdc();
    lvdcTli.resetForTli(
      "TLI_BURN",
      tliSnap0.state.positionEnuM,
      tliSnap0.state.velocityEnuMps,
      LVDC_DEFAULT_TLI_VGO_MPS
    );
    const tliExcursionSensors: LvdcTliSensors = {
      ...buildTliSensors(tliSnap0),
      attitude: quatMul(tliSnap0.state.attitude, smallPitchOffset),
      angularVelocityBodyRadPerSec: ZERO_VEC3,
      sensedSpecificForceBodyMps2: [0, 0, 10],
    };

    for (let i = 0; i < 100; i++) {
      lvdcTli.stepTli(FIXED_TICK_SEC, tliExcursionSensors, "LVDC_PRIMARY");
    }
    const tliWoundUpCmd = lvdcTli.stepTli(FIXED_TICK_SEC, tliExcursionSensors, "LVDC_PRIMARY");
    for (let i = 0; i < 100; i++) {
      lvdcTli.stepTli(FIXED_TICK_SEC, tliExcursionSensors, "CMC_BACKUP");
    }
    expect(lvdcTli.getSnapshot("CMC_BACKUP").authority).toBe("CMC_BACKUP");

    const tliBackupCmd = lvdcTli.stepTli(FIXED_TICK_SEC, tliExcursionSensors, "CMC_BACKUP");
    const tliResumedCmd = lvdcTli.stepTli(FIXED_TICK_SEC, tliExcursionSensors, "LVDC_PRIMARY");
    expect(Math.abs(tliWoundUpCmd.gimbalPitchRad - tliBackupCmd.gimbalPitchRad)).toBeGreaterThan(
      0.015
    );
    expect(Math.abs(tliResumedCmd.gimbalPitchRad - tliBackupCmd.gimbalPitchRad)).toBeLessThan(
      0.002
    );
    expect(Math.abs(tliResumedCmd.gimbalYawRad - tliBackupCmd.gimbalYawRad)).toBeLessThan(0.002);
  });

  it("respects engineStopDiscrete immediately in both Launch and TLI modes", () => {
    const lvdc = new SaturnVLvdc();
    lvdc.resetForLaunch("MAX_Q", [2_800, 0, 9_600], [300, 100, 340], 1);

    const launchStop = lvdc.stepLaunch(
      FIXED_TICK_SEC,
      {
        missionTimeSec: 70,
        activeStage: 1,
        stagePropellantKg: 1_200_000,
        stagePropellantPct: 55,
        attitude: IDENTITY_QUAT,
        angularVelocityBodyRadPerSec: ZERO_VEC3,
        sensedSpecificForceBodyMps2: [0, 0, 22],
        holdDownReleased: true,
        interstageAttached: true,
        lesAttached: true,
        centerEngineCutoff: false,
        engineStopDiscrete: true,
      },
      "LVDC_PRIMARY"
    );
    expect(launchStop.ignited).toBe(false);
    expect(launchStop.throttleCmd).toBe(0);
    expect(launchStop.gimbalPitchRad).toBe(0);
    expect(launchStop.gimbalYawRad).toBe(0);
    expect(lvdc.getSnapshot("LVDC_PRIMARY").discreteFlags.engineCutoff).toBe(true);

    lvdc.resetForTli("TLI_BURN", [-6_556_208, 0, 0], [0, -7_795, 0], LVDC_DEFAULT_TLI_VGO_MPS);
    const tliStop = lvdc.stepTli(
      FIXED_TICK_SEC,
      {
        missionTimeSec: 25,
        stackConfig: "SIVB_STACK",
        s4bPropellantKg: 60_000,
        attitude: IDENTITY_QUAT,
        angularVelocityBodyRadPerSec: ZERO_VEC3,
        sensedSpecificForceBodyMps2: [0, 0, 11],
        engineStopDiscrete: true,
      },
      "LVDC_PRIMARY"
    );
    expect(tliStop.engineId).toBe("NONE");
    expect(tliStop.ignited).toBe(false);
    expect(tliStop.gimbalPitchRad).toBe(0);
    expect(tliStop.gimbalYawRad).toBe(0);
    expect(lvdc.getSnapshot("LVDC_PRIMARY").discreteFlags.engineCutoff).toBe(true);
  });

  it("guards all outputs and snapshots against NaN and Infinity sensor inputs", () => {
    const lvdc = new SaturnVLvdc();
    const badVec: Vec3 = [Number.NaN, Number.POSITIVE_INFINITY, Number.NEGATIVE_INFINITY];
    const badQuat = [Number.NaN, Number.POSITIVE_INFINITY, 0, 0] as const;

    lvdc.resetForLaunch("MAX_Q", badVec, badVec, 1 as SaturnVStageIndex);
    const launchCmd = lvdc.stepLaunch(
      Number.NaN,
      {
        missionTimeSec: Number.POSITIVE_INFINITY,
        activeStage: 1,
        stagePropellantKg: Number.NaN,
        stagePropellantPct: Number.NaN,
        attitude: badQuat,
        angularVelocityBodyRadPerSec: badVec,
        sensedSpecificForceBodyMps2: badVec,
        holdDownReleased: true,
        interstageAttached: true,
        lesAttached: true,
        centerEngineCutoff: false,
        engineStopDiscrete: false,
      },
      "LVDC_PRIMARY"
    );
    expect(Number.isFinite(launchCmd.throttleCmd)).toBe(true);
    expect(Number.isFinite(launchCmd.gimbalPitchRad)).toBe(true);
    expect(Number.isFinite(launchCmd.gimbalYawRad)).toBe(true);
    expect(launchCmd.rcsTorqueCmdBodyNm.every(Number.isFinite)).toBe(true);

    const launchSnap = lvdc.getSnapshot("LVDC_PRIMARY");
    expect(Number.isFinite(launchSnap.navAltitudeM)).toBe(true);
    expect(Number.isFinite(launchSnap.navSpeedMps)).toBe(true);
    expect(Number.isFinite(launchSnap.velocityToGoMps)).toBe(true);
    expect(Number.isFinite(launchSnap.timeToCutoffSec)).toBe(true);
    expect(Number.isFinite(launchSnap.igmPitchCmdDeg)).toBe(true);

    lvdc.resetForTli("TLI_BURN", badVec, badVec, Number.NaN);
    const tliCmd = lvdc.stepTli(
      Number.POSITIVE_INFINITY,
      {
        missionTimeSec: Number.NaN,
        stackConfig: "SIVB_STACK",
        s4bPropellantKg: Number.POSITIVE_INFINITY,
        attitude: badQuat,
        angularVelocityBodyRadPerSec: badVec,
        sensedSpecificForceBodyMps2: badVec,
        engineStopDiscrete: false,
      },
      "LVDC_PRIMARY"
    );
    expect(Number.isFinite(tliCmd.gimbalPitchRad)).toBe(true);
    expect(Number.isFinite(tliCmd.gimbalYawRad)).toBe(true);
    expect(tliCmd.rcsTorqueCmdBodyNm.every(Number.isFinite)).toBe(true);

    const tliSnap = lvdc.getSnapshot("LVDC_PRIMARY");
    expect(Number.isFinite(tliSnap.navAltitudeM)).toBe(true);
    expect(Number.isFinite(tliSnap.navSpeedMps)).toBe(true);
    expect(Number.isFinite(tliSnap.velocityToGoMps)).toBe(true);
    expect(Number.isFinite(tliSnap.timeToCutoffSec)).toBe(true);
  });

  it("supports dynamic EPO-to-TLI burnStartTimeSec, configureTliTarget, and 3D orbitalNormalEci strictly via ST-124M nav", () => {
    const lvdc = new SaturnVLvdc();
    const r0 = EARTH_RADIUS + 185_200;
    const v0 = Math.sqrt(EARTH_MU / r0);
    const burnStartSec = 5_400;

    lvdc.resetForTli("TLI_FULL", [r0, 0, 0], [0, v0, 0], 3_120, {
      burnStartTimeSec: burnStartSec,
      orbitalNormalEci: [0, -0.55, 0.835],
      currentMissionTimeSec: 1_200,
    });
    expect(lvdc.getSnapshot("LVDC_PRIMARY").timeToCutoffSec).toBeCloseTo(
      burnStartSec - 1_200 + 3_120 / 11.25,
      1
    );

    // Holds ORBIT_HOLD smoothly across multi-second EPO coast steps prior to burnStartSec
    const coastCmd = lvdc.stepTli(
      2.0,
      {
        missionTimeSec: 1_200,
        stackConfig: "SIVB_STACK",
        s4bPropellantKg: 68_000,
        attitude: IDENTITY_QUAT,
        angularVelocityBodyRadPerSec: ZERO_VEC3,
        sensedSpecificForceBodyMps2: ZERO_VEC3,
        engineStopDiscrete: false,
      },
      "LVDC_PRIMARY"
    );
    expect(coastCmd.ignited).toBe(false);
    expect(coastCmd.engineId).toBe("NONE");
    expect(coastCmd.seco2Complete).toBe(false);
    expect(lvdc.getSnapshot("LVDC_PRIMARY").mode).toBe("ORBIT_HOLD");
    expect(lvdc.getSnapshot("LVDC_PRIMARY").timeToCutoffSec).toBeGreaterThan(4_200);

    // configureTliTarget updates target Vgo & ignition window cleanly without resetting ST-124M nav
    lvdc.configureTliTarget({ targetVgoMps: 3_145, burnStartTimeSec: 5_500 });
    expect(lvdc.getSnapshot("LVDC_PRIMARY").velocityToGoMps).toBeCloseTo(3_145, 6);

    // Ignites J2_TLI immediately once missionTimeSec reaches updated burnStartTimeSec
    const ignCmd = lvdc.stepTli(
      FIXED_TICK_SEC,
      {
        missionTimeSec: 5_500,
        stackConfig: "SIVB_STACK",
        s4bPropellantKg: 68_000,
        attitude: IDENTITY_QUAT,
        angularVelocityBodyRadPerSec: ZERO_VEC3,
        sensedSpecificForceBodyMps2: [0, 0, 10.5],
        engineStopDiscrete: false,
      },
      "LVDC_PRIMARY"
    );
    expect(ignCmd.ignited).toBe(true);
    expect(ignCmd.engineId).toBe("J2_TLI");
    expect(lvdc.getSnapshot("LVDC_PRIMARY").mode).toBe("TLI_IGM");
    expect(lvdc.getSnapshot("LVDC_PRIMARY").velocityToGoMps).toBeLessThan(3_145);
  });
});
