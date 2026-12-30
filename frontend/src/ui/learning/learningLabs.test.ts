import { describe, expect, it } from "vitest";
import {
  APOLLO_STACK_ORBIT_PAYLOAD_MASS_KG,
  CSM_SPEC,
  DEFAULT_PERTURBATIONS,
  IDENTITY_QUAT,
  LAUNCH_TLI_STAGE,
  LM_ASCENT_SPEC,
  SATURN_V_LIFTOFF_MASS_KG,
  SATURN_V_STAGES,
  STANDARD_G0,
  ZERO_VEC3,
  type ObservatorySnapshot,
} from "../../contracts";
import {
  EARTH_ROTATION_DEG_PER_HR,
  EPO_ORBITAL_PERIOD_SEC,
  LUNAR_SOI_RADIUS_KM,
  MOON_LEAD_ANGLE_NOMINAL_DEG,
  computeLaunchWindowLab,
  extractLiveWindowStatus,
} from "./launchWindowLab";
import {
  APOLLO_EOI_TLI_BUDGET_MPS,
  APOLLO_SATURN_V_STAGES,
  APOLLO_SPACECRAFT_STAGES,
  compareSingleTankVsSaturnV,
  computeMultiStageMetrics,
  computeSingleStageMetrics,
  extractLiveRocketParams,
} from "./rocketEquationLab";

function makeLabSnapshot(overrides?: Partial<ObservatorySnapshot>): ObservatorySnapshot {
  return {
    stage: LAUNCH_TLI_STAGE,
    simTimeSec: 120,
    paused: false,
    timeScale: 1,
    phase: "S1C_BOOST",
    controlMode: "PGNS_AUTO",
    perturbations: DEFAULT_PERTURBATIONS,
    vehicle: {
      missionTimeSec: 120,
      getSec: 120,
      positionEnuM: [10_000, 0, 42_000],
      velocityEnuMps: [1_400, 0, 800],
      accelerationEnuMps2: ZERO_VEC3,
      attitude: IDENTITY_QUAT,
      angularVelocityBodyRadPerSec: ZERO_VEC3,
      eulerAnglesRad: ZERO_VEC3,
      altitudeM: 42_000,
      terrainElevationM: 0,
      verticalSpeedMps: 800,
      horizontalSpeedMps: 1_400,
      slantRangeToTargetM: 43_000,
      downrangeToTargetM: 10_000,
      crossrangeToTargetM: 0,
      mass: {
        dryMassKg: 799_300,
        totalMassKg: 1_400_000,
        cgBodyM: ZERO_VEC3,
        inertiaDiagKgM2: [1e6, 1e6, 1e6],
        inertiaProductsKgM2: ZERO_VEC3,
      },
      propellant: {
        dpsFuelKg: 3_154,
        dpsOxidizerKg: 5_046,
        dpsPropellantTotalKg: 8_200,
        dpsPropellantInitialKg: 8_200,
        dpsPropellantPct: 100,
        hoverSecondsRemaining: 120,
        rcsPropellantKg: 287,
        rcsPropellantInitialKg: 287,
        sloshAngleRad: [0, 0],
        lowLevelLight: false,
      },
      dps: {
        armed: false,
        ignited: false,
        throttleCmd: 0,
        throttleActual: 0,
        thrustN: 0,
        massFlowKgPerSec: 0,
        ispSec: 311,
        gimbalPitchRad: 0,
        gimbalRollRad: 0,
        gimbalPitchCmdRad: 0,
        gimbalRollCmdRad: 0,
        chamberTempK: 300,
        exhaustPlumeFactor: 0,
      },
      rcsJets: [],
      legs: [],
      imu: {
        gimbalAnglesRad: ZERO_VEC3,
        gimbalLockWarning: false,
        sensedAccelBodyMps2: ZERO_VEC3,
        pipaVelocityAccumMps: ZERO_VEC3,
        pipaPulsesTotal: ZERO_VEC3,
        bodyRatesRadPerSec: ZERO_VEC3,
      },
      radar: {
        powered: false,
        antennaPosition: 1,
        rangeLock: false,
        velocityLock: false,
        altitudeM: null,
        slantRangeM: null,
        velocityBodyMps: null,
        beams: [],
        dataGood: false,
        signalStrength: 0,
      },
      contactLight: false,
      touchdownStatus: "IN_FLIGHT",
      touchdownVerticalSpeedMps: null,
      touchdownHorizontalSpeedMps: null,
      touchdownTiltDeg: null,
    },
    launch: {
      activeStage: 1,
      stageName: "S-IC",
      enginesActive: 5,
      enginesTotal: 5,
      centerEngineCutoff: false,
      interstageAttached: true,
      lesAttached: true,
      holdDownReleased: true,
      towerCleared: true,
      axialGLoad: 2.6,
      stagePropellantKg: 600_700,
      stagePropellantInitialKg: SATURN_V_STAGES[0].propellantMassKg,
      stagePropellantPct: 27.95,
      aero: {
        machNumber: 4.5,
        dynamicPressurePa: 8_000,
        maxQPa: 34_000,
        angleOfAttackDeg: 0,
        sideslipDeg: 0,
        dragN: 0,
        normalForceN: 0,
        aeroAsymmetryTorqueBodyNm: ZERO_VEC3,
        windSpeedEnuMps: ZERO_VEC3,
      },
      atmosphere: {
        altitudeM: 42_000,
        densityKgM3: 0.003,
        pressurePa: 220,
        temperatureK: 255,
        speedOfSoundMps: 320,
      },
      launchAzimuthDeg: 72,
      downrangeM: 10_000,
      gimbalPitchRad: 0,
      gimbalYawRad: 0,
      engineThrustN: 37_500_000,
      engineIspSec: 298,
    },
    klumpp: {
      program: 11,
      tgoSec: 40,
      targetPosEnuM: ZERO_VEC3,
      targetVelEnuMps: ZERO_VEC3,
      commandedAccelEnuMps2: ZERO_VEC3,
      commandedThrustEnuN: ZERO_VEC3,
      commandedAttitude: IDENTITY_QUAT,
      commandedThrottle: 1,
      lpdAngleDeg: 0,
      lpdTargetEnuM: ZERO_VEC3,
      redesignationOffsetEnuM: [0, 0],
      attitudeErrorDeg: ZERO_VEC3,
    },
    dap: {
      pitch: {
        axis: "PITCH",
        current: { angleErrorDeg: 0, rateErrorDegPerSec: 0, firing: 0 },
        trail: [],
        deadbandDeg: 0.3,
        rateLimitDegPerSec: 1.5,
        switchLinearSec: 0.5,
        switchQuadSec2PerDeg: 0.05,
      },
      roll: {
        axis: "ROLL",
        current: { angleErrorDeg: 0, rateErrorDegPerSec: 0, firing: 0 },
        trail: [],
        deadbandDeg: 0.3,
        rateLimitDegPerSec: 1.5,
        switchLinearSec: 0.5,
        switchQuadSec2PerDeg: 0.05,
      },
      yaw: {
        axis: "YAW",
        current: { angleErrorDeg: 0, rateErrorDegPerSec: 0, firing: 0 },
        trail: [],
        deadbandDeg: 0.3,
        rateLimitDegPerSec: 1.5,
        switchLinearSec: 0.5,
        switchQuadSec2PerDeg: 0.05,
      },
      wideDeadband: false,
      minImpulseMode: false,
    },
    agc: {
      registers: {
        a: 0,
        l: 0,
        q: 0,
        z: 0,
        eb: 0,
        fb: 0,
        bb: 0,
        superbank: 0,
        arupt: 0,
        lrupt: 0,
        qrupt: 0,
        zrupt: 0,
        bbrupt: 0,
        brupt: 0,
        extr: false,
        inhint: false,
        inrupt: false,
        indexVal: 0,
        cycles: 0,
      },
      counters: {
        time1: 0,
        time2: 0,
        time3: 0,
        time4: 0,
        time5: 0,
        time6: 0,
        pipax: 0,
        pipay: 0,
        pipaz: 0,
        cdux: 0,
        cduy: 0,
        cduz: 0,
        radarRng: 0,
        radarVel: 0,
      },
      dsky: {
        prog: "11",
        verb: "06",
        noun: "62",
        r1: { sign: "+", digits: "00000" },
        r2: { sign: "+", digits: "00000" },
        r3: { sign: "+", digits: "00000" },
        verbNounFlash: false,
        lamps: {
          compActy: false,
          uplinkActy: false,
          noAtt: false,
          stby: false,
          keyRel: false,
          oprErr: false,
          temp: false,
          gimbalLock: false,
          prog: false,
          restart: false,
          tracker: false,
          alt: false,
          vel: false,
        },
        alarmCode: null,
        alarmCount: 0,
      },
      channels: { values: {}, recentWrites: [] },
      trace: [],
      waitlist: [],
      currentRoutine: "SERVICER",
      currentLocation: null,
      execLoadPct: 10,
      coreSetsUsed: 1,
      coreSetsMax: 8,
      vacUsed: 1,
      vacMax: 5,
      restartCount: 0,
      lastAlarmCode: null,
      erasableSample: [],
    },
    crew: { operationMode: "AUTO", stick: { pitch: 0, roll: 0, yaw: 0 }, lastKeypress: null },
    events: [],
    activeCrewCallout: null,
    trajectoryHistoryEnuM: [],
    predictedTrajectoryEnuM: [],
    perf: { stepMs: 1, agcCyclesPerStep: 100, fpsTarget: 60 },
    ...overrides,
  };
}

describe("rocketEquationLab", () => {
  it("computes exact Tsiolkovsky delta-V and mass ratios", () => {
    const res = computeSingleStageMetrics({
      payloadKg: 10_000,
      structuralFraction: 0.1,
      propellantKg: 90_000,
      ispSec: 350,
    });

    // stageDry = 90_000 * (0.1 / 0.9) = 10_000 kg -> burnout = 20_000 kg, total = 110_000 kg
    expect(res.stageDryMassKg).toBeCloseTo(10_000, 6);
    expect(res.burnoutMassKg).toBeCloseTo(20_000, 6);
    expect(res.totalMassKg).toBeCloseTo(110_000, 6);
    expect(res.massRatio).toBeCloseTo(5.5, 6);

    const expectedDv = 350 * STANDARD_G0 * Math.log(5.5);
    expect(res.deltaVMps).toBeCloseTo(expectedDv, 6);
    expect(res.budgetPct).toBeCloseTo((expectedDv / APOLLO_EOI_TLI_BUDGET_MPS) * 100, 6);
  });

  it("proves single-stage hits structural impossibility (Infinity mass) for Apollo EOI + TLI", () => {
    // Even using vacuum LH2 J-2 Isp (421 s) with 8% tank/engine structural mass:
    const singleJ2 = computeSingleStageMetrics({
      payloadKg: APOLLO_STACK_ORBIT_PAYLOAD_MASS_KG,
      structuralFraction: 0.08,
      propellantKg: 2_713_700,
      ispSec: 421,
      targetDeltaVMps: APOLLO_EOI_TLI_BUDGET_MPS,
    });

    expect(singleJ2.singleStagePossible).toBe(false);
    expect(singleJ2.requiredSingleStageMassKg).toBe(Number.POSITIVE_INFINITY);
    expect(singleJ2.explanation).toContain("IMPOSSIBLE");
  });

  it("solves exact finite required single-stage mass when below the structural ceiling", () => {
    const targetDv = 4_000;
    const res = computeSingleStageMetrics({
      payloadKg: 10_000,
      structuralFraction: 0.08,
      propellantKg: 50_000,
      ispSec: 350,
      targetDeltaVMps: targetDv,
    });

    expect(res.singleStagePossible).toBe(true);
    expect(Number.isFinite(res.requiredSingleStageMassKg)).toBe(true);

    // Plug solved mass back into Tsiolkovsky: must reproduce exact targetDv!
    const m0 = res.requiredSingleStageMassKg;
    const mNonPay = m0 - 10_000;
    const mf = 10_000 + 0.08 * mNonPay;
    const checkDv = 350 * STANDARD_G0 * Math.log(m0 / mf);
    expect(checkDv).toBeCloseTo(targetDv, 5);
  });

  it("reproduces authentic 3-stage Apollo 11 SA-506 liftoff mass and >12.5 km/s EOI+TLI budget", () => {
    const saturn = computeMultiStageMetrics(
      APOLLO_SATURN_V_STAGES,
      APOLLO_STACK_ORBIT_PAYLOAD_MASS_KG,
      APOLLO_EOI_TLI_BUDGET_MPS
    );

    expect(saturn.liftoffMassKg).toBe(SATURN_V_LIFTOFF_MASS_KG);
    expect(saturn.stages).toHaveLength(3);
    expect(saturn.totalDeltaVMps).toBeGreaterThan(APOLLO_EOI_TLI_BUDGET_MPS);
    expect(saturn.totalDeltaVMps).toBeLessThan(14_000);
    expect(saturn.stages[0].cumulativeDeltaVMps).toBeLessThan(saturn.stages[1].cumulativeDeltaVMps);
    expect(saturn.stages[1].cumulativeDeltaVMps).toBeLessThan(saturn.stages[2].cumulativeDeltaVMps);

    // Spacecraft stages helper also produces valid positive delta-V
    const spacecraft = computeMultiStageMetrics(APOLLO_SPACECRAFT_STAGES, 5_550);
    expect(spacecraft.totalDeltaVMps).toBeGreaterThan(3_000);
  });

  it("compares 1 giant tank vs 3-stage Saturn V cleanly", () => {
    const cmp = compareSingleTankVsSaturnV();
    expect(cmp.singleStage.singleStagePossible).toBe(false);
    expect(cmp.multiStage.totalDeltaVMps).toBeGreaterThan(cmp.singleStage.deltaVMps);
    expect(cmp.multiStage.totalDeltaVMps).toBeGreaterThan(APOLLO_EOI_TLI_BUDGET_MPS);
    expect(cmp.summary).toContain("Saturn V");
  });

  it("extracts live stage parameters from null and active simulation snapshots", () => {
    const fallback = extractLiveRocketParams(null);
    expect(fallback.totalMassKg).toBe(SATURN_V_LIFTOFF_MASS_KG);
    expect(fallback.ispSec).toBe(SATURN_V_STAGES[0].ispVacSec);
    expect(fallback.remainingDeltaVMps).toBeGreaterThan(3_000);

    const live = extractLiveRocketParams(makeLabSnapshot());
    expect(live.engineLabel).toContain("S-IC");
    expect(live.ispSec).toBe(298);
    expect(live.propellantKg).toBeCloseTo(600_700, 1);
    expect(live.remainingDeltaVMps).toBeGreaterThan(1_500);
  });

  it("guards safely against NaN and negative inputs", () => {
    const res = computeSingleStageMetrics({
      payloadKg: Number.NaN,
      structuralFraction: -0.5,
      propellantKg: -100,
      ispSec: Number.NaN,
    });
    expect(Number.isFinite(res.deltaVMps)).toBe(true);
    expect(res.deltaVMps).toBe(0);
    expect(res.totalMassKg).toBeGreaterThan(0);
  });
});

describe("launchWindowLab", () => {
  it("achieves direct Lunar SOI capture when leading the Moon by ~39.5 degrees", () => {
    const res = computeLaunchWindowLab({
      padDelayHours: 0,
      parkingOrbits: 1.5,
      tliBurnAngleDeg: MOON_LEAD_ANGLE_NOMINAL_DEG,
    });

    expect(res.missDistanceKm).toBeLessThan(1);
    expect(res.capturesLunarSoi).toBe(true);
    expect(res.outcome).toBe("CAPTURE_NOMINAL");
    expect(res.inLaunchPlaneWindow).toBe(true);
    expect(res.inSunLightingWindow).toBe(true);
    expect(res.epoCheckoutComplete).toBe(true);
    expect(res.epoDurationMin).toBeCloseTo((1.5 * EPO_ORBITAL_PERIOD_SEC) / 60, 2);
    expect(res.planeChangePenaltyMps).toBeCloseTo(0, 5);
  });

  it("misses into deep space by ~260,000 km if aiming directly at where the Moon is NOW (0 deg lead)", () => {
    const res = computeLaunchWindowLab({
      padDelayHours: 0,
      parkingOrbits: 1.5,
      tliBurnAngleDeg: 0,
    });

    expect(res.capturesLunarSoi).toBe(false);
    expect(res.outcome).toBe("MISS_DEEP_SPACE");
    expect(res.angularErrorDeg).toBeCloseTo(-MOON_LEAD_ANGLE_NOMINAL_DEG, 1);
    expect(res.missDistanceKm).toBeGreaterThan(240_000);
    expect(res.missDistanceKm).toBeGreaterThan(LUNAR_SOI_RADIUS_KM);
    expect(res.explanation).toContain("behind");
  });

  it("classifies marginal SOI capture vs deep-space overshoot cleanly", () => {
    const marginal = computeLaunchWindowLab({
      padDelayHours: 0,
      parkingOrbits: 1.5,
      tliBurnAngleDeg: MOON_LEAD_ANGLE_NOMINAL_DEG + 5,
    });
    expect(marginal.capturesLunarSoi).toBe(true);
    expect(marginal.outcome).toBe("CAPTURE_MARGINAL");

    const overshoot = computeLaunchWindowLab({
      padDelayHours: 0,
      parkingOrbits: 1.5,
      tliBurnAngleDeg: MOON_LEAD_ANGLE_NOMINAL_DEG + 25,
    });
    expect(overshoot.capturesLunarSoi).toBe(false);
    expect(overshoot.outcome).toBe("MISS_DEEP_SPACE");
    expect(overshoot.explanation).toContain("ahead of");
  });

  it("models Earth rotation (~2 planar crossings/day) and Tranquility Base 5-14 deg Sun window", () => {
    const halfSiderealDayHr = 180 / EARTH_ROTATION_DEG_PER_HR;
    const secondCrossing = computeLaunchWindowLab({
      padDelayHours: halfSiderealDayHr,
      parkingOrbits: 1.5,
      tliBurnAngleDeg: MOON_LEAD_ANGLE_NOMINAL_DEG,
    });
    // Opposite crossing is back in the lunar orbital plane, but Sun has risen past 14 deg!
    expect(secondCrossing.inLaunchPlaneWindow).toBe(true);
    expect(secondCrossing.planeChangePenaltyMps).toBeLessThan(1);
    expect(secondCrossing.inSunLightingWindow).toBe(false);

    const quarterDay = computeLaunchWindowLab({
      padDelayHours: 6,
      parkingOrbits: 0.5,
      tliBurnAngleDeg: MOON_LEAD_ANGLE_NOMINAL_DEG,
    });
    expect(quarterDay.inLaunchPlaneWindow).toBe(false);
    expect(quarterDay.planeChangePenaltyMps).toBeGreaterThan(3_000);
    expect(quarterDay.epoCheckoutComplete).toBe(false);
  });

  it("extracts all four dynamically solved live windows with countdown states", () => {
    const empty = extractLiveWindowStatus(null);
    expect(empty.windows).toHaveLength(4);
    expect(empty.nextActiveWindow).toBeNull();
    for (const w of empty.windows) {
      expect(w.state).toBe("PENDING");
      expect(w.countdownLabel).toBe("PENDING");
    }

    const liveSnap = makeLabSnapshot({
      mission: {
        continuousMission: true,
        activeLeg: "ASCENT",
        missionElapsedSec: 447_720,
        propellants: {
          s1cPropKg: 0,
          s2PropKg: 0,
          s4bPropKg: 0,
          spsPropKg: CSM_SPEC.spsPropellantLoadedKg,
          smRcsPropKg: 500,
          lmDpsFuelKg: 0,
          lmDpsOxKg: 0,
          lmApsPropKg: LM_ASCENT_SPEC.apsPropellantLoadedKg,
          lmRcsPropKg: 250,
          lmGearDeployFrac: 1,
          lmUndocked: true,
        },
        handoffCount: 4,
        tliWindowSec: 9_856, // COMPLETE
        mcc2DeltaVMps: 4.1,
        doiWindowSec: 365_000, // COMPLETE
        ascentWindowSec: 447_720, // OPEN_NOW (delta = 0)
        teiWindowSec: 487_422, // UPCOMING (~11h)
      },
    });

    const summary = extractLiveWindowStatus(liveSnap);
    expect(summary.continuousMission).toBe(true);
    expect(summary.windows.map((w) => w.state)).toEqual([
      "COMPLETE",
      "COMPLETE",
      "OPEN_NOW",
      "UPCOMING",
    ]);
    expect(summary.nextActiveWindow?.id).toBe("ascent");
    expect(summary.windows[3].countdownLabel).toContain("T-11h");

    // Non-finite (NaN / Infinity) window timestamps must cleanly yield PENDING
    const nanSnap = makeLabSnapshot({
      mission: {
        continuousMission: true,
        activeLeg: "LAUNCH",
        missionElapsedSec: 120,
        propellants: {
          s1cPropKg: 1_000_000,
          s2PropKg: 456_100,
          s4bPropKg: 108_600,
          spsPropKg: CSM_SPEC.spsPropellantLoadedKg,
          smRcsPropKg: 600,
          lmDpsFuelKg: 3_154,
          lmDpsOxKg: 5_046,
          lmApsPropKg: LM_ASCENT_SPEC.apsPropellantLoadedKg,
          lmRcsPropKg: 287,
          lmGearDeployFrac: 0,
          lmUndocked: false,
        },
        handoffCount: 0,
        tliWindowSec: Number.NaN,
        mcc2DeltaVMps: null,
        doiWindowSec: Number.POSITIVE_INFINITY,
        ascentWindowSec: Number.NEGATIVE_INFINITY,
        teiWindowSec: Number.NaN,
      },
    });
    const nanSummary = extractLiveWindowStatus(nanSnap);
    expect(nanSummary.nextActiveWindow).toBeNull();
    for (const w of nanSummary.windows) {
      expect(w.state).toBe("PENDING");
      expect(w.countdownLabel).toBe("PENDING");
      expect(w.targetGetSec).toBeNull();
    }
  });
});
