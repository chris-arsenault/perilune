import { describe, expect, it } from "vitest";
import {
  AgcChannelIds,
  CISLUNAR_LOI_STAGE,
  DEFAULT_PERTURBATIONS,
  IDENTITY_QUAT,
  LAUNCH_TLI_STAGE,
  POWERED_DESCENT_STAGE,
  TEI_REENTRY_SPLASHDOWN_STAGE,
  ZERO_VEC3,
  type AgcSnapshot,
  type CislunarTelemetry,
  type DapPhasePlaneState,
  type KlumppState,
  type LvdcSnapshot,
  type ObservatorySnapshot,
  type ReentryTelemetry,
  type VehicleState6Dof,
} from "../../contracts";
import {
  AGC_CORE_SETS_MAX,
  AGC_EXEC_PRESET_1202,
  AGC_EXEC_PRESET_NOMINAL_P63,
  AGC_EXEC_SLIDER_BOUNDS,
  AGC_VAC_SLOTS_MAX,
  DAP_PHASE_SLIDER_BOUNDS,
  DAP_TIGHT_DEADBAND_DEG,
  DAP_WIDE_DEADBAND_DEG,
  computeDapSwitchBoundaryDeg,
  evaluateAgcExecLoad,
  evaluateDapPhasePlane,
  extractLiveAgcLabParams,
} from "./agcExecLab";
import {
  CORE_BASE_SUBTITLES,
  PIPE_BASE_SUBTITLES,
  buildAgcResourceBarPatch,
  buildAgcWhiteboardPatches,
} from "./agcWhiteboardBindings";
import {
  AGC_BAR_MAX_WIDTH,
  AGC_BAR_MIN_WIDTH,
  AGC_CORE_BLOCK_IDS,
  AGC_INTERACTIVE_CONCEPT_IDS,
  AGC_PIPELINE_ORDER,
  AGC_WHITEBOARD_CONCEPTS,
  AGC_WHITEBOARD_FRAME_CHILDREN,
  AGC_WHITEBOARD_SLIDES,
  APOLLO11_AGC_WHITEBOARD_SOURCE,
  expandAgcBrightIds,
  getAgcWhiteboardConcept,
} from "./agcWhiteboardSource";
import { extractDeclaredWhiteboardIds } from "./whiteboardSource";
import type { WhiteboardPatchMap } from "./whiteboardTypes";

function makeMinimalAgc(overrides?: Partial<AgcSnapshot>): AgcSnapshot {
  return {
    registers: {
      a: 0o001234,
      l: 0o00456,
      q: 0o004012,
      z: 0o04210,
      eb: 0o01000,
      fb: 0o24000,
      bb: 0o24001,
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
      cycles: 48_500,
    },
    counters: {
      time1: 0o12345,
      time2: 0o00004,
      time3: 0o37700,
      time4: 0o37750,
      time5: 0o37770,
      time6: 0o00000,
      pipax: 0o01234,
      pipay: 0o00421,
      pipaz: 0o77654,
      cdux: 0o04100,
      cduy: 0o00220,
      cduz: 0o77710,
      radarRng: 0o02500,
      radarVel: 0o00310,
    },
    dsky: {
      prog: "63",
      verb: "06",
      noun: "68",
      r1: { sign: "+", digits: "01240" },
      r2: { sign: "-", digits: "00182" },
      r3: { sign: "+", digits: "00034" },
      verbNounFlash: false,
      lamps: {
        compActy: true,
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
    channels: {
      values: {
        [AgcChannelIds.CHAN_PYJETS]: 0o000,
        [AgcChannelIds.CHAN_ROLLJETS]: 0o000,
      },
      recentWrites: [],
    },
    trace: [],
    waitlist: [],
    currentRoutine: "SERVICER",
    currentLocation: null,
    execLoadPct: 54,
    coreSetsUsed: 4,
    coreSetsMax: 8,
    vacUsed: 2,
    vacMax: 5,
    restartCount: 0,
    lastAlarmCode: null,
    erasableSample: [],
    ...overrides,
  };
}

function makeMinimalDap(overrides?: Partial<DapPhasePlaneState>): DapPhasePlaneState {
  const axis = (name: "PITCH" | "ROLL" | "YAW") => ({
    axis: name,
    current: { angleErrorDeg: 0.12, rateErrorDegPerSec: -0.05, firing: 0 as const },
    trail: [],
    deadbandDeg: 0.3,
    rateLimitDegPerSec: 1.5,
    switchLinearSec: 0.5,
    switchQuadSec2PerDeg: 0.05,
  });
  return {
    pitch: axis("PITCH"),
    roll: axis("ROLL"),
    yaw: axis("YAW"),
    wideDeadband: false,
    minImpulseMode: false,
    ...overrides,
  };
}

function makeMinimalKlumpp(program = 63): KlumppState {
  return {
    program,
    tgoSec: 210,
    targetPosEnuM: ZERO_VEC3,
    targetVelEnuMps: ZERO_VEC3,
    commandedAccelEnuMps2: ZERO_VEC3,
    commandedThrustEnuN: ZERO_VEC3,
    commandedAttitude: IDENTITY_QUAT,
    commandedThrottle: 0.6,
    lpdAngleDeg: 18,
    lpdTargetEnuM: ZERO_VEC3,
    redesignationOffsetEnuM: [0, 0],
    attitudeErrorDeg: ZERO_VEC3,
  };
}

function makeMinimalVehicle(): VehicleState6Dof {
  return {
    missionTimeSec: 120,
    getSec: 369_420,
    positionEnuM: [0, 0, 12_000],
    velocityEnuMps: [400, 0, -45],
    accelerationEnuMps2: ZERO_VEC3,
    attitude: IDENTITY_QUAT,
    angularVelocityBodyRadPerSec: ZERO_VEC3,
    eulerAnglesRad: ZERO_VEC3,
    altitudeM: 12_000,
    terrainElevationM: 0,
    verticalSpeedMps: -45,
    horizontalSpeedMps: 400,
    slantRangeToTargetM: 15_000,
    downrangeToTargetM: 9_000,
    crossrangeToTargetM: 0,
    mass: {
      dryMassKg: 7_100,
      totalMassKg: 11_200,
      cgBodyM: ZERO_VEC3,
      inertiaDiagKgM2: [24_000, 24_000, 28_000],
      inertiaProductsKgM2: ZERO_VEC3,
    },
    propellant: {
      dpsFuelKg: 1_577,
      dpsOxidizerKg: 2_523,
      dpsPropellantTotalKg: 4_100,
      dpsPropellantInitialKg: 8_200,
      dpsPropellantPct: 50,
      hoverSecondsRemaining: 110,
      rcsPropellantKg: 240,
      rcsPropellantInitialKg: 287,
      sloshAngleRad: [0, 0],
      lowLevelLight: false,
    },
    dps: {
      armed: true,
      ignited: true,
      throttleCmd: 0.62,
      throttleActual: 0.62,
      thrustN: 28_000,
      massFlowKgPerSec: 9.2,
      ispSec: 311,
      gimbalPitchRad: 0,
      gimbalRollRad: 0,
      gimbalPitchCmdRad: 0,
      gimbalRollCmdRad: 0,
      chamberTempK: 2_800,
      exhaustPlumeFactor: 0.62,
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
      powered: true,
      antennaPosition: 1,
      rangeLock: true,
      velocityLock: true,
      altitudeM: 12_000,
      slantRangeM: 15_000,
      velocityBodyMps: [400, 0, -45],
      beams: [],
      dataGood: true,
      signalStrength: 0.95,
    },
    contactLight: false,
    touchdownStatus: "IN_FLIGHT",
    touchdownVerticalSpeedMps: null,
    touchdownHorizontalSpeedMps: null,
    touchdownTiltDeg: null,
  };
}

function makeSnapshot(overrides?: Partial<ObservatorySnapshot>): ObservatorySnapshot {
  return {
    stage: POWERED_DESCENT_STAGE,
    simTimeSec: 120,
    paused: false,
    timeScale: 1,
    phase: "P63_BRAKING",
    controlMode: "PGNS_AUTO",
    perturbations: { ...DEFAULT_PERTURBATIONS },
    vehicle: makeMinimalVehicle(),
    klumpp: makeMinimalKlumpp(63),
    dap: makeMinimalDap(),
    agc: makeMinimalAgc(),
    crew: {
      operationMode: "AUTO",
      stick: { pitch: 0, roll: 0, yaw: 0 },
      lastKeypress: null,
    },
    events: [],
    activeCrewCallout: null,
    trajectoryHistoryEnuM: [],
    predictedTrajectoryEnuM: [],
    perf: { stepMs: 2.4, agcCyclesPerStep: 1400, fpsTarget: 60 },
    ...overrides,
  };
}

function makeLvdcLaunchSnapshot(): ObservatorySnapshot {
  const lvdc: LvdcSnapshot = {
    mode: "S1C_BOOST",
    authority: "LVDC_PRIMARY",
    activeStage: 1,
    cycleCount: 19_200,
    majorModeLabel: "S-IC FIRST STAGE BOOST",
    igmPitchCmdDeg: 58.4,
    igmYawCmdDeg: 0.1,
    igmRollCmdDeg: 72.0,
    gimbalPitchCmdRad: 0.02,
    gimbalYawCmdRad: 0,
    targetOrbitAltKm: 185,
    velocityToGoMps: 6_400,
    timeToCutoffSec: 95,
    injectionTimeSec: null,
    navSpeedMps: 1_120,
    navAltitudeM: 28_500,
    discreteFlags: {
      holdDownRelease: true,
      centerEngineCutoff: false,
      stageSepArm: false,
      interstageJettison: false,
      lesJettison: false,
      engineCutoff: false,
    },
  };
  return makeSnapshot({
    stage: LAUNCH_TLI_STAGE,
    phase: "S1C_BOOST",
    lvdc,
    klumpp: makeMinimalKlumpp(11),
    agc: makeMinimalAgc({
      currentRoutine: "P11MON",
      execLoadPct: 24,
      coreSetsUsed: 2,
      vacUsed: 1,
      dsky: {
        ...makeMinimalAgc().dsky,
        prog: "11",
        verb: "06",
        noun: "62",
      },
    }),
  });
}

function makeAlarm1202Snapshot(): ObservatorySnapshot {
  const baseAgc = makeMinimalAgc();
  return makeSnapshot({
    phase: "P64_APPROACH",
    perturbations: { ...DEFAULT_PERTURBATIONS, rrSlewAlarm1202: true },
    agc: makeMinimalAgc({
      currentRoutine: "BAILOUT",
      execLoadPct: 98,
      coreSetsUsed: 8,
      coreSetsMax: 8,
      vacUsed: 4,
      vacMax: 5,
      restartCount: 2,
      lastAlarmCode: 0o1202,
      dsky: {
        ...baseAgc.dsky,
        prog: "64",
        alarmCode: 0o1202,
        alarmCount: 2,
        lamps: { ...baseAgc.dsky.lamps, prog: true, restart: true },
      },
    }),
  });
}

function assertNoNaNOrInfinity(patches: WhiteboardPatchMap): void {
  for (const [id, patch] of Object.entries(patches)) {
    if (patch.name !== undefined) {
      expect(patch.name, `patch ${id}.name`).not.toMatch(/NaN|Infinity/);
    }
    if (patch.subtitle !== undefined) {
      expect(patch.subtitle, `patch ${id}.subtitle`).not.toMatch(/NaN|Infinity/);
    }
    for (const key of ["x", "y", "width", "height"] as const) {
      const val = patch[key];
      if (val !== undefined) {
        expect(Number.isFinite(val), `patch ${id}.${key} must be finite`).toBe(true);
      }
    }
  }
}

describe("Module 02 AGC Whiteboard Source & Structural Integrity", () => {
  const declaredIds = extractDeclaredWhiteboardIds(APOLLO11_AGC_WHITEBOARD_SOURCE);

  it("declares every interactive concept, pipeline block, core block, and slide ID in the .arconis source", () => {
    for (const id of AGC_PIPELINE_ORDER) {
      expect(declaredIds.has(id), `missing pipeline node ${id}`).toBe(true);
    }
    expect(declaredIds.has("pipe_lvdc")).toBe(true);
    for (const id of AGC_CORE_BLOCK_IDS) {
      expect(declaredIds.has(id), `missing core node ${id}`).toBe(true);
    }
    for (const concept of AGC_WHITEBOARD_CONCEPTS) {
      expect(declaredIds.has(concept.id), `missing concept ${concept.id}`).toBe(true);
    }
    for (const id of AGC_INTERACTIVE_CONCEPT_IDS) {
      expect(declaredIds.has(id), `missing interactive ID ${id}`).toBe(true);
      expect(getAgcWhiteboardConcept(id), `unmapped concept lookup for ${id}`).not.toBeNull();
    }
    for (const slide of AGC_WHITEBOARD_SLIDES) {
      expect(declaredIds.has(slide.id), `missing slide ${slide.id}`).toBe(true);
      for (const focusId of slide.focusIds) {
        expect(declaredIds.has(focusId), `missing focusId ${focusId} in ${slide.id}`).toBe(true);
      }
    }
  });

  it("expands frame children via expandAgcBrightIds across walkthrough slides 2 through 6", () => {
    const slides2To6 = AGC_WHITEBOARD_SLIDES.slice(1);
    expect(slides2To6).toHaveLength(5);

    for (const slide of slides2To6) {
      const expanded = expandAgcBrightIds(slide.focusIds);
      const expandedSet = new Set(expanded);
      expect(expanded.length, `${slide.id} should expand beyond raw focusIds`).toBeGreaterThan(
        slide.focusIds.length
      );

      // Every frame listed in focusIds must include all of its declared children
      for (const focusId of slide.focusIds) {
        expect(expandedSet.has(focusId)).toBe(true);
        const frameChildren = AGC_WHITEBOARD_FRAME_CHILDREN[focusId];
        if (frameChildren) {
          for (const childId of frameChildren) {
            expect(
              expandedSet.has(childId),
              `${slide.id} missing child ${childId} of frame ${focusId}`
            ).toBe(true);
          }
        }
      }

      // If any individual pipe_* node is focused, top frame + live banner/marker remain readable
      const hasPipeFocus = slide.focusIds.some((id) => id.startsWith("pipe_"));
      if (hasPipeFocus) {
        expect(expandedSet.has("agc_pipe_frame")).toBe(true);
        expect(expandedSet.has("agc_live_banner")).toBe(true);
        expect(expandedSet.has("agc_live_marker")).toBe(true);
      }
    }
  });
});

describe("Module 02 AGC Live Telemetry Bindings", () => {
  const declaredIds = extractDeclaredWhiteboardIds(APOLLO11_AGC_WHITEBOARD_SOURCE);
  const allPipeIds = [...AGC_PIPELINE_ORDER, "pipe_lvdc"] as const;

  const scenarios: readonly (readonly [string, ObservatorySnapshot | null])[] = [
    ["null baseline", null],
    ["Saturn V LVDC Launch", makeLvdcLaunchSnapshot()],
    ["Nominal P63 Descent", makeSnapshot()],
    ["1202 Alarm Overload", makeAlarm1202Snapshot()],
  ];

  it("targets only declared Arconis item IDs and emits zero NaN/Infinity across all scenarios", () => {
    for (const [label, snap] of scenarios) {
      const result = buildAgcWhiteboardPatches(snap);
      for (const itemId of Object.keys(result.patches)) {
        expect(declaredIds.has(itemId), `${label}: undeclared patch target ${itemId}`).toBe(true);
      }
      assertNoNaNOrInfinity(result.patches);
    }
  });

  it("always emits a defined non-empty subtitle on every pipe_* and core_* patch across all scenarios", () => {
    for (const [label, snap] of scenarios) {
      const { patches } = buildAgcWhiteboardPatches(snap);
      for (const pipeId of allPipeIds) {
        const subtitle = patches[pipeId]?.subtitle;
        expect(typeof subtitle, `${label}: ${pipeId} missing subtitle`).toBe("string");
        expect(subtitle!.trim().length, `${label}: ${pipeId} empty subtitle`).toBeGreaterThan(0);
      }
      for (const coreId of AGC_CORE_BLOCK_IDS) {
        const subtitle = patches[coreId]?.subtitle;
        expect(typeof subtitle, `${label}: ${coreId} missing subtitle`).toBe("string");
        expect(subtitle!.trim().length, `${label}: ${coreId} empty subtitle`).toBeGreaterThan(0);
      }
    }

    // Null snapshot specifically restores canonical baseline subtitles
    const nullResult = buildAgcWhiteboardPatches(null);
    for (const pipeId of allPipeIds) {
      expect(nullResult.patches[pipeId]?.subtitle).toBe(PIPE_BASE_SUBTITLES[pipeId]);
    }
    for (const coreId of AGC_CORE_BLOCK_IDS) {
      expect(nullResult.patches[coreId]?.subtitle).toBe(CORE_BASE_SUBTITLES[coreId]);
    }
  });

  it("highlights Saturn V LVDC during launch and flashes crimson on 1202 overload", () => {
    const launchRes = buildAgcWhiteboardPatches(makeLvdcLaunchSnapshot());
    expect(launchRes.activeFocusId).toBe("pipe_lvdc");
    expect(launchRes.activeSlideId).toBe("slide_agc_lvdc");
    expect(launchRes.patches.pipe_lvdc?.look?.line).toBe("#ff9e2c");
    expect(launchRes.patches.agc_live_marker?.name).toContain("LVDC");

    const alarmRes = buildAgcWhiteboardPatches(makeAlarm1202Snapshot());
    expect(alarmRes.activeTopicId).toBe("topic_1202");
    expect(alarmRes.activeSlideId).toBe("slide_agc_1202");
    expect(alarmRes.patches.pipe_core?.look?.line).toBe("#ff4655");
    expect(alarmRes.patches.core_exec?.look?.line).toBe("#ff4655");
    expect(alarmRes.patches.live_1202_note?.look?.line).toBe("#ff4655");
    expect(alarmRes.patches.live_1202_note?.name).toContain("1202");
  });

  it("adapts resource bar widths and labels cleanly at 0%, 10%, 50%, and 100%", () => {
    const b0 = buildAgcResourceBarPatch(0, "EXEC 0% · NOMINAL", "0%", "emerald");
    expect(b0.width).toBe(AGC_BAR_MIN_WIDTH);
    expect(b0.width).toBeLessThan(52);
    expect(b0.name).toBe("");

    const b10 = buildAgcResourceBarPatch(0.1, "EXEC 10% · NOMINAL", "10%", "emerald");
    expect(b10.width).toBeGreaterThanOrEqual(52);
    expect(b10.width).toBeLessThan(165);
    expect(b10.name).toBe("10%");

    const b50 = buildAgcResourceBarPatch(0.5, "EXEC 50% · NOMINAL", "50%", "cyan");
    expect(b50.width).toBeGreaterThanOrEqual(165);
    expect(b50.name).toBe("EXEC 50% · NOMINAL");

    const b100 = buildAgcResourceBarPatch(1.0, "EXEC 100% · OVERLOAD", "100%", "crimson");
    expect(b100.width).toBe(AGC_BAR_MAX_WIDTH);
    expect(b100.name).toBe("EXEC 100% · OVERLOAD");

    const bOver = buildAgcResourceBarPatch(1.5, "EXEC 150% · OVERLOAD", "150%", "crimson");
    expect(bOver.width).toBe(AGC_BAR_MAX_WIDTH);
    expect(bOver.name).toBe("EXEC 150% · OVERLOAD");
  });

  it("distinguishes Earth reentry plasma blackout from cislunar far-side lunar LOS", () => {
    const reentry: ReentryTelemetry = {
      lmJettisoned: true,
      smJettisoned: true,
      spsIgnited: false,
      spsThrustN: 0,
      spsPropellantKg: 0,
      teiVgoMps: 0,
      teiBurnTimeRemSec: 0,
      earthDistanceM: 6_440_000,
      earthAltitudeM: 68_000,
      earthSpeedMps: 9_400,
      flightPathAngleDeg: -5.8,
      predictedEntryPerigeeAltM: null,
      predictedEntryGammaDeg: -6.48,
      machNumber: 28,
      dynamicPressurePa: 18_500,
      gLoad: 5.4,
      peakGLoad: 6.2,
      bankAngleDeg: 35,
      commandedBankAngleDeg: 35,
      liftToDrag: 0.3,
      heatFluxWcm2: 290,
      heatLoadJcm2: 18_000,
      heatShieldTempK: 2_650,
      avcoatAblatedKg: 14,
      plasmaIntensity: 0.92,
      commBlackout: true,
      drogueDeployed: false,
      drogueDeployFrac: 0,
      mainChutesDeployed: false,
      mainChutesDeployFrac: 0,
      splashedDown: false,
      splashdownSpeedMps: null,
      rangeToHornetM: 620_000,
      cmRcsPropellantKg: 94,
      cmRcsPropellantInitialKg: 110,
    };
    const reentrySnap = makeSnapshot({
      stage: TEI_REENTRY_SPLASHDOWN_STAGE,
      phase: "ENTRY_PLASMA",
      reentry,
    });
    const reentryRes = buildAgcWhiteboardPatches(reentrySnap);
    expect(reentryRes.patches.pipe_houston?.subtitle).toContain("Plasma Sheath Blackout");
    expect(reentryRes.patches.pipe_houston?.subtitle).not.toContain("Behind Moon");
    expect(reentryRes.patches.pipe_radio?.subtitle).toContain("PLASMA COMM BLACKOUT");
    expect(reentryRes.patches.live_boundaries_note?.name).toContain("REENTRY PLASMA BLACKOUT");
    expect(reentryRes.patches.live_boundaries_note?.name).not.toContain("FAR-SIDE LOS");

    const cislunar: CislunarTelemetry = {
      stackConfig: "CSM_LM_DOCKED",
      activeEngine: "SPS",
      engineIgnited: true,
      engineThrustN: 91_188,
      engineIspSec: 314.5,
      gimbalPitchRad: 0,
      gimbalYawRad: 0,
      s4bPropellantKg: 0,
      s4bPropellantInitialKg: 69_700,
      spsPropellantKg: 12_000,
      spsPropellantInitialKg: 18_100,
      smRcsPropellantKg: 540,
      dominantBody: "MOON",
      earthDistanceM: 384_400_000,
      earthAltitudeM: 378_029_000,
      earthSpeedMps: 1_050,
      moonPositionEciM: [384_400_000, 0, 0],
      moonVelocityEciMps: [0, 1_022, 0],
      moonDistanceM: 1_847_400,
      moonAltitudeM: 110_000,
      moonRelativeSpeedMps: 2_250,
      lunarPeriluneAltM: 110_000,
      timeToPeriluneSec: 12,
      losBehindMoon: true,
      slaPanelsDeployed: true,
      lmDocked: true,
      dockingRangeM: 0,
      dockingClosureMps: 0,
      vgoMps: 450,
      burnDurationSec: 180,
      ptcRollActive: false,
      coastIntegratorActive: false,
    };
    const cislunarSnap = makeSnapshot({
      stage: CISLUNAR_LOI_STAGE,
      phase: "LOI_BURN",
      cislunar,
    });
    const cislunarRes = buildAgcWhiteboardPatches(cislunarSnap);
    expect(cislunarRes.patches.pipe_houston?.subtitle).toContain("Signal Blocked Behind Moon");
    expect(cislunarRes.patches.pipe_radio?.subtitle).toContain("FAR-SIDE LOS BLACKOUT");
    expect(cislunarRes.patches.live_boundaries_note?.name).toContain("FAR-SIDE LOS BLACKOUT");
    expect(cislunarRes.patches.pipe_fsw?.subtitle).toContain("Colossus 249");
    expect(cislunarRes.patches.agc_live_banner?.name).toContain("ACTIVE: CMC");
  });

  it("shows Eagle LGC (Luminary 099) and live DPS throttle during CISLUNAR_LOI LM_UNDOCKING and DOI_BURN", () => {
    const baseCislunar: CislunarTelemetry = {
      stackConfig: "CSM_FREE_TDE",
      activeEngine: "NONE",
      engineIgnited: false,
      engineThrustN: 0,
      engineIspSec: 0,
      gimbalPitchRad: 0,
      gimbalYawRad: 0,
      s4bPropellantKg: 0,
      s4bPropellantInitialKg: 69_700,
      spsPropellantKg: 7_500,
      spsPropellantInitialKg: 18_100,
      smRcsPropellantKg: 480,
      dominantBody: "MOON",
      earthDistanceM: 384_400_000,
      earthAltitudeM: 378_029_000,
      earthSpeedMps: 1_050,
      moonPositionEciM: [384_400_000, 0, 0],
      moonVelocityEciMps: [0, 1_022, 0],
      moonDistanceM: 1_847_400,
      moonAltitudeM: 110_000,
      moonRelativeSpeedMps: 1_629,
      lunarPeriluneAltM: 15_240,
      timeToPeriluneSec: 3_400,
      losBehindMoon: false,
      slaPanelsDeployed: true,
      lmDocked: false,
      dockingRangeM: 420,
      dockingClosureMps: 0.4,
      vgoMps: 18.2,
      burnDurationSec: 30,
      ptcRollActive: false,
      coastIntegratorActive: false,
    };

    const doiVehicle = makeMinimalVehicle();
    const doiSnap = makeSnapshot({
      stage: CISLUNAR_LOI_STAGE,
      phase: "DOI_BURN",
      cislunar: baseCislunar,
      vehicle: {
        ...doiVehicle,
        dps: {
          ...doiVehicle.dps,
          ignited: true,
          throttleCmd: 0.4,
          throttleActual: 0.4,
          thrustN: 18_000,
        },
      },
      agc: makeMinimalAgc({
        currentRoutine: "P40DOI",
        dsky: { ...makeMinimalAgc().dsky, prog: "40", verb: "06", noun: "40" },
      }),
      mission: {
        continuousMission: true,
        activeLeg: "CISLUNAR",
        missionElapsedSec: 365_000,
        handoffCount: 1,
        tliWindowSec: 9_856,
        mcc2DeltaVMps: 4.1,
        doiWindowSec: 365_000,
        ascentWindowSec: null,
        teiWindowSec: null,
        propellants: {
          s1cPropKg: 0,
          s2PropKg: 0,
          s4bPropKg: 0,
          spsPropKg: 7_500,
          smRcsPropKg: 480,
          lmDpsFuelKg: 3_100,
          lmDpsOxKg: 4_960,
          lmApsPropKg: 2_320,
          lmRcsPropKg: 280,
          lmGearDeployFrac: 1,
          lmUndocked: true,
        },
      },
      received: [
        {
          id: "pad-doi",
          message: {
            kind: "MANEUVER_PAD",
            burn: "DOI",
            tIgnSec: 365_000,
            deltaVMps: 23,
            directionEci: [1, 0, 0],
            burnSec: 30,
            gimbalDeg: [0, 0, 0],
            onTarget: true,
          },
          receivedSec: 362_000,
          fate: "OPEN",
          eventSec: 365_000,
          controlMode: "PGNS_AUTO",
          waitingFor: null,
          tasks: [],
        },
      ],
    });

    const doiRes = buildAgcWhiteboardPatches(doiSnap);
    expect(doiRes.patches.agc_live_banner?.name).toContain("ACTIVE: LGC");
    expect(doiRes.patches.pipe_fsw?.subtitle).toContain("Luminary 099");
    expect(doiRes.patches.core_live_ledger?.name).toContain("LGC (LM-5 Eagle)");
    expect(doiRes.patches.pipe_actuators?.subtitle).toContain("Throttle 40%");
    expect(doiRes.patches.pipe_houston?.subtitle).toContain("1 Open PAD");

    const undockSnap = makeSnapshot({
      ...doiSnap,
      phase: "LM_UNDOCKING",
      vehicle: {
        ...doiVehicle,
        dps: { ...doiVehicle.dps, ignited: false, throttleCmd: 0, throttleActual: 0, thrustN: 0 },
      },
    });
    const undockRes = buildAgcWhiteboardPatches(undockSnap);
    expect(undockRes.patches.agc_live_banner?.name).toContain("ACTIVE: LGC");
    expect(undockRes.patches.pipe_fsw?.subtitle).toContain("Luminary 099");
    expect(undockRes.patches.pipe_actuators?.subtitle).toContain("Throttle 0%");
  });

  it("emits EXEC OVERLOAD (never ALARM CLEAR) when execLoadPct >= 85 with null alarmCode", () => {
    const baseAgc = makeMinimalAgc();
    const highLoadNoAlarm = makeSnapshot({
      agc: makeMinimalAgc({
        execLoadPct: 90,
        coreSetsUsed: 6,
        lastAlarmCode: null,
        dsky: { ...baseAgc.dsky, alarmCode: null },
      }),
    });
    const res = buildAgcWhiteboardPatches(highLoadNoAlarm);
    expect(res.patches.pipe_core?.subtitle).toContain("EXEC OVERLOAD");
    expect(res.patches.pipe_core?.subtitle).not.toContain("ALARM CLEAR");
    expect(res.patches.agc_live_marker?.name).toBe("CPU 90% OVERLOAD");
    expect(res.patches.live_1202_note?.name).toContain("EXEC OVERLOAD");
    expect(res.patches.live_1202_note?.name).not.toContain("ALARM CLEAR");
    expect(res.patches.agc_live_banner?.name).toContain("CPU 90% OVERLOAD");
  });

  it("sanitizes NaN and Infinity telemetry fields without emitting NaN/Infinity or false alarms", () => {
    const baseAgc = makeMinimalAgc();
    const corruptSnap = makeSnapshot({
      agc: makeMinimalAgc({
        execLoadPct: Number.NaN,
        coreSetsUsed: Number.POSITIVE_INFINITY,
        vacUsed: Number.NaN,
        restartCount: Number.NaN,
        lastAlarmCode: Number.NaN,
        registers: { ...baseAgc.registers, cycles: Number.POSITIVE_INFINITY, a: Number.NaN },
        dsky: { ...baseAgc.dsky, alarmCode: Number.NaN },
      }),
      dap: {
        ...makeMinimalDap(),
        pitch: {
          ...makeMinimalDap().pitch,
          deadbandDeg: Number.NaN,
          current: {
            angleErrorDeg: Number.NaN,
            rateErrorDegPerSec: Number.NEGATIVE_INFINITY,
            firing: 0,
          },
        },
      },
    });
    const res = buildAgcWhiteboardPatches(corruptSnap);
    assertNoNaNOrInfinity(res.patches);
    expect(res.patches.pipe_core?.look?.line).not.toBe("#ff4655");
    expect(res.patches.agc_live_banner?.name).toContain("ALARMS CLEAR");
  });
});

describe("Module 02 AGC Executive & DAP Phase-Plane Mini-Lab Engine", () => {
  it("keeps Nominal P63 below alarm thresholds with all jobs running and uses 8 Core Sets max", () => {
    expect(AGC_CORE_SETS_MAX).toBe(8);
    const res = evaluateAgcExecLoad(AGC_EXEC_PRESET_NOMINAL_P63);
    expect(res.alarmCode).toBe("NONE");
    expect(res.bailoutTriggered).toBe(false);
    expect(res.coreSetsUsed).toBeLessThanOrEqual(AGC_CORE_SETS_MAX);
    expect(res.vacUsed).toBeLessThanOrEqual(AGC_VAC_SLOTS_MAX);
    expect(res.jobs.every((job) => job.status === "RUNNING")).toBe(true);
  });

  it("triggers Alarm 1202 on Apollo 11 RR SLEW preset while preserving priority guidance & DAP jobs", () => {
    const res = evaluateAgcExecLoad(AGC_EXEC_PRESET_1202);
    expect(res.totalLoadPct).toBe(105);
    expect(res.alarmCode).toBe("1202");
    expect(res.alarmLabel).toBe("1202 EXEC OVERFLOW");
    expect(res.coreSetsUsed).toBeGreaterThan(AGC_CORE_SETS_MAX);
    expect(res.bailoutTriggered).toBe(true);
    expect(res.postRestartLoadPct).toBe(85);

    const criticalJobs = res.jobs.filter((job) => job.critical);
    const lowPrioJobs = res.jobs.filter((job) => !job.critical);
    expect(criticalJobs.length).toBeGreaterThanOrEqual(3);
    expect(lowPrioJobs.length).toBeGreaterThanOrEqual(2);
    expect(criticalJobs.every((job) => job.status === "SURVIVES RESTART")).toBe(true);
    expect(lowPrioJobs.every((job) => job.status === "SHED TO RECOVER")).toBe(true);
  });

  it("triggers Alarm 1201 VAC OVERFLOW when heavy guidance saturates 5 VACs before Core Sets overflow", () => {
    const res = evaluateAgcExecLoad({
      rrSlewStealPct: 0,
      guidanceRadarPct: 80,
      backgroundDisplayPct: 5,
    });
    expect(res.alarmCode).toBe("1201");
    expect(res.alarmLabel).toBe("1201 VAC OVERFLOW");
    expect(res.vacUsed).toBe(AGC_VAC_SLOTS_MAX);
    expect(res.coreSetsUsed).toBeLessThanOrEqual(AGC_CORE_SETS_MAX);
    expect(res.bailoutTriggered).toBe(true);
  });

  it("reports CONTINUOUS OVERLOAD (ABORT RISK) when post-BAILOUT load stays >= 100%", () => {
    const res = evaluateAgcExecLoad({
      rrSlewStealPct: 25,
      guidanceRadarPct: 80,
      backgroundDisplayPct: 10,
    });
    expect(res.alarmCode).toBe("1202");
    expect(res.postRestartLoadPct).toBe(105);
    expect(res.verdictTitle).toContain("CONTINUOUS OVERLOAD (ABORT RISK");
    expect(res.verdictTitle).not.toContain("GO TO LAND");
  });

  it("evaluates DAP phase-plane switching curves accurately for tight vs wide deadbands", () => {
    // At rate = 0, upper = +d, lower = -d
    expect(computeDapSwitchBoundaryDeg(0, DAP_TIGHT_DEADBAND_DEG, 1)).toBeCloseTo(0.3, 6);
    expect(computeDapSwitchBoundaryDeg(0, DAP_TIGHT_DEADBAND_DEG, -1)).toBeCloseTo(-0.3, 6);
    expect(computeDapSwitchBoundaryDeg(2, 0.3, 1, 0.5, 0.05)).toBeCloseTo(1.5, 6);

    // e = +2.0°, rate = 0: fires +JET in tight (0.3°), coasts in wide (5.0°)
    const tightRes = evaluateDapPhasePlane({
      angleErrorDeg: 2.0,
      rateErrorDegPerSec: 0,
      wideDeadband: false,
    });
    expect(tightRes.deadbandDeg).toBe(DAP_TIGHT_DEADBAND_DEG);
    expect(tightRes.firing).toBe(1);
    expect(tightRes.verdict).toBe("+JET");

    const wideRes = evaluateDapPhasePlane({
      angleErrorDeg: 2.0,
      rateErrorDegPerSec: 0,
      wideDeadband: true,
    });
    expect(wideRes.deadbandDeg).toBe(DAP_WIDE_DEADBAND_DEG);
    expect(wideRes.firing).toBe(0);
    expect(wideRes.verdict).toBe("COAST DEADBAND");

    // Negative excursion below lower curve fires -JET
    const negRes = evaluateDapPhasePlane({
      angleErrorDeg: -6.5,
      rateErrorDegPerSec: 0,
      wideDeadband: true,
    });
    expect(negRes.firing).toBe(-1);
    expect(negRes.verdict).toBe("-JET");
    expect(negRes.upperCurve.length).toBeGreaterThan(10);
    expect(negRes.lowerCurve.length).toBeGreaterThan(10);
  });

  it("clamps extractLiveAgcLabParams safely to slider bounds on extreme or null snapshots", () => {
    const nullParams = extractLiveAgcLabParams(null);
    expect(nullParams.exec.rrSlewStealPct).toBe(0);
    expect(nullParams.dap.angleErrorDeg).toBe(0);

    const extremeSnap = makeSnapshot({
      perturbations: { ...DEFAULT_PERTURBATIONS, rrSlewAlarm1202: true },
      agc: makeMinimalAgc({ execLoadPct: 999 }),
      dap: {
        ...makeMinimalDap(),
        wideDeadband: true,
        pitch: {
          ...makeMinimalDap().pitch,
          current: { angleErrorDeg: 85, rateErrorDegPerSec: -42, firing: 1 },
        },
      },
    });
    const clamped = extractLiveAgcLabParams(extremeSnap);
    expect(clamped.exec.rrSlewStealPct).toBeGreaterThanOrEqual(
      AGC_EXEC_SLIDER_BOUNDS.rrSlewStealPct.min
    );
    expect(clamped.exec.rrSlewStealPct).toBeLessThanOrEqual(
      AGC_EXEC_SLIDER_BOUNDS.rrSlewStealPct.max
    );
    expect(clamped.exec.guidanceRadarPct).toBeLessThanOrEqual(
      AGC_EXEC_SLIDER_BOUNDS.guidanceRadarPct.max
    );
    expect(clamped.exec.backgroundDisplayPct).toBeLessThanOrEqual(
      AGC_EXEC_SLIDER_BOUNDS.backgroundDisplayPct.max
    );
    expect(clamped.dap.angleErrorDeg).toBe(DAP_PHASE_SLIDER_BOUNDS.angleErrorDeg.max);
    expect(clamped.dap.rateErrorDegPerSec).toBe(DAP_PHASE_SLIDER_BOUNDS.rateErrorDegPerSec.min);
    expect(clamped.dap.wideDeadband).toBe(true);
  });
});
