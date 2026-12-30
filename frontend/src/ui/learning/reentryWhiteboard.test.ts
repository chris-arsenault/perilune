import { describe, expect, it } from "vitest";
import {
  CM_REENTRY_SPEC,
  DEFAULT_PERTURBATIONS,
  IDENTITY_QUAT,
  TEI_REENTRY_SPLASHDOWN_STAGE,
  ZERO_VEC3,
  type AgcSnapshot,
  type DapPhasePlaneState,
  type GuidancePhase,
  type KlumppState,
  type ObservatorySnapshot,
  type ReentryTelemetry,
  type VehicleState6Dof,
} from "../../contracts";
import {
  APOLLO11_NOMINAL_BANK_DEG,
  APOLLO11_NOMINAL_SPEED_KMS,
  LEO_ENTRY_SPEED_KMS,
  REENTRY_LAB_BOUNDS,
  STEEP_GLOAD_LIMIT_G,
  USS_HORNET_TARGET_RANGE_KM,
  computeReentryCorridorLab,
  extractLiveReentryLabParams,
} from "./reentryCorridorLab";
import {
  REENTRY_BASE_SUBTITLES,
  buildReentryWhiteboardPatches,
  resolveReentrySequenceIdForPhase,
} from "./reentryWhiteboardBindings";
import {
  APOLLO11_REENTRY_WHITEBOARD_SOURCE,
  ENT_BAR_MAX_WIDTH,
  ENT_BAR_MIN_WIDTH,
  REENTRY_INTERACTIVE_CONCEPT_IDS,
  REENTRY_SEQUENCE_ORDER,
  REENTRY_WHITEBOARD_CONCEPTS,
  REENTRY_WHITEBOARD_FRAME_CHILDREN,
  REENTRY_WHITEBOARD_SLIDES,
  expandReentryBrightIds,
  getReentryWhiteboardConcept,
} from "./reentryWhiteboardSource";
import { extractDeclaredWhiteboardIds } from "./whiteboardSource";
import type { WhiteboardPatchMap } from "./whiteboardTypes";

function makeMinimalAgc(): AgcSnapshot {
  return {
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
      prog: "63",
      verb: "06",
      noun: "64",
      r1: { sign: "+", digits: "00120" },
      r2: { sign: "-", digits: "00648" },
      r3: { sign: "+", digits: "00055" },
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
    currentRoutine: "ENTRY",
    currentLocation: null,
    execLoadPct: 18,
    coreSetsUsed: 2,
    coreSetsMax: 8,
    vacUsed: 1,
    vacMax: 5,
    restartCount: 0,
    lastAlarmCode: null,
    erasableSample: [],
  };
}

function makeMinimalDap(): DapPhasePlaneState {
  const axis = (name: "PITCH" | "ROLL" | "YAW") => ({
    axis: name,
    current: { angleErrorDeg: 0, rateErrorDegPerSec: 0, firing: 0 as const },
    trail: [],
    deadbandDeg: 0.5,
    rateLimitDegPerSec: 2.0,
    switchLinearSec: 0.5,
    switchQuadSec2PerDeg: 0.05,
  });
  return {
    pitch: axis("PITCH"),
    roll: axis("ROLL"),
    yaw: axis("YAW"),
    wideDeadband: false,
    minImpulseMode: false,
  };
}

function makeMinimalKlumpp(): KlumppState {
  return {
    program: 63,
    tgoSec: 240,
    targetPosEnuM: ZERO_VEC3,
    targetVelEnuMps: ZERO_VEC3,
    commandedAccelEnuMps2: ZERO_VEC3,
    commandedThrustEnuN: ZERO_VEC3,
    commandedAttitude: IDENTITY_QUAT,
    commandedThrottle: 0,
    lpdAngleDeg: 0,
    lpdTargetEnuM: ZERO_VEC3,
    redesignationOffsetEnuM: [0, 0],
    attitudeErrorDeg: ZERO_VEC3,
  };
}

function makeMinimalVehicle(overrides?: Partial<VehicleState6Dof>): VehicleState6Dof {
  return {
    missionTimeSec: 0,
    getSec: CM_REENTRY_SPEC.apollo11EiGetOffsetSec,
    positionEnuM: [0, 0, CM_REENTRY_SPEC.entryInterfaceAltM],
    velocityEnuMps: [10_900, 0, -1_240],
    accelerationEnuMps2: ZERO_VEC3,
    attitude: IDENTITY_QUAT,
    angularVelocityBodyRadPerSec: ZERO_VEC3,
    eulerAnglesRad: ZERO_VEC3,
    altitudeM: CM_REENTRY_SPEC.entryInterfaceAltM,
    terrainElevationM: 0,
    verticalSpeedMps: -1_240,
    horizontalSpeedMps: 10_900,
    slantRangeToTargetM: 2_400_000,
    downrangeToTargetM: 2_400_000,
    crossrangeToTargetM: 0,
    mass: {
      dryMassKg: CM_REENTRY_SPEC.cmEntryDryMassKg,
      totalMassKg: CM_REENTRY_SPEC.cmEntryTotalMassKg,
      cgBodyM: [0.18, 0, 0],
      inertiaDiagKgM2: [6_000, 6_000, 5_000],
      inertiaProductsKgM2: ZERO_VEC3,
    },
    propellant: {
      dpsFuelKg: 0,
      dpsOxidizerKg: 0,
      dpsPropellantTotalKg: 0,
      dpsPropellantInitialKg: 8_200,
      dpsPropellantPct: 0,
      hoverSecondsRemaining: 0,
      rcsPropellantKg: CM_REENTRY_SPEC.cmRcsPropellantKg,
      rcsPropellantInitialKg: CM_REENTRY_SPEC.cmRcsPropellantKg,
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
      ispSec: 0,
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
    ...overrides,
  };
}

function makeReentryTelemetry(overrides?: Partial<ReentryTelemetry>): ReentryTelemetry {
  return {
    lmJettisoned: true,
    smJettisoned: true,
    spsIgnited: false,
    spsThrustN: 0,
    spsPropellantKg: 0,
    teiVgoMps: 0,
    teiBurnTimeRemSec: 0,
    earthDistanceM: 6_378_137 + 121_920,
    earthAltitudeM: 121_920,
    earthSpeedMps: 11_000,
    flightPathAngleDeg: -6.48,
    predictedEntryPerigeeAltM: 42_000,
    predictedEntryGammaDeg: -6.48,
    machNumber: 35.8,
    dynamicPressurePa: 42,
    gLoad: 0.05,
    peakGLoad: 0.05,
    bankAngleDeg: 55,
    commandedBankAngleDeg: 55,
    liftToDrag: 0.3,
    heatFluxWcm2: 0.8,
    heatLoadJcm2: 12,
    heatShieldTempK: 320,
    avcoatAblatedKg: 0,
    plasmaIntensity: 0,
    commBlackout: false,
    drogueDeployed: false,
    drogueDeployFrac: 0,
    mainChutesDeployed: false,
    mainChutesDeployFrac: 0,
    splashedDown: false,
    splashdownSpeedMps: null,
    rangeToHornetM: 2_400_000,
    cmRcsPropellantKg: 108.5,
    cmRcsPropellantInitialKg: CM_REENTRY_SPEC.cmRcsPropellantKg,
    ...overrides,
  };
}

function makeReentrySnapshot(
  phase: GuidancePhase,
  reentryOverrides?: Partial<ReentryTelemetry>
): ObservatorySnapshot {
  return {
    stage: TEI_REENTRY_SPLASHDOWN_STAGE,
    simTimeSec: 120,
    paused: false,
    timeScale: 1,
    phase,
    controlMode: "PGNS_AUTO",
    perturbations: DEFAULT_PERTURBATIONS,
    vehicle: makeMinimalVehicle(),
    klumpp: makeMinimalKlumpp(),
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
    perf: { stepMs: 1.0, agcCyclesPerStep: 500, fpsTarget: 60 },
    reentry: makeReentryTelemetry(reentryOverrides),
  };
}

function assertNoNaNOrInfinityInPatches(patches: WhiteboardPatchMap): void {
  for (const [id, patch] of Object.entries(patches)) {
    if (patch.name !== undefined) {
      expect(patch.name, `${id}.name`).not.toMatch(/NaN|Infinity/);
    }
    if (patch.subtitle !== undefined) {
      expect(patch.subtitle, `${id}.subtitle`).not.toMatch(/NaN|Infinity/);
    }
    for (const num of [patch.x, patch.y, patch.width, patch.height]) {
      if (num !== undefined) {
        expect(Number.isFinite(num), `${id} numeric geometry`).toBe(true);
      }
    }
  }
}

const ALL_ENT_SEQUENCE_IDS = [...REENTRY_SEQUENCE_ORDER, "ent_skip", "ent_steep"] as const;

describe("Module 04 — Reentry Whiteboard Source & Metadata", () => {
  const declaredIds = extractDeclaredWhiteboardIds(APOLLO11_REENTRY_WHITEBOARD_SOURCE);

  it("declares every interactive concept, slide, and frame child in apollo11ReentryWhiteboard.arconis", () => {
    for (const concept of REENTRY_WHITEBOARD_CONCEPTS) {
      expect(declaredIds.has(concept.id), `missing concept ${concept.id}`).toBe(true);
    }
    for (const id of REENTRY_INTERACTIVE_CONCEPT_IDS) {
      expect(declaredIds.has(id), `missing interactive id ${id}`).toBe(true);
      expect(getReentryWhiteboardConcept(id)).not.toBeNull();
    }
    for (const slide of REENTRY_WHITEBOARD_SLIDES) {
      expect(declaredIds.has(slide.id), `missing slide ${slide.id}`).toBe(true);
      for (const focusId of slide.focusIds) {
        expect(declaredIds.has(focusId), `missing slide focusId ${focusId}`).toBe(true);
      }
    }
    expect(REENTRY_WHITEBOARD_SLIDES).toHaveLength(6);
  });

  it("expandReentryBrightIds includes frame children on slides 2–6 and keeps sequence chrome readable", () => {
    // Check slides 2..6 specifically
    for (const slide of REENTRY_WHITEBOARD_SLIDES.slice(1)) {
      const expanded = new Set(expandReentryBrightIds(slide.focusIds));
      for (const focusId of slide.focusIds) {
        expect(expanded.has(focusId)).toBe(true);
        const children = REENTRY_WHITEBOARD_FRAME_CHILDREN[focusId];
        if (children) {
          expect(children.length).toBeGreaterThan(0);
          for (const childId of children) {
            expect(expanded.has(childId), `${slide.id} missing child ${childId}`).toBe(true);
          }
        }
      }
    }

    // Focusing individual sequence blocks keeps seq frame header + banner + marker bright
    const seqExpanded = new Set(expandReentryBrightIds(["ent_ei", "ent_skip", "ent_steep"]));
    expect(seqExpanded.has("ent_seq_frame")).toBe(true);
    expect(seqExpanded.has("ent_live_banner")).toBe(true);
    expect(seqExpanded.has("ent_live_marker")).toBe(true);
    // Does not brighten unrelated sequence blocks
    expect(seqExpanded.has("ent_splash")).toBe(false);
  });
});

describe("Module 04 — Reentry Whiteboard Live Telemetry Bindings", () => {
  const declaredIds = extractDeclaredWhiteboardIds(APOLLO11_REENTRY_WHITEBOARD_SOURCE);

  const scenarios: readonly {
    readonly label: string;
    readonly snapshot: ObservatorySnapshot | null;
    readonly expectedActive: string;
  }[] = [
    { label: "null standby", snapshot: null, expectedActive: "ent_ei" },
    {
      label: "TEI_BURN",
      snapshot: makeReentrySnapshot("TEI_BURN", {
        smJettisoned: false,
        spsIgnited: true,
        spsThrustN: 91_200,
        spsPropellantKg: 4_800,
        teiVgoMps: 620,
        earthAltitudeM: 380_000_000,
        earthSpeedMps: 1_850,
        predictedEntryGammaDeg: -6.48,
      }),
      expectedActive: "ent_tei",
    },
    {
      label: "TRANSEARTH_COAST",
      snapshot: makeReentrySnapshot("TRANSEARTH_COAST", {
        smJettisoned: false,
        earthAltitudeM: 145_000_000,
        earthSpeedMps: 2_900,
        predictedEntryGammaDeg: -6.51,
      }),
      expectedActive: "ent_tec",
    },
    {
      label: "ENTRY_PLASMA (with S-band blackout)",
      snapshot: makeReentrySnapshot("ENTRY_PLASMA", {
        earthAltitudeM: 58_000,
        earthSpeedMps: 9_200,
        flightPathAngleDeg: -6.1,
        predictedEntryGammaDeg: null,
        machNumber: 28.4,
        dynamicPressurePa: 18_500,
        gLoad: 6.4,
        peakGLoad: 6.7,
        bankAngleDeg: 45,
        commandedBankAngleDeg: 48,
        heatFluxWcm2: 342,
        heatLoadJcm2: 19_400,
        heatShieldTempK: 2_690,
        avcoatAblatedKg: 26.4,
        plasmaIntensity: 0.94,
        commBlackout: true,
        rangeToHornetM: 1_120_000,
      }),
      expectedActive: "ent_plasma",
    },
    {
      label: "DROGUE_DEPLOY",
      snapshot: makeReentrySnapshot("DROGUE_DEPLOY", {
        earthAltitudeM: 6_800,
        earthSpeedMps: 112,
        flightPathAngleDeg: -72,
        predictedEntryGammaDeg: null,
        machNumber: 0.36,
        dynamicPressurePa: 3_900,
        gLoad: 1.8,
        peakGLoad: 6.7,
        liftToDrag: 0,
        heatFluxWcm2: 0,
        heatShieldTempK: 620,
        commBlackout: false,
        drogueDeployed: true,
        drogueDeployFrac: 0.85,
        rangeToHornetM: 14_200,
      }),
      expectedActive: "ent_drogue",
    },
    {
      label: "MAIN_CHUTES",
      snapshot: makeReentrySnapshot("MAIN_CHUTES", {
        earthAltitudeM: 1_850,
        earthSpeedMps: 9.2,
        flightPathAngleDeg: -88,
        predictedEntryGammaDeg: null,
        machNumber: 0.03,
        gLoad: 1.02,
        peakGLoad: 6.7,
        liftToDrag: 0,
        heatFluxWcm2: 0,
        heatShieldTempK: 420,
        drogueDeployed: true,
        drogueDeployFrac: 1,
        mainChutesDeployed: true,
        mainChutesDeployFrac: 0.9,
        rangeToHornetM: 8_400,
      }),
      expectedActive: "ent_mains",
    },
    {
      label: "SPLASHDOWN",
      snapshot: makeReentrySnapshot("SPLASHDOWN", {
        earthAltitudeM: 0,
        earthSpeedMps: 0,
        flightPathAngleDeg: 0,
        predictedEntryGammaDeg: null,
        machNumber: 0,
        gLoad: 1.0,
        peakGLoad: 6.7,
        liftToDrag: 0,
        heatFluxWcm2: 0,
        heatShieldTempK: 305,
        drogueDeployed: true,
        drogueDeployFrac: 1,
        mainChutesDeployed: true,
        mainChutesDeployFrac: 1,
        splashedDown: true,
        splashdownSpeedMps: 8.6,
        rangeToHornetM: 6_200,
      }),
      expectedActive: "ent_splash",
    },
  ];

  it("emits only declared item IDs, canonical subtitles on every ent_* block, and zero NaN/Infinity across all phases", () => {
    for (const scenario of scenarios) {
      const result = buildReentryWhiteboardPatches(scenario.snapshot);
      expect(result.activeFocusId, scenario.label).toBe(scenario.expectedActive);
      expect(result.recommendedLab).toBe("reentry-corridor");

      for (const patchId of Object.keys(result.patches)) {
        expect(declaredIds.has(patchId), `${scenario.label}: undeclared patch ${patchId}`).toBe(
          true
        );
      }

      // Every ent_* sequence/fork block MUST always emit a defined non-empty subtitle
      for (const seqId of ALL_ENT_SEQUENCE_IDS) {
        const patch = result.patches[seqId];
        expect(patch, `${scenario.label}: missing patch ${seqId}`).toBeDefined();
        expect(typeof patch?.subtitle, `${scenario.label}: ${seqId} subtitle`).toBe("string");
        expect(patch?.subtitle?.length ?? 0).toBeGreaterThan(0);
      }

      assertNoNaNOrInfinityInPatches(result.patches);
    }

    // Verify null standby restores exact canonical baseline subtitles
    const nullResult = buildReentryWhiteboardPatches(null);
    for (const seqId of ALL_ENT_SEQUENCE_IDS) {
      expect(nullResult.patches[seqId]?.subtitle).toBe(REENTRY_BASE_SUBTITLES[seqId]);
    }
  });

  it("highlights ent_skip in crimson when predicted or live entry angle is shallower than -5.3°", () => {
    const shallowSnap = makeReentrySnapshot("TRANSEARTH_COAST", {
      predictedEntryGammaDeg: -4.5,
    });
    const res = buildReentryWhiteboardPatches(shallowSnap);
    expect(res.patches.ent_skip?.look?.line).toBe("#ff4655");
    expect(res.patches.ent_skip?.look?.bold).toBe(true);
    expect(res.patches.ent_skip?.subtitle).toContain("SKIP HAZARD");
    expect(res.patches.ent_steep?.look?.line).not.toBe("#ff4655");
    expect(res.activeFocusId).toBe("ent_skip");
  });

  it("highlights ent_steep in crimson when entry angle is steeper than -7.7° or G-load exceeds 12 G", () => {
    const steepSnap = makeReentrySnapshot("ENTRY_INTERFACE", {
      predictedEntryGammaDeg: null,
      flightPathAngleDeg: -9.1,
    });
    const res = buildReentryWhiteboardPatches(steepSnap);
    expect(res.patches.ent_steep?.look?.line).toBe("#ff4655");
    expect(res.patches.ent_steep?.look?.bold).toBe(true);
    expect(res.patches.ent_steep?.subtitle).toContain("G OVERLOAD");
    expect(res.patches.ent_skip?.look?.line).not.toBe("#ff4655");
    expect(res.activeFocusId).toBe("ent_steep");
  });

  it("formats width-adaptive bar labels cleanly across narrow (<52), medium (52..164), and wide (>=165) ranges", () => {
    // Low values (< 52px -> empty label "")
    const lowRes = buildReentryWhiteboardPatches(
      makeReentrySnapshot("ENTRY_INTERFACE", {
        heatShieldTempK: 310,
        gLoad: 0.1,
        peakGLoad: 0.1,
        drogueDeployed: false,
        mainChutesDeployed: false,
      })
    );
    expect(lowRes.patches.bar_ent_heat?.width).toBeLessThan(52);
    expect(lowRes.patches.bar_ent_heat?.name).toBe("");
    expect(lowRes.patches.bar_ent_gload?.width).toBeLessThan(52);
    expect(lowRes.patches.bar_ent_gload?.name).toBe("");
    expect(lowRes.patches.bar_ent_chutes?.width).toBe(ENT_BAR_MIN_WIDTH);
    expect(lowRes.patches.bar_ent_chutes?.name).toBe("");

    // Compact mid-low values (52 <= width < 165 -> compact label)
    const midRes = buildReentryWhiteboardPatches(
      makeReentrySnapshot("ENTRY_PLASMA", {
        heatShieldTempK: 650, // frac = 350/2500 = 0.14 -> width ~ 116
        gLoad: 1.5, // frac = 1.5/12 = 0.125 -> width ~ 106
        peakGLoad: 1.5,
        drogueDeployed: true,
        drogueDeployFrac: 0.3, // frac = 0.12 -> width ~ 103
      })
    );
    expect(midRes.patches.bar_ent_heat?.width).toBeGreaterThanOrEqual(52);
    expect(midRes.patches.bar_ent_heat?.width).toBeLessThan(165);
    expect(midRes.patches.bar_ent_heat?.name).toBe("650 K");
    expect(midRes.patches.bar_ent_gload?.name).toBe("1.5 G");
    expect(midRes.patches.bar_ent_chutes?.name).toBe("12%");

    // Full wide values (>= 165px -> full descriptive label)
    const highRes = buildReentryWhiteboardPatches(
      makeReentrySnapshot("ENTRY_PLASMA", {
        heatShieldTempK: 2_700,
        heatFluxWcm2: 360,
        gLoad: 6.5,
        peakGLoad: 6.8,
        drogueDeployed: true,
        drogueDeployFrac: 1,
        mainChutesDeployed: true,
        mainChutesDeployFrac: 1,
      })
    );
    expect(highRes.patches.bar_ent_heat?.width).toBeGreaterThanOrEqual(165);
    expect(highRes.patches.bar_ent_heat?.name).toContain("AVCOAT 2700 K");
    expect(highRes.patches.bar_ent_gload?.width).toBeGreaterThanOrEqual(165);
    expect(highRes.patches.bar_ent_gload?.name).toContain("G-LOAD 6.5 G");
    expect(highRes.patches.bar_ent_chutes?.width).toBe(ENT_BAR_MAX_WIDTH);
    expect(highRes.patches.bar_ent_chutes?.name).toContain("ELS 100%");
  });

  it("does not lock focus on ent_steep during chutes/splashdown after surviving a >12 G peak and omits EI margins under chutes", () => {
    const drogueAfterPeakG = makeReentrySnapshot("DROGUE_DEPLOY", {
      flightPathAngleDeg: -86,
      predictedEntryGammaDeg: null,
      gLoad: 1.6,
      peakGLoad: 14.8,
      drogueDeployed: true,
      drogueDeployFrac: 1,
      earthAltitudeM: 5_200,
      earthSpeedMps: 88,
    });
    const drogueRes = buildReentryWhiteboardPatches(drogueAfterPeakG);
    expect(drogueRes.activeFocusId).toBe("ent_drogue");
    expect(drogueRes.patches.ent_steep?.look?.line).not.toBe("#ff4655");
    expect(drogueRes.patches.live_corridor_note?.name).toContain(
      "ENTRY CAPTURED · ELS PARACHUTE DESCENT"
    );
    expect(drogueRes.patches.live_corridor_note?.name).not.toContain("Margin to Skip");
    expect(drogueRes.patches.ent_corridor_card?.name).toContain(
      "ENTRY CAPTURED · ELS PARACHUTE DESCENT"
    );
    expect(drogueRes.patches.ent_corridor_card?.name).not.toContain("-86.00°");

    const splashAfterPeakG = makeReentrySnapshot("SPLASHDOWN", {
      flightPathAngleDeg: -88,
      predictedEntryGammaDeg: null,
      gLoad: 1.0,
      peakGLoad: 15.2,
      drogueDeployed: true,
      drogueDeployFrac: 1,
      mainChutesDeployed: true,
      mainChutesDeployFrac: 1,
      splashedDown: true,
      splashdownSpeedMps: 8.5,
      earthAltitudeM: 0,
      earthSpeedMps: 0,
    });
    const splashRes = buildReentryWhiteboardPatches(splashAfterPeakG);
    expect(splashRes.activeFocusId).toBe("ent_splash");
    expect(splashRes.activeSlideId).toBe("slide_ent_els");
    expect(splashRes.patches.ent_steep?.look?.line).not.toBe("#ff4655");
    expect(splashRes.patches.live_corridor_note?.name).toContain("SPLASHDOWN COMPLETE");
    expect(splashRes.patches.live_corridor_note?.name).not.toContain("Margin to Steep");
  });

  it("guards against poisoned NaN and Infinity telemetry fields", () => {
    const poisoned = makeReentrySnapshot("ENTRY_PLASMA", {
      earthAltitudeM: Number.NaN,
      earthSpeedMps: Number.POSITIVE_INFINITY,
      flightPathAngleDeg: Number.NaN,
      predictedEntryGammaDeg: Number.NaN,
      machNumber: Number.NaN,
      dynamicPressurePa: Number.POSITIVE_INFINITY,
      gLoad: Number.NaN,
      peakGLoad: Number.NaN,
      bankAngleDeg: Number.NaN,
      commandedBankAngleDeg: Number.NaN,
      heatFluxWcm2: Number.NaN,
      heatShieldTempK: Number.NaN,
      rangeToHornetM: Number.NaN,
    });
    const res = buildReentryWhiteboardPatches(poisoned);
    assertNoNaNOrInfinityInPatches(res.patches);
    expect(resolveReentrySequenceIdForPhase("ENTRY_PLASMA")).toBe("ent_plasma");
  });
});

describe("Module 04 — Reentry Corridor & Lifting Bank Lab Physics", () => {
  it("classifies skip-out (-4.5°), nominal (-6.48°), and steep G-overload (-9.2°) accurately", () => {
    const skip = computeReentryCorridorLab({
      entryGammaDeg: -4.5,
      bankAngleDeg: APOLLO11_NOMINAL_BANK_DEG,
      entrySpeedKms: APOLLO11_NOMINAL_SPEED_KMS,
    });
    expect(skip.verdict).toBe("SKIP_OUT");
    expect(skip.trajectory.length).toBeGreaterThan(5);

    const nominal = computeReentryCorridorLab({
      entryGammaDeg: CM_REENTRY_SPEC.targetEntryGammaDeg,
      bankAngleDeg: APOLLO11_NOMINAL_BANK_DEG,
      entrySpeedKms: APOLLO11_NOMINAL_SPEED_KMS,
    });
    expect(nominal.verdict).toBe("NOMINAL_CAPTURE");
    expect(nominal.peakGLoad).toBeGreaterThan(4.0);
    expect(nominal.peakGLoad).toBeLessThan(10.0);
    expect(nominal.blackoutDurationSec).toBeGreaterThan(60);
    expect(Math.abs(nominal.hornetMissKm)).toBeLessThan(20);
    expect(USS_HORNET_TARGET_RANGE_KM).toBeGreaterThan(1_000);

    const steep = computeReentryCorridorLab({
      entryGammaDeg: -9.2,
      bankAngleDeg: APOLLO11_NOMINAL_BANK_DEG,
      entrySpeedKms: APOLLO11_NOMINAL_SPEED_KMS,
    });
    expect(steep.verdict).toBe("STEEP_G_OVERLOAD");
    expect(steep.peakGLoad).toBeGreaterThan(12.0);
  });

  it("shows ~2× kinetic energy and dramatically higher peak heat flux at 11.0 km/s vs 7.8 km/s LEO", () => {
    const lunar = computeReentryCorridorLab({
      entryGammaDeg: -6.48,
      bankAngleDeg: APOLLO11_NOMINAL_BANK_DEG,
      entrySpeedKms: APOLLO11_NOMINAL_SPEED_KMS,
    });
    const leo = computeReentryCorridorLab({
      entryGammaDeg: -6.48,
      bankAngleDeg: APOLLO11_NOMINAL_BANK_DEG,
      entrySpeedKms: LEO_ENTRY_SPEED_KMS,
    });

    expect(lunar.specificKineticEnergyMjKg).toBeCloseTo(60.5, 1);
    expect(leo.specificKineticEnergyMjKg).toBeCloseTo(30.42, 1);
    expect(lunar.leoEnergyMultiple).toBeCloseTo(1.99, 1);
    expect(lunar.peakHeatFluxWcm2).toBeGreaterThan(leo.peakHeatFluxWcm2 * 3.0);
    expect(lunar.peakAvcoatTempK).toBeGreaterThan(leo.peakAvcoatTempK + 500);
  });

  it("extends downrange at 0° full lift-up vs 180° full lift-down and adjusts corridor margins", () => {
    const liftUp = computeReentryCorridorLab({
      entryGammaDeg: -6.8,
      bankAngleDeg: 0,
      entrySpeedKms: APOLLO11_NOMINAL_SPEED_KMS,
    });
    const liftDown = computeReentryCorridorLab({
      entryGammaDeg: -6.8,
      bankAngleDeg: 180,
      entrySpeedKms: APOLLO11_NOMINAL_SPEED_KMS,
    });

    expect(liftUp.downrangeKm).toBeGreaterThan(liftDown.downrangeKm + 800);
    expect(liftUp.peakGLoad).toBeLessThan(liftDown.peakGLoad);
    // 0° lift-up widens steep margin; 180° lift-down lowers shallow skip threshold
    expect(liftUp.effectiveSteepLimitDeg).toBeLessThan(liftDown.effectiveSteepLimitDeg);
    expect(liftDown.effectiveShallowLimitDeg).toBeGreaterThan(liftUp.effectiveShallowLimitDeg);
  });

  it("clamps extractLiveReentryLabParams safely within slider bounds", () => {
    const nullSync = extractLiveReentryLabParams(null);
    expect(nullSync.entryGammaDeg).toBe(CM_REENTRY_SPEC.targetEntryGammaDeg);
    expect(nullSync.entrySpeedKms).toBe(APOLLO11_NOMINAL_SPEED_KMS);

    const outOfRangeSnap = makeReentrySnapshot("ENTRY_INTERFACE", {
      predictedEntryGammaDeg: -1.5, // way too shallow -> clamp to -4.0
      bankAngleDeg: -215, // abs = 215 -> clamp to 180
      earthSpeedMps: 13_500, // 13.5 km/s -> clamp to 11.2
    });
    const clamped = extractLiveReentryLabParams(outOfRangeSnap);
    expect(clamped.entryGammaDeg).toBe(REENTRY_LAB_BOUNDS.gammaMaxDeg);
    expect(clamped.bankAngleDeg).toBe(REENTRY_LAB_BOUNDS.bankMaxDeg);
    expect(clamped.entrySpeedKms).toBe(REENTRY_LAB_BOUNDS.speedMaxKms);
  });

  it("keeps RK4 verdict strictly consistent with plotted trajectory across a coarse (γ, bank, v) slider grid", () => {
    const gammas = [-10.0, -8.5, -7.0, -6.48, -5.5, -4.5, -4.0];
    const banks = [0, 60, 120, 180];
    const speeds = [7.8, 9.5, 11.0, 11.2];

    let skipCount = 0;
    let nominalCount = 0;
    let steepCount = 0;

    for (const entryGammaDeg of gammas) {
      for (const bankAngleDeg of banks) {
        for (const entrySpeedKms of speeds) {
          const res = computeReentryCorridorLab({
            entryGammaDeg,
            bankAngleDeg,
            entrySpeedKms,
          });
          const endPt = res.trajectory[res.trajectory.length - 1];
          expect(
            endPt,
            `empty trajectory at γ=${entryGammaDeg}, b=${bankAngleDeg}, v=${entrySpeedKms}`
          ).toBeDefined();
          expect(Number.isFinite(res.downrangeKm)).toBe(true);
          expect(Number.isFinite(res.peakGLoad)).toBe(true);

          if (res.verdict === "SKIP_OUT") {
            skipCount++;
            // A SKIP_OUT verdict must NEVER be emitted on a trajectory that splashed down
            expect(
              endPt.altitudeKm,
              `SKIP_OUT contradicted splashdown at γ=${entryGammaDeg}, b=${bankAngleDeg}, v=${entrySpeedKms}`
            ).toBeGreaterThan(50);
          } else {
            // Every non-skipping trajectory must complete cleanly to Earth's surface (alt <= 1 km)
            expect(
              endPt.altitudeKm,
              `non-skipping trajectory ended mid-air at ${endPt.altitudeKm} km (γ=${entryGammaDeg}, b=${bankAngleDeg}, v=${entrySpeedKms})`
            ).toBeLessThanOrEqual(1.0);
            if (res.peakGLoad > STEEP_GLOAD_LIMIT_G) {
              steepCount++;
              expect(res.verdict).toBe("STEEP_G_OVERLOAD");
            } else {
              nominalCount++;
              expect(res.verdict).toBe("NOMINAL_CAPTURE");
            }
          }
        }
      }
    }

    expect(skipCount).toBeGreaterThan(0);
    expect(nominalCount).toBeGreaterThan(0);
    expect(steepCount).toBeGreaterThan(0);
  });
});
