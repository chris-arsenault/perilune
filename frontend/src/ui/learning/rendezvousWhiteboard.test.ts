import { describe, expect, it } from "vitest";
import {
  CISLUNAR_LOI_STAGE,
  CSM_SPEC,
  DEFAULT_PERTURBATIONS,
  EARTH_MOON_DISTANCE_M,
  EARTH_RADIUS,
  IDENTITY_QUAT,
  LAUNCH_TLI_STAGE,
  LM_ASCENT_SPEC,
  LUNAR_ASCENT_RENDEZVOUS_STAGE,
  LUNAR_SOI_RADIUS_M,
  MOON_RADIUS,
  TEI_REENTRY_SPLASHDOWN_STAGE,
  ZERO_VEC3,
  type AgcSnapshot,
  type AscentPhase,
  type AscentRendezvousTelemetry,
  type CislunarTelemetry,
  type DapPhasePlaneState,
  type KlumppState,
  type ObservatorySnapshot,
  type VehicleState6Dof,
} from "../../contracts";
import {
  COELLIPTIC_NOMINAL_DELTA_H_KM,
  DELTA_H_MAX_KM,
  DELTA_H_MIN_KM,
  PHASE_MAX_DEG,
  PHASE_MIN_DEG,
  TPI_TARGET_ELEVATION_DEG,
  computeRendezvousPhasingLab,
  computeTpiPhaseAngleDeg,
  extractLiveRendezvousParams,
  snapToSlider,
} from "./rendezvousPhasingLab";
import {
  RENDEZVOUS_BASE_SUBTITLES,
  buildRendezvousWhiteboardPatches,
} from "./rendezvousWhiteboardBindings";
import {
  APOLLO11_RENDEZVOUS_WHITEBOARD_SOURCE,
  RENDEZVOUS_BAR_MAX_WIDTH,
  RENDEZVOUS_BAR_MIN_WIDTH,
  RENDEZVOUS_BLOCK_ANCHORS,
  RENDEZVOUS_INTERACTIVE_CONCEPT_IDS,
  RENDEZVOUS_SEQUENCE_ORDER,
  RENDEZVOUS_WHITEBOARD_CONCEPTS,
  RENDEZVOUS_WHITEBOARD_FRAME_CHILDREN,
  RENDEZVOUS_WHITEBOARD_SLIDES,
  expandRendezvousBrightIds,
  getRendezvousWhiteboardConcept,
  type RendezvousTrackId,
} from "./rendezvousWhiteboardSource";
import { extractDeclaredWhiteboardIds } from "./whiteboardSource";
import type { WhiteboardPatchMap } from "./whiteboardTypes";

const ALL_TRACK_IDS: readonly RendezvousTrackId[] = ["orb_csm_track", ...RENDEZVOUS_SEQUENCE_ORDER];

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
      prog: "34",
      verb: "06",
      noun: "54",
      r1: { sign: "+", digits: "00603" },
      r2: { sign: "-", digits: "00037" },
      r3: { sign: "+", digits: "02660" },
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
    execLoadPct: 14,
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
  };
}

function makeMinimalKlumpp(): KlumppState {
  return {
    program: 34,
    tgoSec: 60,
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
    getSec: 0,
    positionEnuM: [0, 0, 82_200],
    velocityEnuMps: [-1_641, 0, 0],
    accelerationEnuMps2: ZERO_VEC3,
    attitude: IDENTITY_QUAT,
    angularVelocityBodyRadPerSec: ZERO_VEC3,
    eulerAnglesRad: ZERO_VEC3,
    altitudeM: 82_200,
    terrainElevationM: 0,
    verticalSpeedMps: 0,
    horizontalSpeedMps: 1_641,
    slantRangeToTargetM: 60_000,
    downrangeToTargetM: 54_000,
    crossrangeToTargetM: 0,
    mass: {
      dryMassKg: LM_ASCENT_SPEC.dryMassKg,
      totalMassKg: LM_ASCENT_SPEC.dryMassKg + 287,
      cgBodyM: ZERO_VEC3,
      inertiaDiagKgM2: [1e4, 1e4, 1e4],
      inertiaProductsKgM2: ZERO_VEC3,
    },
    propellant: {
      dpsFuelKg: 0,
      dpsOxidizerKg: 0,
      dpsPropellantTotalKg: 0,
      dpsPropellantInitialKg: 8_200,
      dpsPropellantPct: 0,
      hoverSecondsRemaining: 0,
      rcsPropellantKg: 210,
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
    ...overrides,
  };
}

function makeBaseSnapshot(overrides?: Partial<ObservatorySnapshot>): ObservatorySnapshot {
  return {
    stage: LUNAR_ASCENT_RENDEZVOUS_STAGE,
    simTimeSec: 0,
    paused: false,
    timeScale: 1,
    phase: "ASCENT_ORBIT",
    controlMode: "PGNS_AUTO",
    perturbations: DEFAULT_PERTURBATIONS,
    vehicle: makeMinimalVehicle(),
    klumpp: makeMinimalKlumpp(),
    dap: makeMinimalDap(),
    agc: makeMinimalAgc(),
    crew: { operationMode: "AUTO", stick: { pitch: 0, roll: 0, yaw: 0 }, lastKeypress: null },
    events: [],
    activeCrewCallout: null,
    trajectoryHistoryEnuM: [],
    predictedTrajectoryEnuM: [],
    perf: { stepMs: 0.4, agcCyclesPerStep: 1200, fpsTarget: 60 },
    ...overrides,
  };
}

function makeAscentSnapshot(
  phase: AscentPhase,
  ascentOverrides?: Partial<AscentRendezvousTelemetry>,
  vehicleOverrides?: Partial<VehicleState6Dof>
): ObservatorySnapshot {
  const ascent: AscentRendezvousTelemetry = {
    staged: phase !== "SURFACE_STAY",
    apsIgnited: phase === "ASCENT_BURN",
    apsThrustN: phase === "ASCENT_BURN" ? LM_ASCENT_SPEC.apsThrustVacN : 0,
    apsIspSec: LM_ASCENT_SPEC.apsIspVacSec,
    apsPropellantKg: phase === "ASCENT_BURN" ? 1_200 : 120,
    apsPropellantInitialKg: LM_ASCENT_SPEC.apsPropellantLoadedKg,
    apsPropellantPct: phase === "ASCENT_BURN" ? 51.7 : 5.2,
    burnElapsedSec: 420,
    targetInsertionAltM: LM_ASCENT_SPEC.targetInsertionAltM,
    targetHorizVelMps: LM_ASCENT_SPEC.targetInsertionHorizVelMps,
    velocityToGoMps: phase === "TPI_BURN" ? 7.4 : phase === "TPF_BRAKING" ? 10.2 : 0,
    timeToCutoffSec: 12,
    csmRangeM: 60_300,
    csmRangeRateMps: -36.8,
    csmElevationDeg: 26.6,
    csmPhaseAngleDeg: 1.67,
    csmAltitudeM: LM_ASCENT_SPEC.nominalCsmOrbitAltM,
    deltaAltitudeM: LM_ASCENT_SPEC.coellipticDeltaAltM,
    radarLocked: true,
    activeManeuver:
      phase === "ASCENT_BURN"
        ? "P12_ASCENT"
        : phase === "CSI_BURN"
          ? "CSI"
          : phase === "CDH_BURN"
            ? "CDH"
            : phase === "TPI_BURN"
              ? "TPI"
              : phase === "TPF_BRAKING"
                ? "TPF"
                : phase === "LUNAR_DOCKING"
                  ? "DOCKING"
                  : "NONE",
    nextManeuverEtaSec: 180,
    nextManeuverDvMps: 7.5,
    docked: phase === "DOCKED_LUNAR_ORBIT",
    descentStagePosEnuM: null,
    lunarOrbitPeriluneAltM: 82_200,
    lunarOrbitApoluneAltM: 82_400,
    lunarOrbitEccentricity: 0.0001,
    ...ascentOverrides,
  };

  return makeBaseSnapshot({
    stage: LUNAR_ASCENT_RENDEZVOUS_STAGE,
    phase,
    ascent,
    vehicle: makeMinimalVehicle(vehicleOverrides),
  });
}

function makeLaunchEpoSnapshot(): ObservatorySnapshot {
  return makeBaseSnapshot({
    stage: LAUNCH_TLI_STAGE,
    phase: "EARTH_ORBIT",
    vehicle: makeMinimalVehicle({
      positionEnuM: [0, 0, 185_200],
      velocityEnuMps: [7_790, 0, 0],
      altitudeM: 185_200,
      horizontalSpeedMps: 7_790,
      mass: {
        dryMassKg: 58_000,
        totalMassKg: 138_000,
        cgBodyM: ZERO_VEC3,
        inertiaDiagKgM2: [1e6, 1e6, 1e6],
        inertiaProductsKgM2: ZERO_VEC3,
      },
    }),
    launch: {
      activeStage: 4,
      stageName: "SECO-1",
      enginesActive: 0,
      enginesTotal: 1,
      centerEngineCutoff: false,
      interstageAttached: false,
      lesAttached: false,
      holdDownReleased: true,
      towerCleared: true,
      axialGLoad: 0,
      stagePropellantKg: 69_700,
      stagePropellantInitialKg: 108_600,
      stagePropellantPct: 64.2,
      aero: {
        machNumber: 25,
        dynamicPressurePa: 0,
        maxQPa: 34_000,
        angleOfAttackDeg: 0,
        sideslipDeg: 0,
        dragN: 0,
        normalForceN: 0,
        aeroAsymmetryTorqueBodyNm: ZERO_VEC3,
        windSpeedEnuMps: ZERO_VEC3,
      },
      atmosphere: {
        altitudeM: 185_200,
        densityKgM3: 0,
        pressurePa: 0,
        temperatureK: 200,
        speedOfSoundMps: 300,
      },
      launchAzimuthDeg: 72,
      downrangeM: 2_600_000,
      gimbalPitchRad: 0,
      gimbalYawRad: 0,
      engineThrustN: 0,
      engineIspSec: 421,
    },
  });
}

function makeCislunarSnapshot(insideLunarSoi: boolean): ObservatorySnapshot {
  const moonPos: readonly [number, number, number] = [EARTH_MOON_DISTANCE_M, 0, 0];
  const moonDist = insideLunarSoi ? MOON_RADIUS + 110_000 : 140_000_000;
  const earthDist = EARTH_MOON_DISTANCE_M - moonDist;
  const cislunar: CislunarTelemetry = {
    stackConfig: "CSM_LM_DOCKED",
    activeEngine: insideLunarSoi ? "SPS" : "NONE",
    engineIgnited: insideLunarSoi,
    engineThrustN: insideLunarSoi ? CSM_SPEC.spsThrustVacN : 0,
    engineIspSec: CSM_SPEC.spsIspVacSec,
    gimbalPitchRad: 0,
    gimbalYawRad: 0,
    s4bPropellantKg: 0,
    s4bPropellantInitialKg: 69_700,
    spsPropellantKg: 15_000,
    spsPropellantInitialKg: CSM_SPEC.spsPropellantLoadedKg,
    smRcsPropellantKg: 580,
    dominantBody: insideLunarSoi ? "MOON" : "EARTH",
    earthDistanceM: earthDist,
    earthAltitudeM: earthDist - EARTH_RADIUS,
    earthSpeedMps: 1_200,
    moonPositionEciM: moonPos,
    moonVelocityEciMps: [0, 1_022, 0],
    moonDistanceM: moonDist,
    moonAltitudeM: moonDist - MOON_RADIUS,
    moonRelativeSpeedMps: insideLunarSoi ? 1_629 : 950,
    lunarPeriluneAltM: 110_000,
    timeToPeriluneSec: insideLunarSoi ? 0 : 72_000,
    losBehindMoon: insideLunarSoi,
    slaPanelsDeployed: true,
    lmDocked: true,
    dockingRangeM: 0,
    dockingClosureMps: 0,
    vgoMps: insideLunarSoi ? 420 : 0,
    burnDurationSec: 360,
    ptcRollActive: !insideLunarSoi,
    coastIntegratorActive: !insideLunarSoi,
  };

  return makeBaseSnapshot({
    stage: CISLUNAR_LOI_STAGE,
    phase: insideLunarSoi ? "LOI_BURN" : "TRANSLUNAR_COAST",
    cislunar,
    vehicle: makeMinimalVehicle({
      positionEnuM: [EARTH_MOON_DISTANCE_M - moonDist, 0, 0],
      velocityEnuMps: [0, insideLunarSoi ? 1_022 - 1_629 : 1_200, 0],
      altitudeM: insideLunarSoi ? 110_000 : earthDist - EARTH_RADIUS,
    }),
  });
}

function assertNoNaNOrInfinityInPatches(patches: WhiteboardPatchMap): void {
  for (const [id, patch] of Object.entries(patches)) {
    if (patch.name !== undefined) {
      expect(patch.name, `patch ${id}.name`).not.toMatch(/\bNaN\b|Infinity/);
    }
    if (patch.subtitle !== undefined) {
      expect(patch.subtitle, `patch ${id}.subtitle`).not.toMatch(/\bNaN\b|Infinity/);
    }
    if (patch.x !== undefined) expect(Number.isFinite(patch.x), `${id}.x`).toBe(true);
    if (patch.y !== undefined) expect(Number.isFinite(patch.y), `${id}.y`).toBe(true);
    if (patch.width !== undefined) expect(Number.isFinite(patch.width), `${id}.width`).toBe(true);
    if (patch.height !== undefined)
      expect(Number.isFinite(patch.height), `${id}.height`).toBe(true);
  }
}

describe("Module 03 — Orbital Mechanics & Coelliptic Rendezvous Whiteboard Source", () => {
  const declaredIds = extractDeclaredWhiteboardIds(APOLLO11_RENDEZVOUS_WHITEBOARD_SOURCE);

  it("declares all sequence anchors, concepts, interactive IDs, and 6 walkthrough slides", () => {
    for (const id of Object.keys(RENDEZVOUS_BLOCK_ANCHORS)) {
      expect(declaredIds.has(id), `anchor ${id}`).toBe(true);
    }
    for (const concept of RENDEZVOUS_WHITEBOARD_CONCEPTS) {
      expect(declaredIds.has(concept.id), `concept ${concept.id}`).toBe(true);
      expect(getRendezvousWhiteboardConcept(concept.id)?.id).toBe(concept.id);
    }
    for (const interactiveId of RENDEZVOUS_INTERACTIVE_CONCEPT_IDS) {
      expect(declaredIds.has(interactiveId), `interactive ${interactiveId}`).toBe(true);
      expect(
        getRendezvousWhiteboardConcept(interactiveId),
        `lookup ${interactiveId}`
      ).not.toBeNull();
    }
    expect(RENDEZVOUS_WHITEBOARD_SLIDES).toHaveLength(6);
    RENDEZVOUS_WHITEBOARD_SLIDES.forEach((slide, idx) => {
      expect(slide.number).toBe(idx + 1);
      expect(declaredIds.has(slide.id), `slide ${slide.id}`).toBe(true);
      for (const fid of slide.focusIds) {
        expect(declaredIds.has(fid), `slide ${slide.id} focus ${fid}`).toBe(true);
      }
    });
  });

  it("expandRendezvousBrightIds includes frame children on slides 2 through 6", () => {
    // Slide 2: topic_phasing + orb_phase
    const slide2 = RENDEZVOUS_WHITEBOARD_SLIDES[1];
    const bright2 = new Set(expandRendezvousBrightIds(slide2.focusIds));
    for (const child of RENDEZVOUS_WHITEBOARD_FRAME_CHILDREN.topic_phasing ?? []) {
      expect(bright2.has(child), `slide 2 child ${child}`).toBe(true);
    }
    expect(bright2.has("rndz_seq_frame")).toBe(true);
    expect(bright2.has("orb_live_banner")).toBe(true);
    expect(bright2.has("orb_live_marker")).toBe(true);

    // Slide 3: topic_coelliptic children
    const slide3 = RENDEZVOUS_WHITEBOARD_SLIDES[2];
    const bright3 = new Set(expandRendezvousBrightIds(slide3.focusIds));
    for (const child of RENDEZVOUS_WHITEBOARD_FRAME_CHILDREN.topic_coelliptic ?? []) {
      expect(bright3.has(child), `slide 3 child ${child}`).toBe(true);
    }

    // Slide 4: topic_lambert + topic_coelliptic children
    const slide4 = RENDEZVOUS_WHITEBOARD_SLIDES[3];
    const bright4 = new Set(expandRendezvousBrightIds(slide4.focusIds));
    for (const child of RENDEZVOUS_WHITEBOARD_FRAME_CHILDREN.topic_lambert ?? []) {
      expect(bright4.has(child), `slide 4 child ${child}`).toBe(true);
    }
    for (const child of RENDEZVOUS_WHITEBOARD_FRAME_CHILDREN.topic_coelliptic ?? []) {
      expect(bright4.has(child), `slide 4 child ${child}`).toBe(true);
    }

    // Slide 5: topic_soi children
    const slide5 = RENDEZVOUS_WHITEBOARD_SLIDES[4];
    const bright5 = new Set(expandRendezvousBrightIds(slide5.focusIds));
    for (const child of RENDEZVOUS_WHITEBOARD_FRAME_CHILDREN.topic_soi ?? []) {
      expect(bright5.has(child), `slide 5 child ${child}`).toBe(true);
    }

    // Slide 6: orb_ledger_frame children
    const slide6 = RENDEZVOUS_WHITEBOARD_SLIDES[5];
    const bright6 = new Set(expandRendezvousBrightIds(slide6.focusIds));
    for (const child of RENDEZVOUS_WHITEBOARD_FRAME_CHILDREN.orb_ledger_frame ?? []) {
      expect(bright6.has(child), `slide 6 child ${child}`).toBe(true);
    }
  });
});

describe("Module 03 — buildRendezvousWhiteboardPatches", () => {
  const declaredIds = extractDeclaredWhiteboardIds(APOLLO11_RENDEZVOUS_WHITEBOARD_SOURCE);

  const scenarios: readonly (readonly [string, ObservatorySnapshot | null])[] = [
    ["null snapshot", null],
    ["Launch EPO", makeLaunchEpoSnapshot()],
    ["Cislunar Translunar Coast (Earth SOI)", makeCislunarSnapshot(false)],
    ["Cislunar LOI Burn (Lunar SOI)", makeCislunarSnapshot(true)],
    ["Ascent P12 Burn", makeAscentSnapshot("ASCENT_BURN")],
    ["Ascent P32 CSI Burn", makeAscentSnapshot("CSI_BURN")],
    ["Ascent P33 CDH Burn", makeAscentSnapshot("CDH_BURN")],
    ["Ascent Coelliptic Catch-Up", makeAscentSnapshot("ASCENT_ORBIT", { csmElevationDeg: 18.0 })],
    ["Ascent P34 TPI Burn", makeAscentSnapshot("TPI_BURN")],
    ["Ascent P35 TPM / Crew TPF Braking", makeAscentSnapshot("TPF_BRAKING")],
    ["Ascent Hard Docked", makeAscentSnapshot("DOCKED_LUNAR_ORBIT")],
    [
      "Return Transearth Coast",
      makeBaseSnapshot({
        stage: TEI_REENTRY_SPLASHDOWN_STAGE,
        phase: "TRANSEARTH_COAST",
      }),
    ],
  ];

  it("targets only declared Arconis item IDs and emits defined subtitles on every orb_* track node across all scenarios", () => {
    for (const [label, snap] of scenarios) {
      const result = buildRendezvousWhiteboardPatches(snap);
      expect(result.recommendedLab, label).toBe("rendezvous-phasing");
      expect(declaredIds.has(result.activeFocusId), `${label} focus`).toBe(true);
      expect(declaredIds.has(result.activeTopicId), `${label} topic`).toBe(true);
      expect(declaredIds.has(result.activeSlideId), `${label} slide`).toBe(true);

      for (const patchId of Object.keys(result.patches)) {
        expect(declaredIds.has(patchId), `${label} patch ${patchId}`).toBe(true);
      }

      for (const orbId of ALL_TRACK_IDS) {
        const patch = result.patches[orbId];
        expect(patch, `${label} missing ${orbId}`).toBeDefined();
        expect(typeof patch?.subtitle, `${label} ${orbId}.subtitle`).toBe("string");
        expect(
          (patch?.subtitle ?? "").length,
          `${label} ${orbId}.subtitle non-empty`
        ).toBeGreaterThan(0);
      }

      assertNoNaNOrInfinityInPatches(result.patches);
    }
  });

  it("restores canonical baseline subtitles on null and Launch EPO so incremental patching never leaves stale text", () => {
    const nullResult = buildRendezvousWhiteboardPatches(null);
    const epoResult = buildRendezvousWhiteboardPatches(makeLaunchEpoSnapshot());

    for (const orbId of ALL_TRACK_IDS) {
      expect(nullResult.patches[orbId]?.subtitle).toBe(RENDEZVOUS_BASE_SUBTITLES[orbId]);
      expect(epoResult.patches[orbId]?.subtitle).toBe(RENDEZVOUS_BASE_SUBTITLES[orbId]);
    }
  });

  it("applies width-adaptive labels on bar_orb_elev and bar_orb_soi across narrow, medium, and full widths", () => {
    // Low elevation (< 52px width -> empty label "")
    const lowEl = buildRendezvousWhiteboardPatches(
      makeAscentSnapshot("ASCENT_ORBIT", { csmElevationDeg: 0.5 })
    );
    expect(lowEl.patches.bar_orb_elev?.width).toBeLessThan(52);
    expect(lowEl.patches.bar_orb_elev?.name).toBe("");

    // Mid elevation (52..95px width -> compact "XX%")
    const midEl = buildRendezvousWhiteboardPatches(
      makeAscentSnapshot("ASCENT_ORBIT", { csmElevationDeg: 2.5 })
    );
    const midWidth = midEl.patches.bar_orb_elev?.width ?? 0;
    expect(midWidth).toBeGreaterThanOrEqual(52);
    expect(midWidth).toBeLessThan(96);
    expect(midEl.patches.bar_orb_elev?.name).toMatch(/^\d+%$/);

    // Intermediate elevation (96..225px width -> concise "EL XX%")
    const interEl = buildRendezvousWhiteboardPatches(
      makeAscentSnapshot("ASCENT_ORBIT", { csmElevationDeg: 7.4 })
    );
    const interWidth = interEl.patches.bar_orb_elev?.width ?? 0;
    expect(interWidth).toBeGreaterThanOrEqual(96);
    expect(interEl.patches.bar_orb_elev?.name).toMatch(/^EL \d+%$/);

    // High elevation (>= full label width -> full descriptive label)
    const highEl = buildRendezvousWhiteboardPatches(
      makeAscentSnapshot("ASCENT_ORBIT", { csmElevationDeg: 22.0 })
    );
    expect(highEl.patches.bar_orb_elev?.width).toBeGreaterThanOrEqual(165);
    expect(highEl.patches.bar_orb_elev?.name).toContain("TPI EL");

    // SOI bar at Earth Launch EPO (near 0% -> narrow width < 52 -> "")
    const epo = buildRendezvousWhiteboardPatches(makeLaunchEpoSnapshot());
    expect(epo.patches.bar_orb_soi?.width).toBeGreaterThanOrEqual(RENDEZVOUS_BAR_MIN_WIDTH);
    expect(epo.patches.bar_orb_soi?.width).toBeLessThan(52);
    expect(epo.patches.bar_orb_soi?.name).toBe("");

    // SOI bar inside Lunar SOI (near 100% -> full label)
    const lunar = buildRendezvousWhiteboardPatches(makeCislunarSnapshot(true));
    expect(lunar.patches.bar_orb_soi?.width).toBeGreaterThanOrEqual(165);
    expect(lunar.patches.bar_orb_soi?.width).toBeLessThanOrEqual(RENDEZVOUS_BAR_MAX_WIDTH);
    expect(lunar.patches.bar_orb_soi?.name).toContain("MOON SOI");
    expect(lunar.patches.orb_regime_card?.name).toContain("Moon");
    expect(lunar.patches.live_soi_note?.name).toContain("Inside 66,183 km SOI");
  });

  it("keeps bar_orb_elev and bar_orb_soi labels strictly single-line across 0%, 26%, 30%, 50%, and 100% fill", () => {
    // Arconis bold mono 11px: ~7.161 px/char + 12px padding
    const assertSingleLineFit = (name: string, width: number, ctx: string) => {
      const available = width - 12;
      const perLine = Math.max(1, Math.floor(available / 7.161));
      expect(name.length, `${ctx} ("${name}" in ${width}px)`).toBeLessThanOrEqual(perLine);
    };

    const fractions = [0, 0.1, 0.26, 0.28, 0.3, 0.5, 1.0];
    for (const frac of fractions) {
      const elevRes = buildRendezvousWhiteboardPatches(
        makeAscentSnapshot("ASCENT_ORBIT", {
          csmElevationDeg: frac * LM_ASCENT_SPEC.tpiElevationDeg,
        })
      );
      assertSingleLineFit(
        elevRes.patches.bar_orb_elev?.name ?? "",
        elevRes.patches.bar_orb_elev?.width ?? 0,
        `bar_orb_elev@${Math.round(frac * 100)}%`
      );

      // Map desired SOI fraction back to moonDistanceM
      const moonDistM =
        frac <= 0.75
          ? EARTH_MOON_DISTANCE_M - (frac / 0.75) * (EARTH_MOON_DISTANCE_M - LUNAR_SOI_RADIUS_M)
          : LUNAR_SOI_RADIUS_M - ((frac - 0.75) / 0.25) * (LUNAR_SOI_RADIUS_M - MOON_RADIUS);
      const cislunarBase = makeCislunarSnapshot(moonDistM <= LUNAR_SOI_RADIUS_M);
      const soiSnap: ObservatorySnapshot = {
        ...cislunarBase,
        cislunar: {
          ...cislunarBase.cislunar!,
          dominantBody: moonDistM <= LUNAR_SOI_RADIUS_M ? "MOON" : "EARTH",
          moonDistanceM: moonDistM,
          earthDistanceM: Math.max(EARTH_RADIUS, EARTH_MOON_DISTANCE_M - moonDistM),
        },
      };
      const soiRes = buildRendezvousWhiteboardPatches(soiSnap);
      assertSingleLineFit(
        soiRes.patches.bar_orb_soi?.name ?? "",
        soiRes.patches.bar_orb_soi?.width ?? 0,
        `bar_orb_soi@${Math.round(frac * 100)}%`
      );
    }
  });

  it("reports Moon as dominant body consistently for a reentry snapshot still inside the lunar SOI", () => {
    const teiInLunarSoi = makeBaseSnapshot({
      stage: TEI_REENTRY_SPLASHDOWN_STAGE,
      phase: "TEI_BURN",
      reentry: {
        lmJettisoned: true,
        smJettisoned: false,
        spsIgnited: true,
        spsThrustN: CSM_SPEC.spsThrustVacN,
        spsPropellantKg: 7_200,
        teiVgoMps: 850,
        teiBurnTimeRemSec: 120,
        earthDistanceM: EARTH_MOON_DISTANCE_M - 10_000_000,
        earthAltitudeM: EARTH_MOON_DISTANCE_M - 10_000_000 - EARTH_RADIUS,
        earthSpeedMps: 1_500,
        flightPathAngleDeg: -1.5,
        predictedEntryPerigeeAltM: 45_000,
        predictedEntryGammaDeg: -6.48,
        machNumber: 0,
        dynamicPressurePa: 0,
        gLoad: 0.4,
        peakGLoad: 0.4,
        bankAngleDeg: 0,
        commandedBankAngleDeg: 0,
        liftToDrag: 0,
        heatFluxWcm2: 0,
        heatLoadJcm2: 0,
        heatShieldTempK: 300,
        avcoatAblatedKg: 0,
        plasmaIntensity: 0,
        commBlackout: false,
        drogueDeployed: false,
        drogueDeployFrac: 0,
        mainChutesDeployed: false,
        mainChutesDeployFrac: 0,
        splashedDown: false,
        splashdownSpeedMps: null,
        rangeToHornetM: EARTH_MOON_DISTANCE_M - 10_000_000,
        cmRcsPropellantKg: 110,
        cmRcsPropellantInitialKg: 110,
      },
    });
    const res = buildRendezvousWhiteboardPatches(teiInLunarSoi);
    expect(res.patches.orb_regime_card?.name).toContain("**Dominant Body:** Moon (Lunar SOI)");
    expect(res.patches.live_soi_note?.name).toContain("Dominant: Moon");
  });

  it("handles NaN/Infinity telemetry defensively without emitting NaN strings", () => {
    const dirty = makeAscentSnapshot("TPI_BURN", {
      csmRangeM: Number.NaN,
      csmElevationDeg: Number.POSITIVE_INFINITY,
      deltaAltitudeM: Number.NaN,
      csmPhaseAngleDeg: Number.NaN,
    });
    const res = buildRendezvousWhiteboardPatches(dirty);
    assertNoNaNOrInfinityInPatches(res.patches);
  });
});

describe("Module 03 — Pure Keplerian Coelliptic Phasing & 26.6° TPI Lab Math", () => {
  it("computes authentic Columbia 110 km circular speed and period (~1,629 m/s, ~118.8 min)", () => {
    const res = computeRendezvousPhasingLab({
      deltaAltKm: COELLIPTIC_NOMINAL_DELTA_H_KM,
      csmPhaseAheadDeg: 1.7,
    });
    expect(res.csmSpeedMps).toBeCloseTo(1629.1, 0);
    expect(res.csmPeriodMin).toBeCloseTo(118.75, 1);
    expect(res.eagleAltKm).toBeCloseTo(82.2, 2);
    expect(res.eagleSpeedMps).toBeGreaterThan(res.csmSpeedMps);
    expect(res.eaglePeriodMin).toBeLessThan(res.csmPeriodMin);
    expect(res.periodAdvantageMin).toBeGreaterThan(2.5);
  });

  it("demonstrates the Phasing Paradox: larger Δh gives shorter period and faster catch-up", () => {
    const smallGap = computeRendezvousPhasingLab({ deltaAltKm: 10, csmPhaseAheadDeg: 15 });
    const nomGap = computeRendezvousPhasingLab({ deltaAltKm: 27.8, csmPhaseAheadDeg: 15 });
    const bigGap = computeRendezvousPhasingLab({ deltaAltKm: 50, csmPhaseAheadDeg: 15 });

    expect(bigGap.eaglePeriodMin).toBeLessThan(nomGap.eaglePeriodMin);
    expect(nomGap.eaglePeriodMin).toBeLessThan(smallGap.eaglePeriodMin);

    expect(bigGap.catchUpRateDegPerMin).toBeGreaterThan(nomGap.catchUpRateDegPerMin);
    expect(nomGap.catchUpRateDegPerMin).toBeGreaterThan(smallGap.catchUpRateDegPerMin);

    expect(bigGap.catchUpDegPerOrbit).toBeGreaterThan(nomGap.catchUpDegPerOrbit);
    expect(bigGap.closingSpeedMps).toBeGreaterThan(nomGap.closingSpeedMps);
  });

  it("hits ~26.6° TPI elevation at the closed-form phase angle for Δh = 27.8 km and opens TPI window", () => {
    const tpiPhase = computeTpiPhaseAngleDeg(COELLIPTIC_NOMINAL_DELTA_H_KM);
    expect(tpiPhase).toBeGreaterThan(1.5);
    expect(tpiPhase).toBeLessThan(1.9);

    const exact = computeRendezvousPhasingLab({
      deltaAltKm: COELLIPTIC_NOMINAL_DELTA_H_KM,
      csmPhaseAheadDeg: tpiPhase,
    });
    expect(exact.losElevationDeg).toBeCloseTo(TPI_TARGET_ELEVATION_DEG, 2);
    expect(exact.tpiWindowOpen).toBe(true);
    expect(exact.tpiStatus).toBe("OPEN");
    expect(exact.timeToTpiMin).toBe(0);
    expect(exact.csmAboveHorizon).toBe(true);

    // Snapped 0.1-deg slider value (1.7°) also cleanly opens the 26.6° ± 1.5° TPI window
    const snapped = computeRendezvousPhasingLab({
      deltaAltKm: COELLIPTIC_NOMINAL_DELTA_H_KM,
      csmPhaseAheadDeg: snapToSlider(tpiPhase, PHASE_MIN_DEG, PHASE_MAX_DEG, 0.1),
    });
    expect(snapped.tpiWindowOpen).toBe(true);
    expect(Math.abs(snapped.losElevationDeg - TPI_TARGET_ELEVATION_DEG)).toBeLessThanOrEqual(1.5);
  });

  it("computes realistic Apollo 11 130° Lambert & Hohmann transfer Δv (~6–25 m/s)", () => {
    const nominal = computeRendezvousPhasingLab({
      deltaAltKm: COELLIPTIC_NOMINAL_DELTA_H_KM,
      csmPhaseAheadDeg: 1.7,
    });
    expect(nominal.tpiBurnDeltaVMps).toBeGreaterThan(6);
    expect(nominal.tpiBurnDeltaVMps).toBeLessThan(10);
    expect(nominal.tpfBurnDeltaVMps).toBeGreaterThan(8);
    expect(nominal.tpfBurnDeltaVMps).toBeLessThan(14);
    expect(nominal.transferDeltaVMps).toBeGreaterThan(14);
    expect(nominal.transferDeltaVMps).toBeLessThan(22);
    expect(nominal.hohmannDeltaVMps).toBeGreaterThan(10);
    expect(nominal.hohmannDeltaVMps).toBeLessThan(15);
    expect(nominal.transferDeltaVMps).toBeGreaterThan(nominal.hohmannDeltaVMps);
    expect(nominal.transferTimeMin).toBeCloseTo(42.9, 0);
  });

  it("distinguishes trailing far behind (+30°), limb-occluded (+42°), and passed (-10°) phases", () => {
    const far = computeRendezvousPhasingLab({ deltaAltKm: 27.8, csmPhaseAheadDeg: 30 });
    expect(far.tpiStatus).toBe("APPROACHING");
    expect(far.tpiWindowOpen).toBe(false);
    expect(far.losElevationDeg).toBeLessThan(0);
    expect(far.csmAboveHorizon).toBe(true);
    expect(far.timeToTpiMin).not.toBeNull();
    expect(far.timeToTpiMin ?? 0).toBeGreaterThan(350);

    const occluded = computeRendezvousPhasingLab({ deltaAltKm: 27.8, csmPhaseAheadDeg: 42 });
    expect(occluded.tpiStatus).toBe("APPROACHING");
    expect(occluded.csmAboveHorizon).toBe(false);
    expect(occluded.tpiWindowOpen).toBe(false);

    const passed = computeRendezvousPhasingLab({ deltaAltKm: 27.8, csmPhaseAheadDeg: -10 });
    expect(passed.tpiStatus).toBe("PASSED");
    expect(passed.tpiWindowOpen).toBe(false);
    expect(passed.timeToTpiMin).toBeNull();
  });

  it("clamps live simulation sync safely onto slider bounds", () => {
    const nullSync = extractLiveRendezvousParams(null);
    expect(nullSync.isLiveAscent).toBe(false);
    expect(nullSync.deltaAltKm).toBe(COELLIPTIC_NOMINAL_DELTA_H_KM);

    const extremeHigh = extractLiveRendezvousParams(
      makeAscentSnapshot("ASCENT_ORBIT", {
        deltaAltitudeM: 180_000,
        csmPhaseAngleDeg: 135,
      })
    );
    expect(extremeHigh.isLiveAscent).toBe(true);
    expect(extremeHigh.deltaAltKm).toBe(DELTA_H_MAX_KM);
    expect(extremeHigh.csmPhaseAheadDeg).toBe(PHASE_MAX_DEG);

    const extremeLow = extractLiveRendezvousParams(
      makeAscentSnapshot("ASCENT_ORBIT", {
        deltaAltitudeM: -20_000,
        csmPhaseAngleDeg: -95,
      })
    );
    expect(extremeLow.deltaAltKm).toBe(DELTA_H_MIN_KM);
    expect(extremeLow.csmPhaseAheadDeg).toBe(PHASE_MIN_DEG);

    const nanSync = extractLiveRendezvousParams(
      makeAscentSnapshot("ASCENT_ORBIT", {
        deltaAltitudeM: Number.NaN,
        csmPhaseAngleDeg: Number.NaN,
      })
    );
    expect(Number.isFinite(nanSync.deltaAltKm)).toBe(true);
    expect(Number.isFinite(nanSync.csmPhaseAheadDeg)).toBe(true);
  });
});

// Sanity check constant availability for SOI coverage
describe("Module 03 — Lunar SOI Boundary Constant Consistency", () => {
  it("uses canonical 66,183 km Laplace Lunar SOI radius", () => {
    expect(LUNAR_SOI_RADIUS_M).toBe(66_183_000);
    expect(LM_ASCENT_SPEC.coellipticDeltaAltM).toBe(27_800);
    expect(LM_ASCENT_SPEC.tpiElevationDeg).toBe(26.6);
  });
});
