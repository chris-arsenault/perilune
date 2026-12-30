import { describe, expect, it } from "vitest";
import {
  CISLUNAR_LOI_STAGE,
  CM_REENTRY_SPEC,
  CSM_SPEC,
  DEFAULT_PERTURBATIONS,
  IDENTITY_QUAT,
  LAUNCH_TLI_STAGE,
  LM_ASCENT_SPEC,
  LUNAR_ASCENT_RENDEZVOUS_STAGE,
  POWERED_DESCENT_STAGE,
  SATURN_V_LIFTOFF_MASS_KG,
  SATURN_V_STAGES,
  TEI_REENTRY_SPLASHDOWN_STAGE,
  ZERO_VEC3,
  type AgcSnapshot,
  type DapPhasePlaneState,
  type FullVehiclePropellantTree,
  type GuidancePhase,
  type KlumppState,
  type ObservatorySnapshot,
  type VehicleState6Dof,
} from "../../contracts";
import {
  SEQUENCE_BASE_SUBTITLES,
  VEHICLE_BASE_SUBTITLES,
  buildMissionWhiteboardPatches,
  resolveSequenceIdForPhase,
} from "./missionWhiteboardBindings";
import {
  APOLLO11_WHITEBOARD_SOURCE,
  MISSION_SEQUENCE_ORDER,
  PROP_BAR_MAX_WIDTH,
  SEQUENCE_BLOCK_ANCHORS,
  WHITEBOARD_CONCEPTS,
  WHITEBOARD_SLIDES,
  extractDeclaredWhiteboardIds,
  getWhiteboardConcept,
} from "./whiteboardSource";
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
      prog: "64",
      verb: "06",
      noun: "68",
      r1: { sign: "+", digits: "00150" },
      r2: { sign: "-", digits: "00042" },
      r3: { sign: "+", digits: "00001" },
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
    execLoadPct: 12,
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
    program: 64,
    tgoSec: 120,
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
    positionEnuM: [0, 0, 100],
    velocityEnuMps: [100, 0, 10],
    accelerationEnuMps2: ZERO_VEC3,
    attitude: IDENTITY_QUAT,
    angularVelocityBodyRadPerSec: ZERO_VEC3,
    eulerAnglesRad: ZERO_VEC3,
    altitudeM: 100,
    terrainElevationM: 0,
    verticalSpeedMps: 10,
    horizontalSpeedMps: 100,
    slantRangeToTargetM: 100,
    downrangeToTargetM: 100,
    crossrangeToTargetM: 0,
    mass: {
      dryMassKg: 799_300,
      totalMassKg: SATURN_V_LIFTOFF_MASS_KG,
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
    ...overrides,
  };
}

function makeFullPropTree(
  overrides?: Partial<FullVehiclePropellantTree>
): FullVehiclePropellantTree {
  return {
    s1cPropKg: SATURN_V_STAGES[0].propellantMassKg,
    s2PropKg: SATURN_V_STAGES[1].propellantMassKg,
    s4bPropKg: SATURN_V_STAGES[2].propellantMassKg,
    spsPropKg: CSM_SPEC.spsPropellantLoadedKg,
    smRcsPropKg: CSM_SPEC.smRcsPropellantInitialKg,
    lmDpsFuelKg: 3_154,
    lmDpsOxKg: 5_046,
    lmApsPropKg: LM_ASCENT_SPEC.apsPropellantLoadedKg,
    lmRcsPropKg: 287,
    lmGearDeployFrac: 0,
    lmUndocked: false,
    lmStaged: false,
    smJettisoned: false,
    ...overrides,
  };
}

function makeBaseSnapshot(overrides?: Partial<ObservatorySnapshot>): ObservatorySnapshot {
  return {
    stage: LAUNCH_TLI_STAGE,
    simTimeSec: 0,
    paused: false,
    timeScale: 1,
    phase: "PRE_LAUNCH",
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
    perf: { stepMs: 1, agcCyclesPerStep: 100, fpsTarget: 60 },
    ...overrides,
  };
}

function assertPatchesCleanAndDeclared(
  patches: WhiteboardPatchMap,
  declaredIds: Set<string>
): void {
  const keys = Object.keys(patches);
  expect(keys.length).toBeGreaterThan(20);

  for (const seqId of [...MISSION_SEQUENCE_ORDER, "seq_csm_orbit"] as const) {
    expect(
      patches[seqId]?.subtitle,
      `Sequence block "${seqId}" must always emit an explicit subtitle`
    ).toBeTypeOf("string");
  }
  for (const vehId of Object.keys(VEHICLE_BASE_SUBTITLES)) {
    expect(
      patches[vehId]?.subtitle,
      `Vehicle block "${vehId}" must always emit an explicit subtitle`
    ).toBeTypeOf("string");
  }

  for (const [id, patch] of Object.entries(patches)) {
    expect(declaredIds.has(id), `Patched ID "${id}" must exist in .arconis source`).toBe(true);
    if (patch.name !== undefined) {
      expect(patch.name).not.toContain("NaN");
      expect(patch.name).not.toContain("Infinity");
    }
    if (patch.subtitle !== undefined) {
      expect(patch.subtitle).not.toContain("NaN");
      expect(patch.subtitle).not.toContain("Infinity");
    }
    for (const num of [
      patch.x,
      patch.y,
      patch.width,
      patch.height,
      patch.look?.opacity,
      patch.look?.strokeOpacity,
      patch.look?.lineWidth,
    ]) {
      if (num !== undefined) {
        expect(Number.isFinite(num)).toBe(true);
      }
    }
  }
}

describe("apollo11MissionWhiteboard source & metadata integrity", () => {
  const declaredIds = extractDeclaredWhiteboardIds(APOLLO11_WHITEBOARD_SOURCE);

  it("declares all required sequence, vehicle, propellant bar, concept, live, and slide IDs", () => {
    for (const seqId of MISSION_SEQUENCE_ORDER) {
      expect(declaredIds.has(seqId), `Missing sequence block ${seqId}`).toBe(true);
    }
    expect(declaredIds.has("seq_csm_orbit")).toBe(true);
    expect(declaredIds.has("live_craft_marker")).toBe(true);
    expect(declaredIds.has("live_status_banner")).toBe(true);

    for (const vehId of [
      "veh_les",
      "veh_cm",
      "veh_sm",
      "veh_lm_ascent",
      "veh_lm_descent",
      "veh_s4b",
      "veh_s2",
      "veh_s1c",
      "bar_sps",
      "bar_lm_aps",
      "bar_lm_dps",
      "bar_s4b",
      "bar_s2",
      "bar_s1c",
      "live_mass_ledger",
    ]) {
      expect(declaredIds.has(vehId), `Missing vehicle/ledger ID ${vehId}`).toBe(true);
    }

    for (const topicId of [
      "topic_epo",
      "live_epo_note",
      "topic_windows",
      "live_windows_note",
      "topic_deltav",
      "live_deltav_note",
      "topic_lor_aero",
      "live_lor_aero_note",
    ]) {
      expect(declaredIds.has(topicId), `Missing topic ID ${topicId}`).toBe(true);
    }

    for (const slide of WHITEBOARD_SLIDES) {
      expect(declaredIds.has(slide.id), `Missing slide ${slide.id}`).toBe(true);
      for (const focusId of slide.focusIds) {
        expect(declaredIds.has(focusId), `Missing focusId ${focusId} for ${slide.id}`).toBe(true);
      }
    }

    expect(WHITEBOARD_SLIDES).toHaveLength(7);
  });

  it("maps every concept entry and child helper ID cleanly", () => {
    for (const concept of WHITEBOARD_CONCEPTS) {
      expect(declaredIds.has(concept.id), `Concept ID ${concept.id} not in .arconis`).toBe(true);
      expect(getWhiteboardConcept(concept.id)?.id).toBe(concept.id);
    }
    expect(getWhiteboardConcept("bar_s1c")?.id).toBe("veh_s1c");
    expect(getWhiteboardConcept("live_epo_note")?.id).toBe("topic_epo");
    expect(getWhiteboardConcept("live_mass_ledger")?.id).toBe("topic_deltav");
    expect(getWhiteboardConcept("unknown_id_xyz")).toBeNull();
  });
});

describe("buildMissionWhiteboardPatches", () => {
  const declaredIds = extractDeclaredWhiteboardIds(APOLLO11_WHITEBOARD_SOURCE);

  it("handles null snapshot with clean pre-launch Apollo 11 defaults", () => {
    const result = buildMissionWhiteboardPatches(null);
    assertPatchesCleanAndDeclared(result.patches, declaredIds);

    expect(result.activeSequenceId).toBe("seq_pad");
    expect(result.activeTopicId).toBe("topic_deltav");
    expect(result.recommendedLab).toBe("rocket");
    expect(result.stats).toBeNull();

    expect(result.patches.live_craft_marker?.x).toBe(SEQUENCE_BLOCK_ANCHORS.seq_pad.x);
    expect(result.patches.live_craft_marker?.y).toBe(SEQUENCE_BLOCK_ANCHORS.seq_pad.markerY);
    expect(result.patches.bar_s1c?.width).toBe(PROP_BAR_MAX_WIDTH);
    expect(result.patches.bar_s1c?.hidden).toBe(false);
    expect(result.patches.veh_s1c?.look?.opacity).toBe(100);
    expect(result.patches.seq_pad?.subtitle).toBe(SEQUENCE_BASE_SUBTITLES.seq_pad);
    expect(result.patches.veh_s1c?.subtitle).toBe(VEHICLE_BASE_SUBTITLES.veh_s1c);
  });

  it("restores canonical baseline subtitle on seq_pad when advancing to seq_ascent and adapts bar text by width", () => {
    const padSnap = makeBaseSnapshot({
      stage: LAUNCH_TLI_STAGE,
      phase: "S1C_BOOST",
      mission: {
        continuousMission: true,
        activeLeg: "LAUNCH",
        missionElapsedSec: 45,
        propellants: makeFullPropTree(),
        handoffCount: 0,
        tliWindowSec: null,
        mcc2DeltaVMps: null,
        doiWindowSec: null,
      },
    });
    const padResult = buildMissionWhiteboardPatches(padSnap);
    expect(padResult.activeSequenceId).toBe("seq_pad");
    expect(padResult.patches.seq_pad?.subtitle).toContain("S-IC BOOST");
    // Banner should not repeat phase label when all 4 windows are null
    expect(padResult.patches.live_status_banner?.name?.split("S-IC BOOST")).toHaveLength(2);

    const makeS2PctSnapshot = (pct: number): ObservatorySnapshot =>
      makeBaseSnapshot({
        stage: LAUNCH_TLI_STAGE,
        phase: "S2_BOOST",
        launch: {
          activeStage: 2,
          stageName: "S-II",
          enginesActive: 5,
          enginesTotal: 5,
          centerEngineCutoff: false,
          interstageAttached: false,
          lesAttached: false,
          holdDownReleased: true,
          towerCleared: true,
          axialGLoad: 1.5,
          stagePropellantKg: SATURN_V_STAGES[1].propellantMassKg * pct,
          stagePropellantInitialKg: SATURN_V_STAGES[1].propellantMassKg,
          stagePropellantPct: pct * 100,
          aero: {
            machNumber: 10,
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
            altitudeM: 120_000,
            densityKgM3: 0,
            pressurePa: 0,
            temperatureK: 200,
            speedOfSoundMps: 300,
          },
          launchAzimuthDeg: 72,
          downrangeM: 350_000,
          gimbalPitchRad: 0,
          gimbalYawRad: 0,
          engineThrustN: 5_115_000,
          engineIspSec: 421,
        },
        mission: {
          continuousMission: true,
          activeLeg: "LAUNCH",
          missionElapsedSec: 250,
          propellants: makeFullPropTree({
            s1cPropKg: 0,
            s2PropKg: SATURN_V_STAGES[1].propellantMassKg * pct,
          }),
          handoffCount: 0,
          tliWindowSec: null,
          mcc2DeltaVMps: null,
          doiWindowSec: null,
        },
      });

    const p100 = buildMissionWhiteboardPatches(makeS2PctSnapshot(1.0));
    const p40 = buildMissionWhiteboardPatches(makeS2PctSnapshot(0.4));
    const p10 = buildMissionWhiteboardPatches(makeS2PctSnapshot(0.1));
    const p5 = buildMissionWhiteboardPatches(makeS2PctSnapshot(0.05));

    // Advancing to seq_ascent must restore seq_pad's baseline subtitle
    expect(p100.activeSequenceId).toBe("seq_ascent");
    expect(p100.patches.seq_pad?.subtitle).toBe(SEQUENCE_BASE_SUBTITLES.seq_pad);

    // Width-adapted bar text prevents overflow as bar shrinks
    expect(p100.patches.bar_s2?.name).toBe("S-II 100% · 456.1 t");
    expect(p40.patches.bar_s2?.name).toBe("40%");
    expect(p10.patches.bar_s2?.name).toBe("");
    expect(p5.patches.bar_s2?.name).toBe("");
  });

  it("tracks Leg 1 (LAUNCH_TLI) S-II boost: ghosts jettisoned S-IC & LES and scales S-II bar monotonically", () => {
    const makeS2Snapshot = (s2PropKg: number): ObservatorySnapshot =>
      makeBaseSnapshot({
        stage: LAUNCH_TLI_STAGE,
        phase: "S2_BOOST",
        vehicle: makeMinimalVehicle({
          getSec: 300,
          altitudeM: 120_000,
          velocityEnuMps: [4_200, 0, 500],
          mass: {
            dryMassKg: 100_000,
            totalMassKg: 210_000 + s2PropKg,
            cgBodyM: ZERO_VEC3,
            inertiaDiagKgM2: [1e6, 1e6, 1e6],
            inertiaProductsKgM2: ZERO_VEC3,
          },
        }),
        launch: {
          activeStage: 2,
          stageName: "S-II",
          enginesActive: 5,
          enginesTotal: 5,
          centerEngineCutoff: false,
          interstageAttached: false,
          lesAttached: false,
          holdDownReleased: true,
          towerCleared: true,
          axialGLoad: 1.6,
          stagePropellantKg: s2PropKg,
          stagePropellantInitialKg: SATURN_V_STAGES[1].propellantMassKg,
          stagePropellantPct: (s2PropKg / SATURN_V_STAGES[1].propellantMassKg) * 100,
          aero: {
            machNumber: 12,
            dynamicPressurePa: 5,
            maxQPa: 34_000,
            angleOfAttackDeg: 0,
            sideslipDeg: 0,
            dragN: 0,
            normalForceN: 0,
            aeroAsymmetryTorqueBodyNm: ZERO_VEC3,
            windSpeedEnuMps: ZERO_VEC3,
          },
          atmosphere: {
            altitudeM: 120_000,
            densityKgM3: 0,
            pressurePa: 0,
            temperatureK: 200,
            speedOfSoundMps: 300,
          },
          launchAzimuthDeg: 72,
          downrangeM: 350_000,
          gimbalPitchRad: 0,
          gimbalYawRad: 0,
          engineThrustN: 5_115_000,
          engineIspSec: 421,
        },
        mission: {
          continuousMission: true,
          activeLeg: "LAUNCH",
          missionElapsedSec: 300,
          propellants: makeFullPropTree({ s1cPropKg: 0, s2PropKg }),
          handoffCount: 0,
          tliWindowSec: null,
          mcc2DeltaVMps: null,
          doiWindowSec: null,
        },
      });

    const full = buildMissionWhiteboardPatches(makeS2Snapshot(456_100));
    const half = buildMissionWhiteboardPatches(makeS2Snapshot(228_050));
    const low = buildMissionWhiteboardPatches(makeS2Snapshot(45_610));
    const empty = buildMissionWhiteboardPatches(makeS2Snapshot(0));

    assertPatchesCleanAndDeclared(half.patches, declaredIds);
    expect(half.activeSequenceId).toBe("seq_ascent");
    expect(half.patches.seq_pad?.look?.fill).toBe("#091f1a"); // done
    expect(half.patches.seq_ascent?.look?.line).toBe("#ff9e2c"); // active burning
    expect(half.patches.veh_s1c?.look?.opacity).toBe(30);
    expect(half.patches.veh_s1c?.look?.dashed).toBe(true);
    expect(half.patches.veh_les?.look?.opacity).toBe(30);
    expect(half.patches.veh_s2?.look?.line).toBe("#ff9e2c");
    expect(half.patches.bar_s1c?.hidden).toBe(true);

    // Monotonic bar width scaling
    expect(full.patches.bar_s2?.width).toBeGreaterThan(half.patches.bar_s2?.width ?? 0);
    expect(half.patches.bar_s2?.width).toBeGreaterThan(low.patches.bar_s2?.width ?? 0);
    expect(empty.patches.bar_s2?.hidden).toBe(true);
  });

  it("tracks Leg 2 (CISLUNAR_LOI) Translunar Coast with S-IVB separated and TLI complete", () => {
    const snapshot = makeBaseSnapshot({
      stage: CISLUNAR_LOI_STAGE,
      phase: "TRANSLUNAR_COAST",
      vehicle: makeMinimalVehicle({
        getSec: 120_000,
        positionEnuM: [180_000_000, 0, 0],
        velocityEnuMps: [0, 1_400, 0],
        mass: {
          dryMassKg: 27_003,
          totalMassKg: 43_800,
          cgBodyM: ZERO_VEC3,
          inertiaDiagKgM2: [1e5, 1e5, 1e5],
          inertiaProductsKgM2: ZERO_VEC3,
        },
      }),
      cislunar: {
        stackConfig: "CSM_LM_DOCKED",
        activeEngine: "SPS",
        engineIgnited: false,
        engineThrustN: 0,
        engineIspSec: CSM_SPEC.spsIspVacSec,
        gimbalPitchRad: 0,
        gimbalYawRad: 0,
        s4bPropellantKg: 0,
        s4bPropellantInitialKg: 69_700,
        spsPropellantKg: 17_800,
        spsPropellantInitialKg: CSM_SPEC.spsPropellantLoadedKg,
        smRcsPropellantKg: 540,
        dominantBody: "EARTH",
        earthDistanceM: 180_000_000,
        earthAltitudeM: 173_629_000,
        earthSpeedMps: 1_400,
        moonPositionEciM: [384_400_000, 0, 0],
        moonVelocityEciMps: [0, 1_022, 0],
        moonDistanceM: 204_400_000,
        moonAltitudeM: 202_662_600,
        moonRelativeSpeedMps: 1_500,
        lunarPeriluneAltM: 110_000,
        timeToPeriluneSec: 150_000,
        losBehindMoon: false,
        slaPanelsDeployed: true,
        lmDocked: true,
        dockingRangeM: 0,
        dockingClosureMps: 0,
        vgoMps: 0,
        burnDurationSec: 0,
        ptcRollActive: true,
        coastIntegratorActive: true,
      },
      mission: {
        continuousMission: true,
        activeLeg: "CISLUNAR",
        missionElapsedSec: 120_000,
        propellants: makeFullPropTree({
          s1cPropKg: 0,
          s2PropKg: 0,
          s4bPropKg: 0,
          spsPropKg: 17_800,
        }),
        handoffCount: 1,
        tliWindowSec: 9_856,
        mcc2DeltaVMps: 6.2,
        doiWindowSec: null,
      },
    });

    const result = buildMissionWhiteboardPatches(snapshot);
    assertPatchesCleanAndDeclared(result.patches, declaredIds);

    expect(result.activeSequenceId).toBe("seq_tlc");
    expect(result.patches.veh_s4b?.look?.opacity).toBe(30);
    expect(result.patches.veh_s4b?.look?.dashed).toBe(true);
    expect(result.patches.bar_s4b?.hidden).toBe(true);
    expect(result.patches.bar_sps?.hidden).toBe(false);
    expect(result.patches.live_craft_marker?.x).toBe(SEQUENCE_BLOCK_ANCHORS.seq_tlc.x);
  });

  it("tracks Leg 3 (POWERED_DESCENT) P64 Approach with parallel CSM solo orbit highlighted", () => {
    const snapshot = makeBaseSnapshot({
      stage: POWERED_DESCENT_STAGE,
      phase: "P64_APPROACH",
      vehicle: makeMinimalVehicle({
        getSec: 369_600,
        altitudeM: 1_500,
        positionEnuM: [2_500, -100, 1_500],
        velocityEnuMps: [-65, 2, -18],
        mass: {
          dryMassKg: 6_608,
          totalMassKg: 8_100,
          cgBodyM: ZERO_VEC3,
          inertiaDiagKgM2: [1e4, 1e4, 1e4],
          inertiaProductsKgM2: ZERO_VEC3,
        },
        propellant: {
          dpsFuelKg: 540,
          dpsOxidizerKg: 860,
          dpsPropellantTotalKg: 1_400,
          dpsPropellantInitialKg: 8_200,
          dpsPropellantPct: 17.1,
          hoverSecondsRemaining: 80,
          rcsPropellantKg: 210,
          rcsPropellantInitialKg: 287,
          sloshAngleRad: [0, 0],
          lowLevelLight: false,
        },
        dps: {
          armed: true,
          ignited: true,
          throttleCmd: 0.4,
          throttleActual: 0.4,
          thrustN: 18_000,
          massFlowKgPerSec: 6.0,
          ispSec: 311,
          gimbalPitchRad: 0,
          gimbalRollRad: 0,
          gimbalPitchCmdRad: 0,
          gimbalRollCmdRad: 0,
          chamberTempK: 1500,
          exhaustPlumeFactor: 0.4,
        },
      }),
      mission: {
        continuousMission: true,
        activeLeg: "DESCENT",
        missionElapsedSec: 369_600,
        propellants: makeFullPropTree({
          s1cPropKg: 0,
          s2PropKg: 0,
          s4bPropKg: 0,
          spsPropKg: 6_500,
          lmDpsFuelKg: 540,
          lmDpsOxKg: 860,
          lmGearDeployFrac: 1,
          lmUndocked: true,
        }),
        handoffCount: 3,
        tliWindowSec: 9_856,
        mcc2DeltaVMps: 5.5,
        doiWindowSec: 365_000,
      },
    });

    const result = buildMissionWhiteboardPatches(snapshot);
    assertPatchesCleanAndDeclared(result.patches, declaredIds);

    expect(result.activeSequenceId).toBe("seq_pdi");
    expect(result.patches.seq_csm_orbit?.look?.line).toBe("#a78bfa"); // violet parallel track active
    expect(result.patches.veh_lm_descent?.look?.line).toBe("#ff9e2c"); // DPS burning
    expect(result.patches.veh_cm?.look?.line).toBe("#a78bfa"); // Columbia orbiting overhead
    expect(result.patches.veh_sm?.look?.line).toBe("#a78bfa");
    expect(result.patches.live_mass_ledger?.name).toContain("Deployed & Locked");
  });

  it("tracks Leg 4 (LUNAR_ASCENT_RENDEZVOUS) after staging: leaves LM Descent on Moon and lights APS", () => {
    const snapshot = makeBaseSnapshot({
      stage: LUNAR_ASCENT_RENDEZVOUS_STAGE,
      phase: "ASCENT_BURN",
      vehicle: makeMinimalVehicle({
        getSec: 447_900,
        altitudeM: 9_500,
        positionEnuM: [-40_000, 0, 9_500],
        velocityEnuMps: [-950, 0, 120],
        mass: {
          dryMassKg: LM_ASCENT_SPEC.dryMassKg,
          totalMassKg: 3_600,
          cgBodyM: ZERO_VEC3,
          inertiaDiagKgM2: [5e3, 5e3, 5e3],
          inertiaProductsKgM2: ZERO_VEC3,
        },
      }),
      ascent: {
        staged: true,
        apsIgnited: true,
        apsThrustN: LM_ASCENT_SPEC.apsThrustVacN,
        apsIspSec: LM_ASCENT_SPEC.apsIspVacSec,
        apsPropellantKg: 1_100,
        apsPropellantInitialKg: LM_ASCENT_SPEC.apsPropellantLoadedKg,
        apsPropellantPct: 47.4,
        burnElapsedSec: 210,
        targetInsertionAltM: 18_300,
        targetHorizVelMps: 1_686,
        velocityToGoMps: 720,
        timeToCutoffSec: 205,
        csmRangeM: 320_000,
        csmRangeRateMps: -240,
        csmElevationDeg: 18.2,
        csmPhaseAngleDeg: 12.1,
        csmAltitudeM: 110_000,
        deltaAltitudeM: 100_500,
        radarLocked: true,
        activeManeuver: "P12_ASCENT",
        nextManeuverEtaSec: 2_400,
        nextManeuverDvMps: 15,
        docked: false,
        descentStagePosEnuM: ZERO_VEC3,
        lunarOrbitPeriluneAltM: -1_200_000,
        lunarOrbitApoluneAltM: 20_000,
        lunarOrbitEccentricity: 0.7,
      },
      mission: {
        continuousMission: true,
        activeLeg: "ASCENT",
        missionElapsedSec: 447_900,
        propellants: makeFullPropTree({
          s1cPropKg: 0,
          s2PropKg: 0,
          s4bPropKg: 0,
          spsPropKg: 6_500,
          lmDpsFuelKg: 0,
          lmDpsOxKg: 0,
          lmApsPropKg: 1_100,
          lmGearDeployFrac: 1,
          lmUndocked: true,
          lmStaged: true,
        }),
        handoffCount: 4,
        tliWindowSec: 9_856,
        mcc2DeltaVMps: 5.5,
        doiWindowSec: 365_000,
        ascentWindowSec: 447_720,
      },
    });

    const result = buildMissionWhiteboardPatches(snapshot);
    assertPatchesCleanAndDeclared(result.patches, declaredIds);

    expect(result.activeSequenceId).toBe("seq_ascent_rndz");
    expect(result.patches.veh_lm_descent?.look?.opacity).toBe(30);
    expect(result.patches.veh_lm_descent?.look?.dashed).toBe(true);
    expect(result.patches.bar_lm_dps?.hidden).toBe(true);
    expect(result.patches.veh_lm_ascent?.look?.line).toBe("#ff9e2c");
    expect(result.patches.veh_lm_ascent?.subtitle).toContain("RS-18 APS FIRING");
    expect(result.patches.bar_lm_aps?.hidden).toBe(false);
  });

  it("distinguishes LM RCS rendezvous burns from RS-18 APS burns and aligns TD&E / LM_UNDOCKING status", () => {
    const csiRcsSnap = makeBaseSnapshot({
      stage: LUNAR_ASCENT_RENDEZVOUS_STAGE,
      phase: "CSI_BURN",
      vehicle: makeMinimalVehicle({
        getSec: 451_000,
        altitudeM: 84_000,
        rcsJets: [
          {
            id: "Q1-F",
            quad: 1,
            positionBodyM: [1, 1, 1],
            forceDirBody: [1, 0, 0],
            thrustN: 445,
            firing: true,
            dutyCycle: 1,
            pulseCount: 10,
            channel: 0o5,
            bitMask: 1,
          },
        ],
      }),
      ascent: {
        staged: true,
        apsIgnited: false,
        apsThrustN: 0,
        apsIspSec: LM_ASCENT_SPEC.apsIspVacSec,
        apsPropellantKg: 140,
        apsPropellantInitialKg: LM_ASCENT_SPEC.apsPropellantLoadedKg,
        apsPropellantPct: 6,
        burnElapsedSec: 435,
        targetInsertionAltM: 18_300,
        targetHorizVelMps: 1_686,
        velocityToGoMps: 12,
        timeToCutoffSec: 15,
        csmRangeM: 180_000,
        csmRangeRateMps: -25,
        csmElevationDeg: 22,
        csmPhaseAngleDeg: 8,
        csmAltitudeM: 110_000,
        deltaAltitudeM: 26_000,
        radarLocked: true,
        activeManeuver: "CSI",
        nextManeuverEtaSec: 1_800,
        nextManeuverDvMps: 10,
        docked: false,
        descentStagePosEnuM: null,
        lunarOrbitPeriluneAltM: 18_000,
        lunarOrbitApoluneAltM: 86_000,
        lunarOrbitEccentricity: 0.02,
      },
      mission: {
        continuousMission: true,
        activeLeg: "ASCENT",
        missionElapsedSec: 451_000,
        propellants: makeFullPropTree({
          s1cPropKg: 0,
          s2PropKg: 0,
          s4bPropKg: 0,
          spsPropKg: 6_500,
          lmDpsFuelKg: 0,
          lmDpsOxKg: 0,
          lmApsPropKg: 140,
          lmRcsPropKg: 210,
          lmGearDeployFrac: 1,
          lmUndocked: true,
          lmStaged: true,
        }),
        handoffCount: 4,
        tliWindowSec: 9_856,
        mcc2DeltaVMps: 5.5,
        doiWindowSec: 365_000,
        ascentWindowSec: 447_720,
      },
    });
    const csiRes = buildMissionWhiteboardPatches(csiRcsSnap);
    assertPatchesCleanAndDeclared(csiRes.patches, declaredIds);
    expect(csiRes.patches.veh_lm_ascent?.subtitle).toContain("LM RCS FIRING");
    expect(csiRes.patches.veh_lm_ascent?.subtitle).not.toContain("RS-18 APS FIRING");

    // CISLUNAR_LOI during TDE_DOCKING (CSM_FREE_TDE) and LM_UNDOCKING
    const tdeSnap = makeBaseSnapshot({
      stage: CISLUNAR_LOI_STAGE,
      phase: "TDE_DOCKING",
      cislunar: {
        stackConfig: "CSM_FREE_TDE",
        activeEngine: "NONE",
        engineIgnited: false,
        engineThrustN: 0,
        engineIspSec: CSM_SPEC.spsIspVacSec,
        gimbalPitchRad: 0,
        gimbalYawRad: 0,
        s4bPropellantKg: 0,
        s4bPropellantInitialKg: 69_700,
        spsPropellantKg: CSM_SPEC.spsPropellantLoadedKg,
        spsPropellantInitialKg: CSM_SPEC.spsPropellantLoadedKg,
        smRcsPropellantKg: 580,
        dominantBody: "EARTH",
        earthDistanceM: 22_000_000,
        earthAltitudeM: 15_629_000,
        earthSpeedMps: 5_200,
        moonPositionEciM: [384_400_000, 0, 0],
        moonVelocityEciMps: [0, 1_022, 0],
        moonDistanceM: 362_400_000,
        moonAltitudeM: 360_662_600,
        moonRelativeSpeedMps: 5_000,
        lunarPeriluneAltM: 110_000,
        timeToPeriluneSec: 250_000,
        losBehindMoon: false,
        slaPanelsDeployed: true,
        lmDocked: false,
        dockingRangeM: 22,
        dockingClosureMps: -0.2,
        vgoMps: 0,
        burnDurationSec: 0,
        ptcRollActive: false,
        coastIntegratorActive: false,
      },
      mission: {
        continuousMission: true,
        activeLeg: "CISLUNAR",
        missionElapsedSec: 12_000,
        propellants: makeFullPropTree({ s1cPropKg: 0, s2PropKg: 0, s4bPropKg: 0 }),
        handoffCount: 1,
        tliWindowSec: 9_856,
        mcc2DeltaVMps: null,
        doiWindowSec: null,
      },
    });
    const tdeRes = buildMissionWhiteboardPatches(tdeSnap);
    assertPatchesCleanAndDeclared(tdeRes.patches, declaredIds);
    expect(tdeRes.patches.live_mass_ledger?.name).toContain("TD&E Flip / Docking");
    expect(tdeRes.patches.seq_tde?.subtitle).toContain("15.6 Mm");

    const undockSnap = makeBaseSnapshot({
      stage: CISLUNAR_LOI_STAGE,
      phase: "LM_UNDOCKING",
      mission: {
        continuousMission: true,
        activeLeg: "CISLUNAR",
        missionElapsedSec: 360_000,
        propellants: makeFullPropTree({
          s1cPropKg: 0,
          s2PropKg: 0,
          s4bPropKg: 0,
          lmGearDeployFrac: 1,
          lmUndocked: true,
        }),
        handoffCount: 2,
        tliWindowSec: 9_856,
        mcc2DeltaVMps: 4.5,
        doiWindowSec: 365_000,
      },
    });
    const undockRes = buildMissionWhiteboardPatches(undockSnap);
    assertPatchesCleanAndDeclared(undockRes.patches, declaredIds);
    expect(undockRes.patches.seq_csm_orbit?.look?.line).toBe("#a78bfa");
    expect(undockRes.patches.veh_cm?.look?.line).toBe("#a78bfa");
    expect(undockRes.patches.veh_sm?.look?.line).toBe("#a78bfa");
  });

  it("tracks Leg 5 (TEI_REENTRY_SPLASHDOWN) Entry Plasma: only CM-107 survives", () => {
    const snapshot = makeBaseSnapshot({
      stage: TEI_REENTRY_SPLASHDOWN_STAGE,
      phase: "ENTRY_PLASMA",
      vehicle: makeMinimalVehicle({
        getSec: 702_350,
        altitudeM: 62_000,
        positionEnuM: [6_433_000, 0, 0],
        velocityEnuMps: [0, 9_800, 0],
        mass: {
          dryMassKg: CM_REENTRY_SPEC.cmEntryDryMassKg,
          totalMassKg: CM_REENTRY_SPEC.cmEntryTotalMassKg,
          cgBodyM: ZERO_VEC3,
          inertiaDiagKgM2: [5e3, 5e3, 5e3],
          inertiaProductsKgM2: ZERO_VEC3,
        },
      }),
      reentry: {
        lmJettisoned: true,
        smJettisoned: true,
        spsIgnited: false,
        spsThrustN: 0,
        spsPropellantKg: 0,
        teiVgoMps: 0,
        teiBurnTimeRemSec: 0,
        earthDistanceM: 6_433_000,
        earthAltitudeM: 62_000,
        earthSpeedMps: 9_800,
        flightPathAngleDeg: -3.2,
        predictedEntryPerigeeAltM: null,
        predictedEntryGammaDeg: -6.48,
        machNumber: 31.5,
        dynamicPressurePa: 18_500,
        gLoad: 6.4,
        peakGLoad: 6.6,
        bankAngleDeg: 42,
        commandedBankAngleDeg: 40,
        liftToDrag: 0.3,
        heatFluxWcm2: 340,
        heatLoadJcm2: 12_000,
        heatShieldTempK: 2_680,
        avcoatAblatedKg: 28,
        plasmaIntensity: 0.92,
        commBlackout: true,
        drogueDeployed: false,
        drogueDeployFrac: 0,
        mainChutesDeployed: false,
        mainChutesDeployFrac: 0,
        splashedDown: false,
        splashdownSpeedMps: null,
        rangeToHornetM: 820_000,
        cmRcsPropellantKg: 88,
        cmRcsPropellantInitialKg: 110,
      },
      mission: {
        continuousMission: true,
        activeLeg: "RETURN",
        missionElapsedSec: 702_350,
        propellants: makeFullPropTree({
          s1cPropKg: 0,
          s2PropKg: 0,
          s4bPropKg: 0,
          spsPropKg: 0,
          lmDpsFuelKg: 0,
          lmDpsOxKg: 0,
          lmApsPropKg: 0,
          lmGearDeployFrac: 1,
          lmUndocked: false,
          lmStaged: true,
          smJettisoned: true,
        }),
        handoffCount: 6,
        tliWindowSec: 9_856,
        mcc2DeltaVMps: 5.5,
        doiWindowSec: 365_000,
        ascentWindowSec: 447_720,
        teiWindowSec: 487_422,
        smJettisoned: true,
      },
    });

    const result = buildMissionWhiteboardPatches(snapshot);
    assertPatchesCleanAndDeclared(result.patches, declaredIds);

    expect(result.activeSequenceId).toBe("seq_entry");
    expect(result.patches.veh_cm?.look?.opacity).toBe(100);
    expect(result.patches.veh_cm?.look?.line).toBe("#32f59a");

    for (const shedId of [
      "veh_les",
      "veh_sm",
      "veh_lm_ascent",
      "veh_lm_descent",
      "veh_s4b",
      "veh_s2",
      "veh_s1c",
    ]) {
      expect(result.patches[shedId]?.look?.opacity, `${shedId} should ghost`).toBe(30);
      expect(result.patches[shedId]?.look?.dashed, `${shedId} should be dashed`).toBe(true);
    }
    for (const barId of ["bar_s1c", "bar_s2", "bar_s4b", "bar_sps", "bar_lm_dps", "bar_lm_aps"]) {
      expect(result.patches[barId]?.hidden, `${barId} should be hidden`).toBe(true);
    }
    expect(result.patches.live_lor_aero_note?.name).toContain("2680 K");
  });

  it("maps every GuidancePhase cleanly without NaN even under corrupted inputs", () => {
    const allPhases: readonly GuidancePhase[] = [
      "PRE_LAUNCH",
      "S1C_BOOST",
      "S2_BOOST",
      "S4B_BOOST",
      "EARTH_ORBIT",
      "TLI_BURN",
      "TDE_DOCKING",
      "TRANSLUNAR_COAST",
      "MCC_BURN",
      "LOI_BURN",
      "LUNAR_ORBIT",
      "LM_UNDOCKING",
      "DOI_BURN",
      "PRE_PDI",
      "P63_BRAKING",
      "P64_APPROACH",
      "P65_AUTO_LAND",
      "P66_TERMINAL",
      "P68_LANDED",
      "ABORT",
      "SURFACE_STAY",
      "ASCENT_BURN",
      "ASCENT_ORBIT",
      "CSI_BURN",
      "CDH_BURN",
      "TPI_BURN",
      "TPF_BRAKING",
      "LUNAR_DOCKING",
      "DOCKED_LUNAR_ORBIT",
      "LM_JETTISON",
      "TEI_BURN",
      "TRANSEARTH_COAST",
      "MCC_RETURN_BURN",
      "SM_JETTISON",
      "ENTRY_INTERFACE",
      "ENTRY_PLASMA",
      "DROGUE_DEPLOY",
      "MAIN_CHUTES",
      "SPLASHDOWN",
    ];

    for (const phase of allPhases) {
      const seqId = resolveSequenceIdForPhase(phase);
      expect(SEQUENCE_BLOCK_ANCHORS[seqId]).toBeDefined();
    }

    // Corrupted NaN telemetry guard
    const corrupt = makeBaseSnapshot({
      phase: "EARTH_ORBIT",
      vehicle: makeMinimalVehicle({
        getSec: Number.NaN,
        altitudeM: Number.POSITIVE_INFINITY,
        positionEnuM: [Number.NaN, 0, Number.NaN],
        velocityEnuMps: [Number.NaN, Number.NaN, Number.NaN],
        mass: {
          dryMassKg: Number.NaN,
          totalMassKg: Number.NaN,
          cgBodyM: ZERO_VEC3,
          inertiaDiagKgM2: [1, 1, 1],
          inertiaProductsKgM2: ZERO_VEC3,
        },
      }),
    });

    const result = buildMissionWhiteboardPatches(corrupt);
    assertPatchesCleanAndDeclared(result.patches, declaredIds);
  });
});
