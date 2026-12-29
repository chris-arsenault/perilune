import { createRig, type Rig, type RigOptions } from "voltaflora/rig";
import { afterEach, describe, expect, it, vi } from "vitest";
import {
  CISLUNAR_LOI_STAGE,
  CM_REENTRY_SPEC,
  CSM_SPEC,
  EARTH_RECOVERY_FRAME_DESCRIPTOR,
  LAUNCH_TLI_STAGE,
  LM_ASCENT_SPEC,
  LUNAR_ASCENT_RENDEZVOUS_STAGE,
  POWERED_DESCENT_STAGE,
  TEI_REENTRY_SPLASHDOWN_STAGE,
  type AscentRendezvousTelemetry,
  type CislunarTelemetry,
  type GuidancePhase,
  type LaunchVehicleTelemetry,
  type MissionContinuityTelemetry,
  type MissionStageDescriptor,
  type ObservatorySnapshot,
  type ReentryTelemetry,
} from "../contracts";
import {
  APOLLO11_MISSION_RIG_DOCUMENT,
  PeriluneSoundEngine,
  RIG_LAYER_IDS,
  SOUNDTRACK_TRACKS,
  TRACK_RIG_BASELINES,
  computeActiveRigLayers,
  computeAdaptiveRigMacros,
  phaseToSoundtrackStage,
  selectTrackForSnapshot,
  type SoundtrackTrackId,
} from "./soundEngine";

function makeAudioTestSnapshot(
  simTimeSec: number,
  phase: ObservatorySnapshot["phase"],
  launch?: LaunchVehicleTelemetry,
  stage: MissionStageDescriptor = launch ? LAUNCH_TLI_STAGE : POWERED_DESCENT_STAGE,
  cislunar?: CislunarTelemetry,
  timeScale = 1,
  mission?: MissionContinuityTelemetry,
  ascent?: AscentRendezvousTelemetry,
  reentry?: ReentryTelemetry
): ObservatorySnapshot {
  return {
    stage,
    simTimeSec,
    paused: false,
    timeScale,
    phase,
    launch,
    cislunar,
    ascent,
    reentry,
    mission,
    controlMode: "PGNS_AUTO",
    vehicle: {
      dps: { ignited: false, throttleActual: 0 },
      propellant: { sloshAngleRad: [0, 0] },
      rcsJets: [],
      legs: [],
      radar: { dataGood: false },
      contactLight: false,
      touchdownVerticalSpeedMps: null,
      verticalSpeedMps: 0,
    },
    agc: { dsky: { alarmCount: 0, alarmCode: null } },
  } as unknown as ObservatorySnapshot;
}

function makeReentryAudioState(overrides: Partial<ReentryTelemetry> = {}): ReentryTelemetry {
  return {
    lmJettisoned: true,
    smJettisoned: false,
    spsIgnited: false,
    spsThrustN: 0,
    spsPropellantKg: 6_200,
    teiVgoMps: 990,
    teiBurnTimeRemSec: 150,
    earthDistanceM: 384_400_000,
    earthAltitudeM: 378_029_000,
    earthSpeedMps: 1_800,
    flightPathAngleDeg: -6.48,
    predictedEntryPerigeeAltM: 38_000,
    predictedEntryGammaDeg: -6.48,
    machNumber: 0,
    dynamicPressurePa: 0,
    gLoad: 0,
    peakGLoad: 0,
    bankAngleDeg: 0,
    commandedBankAngleDeg: 0,
    liftToDrag: 0.3,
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
    rangeToHornetM: 2_400_000,
    cmRcsPropellantKg: CM_REENTRY_SPEC.cmRcsPropellantKg,
    cmRcsPropellantInitialKg: CM_REENTRY_SPEC.cmRcsPropellantKg,
    ...overrides,
  };
}

function makeAscentAudioState(
  overrides: Partial<AscentRendezvousTelemetry> = {}
): AscentRendezvousTelemetry {
  return {
    staged: false,
    apsIgnited: false,
    apsThrustN: 0,
    apsIspSec: LM_ASCENT_SPEC.apsIspVacSec,
    apsPropellantKg: LM_ASCENT_SPEC.apsPropellantLoadedKg,
    apsPropellantInitialKg: LM_ASCENT_SPEC.apsPropellantLoadedKg,
    apsPropellantPct: 100,
    burnElapsedSec: 0,
    targetInsertionAltM: LM_ASCENT_SPEC.targetInsertionAltM,
    targetHorizVelMps: LM_ASCENT_SPEC.targetInsertionHorizVelMps,
    velocityToGoMps: 1_850,
    timeToCutoffSec: 434,
    csmRangeM: 320_000,
    csmRangeRateMps: -250,
    csmElevationDeg: 18.0,
    csmPhaseAngleDeg: -14.0,
    csmAltitudeM: 110_000,
    deltaAltitudeM: 110_000,
    radarLocked: false,
    activeManeuver: "NONE",
    nextManeuverEtaSec: 120,
    nextManeuverDvMps: 1_850,
    docked: false,
    descentStagePosEnuM: [0, 0, 0],
    lunarOrbitPeriluneAltM: 0,
    lunarOrbitApoluneAltM: 0,
    lunarOrbitEccentricity: 0,
    ...overrides,
  };
}

function makeCislunarAudioState(overrides: Partial<CislunarTelemetry> = {}): CislunarTelemetry {
  return {
    stackConfig: "CSM_FREE_TDE",
    activeEngine: "NONE",
    engineIgnited: false,
    engineThrustN: 0,
    engineIspSec: 314.5,
    gimbalPitchRad: 0,
    gimbalYawRad: 0,
    s4bPropellantKg: 0,
    s4bPropellantInitialKg: 69_700,
    spsPropellantKg: 18_100,
    spsPropellantInitialKg: 18_100,
    smRcsPropellantKg: 600,
    dominantBody: "EARTH",
    earthDistanceM: 12_000_000,
    earthAltitudeM: 5_629_000,
    earthSpeedMps: 7_500,
    moonPositionEciM: [384_400_000, 0, 0],
    moonVelocityEciMps: [0, 1_022, 0],
    moonDistanceM: 372_400_000,
    moonAltitudeM: 370_662_600,
    moonRelativeSpeedMps: 7_500,
    lunarPeriluneAltM: 115_000,
    timeToPeriluneSec: 260_000,
    losBehindMoon: false,
    slaPanelsDeployed: true,
    lmDocked: false,
    dockingRangeM: 12,
    dockingClosureMps: 0.25,
    vgoMps: 0,
    burnDurationSec: 0,
    ptcRollActive: false,
    coastIntegratorActive: false,
    ...overrides,
  };
}

function makeLaunchAudioState(activeStage: 1 | 2 | 3 | 4): LaunchVehicleTelemetry {
  return {
    activeStage,
    stageName: activeStage === 1 ? "S-IC" : activeStage === 2 ? "S-II" : "S-IVB",
    enginesActive: activeStage === 4 ? 0 : 5,
    enginesTotal: 5,
    centerEngineCutoff: false,
    interstageAttached: true,
    lesAttached: true,
    holdDownReleased: true,
    towerCleared: true,
    axialGLoad: 2.0,
    stagePropellantKg: 500_000,
    stagePropellantInitialKg: 2_000_000,
    stagePropellantPct: 25,
    aero: {
      machNumber: 1.5,
      dynamicPressurePa: 20_000,
      maxQPa: 30_000,
      angleOfAttackDeg: 0,
      sideslipDeg: 0,
      dragN: 100_000,
      normalForceN: 0,
      aeroAsymmetryTorqueBodyNm: [0, 0, 0],
      windSpeedEnuMps: [0, 0, 0],
    },
    atmosphere: {
      altitudeM: 10_000,
      densityKgM3: 0.4,
      pressurePa: 26_000,
      temperatureK: 223,
      speedOfSoundMps: 299,
    },
    launchAzimuthDeg: 72,
    downrangeM: 10_000,
    gimbalPitchRad: 0,
    gimbalYawRad: 0,
    engineThrustN: 33_850_000,
    engineIspSec: 280,
  };
}

describe("PeriluneSoundEngine & Voltaflora stage soundtrack mapping", () => {
  it("maps every Powered Descent phase to an appropriate tagged Voltaflora track", () => {
    expect(phaseToSoundtrackStage("PRE_PDI")).toBe("descent-braking");
    expect(phaseToSoundtrackStage("P63_BRAKING")).toBe("descent-braking");
    expect(phaseToSoundtrackStage("P64_APPROACH")).toBe("descent-approach");
    expect(phaseToSoundtrackStage("P65_AUTO_LAND")).toBe("descent-terminal");
    expect(phaseToSoundtrackStage("P66_TERMINAL")).toBe("descent-terminal");
    expect(phaseToSoundtrackStage("ABORT")).toBe("descent-terminal");
    expect(phaseToSoundtrackStage("P68_LANDED")).toBe("descent-tranquility");

    const tracks = Object.values(SOUNDTRACK_TRACKS);
    expect(tracks).toHaveLength(14);
    expect(APOLLO11_MISSION_RIG_DOCUMENT).toContain("Voltaflora project 1");
    for (const track of tracks) {
      expect(track.sourceDoc).toBe("apollo11-mission.vf.txt");
      expect(TRACK_RIG_BASELINES[track.id].bpm).toBe(track.bpm);
      expect(track.phases.length).toBeGreaterThan(0);
      expect(track.bpm).toBeGreaterThanOrEqual(60);
    }

    expect(SOUNDTRACK_TRACKS["ascent-liftoff"]).toMatchObject({
      id: "ascent-liftoff",
      title: "Tranquility Liftoff",
      sourceDoc: "apollo11-mission.vf.txt",
      primaryStage: "LUNAR_ASCENT_RENDEZVOUS",
      bpm: 114,
    });
    expect(SOUNDTRACK_TRACKS["ascent-rendezvous"]).toMatchObject({
      id: "ascent-rendezvous",
      title: "Columbia Rendezvous",
      sourceDoc: "apollo11-mission.vf.txt",
      primaryStage: "LUNAR_ASCENT_RENDEZVOUS",
      bpm: 94,
    });
    expect(SOUNDTRACK_TRACKS["return-reentry"]).toMatchObject({
      id: "return-reentry",
      title: "Homeward Plasma",
      sourceDoc: "apollo11-mission.vf.txt",
      primaryStage: "TEI_REENTRY_SPLASHDOWN",
      bpm: 112,
    });
    expect(SOUNDTRACK_TRACKS["return-splashdown"]).toMatchObject({
      id: "return-splashdown",
      title: "Pacific Homecoming",
      sourceDoc: "apollo11-mission.vf.txt",
      primaryStage: "TEI_REENTRY_SPLASHDOWN",
      bpm: 100,
    });
  });

  it("handles mute, music, sfx toggles and dispose cleanly in headless Node", () => {
    const engine = new PeriluneSoundEngine();
    const seen: boolean[] = [];
    const unsub = engine.subscribe((st) => seen.push(st.muted));

    expect(engine.getState().muted).toBe(false);
    expect(engine.getState().musicEnabled).toBe(true);
    expect(engine.getState().sfxEnabled).toBe(true);

    engine.toggleMuted();
    expect(engine.getState().muted).toBe(true);
    engine.setMusicEnabled(false);
    expect(engine.getState().musicEnabled).toBe(false);
    engine.setSfxEnabled(false);
    expect(engine.getState().sfxEnabled).toBe(false);

    // Safe no-ops without browser Web Audio
    engine.playDskyKey("PRO");
    engine.playAlarm(0o1202);
    engine.playContactLight();
    engine.playRadarLock();
    engine.playPhaseTransition("P64_APPROACH");

    unsub();
    engine.dispose();
    expect(seen).toContain(true);
  });

  it("maps Saturn V launch phases to dedicated launch tracks, triggers stage-sep on continuous staging, and suppresses spurious SFX on preset jumps or stage switches", () => {
    expect(phaseToSoundtrackStage("PRE_LAUNCH")).toBe("launch-ascent");
    expect(phaseToSoundtrackStage("S1C_BOOST")).toBe("launch-ascent");
    expect(phaseToSoundtrackStage("S2_BOOST")).toBe("launch-climb");
    expect(phaseToSoundtrackStage("S4B_BOOST")).toBe("launch-climb");
    expect(phaseToSoundtrackStage("EARTH_ORBIT")).toBe("launch-orbit");
    expect(SOUNDTRACK_TRACKS["launch-ascent"].primaryStage).toBe("LAUNCH_TLI");
    expect(SOUNDTRACK_TRACKS["launch-climb"].primaryStage).toBe("LAUNCH_TLI");
    expect(SOUNDTRACK_TRACKS["launch-orbit"].primaryStage).toBe("LAUNCH_TLI");

    const engine = new PeriluneSoundEngine();
    const stageSepSpy = vi.spyOn(engine, "playStageSeparation");
    const phaseSpy = vi.spyOn(engine, "playPhaseTransition");

    // First snapshot establishes baseline (reset -> no SFX)
    engine.updateFromSnapshot(makeAudioTestSnapshot(10, "S1C_BOOST", makeLaunchAudioState(1)));
    expect(stageSepSpy).not.toHaveBeenCalled();
    expect(phaseSpy).not.toHaveBeenCalled();

    // Forward preset jump (LAUNCH_FULL T+10s -> SII_BURN T+330s) must NOT trigger stage-sep boom
    engine.updateFromSnapshot(makeAudioTestSnapshot(330, "S2_BOOST", makeLaunchAudioState(2)));
    expect(stageSepSpy).not.toHaveBeenCalled();
    expect(phaseSpy).not.toHaveBeenCalled();

    // Switching Launch -> Descent must NOT trigger spurious chime
    engine.updateFromSnapshot(makeAudioTestSnapshot(330.5, "P63_BRAKING", undefined));
    expect(stageSepSpy).not.toHaveBeenCalled();
    expect(phaseSpy).not.toHaveBeenCalled();

    // Switching Descent -> Launch must NOT trigger spurious boom/chime
    engine.updateFromSnapshot(makeAudioTestSnapshot(161.5, "S1C_BOOST", makeLaunchAudioState(1)));
    expect(stageSepSpy).not.toHaveBeenCalled();
    expect(phaseSpy).not.toHaveBeenCalled();

    // Switching between two non-launch stages (e.g. POWERED_DESCENT -> LUNAR_ASCENT_RENDEZVOUS)
    // must ALSO suppress spurious phase chimes via prevStageId tracking
    engine.updateFromSnapshot(makeAudioTestSnapshot(200.0, "P64_APPROACH", undefined));
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(200.5, "P68_LANDED", undefined, {
        ...POWERED_DESCENT_STAGE,
        id: "LUNAR_ASCENT_RENDEZVOUS",
      })
    );
    expect(stageSepSpy).not.toHaveBeenCalled();
    expect(phaseSpy).not.toHaveBeenCalled();

    // Return to Launch stage baseline before testing continuous live staging
    engine.updateFromSnapshot(makeAudioTestSnapshot(161.5, "S1C_BOOST", makeLaunchAudioState(1)));
    expect(stageSepSpy).not.toHaveBeenCalled();
    expect(phaseSpy).not.toHaveBeenCalled();

    // Continuous live staging (T+161.5s stage 1 -> T+162.0s stage 2) DOES trigger playStageSeparation(2)
    engine.updateFromSnapshot(makeAudioTestSnapshot(162.0, "S2_BOOST", makeLaunchAudioState(2)));
    expect(stageSepSpy).toHaveBeenCalledTimes(1);
    expect(stageSepSpy).toHaveBeenCalledWith(2);

    // Compile-time exhaustive check ensuring every GuidancePhase maps to a declared track
    const expectedPhaseMap: Record<GuidancePhase, SoundtrackTrackId> = {
      PRE_LAUNCH: "launch-ascent",
      S1C_BOOST: "launch-ascent",
      S2_BOOST: "launch-climb",
      S4B_BOOST: "launch-climb",
      EARTH_ORBIT: "launch-orbit",
      TLI_BURN: "launch-climb",
      TDE_DOCKING: "cislunar-coast",
      TRANSLUNAR_COAST: "cislunar-coast",
      MCC_BURN: "cislunar-coast",
      LOI_BURN: "cislunar-loi",
      LUNAR_ORBIT: "cislunar-loi",
      LM_UNDOCKING: "cislunar-coast",
      DOI_BURN: "cislunar-loi",
      PRE_PDI: "descent-braking",
      P63_BRAKING: "descent-braking",
      P64_APPROACH: "descent-approach",
      P65_AUTO_LAND: "descent-terminal",
      P66_TERMINAL: "descent-terminal",
      ABORT: "descent-terminal",
      P68_LANDED: "descent-tranquility",
      SURFACE_STAY: "descent-tranquility",
      ASCENT_BURN: "ascent-liftoff",
      ASCENT_ORBIT: "ascent-rendezvous",
      CSI_BURN: "ascent-liftoff",
      CDH_BURN: "ascent-liftoff",
      TPI_BURN: "ascent-liftoff",
      TPF_BRAKING: "ascent-rendezvous",
      LUNAR_DOCKING: "ascent-rendezvous",
      DOCKED_LUNAR_ORBIT: "ascent-rendezvous",
      LM_JETTISON: "cislunar-coast",
      TEI_BURN: "return-reentry",
      TRANSEARTH_COAST: "cislunar-coast",
      MCC_RETURN_BURN: "return-reentry",
      SM_JETTISON: "return-reentry",
      ENTRY_INTERFACE: "return-reentry",
      ENTRY_PLASMA: "return-reentry",
      DROGUE_DEPLOY: "return-canopy",
      MAIN_CHUTES: "return-canopy",
      SPLASHDOWN: "return-splashdown",
    };
    for (const [phase, expectedTrack] of Object.entries(expectedPhaseMap) as [
      GuidancePhase,
      SoundtrackTrackId,
    ][]) {
      expect(phaseToSoundtrackStage(phase)).toBe(expectedTrack);
      expect(SOUNDTRACK_TRACKS[expectedTrack].phases).toContain(phase);
    }

    // Defensive fallback: synthetic snapshots omitting `stage` never throw
    const missingStageSnap = {
      ...makeAudioTestSnapshot(163.0, "S2_BOOST", makeLaunchAudioState(2)),
      stage: undefined,
    } as unknown as ObservatorySnapshot;
    expect(() => engine.updateFromSnapshot(missingStageSnap)).not.toThrow();

    // Non-finite thrust / dynamic pressure never throws
    const badLaunch = makeLaunchAudioState(2);
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(162.5, "S2_BOOST", {
        ...badLaunch,
        engineThrustN: Number.NaN,
        aero: { ...badLaunch.aero, dynamicPressurePa: Number.POSITIVE_INFINITY },
      })
    );

    engine.dispose();
  });

  it("maps Cislunar & LOI phases to Translunar Drift / Far Side Capture, triggers docking-latch chime only on continuous rising edge, and guards non-finite cislunar thrust", () => {
    expect(SOUNDTRACK_TRACKS["cislunar-coast"]).toMatchObject({
      id: "cislunar-coast",
      title: "Translunar Drift",
      sourceDoc: "apollo11-mission.vf.txt",
      primaryStage: "CISLUNAR_LOI",
      bpm: 78,
    });
    expect(SOUNDTRACK_TRACKS["cislunar-loi"]).toMatchObject({
      id: "cislunar-loi",
      title: "Far Side Capture",
      sourceDoc: "apollo11-mission.vf.txt",
      primaryStage: "CISLUNAR_LOI",
      bpm: 106,
    });
    expect(phaseToSoundtrackStage("TLI_BURN")).toBe("launch-climb");
    expect(phaseToSoundtrackStage("TDE_DOCKING")).toBe("cislunar-coast");
    expect(phaseToSoundtrackStage("TRANSLUNAR_COAST")).toBe("cislunar-coast");
    expect(phaseToSoundtrackStage("MCC_BURN")).toBe("cislunar-coast");
    expect(phaseToSoundtrackStage("LOI_BURN")).toBe("cislunar-loi");
    expect(phaseToSoundtrackStage("LUNAR_ORBIT")).toBe("cislunar-loi");

    const engine = new PeriluneSoundEngine();
    const dockSpy = vi.spyOn(engine, "playDockingLatch");
    const phaseSpy = vi.spyOn(engine, "playPhaseTransition");

    // First snapshot already docked (e.g., TRANSLUNAR_COAST preset) -> must NOT chime
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        130_000,
        "TRANSLUNAR_COAST",
        undefined,
        CISLUNAR_LOI_STAGE,
        makeCislunarAudioState({ stackConfig: "CSM_LM_DOCKED", lmDocked: true })
      )
    );
    expect(dockSpy).not.toHaveBeenCalled();
    expect(engine.getState().activeStage).toBe("cislunar-coast");
    expect(engine.getState().activeTrackTitle).toBe("Translunar Drift");

    // Preset jump backward to TDE_DOCKING (undocked) -> reset, no chime
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        1_800,
        "TDE_DOCKING",
        undefined,
        CISLUNAR_LOI_STAGE,
        makeCislunarAudioState({ stackConfig: "CSM_FREE_TDE", lmDocked: false })
      )
    );
    expect(dockSpy).not.toHaveBeenCalled();
    expect(phaseSpy).not.toHaveBeenCalled();

    // Continuous playback transition lmDocked: false -> true DOES trigger playDockingLatch
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        1_801,
        "TDE_DOCKING",
        undefined,
        CISLUNAR_LOI_STAGE,
        makeCislunarAudioState({
          stackConfig: "CSM_LM_DOCKED",
          lmDocked: true,
          dockingRangeM: 0,
        })
      )
    );
    expect(dockSpy).toHaveBeenCalledTimes(1);

    // Staying docked does NOT re-trigger
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        1_802,
        "TDE_DOCKING",
        undefined,
        CISLUNAR_LOI_STAGE,
        makeCislunarAudioState({ stackConfig: "CSM_LM_DOCKED", lmDocked: true })
      )
    );
    expect(dockSpy).toHaveBeenCalledTimes(1);

    // Stage switch from Launch -> Cislunar docked preset suppresses docking latch chime
    engine.updateFromSnapshot(makeAudioTestSnapshot(10, "S1C_BOOST", makeLaunchAudioState(1)));
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        10.5,
        "LOI_BURN",
        undefined,
        CISLUNAR_LOI_STAGE,
        makeCislunarAudioState({
          stackConfig: "CSM_LM_DOCKED",
          lmDocked: true,
          activeEngine: "SPS",
          engineIgnited: true,
          engineThrustN: 91_188,
        })
      )
    );
    expect(dockSpy).toHaveBeenCalledTimes(1);
    expect(engine.getState().activeStage).toBe("cislunar-loi");
    expect(engine.getState().activeTrackTitle).toBe("Far Side Capture");

    // Non-finite cislunar thrust (J-2 TLI / SPS) never throws
    expect(() =>
      engine.updateFromSnapshot(
        makeAudioTestSnapshot(
          11.0,
          "TLI_BURN",
          undefined,
          CISLUNAR_LOI_STAGE,
          makeCislunarAudioState({
            stackConfig: "SIVB_STACK",
            activeEngine: "J2_TLI",
            engineIgnited: true,
            engineThrustN: Number.NaN,
          })
        )
      )
    ).not.toThrow();

    // High-warp continuous 4096× playback (Δt = 270 s) + 4096× -> 1× deceleration into LOI_BURN
    // must NOT falsely trip timeJumped reset and MUST fire playPhaseTransition("LOI_BURN")
    phaseSpy.mockClear();
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        260_000,
        "TRANSLUNAR_COAST",
        undefined,
        CISLUNAR_LOI_STAGE,
        makeCislunarAudioState({ stackConfig: "CSM_LM_DOCKED", lmDocked: true }),
        4096
      )
    );
    expect(phaseSpy).not.toHaveBeenCalled();

    // Continuous 4096× frame with 270 s step stays continuous (no reset)
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        260_270,
        "TRANSLUNAR_COAST",
        undefined,
        CISLUNAR_LOI_STAGE,
        makeCislunarAudioState({ stackConfig: "CSM_LM_DOCKED", lmDocked: true }),
        4096
      )
    );
    expect(phaseSpy).not.toHaveBeenCalled();

    // AUTO/manual warp steps down 4096× -> 1× entering LOI_BURN with Δt = 180 s
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        260_450,
        "LOI_BURN",
        undefined,
        CISLUNAR_LOI_STAGE,
        makeCislunarAudioState({
          stackConfig: "CSM_LM_DOCKED",
          lmDocked: true,
          activeEngine: "SPS",
          engineIgnited: true,
          engineThrustN: 91_188,
        }),
        1
      )
    );
    expect(phaseSpy).toHaveBeenCalledTimes(1);
    expect(phaseSpy).toHaveBeenCalledWith("LOI_BURN");

    engine.playDockingLatch();
    engine.dispose();
  });

  it("maintains seamless audio continuity across continuous LAUNCH_TLI -> CISLUNAR_LOI -> LM_UNDOCKING -> DOI_BURN -> POWERED_DESCENT handoffs and cues undock/gear lock", () => {
    const engine = new PeriluneSoundEngine();
    const phaseSpy = vi.spyOn(engine, "playPhaseTransition");
    const undockSpy = vi.spyOn(engine, "playUndockingRelease");
    const gearSpy = vi.spyOn(engine, "playGearDeployLock");

    const mkMission = (
      overrides: Partial<MissionContinuityTelemetry> = {},
      propOverrides: Partial<MissionContinuityTelemetry["propellants"]> = {}
    ): MissionContinuityTelemetry => ({
      continuousMission: true,
      activeLeg: "LAUNCH",
      missionElapsedSec: 700,
      propellants: {
        s1cPropKg: 0,
        s2PropKg: 0,
        s4bPropKg: 70_000,
        spsPropKg: 18_100,
        smRcsPropKg: 600,
        lmDpsFuelKg: 3_154,
        lmDpsOxKg: 5_046,
        lmApsPropKg: 2_319,
        lmRcsPropKg: 287,
        lmGearDeployFrac: 0,
        lmUndocked: false,
        ...propOverrides,
      },
      handoffCount: 0,
      tliWindowSec: 9_856,
      mcc2DeltaVMps: null,
      doiWindowSec: null,
      ...overrides,
    });

    // 1. Earth Parking Orbit in LAUNCH_TLI (baseline)
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        700,
        "EARTH_ORBIT",
        makeLaunchAudioState(4),
        LAUNCH_TLI_STAGE,
        undefined,
        16,
        mkMission({ activeLeg: "LAUNCH", missionElapsedSec: 700, handoffCount: 0 })
      )
    );
    expect(engine.getState().activeStage).toBe("launch-orbit");
    expect(phaseSpy).not.toHaveBeenCalled();

    // 2. Continuous exact frame handoff LAUNCH_TLI -> CISLUNAR_LOI (TLI_BURN): NOT a reset!
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        0,
        "TLI_BURN",
        undefined,
        CISLUNAR_LOI_STAGE,
        makeCislunarAudioState({
          stackConfig: "SIVB_STACK",
          activeEngine: "J2_TLI",
          engineIgnited: true,
        }),
        1,
        mkMission({ activeLeg: "CISLUNAR", missionElapsedSec: 701, handoffCount: 1 })
      )
    );
    expect(engine.getState().activeStage).toBe("launch-climb");
    expect(phaseSpy).toHaveBeenCalledWith("TLI_BURN");
    expect(undockSpy).not.toHaveBeenCalled();
    expect(gearSpy).not.toHaveBeenCalled();

    // 3. High-warp coast 4096× ramping cleanly down to 1× into LM_UNDOCKING
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        260_000,
        "TRANSLUNAR_COAST",
        undefined,
        CISLUNAR_LOI_STAGE,
        makeCislunarAudioState({ stackConfig: "CSM_LM_DOCKED", lmDocked: true }),
        4096,
        mkMission({ activeLeg: "CISLUNAR", missionElapsedSec: 260_701, handoffCount: 1 })
      )
    );
    // Advance 1500 s at 4096× (within continuous 2048 s window), then ramp down to 1× into LM_UNDOCKING
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        261_500,
        "LUNAR_ORBIT",
        undefined,
        CISLUNAR_LOI_STAGE,
        makeCislunarAudioState({
          stackConfig: "CSM_LM_DOCKED",
          lmDocked: true,
          dominantBody: "MOON",
        }),
        4096,
        mkMission({ activeLeg: "CISLUNAR", missionElapsedSec: 262_201, handoffCount: 1 })
      )
    );
    expect(engine.getState().activeStage).toBe("cislunar-loi");

    // 4. LM_UNDOCKING: lmUndocked flips false -> true, gear deploys 0.4 -> 1.0
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        261_510,
        "LM_UNDOCKING",
        undefined,
        CISLUNAR_LOI_STAGE,
        makeCislunarAudioState({
          stackConfig: "CSM_LM_DOCKED",
          lmDocked: false,
          dominantBody: "MOON",
        }),
        1,
        mkMission(
          { activeLeg: "CISLUNAR", missionElapsedSec: 262_211, handoffCount: 1 },
          { lmUndocked: true, lmGearDeployFrac: 0.4 }
        )
      )
    );
    expect(engine.getState().activeStage).toBe("cislunar-coast");
    expect(undockSpy).toHaveBeenCalledTimes(1);
    expect(gearSpy).not.toHaveBeenCalled();

    // Gear locks at 1.0 -> playGearDeployLock fires once
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        261_515,
        "LM_UNDOCKING",
        undefined,
        CISLUNAR_LOI_STAGE,
        makeCislunarAudioState({
          stackConfig: "CSM_LM_DOCKED",
          lmDocked: false,
          dominantBody: "MOON",
        }),
        1,
        mkMission(
          { activeLeg: "CISLUNAR", missionElapsedSec: 262_216, handoffCount: 1 },
          { lmUndocked: true, lmGearDeployFrac: 1.0 }
        )
      )
    );
    expect(gearSpy).toHaveBeenCalledTimes(1);

    // 5. DOI_BURN -> continuous exact handoff CISLUNAR_LOI -> POWERED_DESCENT (P63_BRAKING)
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        261_520,
        "DOI_BURN",
        undefined,
        CISLUNAR_LOI_STAGE,
        makeCislunarAudioState({
          stackConfig: "CSM_LM_DOCKED",
          lmDocked: false,
          dominantBody: "MOON",
        }),
        1,
        mkMission(
          { activeLeg: "CISLUNAR", missionElapsedSec: 262_221, handoffCount: 1 },
          { lmUndocked: true, lmGearDeployFrac: 1.0 }
        )
      )
    );
    expect(engine.getState().activeStage).toBe("cislunar-loi");

    phaseSpy.mockClear();
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        0,
        "P63_BRAKING",
        undefined,
        POWERED_DESCENT_STAGE,
        undefined,
        1,
        mkMission(
          { activeLeg: "DESCENT", missionElapsedSec: 262_222, handoffCount: 2 },
          { lmUndocked: true, lmGearDeployFrac: 1.0 }
        )
      )
    );
    expect(engine.getState().activeStage).toBe("descent-braking");
    expect(phaseSpy).toHaveBeenCalledWith("P63_BRAKING");
    expect(undockSpy).toHaveBeenCalledTimes(1);
    expect(gearSpy).toHaveBeenCalledTimes(1);

    // 6. Manual jump back to LAUNCH_TLI (handoffCount resets to 0) IS a reset -> no spurious cues
    phaseSpy.mockClear();
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        0,
        "PRE_LAUNCH",
        makeLaunchAudioState(1),
        LAUNCH_TLI_STAGE,
        undefined,
        1,
        mkMission({ activeLeg: "LAUNCH", missionElapsedSec: 0, handoffCount: 0 })
      )
    );
    expect(engine.getState().activeStage).toBe("launch-ascent");
    expect(phaseSpy).not.toHaveBeenCalled();

    // 7. Checkpoint-started continuous flight (`continuousMission: false`, e.g. LUNAR_ORBIT_DOI)
    // crossing DOI_BURN (handoffCount: 0) -> P63_BRAKING (handoffCount: 1) preserves continuity!
    phaseSpy.mockClear();
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        100,
        "DOI_BURN",
        undefined,
        CISLUNAR_LOI_STAGE,
        makeCislunarAudioState({ dominantBody: "MOON", lmDocked: false }),
        1,
        mkMission(
          {
            continuousMission: false,
            activeLeg: "CISLUNAR",
            missionElapsedSec: 364_200,
            handoffCount: 0,
          },
          { lmUndocked: true, lmGearDeployFrac: 1.0 }
        )
      )
    );
    expect(phaseSpy).not.toHaveBeenCalled();

    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        0,
        "P63_BRAKING",
        undefined,
        POWERED_DESCENT_STAGE,
        undefined,
        1,
        mkMission(
          {
            continuousMission: false,
            activeLeg: "DESCENT",
            missionElapsedSec: 364_201,
            handoffCount: 1,
          },
          { lmUndocked: true, lmGearDeployFrac: 1.0 }
        )
      )
    );
    expect(engine.getState().activeStage).toBe("descent-braking");
    expect(phaseSpy).toHaveBeenCalledTimes(1);
    expect(phaseSpy).toHaveBeenCalledWith("P63_BRAKING");

    // Decreasing handoffCount (1 -> 0) is treated as a reset -> suppresses spurious chime
    phaseSpy.mockClear();
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        0,
        "DOI_BURN",
        undefined,
        CISLUNAR_LOI_STAGE,
        makeCislunarAudioState({ dominantBody: "MOON", lmDocked: false }),
        1,
        mkMission(
          {
            continuousMission: false,
            activeLeg: "CISLUNAR",
            missionElapsedSec: 364_202,
            handoffCount: 0,
          },
          { lmUndocked: true, lmGearDeployFrac: 1.0 }
        )
      )
    );
    expect(phaseSpy).not.toHaveBeenCalled();

    engine.playUndockingRelease();
    engine.playGearDeployLock();
    engine.dispose();
  });

  it("handles Stage 4 continuous P68_LANDED -> SURFACE_STAY -> ASCENT_BURN -> TPI_BURN -> DOCKED_LUNAR_ORBIT audio cues without reset glitches", () => {
    const engine = new PeriluneSoundEngine();
    const stagingSpy = vi.spyOn(engine, "playAscentStaging");
    const rrLockSpy = vi.spyOn(engine, "playRendezvousRadarLock");
    const dockSpy = vi.spyOn(engine, "playDockingLatch");
    const phaseSpy = vi.spyOn(engine, "playPhaseTransition");

    const mkMission = (
      overrides: Partial<MissionContinuityTelemetry>,
      propOverrides: Partial<MissionContinuityTelemetry["propellants"]> = {}
    ): MissionContinuityTelemetry => ({
      continuousMission: true,
      activeLeg: "DESCENT",
      missionElapsedSec: 370_000,
      propellants: {
        s1cPropKg: 0,
        s2PropKg: 0,
        s4bPropKg: 0,
        spsPropKg: 7_500,
        smRcsPropKg: 540,
        lmDpsFuelKg: 140,
        lmDpsOxKg: 224,
        lmApsPropKg: LM_ASCENT_SPEC.apsPropellantLoadedKg,
        lmRcsPropKg: 260,
        lmGearDeployFrac: 1,
        lmUndocked: true,
        lmStaged: false,
        ...propOverrides,
      },
      handoffCount: 2,
      tliWindowSec: null,
      mcc2DeltaVMps: null,
      doiWindowSec: null,
      ascentWindowSec: 447_720,
      ...overrides,
    });

    // 1. Baseline: landed on Tranquility Base (P68_LANDED)
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        760,
        "P68_LANDED",
        undefined,
        POWERED_DESCENT_STAGE,
        undefined,
        1,
        mkMission({ activeLeg: "DESCENT", missionElapsedSec: 370_000, handoffCount: 2 })
      )
    );
    expect(engine.getState().activeStage).toBe("descent-tranquility");
    expect(stagingSpy).not.toHaveBeenCalled();
    expect(rrLockSpy).not.toHaveBeenCalled();
    expect(dockSpy).not.toHaveBeenCalled();

    // 2. Seamless continuous handoff POWERED_DESCENT -> LUNAR_ASCENT_RENDEZVOUS (SURFACE_STAY)
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        0,
        "SURFACE_STAY",
        undefined,
        LUNAR_ASCENT_RENDEZVOUS_STAGE,
        undefined,
        1,
        mkMission({ activeLeg: "ASCENT", missionElapsedSec: 370_001, handoffCount: 3 }),
        makeAscentAudioState({ staged: false, apsIgnited: false, radarLocked: false })
      )
    );
    expect(engine.getState().activeStage).toBe("descent-tranquility");
    expect(phaseSpy).toHaveBeenCalledWith("SURFACE_STAY");
    expect(stagingSpy).not.toHaveBeenCalled();

    // 3. Pyrotechnic staging & RS-18 APS ignition -> ASCENT_BURN
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        1,
        "ASCENT_BURN",
        undefined,
        LUNAR_ASCENT_RENDEZVOUS_STAGE,
        undefined,
        1,
        mkMission(
          { activeLeg: "ASCENT", missionElapsedSec: 370_002, handoffCount: 3 },
          { lmStaged: true }
        ),
        makeAscentAudioState({
          staged: true,
          apsIgnited: true,
          apsThrustN: LM_ASCENT_SPEC.apsThrustVacN,
          activeManeuver: "P12_ASCENT",
        })
      )
    );
    expect(engine.getState().activeStage).toBe("ascent-liftoff");
    expect(stagingSpy).toHaveBeenCalledTimes(1);

    // 4. Orbit insertion & coelliptic sequence -> ASCENT_ORBIT / CSI_BURN / CDH_BURN
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        435,
        "ASCENT_ORBIT",
        undefined,
        LUNAR_ASCENT_RENDEZVOUS_STAGE,
        undefined,
        256,
        mkMission(
          { activeLeg: "ASCENT", missionElapsedSec: 370_436, handoffCount: 3 },
          { lmStaged: true }
        ),
        makeAscentAudioState({ staged: true, apsIgnited: false, apsThrustN: 0 })
      )
    );
    expect(engine.getState().activeStage).toBe("ascent-rendezvous");
    expect(stagingSpy).toHaveBeenCalledTimes(1);

    // 5. TPI_BURN with Rendezvous Radar lock acquiring (false -> true)
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        520,
        "TPI_BURN",
        undefined,
        LUNAR_ASCENT_RENDEZVOUS_STAGE,
        undefined,
        256,
        mkMission(
          { activeLeg: "ASCENT", missionElapsedSec: 370_521, handoffCount: 3 },
          { lmStaged: true }
        ),
        makeAscentAudioState({
          staged: true,
          apsIgnited: false,
          radarLocked: true,
          csmElevationDeg: 26.6,
          activeManeuver: "TPI",
        })
      )
    );
    expect(engine.getState().activeStage).toBe("ascent-liftoff");
    expect(rrLockSpy).toHaveBeenCalledTimes(1);

    // 6. Hard dock capture with CSM-107 Columbia -> DOCKED_LUNAR_ORBIT
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        560,
        "DOCKED_LUNAR_ORBIT",
        undefined,
        LUNAR_ASCENT_RENDEZVOUS_STAGE,
        undefined,
        1,
        mkMission(
          { activeLeg: "ASCENT", missionElapsedSec: 370_561, handoffCount: 3 },
          { lmStaged: true }
        ),
        makeAscentAudioState({
          staged: true,
          apsIgnited: false,
          radarLocked: true,
          docked: true,
          csmRangeM: 0,
        })
      )
    );
    expect(engine.getState().activeStage).toBe("ascent-rendezvous");
    expect(dockSpy).toHaveBeenCalledTimes(1);

    // 7. Reset / preset jump to LUNAR_DOCKING (simTime jumps backwards) must NOT trigger spurious SFX
    stagingSpy.mockClear();
    rrLockSpy.mockClear();
    dockSpy.mockClear();
    phaseSpy.mockClear();
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        0,
        "LUNAR_DOCKING",
        undefined,
        LUNAR_ASCENT_RENDEZVOUS_STAGE,
        undefined,
        1,
        mkMission(
          {
            continuousMission: false,
            activeLeg: "ASCENT",
            missionElapsedSec: 460_140,
            handoffCount: 0,
          },
          { lmStaged: true }
        ),
        makeAscentAudioState({
          staged: true,
          apsIgnited: false,
          radarLocked: true,
          docked: false,
          csmRangeM: 120,
        })
      )
    );
    expect(stagingSpy).not.toHaveBeenCalled();
    expect(rrLockSpy).not.toHaveBeenCalled();
    expect(dockSpy).not.toHaveBeenCalled();
    expect(phaseSpy).not.toHaveBeenCalled();

    // Non-finite APS thrust guard never throws
    expect(() =>
      engine.updateFromSnapshot(
        makeAudioTestSnapshot(
          1,
          "ASCENT_BURN",
          undefined,
          LUNAR_ASCENT_RENDEZVOUS_STAGE,
          undefined,
          1,
          undefined,
          makeAscentAudioState({
            staged: true,
            apsIgnited: true,
            apsThrustN: Number.NaN,
          })
        )
      )
    ).not.toThrow();

    engine.playAscentStaging();
    engine.playRendezvousRadarLock();
    engine.dispose();
  });

  it("maintains audio continuity across same-frame P68_LANDED -> SURFACE_STAY when handoffCount remains 2 -> 2", () => {
    const engine = new PeriluneSoundEngine();
    const stagingSpy = vi.spyOn(engine, "playAscentStaging");
    const phaseSpy = vi.spyOn(engine, "playPhaseTransition");

    const mkMission = (
      overrides: Partial<MissionContinuityTelemetry>,
      propOverrides: Partial<MissionContinuityTelemetry["propellants"]> = {}
    ): MissionContinuityTelemetry => ({
      continuousMission: true,
      activeLeg: "DESCENT",
      missionElapsedSec: 370_000,
      propellants: {
        s1cPropKg: 0,
        s2PropKg: 0,
        s4bPropKg: 0,
        spsPropKg: 7_500,
        smRcsPropKg: 540,
        lmDpsFuelKg: 140,
        lmDpsOxKg: 224,
        lmApsPropKg: LM_ASCENT_SPEC.apsPropellantLoadedKg,
        lmRcsPropKg: 260,
        lmGearDeployFrac: 1,
        lmUndocked: true,
        lmStaged: false,
        ...propOverrides,
      },
      handoffCount: 2,
      tliWindowSec: null,
      mcc2DeltaVMps: null,
      doiWindowSec: null,
      ascentWindowSec: 447_720,
      ...overrides,
    });

    // 1. Landed on Tranquility Base (handoffCount: 2)
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        760,
        "P68_LANDED",
        undefined,
        POWERED_DESCENT_STAGE,
        undefined,
        1,
        mkMission({ activeLeg: "DESCENT", missionElapsedSec: 370_000, handoffCount: 2 })
      )
    );
    expect(phaseSpy).not.toHaveBeenCalled();

    // 2. Same-frame handoff P68_LANDED -> SURFACE_STAY with handoffCount staying 2 -> 2
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        0,
        "SURFACE_STAY",
        undefined,
        LUNAR_ASCENT_RENDEZVOUS_STAGE,
        undefined,
        1,
        mkMission({ activeLeg: "ASCENT", missionElapsedSec: 370_001, handoffCount: 2 }),
        makeAscentAudioState({ staged: false, apsIgnited: false, radarLocked: false })
      )
    );
    expect(engine.getState().activeStage).toBe("descent-tranquility");
    expect(phaseSpy).toHaveBeenCalledTimes(1);
    expect(phaseSpy).toHaveBeenCalledWith("SURFACE_STAY");
    expect(stagingSpy).not.toHaveBeenCalled();

    // 3. Subsequent staging + APS ignition fires playAscentStaging cleanly
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        1,
        "ASCENT_BURN",
        undefined,
        LUNAR_ASCENT_RENDEZVOUS_STAGE,
        undefined,
        1,
        mkMission(
          { activeLeg: "ASCENT", missionElapsedSec: 370_002, handoffCount: 2 },
          { lmStaged: true }
        ),
        makeAscentAudioState({
          staged: true,
          apsIgnited: true,
          apsThrustN: LM_ASCENT_SPEC.apsThrustVacN,
        })
      )
    );
    expect(engine.getState().activeStage).toBe("ascent-liftoff");
    expect(stagingSpy).toHaveBeenCalledTimes(1);

    engine.dispose();
  });

  it("maps all 10 Stage 5 Return/Reentry phases and fires SM jettison, comm blackout, drogue, main chutes, and splashdown SFX across continuous handoffs while suppressing reset glitches", () => {
    expect(phaseToSoundtrackStage("LM_JETTISON")).toBe("cislunar-coast");
    expect(phaseToSoundtrackStage("TEI_BURN")).toBe("return-reentry");
    expect(phaseToSoundtrackStage("TRANSEARTH_COAST")).toBe("cislunar-coast");
    expect(phaseToSoundtrackStage("MCC_RETURN_BURN")).toBe("return-reentry");
    expect(phaseToSoundtrackStage("SM_JETTISON")).toBe("return-reentry");
    expect(phaseToSoundtrackStage("ENTRY_INTERFACE")).toBe("return-reentry");
    expect(phaseToSoundtrackStage("ENTRY_PLASMA")).toBe("return-reentry");
    expect(phaseToSoundtrackStage("DROGUE_DEPLOY")).toBe("return-canopy");
    expect(phaseToSoundtrackStage("MAIN_CHUTES")).toBe("return-canopy");
    expect(phaseToSoundtrackStage("SPLASHDOWN")).toBe("return-splashdown");

    const engine = new PeriluneSoundEngine();
    const smJettSpy = vi.spyOn(engine, "playSmJettison");
    const blackoutStartSpy = vi.spyOn(engine, "playCommBlackoutStart");
    const blackoutEndSpy = vi.spyOn(engine, "playCommBlackoutEnd");
    const drogueSpy = vi.spyOn(engine, "playDrogueDeploy");
    const mainSpy = vi.spyOn(engine, "playMainChutesDeploy");
    const splashSpy = vi.spyOn(engine, "playSplashdown");
    const phaseSpy = vi.spyOn(engine, "playPhaseTransition");

    const recoveryStage: MissionStageDescriptor = {
      ...TEI_REENTRY_SPLASHDOWN_STAGE,
      frame: EARTH_RECOVERY_FRAME_DESCRIPTOR,
      maxTimeScale: 16,
    };

    const mkMission = (
      overrides: Partial<MissionContinuityTelemetry>,
      propOverrides: Partial<MissionContinuityTelemetry["propellants"]> = {}
    ): MissionContinuityTelemetry => ({
      continuousMission: true,
      activeLeg: "ASCENT",
      missionElapsedSec: 487_200,
      propellants: {
        s1cPropKg: 0,
        s2PropKg: 0,
        s4bPropKg: 0,
        spsPropKg: 6_200,
        smRcsPropKg: 420,
        lmDpsFuelKg: 0,
        lmDpsOxKg: 0,
        lmApsPropKg: 140,
        lmRcsPropKg: 160,
        lmGearDeployFrac: 1,
        lmUndocked: true,
        lmStaged: true,
        smJettisoned: false,
        ...propOverrides,
      },
      handoffCount: 3,
      tliWindowSec: null,
      mcc2DeltaVMps: null,
      doiWindowSec: null,
      teiWindowSec: 487_422,
      mccReturnDeltaVMps: 1.4,
      smJettisoned: false,
      ...overrides,
    });

    // 1. Baseline: hard-docked in lunar orbit at end of Stage 4
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        13_500,
        "DOCKED_LUNAR_ORBIT",
        undefined,
        LUNAR_ASCENT_RENDEZVOUS_STAGE,
        undefined,
        1,
        mkMission({ activeLeg: "ASCENT", missionElapsedSec: 487_200, handoffCount: 3 }),
        makeAscentAudioState({ staged: true, docked: true, radarLocked: true })
      )
    );
    expect(phaseSpy).not.toHaveBeenCalled();

    // 2. Continuous handoff DOCKED_LUNAR_ORBIT -> LM_JETTISON (incrementing handoffCount 3 -> 4)
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        0,
        "LM_JETTISON",
        undefined,
        TEI_REENTRY_SPLASHDOWN_STAGE,
        undefined,
        1,
        mkMission({ activeLeg: "RETURN", missionElapsedSec: 487_201, handoffCount: 4 }),
        undefined,
        makeReentryAudioState({ lmJettisoned: true, spsIgnited: false })
      )
    );
    expect(engine.getState().activeStage).toBe("cislunar-coast");
    expect(phaseSpy).toHaveBeenCalledWith("LM_JETTISON");
    expect(smJettSpy).not.toHaveBeenCalled();

    // 3. Far-side TEI_BURN (SPS ignited)
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        2,
        "TEI_BURN",
        undefined,
        TEI_REENTRY_SPLASHDOWN_STAGE,
        undefined,
        1,
        mkMission({ activeLeg: "RETURN", missionElapsedSec: 487_203, handoffCount: 4 }),
        undefined,
        makeReentryAudioState({
          lmJettisoned: true,
          spsIgnited: true,
          spsThrustN: CSM_SPEC.spsThrustVacN,
        })
      )
    );
    expect(engine.getState().activeStage).toBe("return-reentry");

    // 4. SM_JETTISON triggers playSmJettison once
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        200,
        "SM_JETTISON",
        undefined,
        TEI_REENTRY_SPLASHDOWN_STAGE,
        undefined,
        4096,
        mkMission(
          { activeLeg: "RETURN", missionElapsedSec: 487_401, handoffCount: 4, smJettisoned: true },
          { smJettisoned: true }
        ),
        undefined,
        makeReentryAudioState({ smJettisoned: true, spsIgnited: false, spsPropellantKg: 0 })
      )
    );
    expect(smJettSpy).toHaveBeenCalledTimes(1);

    // 5. Continuous handoff SM_JETTISON -> ENTRY_INTERFACE (same handoffCount fallback + recovery frame)
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        0,
        "ENTRY_INTERFACE",
        undefined,
        recoveryStage,
        undefined,
        16,
        mkMission(
          { activeLeg: "RETURN", missionElapsedSec: 487_402, handoffCount: 4, smJettisoned: true },
          { smJettisoned: true }
        ),
        undefined,
        makeReentryAudioState({
          smJettisoned: true,
          earthAltitudeM: 121_920,
          machNumber: 36,
          plasmaIntensity: 0.1,
        })
      )
    );
    expect(engine.getState().activeStage).toBe("return-reentry");
    expect(phaseSpy).toHaveBeenCalledWith("ENTRY_INTERFACE");

    // 6. ENTRY_PLASMA enters S-band comm blackout (false -> true)
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        2,
        "ENTRY_PLASMA",
        undefined,
        recoveryStage,
        undefined,
        1,
        mkMission(
          { activeLeg: "RETURN", missionElapsedSec: 487_404, handoffCount: 4, smJettisoned: true },
          { smJettisoned: true }
        ),
        undefined,
        makeReentryAudioState({
          smJettisoned: true,
          machNumber: 28,
          gLoad: 6.4,
          peakGLoad: 6.4,
          dynamicPressurePa: 24_000,
          heatFluxWcm2: 340,
          heatShieldTempK: 2_680,
          plasmaIntensity: 0.95,
          commBlackout: true,
        })
      )
    );
    expect(engine.getState().activeStage).toBe("return-reentry");
    expect(blackoutStartSpy).toHaveBeenCalledTimes(1);
    expect(blackoutEndSpy).not.toHaveBeenCalled();

    // 7. Exit plasma blackout -> DROGUE_DEPLOY (commBlackout true -> false, drogue false -> true)
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        4,
        "DROGUE_DEPLOY",
        undefined,
        recoveryStage,
        undefined,
        1,
        mkMission(
          { activeLeg: "RETURN", missionElapsedSec: 487_406, handoffCount: 4, smJettisoned: true },
          { smJettisoned: true }
        ),
        undefined,
        makeReentryAudioState({
          smJettisoned: true,
          machNumber: 0.45,
          gLoad: 1.8,
          plasmaIntensity: 0,
          commBlackout: false,
          drogueDeployed: true,
          drogueDeployFrac: 0.5,
        })
      )
    );
    expect(engine.getState().activeStage).toBe("return-canopy");
    expect(blackoutEndSpy).toHaveBeenCalledTimes(1);
    expect(drogueSpy).toHaveBeenCalledTimes(1);

    // 8. MAIN_CHUTES (mainChutesDeployed false -> true)
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        6,
        "MAIN_CHUTES",
        undefined,
        recoveryStage,
        undefined,
        1,
        mkMission(
          { activeLeg: "RETURN", missionElapsedSec: 487_408, handoffCount: 4, smJettisoned: true },
          { smJettisoned: true }
        ),
        undefined,
        makeReentryAudioState({
          smJettisoned: true,
          drogueDeployed: true,
          drogueDeployFrac: 1,
          mainChutesDeployed: true,
          mainChutesDeployFrac: 0.4,
        })
      )
    );
    expect(mainSpy).toHaveBeenCalledTimes(1);

    // 9. SPLASHDOWN (splashedDown false -> true)
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        8,
        "SPLASHDOWN",
        undefined,
        recoveryStage,
        undefined,
        1,
        mkMission(
          { activeLeg: "RETURN", missionElapsedSec: 487_410, handoffCount: 4, smJettisoned: true },
          { smJettisoned: true }
        ),
        undefined,
        makeReentryAudioState({
          smJettisoned: true,
          drogueDeployed: true,
          drogueDeployFrac: 1,
          mainChutesDeployed: true,
          mainChutesDeployFrac: 1,
          splashedDown: true,
          splashdownSpeedMps: 8.9,
          rangeToHornetM: 18_200,
        })
      )
    );
    expect(engine.getState().activeStage).toBe("return-splashdown");
    expect(splashSpy).toHaveBeenCalledTimes(1);

    // 10. Preset jump / reset to ENTRY_INTERFACE must NOT trigger spurious SFX
    smJettSpy.mockClear();
    blackoutStartSpy.mockClear();
    blackoutEndSpy.mockClear();
    drogueSpy.mockClear();
    mainSpy.mockClear();
    splashSpy.mockClear();
    phaseSpy.mockClear();
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        0,
        "ENTRY_PLASMA",
        undefined,
        recoveryStage,
        undefined,
        1,
        mkMission(
          {
            continuousMission: false,
            activeLeg: "RETURN",
            missionElapsedSec: 702_185,
            handoffCount: 0,
          },
          { smJettisoned: true }
        ),
        undefined,
        makeReentryAudioState({
          smJettisoned: true,
          commBlackout: true,
          drogueDeployed: true,
          mainChutesDeployed: true,
          splashedDown: true,
        })
      )
    );
    expect(smJettSpy).not.toHaveBeenCalled();
    expect(blackoutStartSpy).not.toHaveBeenCalled();
    expect(blackoutEndSpy).not.toHaveBeenCalled();
    expect(drogueSpy).not.toHaveBeenCalled();
    expect(mainSpy).not.toHaveBeenCalled();
    expect(splashSpy).not.toHaveBeenCalled();
    expect(phaseSpy).not.toHaveBeenCalled();

    // Non-finite telemetry guard never throws
    expect(() =>
      engine.updateFromSnapshot(
        makeAudioTestSnapshot(
          1,
          "ENTRY_PLASMA",
          undefined,
          recoveryStage,
          undefined,
          1,
          undefined,
          undefined,
          makeReentryAudioState({
            spsIgnited: true,
            spsThrustN: Number.NaN,
            plasmaIntensity: Number.NaN,
            dynamicPressurePa: Number.POSITIVE_INFINITY,
          })
        )
      )
    ).not.toThrow();

    // Direct headless invocations are safe no-ops without AudioContext
    engine.playSmJettison();
    engine.playCommBlackoutStart();
    engine.playCommBlackoutEnd();
    engine.playDrogueDeploy();
    engine.playMainChutesDeploy();
    engine.playSplashdown();
    engine.dispose();
  });

  it("maintains audio continuity across same-count DOCKED_LUNAR_ORBIT -> LM_JETTISON handoff fallback", () => {
    const engine = new PeriluneSoundEngine();
    const phaseSpy = vi.spyOn(engine, "playPhaseTransition");
    const smJettSpy = vi.spyOn(engine, "playSmJettison");

    const mkMission = (
      activeLeg: MissionContinuityTelemetry["activeLeg"],
      missionElapsedSec: number
    ): MissionContinuityTelemetry => ({
      continuousMission: true,
      activeLeg,
      missionElapsedSec,
      propellants: {
        s1cPropKg: 0,
        s2PropKg: 0,
        s4bPropKg: 0,
        spsPropKg: 6_200,
        smRcsPropKg: 420,
        lmDpsFuelKg: 0,
        lmDpsOxKg: 0,
        lmApsPropKg: 140,
        lmRcsPropKg: 160,
        lmGearDeployFrac: 1,
        lmUndocked: true,
        lmStaged: true,
        smJettisoned: false,
      },
      handoffCount: 3,
      tliWindowSec: null,
      mcc2DeltaVMps: null,
      doiWindowSec: null,
    });

    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        100,
        "DOCKED_LUNAR_ORBIT",
        undefined,
        LUNAR_ASCENT_RENDEZVOUS_STAGE,
        undefined,
        1,
        mkMission("ASCENT", 487_200),
        makeAscentAudioState({ staged: true, docked: true })
      )
    );
    expect(phaseSpy).not.toHaveBeenCalled();

    // Same handoffCount (3 -> 3), monotonic mission clock -> NOT treated as reset
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        0,
        "LM_JETTISON",
        undefined,
        TEI_REENTRY_SPLASHDOWN_STAGE,
        undefined,
        1,
        mkMission("RETURN", 487_201),
        undefined,
        makeReentryAudioState({ lmJettisoned: true, smJettisoned: false })
      )
    );
    expect(phaseSpy).toHaveBeenCalledWith("LM_JETTISON");
    expect(smJettSpy).not.toHaveBeenCalled();
    engine.dispose();
  });

  it("rejects manual 900 s SM_JETTISON -> ENTRY_INTERFACE preset jump at 4096× warp so spurious SFX never fire", () => {
    const engine = new PeriluneSoundEngine();
    const phaseSpy = vi.spyOn(engine, "playPhaseTransition");
    const smJettSpy = vi.spyOn(engine, "playSmJettison");
    const blackoutStartSpy = vi.spyOn(engine, "playCommBlackoutStart");

    const recoveryStage: MissionStageDescriptor = {
      ...TEI_REENTRY_SPLASHDOWN_STAGE,
      frame: EARTH_RECOVERY_FRAME_DESCRIPTOR,
      maxTimeScale: 16,
    };

    const mkMission = (
      missionElapsedSec: number,
      smJettisoned: boolean
    ): MissionContinuityTelemetry => ({
      continuousMission: false,
      activeLeg: "RETURN",
      missionElapsedSec,
      propellants: {
        s1cPropKg: 0,
        s2PropKg: 0,
        s4bPropKg: 0,
        spsPropKg: smJettisoned ? 0 : 1_800,
        smRcsPropKg: smJettisoned ? 0 : 210,
        lmDpsFuelKg: 0,
        lmDpsOxKg: 0,
        lmApsPropKg: 0,
        lmRcsPropKg: 0,
        lmGearDeployFrac: 1,
        lmUndocked: true,
        lmStaged: true,
        smJettisoned,
      },
      handoffCount: 0,
      tliWindowSec: null,
      mcc2DeltaVMps: null,
      doiWindowSec: null,
      smJettisoned,
    });

    // Baseline in SM_JETTISON at 4096× warp (GET 194:48 = 701,280 s)
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        0,
        "SM_JETTISON",
        undefined,
        TEI_REENTRY_SPLASHDOWN_STAGE,
        undefined,
        4096,
        mkMission(701_280, false),
        undefined,
        makeReentryAudioState({ smJettisoned: false, commBlackout: false })
      )
    );
    expect(phaseSpy).not.toHaveBeenCalled();

    // User clicks ENTRY_INTERFACE preset (+905 s jump to GET 195:03:05 = 702,185 s, same handoffCount 0)
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        0,
        "ENTRY_INTERFACE",
        undefined,
        recoveryStage,
        undefined,
        16,
        mkMission(702_185, true),
        undefined,
        makeReentryAudioState({ smJettisoned: true, commBlackout: true })
      )
    );
    expect(phaseSpy).not.toHaveBeenCalled();
    expect(smJettSpy).not.toHaveBeenCalled();
    expect(blackoutStartSpy).not.toHaveBeenCalled();
    engine.dispose();
  });
});

interface MockParam {
  value: number;
  setValueAtTime: ReturnType<typeof vi.fn>;
  linearRampToValueAtTime: ReturnType<typeof vi.fn>;
  exponentialRampToValueAtTime: ReturnType<typeof vi.fn>;
  setTargetAtTime: ReturnType<typeof vi.fn>;
  cancelScheduledValues: ReturnType<typeof vi.fn>;
}

function makeMockAudioParam(initial = 0): MockParam {
  return {
    value: initial,
    setValueAtTime: vi.fn(),
    linearRampToValueAtTime: vi.fn(),
    exponentialRampToValueAtTime: vi.fn(),
    setTargetAtTime: vi.fn(),
    cancelScheduledValues: vi.fn(),
  };
}

function makeMockAudioContext() {
  const createdGains: Array<{ gain: MockParam; connect: ReturnType<typeof vi.fn> }> = [];
  const ctx = {
    state: "running" as AudioContextState,
    sampleRate: 48_000,
    currentTime: 0,
    destination: { kind: "destination" } as unknown as AudioDestinationNode,
    resume: vi.fn(async () => {
      ctx.state = "running";
    }),
    close: vi.fn(async () => {
      ctx.state = "closed";
    }),
    createGain: vi.fn(() => {
      const node = {
        context: ctx,
        gain: makeMockAudioParam(1),
        connect: vi.fn(),
        disconnect: vi.fn(),
      };
      createdGains.push(node);
      return node;
    }),
    createBuffer: vi.fn((_ch: number, len: number) => ({
      getChannelData: () => new Float32Array(len),
    })),
    decodeAudioData: vi.fn(async () => ({})),
    createBufferSource: vi.fn(() => ({
      buffer: null,
      loop: false,
      connect: vi.fn(),
      disconnect: vi.fn(),
      onended: null as (() => void) | null,
      start: vi.fn(),
      stop: vi.fn(),
    })),
    createBiquadFilter: vi.fn(() => ({
      type: "lowpass",
      frequency: makeMockAudioParam(440),
      Q: makeMockAudioParam(1),
      connect: vi.fn(),
    })),
    createOscillator: vi.fn(() => ({
      type: "sine",
      frequency: makeMockAudioParam(440),
      connect: vi.fn(),
      start: vi.fn(),
      stop: vi.fn(),
    })),
  };
  return { ctx: ctx as unknown as AudioContext, raw: ctx, createdGains };
}

function makeMockRig(): {
  rig: Rig;
  play: ReturnType<typeof vi.fn>;
  stop: ReturnType<typeof vi.fn>;
  dispose: ReturnType<typeof vi.fn>;
  state: ReturnType<typeof vi.fn>;
  cue: ReturnType<typeof vi.fn>;
  layer: ReturnType<typeof vi.fn>;
  apply: ReturnType<typeof vi.fn>;
  set: ReturnType<typeof vi.fn>;
} {
  const play = vi.fn(async () => undefined);
  const stop = vi.fn();
  const dispose = vi.fn();
  const state = vi.fn();
  const cue = vi.fn();
  const layer = vi.fn();
  const apply = vi.fn();
  const set = vi.fn();
  const rig = {
    synth: {} as Rig["synth"],
    play,
    stop,
    dispose,
    state,
    cue,
    layer,
    apply,
    set,
    snapshot: vi.fn(),
    list: vi.fn(),
  } as unknown as Rig;
  return { rig, play, stop, dispose, state, cue, layer, apply, set };
}

describe("Voltaflora real Dynamic Modular Rig validation", () => {
  it("parses APOLLO11_MISSION_RIG_DOCUMENT through real createRig, verifies all 14 states, bench items, transitions, cue, 4 layers, and Tier-1 macros", () => {
    const trackIds = Object.keys(SOUNDTRACK_TRACKS) as SoundtrackTrackId[];
    expect(trackIds).toHaveLength(14);

    const calmCoast = makeAudioTestSnapshot(
      120_000,
      "TRANSLUNAR_COAST",
      undefined,
      CISLUNAR_LOI_STAGE,
      makeCislunarAudioState({ stackConfig: "CSM_LM_DOCKED", lmDocked: true })
    );
    const intenseLaunch = makeAudioTestSnapshot(
      82,
      "S1C_BOOST",
      {
        ...makeLaunchAudioState(1),
        engineThrustN: 34_000_000,
        aero: { ...makeLaunchAudioState(1).aero, dynamicPressurePa: 34_000 },
      },
      LAUNCH_TLI_STAGE
    );
    const terminalAlarm = makeAudioTestSnapshot(
      620,
      "P66_TERMINAL",
      undefined,
      POWERED_DESCENT_STAGE
    );
    terminalAlarm.vehicle.dps.ignited = true;
    terminalAlarm.vehicle.dps.throttleActual = 0.88;
    terminalAlarm.agc.dsky.alarmCode = 0o1202;
    terminalAlarm.agc.dsky.alarmCount = 1;

    const reentryClear = makeAudioTestSnapshot(
      702_300,
      "ENTRY_PLASMA",
      undefined,
      TEI_REENTRY_SPLASHDOWN_STAGE,
      undefined,
      1,
      undefined,
      undefined,
      makeReentryAudioState({
        smJettisoned: true,
        plasmaIntensity: 0.92,
        gLoad: 6.4,
        dynamicPressurePa: 25_000,
        commBlackout: false,
      })
    );
    const reentryBlackout = makeAudioTestSnapshot(
      702_310,
      "ENTRY_PLASMA",
      undefined,
      TEI_REENTRY_SPLASHDOWN_STAGE,
      undefined,
      1,
      undefined,
      undefined,
      makeReentryAudioState({
        smJettisoned: true,
        plasmaIntensity: 0.92,
        gLoad: 6.4,
        dynamicPressurePa: 25_000,
        commBlackout: true,
      })
    );
    const lunarFarSide = makeAudioTestSnapshot(
      272_000,
      "LOI_BURN",
      undefined,
      CISLUNAR_LOI_STAGE,
      makeCislunarAudioState({
        stackConfig: "CSM_LM_DOCKED",
        lmDocked: true,
        activeEngine: "SPS",
        engineIgnited: true,
        engineThrustN: 91_188,
        losBehindMoon: true,
      })
    );
    const degenerateNan = makeAudioTestSnapshot(
      50,
      "S1C_BOOST",
      {
        ...makeLaunchAudioState(1),
        engineThrustN: Number.NaN,
        aero: { ...makeLaunchAudioState(1).aero, dynamicPressurePa: Number.POSITIVE_INFINITY },
      },
      LAUNCH_TLI_STAGE
    );

    const testSnapshots = [
      calmCoast,
      intenseLaunch,
      terminalAlarm,
      reentryClear,
      reentryBlackout,
      lunarFarSide,
      degenerateNan,
    ];

    // Verify pure reversible-layer classifier across mission conditions
    expect(computeActiveRigLayers(calmCoast)).toEqual([]);
    expect(computeActiveRigLayers(intenseLaunch)).toEqual(["high_thrust"]);
    expect(computeActiveRigLayers(terminalAlarm)).toEqual(["high_thrust", "program_alarm"]);
    expect(computeActiveRigLayers(reentryClear)).toEqual(["high_thrust"]);
    expect(computeActiveRigLayers(reentryBlackout)).toEqual(["high_thrust", "comm_blackout"]);
    expect(computeActiveRigLayers(lunarFarSide)).toEqual(["high_thrust", "lunar_los"]);
    expect(computeActiveRigLayers(degenerateNan)).toEqual([]);

    const rig = createRig({ document: APOLLO11_MISSION_RIG_DOCUMENT });
    try {
      const listed = rig.list();
      expect(listed.states).toEqual(trackIds);
      expect(listed.layers).toEqual([...RIG_LAYER_IDS]);
      expect(listed.cues).toContain("milestone_bloom");
      expect(listed.bench.sketch).toEqual(trackIds.slice(1));
      expect(listed.bench.fx).toEqual(["tranquil_hall", "orbit_echo", "radar_echo"]);
      expect(listed.transitions).toEqual([
        "smooth",
        "staged_burn",
        "staged_coast",
        "layer_glide",
        "arrival",
      ]);

      // Verify zero cross-boundary Map lines targeting console strips.*/summer.* so Voltaflora's
      // canSplitConsole(g) stays true and Send A/B reverb & delay tails never cut off on Inst 1 swaps.
      const crossBoundaryMaps = APOLLO11_MISSION_RIG_DOCUMENT.split(/\r?\n/).filter((line) =>
        /^\s*Map\s+.+\s+to\s+(?:strips|summer)\./i.test(line)
      );
      expect(crossBoundaryMaps).toEqual([]);

      // Verify Tier-1 computeAdaptiveRigMacros keys are STRICTLY disjoint from every Layer & Cue
      // `set` target in apollo11-mission.vf.txt so rig.set(...) never clobbers layers or restoration.
      const tier1Keys = new Set(
        Object.keys(computeAdaptiveRigMacros("launch-ascent", intenseLaunch))
      );
      const layerAndCueLines = APOLLO11_MISSION_RIG_DOCUMENT.split(/\r?\n/).filter((line) =>
        /^(?:Layer|Cue)\s+"[^"]+"\s+\{/.test(line.trim())
      );
      expect(layerAndCueLines.length).toBe(RIG_LAYER_IDS.length + 1);
      for (const line of layerAndCueLines) {
        const jsonStart = line.indexOf("{");
        const parsed = JSON.parse(line.slice(jsonStart)) as { set?: Record<string, number> };
        for (const key of Object.keys(parsed.set ?? {})) {
          expect(tier1Keys.has(key)).toBe(false);
        }
      }

      // Each state owns a complete score and a distinct voicing for each role.
      const patches = [new Set<string>(), new Set<string>(), new Set<string>(), new Set<string>()];
      for (const trackId of trackIds) {
        expect(() => rig.state(trackId)).not.toThrow();
        const snapState = rig.snapshot();
        expect(snapState.activeState).toBe(trackId);
        expect(snapState.tempo).toBe(SOUNDTRACK_TRACKS[trackId].bpm);
        expect(snapState.loop).toEqual([1, 16]);
        const sequence = trackId === "launch-ascent" ? "$base" : trackId;
        expect(snapState.slots.sequence).toBe(sequence);
        for (const slot of [1, 2, 3, 4] as const) {
          const voice = snapState.slots.inst[slot]!;
          expect(voice.notes).toBe(sequence);
          patches[slot - 1].add(voice.patch);
        }

        for (const snap of testSnapshots) {
          const macros = computeAdaptiveRigMacros(trackId, snap);
          expect(Object.keys(macros).sort()).toEqual([
            "2/bassRig.A",
            "3/arpRig.A",
            "rig.A",
            "rig.B",
          ]);
          for (const value of Object.values(macros)) {
            expect(Number.isFinite(value)).toBe(true);
            expect(value).toBeGreaterThanOrEqual(0.04);
            expect(value).toBeLessThanOrEqual(0.96);
          }

          // Real Voltaflora rig.set validation — throws on unknown or automated knobs
          expect(() => rig.set(macros, { fade: 0.45 })).not.toThrow();
        }

        // Verify intense launch raises rig.A relative to calm coast, and coast opens rig.B (space)
        const coastMacros = computeAdaptiveRigMacros(trackId, calmCoast);
        const launchMacros = computeAdaptiveRigMacros(trackId, intenseLaunch);
        expect(launchMacros["rig.A"]).toBeGreaterThan(coastMacros["rig.A"]);
        expect(coastMacros["rig.B"]).toBeGreaterThan(launchMacros["rig.B"]);
      }

      for (const voices of patches) expect(voices.size).toBe(trackIds.length);

      // Verify TRACK_RIG_BASELINES[trackId].staggerBars matches each State's declared transition
      const transitionMaxBar = new Map<string, number>();
      for (const line of APOLLO11_MISSION_RIG_DOCUMENT.split(/\r?\n/)) {
        const tm = /^Transition\s+"([^"]+)"\s+(\{.+\})$/.exec(line.trim());
        if (!tm) continue;
        const prof = JSON.parse(tm[2]) as { steps?: Array<{ atBar: number }> };
        const maxBar = prof.steps?.reduce((acc, s) => Math.max(acc, s.atBar), 0) ?? 0;
        transitionMaxBar.set(tm[1], maxBar);
      }
      for (const line of APOLLO11_MISSION_RIG_DOCUMENT.split(/\r?\n/)) {
        const sm = /^State\s+"([^"]+)"\s+(\{.+\})$/.exec(line.trim());
        if (!sm) continue;
        const stateId = sm[1] as SoundtrackTrackId;
        const parsed = JSON.parse(sm[2]) as { transition?: string };
        const expectedBars = parsed.transition ? (transitionMaxBar.get(parsed.transition) ?? 0) : 0;
        expect(TRACK_RIG_BASELINES[stateId].staggerBars).toBe(expectedBars);
      }

      // Exercise every reversible layer ON and OFF on the REAL createRig
      rig.state("return-reentry");
      for (const layerId of RIG_LAYER_IDS) {
        expect(() => rig.layer(layerId, true)).not.toThrow();
        expect(rig.snapshot().activeLayers).toContain(layerId);
        // Tier-1 macros remain valid alongside every active layer (disjoint keys)
        expect(() =>
          rig.set(computeAdaptiveRigMacros("return-reentry", reentryBlackout), { fade: 0.45 })
        ).not.toThrow();
      }
      for (const layerId of [...RIG_LAYER_IDS].reverse()) {
        expect(() => rig.layer(layerId, false)).not.toThrow();
        expect(rig.snapshot().activeLayers).not.toContain(layerId);
      }
      expect(rig.snapshot().activeLayers).toEqual([]);

      // Verify state transition with keepLayers: true preserves active layers cleanly
      rig.layer("lunar_los", true);
      rig.state("cislunar-loi", { keepLayers: true });
      expect(rig.snapshot().activeState).toBe("cislunar-loi");
      expect(rig.snapshot().activeLayers).toEqual(["lunar_los"]);
      rig.layer("lunar_los", false);
      expect(rig.snapshot().activeLayers).toEqual([]);

      // Exercise orthogonal milestone_bloom cue cleanly
      expect(() => rig.cue("milestone_bloom")).not.toThrow();
    } finally {
      rig.dispose();
    }
  }, 30000);
});

describe("PeriluneSoundEngine live Voltaflora Dynamic Rig lifecycle & modulation", () => {
  const originalWindow = globalThis.window;

  afterEach(() => {
    vi.restoreAllMocks();
    if (originalWindow === undefined) {
      delete (globalThis as { window?: unknown }).window;
    } else {
      Object.defineProperty(globalThis, "window", {
        value: originalWindow,
        configurable: true,
        writable: true,
      });
    }
  });

  function installMockWindowAudioContext() {
    const mock = makeMockAudioContext();
    class FakeAudioContext {
      constructor() {
        return mock.ctx;
      }
    }
    Object.defineProperty(globalThis, "window", {
      value: { AudioContext: FakeAudioContext },
      configurable: true,
      writable: true,
    });
    return mock;
  }

  it("ducks only for audible radio and restores music on interruption or natural end", async () => {
    const { raw, createdGains } = installMockWindowAudioContext();
    const rig = makeMockRig();
    vi.stubGlobal("fetch", async () => new Response(new Uint8Array()));
    const engine = new PeriluneSoundEngine({ rigFactory: () => rig.rig });
    try {
      engine.unlock();
      await vi.waitFor(() => expect(raw.decodeAudioData).toHaveBeenCalledOnce());
      const [master, music, sfx] = createdGains;
      const target = music.gain.setTargetAtTime;
      const normal = music.gain.value;
      const pad = makeAudioTestSnapshot(-10, "PRE_LAUNCH", makeLaunchAudioState(1));
      pad.vehicle.missionTimeSec = -10;
      engine.updateFromSnapshot(pad);
      expect(engine.updateFromSnapshot({ ...pad, timeScale: 8 })?.text).toBe("10…");
      expect(target).not.toHaveBeenCalled();

      engine.updateFromSnapshot(pad);
      const [ducked, , attack] = target.mock.lastCall!;
      expect(ducked).toBeCloseTo(normal * 0.65);
      expect(attack).toBeCloseTo(0.22);
      const firstEnd = raw.createBufferSource.mock.results.at(-1)!.value.onended;
      engine.updateFromSnapshot({ ...pad, paused: true });
      expect(target).toHaveBeenLastCalledWith(normal, raw.currentTime + 0.45, 0.5);
      music.gain.cancelScheduledValues.mockClear();
      engine.updateFromSnapshot(pad);
      expect(music.gain.cancelScheduledValues).toHaveBeenCalledWith(raw.currentTime);
      firstEnd(); // Late end from the old source cannot lift the new call.
      expect(target.mock.lastCall![0]).toBe(ducked);
      engine.setMusicEnabled(false);
      expect(target.mock.lastCall![0]).toBe(0);
      engine.setMusicEnabled(true);
      expect(target.mock.lastCall![0]).toBe(ducked);
      raw.createBufferSource.mock.results.at(-1)!.value.onended();
      expect(target).toHaveBeenLastCalledWith(normal, raw.currentTime + 0.45, 0.5);
      expect(master.gain.setTargetAtTime).not.toHaveBeenCalled();
      expect(sfx.gain.setTargetAtTime).not.toHaveBeenCalled();
    } finally {
      engine.dispose();
      vi.unstubAllGlobals();
    }
  });

  it("shares AudioContext + musicGain, boots pending state via rig.play(state), syncs layers BEFORE staggered rig.state, defers mid-transition layers/cues/macros until 2 onBar ticks, fires milestone_bloom once, throttles Tier-1 rig.set, and disposes rig before closing context", () => {
    const audioMock = installMockWindowAudioContext();
    const rigMock = makeMockRig();
    const callSequence: string[] = [];
    rigMock.layer.mockImplementation((id: string, active: boolean) => {
      callSequence.push(`layer:${id}:${active}`);
    });
    rigMock.state.mockImplementation((name: string) => {
      callSequence.push(`state:${name}`);
    });
    rigMock.cue.mockImplementation((name: string) => {
      callSequence.push(`cue:${name}`);
    });
    const factoryOpts: RigOptions[] = [];
    const rigFactory = vi.fn((opts: RigOptions) => {
      factoryOpts.push(opts);
      return rigMock.rig;
    });

    let fakeNowMs = 1000;
    vi.spyOn(performance, "now").mockImplementation(() => fakeNowMs);

    const engine = new PeriluneSoundEngine({ rigFactory });

    // Queue a non-default stage track BEFORE unlock()
    const coastSnap = makeAudioTestSnapshot(
      120_000,
      "TRANSLUNAR_COAST",
      undefined,
      CISLUNAR_LOI_STAGE,
      makeCislunarAudioState({ stackConfig: "CSM_LM_DOCKED", lmDocked: true })
    );
    expect(selectTrackForSnapshot(coastSnap)).toBe("cislunar-coast");
    engine.updateFromSnapshot(coastSnap);
    expect(rigFactory).not.toHaveBeenCalled();
    expect(engine.getState().activeRigLayers).toEqual([]);

    // First user gesture unlocks AudioContext and lazily boots unified Voltaflora Rig
    engine.unlock();
    expect(rigFactory).toHaveBeenCalledTimes(1);
    expect(factoryOpts[0].document).toBe(APOLLO11_MISSION_RIG_DOCUMENT);
    expect(factoryOpts[0].context).toBe(audioMock.ctx);
    expect(typeof factoryOpts[0].onBar).toBe("function");
    // createdGains: [0]=master, [1]=musicGain, [2]=sfxGain, ...
    expect(factoryOpts[0].destination).toBe(audioMock.createdGains[1]);
    expect(rigMock.play).toHaveBeenCalledTimes(1);
    expect(rigMock.play).toHaveBeenCalledWith("cislunar-coast", { fade: 0.45 });
    expect(rigMock.layer).not.toHaveBeenCalled();

    // Switch to staggered state (`return-reentry`, staged_burn -> 2 bars) + enter high_thrust & comm_blackout layers:
    // syncRigLayers MUST run BEFORE rig.state(..., { keepLayers: true }) so staggered steps schedule LAST!
    callSequence.length = 0;
    rigMock.set.mockClear();
    fakeNowMs = 2000;
    const reentryBlackoutSnap = makeAudioTestSnapshot(
      702_300,
      "ENTRY_PLASMA",
      undefined,
      TEI_REENTRY_SPLASHDOWN_STAGE,
      undefined,
      1,
      undefined,
      undefined,
      makeReentryAudioState({
        smJettisoned: true,
        plasmaIntensity: 0.9,
        gLoad: 6.2,
        dynamicPressurePa: 22_000,
        commBlackout: true,
      })
    );
    engine.updateFromSnapshot(reentryBlackoutSnap);
    expect(rigMock.state).toHaveBeenCalledTimes(1);
    expect(rigMock.state).toHaveBeenCalledWith("return-reentry", { keepLayers: true });
    expect(callSequence).toEqual([
      "layer:high_thrust:true",
      "layer:comm_blackout:true",
      "state:return-reentry",
    ]);
    expect(engine.getState().activeRigLayers).toEqual(["high_thrust", "comm_blackout"]);
    // Adaptive Tier-1 macros are paused during the 2-bar staggered transition (`atBar: 0..2`)
    expect(rigMock.set).not.toHaveBeenCalled();

    // Mid-transition (bar 0 -> bar 1): exiting comm_blackout updates UI state but DEFERS rig.layer/rig.set
    rigMock.layer.mockClear();
    rigMock.set.mockClear();
    fakeNowMs = 2400;
    const reentryClearSnap = makeAudioTestSnapshot(
      702_301,
      "ENTRY_PLASMA",
      undefined,
      TEI_REENTRY_SPLASHDOWN_STAGE,
      undefined,
      1,
      undefined,
      undefined,
      makeReentryAudioState({
        smJettisoned: true,
        plasmaIntensity: 0.9,
        gLoad: 6.2,
        dynamicPressurePa: 22_000,
        commBlackout: false,
      })
    );
    engine.updateFromSnapshot(reentryClearSnap);
    expect(engine.getState().activeRigLayers).toEqual(["high_thrust"]);
    expect(rigMock.layer).not.toHaveBeenCalled();
    expect(rigMock.set).not.toHaveBeenCalled();

    // Bar 1 arrives: still 1 bar remaining in 2-bar stagger -> still deferred
    factoryOpts[0].onBar?.(1);
    expect(rigMock.layer).not.toHaveBeenCalled();
    expect(rigMock.set).not.toHaveBeenCalled();

    // Bar 2 arrives: staggered atBar: 2 complete -> flushes deferred comm_blackout OFF + glides Tier-1 macros!
    fakeNowMs = 2800;
    factoryOpts[0].onBar?.(2);
    expect(rigMock.layer).toHaveBeenCalledTimes(1);
    expect(rigMock.layer).toHaveBeenCalledWith("comm_blackout", false);
    expect(rigMock.set).toHaveBeenCalledTimes(1);
    const [postStaggerMacros, postStaggerOpts] = rigMock.set.mock.calls[0] as [
      Record<string, number>,
      { fade?: number },
    ];
    expect(postStaggerOpts).toEqual({ fade: 0.45 });
    expect(postStaggerMacros["rig.A"]).toBeGreaterThan(TRACK_RIG_BASELINES["return-reentry"].rigA);

    // Within < 250ms throttle window, another snapshot does NOT call rig.set
    rigMock.set.mockClear();
    fakeNowMs = 2900;
    engine.updateFromSnapshot(reentryClearSnap);
    expect(rigMock.set).not.toHaveBeenCalled();

    // After >= 250ms with identical snapshot (delta < 0.015), skips rig.set
    fakeNowMs = 3200;
    engine.updateFromSnapshot(reentryClearSnap);
    expect(rigMock.set).not.toHaveBeenCalled();

    // Continuous milestone transition into SPLASHDOWN (`arrival` -> 2 bars):
    // calls layer(high_thrust, false) BEFORE state("return-splashdown") and DEFERS milestone_bloom until 2 bars finish!
    callSequence.length = 0;
    rigMock.cue.mockClear();
    rigMock.state.mockClear();
    fakeNowMs = 3600;
    const splashSnap = makeAudioTestSnapshot(
      702_302,
      "SPLASHDOWN",
      undefined,
      TEI_REENTRY_SPLASHDOWN_STAGE,
      undefined,
      1,
      undefined,
      undefined,
      makeReentryAudioState({
        smJettisoned: true,
        splashedDown: true,
      })
    );
    engine.updateFromSnapshot(splashSnap);
    expect(callSequence).toEqual(["layer:high_thrust:false", "state:return-splashdown"]);
    expect(rigMock.cue).not.toHaveBeenCalled();
    expect(engine.getState().activeRigLayers).toEqual([]);

    // After 2 bars, deferred milestone_bloom fires ONCE cleanly without cancelling the hall transition!
    factoryOpts[0].onBar?.(3);
    expect(rigMock.cue).not.toHaveBeenCalled();
    fakeNowMs = 4000;
    factoryOpts[0].onBar?.(4);
    expect(rigMock.cue).toHaveBeenCalledTimes(1);
    expect(rigMock.cue).toHaveBeenCalledWith("milestone_bloom");

    // Staying in SPLASHDOWN does NOT re-trigger milestone_bloom
    fakeNowMs = 4400;
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        702_303,
        "SPLASHDOWN",
        undefined,
        TEI_REENTRY_SPLASHDOWN_STAGE,
        undefined,
        1,
        undefined,
        undefined,
        makeReentryAudioState({
          smJettisoned: true,
          splashedDown: true,
        })
      )
    );
    expect(rigMock.cue).toHaveBeenCalledTimes(1);

    // Verify wall-clock fallback flushes deferred layers/cues/macros if onBar never fires (> 8 s)
    rigMock.layer.mockClear();
    rigMock.cue.mockClear();
    rigMock.set.mockClear();
    fakeNowMs = 4500;
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        702_304,
        "ENTRY_PLASMA",
        undefined,
        TEI_REENTRY_SPLASHDOWN_STAGE,
        undefined,
        1,
        undefined,
        undefined,
        makeReentryAudioState({
          smJettisoned: true,
          plasmaIntensity: 0.9,
          gLoad: 6.2,
          dynamicPressurePa: 22_000,
          commBlackout: false,
        })
      )
    );
    expect(rigMock.state).toHaveBeenLastCalledWith("return-reentry", { keepLayers: true });
    // Mid-transition (t + 500ms): comm_blackout turns ON -> deferred while stagger active
    rigMock.layer.mockClear();
    fakeNowMs = 5000;
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        702_305,
        "ENTRY_PLASMA",
        undefined,
        TEI_REENTRY_SPLASHDOWN_STAGE,
        undefined,
        1,
        undefined,
        undefined,
        makeReentryAudioState({
          smJettisoned: true,
          plasmaIntensity: 0.9,
          gLoad: 6.2,
          dynamicPressurePa: 22_000,
          commBlackout: true,
        })
      )
    );
    expect(rigMock.layer).not.toHaveBeenCalled();
    // Advance past 8000 ms wall-clock fallback without any onBar() tick -> flushes deferred layer + macros
    fakeNowMs = 13_000;
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(
        702_306,
        "ENTRY_PLASMA",
        undefined,
        TEI_REENTRY_SPLASHDOWN_STAGE,
        undefined,
        1,
        undefined,
        undefined,
        makeReentryAudioState({
          smJettisoned: true,
          plasmaIntensity: 0.9,
          gLoad: 6.2,
          dynamicPressurePa: 22_000,
          commBlackout: true,
        })
      )
    );
    expect(rigMock.layer).toHaveBeenCalledWith("comm_blackout", true);
    expect(rigMock.set).toHaveBeenCalled();

    // Preset jump / reset into EARTH_ORBIT must NOT fire spurious milestone_bloom
    rigMock.cue.mockClear();
    fakeNowMs = 14_000;
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(700, "EARTH_ORBIT", makeLaunchAudioState(4), LAUNCH_TLI_STAGE)
    );
    expect(rigMock.cue).not.toHaveBeenCalled();

    // setMusicEnabled(false) stops rig; switching states while stopped resumes cleanly in new state via rig.play(nextState)
    engine.setMusicEnabled(false);
    expect(rigMock.stop).toHaveBeenCalledWith({ fade: 0.35 });
    fakeNowMs = 5200;
    engine.updateFromSnapshot(
      makeAudioTestSnapshot(10, "S1C_BOOST", makeLaunchAudioState(1), LAUNCH_TLI_STAGE)
    );
    engine.setMusicEnabled(true);
    expect(rigMock.play).toHaveBeenCalledTimes(2);
    expect(rigMock.play).toHaveBeenLastCalledWith("launch-ascent", { fade: 0.45 });

    // setMuted(true) stops rig; setMuted(false) resumes play
    engine.setMuted(true);
    expect(rigMock.stop).toHaveBeenCalledTimes(2);
    engine.setMuted(false);
    expect(rigMock.play).toHaveBeenCalledTimes(3);

    // dispose() disposes Voltaflora rig BEFORE closing the host-owned AudioContext
    const callOrder: string[] = [];
    rigMock.dispose.mockImplementation(() => callOrder.push("rig.dispose"));
    audioMock.raw.close.mockImplementation(async () => {
      callOrder.push("ctx.close");
    });
    engine.dispose();
    expect(callOrder).toEqual(["rig.dispose", "ctx.close"]);
  });

  it("ignores stale play() rejections across rapid play -> stop -> play without breaking subsequent stop()", async () => {
    installMockWindowAudioContext();
    const rigMock = makeMockRig();

    let rejectFirstPlay!: (err: Error) => void;
    const firstPlayPromise = new Promise<void>((_resolve, reject) => {
      rejectFirstPlay = reject;
    });
    rigMock.play.mockReturnValueOnce(firstPlayPromise).mockResolvedValueOnce(undefined);

    const engine = new PeriluneSoundEngine({ rigFactory: () => rigMock.rig });

    // Play #1 starts (pending)
    engine.unlock();
    expect(rigMock.play).toHaveBeenCalledTimes(1);

    // Rapid stop -> play #2 supersedes play #1
    engine.setMusicEnabled(false);
    expect(rigMock.stop).toHaveBeenCalledTimes(1);
    engine.setMusicEnabled(true);
    expect(rigMock.play).toHaveBeenCalledTimes(2);

    // Stale play #1 rejects AFTER play #2 succeeded — must NOT clobber musicPlaying or dispose rig
    rejectFirstPlay(new Error("Stale interrupted play"));
    await Promise.resolve();
    await Promise.resolve();
    expect(rigMock.dispose).not.toHaveBeenCalled();

    // Subsequent stop() still fires because musicPlaying remained true
    engine.setMusicEnabled(false);
    expect(rigMock.stop).toHaveBeenCalledTimes(2);
    engine.dispose();
  });

  it("restarts a crashed processor once in the current cue with its live layers", () => {
    const audio = installMockWindowAudioContext();
    const mock = makeMockRig();
    let status!: NonNullable<RigOptions["onStatusChange"]>;
    const engine = new PeriluneSoundEngine({
      rigFactory: (options) => {
        status = options.onStatusChange!;
        return mock.rig;
      },
    });
    engine.unlock();
    status(true, null);
    engine.updateFromSnapshot(makeAudioTestSnapshot(164, "S2_BOOST", makeLaunchAudioState(2)));
    expect(mock.state).toHaveBeenCalledWith("launch-climb", { keepLayers: true });
    mock.layer.mockClear();
    status(false, "Audio processor stopped unexpectedly.");
    expect(mock.play).toHaveBeenLastCalledWith("launch-climb", { fade: 0.45 });
    expect(mock.layer).toHaveBeenCalledWith("high_thrust", true);
    expect(audio.raw.close).not.toHaveBeenCalled();

    status(true, null);
    status(false, "Audio processor stopped unexpectedly.");
    expect(mock.play).toHaveBeenCalledTimes(2);
    engine.setMusicEnabled(false);
    engine.setMusicEnabled(true);
    expect(mock.play).toHaveBeenCalledTimes(3);
    engine.dispose();
  });

  it("falls back gracefully when AudioWorklet/createRig fails, stops retry storms, and guards post-dispose resume()", async () => {
    const audioMock = installMockWindowAudioContext();

    // Case 1: createRig throws synchronously (e.g. stripped browser)
    const engine1 = new PeriluneSoundEngine({
      rigFactory: () => {
        throw new Error("AudioWorklet unsupported");
      },
    });
    expect(() => engine1.unlock()).not.toThrow();
    expect(engine1.getState().unlocked).toBe(true);
    // Procedural DSKY SFX still runs cleanly through AudioContext
    const oscCallsBefore = audioMock.raw.createOscillator.mock.calls.length;
    expect(() => engine1.playDskyKey("ENTR")).not.toThrow();
    expect(audioMock.raw.createOscillator.mock.calls.length).toBeGreaterThan(oscCallsBefore);
    engine1.dispose();

    // Case 2: rig.play() rejects asynchronously on a running AudioContext -> sets rigFailed,
    // disposes failed rig, and prevents repeated retries on subsequent unlock() gestures
    const rejectingRig = makeMockRig();
    rejectingRig.play.mockRejectedValue(new Error("AudioWorklet requires HTTPS"));
    const failingFactory = vi.fn(() => rejectingRig.rig);
    const engine2 = new PeriluneSoundEngine({ rigFactory: failingFactory });
    expect(() => engine2.unlock()).not.toThrow();
    await Promise.resolve();
    await Promise.resolve();
    expect(rejectingRig.dispose).toHaveBeenCalledTimes(1);
    expect(rejectingRig.play).toHaveBeenCalledTimes(1);

    // Subsequent gesture unlocks do NOT retry rigFactory or rig.play(), while SFX keep working
    engine2.unlock();
    engine2.unlock();
    expect(failingFactory).toHaveBeenCalledTimes(1);
    expect(rejectingRig.play).toHaveBeenCalledTimes(1);
    const oscBefore2 = audioMock.raw.createOscillator.mock.calls.length;
    expect(() => engine2.playDskyKey("PRO")).not.toThrow();
    expect(audioMock.raw.createOscillator.mock.calls.length).toBeGreaterThan(oscBefore2);
    // Deliberately switching music back on allows a fresh attempt after a boot failure.
    const freshRig = makeMockRig();
    failingFactory.mockReturnValueOnce(freshRig.rig);
    engine2.setMusicEnabled(false);
    engine2.setMusicEnabled(true);
    expect(freshRig.play).toHaveBeenCalledTimes(1);
    engine2.dispose();

    // Case 3: dispose() while suspended AudioContext.resume() is pending does not boot rig
    const suspendedMock = makeMockAudioContext();
    suspendedMock.raw.state = "suspended";
    let resolveResume!: () => void;
    suspendedMock.raw.resume.mockImplementation(
      () =>
        new Promise<void>((resolve) => {
          resolveResume = () => {
            suspendedMock.raw.state = "running";
            resolve();
          };
        })
    );
    class SuspendedAudioContext {
      constructor() {
        return suspendedMock.ctx;
      }
    }
    Object.defineProperty(globalThis, "window", {
      value: { AudioContext: SuspendedAudioContext },
      configurable: true,
      writable: true,
    });
    const postDisposeFactory = vi.fn(() => makeMockRig().rig);
    const engine3 = new PeriluneSoundEngine({ rigFactory: postDisposeFactory });
    engine3.unlock();
    engine3.dispose();
    resolveResume();
    await Promise.resolve();
    await Promise.resolve();
    expect(postDisposeFactory).not.toHaveBeenCalled();
  });
});
