import { describe, expect, it, vi } from "vitest";
import {
  LAUNCH_TLI_STAGE,
  POWERED_DESCENT_STAGE,
  type GuidancePhase,
  type LaunchVehicleTelemetry,
  type MissionStageDescriptor,
  type ObservatorySnapshot,
} from "../contracts";
import {
  PeriluneSoundEngine,
  SOUNDTRACK_TRACKS,
  phaseToSoundtrackStage,
  type SoundtrackTrackId,
} from "./soundEngine";

function makeAudioTestSnapshot(
  simTimeSec: number,
  phase: ObservatorySnapshot["phase"],
  launch?: LaunchVehicleTelemetry,
  stage: MissionStageDescriptor = launch ? LAUNCH_TLI_STAGE : POWERED_DESCENT_STAGE
): ObservatorySnapshot {
  return {
    stage,
    simTimeSec,
    paused: false,
    timeScale: 1,
    phase,
    launch,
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
    expect(tracks).toHaveLength(7);
    for (const track of tracks) {
      expect(track.url.startsWith("./audio/")).toBe(true);
      expect(track.url.endsWith(".mp3")).toBe(true);
      expect(track.sourceDoc.endsWith(".vf.txt")).toBe(true);
      expect(track.phases.length).toBeGreaterThan(0);
      expect(track.bpm).toBeGreaterThanOrEqual(60);
    }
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
      TDE_DOCKING: "launch-orbit",
      TRANSLUNAR_COAST: "launch-orbit",
      MCC_BURN: "launch-orbit",
      LOI_BURN: "descent-braking",
      LUNAR_ORBIT: "descent-braking",
      PRE_PDI: "descent-braking",
      P63_BRAKING: "descent-braking",
      P64_APPROACH: "descent-approach",
      P65_AUTO_LAND: "descent-terminal",
      P66_TERMINAL: "descent-terminal",
      ABORT: "descent-terminal",
      P68_LANDED: "descent-tranquility",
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
});
