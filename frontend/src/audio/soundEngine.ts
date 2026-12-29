/**
 * Perilune Procedural Web Audio SFX & Live Voltaflora Dynamic Modular Rig Engine.
 *
 * - Synthesizes all 14 Apollo 11 mission soundtrack states live in real time from a
 *   single unified Voltaflora Dynamic Modular Rig (`apollo11-mission.vf.txt`) via
 *   `voltaflora/rig` (`createRig`), featuring:
 *   - 3-tier modular hierarchy: continuous Tier-1 macro glides (`rig.A`, `rig.B`,
 *     `2/bassRig.A`, `3/arpRig.A`), Tier-2 musical/pattern/tempo/mixer shifts, and
 *     Tier-3 Bench swaps of full 16-bar sketches, instruments and cue-specific
 *     echoes, with a shared shimmer reverb across transitions.
 *   - 14 continuous named states across all 5 Apollo 11 stages (`launch-ascent` through
 *     `return-splashdown`), orchestrated by multi-bar staggered Transition profiles.
 *   - 4 reversible stackable telemetry Layers (`high_thrust`, `program_alarm`,
 *     `lunar_los`, `comm_blackout`) plus orthogonal `milestone_bloom` Cue swells.
 * - Synthesizes authentic boops & beeps (DSKY keypad tones, radar lock chirp, phase chimes,
 *   1202/1201 caution warble, Contact Light chime, staging clunks, docking latch chime, SECO
 *   chime, SM jettison, blackout static/AOS, chute canopy blooms) and physical shudders
 *   (F-1/J-2 launch & TLI roar, AJ10-137 SPS vacuum hum, Max-Q aerodynamic buffet, DPS/APS
 *   sub-bass, RCS puffs, hypersonic plasma roar, honeycomb-strut touchdown & Pacific splashdown).
 * - Gracefully handles browser autoplay restrictions and AudioWorklet unavailability
 *   without affecting procedural Web Audio SFX.
 */

import { createRig, type Rig, type RigOptions } from "voltaflora/rig";
import { MissionRadio } from "./missionRadio";
import type {
  CrewTapeEvent,
  DskyKey,
  GuidancePhase,
  MissionStageId,
  ObservatorySnapshot,
  TouchdownStatus,
} from "../contracts";
import { SIVB_TLI_SPEC } from "../contracts";
import {
  APOLLO11_MISSION_RIG_DOCUMENT,
  RIG_LAYER_IDS,
  RIG_LAYER_LABELS,
  TRACK_RIG_BASELINES,
  type RigLayerId,
  type SoundtrackTrackId,
  type TrackRigBaseline,
} from "./trackDocuments";

export {
  APOLLO11_MISSION_RIG_DOCUMENT,
  RIG_LAYER_IDS,
  RIG_LAYER_LABELS,
  TRACK_RIG_BASELINES,
  type RigLayerId,
  type SoundtrackTrackId,
  type TrackRigBaseline,
};

/** Alias preserved for UI/state consumers. */
export type SoundtrackStageId = SoundtrackTrackId;

export interface SoundtrackMeta {
  readonly id: SoundtrackTrackId;
  readonly title: string;
  /** Bundled Voltaflora 1 authoring source in `src/audio/tracks/`. */
  readonly sourceDoc: string;
  /** Primary mission stage this track was composed for. */
  readonly primaryStage: MissionStageId;
  /** Guidance phases that cue this track. */
  readonly phases: readonly GuidancePhase[];
  /** Additional mission stages where this cue can be reused (e.g. orbit/coast or abort). */
  readonly reusableFor?: readonly string[];
  readonly mood: string;
  readonly bpm: number;
}

export const SOUNDTRACK_TRACKS: Readonly<Record<SoundtrackTrackId, SoundtrackMeta>> = {
  "launch-ascent": {
    id: "launch-ascent",
    title: "Cape Ignition",
    sourceDoc: "apollo11-mission.vf.txt",
    primaryStage: "LAUNCH_TLI",
    phases: ["PRE_LAUNCH", "S1C_BOOST"],
    mood: "Detuned brass, a rolling bass line and a deep filtered kick",
    bpm: TRACK_RIG_BASELINES["launch-ascent"].bpm,
  },
  "launch-climb": {
    id: "launch-climb",
    title: "Upper Atmosphere",
    sourceDoc: "apollo11-mission.vf.txt",
    primaryStage: "LAUNCH_TLI",
    phases: ["S2_BOOST", "S4B_BOOST", "TLI_BURN"],
    reusableFor: ["TLI"],
    mood: "Plucked wire and a rising harmony over the climb",
    bpm: TRACK_RIG_BASELINES["launch-climb"].bpm,
  },
  "launch-orbit": {
    id: "launch-orbit",
    title: "Earth Horizon",
    sourceDoc: "apollo11-mission.vf.txt",
    primaryStage: "LAUNCH_TLI",
    phases: ["EARTH_ORBIT"],
    mood: "FM bells over a distant choir in Earth orbit",
    bpm: TRACK_RIG_BASELINES["launch-orbit"].bpm,
  },
  "cislunar-coast": {
    id: "cislunar-coast",
    title: "Translunar Drift",
    sourceDoc: "apollo11-mission.vf.txt",
    primaryStage: "CISLUNAR_LOI",
    phases: [
      "TDE_DOCKING",
      "TRANSLUNAR_COAST",
      "MCC_BURN",
      "LM_UNDOCKING",
      "LM_JETTISON",
      "TRANSEARTH_COAST",
    ],
    reusableFor: ["TRANSEARTH_COAST"],
    mood: "Interlocking string plucks and drifting vowels",
    bpm: TRACK_RIG_BASELINES["cislunar-coast"].bpm,
  },
  "cislunar-loi": {
    id: "cislunar-loi",
    title: "Far Side Capture",
    sourceDoc: "apollo11-mission.vf.txt",
    primaryStage: "CISLUNAR_LOI",
    phases: ["LOI_BURN", "LUNAR_ORBIT", "DOI_BURN"],
    mood: "Metallic retrograde pulse and a syncopated press",
    bpm: TRACK_RIG_BASELINES["cislunar-loi"].bpm,
  },
  "descent-braking": {
    id: "descent-braking",
    title: "Perilune Horizon",
    sourceDoc: "apollo11-mission.vf.txt",
    primaryStage: "POWERED_DESCENT",
    phases: ["PRE_PDI", "P63_BRAKING"],
    mood: "Vowel swells and glassy ranging pulses",
    bpm: TRACK_RIG_BASELINES["descent-braking"].bpm,
  },
  "descent-approach": {
    id: "descent-approach",
    title: "High Gate Descent",
    sourceDoc: "apollo11-mission.vf.txt",
    primaryStage: "POWERED_DESCENT",
    phases: ["P64_APPROACH"],
    mood: "Cross-rhythms under a plucked descent sequence",
    bpm: TRACK_RIG_BASELINES["descent-approach"].bpm,
  },
  "descent-terminal": {
    id: "descent-terminal",
    title: "Low Gate Hover",
    sourceDoc: "apollo11-mission.vf.txt",
    primaryStage: "POWERED_DESCENT",
    phases: ["P65_AUTO_LAND", "P66_TERMINAL", "ABORT"],
    reusableFor: ["LAUNCH_TLI:ABORT"],
    mood: "Short radar echoes over a pounding hover rhythm",
    bpm: TRACK_RIG_BASELINES["descent-terminal"].bpm,
  },
  "descent-tranquility": {
    id: "descent-tranquility",
    title: "Statio Tranquillitatis",
    sourceDoc: "apollo11-mission.vf.txt",
    primaryStage: "POWERED_DESCENT",
    phases: ["P68_LANDED", "SURFACE_STAY"],
    reusableFor: ["SURFACE_STAY"],
    mood: "D-major landing fanfare answered by a choir",
    bpm: TRACK_RIG_BASELINES["descent-tranquility"].bpm,
  },
  "ascent-liftoff": {
    id: "ascent-liftoff",
    title: "Tranquility Liftoff",
    sourceDoc: "apollo11-mission.vf.txt",
    primaryStage: "LUNAR_ASCENT_RENDEZVOUS",
    phases: ["ASCENT_BURN", "CSI_BURN", "CDH_BURN", "TPI_BURN"],
    mood: "Brass calls and bright plucks over a climbing pulse",
    bpm: TRACK_RIG_BASELINES["ascent-liftoff"].bpm,
  },
  "ascent-rendezvous": {
    id: "ascent-rendezvous",
    title: "Columbia Rendezvous",
    sourceDoc: "apollo11-mission.vf.txt",
    primaryStage: "LUNAR_ASCENT_RENDEZVOUS",
    phases: ["ASCENT_ORBIT", "TPF_BRAKING", "LUNAR_DOCKING", "DOCKED_LUNAR_ORBIT"],
    mood: "Transponder bells answered by a plucked string",
    bpm: TRACK_RIG_BASELINES["ascent-rendezvous"].bpm,
  },
  "return-reentry": {
    id: "return-reentry",
    title: "Homeward Plasma",
    sourceDoc: "apollo11-mission.vf.txt",
    primaryStage: "TEI_REENTRY_SPLASHDOWN",
    phases: ["TEI_BURN", "MCC_RETURN_BURN", "SM_JETTISON", "ENTRY_INTERFACE", "ENTRY_PLASMA"],
    mood: "Folded bass and heavy industrial drums through entry",
    bpm: TRACK_RIG_BASELINES["return-reentry"].bpm,
  },
  "return-canopy": {
    id: "return-canopy",
    title: "Under the Ringsails",
    sourceDoc: "apollo11-mission.vf.txt",
    primaryStage: "TEI_REENTRY_SPLASHDOWN",
    phases: ["DROGUE_DEPLOY", "MAIN_CHUTES"],
    mood: "Falling glass and distant voices as the parachutes open",
    bpm: TRACK_RIG_BASELINES["return-canopy"].bpm,
  },
  "return-splashdown": {
    id: "return-splashdown",
    title: "Pacific Homecoming",
    sourceDoc: "apollo11-mission.vf.txt",
    primaryStage: "TEI_REENTRY_SPLASHDOWN",
    phases: ["SPLASHDOWN"],
    mood: "Launch theme reprised in brass and bells over Pacific swells",
    bpm: TRACK_RIG_BASELINES["return-splashdown"].bpm,
  },
};

const PHASE_TO_TRACK: ReadonlyMap<GuidancePhase, SoundtrackTrackId> = (() => {
  const map = new Map<GuidancePhase, SoundtrackTrackId>();
  for (const track of Object.values(SOUNDTRACK_TRACKS)) {
    for (const phase of track.phases) {
      map.set(phase, track.id);
    }
  }
  return map;
})();

/** Map any Apollo 11 flight phase across all 5 mission stages to its Voltaflora track. */
export function phaseToSoundtrackStage(phase: GuidancePhase): SoundtrackTrackId {
  return PHASE_TO_TRACK.get(phase) ?? "descent-braking";
}

/** Select the appropriate Voltaflora soundtrack track for a telemetry snapshot. */
export function selectTrackForSnapshot(snapshot: ObservatorySnapshot): SoundtrackTrackId {
  return phaseToSoundtrackStage(snapshot.phase);
}

function clamp01(value: number): number {
  if (!Number.isFinite(value)) return 0;
  return Math.max(0, Math.min(1, value));
}

function clampMacro(value: number): number {
  if (!Number.isFinite(value)) return 0.5;
  return Math.max(0.04, Math.min(0.96, value));
}

/**
 * Pure telemetry-to-reversible-layer selector for the Apollo 11 Dynamic Rig.
 *
 * Returns the stack of active reversible layers in deterministic composition order:
 * - `high_thrust` — active F-1/J-2/SPS/DPS/APS main burns or high Max-Q
 * - `program_alarm` — active AGC 1202/1201 Executive Overflow alarm
 * - `lunar_los` — behind the Moon with Earth radio Loss of Signal
 * - `comm_blackout` — Stage 5 S-Band hypersonic plasma ionization blackout
 */
export function computeActiveRigLayers(snapshot: ObservatorySnapshot): readonly RigLayerId[] {
  const layers: RigLayerId[] = [];

  const launchThrustN = Number.isFinite(snapshot.launch?.engineThrustN)
    ? Math.max(0, snapshot.launch!.engineThrustN)
    : 0;
  const cislunarThrustN =
    snapshot.cislunar?.engineIgnited && Number.isFinite(snapshot.cislunar.engineThrustN)
      ? Math.max(0, snapshot.cislunar.engineThrustN)
      : 0;
  const ascentThrustN =
    snapshot.ascent?.apsIgnited && Number.isFinite(snapshot.ascent.apsThrustN)
      ? Math.max(0, snapshot.ascent.apsThrustN)
      : 0;
  const reentrySpsThrustN =
    snapshot.reentry &&
    !snapshot.reentry.smJettisoned &&
    snapshot.reentry.spsIgnited &&
    Number.isFinite(snapshot.reentry.spsThrustN)
      ? Math.max(0, snapshot.reentry.spsThrustN)
      : 0;
  const dpsThrottle =
    snapshot.vehicle?.dps?.ignited && Number.isFinite(snapshot.vehicle.dps.throttleActual)
      ? Math.max(0, snapshot.vehicle.dps.throttleActual)
      : 0;
  const launchQPa = Number.isFinite(snapshot.launch?.aero?.dynamicPressurePa)
    ? Math.max(0, snapshot.launch!.aero.dynamicPressurePa)
    : 0;
  const reentryQPa = Number.isFinite(snapshot.reentry?.dynamicPressurePa)
    ? Math.max(0, snapshot.reentry!.dynamicPressurePa)
    : 0;

  if (
    launchThrustN > 500 ||
    cislunarThrustN > 50 ||
    ascentThrustN > 50 ||
    reentrySpsThrustN > 50 ||
    dpsThrottle > 0.25 ||
    launchQPa >= 18_000 ||
    reentryQPa >= 15_000
  ) {
    layers.push("high_thrust");
  }

  if (snapshot.agc?.dsky?.alarmCode !== null && snapshot.agc?.dsky?.alarmCode !== undefined) {
    layers.push("program_alarm");
  }

  if (snapshot.cislunar?.losBehindMoon) {
    layers.push("lunar_los");
  }

  if (snapshot.reentry?.commBlackout) {
    layers.push("comm_blackout");
  }

  return layers;
}

/**
 * Pure Tier-1 continuous telemetry-to-macro mapper for `rig.set(...)`.
 *
 * Smoothly modulates the four universal rig macros (`rig.A`, `rig.B`, `2/bassRig.A`,
 * `3/arpRig.A`) present across every state and bench patch — zero DSP recompilation
 * and zero audio dips while tracking thrust, Max-Q, plasma heating, terminal hover,
 * orbital spaciousness, lunar LOS, and S-band comm blackout.
 */
export function computeAdaptiveRigMacros(
  trackId: SoundtrackTrackId,
  snapshot: ObservatorySnapshot
): Record<string, number> {
  const baseline = TRACK_RIG_BASELINES[trackId];

  // Active propulsion drive (0..1) across Saturn V, Cislunar J-2/SPS, LM DPS, APS & Return SPS
  let propulsionDrive = 0;
  if (snapshot.launch) {
    const thrustN = Number.isFinite(snapshot.launch.engineThrustN)
      ? Math.max(0, snapshot.launch.engineThrustN)
      : 0;
    if (thrustN > 500) {
      propulsionDrive = Math.max(propulsionDrive, clamp01(Math.pow(thrustN / 34_000_000, 0.42)));
    }
  }
  if (snapshot.cislunar && snapshot.cislunar.engineIgnited) {
    const thrustN = Number.isFinite(snapshot.cislunar.engineThrustN)
      ? Math.max(0, snapshot.cislunar.engineThrustN)
      : 0;
    if (thrustN > 50) {
      const refN = snapshot.cislunar.activeEngine === "J2_TLI" ? SIVB_TLI_SPEC.thrustVacN : 91_188;
      propulsionDrive = Math.max(propulsionDrive, clamp01(Math.pow(thrustN / refN, 0.5)));
    }
  }
  if (snapshot.ascent && snapshot.ascent.apsIgnited) {
    const thrustN = Number.isFinite(snapshot.ascent.apsThrustN)
      ? Math.max(0, snapshot.ascent.apsThrustN)
      : 0;
    if (thrustN > 50) {
      propulsionDrive = Math.max(propulsionDrive, clamp01(Math.pow(thrustN / 15_570, 0.5)));
    }
  }
  if (snapshot.reentry && !snapshot.reentry.smJettisoned && snapshot.reentry.spsIgnited) {
    const thrustN = Number.isFinite(snapshot.reentry.spsThrustN)
      ? Math.max(0, snapshot.reentry.spsThrustN)
      : 0;
    if (thrustN > 50) {
      propulsionDrive = Math.max(propulsionDrive, clamp01(Math.pow(thrustN / 91_188, 0.5)));
    }
  }
  if (snapshot.vehicle?.dps?.ignited) {
    propulsionDrive = Math.max(propulsionDrive, clamp01(snapshot.vehicle.dps.throttleActual));
  }

  // Max-Q dynamic pressure drive (0..1)
  const launchQPa = Number.isFinite(snapshot.launch?.aero?.dynamicPressurePa)
    ? Math.max(0, snapshot.launch!.aero.dynamicPressurePa)
    : 0;
  const reentryQPa = Number.isFinite(snapshot.reentry?.dynamicPressurePa)
    ? Math.max(0, snapshot.reentry!.dynamicPressurePa)
    : 0;
  const maxQDrive = Math.max(clamp01(launchQPa / 35_000), clamp01(reentryQPa / 28_000));

  // Hypersonic reentry plasma & g-load drive (0..1)
  const plasmaDrive = clamp01(snapshot.reentry?.plasmaIntensity ?? 0);
  const gLoadRaw = Number.isFinite(snapshot.reentry?.gLoad) ? snapshot.reentry!.gLoad : 0;
  const gLoadDrive = clamp01((gLoadRaw - 1.2) / 6.0);
  const reentryDrive = Math.max(plasmaDrive, gLoadDrive * 0.85);

  // Terminal descent tension (0..1); discrete alarm/LOS/blackout states are owned by
  // disjoint reversible Layers (`program_alarm`, `lunar_los`, `comm_blackout`) so Tier-1
  // `rig.set(...)` never fights active layer composition or restoration.
  const terminalDrive =
    snapshot.phase === "ABORT"
      ? 0.75
      : snapshot.phase === "P65_AUTO_LAND" || snapshot.phase === "P66_TERMINAL"
        ? 0.55
        : 0;

  const intensity = clamp01(
    Math.max(propulsionDrive * 0.85, maxQDrive * 0.78, reentryDrive * 0.92, terminalDrive) +
      0.12 * maxQDrive * propulsionDrive
  );

  // Spaciousness (0..1) opens release & space in orbital/cislunar coasts & serene phases
  let baseSpace: number;
  switch (snapshot.phase) {
    case "TRANSLUNAR_COAST":
    case "TRANSEARTH_COAST":
      baseSpace = 1.0;
      break;
    case "P68_LANDED":
    case "SURFACE_STAY":
      baseSpace = 0.95;
      break;
    case "SPLASHDOWN":
    case "MAIN_CHUTES":
      baseSpace = 0.9;
      break;
    case "EARTH_ORBIT":
      baseSpace = 0.85;
      break;
    case "LUNAR_ORBIT":
      baseSpace = 0.8;
      break;
    case "TDE_DOCKING":
    case "LM_UNDOCKING":
    case "LM_JETTISON":
    case "ASCENT_ORBIT":
    case "DOCKED_LUNAR_ORBIT":
      baseSpace = 0.75;
      break;
    case "PRE_LAUNCH":
    case "PRE_PDI":
      baseSpace = 0.4;
      break;
    default:
      baseSpace = Math.max(0.05, 0.35 - intensity * 0.3);
      break;
  }
  const spaciousness = clamp01(baseSpace * (1 - 0.45 * propulsionDrive));

  const rigA = clampMacro(baseline.rigA + 0.18 * (intensity - 0.35) - 0.08 * spaciousness);
  const rigB = clampMacro(baseline.rigB + 0.14 * (spaciousness - 0.45) - 0.09 * intensity);
  const bassRigA = clampMacro(baseline.bassRigA + 0.16 * (intensity - 0.35) - 0.07 * spaciousness);
  const arpRigA = clampMacro(baseline.arpRigA + 0.16 * (intensity - 0.35) - 0.06 * spaciousness);

  return {
    "rig.A": rigA,
    "rig.B": rigB,
    "2/bassRig.A": bassRigA,
    "3/arpRig.A": arpRigA,
  };
}

export type RigFactory = (options: RigOptions) => Rig;

export interface PeriluneSoundEngineOptions {
  /** Optional rig factory injection for deterministic headless unit tests. */
  rigFactory?: RigFactory;
}

export interface SoundEngineState {
  muted: boolean;
  unlocked: boolean;
  musicEnabled: boolean;
  sfxEnabled: boolean;
  activeStage: SoundtrackStageId;
  activeTrackTitle: string;
  activeRigLayers: readonly string[];
}

const MUSIC_FADE_IN_SEC = 0.45;
const MUSIC_FADE_OUT_SEC = 0.35;
const ADAPTIVE_MACRO_FADE_SEC = 0.45;
const ADAPTIVE_MOD_INTERVAL_MS = 250;
const MACRO_CHANGE_THRESHOLD = 0.015;
const STAGGER_FALLBACK_MS = 8000;
const MUSIC_BASE_GAIN = 0.32;
const RADIO_DUCK_GAIN = 0.65; // About 3.7 dB below the normal music level.
// setTargetAtTime covers 95% of the change in three time constants.
const RADIO_ATTACK_SEC = 0.22;
const RADIO_HOLD_SEC = 0.45;
const RADIO_RELEASE_SEC = 0.5;
const SFX_BASE_GAIN = 0.56;

/** Pitch map for crisp retro-telemetry DSKY keypad boops (Hz). */
const DSKY_KEY_FREQ: Readonly<Record<DskyKey, number>> = {
  "0": 587.33,
  "1": 659.25,
  "2": 698.46,
  "3": 783.99,
  "4": 880.0,
  "5": 932.33,
  "6": 987.77,
  "7": 1046.5,
  "8": 1174.66,
  "9": 1318.51,
  PLUS: 739.99,
  MINUS: 622.25,
  VERB: 880.0,
  NOUN: 783.99,
  ENTR: 1174.66,
  PRO: 1046.5,
  CLR: 523.25,
  KEY_REL: 659.25,
  RSET: 493.88,
};

function createNoiseBuffer(ctx: AudioContext, durationSec: number, brown: boolean): AudioBuffer {
  const sampleCount = Math.max(1, Math.floor(ctx.sampleRate * durationSec));
  const buffer = ctx.createBuffer(1, sampleCount, ctx.sampleRate);
  const data = buffer.getChannelData(0);
  let last = 0;
  for (let i = 0; i < sampleCount; i++) {
    const white = Math.random() * 2 - 1;
    if (brown) {
      last = (last + 0.04 * white) / 1.04;
      data[i] = Math.max(-1, Math.min(1, last * 3.2));
    } else {
      data[i] = white;
    }
  }
  return buffer;
}

export class PeriluneSoundEngine {
  private radioPlaying = false;
  private readonly radio = new MissionRadio((playing) => {
    if (playing === this.radioPlaying) return;
    this.radioPlaying = playing;
    // Keep the music steady through brief gaps between speakers.
    if (playing) this.updateMusicGain(RADIO_ATTACK_SEC);
    else this.updateMusicGain(RADIO_RELEASE_SEC, RADIO_HOLD_SEC);
  });
  private ctx: AudioContext | null = null;
  private masterGain: GainNode | null = null;
  private musicGain: GainNode | null = null;
  private sfxGain: GainNode | null = null;

  // Continuous DPS / engine shudder nodes
  private dpsNoiseSrc: AudioBufferSourceNode | null = null;
  private dpsNoiseFilter: BiquadFilterNode | null = null;
  private dpsSubOsc1: OscillatorNode | null = null;
  private dpsSubOsc2: OscillatorNode | null = null;
  private dpsShudderLfo: OscillatorNode | null = null;
  private dpsShudderLfoGain: GainNode | null = null;
  private dpsGain: GainNode | null = null;
  // Continuous hypersonic reentry plasma roar nodes
  private plasmaNoiseSrc: AudioBufferSourceNode | null = null;
  private plasmaFilter: BiquadFilterNode | null = null;
  private plasmaGain: GainNode | null = null;
  private whiteNoiseBuf: AudioBuffer | null = null;

  private readonly rigFactory: RigFactory;
  private rig: Rig | null = null;
  private rigFailed = false;
  private retriedProcessor = false;
  private activeRigState: SoundtrackTrackId | null = null;
  private activeRigLayers: RigLayerId[] = [];
  private appliedRigLayers = new Set<RigLayerId>();
  private pendingStaggerBars = 0;
  private staggerGuardUntilMs = 0;
  private pendingMilestoneCue = false;
  private musicPlaying = false;
  private playSeq = 0;
  private lastAdaptiveModMs = 0;
  private lastAppliedMacros: Record<string, number> | null = null;
  private latestSnapshot: ObservatorySnapshot | null = null;

  private activeStage: SoundtrackStageId = "launch-ascent";
  private muted = false;
  private musicEnabled = true;
  private sfxEnabled = true;
  private unlocked = false;
  private disposed = false;

  public constructor(options?: PeriluneSoundEngineOptions) {
    this.rigFactory = options?.rigFactory ?? createRig;
    void this.radio.load();
  }

  // Snapshot edge detectors for procedural SFX & milestone cue triggers
  private prevStageId: MissionStageId | null = null;
  private prevPhase: GuidancePhase | null = null;
  private prevTouchdownStatus: TouchdownStatus | null = null;
  private prevLaunchStage: number | null = null;
  private prevLmDocked = false;
  private prevLmUndocked = false;
  private prevGearLocked = false;
  private prevAscentStaged = false;
  private prevAscentRadarLocked = false;
  private prevAscentDocked = false;
  private prevSmJettisoned = false;
  private prevCommBlackout = false;
  private prevDrogueDeployed = false;
  private prevMainChutesDeployed = false;
  private prevSplashedDown = false;
  private prevHandoffCount: number | null = null;
  private prevMissionElapsedSec = -1;
  private prevRadarGood = false;
  private prevContactLight = false;
  private prevAnyFootpad = false;
  private prevAlarmCount = 0;
  private prevRcsMask = 0;
  private lastRcsPuffMs = 0;
  private prevSimTime = -1;
  private prevTimeScale = 1;

  private listeners = new Set<(state: SoundEngineState) => void>();

  public subscribe(listener: (state: SoundEngineState) => void): () => void {
    this.listeners.add(listener);
    listener(this.getState());
    return () => {
      this.listeners.delete(listener);
    };
  }

  public getState(): SoundEngineState {
    return {
      muted: this.muted,
      unlocked: this.unlocked,
      musicEnabled: this.musicEnabled,
      sfxEnabled: this.sfxEnabled,
      activeStage: this.activeStage,
      activeTrackTitle: SOUNDTRACK_TRACKS[this.activeStage].title,
      activeRigLayers: [...this.activeRigLayers],
    };
  }

  private emitState(): void {
    const st = this.getState();
    for (const listener of this.listeners) {
      listener(st);
    }
  }

  /**
   * Initialize and resume the Web Audio graph. Safe to call repeatedly from
   * user click/keydown gesture handlers.
   */
  public unlock(): void {
    if (this.disposed) return;
    if (typeof window === "undefined") return;

    const AudioCtx =
      window.AudioContext ||
      (window as unknown as { webkitAudioContext?: typeof AudioContext }).webkitAudioContext;
    if (!AudioCtx) return;

    if (!this.ctx) {
      try {
        this.ctx = new AudioCtx();
        this.setupAudioGraph(this.ctx);
      } catch {
        return;
      }
    }

    if (this.ctx.state === "suspended") {
      void this.ctx
        .resume()
        .then(() => {
          if (this.disposed) return;
          this.unlocked = true;
          this.syncSoundtrackPlayback();
          this.emitState();
        })
        .catch(() => undefined);
    } else {
      const wasUnlocked = this.unlocked;
      this.unlocked = true;
      this.syncSoundtrackPlayback();
      if (!wasUnlocked) {
        this.emitState();
      }
    }
  }

  private setupAudioGraph(ctx: AudioContext): void {
    const master = ctx.createGain();
    master.gain.value = this.muted ? 0 : 1;
    master.connect(ctx.destination);

    const music = ctx.createGain();
    music.gain.value = this.musicEnabled ? MUSIC_BASE_GAIN : 0;
    music.connect(master);

    const sfx = ctx.createGain();
    sfx.gain.value = this.sfxEnabled ? SFX_BASE_GAIN : 0;
    sfx.connect(master);

    this.masterGain = master;
    void this.radio.load(ctx);
    this.musicGain = music;
    this.sfxGain = sfx;

    this.whiteNoiseBuf = createNoiseBuffer(ctx, 1.5, false);

    // Continuous DPS engine shudder: brown noise + dual low-frequency structural oscillators
    const dpsGain = ctx.createGain();
    dpsGain.gain.value = 0;
    dpsGain.connect(sfx);

    const brownBuf = createNoiseBuffer(ctx, 3.0, true);
    const noiseSrc = ctx.createBufferSource();
    noiseSrc.buffer = brownBuf;
    noiseSrc.loop = true;

    const lp = ctx.createBiquadFilter();
    lp.type = "lowpass";
    lp.frequency.value = 135;
    lp.Q.value = 1.4;

    const sub1 = ctx.createOscillator();
    sub1.type = "triangle";
    sub1.frequency.value = 34;

    const sub1Gain = ctx.createGain();
    sub1Gain.gain.value = 0.24;

    const sub2 = ctx.createOscillator();
    sub2.type = "sine";
    sub2.frequency.value = 51;

    const sub2Gain = ctx.createGain();
    sub2Gain.gain.value = 0.16;

    // Gentle hull-shudder LFO modulating filter cutoff
    const lfo = ctx.createOscillator();
    lfo.type = "sine";
    lfo.frequency.value = 7.4;

    const lfoGain = ctx.createGain();
    lfoGain.gain.value = 28;

    lfo.connect(lfoGain);
    lfoGain.connect(lp.frequency);

    noiseSrc.connect(lp);
    lp.connect(dpsGain);
    sub1.connect(sub1Gain);
    sub1Gain.connect(dpsGain);
    sub2.connect(sub2Gain);
    sub2Gain.connect(dpsGain);

    noiseSrc.start();
    sub1.start();
    sub2.start();
    lfo.start();

    this.dpsNoiseSrc = noiseSrc;
    this.dpsNoiseFilter = lp;
    this.dpsSubOsc1 = sub1;
    this.dpsSubOsc2 = sub2;
    this.dpsShudderLfo = lfo;
    this.dpsShudderLfoGain = lfoGain;
    this.dpsGain = dpsGain;

    // Continuous hypersonic reentry plasma turbulent roar (bandpass-filtered white/brown noise)
    const plasmaGain = ctx.createGain();
    plasmaGain.gain.value = 0;
    plasmaGain.connect(sfx);

    const plasmaSrc = ctx.createBufferSource();
    plasmaSrc.buffer = this.whiteNoiseBuf;
    plasmaSrc.loop = true;

    const plasmaFilter = ctx.createBiquadFilter();
    plasmaFilter.type = "bandpass";
    plasmaFilter.frequency.value = 420;
    plasmaFilter.Q.value = 0.85;

    plasmaSrc.connect(plasmaFilter);
    plasmaFilter.connect(plasmaGain);
    plasmaSrc.start();

    this.plasmaNoiseSrc = plasmaSrc;
    this.plasmaFilter = plasmaFilter;
    this.plasmaGain = plasmaGain;
  }

  private ensureRig(): Rig | null {
    if (this.disposed || this.rigFailed || !this.ctx || !this.musicGain) return null;
    if (this.rig) return this.rig;

    try {
      let running = false;
      const rig = this.rigFactory({
        document: APOLLO11_MISSION_RIG_DOCUMENT,
        context: this.ctx,
        destination: this.musicGain,
        onBar: () => this.handleRigBar(),
        onStatusChange: (nextRunning, error) => {
          const lostProcessor = running && !nextRunning && error;
          running = nextRunning;
          if (!lostProcessor || this.disposed || !this.musicPlaying) return;

          // Voltaflora has detached the dead worklet. play() builds a new one on
          // our existing context. Retry once per cue, never on every snapshot.
          this.musicPlaying = false;
          if (this.retriedProcessor) return;
          this.retriedProcessor = true;
          this.syncSoundtrackPlayback();
        },
      });
      this.rig = rig;
      this.activeRigState = null;
      this.appliedRigLayers.clear();
      this.pendingStaggerBars = 0;
      this.staggerGuardUntilMs = 0;
      this.pendingMilestoneCue = false;
      this.lastAppliedMacros = null;
      this.lastAdaptiveModMs = 0;
      return rig;
    } catch {
      this.rigFailed = true;
      this.rig = null;
      return null;
    }
  }

  private flushStaggerCompletion(): void {
    this.pendingStaggerBars = 0;
    this.staggerGuardUntilMs = 0;
    this.syncRigLayers();
    if (this.pendingMilestoneCue && this.rig && this.musicPlaying && !this.disposed) {
      this.pendingMilestoneCue = false;
      try {
        this.rig.cue("milestone_bloom");
      } catch {
        // Never allow rig cue errors to interrupt the simulation loop
      }
    }
    this.lastAppliedMacros = null;
    this.lastAdaptiveModMs = 0;
  }

  private isStaggerTransitionActive(nowMs = performance.now()): boolean {
    if (this.pendingStaggerBars <= 0) return false;
    if (nowMs >= this.staggerGuardUntilMs) {
      this.flushStaggerCompletion();
      return false;
    }
    return true;
  }

  private handleRigBar(): void {
    if (this.disposed || !this.rig || !this.musicPlaying) return;
    if (this.pendingStaggerBars <= 0) return;

    this.pendingStaggerBars -= 1;
    if (this.pendingStaggerBars > 0) return;

    this.flushStaggerCompletion();
    if (this.latestSnapshot) {
      this.applyAdaptiveModulation(this.latestSnapshot);
    }
  }

  private syncRigLayers(): void {
    if (this.disposed || !this.rig || !this.musicPlaying) return;

    const desired = new Set<RigLayerId>(this.activeRigLayers);
    let anyChanged = false;
    for (const layerId of RIG_LAYER_IDS) {
      const shouldBeActive = desired.has(layerId);
      const isApplied = this.appliedRigLayers.has(layerId);
      if (shouldBeActive === isApplied) continue;
      try {
        this.rig.layer(layerId, shouldBeActive);
        if (shouldBeActive) {
          this.appliedRigLayers.add(layerId);
        } else {
          this.appliedRigLayers.delete(layerId);
        }
        anyChanged = true;
      } catch {
        // Never allow rig layer errors to interrupt the simulation loop
      }
    }
    if (anyChanged) {
      this.lastAppliedMacros = null;
    }
  }

  private triggerMilestoneBloom(): void {
    if (this.disposed || !this.rig || !this.musicPlaying) return;
    if (this.isStaggerTransitionActive()) {
      this.pendingMilestoneCue = true;
      return;
    }
    try {
      this.rig.cue("milestone_bloom");
    } catch {
      // Never allow rig cue errors to interrupt the simulation loop
    }
  }

  private syncSoundtrackPlayback(): void {
    if (this.disposed || !this.unlocked) return;

    const shouldPlayMusic = !this.muted && this.musicEnabled;

    if (shouldPlayMusic) {
      const rig = this.ensureRig();
      if (!rig) return;

      if (!this.musicPlaying) {
        this.musicPlaying = true;
        const seq = ++this.playSeq;
        const targetState = this.activeStage;
        const handlePlayFailure = () => {
          if (this.disposed || seq !== this.playSeq) return;
          this.musicPlaying = false;
          this.pendingStaggerBars = 0;
          this.staggerGuardUntilMs = 0;
          this.pendingMilestoneCue = false;
          if (this.ctx?.state === "running" || !this.ctx?.audioWorklet) {
            this.rigFailed = true;
            if (this.rig) {
              try {
                this.rig.dispose();
              } catch {
                // Ignore teardown errors from failed AudioWorklet
              }
              this.rig = null;
            }
            this.activeRigState = null;
            this.appliedRigLayers.clear();
          }
        };
        try {
          const playResult = rig.play(targetState, { fade: MUSIC_FADE_IN_SEC });
          this.activeRigState = targetState;
          this.appliedRigLayers.clear();
          this.pendingStaggerBars = 0;
          this.staggerGuardUntilMs = 0;
          this.pendingMilestoneCue = false;
          this.lastAppliedMacros = null;
          this.lastAdaptiveModMs = 0;
          this.syncRigLayers();
          void Promise.resolve(playResult).catch(handlePlayFailure);
        } catch {
          handlePlayFailure();
          return;
        }
      } else if (this.activeRigState !== this.activeStage) {
        const nextTrack = this.activeStage;
        // Sync layer changes BEFORE rig.state(..., { keepLayers: true }) so the staggered
        // multi-bar state transition schedules LAST with updated activeLayers composed.
        this.syncRigLayers();
        this.pendingMilestoneCue = false;
        try {
          rig.state(nextTrack, { keepLayers: true });
          this.activeRigState = nextTrack;
          this.lastAppliedMacros = null;
          this.lastAdaptiveModMs = 0;
          const staggerBars = TRACK_RIG_BASELINES[nextTrack].staggerBars;
          if (staggerBars > 0) {
            this.pendingStaggerBars = staggerBars;
            this.staggerGuardUntilMs = performance.now() + STAGGER_FALLBACK_MS;
          } else {
            this.pendingStaggerBars = 0;
            this.staggerGuardUntilMs = 0;
          }
        } catch {
          // Never allow rig state errors to interrupt the simulation loop
        }
      } else if (!this.isStaggerTransitionActive()) {
        this.syncRigLayers();
      }

      if (this.latestSnapshot) {
        this.applyAdaptiveModulation(this.latestSnapshot);
      }
      return;
    }

    if (this.rig && this.musicPlaying) {
      ++this.playSeq;
      this.musicPlaying = false;
      this.pendingStaggerBars = 0;
      this.staggerGuardUntilMs = 0;
      this.pendingMilestoneCue = false;
      try {
        this.rig.stop({ fade: MUSIC_FADE_OUT_SEC });
      } catch {
        // Ignore engine stop errors during teardown
      }
    }
  }

  private applyAdaptiveModulation(snapshot: ObservatorySnapshot): void {
    if (this.disposed || !this.rig || !this.musicPlaying) return;
    if (this.activeRigState !== this.activeStage) return;

    const nowMs = performance.now();
    if (this.isStaggerTransitionActive(nowMs)) {
      return;
    }
    if (this.lastAdaptiveModMs > 0 && nowMs - this.lastAdaptiveModMs < ADAPTIVE_MOD_INTERVAL_MS) {
      return;
    }

    const macros = computeAdaptiveRigMacros(this.activeStage, snapshot);
    const prevMacros = this.lastAppliedMacros;
    let macrosChanged = prevMacros === null;
    if (!macrosChanged && prevMacros) {
      for (const [key, value] of Object.entries(macros)) {
        const prev = prevMacros[key];
        if (prev === undefined || Math.abs(value - prev) >= MACRO_CHANGE_THRESHOLD) {
          macrosChanged = true;
          break;
        }
      }
    }

    if (!macrosChanged) return;

    this.lastAdaptiveModMs = nowMs;
    try {
      this.rig.set(macros, { fade: ADAPTIVE_MACRO_FADE_SEC });
      this.lastAppliedMacros = { ...macros };
    } catch {
      // Never allow rig macro errors to interrupt the simulation loop
    }
  }

  public setMuted(muted: boolean): void {
    this.muted = muted;
    if (!muted) {
      this.unlock();
    }
    if (this.masterGain && this.ctx) {
      this.masterGain.gain.setTargetAtTime(muted ? 0 : 1, this.ctx.currentTime, 0.04);
    }
    this.syncSoundtrackPlayback();
    this.emitState();
  }

  public toggleMuted(): void {
    this.setMuted(!this.muted);
  }

  private updateMusicGain(timeConstant: number, delay = 0): void {
    if (!this.musicGain || !this.ctx || this.disposed) return;
    const level = MUSIC_BASE_GAIN * (this.radioPlaying ? RADIO_DUCK_GAIN : 1);
    const now = this.ctx.currentTime;
    const { gain } = this.musicGain;
    // A new call or a manual toggle supersedes any pending release.
    gain.cancelScheduledValues(now);
    gain.setTargetAtTime(this.musicEnabled ? level : 0, now + delay, timeConstant);
  }

  public setMusicEnabled(enabled: boolean): void {
    if (enabled && !this.musicEnabled) {
      this.rigFailed = false;
      this.retriedProcessor = false;
    }
    this.musicEnabled = enabled;
    if (enabled) {
      this.unlock();
    }
    this.updateMusicGain(0.15);
    this.syncSoundtrackPlayback();
    this.emitState();
  }

  public setSfxEnabled(enabled: boolean): void {
    this.sfxEnabled = enabled;
    if (enabled) {
      this.unlock();
    }
    if (this.sfxGain && this.ctx) {
      this.sfxGain.gain.setTargetAtTime(enabled ? SFX_BASE_GAIN : 0, this.ctx.currentTime, 0.05);
    }
    this.emitState();
  }

  /** Play crisp retro-telemetry DSKY keypad boop + relay click. */
  public playDskyKey(key: DskyKey): void {
    if (!this.canPlaySfx()) return;
    const ctx = this.ctx!;
    const out = this.sfxGain!;
    const now = ctx.currentTime;

    const baseFreq = DSKY_KEY_FREQ[key] ?? 880;
    const isRelease = key === "CLR" || key === "RSET" || key === "KEY_REL";
    const isConfirm = key === "ENTR" || key === "PRO" || key === "VERB" || key === "NOUN";

    // Crisp mechanical relay click
    this.triggerClick(ctx, out, now, 0.12);

    // Primary boop tone
    const osc = ctx.createOscillator();
    osc.type = isConfirm ? "triangle" : "sine";
    osc.frequency.setValueAtTime(baseFreq, now);
    if (isRelease) {
      osc.frequency.exponentialRampToValueAtTime(baseFreq * 0.76, now + 0.065);
    }

    const env = ctx.createGain();
    env.gain.setValueAtTime(0.0001, now);
    env.gain.linearRampToValueAtTime(0.14, now + 0.005);
    env.gain.exponentialRampToValueAtTime(0.0001, now + (isConfirm ? 0.08 : 0.055));

    osc.connect(env);
    env.connect(out);
    osc.start(now);
    osc.stop(now + 0.09);

    // Harmonic confirm ping for VERB/NOUN/ENTR/PRO
    if (isConfirm) {
      const osc2 = ctx.createOscillator();
      osc2.type = "sine";
      osc2.frequency.setValueAtTime(baseFreq * 1.5, now + 0.025);
      const env2 = ctx.createGain();
      env2.gain.setValueAtTime(0.0001, now + 0.025);
      env2.gain.linearRampToValueAtTime(0.09, now + 0.032);
      env2.gain.exponentialRampToValueAtTime(0.0001, now + 0.11);
      osc2.connect(env2);
      env2.connect(out);
      osc2.start(now + 0.025);
      osc2.stop(now + 0.12);
    }
  }

  /** Play gentle crystalline 2-note telemetry chime on Powered Descent phase transitions. */
  public playPhaseTransition(phase: GuidancePhase): void {
    if (!this.canPlaySfx()) return;
    const ctx = this.ctx!;
    const out = this.sfxGain!;
    const now = ctx.currentTime;

    const notes =
      phase === "P68_LANDED" ||
      phase === "EARTH_ORBIT" ||
      phase === "LUNAR_ORBIT" ||
      phase === "DOCKED_LUNAR_ORBIT" ||
      phase === "SPLASHDOWN"
        ? [587.33, 880.0, 1174.66]
        : phase === "ABORT"
          ? [622.25, 466.16]
          : [587.33, 880.0];

    notes.forEach((freq, idx) => {
      const t0 = now + idx * 0.085;
      const osc = ctx.createOscillator();
      osc.type = "sine";
      osc.frequency.setValueAtTime(freq, t0);

      const env = ctx.createGain();
      env.gain.setValueAtTime(0.0001, t0);
      env.gain.linearRampToValueAtTime(0.11, t0 + 0.01);
      env.gain.exponentialRampToValueAtTime(0.0001, t0 + 0.24);

      osc.connect(env);
      env.connect(out);
      osc.start(t0);
      osc.stop(t0 + 0.26);
    });
  }

  /** Play 3-step rising Doppler acquisition chirp when Landing Radar locks onto terrain. */
  public playRadarLock(): void {
    if (!this.canPlaySfx()) return;
    const ctx = this.ctx!;
    const out = this.sfxGain!;
    const now = ctx.currentTime;

    [783.99, 987.77, 1174.66].forEach((freq, i) => {
      const t0 = now + i * 0.055;
      const osc = ctx.createOscillator();
      osc.type = "triangle";
      osc.frequency.setValueAtTime(freq, t0);

      const env = ctx.createGain();
      env.gain.setValueAtTime(0.0001, t0);
      env.gain.linearRampToValueAtTime(0.085, t0 + 0.006);
      env.gain.exponentialRampToValueAtTime(0.0001, t0 + 0.075);

      osc.connect(env);
      env.connect(out);
      osc.start(t0);
      osc.stop(t0 + 0.085);
    });
  }

  /** Play authentic soft cockpit caution warble on 1202 / 1201 Executive Overflow alarms. */
  public playAlarm(code: number | null): void {
    if (!this.canPlaySfx()) return;
    const ctx = this.ctx!;
    const out = this.sfxGain!;
    const now = ctx.currentTime;

    const hi = code === 0o1201 ? 932.33 : 880.0;
    const lo = code === 0o1201 ? 698.46 : 659.25;

    const lp = ctx.createBiquadFilter();
    lp.type = "lowpass";
    lp.frequency.value = 1800;
    lp.connect(out);

    for (let i = 0; i < 3; i++) {
      const t0 = now + i * 0.14;
      const osc = ctx.createOscillator();
      osc.type = "triangle";
      osc.frequency.setValueAtTime(hi, t0);
      osc.frequency.setValueAtTime(lo, t0 + 0.06);

      const env = ctx.createGain();
      env.gain.setValueAtTime(0.0001, t0);
      env.gain.linearRampToValueAtTime(0.14, t0 + 0.008);
      env.gain.exponentialRampToValueAtTime(0.0001, t0 + 0.12);

      osc.connect(env);
      env.connect(lp);
      osc.start(t0);
      osc.stop(t0 + 0.13);
    }
  }

  /** Play bright electric confirmation ping when the 1.7 m lunar contact probe trips. */
  public playContactLight(): void {
    if (!this.canPlaySfx()) return;
    const ctx = this.ctx!;
    const out = this.sfxGain!;
    const now = ctx.currentTime;

    for (const [freq, gainPeak] of [
      [1046.5, 0.14],
      [1567.98, 0.08],
    ] as const) {
      const osc = ctx.createOscillator();
      osc.type = "sine";
      osc.frequency.setValueAtTime(freq, now);

      const env = ctx.createGain();
      env.gain.setValueAtTime(0.0001, now);
      env.gain.linearRampToValueAtTime(gainPeak, now + 0.006);
      env.gain.exponentialRampToValueAtTime(0.0001, now + 0.36);

      osc.connect(env);
      env.connect(out);
      osc.start(now);
      osc.stop(now + 0.38);
    }
  }

  /** Play crisp short cold-gas RCS thruster puff. */
  private playRcsPuff(): void {
    if (!this.canPlaySfx() || !this.whiteNoiseBuf) return;
    const ctx = this.ctx!;
    const out = this.sfxGain!;
    const now = ctx.currentTime;

    const src = ctx.createBufferSource();
    src.buffer = this.whiteNoiseBuf;

    const bp = ctx.createBiquadFilter();
    bp.type = "bandpass";
    bp.frequency.value = 1150 + Math.random() * 450;
    bp.Q.value = 1.6;

    const env = ctx.createGain();
    env.gain.setValueAtTime(0.0001, now);
    env.gain.linearRampToValueAtTime(0.07, now + 0.004);
    env.gain.exponentialRampToValueAtTime(0.0001, now + 0.055);

    src.connect(bp);
    bp.connect(env);
    env.connect(out);
    src.start(now, Math.random() * 0.6, 0.065);
  }

  /** Play crisp pyrotechnic stage-separation shudder + staging confirmation chime. */
  public playStageSeparation(newStage: number): void {
    if (!this.canPlaySfx() || !this.whiteNoiseBuf) return;
    const ctx = this.ctx!;
    const out = this.sfxGain!;
    const now = ctx.currentTime;

    // Pyrotechnic separation thump
    const thump = ctx.createOscillator();
    thump.type = "triangle";
    thump.frequency.setValueAtTime(110, now);
    thump.frequency.exponentialRampToValueAtTime(28, now + 0.24);

    const thumpEnv = ctx.createGain();
    thumpEnv.gain.setValueAtTime(0.0001, now);
    thumpEnv.gain.linearRampToValueAtTime(0.28, now + 0.006);
    thumpEnv.gain.exponentialRampToValueAtTime(0.0001, now + 0.28);

    thump.connect(thumpEnv);
    thumpEnv.connect(out);
    thump.start(now);
    thump.stop(now + 0.3);

    // Ullage / interstage separation noise burst
    const src = ctx.createBufferSource();
    src.buffer = this.whiteNoiseBuf;

    const bp = ctx.createBiquadFilter();
    bp.type = "bandpass";
    bp.frequency.setValueAtTime(620, now);
    bp.frequency.exponentialRampToValueAtTime(180, now + 0.22);
    bp.Q.value = 1.1;

    const nEnv = ctx.createGain();
    nEnv.gain.setValueAtTime(0.0001, now);
    nEnv.gain.linearRampToValueAtTime(0.22, now + 0.008);
    nEnv.gain.exponentialRampToValueAtTime(0.0001, now + 0.25);

    src.connect(bp);
    bp.connect(nEnv);
    nEnv.connect(out);
    src.start(now, 0, 0.28);

    // Clean confirmation chime (3-note orbital chord at SECO-1, 2-note staging chime otherwise)
    const notes = newStage >= 4 ? [659.25, 880.0, 1318.51] : [523.25, 783.99];
    notes.forEach((freq, idx) => {
      const t0 = now + 0.09 + idx * 0.075;
      const osc = ctx.createOscillator();
      osc.type = "sine";
      osc.frequency.setValueAtTime(freq, t0);

      const env = ctx.createGain();
      env.gain.setValueAtTime(0.0001, t0);
      env.gain.linearRampToValueAtTime(0.11, t0 + 0.008);
      env.gain.exponentialRampToValueAtTime(0.0001, t0 + 0.26);

      osc.connect(env);
      env.connect(out);
      osc.start(t0);
      osc.stop(t0 + 0.28);
    });
  }

  /** Play authentic pyrotechnic staging clunk when LM-5 Ascent Stage separates from Descent Stage. */
  public playAscentStaging(): void {
    if (!this.canPlaySfx() || !this.whiteNoiseBuf) return;
    const ctx = this.ctx!;
    const out = this.sfxGain!;
    const now = ctx.currentTime;

    // Sharp pyrotechnic interstage bolt & guillotine snap
    this.triggerClick(ctx, out, now, 0.24);

    // Damped hollow lunar-module cabin clunk
    const clunk = ctx.createOscillator();
    clunk.type = "triangle";
    clunk.frequency.setValueAtTime(145, now);
    clunk.frequency.exponentialRampToValueAtTime(42, now + 0.19);

    const clunkEnv = ctx.createGain();
    clunkEnv.gain.setValueAtTime(0.0001, now);
    clunkEnv.gain.linearRampToValueAtTime(0.24, now + 0.005);
    clunkEnv.gain.exponentialRampToValueAtTime(0.0001, now + 0.22);

    clunk.connect(clunkEnv);
    clunkEnv.connect(out);
    clunk.start(now);
    clunk.stop(now + 0.24);

    // Brief pyrotechnic shear burst
    const src = ctx.createBufferSource();
    src.buffer = this.whiteNoiseBuf;

    const bp = ctx.createBiquadFilter();
    bp.type = "bandpass";
    bp.frequency.setValueAtTime(780, now);
    bp.frequency.exponentialRampToValueAtTime(220, now + 0.16);
    bp.Q.value = 1.4;

    const nEnv = ctx.createGain();
    nEnv.gain.setValueAtTime(0.0001, now);
    nEnv.gain.linearRampToValueAtTime(0.18, now + 0.006);
    nEnv.gain.exponentialRampToValueAtTime(0.0001, now + 0.18);

    src.connect(bp);
    bp.connect(nEnv);
    nEnv.connect(out);
    src.start(now, 0, 0.2);
  }

  /** Play crisp 3-step X-band transponder lock chirp when Rendezvous Radar locks onto CSM-107 Columbia. */
  public playRendezvousRadarLock(): void {
    if (!this.canPlaySfx()) return;
    const ctx = this.ctx!;
    const out = this.sfxGain!;
    const now = ctx.currentTime;

    [880.0, 1174.66, 1396.91].forEach((freq, i) => {
      const t0 = now + i * 0.05;
      const osc = ctx.createOscillator();
      osc.type = "sine";
      osc.frequency.setValueAtTime(freq, t0);

      const env = ctx.createGain();
      env.gain.setValueAtTime(0.0001, t0);
      env.gain.linearRampToValueAtTime(0.08, t0 + 0.005);
      env.gain.exponentialRampToValueAtTime(0.0001, t0 + 0.07);

      osc.connect(env);
      env.connect(out);
      osc.start(t0);
      osc.stop(t0 + 0.08);
    });
  }

  /** Play crisp metallic probe-and-drogue capture latch chime on CSM/LM hard dock. */
  public playDockingLatch(): void {
    if (!this.canPlaySfx()) return;
    const ctx = this.ctx!;
    const out = this.sfxGain!;
    const now = ctx.currentTime;

    // Mechanical capture-latch click & metallic clunk
    this.triggerClick(ctx, out, now, 0.2);

    const clunk = ctx.createOscillator();
    clunk.type = "triangle";
    clunk.frequency.setValueAtTime(195, now);
    clunk.frequency.exponentialRampToValueAtTime(68, now + 0.14);

    const clunkEnv = ctx.createGain();
    clunkEnv.gain.setValueAtTime(0.0001, now);
    clunkEnv.gain.linearRampToValueAtTime(0.22, now + 0.005);
    clunkEnv.gain.exponentialRampToValueAtTime(0.0001, now + 0.16);

    clunk.connect(clunkEnv);
    clunkEnv.connect(out);
    clunk.start(now);
    clunk.stop(now + 0.18);

    // Bright dual-harmonic metallic ring confirming 12 capture latches locked
    [987.77, 1479.98].forEach((freq, idx) => {
      const t0 = now + 0.03 + idx * 0.045;
      const osc = ctx.createOscillator();
      osc.type = "sine";
      osc.frequency.setValueAtTime(freq, t0);

      const env = ctx.createGain();
      env.gain.setValueAtTime(0.0001, t0);
      env.gain.linearRampToValueAtTime(idx === 0 ? 0.13 : 0.09, t0 + 0.006);
      env.gain.exponentialRampToValueAtTime(0.0001, t0 + 0.34);

      osc.connect(env);
      env.connect(out);
      osc.start(t0);
      osc.stop(t0 + 0.36);
    });
  }

  /** Play subtle mechanical latch-release cue when LM-5 Eagle undocks from CSM-107 Columbia. */
  public playUndockingRelease(): void {
    if (!this.canPlaySfx()) return;
    const ctx = this.ctx!;
    const out = this.sfxGain!;
    const now = ctx.currentTime;

    this.triggerClick(ctx, out, now, 0.16);

    [880.0, 659.25].forEach((freq, idx) => {
      const t0 = now + 0.025 + idx * 0.065;
      const osc = ctx.createOscillator();
      osc.type = "sine";
      osc.frequency.setValueAtTime(freq, t0);

      const env = ctx.createGain();
      env.gain.setValueAtTime(0.0001, t0);
      env.gain.linearRampToValueAtTime(0.09, t0 + 0.008);
      env.gain.exponentialRampToValueAtTime(0.0001, t0 + 0.22);

      osc.connect(env);
      env.connect(out);
      osc.start(t0);
      osc.stop(t0 + 0.24);
    });
  }

  /** Play crisp mechanical downlock cue when LM-5 Eagle's four landing legs lock at 100%. */
  public playGearDeployLock(): void {
    if (!this.canPlaySfx()) return;
    const ctx = this.ctx!;
    const out = this.sfxGain!;
    const now = ctx.currentTime;

    this.triggerClick(ctx, out, now, 0.14);

    const clunk = ctx.createOscillator();
    clunk.type = "triangle";
    clunk.frequency.setValueAtTime(160, now);
    clunk.frequency.exponentialRampToValueAtTime(72, now + 0.1);

    const clunkEnv = ctx.createGain();
    clunkEnv.gain.setValueAtTime(0.0001, now);
    clunkEnv.gain.linearRampToValueAtTime(0.14, now + 0.005);
    clunkEnv.gain.exponentialRampToValueAtTime(0.0001, now + 0.12);

    clunk.connect(clunkEnv);
    clunkEnv.connect(out);
    clunk.start(now);
    clunk.stop(now + 0.14);

    const chime = ctx.createOscillator();
    chime.type = "sine";
    chime.frequency.setValueAtTime(1046.5, now + 0.045);

    const chimeEnv = ctx.createGain();
    chimeEnv.gain.setValueAtTime(0.0001, now + 0.045);
    chimeEnv.gain.linearRampToValueAtTime(0.085, now + 0.052);
    chimeEnv.gain.exponentialRampToValueAtTime(0.0001, now + 0.25);

    chime.connect(chimeEnv);
    chimeEnv.connect(out);
    chime.start(now + 0.045);
    chime.stop(now + 0.27);
  }

  /** Play pyrotechnic Service Module separation clunk & umbilical guillotine snap prior to EI. */
  public playSmJettison(): void {
    if (!this.canPlaySfx() || !this.whiteNoiseBuf) return;
    const ctx = this.ctx!;
    const out = this.sfxGain!;
    const now = ctx.currentTime;

    this.triggerClick(ctx, out, now, 0.26);

    const clunk = ctx.createOscillator();
    clunk.type = "triangle";
    clunk.frequency.setValueAtTime(132, now);
    clunk.frequency.exponentialRampToValueAtTime(34, now + 0.24);

    const clunkEnv = ctx.createGain();
    clunkEnv.gain.setValueAtTime(0.0001, now);
    clunkEnv.gain.linearRampToValueAtTime(0.28, now + 0.006);
    clunkEnv.gain.exponentialRampToValueAtTime(0.0001, now + 0.28);

    clunk.connect(clunkEnv);
    clunkEnv.connect(out);
    clunk.start(now);
    clunk.stop(now + 0.3);

    const src = ctx.createBufferSource();
    src.buffer = this.whiteNoiseBuf;

    const bp = ctx.createBiquadFilter();
    bp.type = "bandpass";
    bp.frequency.setValueAtTime(680, now);
    bp.frequency.exponentialRampToValueAtTime(190, now + 0.2);
    bp.Q.value = 1.2;

    const nEnv = ctx.createGain();
    nEnv.gain.setValueAtTime(0.0001, now);
    nEnv.gain.linearRampToValueAtTime(0.2, now + 0.008);
    nEnv.gain.exponentialRampToValueAtTime(0.0001, now + 0.22);

    src.connect(bp);
    bp.connect(nEnv);
    nEnv.connect(out);
    src.start(now, 0, 0.25);
  }

  /** Play S-band RF static burst and carrier-drop cut entering plasma communications blackout. */
  public playCommBlackoutStart(): void {
    if (!this.canPlaySfx() || !this.whiteNoiseBuf) return;
    const ctx = this.ctx!;
    const out = this.sfxGain!;
    const now = ctx.currentTime;

    const src = ctx.createBufferSource();
    src.buffer = this.whiteNoiseBuf;

    const bp = ctx.createBiquadFilter();
    bp.type = "bandpass";
    bp.frequency.setValueAtTime(2200, now);
    bp.frequency.exponentialRampToValueAtTime(650, now + 0.28);
    bp.Q.value = 1.5;

    const nEnv = ctx.createGain();
    nEnv.gain.setValueAtTime(0.0001, now);
    nEnv.gain.linearRampToValueAtTime(0.18, now + 0.015);
    nEnv.gain.exponentialRampToValueAtTime(0.0001, now + 0.32);

    src.connect(bp);
    bp.connect(nEnv);
    nEnv.connect(out);
    src.start(now, 0, 0.34);

    // Falling S-band carrier drop tone
    const carrier = ctx.createOscillator();
    carrier.type = "sine";
    carrier.frequency.setValueAtTime(1020, now);
    carrier.frequency.exponentialRampToValueAtTime(340, now + 0.22);

    const cEnv = ctx.createGain();
    cEnv.gain.setValueAtTime(0.0001, now);
    cEnv.gain.linearRampToValueAtTime(0.08, now + 0.01);
    cEnv.gain.exponentialRampToValueAtTime(0.0001, now + 0.24);

    carrier.connect(cEnv);
    cEnv.connect(out);
    carrier.start(now);
    carrier.stop(now + 0.26);
  }

  /** Play crisp S-band acquisition-of-signal chime exiting plasma communications blackout. */
  public playCommBlackoutEnd(): void {
    if (!this.canPlaySfx()) return;
    const ctx = this.ctx!;
    const out = this.sfxGain!;
    const now = ctx.currentTime;

    [659.25, 987.77, 1318.51].forEach((freq, i) => {
      const t0 = now + i * 0.06;
      const osc = ctx.createOscillator();
      osc.type = "sine";
      osc.frequency.setValueAtTime(freq, t0);

      const env = ctx.createGain();
      env.gain.setValueAtTime(0.0001, t0);
      env.gain.linearRampToValueAtTime(0.1, t0 + 0.008);
      env.gain.exponentialRampToValueAtTime(0.0001, t0 + 0.22);

      osc.connect(env);
      env.connect(out);
      osc.start(t0);
      osc.stop(t0 + 0.24);
    });
  }

  /** Play drogue parachute mortar thump and supersonic-to-subsonic ribbon canopy inflation. */
  public playDrogueDeploy(): void {
    if (!this.canPlaySfx() || !this.whiteNoiseBuf) return;
    const ctx = this.ctx!;
    const out = this.sfxGain!;
    const now = ctx.currentTime;

    // Mortar charge thump
    const thump = ctx.createOscillator();
    thump.type = "triangle";
    thump.frequency.setValueAtTime(125, now);
    thump.frequency.exponentialRampToValueAtTime(38, now + 0.16);

    const tEnv = ctx.createGain();
    tEnv.gain.setValueAtTime(0.0001, now);
    tEnv.gain.linearRampToValueAtTime(0.24, now + 0.005);
    tEnv.gain.exponentialRampToValueAtTime(0.0001, now + 0.18);

    thump.connect(tEnv);
    tEnv.connect(out);
    thump.start(now);
    thump.stop(now + 0.2);

    // Drogue canopy billow whoosh
    const src = ctx.createBufferSource();
    src.buffer = this.whiteNoiseBuf;

    const lp = ctx.createBiquadFilter();
    lp.type = "lowpass";
    lp.frequency.setValueAtTime(920, now + 0.03);
    lp.frequency.exponentialRampToValueAtTime(240, now + 0.36);

    const nEnv = ctx.createGain();
    nEnv.gain.setValueAtTime(0.0001, now + 0.03);
    nEnv.gain.linearRampToValueAtTime(0.18, now + 0.08);
    nEnv.gain.exponentialRampToValueAtTime(0.0001, now + 0.38);

    src.connect(lp);
    lp.connect(nEnv);
    nEnv.connect(out);
    src.start(now + 0.03, 0, 0.38);
  }

  /** Play 3× Ringsail main parachute reefing/opening snap and billow. */
  public playMainChutesDeploy(): void {
    if (!this.canPlaySfx() || !this.whiteNoiseBuf) return;
    const ctx = this.ctx!;
    const out = this.sfxGain!;
    const now = ctx.currentTime;

    // Crisp reefing line snap + deep canopy opening thump
    this.triggerClick(ctx, out, now, 0.22);

    const snap = ctx.createOscillator();
    snap.type = "triangle";
    snap.frequency.setValueAtTime(160, now + 0.02);
    snap.frequency.exponentialRampToValueAtTime(48, now + 0.22);

    const sEnv = ctx.createGain();
    sEnv.gain.setValueAtTime(0.0001, now + 0.02);
    sEnv.gain.linearRampToValueAtTime(0.22, now + 0.03);
    sEnv.gain.exponentialRampToValueAtTime(0.0001, now + 0.24);

    snap.connect(sEnv);
    sEnv.connect(out);
    snap.start(now + 0.02);
    snap.stop(now + 0.26);

    const src = ctx.createBufferSource();
    src.buffer = this.whiteNoiseBuf;

    const lp = ctx.createBiquadFilter();
    lp.type = "lowpass";
    lp.frequency.setValueAtTime(1100, now + 0.02);
    lp.frequency.exponentialRampToValueAtTime(210, now + 0.45);

    const nEnv = ctx.createGain();
    nEnv.gain.setValueAtTime(0.0001, now + 0.02);
    nEnv.gain.linearRampToValueAtTime(0.22, now + 0.09);
    nEnv.gain.exponentialRampToValueAtTime(0.0001, now + 0.48);

    src.connect(lp);
    lp.connect(nEnv);
    nEnv.connect(out);
    src.start(now + 0.02, 0, 0.48);
  }

  /** Play Pacific Ocean water impact splash + triumphant Apollo 11 recovery chord. */
  public playSplashdown(): void {
    if (!this.canPlaySfx() || !this.whiteNoiseBuf) return;
    const ctx = this.ctx!;
    const out = this.sfxGain!;
    const now = ctx.currentTime;

    // Low water-hull impact thump
    const thump = ctx.createOscillator();
    thump.type = "triangle";
    thump.frequency.setValueAtTime(92, now);
    thump.frequency.exponentialRampToValueAtTime(26, now + 0.34);

    const tEnv = ctx.createGain();
    tEnv.gain.setValueAtTime(0.0001, now);
    tEnv.gain.linearRampToValueAtTime(0.3, now + 0.01);
    tEnv.gain.exponentialRampToValueAtTime(0.0001, now + 0.38);

    thump.connect(tEnv);
    tEnv.connect(out);
    thump.start(now);
    thump.stop(now + 0.4);

    // Pacific splash spray burst
    const src = ctx.createBufferSource();
    src.buffer = this.whiteNoiseBuf;

    const bp = ctx.createBiquadFilter();
    bp.type = "bandpass";
    bp.frequency.setValueAtTime(1400, now);
    bp.frequency.exponentialRampToValueAtTime(320, now + 0.75);
    bp.Q.value = 0.7;

    const nEnv = ctx.createGain();
    nEnv.gain.setValueAtTime(0.0001, now);
    nEnv.gain.linearRampToValueAtTime(0.26, now + 0.025);
    nEnv.gain.exponentialRampToValueAtTime(0.0001, now + 0.8);

    src.connect(bp);
    bp.connect(nEnv);
    nEnv.connect(out);
    src.start(now, 0, 0.85);

    // Warm triumphant major recovery chord (D major: D5, F#5, A5, D6)
    [587.33, 739.99, 880.0, 1174.66].forEach((freq, idx) => {
      const t0 = now + 0.16 + idx * 0.07;
      const osc = ctx.createOscillator();
      osc.type = "sine";
      osc.frequency.setValueAtTime(freq, t0);

      const env = ctx.createGain();
      env.gain.setValueAtTime(0.0001, t0);
      env.gain.linearRampToValueAtTime(0.11, t0 + 0.018);
      env.gain.exponentialRampToValueAtTime(0.0001, t0 + 0.72);

      osc.connect(env);
      env.connect(out);
      osc.start(t0);
      osc.stop(t0 + 0.76);
    });
  }

  /** Play low-frequency metallic strut & regolith touchdown shudder. */
  private playTouchdownShudder(impactSpeedMps: number): void {
    if (!this.canPlaySfx() || !this.whiteNoiseBuf) return;
    const ctx = this.ctx!;
    const out = this.sfxGain!;
    const now = ctx.currentTime;
    const intensity = Math.max(0.35, Math.min(1.0, Math.abs(impactSpeedMps) / 3.0));

    // Damped sub-bass metallic thump
    const osc = ctx.createOscillator();
    osc.type = "triangle";
    osc.frequency.setValueAtTime(86, now);
    osc.frequency.exponentialRampToValueAtTime(30, now + 0.32);

    const oscEnv = ctx.createGain();
    oscEnv.gain.setValueAtTime(0.0001, now);
    oscEnv.gain.linearRampToValueAtTime(0.32 * intensity, now + 0.008);
    oscEnv.gain.exponentialRampToValueAtTime(0.0001, now + 0.38);

    osc.connect(oscEnv);
    oscEnv.connect(out);
    osc.start(now);
    osc.stop(now + 0.4);

    // Honeycomb strut & regolith crunch shudder
    const src = ctx.createBufferSource();
    src.buffer = this.whiteNoiseBuf;

    const lp = ctx.createBiquadFilter();
    lp.type = "lowpass";
    lp.frequency.setValueAtTime(380, now);
    lp.frequency.exponentialRampToValueAtTime(95, now + 0.28);

    const nEnv = ctx.createGain();
    nEnv.gain.setValueAtTime(0.0001, now);
    nEnv.gain.linearRampToValueAtTime(0.24 * intensity, now + 0.01);
    nEnv.gain.exponentialRampToValueAtTime(0.0001, now + 0.32);

    src.connect(lp);
    lp.connect(nEnv);
    nEnv.connect(out);
    src.start(now, 0, 0.35);
  }

  private triggerClick(ctx: AudioContext, out: AudioNode, now: number, level: number): void {
    if (!this.whiteNoiseBuf) return;
    const src = ctx.createBufferSource();
    src.buffer = this.whiteNoiseBuf;

    const hp = ctx.createBiquadFilter();
    hp.type = "bandpass";
    hp.frequency.value = 2600;
    hp.Q.value = 2.2;

    const env = ctx.createGain();
    env.gain.setValueAtTime(level, now);
    env.gain.exponentialRampToValueAtTime(0.0001, now + 0.008);

    src.connect(hp);
    hp.connect(env);
    env.connect(out);
    src.start(now, 0, 0.012);
  }

  private canPlaySfx(): boolean {
    return (
      !this.disposed &&
      !this.muted &&
      this.sfxEnabled &&
      this.unlocked &&
      this.ctx !== null &&
      this.sfxGain !== null
    );
  }

  /**
   * Drive continuous shudders, event-triggered boops/beeps, and stage-reactive
   * soundtrack crossfades from each incoming `ObservatorySnapshot`.
   */
  public updateFromSnapshot(snapshot: ObservatorySnapshot, loaded = false): CrewTapeEvent | null {
    if (this.disposed) return null;

    // Detect scenario reset, preset jump, or manual stage switch to reset edge trackers cleanly.
    // Continuous mission leg handoffs (`handoffCount` incrementing, or same-frame
    // POWERED_DESCENT P68_LANDED -> LUNAR_ASCENT_RENDEZVOUS SURFACE_STAY) are NOT resets,
    // so audio crossfades smoothly across LAUNCH -> CISLUNAR -> DESCENT -> ASCENT without glitches.
    const launchStage = snapshot.launch?.activeStage ?? null;
    const lmDocked = Boolean(snapshot.cislunar?.lmDocked);
    const ascentStaged = Boolean(snapshot.ascent?.staged);
    const ascentRadarLocked = Boolean(snapshot.ascent?.radarLocked);
    const ascentDocked = Boolean(snapshot.ascent?.docked);
    const smJettisoned = Boolean(snapshot.reentry?.smJettisoned);
    const commBlackout = Boolean(snapshot.reentry?.commBlackout);
    const drogueDeployed = Boolean(snapshot.reentry?.drogueDeployed);
    const mainChutesDeployed = Boolean(snapshot.reentry?.mainChutesDeployed);
    const splashedDown = Boolean(snapshot.reentry?.splashedDown);
    const mission = snapshot.mission ?? null;
    const lmUndocked = Boolean(mission?.propellants.lmUndocked);
    const gearLocked = (mission?.propellants.lmGearDeployFrac ?? 0) >= 0.999;
    const handoffCount = mission?.handoffCount ?? null;
    const stageId: MissionStageId =
      snapshot.stage?.id ??
      (launchStage !== null
        ? "LAUNCH_TLI"
        : snapshot.cislunar
          ? "CISLUNAR_LOI"
          : snapshot.ascent
            ? "LUNAR_ASCENT_RENDEZVOUS"
            : snapshot.reentry
              ? "TEI_REENTRY_SPLASHDOWN"
              : "POWERED_DESCENT");
    const safeTimeScale =
      Number.isFinite(snapshot.timeScale) && snapshot.timeScale > 0 ? snapshot.timeScale : 1;
    const effectiveScale = Math.max(safeTimeScale, this.prevTimeScale);
    const maxContinuousStepSec = Math.max(5, Math.min(2048, effectiveScale * 0.5));
    const useMissionClock =
      mission !== null &&
      Number.isFinite(mission.missionElapsedSec) &&
      this.prevMissionElapsedSec >= 0;
    const clockNow = useMissionClock ? mission.missionElapsedSec : snapshot.simTimeSec;
    const clockPrev = useMissionClock ? this.prevMissionElapsedSec : this.prevSimTime;
    const clockMonotonicInStep =
      clockNow >= clockPrev - 0.5 && clockNow - clockPrev <= maxContinuousStepSec;
    // Cap same-handoffCount fallback steps at 150 s (>2x a single 4096x frame, while rejecting
    // manual ~900 s preset jumps such as SM_JETTISON -> ENTRY_INTERFACE at 4096x warp).
    const sameCountFallbackMaxStepSec = Math.min(maxContinuousStepSec, 150);
    const sameCountClockMonotonic =
      useMissionClock &&
      clockNow >= clockPrev - 0.5 &&
      clockNow - clockPrev <= sameCountFallbackMaxStepSec;
    const handoffNonDecreasing =
      handoffCount === null ||
      this.prevHandoffCount === null ||
      handoffCount >= this.prevHandoffCount;
    const continuousSurfaceAscentHandoff =
      mission !== null &&
      useMissionClock &&
      handoffCount !== null &&
      this.prevHandoffCount !== null &&
      handoffCount >= this.prevHandoffCount &&
      clockMonotonicInStep &&
      this.prevStageId === "POWERED_DESCENT" &&
      stageId === "LUNAR_ASCENT_RENDEZVOUS" &&
      this.prevPhase === "P68_LANDED" &&
      (snapshot.phase === "SURFACE_STAY" || snapshot.phase === "ASCENT_BURN");
    const continuousDockedTeiHandoff =
      handoffNonDecreasing &&
      sameCountClockMonotonic &&
      this.prevStageId === "LUNAR_ASCENT_RENDEZVOUS" &&
      stageId === "TEI_REENTRY_SPLASHDOWN" &&
      this.prevPhase === "DOCKED_LUNAR_ORBIT" &&
      (snapshot.phase === "LM_JETTISON" || snapshot.phase === "TEI_BURN");
    const continuousSmEiHandoff =
      handoffNonDecreasing &&
      sameCountClockMonotonic &&
      this.prevStageId === "TEI_REENTRY_SPLASHDOWN" &&
      stageId === "TEI_REENTRY_SPLASHDOWN" &&
      this.prevPhase === "SM_JETTISON" &&
      (snapshot.phase === "ENTRY_INTERFACE" || snapshot.phase === "ENTRY_PLASMA");
    const continuousHandoff =
      (handoffCount !== null &&
        this.prevHandoffCount !== null &&
        handoffCount > this.prevHandoffCount &&
        (!useMissionClock || clockNow >= clockPrev - 0.5)) ||
      continuousSurfaceAscentHandoff ||
      continuousDockedTeiHandoff ||
      continuousSmEiHandoff;
    const handoffReset =
      handoffCount !== null &&
      this.prevHandoffCount !== null &&
      handoffCount < this.prevHandoffCount;
    const stageChanged =
      this.prevStageId !== null && stageId !== this.prevStageId && !continuousHandoff;
    const smEiPresetJump =
      this.prevStageId === "TEI_REENTRY_SPLASHDOWN" &&
      stageId === "TEI_REENTRY_SPLASHDOWN" &&
      this.prevPhase === "SM_JETTISON" &&
      (snapshot.phase === "ENTRY_INTERFACE" || snapshot.phase === "ENTRY_PLASMA") &&
      !continuousHandoff &&
      Math.abs(clockNow - clockPrev) > sameCountFallbackMaxStepSec;
    const simTimeRewound = this.prevSimTime >= 0 && snapshot.simTimeSec < this.prevSimTime - 0.5;
    const timeJumped =
      this.prevPhase !== null &&
      !continuousHandoff &&
      (clockPrev > clockNow + 0.5 ||
        Math.abs(clockNow - clockPrev) > maxContinuousStepSec ||
        smEiPresetJump ||
        simTimeRewound);
    const isReset = loaded || this.prevPhase === null || stageChanged || timeJumped || handoffReset;
    this.prevSimTime = snapshot.simTimeSec;
    this.prevMissionElapsedSec =
      mission !== null && Number.isFinite(mission.missionElapsedSec)
        ? mission.missionElapsedSec
        : -1;

    // 1. Update active rig state, reversible telemetry layers, milestone blooms, and Tier-1 macros
    const caption = this.radio.update(
      isReset ? null : this.latestSnapshot,
      snapshot,
      this.ctx?.currentTime ?? performance.now() / 1000,
      this.masterGain
    );
    this.latestSnapshot = snapshot;
    const desiredStage = selectTrackForSnapshot(snapshot);
    const desiredLayers = computeActiveRigLayers(snapshot);
    const stageTrackChanged = desiredStage !== this.activeStage;
    const layersChanged =
      desiredLayers.length !== this.activeRigLayers.length ||
      desiredLayers.some((id, idx) => id !== this.activeRigLayers[idx]);

    if (stageTrackChanged) {
      this.activeStage = desiredStage;
      this.retriedProcessor = false;
    }
    if (layersChanged) {
      this.activeRigLayers = [...desiredLayers];
    }

    if (stageTrackChanged || layersChanged) {
      this.syncSoundtrackPlayback();
      this.emitState();
    } else {
      this.applyAdaptiveModulation(snapshot);
    }

    // Trigger luminous `milestone_bloom` cue once on major positive mission milestones
    const touchdownStatus = snapshot.vehicle?.touchdownStatus ?? null;
    if (!isReset && !snapshot.paused) {
      const enteredMilestonePhase =
        this.prevPhase !== snapshot.phase &&
        (snapshot.phase === "EARTH_ORBIT" ||
          snapshot.phase === "LUNAR_ORBIT" ||
          snapshot.phase === "P68_LANDED" ||
          snapshot.phase === "DOCKED_LUNAR_ORBIT" ||
          snapshot.phase === "SPLASHDOWN");
      const enteredNominalTouchdown =
        touchdownStatus === "LANDED_NOMINAL" &&
        this.prevTouchdownStatus !== "LANDED_NOMINAL" &&
        this.prevPhase !== "P68_LANDED";
      if (enteredMilestonePhase || enteredNominalTouchdown) {
        this.triggerMilestoneBloom();
      }
    }

    // 2. Continuous main engine shudder (Saturn V F-1/J-2 + Max-Q, Cislunar J-2/SPS, or LM DPS)
    if (this.ctx && this.dpsGain && this.dpsNoiseFilter && this.dpsShudderLfoGain) {
      const now = this.ctx.currentTime;
      if (snapshot.launch) {
        const launch = snapshot.launch;
        if (snapshot.paused) {
          this.dpsGain.gain.setTargetAtTime(0, now, 0.06);
        } else {
          // Guard telemetry inputs so Web Audio AudioParam targets are always finite
          const safeThrustN = Number.isFinite(launch.engineThrustN)
            ? Math.max(0, launch.engineThrustN)
            : 0;
          const safeQPa = Number.isFinite(launch.aero.dynamicPressurePa)
            ? Math.max(0, launch.aero.dynamicPressurePa)
            : 0;
          // Normalize thrust drive: deep thunderous roar for S-IC 5xF-1 (~34 MN), smoother for J-2
          const thrustFactor =
            safeThrustN > 500 ? Math.min(1, Math.pow(safeThrustN / 34_000_000, 0.42)) : 0;
          const qFactor = Math.max(0, Math.min(1, safeQPa / 35_000));
          const combinedDrive = Math.min(1, thrustFactor * 0.85 + qFactor * 0.25);

          const targetGain = combinedDrive > 0.01 ? 0.04 + 0.3 * Math.pow(combinedDrive, 0.85) : 0;
          const targetCutoff = 85 + 210 * thrustFactor + 140 * qFactor;
          const targetLfoDepth = 12 + 42 * thrustFactor + 36 * qFactor;
          const subFreq = launch.activeStage === 1 ? 26 : 36;

          this.dpsGain.gain.setTargetAtTime(targetGain, now, 0.07);
          this.dpsNoiseFilter.frequency.setTargetAtTime(targetCutoff, now, 0.08);
          this.dpsShudderLfoGain.gain.setTargetAtTime(targetLfoDepth, now, 0.1);
          this.dpsSubOsc1?.frequency.setTargetAtTime(subFreq, now, 0.12);
        }
      } else if (
        snapshot.cislunar &&
        !(
          snapshot.phase === "DOI_BURN" &&
          !snapshot.cislunar.engineIgnited &&
          snapshot.vehicle.dps.ignited
        )
      ) {
        const cislunar = snapshot.cislunar;
        if (snapshot.paused) {
          this.dpsGain.gain.setTargetAtTime(0, now, 0.06);
        } else {
          const safeThrustN = Number.isFinite(cislunar.engineThrustN)
            ? Math.max(0, cislunar.engineThrustN)
            : 0;
          const burning = Boolean(cislunar.engineIgnited) && safeThrustN > 50;
          if (!burning) {
            this.dpsGain.gain.setTargetAtTime(0, now, 0.07);
          } else if (cislunar.activeEngine === "J2_TLI") {
            // Deep cryogenic J-2 vacuum TLI roar (~1.02 MN)
            const drive = Math.min(1, Math.pow(safeThrustN / SIVB_TLI_SPEC.thrustVacN, 0.5));
            this.dpsGain.gain.setTargetAtTime(0.05 + 0.24 * drive, now, 0.07);
            this.dpsNoiseFilter.frequency.setTargetAtTime(90 + 185 * drive, now, 0.08);
            this.dpsShudderLfoGain.gain.setTargetAtTime(14 + 34 * drive, now, 0.1);
            this.dpsSubOsc1?.frequency.setTargetAtTime(32, now, 0.12);
          } else {
            // Smooth hypergolic AJ10-137 SPS vacuum hum (~91.2 kN)
            const drive = Math.min(1, Math.pow(safeThrustN / 91_188, 0.5));
            this.dpsGain.gain.setTargetAtTime(0.04 + 0.17 * drive, now, 0.07);
            this.dpsNoiseFilter.frequency.setTargetAtTime(105 + 125 * drive, now, 0.08);
            this.dpsShudderLfoGain.gain.setTargetAtTime(8 + 18 * drive, now, 0.1);
            this.dpsSubOsc1?.frequency.setTargetAtTime(42, now, 0.12);
          }
        }
      } else if (snapshot.ascent) {
        const ascent = snapshot.ascent;
        const safeThrustN = Number.isFinite(ascent.apsThrustN) ? Math.max(0, ascent.apsThrustN) : 0;
        const apsBurning = !snapshot.paused && Boolean(ascent.apsIgnited) && safeThrustN > 50;
        if (!apsBurning) {
          this.dpsGain.gain.setTargetAtTime(0, now, 0.06);
        } else {
          // Fixed 15.57 kN RS-18 hypergolic Ascent Engine rumble (non-throttleable)
          const drive = Math.min(1, Math.pow(safeThrustN / 15_570, 0.5));
          this.dpsGain.gain.setTargetAtTime(0.05 + 0.19 * drive, now, 0.06);
          this.dpsNoiseFilter.frequency.setTargetAtTime(110 + 115 * drive, now, 0.07);
          this.dpsShudderLfoGain.gain.setTargetAtTime(12 + 20 * drive, now, 0.09);
          this.dpsSubOsc1?.frequency.setTargetAtTime(44, now, 0.1);
        }
      } else if (snapshot.reentry) {
        const reentry = snapshot.reentry;
        const safeThrustN = Number.isFinite(reentry.spsThrustN)
          ? Math.max(0, reentry.spsThrustN)
          : 0;
        const spsBurning =
          !snapshot.paused &&
          !reentry.smJettisoned &&
          Boolean(reentry.spsIgnited) &&
          safeThrustN > 50;
        if (!spsBurning) {
          this.dpsGain.gain.setTargetAtTime(0, now, 0.07);
        } else {
          // Smooth hypergolic AJ10-137 SPS vacuum hum (~91.2 kN) during TEI / MCC-5
          const drive = Math.min(1, Math.pow(safeThrustN / 91_188, 0.5));
          this.dpsGain.gain.setTargetAtTime(0.04 + 0.17 * drive, now, 0.07);
          this.dpsNoiseFilter.frequency.setTargetAtTime(105 + 125 * drive, now, 0.08);
          this.dpsShudderLfoGain.gain.setTargetAtTime(8 + 18 * drive, now, 0.1);
          this.dpsSubOsc1?.frequency.setTargetAtTime(42, now, 0.12);
        }
      } else {
        const throttle =
          !snapshot.paused && snapshot.vehicle.dps.ignited
            ? Math.max(0, Math.min(1, snapshot.vehicle.dps.throttleActual))
            : 0;
        const sloshMag = Math.hypot(
          snapshot.vehicle.propellant.sloshAngleRad[0],
          snapshot.vehicle.propellant.sloshAngleRad[1]
        );
        const targetGain = throttle > 0.01 ? 0.05 + 0.24 * Math.pow(throttle, 0.85) : 0;
        const targetCutoff = 95 + 165 * throttle + Math.min(45, sloshMag * 280);
        const targetLfoDepth = 14 + 34 * throttle + Math.min(24, sloshMag * 200);

        this.dpsGain.gain.setTargetAtTime(targetGain, now, 0.07);
        this.dpsNoiseFilter.frequency.setTargetAtTime(targetCutoff, now, 0.08);
        this.dpsShudderLfoGain.gain.setTargetAtTime(targetLfoDepth, now, 0.1);
        this.dpsSubOsc1?.frequency.setTargetAtTime(34, now, 0.12);
      }
    }

    // 2b. Continuous hypersonic atmospheric entry plasma roar (Stage 5)
    if (this.ctx && this.plasmaGain && this.plasmaFilter) {
      const now = this.ctx.currentTime;
      if (snapshot.reentry && !snapshot.paused && !snapshot.reentry.splashedDown) {
        const safePlasma = Number.isFinite(snapshot.reentry.plasmaIntensity)
          ? Math.max(0, Math.min(1, snapshot.reentry.plasmaIntensity))
          : 0;
        const safeQPa = Number.isFinite(snapshot.reentry.dynamicPressurePa)
          ? Math.max(0, snapshot.reentry.dynamicPressurePa)
          : 0;
        const qFactor = Math.min(1, safeQPa / 28_000);
        const plasmaDrive = Math.min(1, Math.max(safePlasma, qFactor * 0.75));
        if (plasmaDrive > 0.015) {
          const targetGain = 0.03 + 0.28 * Math.pow(plasmaDrive, 0.85);
          const targetFreq = 260 + 620 * safePlasma + 240 * qFactor;
          this.plasmaGain.gain.setTargetAtTime(targetGain, now, 0.09);
          this.plasmaFilter.frequency.setTargetAtTime(targetFreq, now, 0.1);
        } else {
          this.plasmaGain.gain.setTargetAtTime(0, now, 0.1);
        }
      } else {
        this.plasmaGain.gain.setTargetAtTime(0, now, 0.08);
      }
    }

    // Build RCS firing bitmask
    let rcsMask = 0;
    for (let i = 0; i < snapshot.vehicle.rcsJets.length; i++) {
      if (snapshot.vehicle.rcsJets[i].firing) {
        rcsMask |= 1 << i;
      }
    }
    const anyFootpad = snapshot.vehicle.legs.some((leg) => leg.footpadContact);

    if (!isReset && !snapshot.paused) {
      // Saturn V stage separation shudder + chime
      if (
        launchStage !== null &&
        this.prevLaunchStage !== null &&
        launchStage > this.prevLaunchStage
      ) {
        this.playStageSeparation(launchStage);
      } else if (this.prevPhase !== snapshot.phase) {
        // Phase transition chime
        this.playPhaseTransition(snapshot.phase);
      }

      // CSM/LM probe-and-drogue hard-dock capture latch chime (TD&E or Lunar Orbit)
      if ((lmDocked && !this.prevLmDocked) || (ascentDocked && !this.prevAscentDocked)) {
        this.playDockingLatch();
      }

      // Stage 4 LM-5 Ascent Stage pyrotechnic staging clunk
      if (ascentStaged && !this.prevAscentStaged) {
        this.playAscentStaging();
      }

      // Stage 4 LM Rendezvous Radar lock chirp on CSM-107 Columbia
      if (ascentRadarLocked && !this.prevAscentRadarLocked) {
        this.playRendezvousRadarLock();
      }

      // Lunar-orbit LM-5 Eagle undocking latch-release cue
      if (lmUndocked && !this.prevLmUndocked) {
        this.playUndockingRelease();
      }

      // LM-5 Eagle 4-leg landing gear downlock cue
      if (gearLocked && !this.prevGearLocked) {
        this.playGearDeployLock();
      }

      // Stage 5 Service Module jettison pyrotechnic clunk
      if (smJettisoned && !this.prevSmJettisoned) {
        this.playSmJettison();
      }

      // Stage 5 S-band plasma communications blackout static cut & recovery acquisition chime
      if (commBlackout && !this.prevCommBlackout) {
        this.playCommBlackoutStart();
      } else if (!commBlackout && this.prevCommBlackout) {
        this.playCommBlackoutEnd();
      }

      // Stage 5 Earth Landing System drogue mortar thump & main Ringsail opening snap
      if (drogueDeployed && !this.prevDrogueDeployed) {
        this.playDrogueDeploy();
      }
      if (mainChutesDeployed && !this.prevMainChutesDeployed) {
        this.playMainChutesDeploy();
      }

      // Stage 5 Pacific Ocean splashdown splash + triumphant recovery chord
      if (splashedDown && !this.prevSplashedDown) {
        this.playSplashdown();
      }

      // Landing Radar acquisition chime
      if (snapshot.vehicle.radar.dataGood && !this.prevRadarGood) {
        this.playRadarLock();
      }

      // 1202 / 1201 Executive Overflow caution warble
      if (snapshot.agc.dsky.alarmCount > this.prevAlarmCount) {
        this.playAlarm(snapshot.agc.dsky.alarmCode);
      }

      // Blue CONTACT LIGHT electric ping
      if (snapshot.vehicle.contactLight && !this.prevContactLight) {
        this.playContactLight();
      }

      // Touchdown honeycomb-strut shudder
      if (anyFootpad && !this.prevAnyFootpad) {
        this.playTouchdownShudder(
          snapshot.vehicle.touchdownVerticalSpeedMps ?? snapshot.vehicle.verticalSpeedMps
        );
      }

      // Rising-edge RCS cold-gas puffs (rate-limited so rapid limit-cycles stay subtle)
      const newlyFiring = rcsMask & ~this.prevRcsMask;
      if (newlyFiring !== 0) {
        const nowMs = performance.now();
        if (nowMs - this.lastRcsPuffMs >= 85) {
          this.lastRcsPuffMs = nowMs;
          this.playRcsPuff();
        }
      }
    }

    this.prevStageId = stageId;
    this.prevPhase = snapshot.phase;
    this.prevTouchdownStatus = touchdownStatus;
    this.prevLaunchStage = launchStage;
    this.prevLmDocked = lmDocked;
    this.prevLmUndocked = lmUndocked;
    this.prevGearLocked = gearLocked;
    this.prevAscentStaged = ascentStaged;
    this.prevAscentRadarLocked = ascentRadarLocked;
    this.prevAscentDocked = ascentDocked;
    this.prevSmJettisoned = smJettisoned;
    this.prevCommBlackout = commBlackout;
    this.prevDrogueDeployed = drogueDeployed;
    this.prevMainChutesDeployed = mainChutesDeployed;
    this.prevSplashedDown = splashedDown;
    this.prevHandoffCount = handoffCount;
    this.prevRadarGood = snapshot.vehicle.radar.dataGood;
    this.prevContactLight = snapshot.vehicle.contactLight;
    this.prevAnyFootpad = anyFootpad;
    this.prevAlarmCount = snapshot.agc.dsky.alarmCount;
    this.prevRcsMask = rcsMask;
    this.prevTimeScale = safeTimeScale;
    return caption;
  }

  public dispose(): void {
    if (this.disposed) return;
    this.disposed = true;
    this.radio.reset();
    this.listeners.clear();

    ++this.playSeq;
    this.musicPlaying = false;
    this.activeRigState = null;
    this.activeRigLayers = [];
    this.appliedRigLayers.clear();
    this.pendingStaggerBars = 0;
    this.staggerGuardUntilMs = 0;
    this.pendingMilestoneCue = false;
    this.lastAppliedMacros = null;
    this.latestSnapshot = null;

    if (this.rig) {
      try {
        this.rig.dispose();
      } catch {
        // Ignore teardown errors from AudioWorklet
      }
      this.rig = null;
    }

    try {
      this.dpsNoiseSrc?.stop();
      this.dpsSubOsc1?.stop();
      this.dpsSubOsc2?.stop();
      this.dpsShudderLfo?.stop();
      this.plasmaNoiseSrc?.stop();
    } catch {
      // Ignore already-stopped source nodes
    }
    this.dpsNoiseSrc = null;
    this.dpsSubOsc1 = null;
    this.dpsSubOsc2 = null;
    this.dpsShudderLfo = null;
    this.dpsShudderLfoGain = null;
    this.dpsNoiseFilter = null;
    this.dpsGain = null;
    this.plasmaNoiseSrc = null;
    this.plasmaFilter = null;
    this.plasmaGain = null;

    if (this.ctx) {
      void this.ctx.close().catch(() => undefined);
      this.ctx = null;
    }
  }
}
