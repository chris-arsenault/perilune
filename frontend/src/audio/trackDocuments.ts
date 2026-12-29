import apollo11MissionRigDoc from "./tracks/apollo11-mission.vf.txt?raw";

export type SoundtrackTrackId =
  | "launch-ascent"
  | "launch-climb"
  | "launch-orbit"
  | "cislunar-coast"
  | "cislunar-loi"
  | "descent-braking"
  | "descent-approach"
  | "descent-terminal"
  | "descent-tranquility"
  | "ascent-liftoff"
  | "ascent-rendezvous"
  | "return-reentry"
  | "return-canopy"
  | "return-splashdown";

export const RIG_LAYER_IDS = [
  "high_thrust",
  "program_alarm",
  "lunar_los",
  "comm_blackout",
] as const;

export type RigLayerId = (typeof RIG_LAYER_IDS)[number];

export const RIG_LAYER_LABELS: Readonly<Record<RigLayerId, string>> = {
  high_thrust: "HIGH THRUST",
  program_alarm: "1202 ALARM",
  lunar_los: "LUNAR LOS",
  comm_blackout: "COMM BLACKOUT",
};

export interface TrackRigBaseline {
  /** Authored state tempo (BPM) declared in `apollo11-mission.vf.txt`. */
  readonly bpm: number;
  /** Number of bars required for the state's staggered Transition (`atBar` max; 0 for `smooth`). */
  readonly staggerBars: number;
  /** Baseline normalized `rig.A` (Pad Intensity, 0..1). */
  readonly rigA: number;
  /** Baseline normalized `rig.B` (Pad Space, 0..1). */
  readonly rigB: number;
  /** Baseline normalized `2/bassRig.A` (Orbital Bass Presence, 0..1). */
  readonly bassRigA: number;
  /** Baseline normalized `3/arpRig.A` (Telemetry Chimes Brightness, 0..1). */
  readonly arpRigA: number;
}

/**
 * Unified Apollo 11 Voltaflora Dynamic Modular Rig document (`?raw` plain text)
 * powering all continuous mission states, staggered multi-bar transitions,
 * bench hot-swaps, milestone bloom cue, and 4 reversible telemetry layers.
 */
export const APOLLO11_MISSION_RIG_DOCUMENT: string = apollo11MissionRigDoc;

/**
 * Authored baseline macro positions for each of the named `State`s in
 * `apollo11-mission.vf.txt`, so Tier-1 continuous telemetry modulation smoothly
 * glides around each state's musical home.
 */
export const TRACK_RIG_BASELINES: Readonly<Record<SoundtrackTrackId, TrackRigBaseline>> = {
  "launch-ascent": {
    bpm: 112,
    staggerBars: 2,
    rigA: 0.56,
    rigB: 0.34,
    bassRigA: 0.56,
    arpRigA: 0.58,
  },
  "launch-climb": {
    bpm: 102,
    staggerBars: 0,
    rigA: 0.48,
    rigB: 0.46,
    bassRigA: 0.48,
    arpRigA: 0.54,
  },
  "launch-orbit": {
    bpm: 84,
    staggerBars: 2,
    rigA: 0.26,
    rigB: 0.72,
    bassRigA: 0.26,
    arpRigA: 0.36,
  },
  "cislunar-coast": {
    bpm: 78,
    staggerBars: 2,
    rigA: 0.22,
    rigB: 0.76,
    bassRigA: 0.22,
    arpRigA: 0.32,
  },
  "cislunar-loi": {
    bpm: 106,
    staggerBars: 2,
    rigA: 0.5,
    rigB: 0.44,
    bassRigA: 0.52,
    arpRigA: 0.54,
  },
  "descent-braking": {
    bpm: 90,
    staggerBars: 0,
    rigA: 0.38,
    rigB: 0.56,
    bassRigA: 0.38,
    arpRigA: 0.44,
  },
  "descent-approach": {
    bpm: 108,
    staggerBars: 2,
    rigA: 0.48,
    rigB: 0.44,
    bassRigA: 0.48,
    arpRigA: 0.54,
  },
  "descent-terminal": {
    bpm: 118,
    staggerBars: 2,
    rigA: 0.6,
    rigB: 0.36,
    bassRigA: 0.58,
    arpRigA: 0.64,
  },
  "descent-tranquility": {
    bpm: 92,
    staggerBars: 0,
    rigA: 0.57,
    rigB: 0.56,
    bassRigA: 0.48,
    arpRigA: 0.65,
  },
  "ascent-liftoff": {
    bpm: 114,
    staggerBars: 2,
    rigA: 0.58,
    rigB: 0.38,
    bassRigA: 0.56,
    arpRigA: 0.6,
  },
  "ascent-rendezvous": {
    bpm: 94,
    staggerBars: 2,
    rigA: 0.28,
    rigB: 0.7,
    bassRigA: 0.28,
    arpRigA: 0.4,
  },
  "return-reentry": {
    bpm: 112,
    staggerBars: 2,
    rigA: 0.56,
    rigB: 0.4,
    bassRigA: 0.56,
    arpRigA: 0.58,
  },
  "return-canopy": {
    bpm: 80,
    staggerBars: 2,
    rigA: 0.26,
    rigB: 0.8,
    bassRigA: 0.24,
    arpRigA: 0.38,
  },
  "return-splashdown": {
    bpm: 100,
    staggerBars: 2,
    rigA: 0.57,
    rigB: 0.56,
    bassRigA: 0.48,
    arpRigA: 0.65,
  },
};
