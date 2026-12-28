import ascentLiftoffDoc from "./tracks/ascent-liftoff.vf.txt?raw";
import ascentRendezvousDoc from "./tracks/ascent-rendezvous.vf.txt?raw";
import cislunarCoastDoc from "./tracks/cislunar-coast.vf.txt?raw";
import cislunarLoiDoc from "./tracks/cislunar-loi.vf.txt?raw";
import descentApproachDoc from "./tracks/descent-approach.vf.txt?raw";
import descentBrakingDoc from "./tracks/descent-braking.vf.txt?raw";
import descentTerminalDoc from "./tracks/descent-terminal.vf.txt?raw";
import descentTranquilityDoc from "./tracks/descent-tranquility.vf.txt?raw";
import launchAscentDoc from "./tracks/launch-ascent.vf.txt?raw";
import launchClimbDoc from "./tracks/launch-climb.vf.txt?raw";
import launchOrbitDoc from "./tracks/launch-orbit.vf.txt?raw";
import returnReentryDoc from "./tracks/return-reentry.vf.txt?raw";
import returnSplashdownDoc from "./tracks/return-splashdown.vf.txt?raw";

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
  | "return-splashdown";

export interface TrackAdaptiveProfile {
  /** True when the `.vf.txt` document contains an active Drums rhythm track. */
  readonly hasDrums: boolean;
  /** Authored starting tempo (BPM) from the `.vf.txt` Sketch. */
  readonly bpm: number;
  /** Baseline normalized `lp.Cutoff` (0..1, log-tapered 35..16000 Hz). */
  readonly lpCutoff: number;
  /** Baseline normalized `tape.Drive` (0..1). */
  readonly tapeDrive: number;
  /** Baseline normalized `summer.AVol` (0..1, 4th-power fader taper). */
  readonly summerAVol: number;
  /** Baseline normalized `summer.BVol` (0..1, 4th-power fader taper). */
  readonly summerBVol: number;
  /** Baseline normalized `strips.DrumsVol` (0..1, 4th-power fader taper; unused when `!hasDrums`). */
  readonly drumsVol: number;
}

/**
 * All 13 bundled Voltaflora 1 synthesis documents (`?raw` plain text) powering
 * Perilune's real-time WebAssembly soundtrack engine across all 5 Apollo 11 legs.
 */
export const SOUNDTRACK_DOCUMENTS: Readonly<Record<SoundtrackTrackId, string>> = {
  "launch-ascent": launchAscentDoc,
  "launch-climb": launchClimbDoc,
  "launch-orbit": launchOrbitDoc,
  "cislunar-coast": cislunarCoastDoc,
  "cislunar-loi": cislunarLoiDoc,
  "descent-braking": descentBrakingDoc,
  "descent-approach": descentApproachDoc,
  "descent-terminal": descentTerminalDoc,
  "descent-tranquility": descentTranquilityDoc,
  "ascent-liftoff": ascentLiftoffDoc,
  "ascent-rendezvous": ascentRendezvousDoc,
  "return-reentry": returnReentryDoc,
  "return-splashdown": returnSplashdownDoc,
};

/**
 * Exact authored baseline knob positions (normalized 0..1 using Voltaflora's
 * log cutoff and 4th-power fader tapers) so live telemetry modulation starts
 * smoothly from each track's authored sound without initial jumps.
 */
export const TRACK_ADAPTIVE_PROFILES: Readonly<Record<SoundtrackTrackId, TrackAdaptiveProfile>> = {
  "launch-ascent": {
    hasDrums: true,
    bpm: 96,
    lpCutoff: 0.5658,
    tapeDrive: 0.26,
    summerAVol: 0.7907,
    summerBVol: 0.7641,
    drumsVol: 0.6853,
  },
  "launch-climb": {
    hasDrums: true,
    bpm: 86,
    lpCutoff: 0.544,
    tapeDrive: 0.22,
    summerAVol: 0.8055,
    summerBVol: 0.7584,
    drumsVol: 0.6328,
  },
  "launch-orbit": {
    hasDrums: false,
    bpm: 68,
    lpCutoff: 0.5025,
    tapeDrive: 0.18,
    summerAVol: 0.8149,
    summerBVol: 0.7526,
    drumsVol: 0,
  },
  "cislunar-coast": {
    hasDrums: false,
    bpm: 66,
    lpCutoff: 0.4844,
    tapeDrive: 0.2,
    summerAVol: 0.8195,
    summerBVol: 0.7584,
    drumsVol: 0,
  },
  "cislunar-loi": {
    hasDrums: true,
    bpm: 82,
    lpCutoff: 0.5407,
    tapeDrive: 0.26,
    summerAVol: 0.8007,
    summerBVol: 0.7641,
    drumsVol: 0.6517,
  },
  "descent-braking": {
    hasDrums: false,
    bpm: 72,
    lpCutoff: 0.5068,
    tapeDrive: 0.22,
    summerAVol: 0.8079,
    summerBVol: 0.7466,
    drumsVol: 0,
  },
  "descent-approach": {
    hasDrums: true,
    bpm: 82,
    lpCutoff: 0.5372,
    tapeDrive: 0.25,
    summerAVol: 0.7957,
    summerBVol: 0.7641,
    drumsVol: 0.6425,
  },
  "descent-terminal": {
    hasDrums: true,
    bpm: 92,
    lpCutoff: 0.5744,
    tapeDrive: 0.28,
    summerAVol: 0.7856,
    summerBVol: 0.7696,
    drumsVol: 0.6929,
  },
  "descent-tranquility": {
    hasDrums: false,
    bpm: 64,
    lpCutoff: 0.4844,
    tapeDrive: 0.18,
    summerAVol: 0.8103,
    summerBVol: 0.7804,
    drumsVol: 0,
  },
  "ascent-liftoff": {
    hasDrums: true,
    bpm: 88,
    lpCutoff: 0.5658,
    tapeDrive: 0.22,
    summerAVol: 0.8149,
    summerBVol: 0.7526,
    drumsVol: 0.8414,
  },
  "ascent-rendezvous": {
    hasDrums: false,
    bpm: 70,
    lpCutoff: 0.5025,
    tapeDrive: 0.18,
    summerAVol: 0.8195,
    summerBVol: 0.7526,
    drumsVol: 0,
  },
  "return-reentry": {
    hasDrums: true,
    bpm: 84,
    lpCutoff: 0.5337,
    tapeDrive: 0.26,
    summerAVol: 0.8149,
    summerBVol: 0.7526,
    drumsVol: 0.8414,
  },
  "return-splashdown": {
    hasDrums: false,
    bpm: 66,
    lpCutoff: 0.5068,
    tapeDrive: 0.16,
    summerAVol: 0.8195,
    summerBVol: 0.7526,
    drumsVol: 0,
  },
};
