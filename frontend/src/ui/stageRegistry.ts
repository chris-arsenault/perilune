/**
 * Single UI stage metadata, capability, camera, overlay, and explanatory-copy
 * registry for Perilune's multi-stage Apollo 11 Observatory.
 *
 * Every UI surface (TopBar, PhoneShell, FlightStatsBar, ScaleBar, ControlPanel,
 * DskyPanel, GuidanceInspector, VehicleInspector, and explanatory popups) reads
 * stage-specific labels, capabilities, and descriptions from `STAGE_UI_META`
 * instead of branching on hardcoded `stageId === "LAUNCH_TLI"` checks.
 */

import { SOUNDTRACK_TRACKS, type SoundtrackStageId } from "../audio";
import {
  DEFAULT_STAGE_ID,
  getDefaultPresetForStage,
  getStageDescriptor,
  type CameraMode,
  type ControlMode,
  type DskyKey,
  type GuidancePhase,
  type MissionStageDescriptor,
  type MissionStageId,
  type PerturbationConfig,
  type RenderOverlayFlags,
  type SimCommand,
  type SimScenarioPreset,
} from "../contracts";
import type { PopupTone } from "./observatoryPopupContext";

/** Stage-contextual camera button metadata and explanatory popup copy. */
export interface StageCameraMeta {
  readonly mode: CameraMode;
  readonly label: string;
  readonly keyHint: string;
  readonly title: string;
  readonly what: string;
  readonly read: string;
}

/** Stage-contextual 3D vector overlay toggle metadata and popup copy. */
export interface StageOverlayMeta {
  readonly key: keyof RenderOverlayFlags;
  readonly label: string;
  readonly what: string;
  readonly read: string;
}

/** Stage-contextual DSKY quick macro definition. */
export interface StageDskyMacro {
  readonly id: string;
  readonly label: string;
  readonly testId?: string;
  readonly tone?: "default" | "crimson";
  readonly action:
    | { readonly type: "KEY_SEQUENCE"; readonly keys: readonly DskyKey[] }
    | { readonly type: "SINGLE_KEY"; readonly key: DskyKey }
    | { readonly type: "COMMAND"; readonly command: SimCommand };
  readonly popup: {
    readonly title: string;
    readonly badgeLabel: string;
    readonly badgeTone: PopupTone;
    readonly what: string;
    readonly howToRead: string;
    readonly now: string;
    readonly means: string;
    readonly tone: PopupTone;
  };
}

/** Hardware, sensor, and flight-deck capabilities available in a mission stage. */
export interface StageCapabilities {
  readonly hasLandingRadar: boolean;
  readonly hasLpd: boolean;
  readonly hasRod: boolean;
  readonly hasDpsThrottle: boolean;
  readonly hasAero: boolean;
  readonly hasLaunchStaging: boolean;
  readonly hasCislunar: boolean;
  readonly hasAscent: boolean;
  readonly hasReentry: boolean;
  readonly hasContactProbes: boolean;
  readonly hasRrOverload: boolean;
  readonly manualControlModes: readonly ControlMode[];
  readonly availablePerturbations: readonly (keyof PerturbationConfig)[];
  readonly dskyMacros: readonly StageDskyMacro[];
}

/** Stage-specific explanatory copy used by TopBar, Inspector Tabs, and Clocks. */
export interface StagePopupCopy {
  readonly stageTitle: string;
  readonly stageTone: PopupTone;
  readonly stageWhat: string;
  readonly stageActiveNow: string;
  readonly stageStandbyNow: string;
  readonly stageActiveMeans: string;
  readonly stageStandbyMeans: string;
  readonly computerTitle: string;
  readonly romWhat: string;
  readonly romActiveMeans: string;
  readonly autoWhat: string;
  readonly autoMeans: string;
  readonly manualWhat: string;
  readonly manualMeans: string;
  readonly manualHint: string;
  readonly getWhat: string;
  readonly getRead: string;
  readonly metWhat: string;
  readonly metRead: string;
  readonly metZeroMeans: string;
  readonly metCompletePhase: GuidancePhase;
  readonly metCompletePrefix: string;
  readonly metRunningSuffix: string;
  readonly agcTabWhat: string;
  readonly agcTabRead: string;
  readonly guidanceTabTitle: string;
  readonly guidanceTabWhat: string;
  readonly guidanceTabRead: string;
  readonly guidanceTabMeans: string;
  readonly vehicleTabWhat: string;
  readonly vehicleTabRead: string;
  readonly vehicleTabMeans: string;
  readonly controlAutoNote: string;
  readonly engineStopTitle: string;
  readonly engineStopWhat: string;
  readonly engineStopRead: string;
  readonly engineStopMeans: string;
}

/** Complete UI metadata and capability profile for a mission stage. */
export interface StageUiMeta {
  readonly descriptor: MissionStageDescriptor;
  /** True when the stage is playable and listed in the mission stage switcher. */
  readonly selectable: boolean;
  readonly defaultPreset: SimScenarioPreset;
  readonly defaultPhase: GuidancePhase;
  readonly brandTitle: string;
  readonly stageAccentClass: string;
  readonly vehicleShortName: string;
  readonly vehicleFullName: string;
  readonly surfaceLabel: string;
  readonly surfaceName: string;
  readonly siteStandbyLabel: string;
  readonly altitudeStandbyLabel: string;
  readonly initialSoundTrackId: SoundtrackStageId;
  readonly initialSoundTrackTitle: string;
  readonly capabilities: StageCapabilities;
  readonly cameras: readonly StageCameraMeta[];
  readonly overlays: readonly StageOverlayMeta[];
  readonly popupCopy: StagePopupCopy;
}

const KEY_REL_MACRO: StageDskyMacro = {
  id: "KEY_REL",
  label: "KEY REL",
  testId: "dsky-macro-key-rel",
  action: { type: "SINGLE_KEY", key: "KEY_REL" },
  popup: {
    title: "QUICK KEY RELEASE",
    badgeLabel: "CH15",
    badgeTone: "cyan",
    what: "Transmits a single KEY_REL keystroke into the AGC to clear display contention or restore live telemetry after an alarm.",
    howToRead: "Same hardware action as the KEY REL button on the 19-key keypad.",
    now: "READY",
    means: "Click to release the DSKY back to the active flight program.",
    tone: "cyan",
  },
};

const LAUNCH_DSKY_MACROS: readonly StageDskyMacro[] = [
  {
    id: "V06N62",
    label: "V06 N62",
    testId: "dsky-macro-v06n62",
    action: {
      type: "KEY_SEQUENCE",
      keys: ["VERB", "0", "6", "NOUN", "6", "2", "ENTR"],
    },
    popup: {
      title: "MACRO: VERB 06 NOUN 62 (ASCENT MONITOR)",
      badgeLabel: "N62 EOI",
      badgeTone: "cyan",
      what: "Types the paced 7-key Apollo 11 Launch sequence (V-0-6-N-6-2-E) through CH15 to display P11 Earth Orbit Insertion telemetry: Inertial Velocity (Vi), Altitude Rate (Hdot), and Altitude (H).",
      howToRead:
        "Watch R1 (Vi m/s), R2 (H_dot m/s), and R3 (Alt 0.1 km) populate as Colossus monitors the Saturn V ascent.",
      now: "READY — 7-KEY SEQUENCE",
      means: "Click to display P11 Ascent Monitor telemetry via genuine DSKY keystrokes.",
      tone: "cyan",
    },
  },
  {
    id: "V37E11E",
    label: "V37E 11E",
    testId: "dsky-macro-v37e11e",
    action: {
      type: "KEY_SEQUENCE",
      keys: ["VERB", "3", "7", "ENTR", "1", "1", "ENTR"],
    },
    popup: {
      title: "MACRO: VERB 37 ENTR 11 ENTR (P11 ASCENT)",
      badgeLabel: "P11",
      badgeTone: "amber",
      what: "Types the paced 7-key Apollo program change sequence (V-3-7-E-1-1-E) through CH15 to select CMC Colossus Program 11 (Earth Orbit Insertion Monitor).",
      howToRead:
        "PROG updates to 11 while Colossus tracks Saturn V ascent state vectors and insertion milestones.",
      now: "READY — 7-KEY SEQUENCE",
      means: "Click to command CMC Program 11 Ascent Monitor via genuine DSKY keystrokes.",
      tone: "amber",
    },
  },
  KEY_REL_MACRO,
];

const CISLUNAR_DSKY_MACROS: readonly StageDskyMacro[] = [
  {
    id: "V06N40",
    label: "V06 N40",
    testId: "dsky-macro-v06n40",
    action: {
      type: "KEY_SEQUENCE",
      keys: ["VERB", "0", "6", "NOUN", "4", "0", "ENTR"],
    },
    popup: {
      title: "MACRO: VERB 06 NOUN 40 (BURN MONITOR)",
      badgeLabel: "N40 BURN",
      badgeTone: "amber",
      what: "Types the paced 7-key Apollo 11 Cislunar sequence (V-0-6-N-4-0-E) through CH15 to display CMC Colossus burn parameters: Time-to-Ignition/TGO, Velocity-to-be-Gained (Vgo), and Accumulated ΔV.",
      howToRead:
        "Monitor TGO, Vgo counting down to 0.0, and accumulated ΔV during S-IVB P15 TLI and SPS P40 LOI-1 lunar capture.",
      now: "READY — 7-KEY SEQUENCE",
      means: "Click to display CMC P15/P40 burn telemetry via genuine DSKY keystrokes.",
      tone: "amber",
    },
  },
  {
    id: "V06N62",
    label: "V06 N62",
    testId: "dsky-macro-v06n62",
    action: {
      type: "KEY_SEQUENCE",
      keys: ["VERB", "0", "6", "NOUN", "6", "2", "ENTR"],
    },
    popup: {
      title: "MACRO: VERB 06 NOUN 62 (VEL / ALT MONITOR)",
      badgeLabel: "N62 NAV",
      badgeTone: "cyan",
      what: "Types the paced 7-key sequence (V-0-6-N-6-2-E) through CH15 to display cislunar speed (m/s), altitude (km), and Moon range (100 km).",
      howToRead:
        "Watch R1 (Speed m/s), R2 (Altitude km), and R3 (Moon Range × 100 km) track Earth departure and Lunar SOI approach.",
      now: "READY — 7-KEY SEQUENCE",
      means: "Click to display cislunar velocity & altitude telemetry via genuine DSKY keystrokes.",
      tone: "cyan",
    },
  },
  {
    id: "V06N81",
    label: "V06 N81",
    testId: "dsky-macro-v06n81",
    action: {
      type: "KEY_SEQUENCE",
      keys: ["VERB", "0", "6", "NOUN", "8", "1", "ENTR"],
    },
    popup: {
      title: "MACRO: VERB 06 NOUN 81 (ΔV / RANGE MONITOR)",
      badgeLabel: "N81 ΔV",
      badgeTone: "cyan",
      what: "Types the paced 7-key sequence (V-0-6-N-8-1-E) through CH15 to display CMC burn Vgo (m/s), accumulated ΔV (m/s), and Moon range (100 km). (V25 N81 loads thrust-axis burn ΔV in 0.1 ft/s.)",
      howToRead:
        "Tracks R1 (Vgo m/s), R2 (accumulated ΔV m/s), and R3 (Moon range × 100 km) computed by Colossus.",
      now: "READY — 7-KEY SEQUENCE",
      means: "Click to display N81 ΔV / Range telemetry via genuine DSKY keystrokes.",
      tone: "cyan",
    },
  },
  KEY_REL_MACRO,
];

const ASCENT_DSKY_MACROS: readonly StageDskyMacro[] = [
  {
    id: "V16N76",
    label: "V16 N76",
    testId: "dsky-macro-v16n76",
    action: {
      type: "KEY_SEQUENCE",
      keys: ["VERB", "1", "6", "NOUN", "7", "6", "ENTR"],
    },
    popup: {
      title: "MACRO: VERB 16 NOUN 76 (ASCENT MONITOR)",
      badgeLabel: "N76 P12",
      badgeTone: "cyan",
      what: "Types the paced 7-key Apollo 11 Lunar Ascent sequence (V-1-6-N-7-6-E) through CH15 to monitor P12 Powered Ascent telemetry: Horizontal Velocity, Radial Velocity, and Altitude.",
      howToRead:
        "Watch R1 (horizontal inertial velocity toward ~1,686 m/s), R2 (radial climb rate toward +9.8 m/s), and R3 (altitude toward 18.3 km) as RS-18 APS drives Eagle into lunar orbit.",
      now: "READY — 7-KEY SEQUENCE",
      means: "Click to monitor live LGC P12 Lunar Ascent telemetry via genuine DSKY keystrokes.",
      tone: "cyan",
    },
  },
  {
    id: "V16N81",
    label: "V16 N81",
    testId: "dsky-macro-v16n81",
    action: {
      type: "KEY_SEQUENCE",
      keys: ["VERB", "1", "6", "NOUN", "8", "1", "ENTR"],
    },
    popup: {
      title: "MACRO: VERB 16 NOUN 81 (RENDEZVOUS MONITOR)",
      badgeLabel: "N81 RNDZ",
      badgeTone: "emerald",
      what: "Types the paced 7-key Apollo 11 Rendezvous sequence (V-1-6-N-8-1-E) through CH15 to read the burn that P32 to P35 worked out.",
      howToRead: "R1 forward, R2 right and R3 down, each in 0.1 m/s.",
      now: "READY — 7-KEY SEQUENCE",
      means: "Click to monitor live Coelliptic Rendezvous telemetry via genuine DSKY keystrokes.",
      tone: "emerald",
    },
  },
  {
    id: "V37E12E",
    label: "V37E 12E",
    testId: "dsky-macro-v37e12e",
    action: {
      type: "KEY_SEQUENCE",
      keys: ["VERB", "3", "7", "ENTR", "1", "2", "ENTR"],
    },
    popup: {
      title: "MACRO: VERB 37 ENTR 12 ENTR (P12 ASCENT)",
      badgeLabel: "P12",
      badgeTone: "amber",
      what: "Types the paced 7-key Apollo program change sequence (V-3-7-E-1-2-E) through CH15 to select Block II LGC Luminary Program 12 (Powered Ascent Insertion).",
      howToRead:
        "PROG updates to 12 while Luminary sequences pyrotechnic staging, vertical rise, pitchover, and RS-18 APS insertion cutoff.",
      now: "READY — 7-KEY SEQUENCE",
      means: "Click to command LGC Program 12 Powered Ascent via genuine DSKY keystrokes.",
      tone: "amber",
    },
  },
  KEY_REL_MACRO,
];

const RETURN_DSKY_MACROS: readonly StageDskyMacro[] = [
  {
    id: "V16N64",
    label: "V16 N64",
    testId: "dsky-macro-v16n64",
    action: {
      type: "KEY_SEQUENCE",
      keys: ["VERB", "1", "6", "NOUN", "6", "4", "ENTR"],
    },
    popup: {
      title: "MACRO: VERB 16 NOUN 64 (ENTRY MONITOR)",
      badgeLabel: "N64 ENTRY",
      badgeTone: "amber",
      what: "Types the paced 7-key Apollo 11 Atmospheric Entry sequence (V-1-6-N-6-4-E) through CH15 to monitor Block II CMC Colossus Entry Guidance: Sensed Drag Deceleration (G), Inertial Velocity (Vi), and Range-to-Go to Splashdown.",
      howToRead:
        "Watch R1 (drag G-load climbing toward ~6.5 G), R2 (inertial speed braking from 11.0 km/s), and R3 (range-to-go closing on USS Hornet CV-12).",
      now: "READY — 7-KEY SEQUENCE",
      means:
        "Click to monitor live CMC P63–P67 Entry Guidance telemetry via genuine DSKY keystrokes.",
      tone: "amber",
    },
  },
  {
    id: "V16N40",
    label: "V16 N40",
    testId: "dsky-macro-v16n40",
    action: {
      type: "KEY_SEQUENCE",
      keys: ["VERB", "1", "6", "NOUN", "4", "0", "ENTR"],
    },
    popup: {
      title: "MACRO: VERB 16 NOUN 40 (TEI BURN MONITOR)",
      badgeLabel: "N40 TEI",
      badgeTone: "cyan",
      what: "Types the paced 7-key Apollo 11 Trans-Earth Injection sequence (V-1-6-N-4-0-E) through CH15 to monitor P40 AJ10-137 SPS burn parameters: Time-to-Ignition/TGO, Velocity-to-be-Gained (Vgo), and Accumulated ΔV.",
      howToRead:
        "Watch TGO, Vgo count down to 0.0 m/s, and accumulated ΔV climb during the far-side TEI SPS burn (~990 m/s) and MCC-5 return midcourse trim.",
      now: "READY — 7-KEY SEQUENCE",
      means:
        "Click to monitor live CMC P40 TEI / MCC-5 burn telemetry via genuine DSKY keystrokes.",
      tone: "cyan",
    },
  },
  {
    id: "V37E63E",
    label: "V37E 63E",
    testId: "dsky-macro-v37e63e",
    action: {
      type: "KEY_SEQUENCE",
      keys: ["VERB", "3", "7", "ENTR", "6", "3", "ENTR"],
    },
    popup: {
      title: "MACRO: VERB 37 ENTR 63 ENTR (P63 ENTRY INIT)",
      badgeLabel: "P63",
      badgeTone: "amber",
      what: "Types the paced 7-key Apollo program change sequence (V-3-7-E-6-3-E) through CH15 to command Block II CMC Colossus Program 63 (Entry Initialization at 400,000 ft Entry Interface).",
      howToRead:
        "PROG updates to 63 while Colossus arms 0.05 G atmospheric sensing, commands initial lifting bank attitude, and prepares transition into P64 Entry Guidance.",
      now: "READY — 7-KEY SEQUENCE",
      means: "Click to command CMC Program 63 Entry Initialization via genuine DSKY keystrokes.",
      tone: "amber",
    },
  },
  KEY_REL_MACRO,
];

const DESCENT_DSKY_MACROS: readonly StageDskyMacro[] = [
  {
    id: "V37E66E",
    label: "V37E 66E",
    testId: "dsky-macro-v37e66e",
    action: {
      type: "KEY_SEQUENCE",
      keys: ["VERB", "3", "7", "ENTR", "6", "6", "ENTR"],
    },
    popup: {
      title: "MACRO: VERB 37 ENTR 66 ENTR",
      badgeLabel: "P66",
      badgeTone: "amber",
      what: "Types the real 7-key Apollo sequence (V-3-7-E-6-6-E) paced at 70 ms per keystroke through CH15 to switch the AGC into Program 66 Manual ROD.",
      howToRead:
        "Watch the keypad flash sequentially just as Buzz Aldrin keyed program changes in flight.",
      now: "READY — 7-KEY SEQUENCE",
      means:
        "Click to command Program 66 (manual attitude + Rate-of-Descent clicks) via genuine DSKY keystrokes.",
      tone: "amber",
    },
  },
  {
    id: "V06N68",
    label: "V06 N68",
    testId: "dsky-macro-v06n68",
    action: {
      type: "KEY_SEQUENCE",
      keys: ["VERB", "0", "6", "NOUN", "6", "8", "ENTR"],
    },
    popup: {
      title: "MACRO: VERB 06 NOUN 68 (LANDING TELEMETRY)",
      badgeLabel: "N68",
      badgeTone: "cyan",
      what: "Types the paced 7-key sequence (V-0-6-N-6-8-E) through CH15 to display Luminary Noun 68 landing telemetry (downrange, TGO, speed).",
      howToRead: "Displays R1 Downrange ×100 m, R2 TGO s, and R3 Speed m/s.",
      now: "READY — 7-KEY SEQUENCE",
      means: "Click to inspect live Powered Descent Noun 68 guidance readouts.",
      tone: "cyan",
    },
  },
  KEY_REL_MACRO,
  {
    id: "RR_OVERLOAD",
    label: "RR OVERLOAD",
    testId: "dsky-macro-rr-overload",
    tone: "crimson",
    action: { type: "COMMAND", command: { type: "INJECT_RR_OVERLOAD" } },
    popup: {
      title: "RENDEZVOUS RADAR OVERLOAD",
      badgeLabel: "FAULT TEST",
      badgeTone: "crimson",
      what: "Lets the Rendezvous Radar steal AGC memory cycles for 2.5 s. Jobs back up until the Executive runs out of room for a new one and restarts.",
      howToRead:
        "Watch core sets and VAC areas fill in AGC CORE. With a V16 monitor display up, core sets run out first (1202); without one, VAC areas do (1201).",
      now: "FAULT INJECTOR ARMED",
      means:
        "Click to test Apollo 11's legendary restart-protected guidance recovery live in mid-flight.",
      tone: "crimson",
    },
  },
];

const LAUNCH_CAMERAS: readonly StageCameraMeta[] = [
  {
    mode: "CHASE_ORBIT",
    label: "CHASE",
    keyHint: "1",
    title: "SATURN V CHASE ORBIT CAMERA",
    what: "External tracking camera anchored to the Saturn V SA-506 launch stack with smooth orbital pan and scroll-wheel zoom.",
    read: "Drag anywhere on the 3D viewport to orbit around Saturn V; scroll to zoom from close-up engine cluster out to Earth's curved horizon.",
  },
  {
    mode: "COCKPIT_LPD",
    label: "CM VIEW",
    keyHint: "2",
    title: "COMMAND MODULE WINDOW VIEW",
    what: "Looks outward from the Apollo Command Module crew window during liftoff, roll program, and ascent pitchover.",
    read: "Watch Earth's Atlantic horizon pitch beneath the spacecraft as Saturn V accelerates downrange toward orbit.",
  },
  {
    mode: "SURFACE_TRACK",
    label: "PAD 39A",
    keyHint: "3",
    title: "LC-39A LAUNCH COMPLEX TRACKER",
    what: "Fixed ground tracking camera at Kennedy Space Center Launch Complex 39A showing the articulated hold-down clamps, Tail Service Masts, 9 LUT swing arms & White Room, deluge ring, VAB, LCC, Crawler-Transporter, MSS, propellant farms, and Pad 39B.",
    read: "Best for watching F-1 ignition, hold-down clamp release, swing-arm retraction, tower clear, and pitchover onto the 072° Apollo 11 azimuth.",
  },
  {
    mode: "RADAR_BEAM",
    label: "ENGINES",
    keyHint: "4",
    title: "ENGINE CLUSTER & TVC VIEW",
    what: "Tactical aft/oblique camera framed on the F-1 / J-2 engine bells, live TVC gimbal deflections, and exhaust plume.",
    read: "Watch the four outboard F-1 / J-2 engines gimbal dynamically to steer through Max-Q wind shear and staging.",
  },
  {
    mode: "FREE_ORBIT",
    label: "ORBIT",
    keyHint: "5",
    title: "FREE EARTH ORBITAL VIEW",
    what: "Unconstrained wide orbital overview showing Saturn V, the Atlantic ascent trajectory ribbon, and Earth's curved limb.",
    read: "Ideal for inspecting the entire 1,800 km downrange ascent arc and Earth Parking Orbit insertion curve.",
  },
];

const CISLUNAR_CAMERAS: readonly StageCameraMeta[] = [
  {
    mode: "CHASE_ORBIT",
    label: "CHASE",
    keyHint: "1",
    title: "CSM-107 CHASE ORBIT CAMERA",
    what: "External tracking camera locked tightly onto CSM-107 Columbia (6 m–2,500 m around the S-IVB, CSM, or LM-5 stack) with true 1:1 real-scale Earth and Moon rendered in the celestial backdrop.",
    read: "Drag to inspect the spacecraft close-up and scroll to zoom. Automatically switches to 1:1 MAP during long coasts and high-warp orbits—click CHASE or press M to override anytime.",
  },
  {
    mode: "COCKPIT_LPD",
    label: "CM WINDOW",
    keyHint: "2",
    title: "COMMAND MODULE RENDEZVOUS WINDOW",
    what: "Looks outward from CSM-107 Columbia's forward rendezvous window during TD&E docking, Passive Thermal Control roll, and lunar arrival.",
    read: "Ideal during TD&E to watch LM-5 Eagle centered in the open SLA petals and during LOI-1 to watch the Moon's far-side horizon sweep past.",
  },
  {
    mode: "SURFACE_TRACK",
    label: "BODY TRACK",
    keyHint: "3",
    title: "EARTH / MOON BODY TRACKER",
    what: "Aligns the spacecraft cleanly against the active dominant celestial body (receding Earth during TLI or approaching Moon during Lunar SOI & LOI-1).",
    read: "Automatically frames Earth during departure and transitions to the Moon as Columbia enters Lunar SOI.",
  },
  {
    mode: "RADAR_BEAM",
    label: "BURN AXIS",
    keyHint: "4",
    title: "PROPULSION & BURN AXIS VIEW",
    what: "Tactical aft/oblique camera framed along the active engine thrust axis (S-IVB J-2 during TLI or AJ10-137 SPS during LOI-1).",
    read: "Watch TVC gimbal deflections, vacuum exhaust plumes, and SM RCS attitude pulses along the burn vector.",
  },
  {
    mode: "FREE_ORBIT",
    label: "MAP",
    keyHint: "5 · M",
    title: "SYSTEM MAP (1:1 SCALE)",
    what: "KSP-style true 1:1 real-scale Earth–Moon System Map (Earth 6,371 km radius, Moon 1,737 km radius, 384,400 km separation) showing the Lunar SOI and Apollo 11's full 3-body transfer arc.",
    read: "Zoom smoothly from close-up orbit all the way out to 3,500,000 km. Switch SYS / EARTH / SHIP / MOON focus targets in the bottom-left Map bar (or press Tab), and press M anytime to toggle CHASE ↔ MAP.",
  },
];

const ASCENT_CAMERAS: readonly StageCameraMeta[] = [
  {
    mode: "CHASE_ORBIT",
    label: "CHASE",
    keyHint: "1",
    title: "LM-5 ASCENT STAGE CHASE CAMERA",
    what: "External tracking camera anchored to LM-5 Eagle's Ascent Stage with smooth orbital pan and zoom from Tranquility Base staging through hard dock with Columbia.",
    read: "Drag anywhere on the 3D viewport to inspect the staged Ascent Stage, fixed RS-18 APS bell, 16-jet RCS quads, and Rendezvous Radar dish.",
  },
  {
    mode: "COCKPIT_LPD",
    label: "OVHD WIN",
    keyHint: "2",
    title: "OVERHEAD RENDEZVOUS WINDOW (COAS)",
    what: "Looks upward through the Commander's overhead rendezvous docking window aligned with the Crewman Optical Alignment Sight (COAS) toward CSM-107 Columbia.",
    read: "Ideal during TPI intercept, TPF braking, and final docking to watch Columbia's docking probe center inside the overhead sight.",
  },
  {
    mode: "SURFACE_TRACK",
    label: "SURFACE",
    keyHint: "3",
    title: "TRANQUILITY BASE / DESCENT STAGE TRACKER",
    what: "Fixed camera positioned near the left-behind LM-5 Descent Stage at Statio Tranquillitatis looking upward to watch the Ascent Stage fire off the pad.",
    read: "Best for watching pyrotechnic staging, RS-18 ignition blast, and vertical rise away from the octagonal Descent Stage.",
  },
  {
    mode: "RADAR_BEAM",
    label: "RR / DOCK",
    keyHint: "4",
    title: "RENDEZVOUS RADAR & DOCKING CORRIDOR",
    what: "Tactical tracking view framing the line-of-sight corridor between LM-5 Eagle's Rendezvous Radar dish and CSM-107 Columbia.",
    read: "Watch the RR transponder lock line and relative closure geometry during the 26.6° TPI burn, braking gates, and final latch capture.",
  },
  {
    mode: "FREE_ORBIT",
    label: "ORBIT",
    keyHint: "5",
    title: "LUNAR RENDEZVOUS ORBITAL OVERVIEW",
    what: "Wide selenocentric orbital overview showing Eagle's ascent/coelliptic orbit, Columbia's 110 km circular orbit, and the 130° TPI Lambert transfer arc.",
    read: "Zoom out to observe the 27.8 km coelliptic catch-up geometry and watch Eagle overtake Columbia from below.",
  },
];

const DESCENT_CAMERAS: readonly StageCameraMeta[] = [
  {
    mode: "CHASE_ORBIT",
    label: "CHASE",
    keyHint: "1",
    title: "CHASE ORBIT CAMERA",
    what: "External tracking camera anchored to LM-5 Eagle with smooth orbital pan and scroll-wheel zoom.",
    read: "Drag anywhere on the 3D viewport to orbit around Eagle; scroll to zoom from 6 m close-up out to regional lunar horizon.",
  },
  {
    mode: "COCKPIT_LPD",
    label: "LPD",
    keyHint: "2",
    title: "COCKPIT LPD WINDOW VIEW",
    what: "Looks outward from the Commander's triangular window through the etched Landing Point Designator (LPD) reticle.",
    read: "During P64 Approach, the cyan LPD tick mark aligns directly with the exact crater or plain the AGC is targeting.",
  },
  {
    mode: "SURFACE_TRACK",
    label: "SURFACE",
    keyHint: "3",
    title: "TRANQUILITY BASE GROUND TRACKER",
    what: "Fixed camera positioned near the Tranquility Base landing zone looking up to track Eagle's approach.",
    read: "Best for judging final glide slope, hover alignment, and touchdown accuracy relative to the target beacon.",
  },
  {
    mode: "RADAR_BEAM",
    label: "RADAR",
    keyHint: "4",
    title: "LANDING RADAR BEAM VIEW",
    what: "Tactical oblique camera framed to showcase the 4-beam Landing Radar cone intersecting the lunar topography.",
    read: "Watch beams turn bright emerald when grazing angle and altitude allow range and Doppler velocity lock.",
  },
  {
    mode: "FREE_ORBIT",
    label: "ORBIT",
    keyHint: "5",
    title: "FREE TACTICAL ORBIT",
    what: "Unconstrained wide orbital overview showing Eagle, the full powered-descent corridor, and surrounding Mare Tranquillitatis landmarks.",
    read: "Ideal for inspecting the entire 480 km braking arc, Klumpp predicted trajectory, and landmark craters.",
  },
];

const RETURN_CAMERAS: readonly StageCameraMeta[] = [
  {
    mode: "CHASE_ORBIT",
    label: "CHASE",
    keyHint: "1",
    title: "CM-107 COLUMBIA RETURN CHASE CAMERA",
    what: "External tracking camera locked tightly onto CSM-107 / CM-107 Columbia (6 m–2,500 m) with true 1:1 real-scale Earth and Moon in the backdrop during cislunar return, transitioning seamlessly through glowing AVCOAT plasma reentry, chutes, and Pacific splashdown.",
    read: "Drag to inspect the spacecraft, plasma wake, and Ringsail parachutes. Auto-switches to 1:1 MAP during Transearth Coast and back to CHASE for burns and Entry Interface—click CHASE or press M to override anytime.",
  },
  {
    mode: "COCKPIT_LPD",
    label: "CM WINDOW",
    keyHint: "2",
    title: "COMMAND MODULE ENTRY WINDOW VIEW",
    what: "Looks outward from CM-107 Columbia's crew window as the capsule banks through ionized reentry plasma, Earth's bright blue limb, parachute opening, and the Pacific Ocean surface.",
    read: "Watch Earth's horizon roll as CMC Colossus commands lifting bank reversals to hold peak G near ~6.5 G and guide toward USS Hornet.",
  },
  {
    mode: "SURFACE_TRACK",
    label: "HORNET",
    keyHint: "3",
    title: "USS HORNET (CV-12) RECOVERY TRACKER",
    what: "Fixed Pacific Recovery Zone surface camera positioned near USS Hornet (CV-12) watching CM-107 streak through the upper atmosphere, open drogues and three Ringsails, and splash down.",
    read: "Best for watching the final parachute descent over the Pacific Ocean grid and soft ~9 m/s water contact.",
  },
  {
    mode: "RADAR_BEAM",
    label: "ENTRY AXIS",
    keyHint: "4",
    title: "HEAT SHIELD & ENTRY CORRIDOR AXIS VIEW",
    what: "Tactical oblique camera aligned along the active TEI thrust vector or hypersonic stagnation/lift-drag entry axis.",
    read: "Watch the offset-CG ~22° trim angle of attack, AVCOAT bow-shock plasma sheath, and bank-angle lift steering live.",
  },
  {
    mode: "FREE_ORBIT",
    label: "MAP",
    keyHint: "5 · M",
    title: "SYSTEM MAP (1:1 SCALE)",
    what: "KSP-style true 1:1 real-scale Earth–Moon System Map (Earth 6,371 km / Moon 1,737 km, zoomable out to 3,500,000 km) during cislunar return, transitioning into a free orbital overview around CM-107 during Pacific atmospheric recovery.",
    read: "Use SYS / EARTH / SHIP / MOON focus targets (or press Tab) during Transearth spaceflight to inspect the TEI escape and Earth entry corridor, and press M anytime to toggle CHASE ↔ MAP.",
  },
];

const LAUNCH_OVERLAYS: readonly StageOverlayMeta[] = [
  {
    key: "terrainContours",
    label: "Cape & Earth Horizon Grid",
    what: "Draws the KSC LC-39A launch pad complex (hold-down clamps, Tail Service Masts, 9 LUT swing arms & White Room, deluge ring, VAB, LCC, Crawler-Transporter, MSS, propellant farms, and Pad 39B), Cape Canaveral coastline reference, and curved Earth atmospheric horizon grid.",
    read: "Use the LC-39A structures and horizon grid to gauge hold-down release, tower clearance, pitchover angle, and orbital altitude climb.",
  },
  {
    key: "velocityVectors",
    label: "Vel / Accel Vectors",
    what: "Draws 3D arrows from Saturn V's center of mass showing velocity and commanded thrust/acceleration vectors.",
    read: "Compare vehicle centerline against velocity to observe small Max-Q angle-of-attack alignment.",
  },
  {
    key: "thrustAndRcsPlumes",
    label: "F-1 / J-2 Exhaust Plumes",
    what: "Renders the five F-1 RP-1/LOX exhaust plumes during S-IC boost and expanding vacuum J-2 plumes on S-II and S-IVB.",
    read: "Watch inboard center-engine plume extinguish at CECO (T+135.2 s S-IC, T+460.6 s S-II) and plume expand into vacuum.",
  },
  {
    key: "trajectoryRibbon",
    label: "Ascent Trajectory Ribbon",
    what: "Traces the historical 3D powered-ascent path Saturn V has flown east-northeast from KSC Pad 39A.",
    read: "Inspect the gravity turn, staging milestones, and climb toward the 185.2 km Earth parking orbit.",
  },
  {
    key: "predictedPath",
    label: "Predicted Orbit Arc",
    what: "Projects Saturn V's forward osculating trajectory arc downrange over the Atlantic.",
    read: "Shows the ballistic/orbital flight path extending ahead of the stack toward Earth Orbit Insertion.",
  },
  {
    key: "starfield",
    label: "Inertial Starfield",
    what: "Renders the inertial celestial star background occluded cleanly behind Earth's curved limb.",
    read: "Helps perceive roll program and pitchover rates against fixed inertial space once above the atmosphere.",
  },
  {
    key: "bloomGlow",
    label: "HDR Vector Bloom",
    what: "Applies HDR phosphor vector bloom to bright telemetry lines, F-1/J-2 exhaust plumes, and active reticles.",
    read: "Disable for ultra-crisp raw hairlines or slightly lower GPU fill-rate on integrated graphics.",
  },
];

const CISLUNAR_OVERLAYS: readonly StageOverlayMeta[] = [
  {
    key: "terrainContours",
    label: "Earth & Moon Grids",
    what: "Draws Earth and Moon latitude/longitude wireframe spheres, Lunar SOI boundary ring, and Earth–Moon line-of-sight reference geometry.",
    read: "Use the body spheres and SOI boundary to track departure from Earth and capture behind the Moon's far side.",
  },
  {
    key: "velocityVectors",
    label: "Vel / Burn Vectors",
    what: "Draws 3D arrows from CSM-107 Columbia showing active-SOI velocity and commanded P15 TLI / P40 LOI-1 thrust vectors.",
    read: "Verify prograde alignment during TLI and retrograde alignment during LOI-1 capture.",
  },
  {
    key: "thrustAndRcsPlumes",
    label: "J-2 / SPS & SM RCS Plumes",
    what: "Renders the S-IVB J-2 vacuum plume during TLI, the AJ10-137 SPS plume during MCC/LOI-1, and 16-jet Service Module RCS attitude pulses.",
    read: "Watch SM RCS quad pulses execute the 180° TD&E turnaround, docking closure, and PTC barbecue roll.",
  },
  {
    key: "trajectoryRibbon",
    label: "Translunar Track Ribbon",
    what: "Traces the historical 3-body cislunar path flown from Earth Parking Orbit across cislunar space toward the Moon.",
    read: "Inspect the outbound transfer curve from Earth departure through Lunar SOI entry and lunar orbit capture.",
  },
  {
    key: "predictedPath",
    label: "3-Body Transfer Arc",
    what: "Projects the forward 3-body gravitational trajectory toward lunar perilune or closed lunar orbit.",
    read: "Shows whether the trajectory achieves the ~115 km far-side lunar perilune and closes into lunar orbit during LOI-1.",
  },
  {
    key: "starfield",
    label: "Inertial Starfield",
    what: "Renders the inertial celestial star background occluded behind Earth and the Moon.",
    read: "Provides clear visual feedback during TD&E turnaround, PTC roll, and retrograde LOI-1 slews.",
  },
  {
    key: "bloomGlow",
    label: "HDR Vector Bloom",
    what: "Applies HDR phosphor vector bloom to bright cislunar trajectory arcs, engine plumes, and SOI markers.",
    read: "Disable for ultra-crisp raw hairlines or lower GPU fill-rate on integrated graphics.",
  },
];

const ASCENT_OVERLAYS: readonly StageOverlayMeta[] = [
  {
    key: "terrainContours",
    label: "Lunar Surface & Horizon",
    what: "Draws the Mare Tranquillitatis terrain contour grid around the left-behind Descent Stage and the curved lunar orbital horizon.",
    read: "Use surface contours at liftoff to judge vertical rise clearance and orbital altitude climb.",
  },
  {
    key: "craterLabels",
    label: "Tranquility Base Marker",
    what: "Marks Statio Tranquillitatis and nearby Mare Tranquillitatis landmarks below Eagle's ascent ground track.",
    read: "Helps orient the westward retrograde ascent azimuth away from the historic landing site.",
  },
  {
    key: "radarBeams",
    label: "Rendezvous Radar LOS Beam",
    what: "Projects the steerable LM Rendezvous Radar line-of-sight tracking vector from Eagle's top dish toward CSM-107 Columbia's transponder.",
    read: "Illuminates bright emerald when transponder range and range-rate lock is active.",
  },
  {
    key: "velocityVectors",
    label: "Vel / Burn Vectors",
    what: "Draws 3D arrows showing Eagle's velocity and commanded P12 ascent or CSI/CDH/TPI/TPF rendezvous burn vectors.",
    read: "Verify prograde alignment for CSI/CDH, elevation-lofted alignment for TPI, and retrograde braking during TPF.",
  },
  {
    key: "thrustAndRcsPlumes",
    label: "RS-18 APS & 16-Jet RCS",
    what: "Renders the fixed 15.57 kN RS-18 Ascent Engine vacuum exhaust plume and live 16-jet Marquardt R-4D RCS attitude & translation pulses.",
    read: "Watch APS hold steady fixed thrust through orbit insertion while RCS quads damp CG offset and drive CSI–Docking maneuvers.",
  },
  {
    key: "trajectoryRibbon",
    label: "Ascent & Rendezvous Ribbon",
    what: "Traces Eagle's 3D trajectory from Tranquility Base liftoff through insertion orbit, coelliptic catch-up, and Columbia intercept.",
    read: "Compare Eagle's ascending path against Columbia's 110 km circular lunar orbit.",
  },
  {
    key: "predictedPath",
    label: "Coelliptic / TPI Arc",
    what: "Projects Eagle's forward osculating lunar orbit and Lambert terminal intercept arc toward CSM-107 Columbia.",
    read: "Shows perilune/apolune expansion during P12/CSI/CDH and exact intercept closure during TPI.",
  },
  {
    key: "starfield",
    label: "Inertial Starfield",
    what: "Renders the deep-space inertial star backdrop occluded cleanly behind the Moon's curved limb.",
    read: "Provides attitude reference during P12 pitchover, orbital coast, and nose-to-nose docking alignment.",
  },
  {
    key: "bloomGlow",
    label: "HDR Vector Bloom",
    what: "Applies HDR phosphor vector bloom to bright telemetry hairlines, RS-18 APS / RCS plumes, and radar lock vectors.",
    read: "Disable for ultra-crisp raw hairlines or slightly lower GPU fill-rate on integrated graphics.",
  },
];

const DESCENT_OVERLAYS: readonly StageOverlayMeta[] = [
  {
    key: "terrainContours",
    label: "Terrain Contours",
    what: "Draws sculpted lunar elevation contours, crater rims, and topographic relief grid across Mare Tranquillitatis.",
    read: "Denser contour rings highlight crater walls and ridges around Tranquility Base.",
  },
  {
    key: "craterLabels",
    label: "Crater Markers",
    what: "Marks key Apollo 11 approach craters (Maskelyne, Moltke, Sabine, Ritter, West Crater) and the Tranquility Base beacon.",
    read: "Use markers to verify Eagle's ground track against real historical landmarks.",
  },
  {
    key: "radarBeams",
    label: "Landing Radar Beams",
    what: "Projects the 4 physical Landing Radar RF beams (1 range, 3 Doppler velocity) from the descent stage to the lunar surface.",
    read: "Emerald beams have active ground lock; dim dashed beams are unlocked or out of slant-range envelope.",
  },
  {
    key: "velocityVectors",
    label: "Vel / Accel Vectors",
    what: "Draws 3D arrows from Eagle's center of mass showing velocity and commanded acceleration.",
    read: "Compare velocity direction against the surface to spot horizontal drift before touchdown.",
  },
  {
    key: "thrustAndRcsPlumes",
    label: "DPS & RCS Plumes",
    what: "Renders the main DPS engine exhaust bell plume and pulsing 16-jet RCS attitude thruster plumes.",
    read: "Plume length scales with actual DPS throttle; sharp cyan/amber flashes show live DAP RCS pulses.",
  },
  {
    key: "trajectoryRibbon",
    label: "Flight Path Ribbon",
    what: "Traces the historical 3D flight path Eagle has already flown through space.",
    read: "Inspect the ribbon to see the braking curve, High Gate pitchover, and hover descent.",
  },
  {
    key: "predictedPath",
    label: "Predicted Klumpp Arc",
    what: "Projects the AGC's forward Klumpp polynomial trajectory from Eagle's current state to the target site.",
    read: "Shows where the guidance law intends to carry the lander over the remaining Time-To-Go (TGO).",
  },
  {
    key: "lpdReticle",
    label: "LPD Window Reticle",
    what: "Draws the Commander's window Landing Point Designator angular sight scale.",
    read: "In LPD camera mode, read the scale degree mark where the landing zone sits in the window.",
  },
  {
    key: "contactProbes",
    label: "Contact Probes",
    what: "Renders the three 1.7 m lunar contact sensor probes extending below the LM footpads.",
    read: "Probes flash cyan on surface contact — triggering the cockpit CONTACT LIGHT.",
  },
  {
    key: "starfield",
    label: "Inertial Starfield",
    what: "Renders the inertial celestial star background occluded cleanly behind the lunar horizon.",
    read: "Helps perceive spacecraft pitchover and rotational attitude rate against fixed inertial space.",
  },
  {
    key: "bloomGlow",
    label: "HDR Vector Bloom",
    what: "Applies HDR phosphor vector bloom to bright telemetry lines, thruster plumes, and active reticles.",
    read: "Disable for ultra-crisp raw hairlines or slightly lower GPU fill-rate on integrated graphics.",
  },
];

const RETURN_OVERLAYS: readonly StageOverlayMeta[] = [
  {
    key: "terrainContours",
    label: "Earth & Pacific Grid",
    what: "Draws Earth's wireframe limb, atmospheric Entry Interface shell (121.92 km), and the Pacific Recovery Zone ocean surface grid.",
    read: "Use the Earth limb and Pacific surface grid to gauge Entry Interface grazing angle, plasma braking altitude, and splashdown descent.",
  },
  {
    key: "craterLabels",
    label: "USS Hornet Beacon",
    what: "Marks the USS Hornet (CV-12) Pacific Recovery Zone target beacon (13°19' N, 169°09' W) and splashdown aimpoint.",
    read: "Track CM-107's lifting bank-angle crossrange/downrange convergence directly onto the recovery carrier.",
  },
  {
    key: "velocityVectors",
    label: "Vel / Lift / Drag Vectors",
    what: "Draws 3D arrows from CM-107 showing velocity, aerodynamic drag deceleration, and bank-steered lift vector.",
    read: "Observe how rolling the capsule's bank angle rotates the lift vector up, sideways, or down to steer range and cap peak G-load.",
  },
  {
    key: "thrustAndRcsPlumes",
    label: "SPS / CM-RCS / Plasma",
    what: "Renders the AJ10-137 SPS vacuum plume during TEI & MCC-5, 16-jet SM-RCS / 12-jet CM-RCS attitude pulses, and hypersonic AVCOAT plasma sheath glow.",
    read: "Watch ionized plasma glow intensify past ~1,500 K during S-band blackout and subside ahead of drogue mortar firing.",
  },
  {
    key: "trajectoryRibbon",
    label: "Return Track Ribbon",
    what: "Traces Columbia's 3D return path from far-side lunar orbit TEI across cislunar space, down through atmospheric entry, and into the Pacific.",
    read: "Inspect the transearth transfer curve and lifting hypersonic deceleration arc.",
  },
  {
    key: "predictedPath",
    label: "Predicted Entry Arc",
    what: "Projects Columbia's forward transearth corridor or atmospheric lifting descent path toward the Pacific Recovery Zone.",
    read: "Verify Entry Interface corridor capture (-6.48° nominal) and predicted splashdown convergence on USS Hornet.",
  },
  {
    key: "starfield",
    label: "Inertial Starfield",
    what: "Renders the deep-space inertial star background occluded cleanly behind Earth and the Moon.",
    read: "Provides attitude reference during far-side TEI, PTC barbecue roll, SM jettison turnaround, and bank-angle reversals.",
  },
  {
    key: "bloomGlow",
    label: "HDR Vector Bloom",
    what: "Applies HDR phosphor vector bloom to bright SPS plumes, glowing AVCOAT plasma wakes, and recovery vectors.",
    read: "Disable for ultra-crisp raw hairlines or slightly lower GPU fill-rate on integrated graphics.",
  },
];

const LAUNCH_META: StageUiMeta = {
  descriptor: getStageDescriptor("LAUNCH_TLI"),
  selectable: true,
  defaultPreset: getDefaultPresetForStage("LAUNCH_TLI"),
  defaultPhase: "PRE_LAUNCH",
  brandTitle: "PERILUNE // SA-506 SATURN V",
  stageAccentClass: "is-active-launch",
  vehicleShortName: "SATURN V",
  vehicleFullName: "Saturn V SA-506",
  surfaceLabel: "EARTH SURF",
  surfaceName: "Earth's surface",
  siteStandbyLabel: "LC-39A PAD",
  altitudeStandbyLabel: "EARTH MSL",
  initialSoundTrackId: "launch-ascent",
  initialSoundTrackTitle: SOUNDTRACK_TRACKS["launch-ascent"].title,
  capabilities: {
    hasLandingRadar: false,
    hasLpd: false,
    hasRod: false,
    hasDpsThrottle: false,
    hasAero: true,
    hasLaunchStaging: true,
    hasCislunar: false,
    hasAscent: false,
    hasReentry: false,
    hasContactProbes: false,
    hasRrOverload: false,
    manualControlModes: ["PGNS_ATT_HOLD", "MANUAL_DIRECT"],
    availablePerturbations: [
      "j2Gravity",
      "coriolisAndCentrifugal",
      "cgShiftWithBurn",
      "sloshDamping",
    ],
    dskyMacros: LAUNCH_DSKY_MACROS,
  },
  cameras: LAUNCH_CAMERAS,
  overlays: LAUNCH_OVERLAYS,
  popupCopy: {
    stageTitle: "STAGE: APOLLO 11 SATURN V LAUNCH",
    stageTone: "amber",
    stageWhat:
      "Switches the Observatory to July 16, 1969 — Saturn V SA-506 launching Apollo 11 from KSC Launch Complex 39A to a 185.2 km Earth parking orbit.",
    stageActiveNow: "SATURN V LAUNCH STAGE ACTIVE",
    stageStandbyNow: "STANDBY — CLICK TO LAUNCH FROM LC-39A",
    stageActiveMeans:
      "Simulating 3-stage Saturn V ascent with real atmosphere, wind shear, Max-Q aerodynamics, TVC gimbals, and Earth orbit insertion.",
    stageStandbyMeans:
      "Click to launch Saturn V SA-506 from Kennedy Space Center Pad 39A on the primary continuous LC-39A → Moon → Pacific Splashdown mission (FULL_MISSION).",
    computerTitle: "IBM LVDC + CMC COLOSSUS",
    romWhat:
      "During Saturn V launch, IBM's Instrument Unit LVDC steers all 3 stages (S-IC tilt program, S-II/S-IVB IGM) and commands staging in AUTO, while the emulated Block II CMC (COLOSSUS-249) executes real opcodes in P11 Ascent Monitor on its own IMU.",
    romActiveMeans:
      "IBM LVDC is steering TVC & staging as LVDC PRIMARY while Block II CMC Colossus monitors ascent in P11 (DSKY V16/V06 N62) and stands ready to take over as CMC BACKUP in MANUAL.",
    autoWhat:
      "IBM LVDC flies all 3 Saturn V stages (S-IC tilt program, S-II/S-IVB IGM, cutoffs, and staging) as LVDC PRIMARY while Block II CMC monitors in P11 and scripted AutomatedCrew presses real DSKY keys (V16/V06 N62, KEY REL).",
    autoMeans:
      "LVDC PRIMARY is steering pitchover, IGM, center-engine cutoffs, and staging hands-off; CMC P11 monitors and AutomatedCrew keys the DSKY.",
    manualWhat:
      "Transfers Saturn V steering authority from LVDC PRIMARY to Block II CMC BACKUP (and yields DSKY control from AutomatedCrew) so your stick, keyboard, and DSKY inputs steer directly.",
    manualMeans:
      "CMC BACKUP is active — your stick, keyboard, and DSKY inputs command Saturn V through the Block II CMC hand-controller channel.",
    manualHint: "MANUAL KEYS: W/S PITCH · A/D ROLL · Q/E YAW",
    getWhat:
      "Official Apollo 11 mission clock counting hours:minutes:seconds since Saturn V liftoff from KSC LC-39A at 13:32:00 UTC on July 16, 1969.",
    getRead:
      "Matches Apollo 11 Launch milestones: 000:01:20 Max-Q, 000:02:42 S-IC Sep, 000:09:08 S-II Sep, 000:11:39 SECO-1 Orbit.",
    metWhat:
      "The clock counts down to T+0 on Pad 39A. The hold-down arms release as the F-1 engines build thrust.",
    metRead:
      "Compare MET against the ~11 min 40 s (~700 s) Saturn V ascent timeline to Earth Parking Orbit.",
    metZeroMeans: "At T+0 liftoff — five F-1 engines building full thrust on Pad 39A.",
    metCompletePhase: "EARTH_ORBIT",
    metCompletePrefix: "Earth Parking Orbit achieved at",
    metRunningSuffix: "seconds elapsed since Saturn V liftoff.",
    agcTabWhat:
      "Exposes the live Block II CMC Colossus (COLOSSUS-249) running P11 Ascent Monitor on its own IMU: 15-bit registers, Executive load, WAITLIST, opcode trace, I/O channels, and erasable RAM.",
    agcTabRead:
      "Watch authentic octal words and 15-bit hardware channel LEDs toggle as Colossus P11 monitors Saturn V ascent (and steers as CMC BACKUP in MANUAL).",
    guidanceTabTitle: "LVDC / ST-124M & P11 / IGM ASCENT GUIDANCE",
    guidanceTabWhat:
      "Inspects the Saturn V Instrument Unit IBM LVDC & ST-124M navigation (IGM steering, VG, TGO, IU discretes) alongside 3-axis TVC phase planes, Block II CMC P11 Ascent Monitor (Backup), and the CMC IMU.",
    guidanceTabRead:
      "Compare IBM LVDC primary steering and IU discretes against the Block II CMC P11 backup monitor and independent IMU.",
    guidanceTabMeans:
      "Currently displaying live IBM LVDC / ST-124M guidance, CMC P11 Ascent Monitor (Backup), phase planes, and CMC IMU sensors.",
    vehicleTabWhat:
      "Shows Saturn V SA-506's active flight computer authority, 3-stage propulsion status, Max-Q aerodynamics, wind shear asymmetry torque, F-1/J-2 TVC gimbals, stack mass/CG, and event log.",
    vehicleTabRead:
      "Compare Saturn V physical 6-DOF truth here against IBM LVDC guidance and what Block II CMC Colossus monitors inside AGC CORE.",
    vehicleTabMeans:
      "Currently displaying live 6-DOF Saturn V staging, aerodynamics, TVC gimbal, and mass telemetry.",
    controlAutoNote:
      "LVDC PRIMARY steering TVC & staging; CMC P11 monitoring + AutomatedCrew on DSKY. Switch to MANUAL for CMC BACKUP.",
    engineStopTitle: "MASTER STAGE ENGINE CUTOFF",
    engineStopWhat: "Commands immediate shutdown of the active Saturn V propulsion stage engines.",
    engineStopRead:
      "Use to test abort / premature cutoff dynamics during S-IC, S-II, or S-IVB powered ascent.",
    engineStopMeans: "Click to command immediate Saturn V active-stage engine cutoff.",
  },
};

const CISLUNAR_META: StageUiMeta = {
  descriptor: getStageDescriptor("CISLUNAR_LOI"),
  selectable: true,
  defaultPreset: getDefaultPresetForStage("CISLUNAR_LOI"),
  defaultPhase: "TLI_BURN",
  brandTitle: "PERILUNE // CSM-107 COLUMBIA",
  stageAccentClass: "is-active-cislunar",
  vehicleShortName: "CSM",
  vehicleFullName: "CSM-107 Columbia",
  surfaceLabel: "EARTH / MOON",
  surfaceName: "the nearest celestial body",
  siteStandbyLabel: "MOON TARGET",
  altitudeStandbyLabel: "ACTIVE SOI",
  initialSoundTrackId: "launch-climb",
  initialSoundTrackTitle: SOUNDTRACK_TRACKS["launch-climb"].title,
  capabilities: {
    hasLandingRadar: false,
    hasLpd: false,
    hasRod: false,
    hasDpsThrottle: false,
    hasAero: false,
    hasLaunchStaging: false,
    hasCislunar: true,
    hasAscent: false,
    hasReentry: false,
    hasContactProbes: false,
    hasRrOverload: false,
    manualControlModes: ["PGNS_AUTO", "PGNS_ATT_HOLD", "MANUAL_DIRECT"],
    availablePerturbations: ["j2Gravity", "cgShiftWithBurn"],
    dskyMacros: CISLUNAR_DSKY_MACROS,
  },
  cameras: CISLUNAR_CAMERAS,
  overlays: CISLUNAR_OVERLAYS,
  popupCopy: {
    stageTitle: "STAGE: TLI, TRANSLUNAR COAST & LOI-1",
    stageTone: "cyan",
    stageWhat:
      "Switches the Observatory to Apollo 11's Earth–Moon transfer: S-IVB Trans-Lunar Injection (TLI), CSM/LM TD&E docking, 73-hour 3-body translunar coast, MCC-2, far-side LOI-1, LM-5 undocking & gear deployment, and DOI burn.",
    stageActiveNow: "CISLUNAR & LOI STAGE ACTIVE",
    stageStandbyNow: "STANDBY — CLICK FOR TLI → MOON TRANSFER",
    stageActiveMeans:
      "Simulating Earth–Moon 3-body 6-DOF flight with S-IVB J-2 TLI, SM RCS TD&E docking, high-warp coast up to 4096×, and AJ10-137 SPS LOI-1 capture.",
    stageStandbyMeans:
      "Click to load CSM-107 Columbia + S-IVB in 185.2 km Earth Parking Orbit ready for TLI ignition (TLI_FULL).",
    computerTitle: "IBM LVDC (TLI) + CMC COLOSSUS",
    romWhat:
      "During S-IVB TLI, IBM's Instrument Unit LVDC steers the J-2 burn to the target Mission Control sent up and commands SECO-2 while Block II CMC (COLOSSUS-249) monitors in P15. After SECO-2 detachment, CMC Colossus flies Columbia: P20 TD&E under the crew's hand controllers, P00 Coast/PTC, and P40 SPS LOI-1.",
    romActiveMeans:
      "IBM LVDC guides S-IVB TLI (with CMC P15 monitoring / ready as CMC BACKUP in MANUAL while P15 runs); after SECO-2 separation, Block II CMC Colossus flies TD&E, coast, and LOI-1/LOI-2 until LM-5 Eagle's LGC takes over for undocking and DOI.",
    autoWhat:
      "IBM LVDC steers the S-IVB J-2 TLI burn and commands SECO-2, then Block II CMC Colossus takes 100% primary command for P20 TD&E docking, P00 Coast/PTC, and P40 SPS LOI-1 while scripted AutomatedCrew presses real DSKY keys (V16 N40, V16 N62, KEY REL).",
    autoMeans:
      "Autonomous cislunar flight active — LVDC steers S-IVB TLI until SECO-2, CMC Colossus flies TD&E, coast, and LOI-1, and AutomatedCrew keys the DSKY.",
    manualWhat:
      "Gives you the stick and the DSKY. The scripted crew stops, so keying in each burn from MESSAGES is up to you. The rocket's own computer still flies the TLI burn unless P15 is running on Columbia's, which then takes over as CMC BACKUP.",
    manualMeans:
      "Manual override active through Block II CMC — your stick, keyboard, and DSKY inputs command SM RCS / TVC directly.",
    manualHint: "MANUAL KEYS: W/S PITCH · A/D ROLL · Q/E YAW",
    getWhat:
      "Official Apollo 11 Ground Elapsed Time counting hours:minutes:seconds since liftoff on July 16, 1969 (TLI ignites at 02:44:16 GET, LOI-1 at ~75:49 GET).",
    getRead:
      "Matches Apollo 11 cislunar milestones: 02:44:16 TLI Ignition, ~03:15 TD&E Docking, ~61:39 Lunar SOI Entry, ~75:49 Far-Side LOI-1 Capture.",
    metWhat:
      "Cislunar stage elapsed time measured from T+00:00.0 (T-10 s prior to S-IVB TLI ignition at 02:44:06 GET).",
    metRead:
      "Tracks elapsed seconds across TLI (~350 s), TD&E, 73-hour translunar coast (warpable up to 4096×), and the ~368 s SPS LOI-1 burn.",
    metZeroMeans:
      "At T-10 s prior to S-IVB J-2 Trans-Lunar Injection ignition in 185.2 km Earth Parking Orbit.",
    metCompletePhase: "LUNAR_ORBIT",
    metCompletePrefix: "Lunar Orbit Insertion (LOI-1) achieved at",
    metRunningSuffix: "seconds elapsed in the Apollo 11 cislunar mission.",
    agcTabWhat:
      "Exposes the live Block II CMC Colossus (COLOSSUS-249) internals: 15-bit registers, Executive load, WAITLIST, opcode trace, I/O channels, and erasable RAM.",
    agcTabRead:
      "Watch authentic octal words and 15-bit hardware channel LEDs toggle as Colossus monitors P15 TLI and commands P20 TD&E, P00 Coast/PTC, and P40 LOI-1.",
    guidanceTabTitle: "LVDC (TLI) & CMC P15 / P40 CISLUNAR GUIDANCE",
    guidanceTabWhat:
      "Inspects IBM LVDC / ST-124M guidance during S-IVB TLI alongside 3-axis CMC/SM RCS phase planes, CMC P15 TLI Monitor / P20–P40 Primary Guidance, and CMC IMU gimbals & PIPAs.",
    guidanceTabRead:
      "Use this tab to compare LVDC TLI steering against CMC P15 Monitor, then track CMC P20/P40 primary guidance through TD&E, coast, and far-side LOI-1.",
    guidanceTabMeans:
      "Currently displaying live cislunar phase planes, LVDC TLI / CMC P15–P40 guidance targets, and CMC inertial platform sensors.",
    vehicleTabWhat:
      "Shows CSM-107 Columbia's active flight computer authority, stack configuration (S-IVB / TD&E / CSM+LM), Earth–Moon 3-body astrodynamics, far-side LOS status, J-2/SPS propulsion & gimbal, and 16-jet SM RCS.",
    vehicleTabRead:
      "Monitor Earth & Moon ranges, predicted lunar perilune, docking range/closure, and propellant reserves across S-IVB, SPS, and SM RCS.",
    vehicleTabMeans:
      "Currently displaying live 6-DOF CSM-107 Columbia stack, 3-body navigation, SPS/J-2 propulsion, and 16-jet SM RCS telemetry.",
    controlAutoNote:
      "LVDC steers S-IVB TLI, then CMC Colossus commands TD&E, Coast & LOI-1 with AutomatedCrew on DSKY. Switch to MANUAL for CMC override.",
    engineStopTitle: "MASTER J-2 / SPS ENGINE CUTOFF",
    engineStopWhat:
      "Commands immediate shutdown of the currently firing cislunar main engine (S-IVB J-2 during TLI or AJ10-137 SPS during MCC/LOI-1).",
    engineStopRead:
      "Use to test early TLI cutoff or under-burn LOI-1 capture dynamics in Earth–Moon 3-body space.",
    engineStopMeans: "Click to command immediate S-IVB J-2 or CSM SPS engine cutoff.",
  },
};

const DESCENT_META: StageUiMeta = {
  descriptor: getStageDescriptor("POWERED_DESCENT"),
  selectable: true,
  defaultPreset: getDefaultPresetForStage("POWERED_DESCENT"),
  defaultPhase: "PRE_PDI",
  brandTitle: "PERILUNE // LM-5 EAGLE",
  stageAccentClass: "is-active-auto",
  vehicleShortName: "LM",
  vehicleFullName: "LM-5 Eagle",
  surfaceLabel: "LUNAR SURF",
  surfaceName: "the lunar surface",
  siteStandbyLabel: "TRANQUILITY",
  altitudeStandbyLabel: "TERRAIN AGL",
  initialSoundTrackId: "descent-braking",
  initialSoundTrackTitle: SOUNDTRACK_TRACKS["descent-braking"].title,
  capabilities: {
    hasLandingRadar: true,
    hasLpd: true,
    hasRod: true,
    hasDpsThrottle: true,
    hasAero: false,
    hasLaunchStaging: false,
    hasCislunar: false,
    hasAscent: false,
    hasReentry: false,
    hasContactProbes: true,
    hasRrOverload: true,
    manualControlModes: ["PGNS_AUTO", "P66_ROD", "PGNS_ATT_HOLD", "MANUAL_DIRECT"],
    availablePerturbations: [
      "j2Gravity",
      "coriolisAndCentrifugal",
      "sloshDamping",
      "cgShiftWithBurn",
      "radarNoise",
      "rrSlewAlarm1202",
      "boulderFieldAtLanding",
    ],
    dskyMacros: DESCENT_DSKY_MACROS,
  },
  cameras: DESCENT_CAMERAS,
  overlays: DESCENT_OVERLAYS,
  popupCopy: {
    stageTitle: "STAGE: LUNAR POWERED DESCENT",
    stageTone: "cyan",
    stageWhat:
      "Switches the Observatory to July 20, 1969 — LM-5 Eagle executing Powered Descent from 15.2 km lunar perilune down to Tranquility Base.",
    stageActiveNow: "LUNAR DESCENT STAGE ACTIVE",
    stageStandbyNow: "STANDBY — CLICK FOR TRANQUILITY DESCENT",
    stageActiveMeans:
      "Simulating LM-5 Eagle powered descent with Block II AGC opcodes, 1202 alarms, 4-beam Landing Radar, and 4-leg touchdown physics.",
    stageStandbyMeans: "Click to load LM-5 Eagle at Powered Descent Initiation (PDI_FULL).",
    computerTitle: "BLOCK II LGC LUMINARY-099 ROM",
    romWhat:
      "Identifies the Block II Lunar Guidance Computer (LGC LUMINARY-099-PERILUNE) fixed rope memory running 100% primary closed-loop guidance across P63–P68 on the opcode emulator.",
    romActiveMeans:
      "Block II LGC Luminary 099 is 100% primary across P63–P68 (SERVICER, Klumpp guidance, and 3-axis DAP) executing closed-loop in the worker.",
    autoWhat:
      "Lets the Block II LGC (Luminary 099) fly 100% primary guidance across P63–P68 while scripted AutomatedCrew presses real DSKY keys (V16 N68 E and KEY REL to clear 1202/1201 alarms).",
    autoMeans:
      "LGC Luminary 099 is flying Eagle hands-off; AutomatedCrew monitors V16 N68 and clears 1202/1201 alarms via KEY REL.",
    manualWhat:
      "Gives you the stick and the DSKY, with Eagle in P66: you tilt it and set how fast it sinks. Before ignition, set the mode switch to PGNS AUTO, or the computer will not light the engine.",
    manualMeans:
      "Your stick, keyboard, and DSKY inputs are active through the AGC hardware hand-controller channel.",
    manualHint: "MANUAL KEYS: W/S PITCH · A/D ROLL · Q/E YAW",
    getWhat:
      "Official Apollo 11 mission clock counting hours:minutes:seconds since Saturn V liftoff on July 16, 1969 (PDI starts at 102:33:05).",
    getRead:
      "Matches historical Apollo 11 Air-to-Ground transcripts: 102:38:22 = 1202 Alarm, 102:42:19 = High Gate, 102:45:40 = Touchdown.",
    metWhat:
      "Local countdown/elapsed timer measured relative to Powered Descent Initiation (T+00:00.0 = DPS ignition).",
    metRead:
      "Compare MET against the ~12-minute (~720 s) powered descent timeline from orbit to Tranquility Base.",
    metZeroMeans: "At Powered Descent Initiation — descent engine burn is just starting.",
    metCompletePhase: "P68_LANDED",
    metCompletePrefix: "Descent completed at",
    metRunningSuffix: "seconds elapsed into the powered descent burn.",
    agcTabWhat:
      "Exposes the live Block II Apollo Guidance Computer internals: 15-bit registers, Executive load, WAITLIST, opcode trace, I/O channels, and erasable RAM.",
    agcTabRead:
      "Watch authentic octal words and 15-bit hardware channel LEDs toggle as Luminary flight software steers Eagle.",
    guidanceTabTitle: "DAP & KLUMPP GUIDANCE INSPECTOR",
    guidanceTabWhat:
      "Visualizes the 3-axis Digital Autopilot phase-plane switching laws, Klumpp polynomial guidance targets, IMU gimbals, and 4-beam Landing Radar.",
    guidanceTabRead:
      "Use this tab to understand *why* the AGC is firing RCS jets, throttling the DPS, or locking onto radar beams.",
    guidanceTabMeans:
      "Currently displaying live DAP phase planes, Klumpp state vector, and IMU/Radar sensors.",
    vehicleTabWhat:
      "Shows LM-5 Eagle's rigid-body flight profile, shifting mass/CG/inertia tensor, fuel slosh, DPS trim gimbal, 16 RCS jets, 4 landing legs, and event log.",
    vehicleTabRead:
      "Compare spacecraft physical truth here against what the AGC believes inside AGC CORE and DAP & GUIDANCE.",
    vehicleTabMeans:
      "Currently displaying live 6-DOF spacecraft propulsion, mass, and landing gear telemetry.",
    controlAutoNote: "AGC steering via DAP & Klumpp. Switch to MANUAL to grab stick.",
    engineStopTitle: "DPS ENGINE STOP PUSHBUTTON",
    engineStopWhat:
      "Master cockpit cutoff button that immediately shuts down the Descent Propulsion System engine.",
    engineStopRead:
      "Used right after CONTACT LIGHT (probes touching surface) or in an emergency. Do not press high above the Moon!",
    engineStopMeans: "Click to command immediate DPS shutdown.",
  },
};

const ASCENT_META: StageUiMeta = {
  descriptor: getStageDescriptor("LUNAR_ASCENT_RENDEZVOUS"),
  selectable: true,
  defaultPreset: getDefaultPresetForStage("LUNAR_ASCENT_RENDEZVOUS"),
  defaultPhase: "SURFACE_STAY",
  brandTitle: "PERILUNE // LM-5 ASCENT",
  stageAccentClass: "is-active-ascent",
  vehicleShortName: "LM ASCENT",
  vehicleFullName: "LM-5 Eagle Ascent Stage",
  surfaceLabel: "LUNAR SURF",
  surfaceName: "the lunar surface",
  siteStandbyLabel: "CSM-107",
  altitudeStandbyLabel: "LUNAR ALT",
  initialSoundTrackId: "descent-tranquility",
  initialSoundTrackTitle: SOUNDTRACK_TRACKS["descent-tranquility"].title,
  capabilities: {
    hasLandingRadar: false,
    hasLpd: false,
    hasRod: false,
    hasDpsThrottle: false,
    hasAero: false,
    hasLaunchStaging: false,
    hasCislunar: false,
    hasAscent: true,
    hasReentry: false,
    hasContactProbes: false,
    hasRrOverload: false,
    manualControlModes: ["PGNS_ATT_HOLD", "MANUAL_DIRECT"],
    availablePerturbations: ["j2Gravity", "coriolisAndCentrifugal", "cgShiftWithBurn"],
    dskyMacros: ASCENT_DSKY_MACROS,
  },
  cameras: ASCENT_CAMERAS,
  overlays: ASCENT_OVERLAYS,
  popupCopy: {
    stageTitle: "STAGE: LUNAR ASCENT & RENDEZVOUS",
    stageTone: "emerald",
    stageWhat:
      "Switches the Observatory to July 21, 1969 — LM-5 Eagle's Ascent Stage blasting off the left-behind Descent Stage at Tranquility Base, climbing into lunar orbit via P12 Powered Ascent, and executing Coelliptic Rendezvous (CSI → CDH → TPI 26.6° → TPF) to hard-dock with CSM-107 Columbia.",
    stageActiveNow: "LUNAR ASCENT & RENDEZVOUS ACTIVE",
    stageStandbyNow: "STANDBY — CLICK FOR LUNAR LIFTOFF & DOCKING",
    stageActiveMeans:
      "Simulating LM-5 Eagle Ascent Stage 6-DOF flight with pyrotechnic staging, fixed 15.57 kN RS-18 APS, 16-jet LM RCS, Rendezvous Radar tracking, and CSM-107 Columbia orbital docking.",
    stageStandbyMeans:
      "Click to jump to Tranquility Base ready for the live CSM-107 Columbia liftoff window (ASCENT_FULL).",
    computerTitle: "BLOCK II LGC LUMINARY (P12 / P32–P35)",
    romWhat:
      "Identifies the Block II Lunar Guidance Computer (LGC LUMINARY-099-PERILUNE) executing 100% primary closed-loop guidance across P12 Powered Ascent and P32–P35 Coelliptic Rendezvous on the opcode emulator.",
    romActiveMeans:
      "Block II LGC Luminary is 100% primary across P12 Powered Ascent, P32 CSI, P33 CDH, P34 TPI (26.6°) and P35 corrections, driving the RS-18 APS and 16-jet RCS through hardware I/O channels. The crew flies braking and docking by hand.",
    autoWhat:
      "Lets Block II LGC Luminary fly 100% primary ascent & coelliptic rendezvous guidance (P12 → P32 → P33 → P34 → P35) while the scripted crew keys the DSKY, throws the switches and flies the docking.",
    autoMeans:
      "The LGC flies liftoff and the burns that catch Columbia up. The scripted crew keys the DSKY and flies braking and docking by hand controller.",
    manualWhat:
      "Hands attitude and cutoff authority to manual pilot override (AutomatedCrew yields DSKY control to you) so your stick, keyboard, and DSKY inputs command Eagle's 16-jet LM RCS directly.",
    manualMeans:
      "Manual override active — your stick, keyboard, and DSKY inputs command Eagle's Ascent Stage attitude through the LGC hand-controller channel.",
    manualHint: "MANUAL KEYS: W/S PITCH · A/D ROLL · Q/E YAW",
    getWhat:
      "Official Apollo 11 Ground Elapsed Time counting hours:minutes:seconds since Saturn V liftoff on July 16, 1969 (Lunar Liftoff occurred at 124:22:00 GET; Hard Dock at ~128:03 GET).",
    getRead:
      "Matches Apollo 11 Lunar Ascent milestones: 124:22:00 Liftoff (P12), ~124:29 Orbit Insertion, ~125:19 CSI, ~126:17 CDH, ~127:03 TPI (26.6°), ~128:03 Hard Dock with Columbia.",
    metWhat:
      "Ascent & Rendezvous elapsed timer measured relative to the Stage 4 start / lunar liftoff epoch.",
    metRead:
      "Tracks the ~7 min 14 s RS-18 APS powered ascent burn and the ~3.5-hour coelliptic rendezvous sequence (warpable up to 1,024×).",
    metZeroMeans:
      "On Statio Tranquillitatis awaiting the live CSM-107 Columbia overflight liftoff window.",
    metCompletePhase: "DOCKED_LUNAR_ORBIT",
    metCompletePrefix: "Hard dock with CSM-107 Columbia confirmed at",
    metRunningSuffix: "seconds elapsed in Lunar Ascent & Rendezvous.",
    agcTabWhat:
      "Exposes the live Block II LGC Luminary internals during Lunar Ascent & Rendezvous: 15-bit registers, Executive load, WAITLIST, opcode trace, I/O channels, and erasable RAM.",
    agcTabRead:
      "Watch authentic octal words and 15-bit hardware channel LEDs toggle as Luminary steers P12 powered ascent and P32–P35 rendezvous.",
    guidanceTabTitle: "LGC P12 ASCENT & P32–P35 RENDEZVOUS GUIDANCE",
    guidanceTabWhat:
      "Visualizes the 3-axis LM Ascent DAP phase planes, Block II LGC P12 / P32–P35 active & upcoming maneuver targets, IMU gimbals, and Rendezvous Radar lock telemetry.",
    guidanceTabRead:
      "Track active program progression (P12 → P32 CSI → P33 CDH → P34 TPI → P35 corrections), VGO / TGO countdowns, and CSM-107 radar lock.",
    guidanceTabMeans:
      "Currently displaying live LM Ascent DAP phase planes, P12 / P32–P35 rendezvous guidance, and IMU / Rendezvous Radar sensors.",
    vehicleTabWhat:
      "Shows LM-5 Eagle Ascent Stage pyrotechnic staging status, fixed 15.57 kN RS-18 APS propulsion & propellant, Rendezvous Radar CSM-107 track (range, rate, elevation, phase, Δh, lunar orbit), 16-jet LM RCS, and mission continuity.",
    vehicleTabRead:
      "Watch the Descent Stage left behind at staging, track APS propellant depletion during P12, and monitor Columbia's 26.6° elevation rise for TPI.",
    vehicleTabMeans:
      "Currently displaying live 6-DOF LM-5 Ascent Stage staging, RS-18 APS propulsion, Rendezvous Radar track, and 16-jet RCS telemetry.",
    controlAutoNote:
      "LGC Luminary steering P12 Ascent & P32–P35 Rendezvous with AutomatedCrew on DSKY. Switch to MANUAL to grab stick.",
    engineStopTitle: "RS-18 APS ENGINE CUTOFF",
    engineStopWhat:
      "Master cockpit cutoff button that immediately shuts down the non-throttleable 15.57 kN RS-18 Ascent Propulsion System engine.",
    engineStopRead:
      "The RS-18 APS has fixed thrust and no throttle — cutting it off early during P12 ascent leaves Eagle suborbital!",
    engineStopMeans: "Click to command immediate RS-18 APS shutdown.",
  },
};

const RETURN_META: StageUiMeta = {
  descriptor: getStageDescriptor("TEI_REENTRY_SPLASHDOWN"),
  selectable: true,
  defaultPreset: getDefaultPresetForStage("TEI_REENTRY_SPLASHDOWN"),
  defaultPhase: "LM_JETTISON",
  brandTitle: "PERILUNE // CM-107 RETURN",
  stageAccentClass: "is-active-return",
  vehicleShortName: "CM-107",
  vehicleFullName: "CM-107 Columbia",
  surfaceLabel: "PACIFIC SURF",
  surfaceName: "the Pacific Ocean",
  siteStandbyLabel: "USS HORNET",
  altitudeStandbyLabel: "EARTH ALT",
  initialSoundTrackId: "cislunar-coast",
  initialSoundTrackTitle: SOUNDTRACK_TRACKS["cislunar-coast"].title,
  capabilities: {
    hasLandingRadar: false,
    hasLpd: false,
    hasRod: false,
    hasDpsThrottle: false,
    hasAero: false,
    hasLaunchStaging: false,
    hasCislunar: false,
    hasAscent: false,
    hasReentry: true,
    hasContactProbes: false,
    hasRrOverload: false,
    manualControlModes: ["PGNS_AUTO", "PGNS_ATT_HOLD", "MANUAL_DIRECT"],
    availablePerturbations: ["j2Gravity", "coriolisAndCentrifugal"],
    dskyMacros: RETURN_DSKY_MACROS,
  },
  cameras: RETURN_CAMERAS,
  overlays: RETURN_OVERLAYS,
  popupCopy: {
    stageTitle: "STAGE: TEI, REENTRY & PACIFIC SPLASHDOWN",
    stageTone: "violet",
    stageWhat:
      "Switches the Observatory to July 22–24, 1969 — CSM-107 Columbia jettisoning Eagle's Ascent Stage, firing the far-side AJ10-137 SPS for Trans-Earth Injection (TEI), coasting 60 hours across Earth–Moon space, jettisoning the Service Module, riding the ~2,700 K AVCOAT heat shield through S-band plasma blackout, and descending under 2 drogues & 3 Ringsail main chutes to Pacific splashdown near USS Hornet (CV-12).",
    stageActiveNow: "TEI, REENTRY & SPLASHDOWN ACTIVE",
    stageStandbyNow: "STANDBY — CLICK FOR EARTH RETURN & SPLASHDOWN",
    stageActiveMeans:
      "Simulating CSM-107 / CM-107 Columbia 6-DOF return flight: far-side TEI SPS burn, 3-body Transearth Coast (up to 4096×), SM jettison, hypersonic lifting bank-angle entry (L/D 0.30, AVCOAT ablation, S-band blackout), ELS parachutes, and Pacific splashdown.",
    stageStandbyMeans:
      "Click to load CSM-107 Columbia in 110 km lunar orbit ready for LM jettison and far-side Trans-Earth Injection (TEI_FULL).",
    computerTitle: "BLOCK II CMC COLOSSUS (P40 / P61–P67)",
    romWhat:
      "Identifies the Block II Command Module Computer (CMC COLOSSUS-249) executing 100% primary closed-loop guidance across P30/P40 TEI & MCC-5, P00 Transearth Coast, and P61–P67 lifting atmospheric entry via 12-jet CM-RCS bank control.",
    romActiveMeans:
      "Block II CMC Colossus is 100% primary across far-side TEI, Transearth Coast, SM jettison, and P63–P67 lifting reentry bank reversals, driving the SPS, 16-jet SM-RCS, and 12-jet CM-RCS through hardware I/O channels.",
    autoWhat:
      "Lets Block II CMC Colossus fly 100% primary return & entry guidance (P40 TEI → P00 Coast → P61/P62 SM Sep → P63/P64/P67 Lifting Entry & Chutes) while scripted AutomatedCrew enters real DSKY sequences (V16 N40, V16 N64, KEY REL).",
    autoMeans:
      "CMC Colossus is flying far-side TEI, Transearth Coast, lifting bank-angle entry, and Pacific splashdown hands-off while AutomatedCrew keys the DSKY.",
    manualWhat:
      "Gives you the stick and the DSKY, and your stick fires Columbia's thrusters directly. The scripted crew stops, so keying in each burn and the entry from MESSAGES is up to you.",
    manualMeans:
      "Manual override active — your stick, keyboard, and DSKY inputs command CM-107 Columbia's bank angle and attitude directly through the CMC hand-controller channel.",
    manualHint: "MANUAL KEYS: W/S PITCH · A/D ROLL (BANK) · Q/E YAW",
    getWhat:
      "Official Apollo 11 Ground Elapsed Time counting hours:minutes:seconds since Saturn V liftoff on July 16, 1969 (TEI ignited at 135:23:42 GET; Entry Interface at 195:03:05 GET; Splashdown at 195:18:35 GET).",
    getRead:
      "Matches Apollo 11 return milestones: 135:23:42 Far-Side TEI, ~155:24 Transearth Coast / MCC-5, 194:48 SM Jettison, 195:03:05 Entry Interface (400,000 ft), 195:18:35 Pacific Splashdown.",
    metWhat: "Return stage elapsed timer measured relative to Stage 5 start / far-side TEI epoch.",
    metRead:
      "Tracks the ~150 s TEI burn, ~60-hour Transearth Coast (warpable up to 4096×), and the ~15-minute atmospheric entry & parachute descent (clamped to 16× at Entry Interface).",
    metZeroMeans:
      "In 110 km lunar orbit aboard CSM-107 Columbia preparing for LM-5 jettison and far-side TEI.",
    metCompletePhase: "SPLASHDOWN",
    metCompletePrefix: "Pacific Ocean splashdown confirmed near USS Hornet at",
    metRunningSuffix: "seconds elapsed in TEI, Reentry & Splashdown.",
    agcTabWhat:
      "Exposes the live Block II CMC Colossus internals during TEI, Transearth Coast, and P61–P67 Atmospheric Entry: 15-bit registers, Executive load, WAITLIST, opcode trace, I/O channels, and erasable RAM.",
    agcTabRead:
      "Watch authentic octal words and 15-bit hardware channel LEDs toggle as Colossus steers far-side TEI and commands lifting bank-angle reversals through plasma reentry.",
    guidanceTabTitle: "CMC P40 TEI & P61–P67 ENTRY GUIDANCE",
    guidanceTabWhat:
      "Visualizes the 3-axis SM-RCS / 12-jet CM-RCS Digital Autopilot phase planes, Block II CMC P40 TEI & P61–P67 lifting entry guidance (bank command vs actual, EI corridor perigee & gamma), and CMC IMU gimbals & PIPAs.",
    guidanceTabRead:
      "Track active program progression (P40 TEI → P61 Entry Prep → P62 CM/SM Sep → P63 Entry Init → P64 Entry Guid → P67 Final Phase) and monitor bank-angle tracking in Earth Inertial and Pacific Recovery ENU frames.",
    guidanceTabMeans:
      "Currently displaying live CMC phase planes, P40 TEI / P61–P67 lifting entry bank guidance, EI corridor predictions, and IMU sensors.",
    vehicleTabWhat:
      "Shows CSM-107 / CM-107 Columbia return stack status (LM/SM jettison, AJ10-137 SPS), AVCOAT heat-shield temperature, stagnation heat flux, ablation, S-band comm blackout, G-load, bank/L/D, Earth Landing System parachutes (2 drogues, 3 Ringsail mains), USS Hornet range, 12-jet CM-RCS, and full 5-leg mission continuity.",
    vehicleTabRead:
      "Monitor AVCOAT temperature climbing past 2,700 K during S-band blackout, watch drogues deploy at 24,000 ft and 3 mains open at 10,000 ft, and track closing range to USS Hornet (CV-12).",
    vehicleTabMeans:
      "Currently displaying live 6-DOF CM-107 return propulsion, hypersonic AVCOAT thermal/aero telemetry, ELS parachutes, and recovery tracking.",
    controlAutoNote:
      "CMC Colossus steering P40 TEI & P61–P67 Lifting Entry via 12-jet CM-RCS with AutomatedCrew on DSKY. Switch to MANUAL to roll bank angle yourself.",
    engineStopTitle: "AJ10-137 SPS ENGINE CUTOFF",
    engineStopWhat:
      "Master cockpit cutoff button that immediately shuts down CSM-107 Columbia's 91.2 kN AJ10-137 Service Propulsion System engine during TEI or MCC-5.",
    engineStopRead:
      "Cutting off the SPS early during far-side TEI leaves Columbia short of lunar escape velocity! Inactive after Service Module jettison.",
    engineStopMeans: "Click to command immediate AJ10-137 SPS engine shutdown.",
  },
};

/**
 * Canonical UI metadata & capability registry indexed by `MissionStageId`.
 * All 5 Apollo 11 stages (`LAUNCH_TLI`, `CISLUNAR_LOI`, `POWERED_DESCENT`,
 * `LUNAR_ASCENT_RENDEZVOUS`, `TEI_REENTRY_SPLASHDOWN`) are backed directly by
 * `getStageDescriptor` / `getDefaultPresetForStage` from `../contracts` in chronological order.
 */
export const STAGE_UI_META: Readonly<Record<MissionStageId, StageUiMeta>> = {
  LAUNCH_TLI: LAUNCH_META,
  CISLUNAR_LOI: CISLUNAR_META,
  POWERED_DESCENT: DESCENT_META,
  LUNAR_ASCENT_RENDEZVOUS: ASCENT_META,
  TEI_REENTRY_SPLASHDOWN: RETURN_META,
};

/** Ordered list of playable mission stages displayed in the UI stage switcher. */
export const SELECTABLE_STAGE_IDS: readonly MissionStageId[] = (
  Object.keys(STAGE_UI_META) as MissionStageId[]
).filter((id) => STAGE_UI_META[id].selectable);

/** Safely look up `StageUiMeta` for a stage ID, falling back to `DEFAULT_STAGE_ID`. */
export function getStageUiMeta(stageId: MissionStageId | undefined): StageUiMeta {
  if (!stageId) {
    return STAGE_UI_META[DEFAULT_STAGE_ID];
  }
  return STAGE_UI_META[stageId] ?? STAGE_UI_META[DEFAULT_STAGE_ID];
}
