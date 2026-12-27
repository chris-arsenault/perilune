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
  EARTH_KSC_FRAME_DESCRIPTOR,
  MOON_TRANQUILITY_FRAME_DESCRIPTOR,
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
        "Watch R1 (Vi ft/s), R2 (Hdot ft/s), and R3 (H 0.1 nmi) populate as Colossus monitors the Saturn V ascent.",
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
      what: "Types the paced 7-key sequence (V-0-6-N-6-8-E) through CH15 to display Luminary Noun 68 landing telemetry (slant range, TGO, velocity/altitude).",
      howToRead:
        "Displays R1 slant range to target, R2 time-to-go / vertical rate, and R3 altitude / residual velocity.",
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
    what: "Fixed ground tracking camera positioned near Kennedy Space Center Pad 39A watching ignition, tower clear, and downrange ascent.",
    read: "Best for watching the 110.6 m Saturn V clear the Launch Umbilical Tower and pitch onto the 072° Apollo 11 azimuth.",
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

const LAUNCH_OVERLAYS: readonly StageOverlayMeta[] = [
  {
    key: "terrainContours",
    label: "Cape & Earth Horizon Grid",
    what: "Draws the KSC LC-39A launch pad apron, Cape Canaveral coastline reference, and curved Earth atmospheric horizon grid.",
    read: "Use the pad & horizon grid to gauge tower clearance, pitchover angle, and orbital altitude climb.",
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
      "Click to load Saturn V SA-506 on Kennedy Space Center Pad 39A (LAUNCH_FULL).",
    computerTitle: "CMC COLOSSUS / LVDC FLIGHT ROM",
    romWhat:
      "Identifies the Block II Apollo Command Module Computer (Colossus) & Saturn V Instrument Unit LVDC flight software executing closed-loop during launch.",
    romActiveMeans:
      "Saturn V Launch ascent guidance (P11 EOI Monitor, LVDC pitch program, IGM, and staging) is executing closed-loop in the worker.",
    autoWhat:
      "Lets the Saturn V Instrument Unit LVDC and CMC Colossus fly the entire 3-stage ascent end-to-end while mirroring steering commands on the HUD.",
    autoMeans:
      "LVDC pitch program, IGM steering, center-engine cutoffs, and stage separations are flying hands-off.",
    manualWhat:
      "Hands Saturn V attitude override authority to the cockpit hand controller so you can command manual pitch/roll/yaw rates or engine cutoff.",
    manualMeans:
      "Your stick, keyboard, and DSKY inputs are active through the CMC/LVDC hand-controller channel.",
    manualHint: "MANUAL KEYS: W/S PITCH · A/D ROLL · Q/E YAW",
    getWhat:
      "Official Apollo 11 mission clock counting hours:minutes:seconds since Saturn V liftoff from KSC LC-39A at 13:32:00 UTC on July 16, 1969.",
    getRead:
      "Matches Apollo 11 Launch milestones: 000:01:20 Max-Q, 000:02:42 S-IC Sep, 000:09:08 S-II Sep, 000:11:39 SECO-1 Orbit.",
    metWhat:
      "Launch elapsed time measured from T+00:00.0 liftoff (hold-down arm release at LC-39A).",
    metRead:
      "Compare MET against the ~11 min 40 s (~700 s) Saturn V ascent timeline to Earth Parking Orbit.",
    metZeroMeans: "At T+0 liftoff — five F-1 engines building full thrust on Pad 39A.",
    metCompletePhase: "EARTH_ORBIT",
    metCompletePrefix: "Earth Parking Orbit achieved at",
    metRunningSuffix: "seconds elapsed since Saturn V liftoff.",
    agcTabWhat:
      "Exposes the live Block II CMC Colossus internals: 15-bit registers, Executive load, WAITLIST, opcode trace, I/O channels, and erasable RAM.",
    agcTabRead:
      "Watch authentic octal words and 15-bit hardware channel LEDs toggle as Colossus P11 monitors Saturn V ascent.",
    guidanceTabTitle: "P11 / IGM ASCENT GUIDANCE & IMU INSPECTOR",
    guidanceTabWhat:
      "Visualizes the 3-axis TVC/attitude phase-plane response, Saturn V P11 / Iterative Guidance Mode (IGM) targets, and Instrument Unit IMU gimbals & PIPAs.",
    guidanceTabRead:
      "Use this tab to see how LVDC/IGM steers pitchover, nulls crossrange drift, and tracks the 185.2 km orbit insertion target.",
    guidanceTabMeans:
      "Currently displaying live ascent phase planes, P11/IGM steering targets, and IU/CMC inertial platform sensors.",
    vehicleTabWhat:
      "Shows Saturn V SA-506's 3-stage propulsion status, Max-Q aerodynamics, wind shear asymmetry torque, F-1/J-2 TVC gimbals, stack mass/CG, and event log.",
    vehicleTabRead:
      "Compare Saturn V physical 6-DOF truth here against what Colossus monitors inside AGC CORE and GUIDANCE.",
    vehicleTabMeans:
      "Currently displaying live 6-DOF Saturn V staging, aerodynamics, TVC gimbal, and mass telemetry.",
    controlAutoNote:
      "LVDC / Colossus steering via TVC & roll program. Switch to MANUAL for attitude override.",
    engineStopTitle: "MASTER STAGE ENGINE CUTOFF",
    engineStopWhat: "Commands immediate shutdown of the active Saturn V propulsion stage engines.",
    engineStopRead:
      "Use to test abort / premature cutoff dynamics during S-IC, S-II, or S-IVB powered ascent.",
    engineStopMeans: "Click to command immediate Saturn V active-stage engine cutoff.",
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
    hasContactProbes: true,
    hasRrOverload: true,
    manualControlModes: ["P66_ROD", "PGNS_ATT_HOLD", "MANUAL_DIRECT"],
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
    computerTitle: "BLOCK II AGC FIXED ROM",
    romWhat:
      "Identifies the clean-room Block II Apollo Guidance Computer flight software assembled into fixed rope memory and running live on the opcode emulator.",
    romActiveMeans:
      "Powered Descent software (P63–P68, SERVICER, Klumpp guidance, and 3-axis DAP) is executing closed-loop in the worker.",
    autoWhat:
      "Lets the Block II AGC and scripted Apollo 11 crew fly the entire descent end-to-end while mirroring computer inputs on the HUD.",
    autoMeans:
      "Onboard AGC guidance is flying Eagle hands-off and automatically clearing 1202/1201 alarms.",
    manualWhat:
      "Switches Eagle into P66 manual Rate-of-Descent authority so you can steer via the vector stick, keyboard, or DSKY keypad.",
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

const CISLUNAR_PLACEHOLDER_DESCRIPTOR: MissionStageDescriptor = {
  id: "CISLUNAR_LOI",
  label: "Apollo 11 Cislunar Coast & LOI",
  shortLabel: "CISLUNAR",
  primaryBody: "EARTH",
  frame: EARTH_KSC_FRAME_DESCRIPTOR,
  activeVehicle: "CSM_COLUMBIA",
  flightComputer: "CMC_COLOSSUS",
  presets: ["ORBIT_INSERT"],
  maxTimeScale: 1000,
  defaultControlMode: { AUTO: "PGNS_AUTO", MANUAL: "PGNS_ATT_HOLD" },
};

const ASCENT_PLACEHOLDER_DESCRIPTOR: MissionStageDescriptor = {
  id: "LUNAR_ASCENT_RENDEZVOUS",
  label: "Apollo 11 Lunar Ascent & Rendezvous",
  shortLabel: "ASCENT",
  primaryBody: "MOON",
  frame: MOON_TRANQUILITY_FRAME_DESCRIPTOR,
  activeVehicle: "LM_EAGLE_ASCENT",
  flightComputer: "LGC_LUMINARY",
  presets: ["PDI_FULL"],
  maxTimeScale: 16,
  defaultControlMode: { AUTO: "PGNS_AUTO", MANUAL: "PGNS_ATT_HOLD" },
};

const REENTRY_PLACEHOLDER_DESCRIPTOR: MissionStageDescriptor = {
  id: "TEI_REENTRY_SPLASHDOWN",
  label: "Apollo 11 TEI, Reentry & Splashdown",
  shortLabel: "REENTRY",
  primaryBody: "EARTH",
  frame: EARTH_KSC_FRAME_DESCRIPTOR,
  activeVehicle: "CSM_COLUMBIA",
  flightComputer: "CMC_COLOSSUS",
  presets: ["ORBIT_INSERT"],
  maxTimeScale: 16,
  defaultControlMode: { AUTO: "PGNS_AUTO", MANUAL: "PGNS_ATT_HOLD" },
};

/**
 * Canonical UI metadata & capability registry indexed by `MissionStageId`.
 * Implemented stages (`LAUNCH_TLI`, `POWERED_DESCENT`) are backed directly by
 * `getStageDescriptor` / `getDefaultPresetForStage` from `../contracts`.
 */
export const STAGE_UI_META: Readonly<Record<MissionStageId, StageUiMeta>> = {
  LAUNCH_TLI: LAUNCH_META,
  POWERED_DESCENT: DESCENT_META,
  CISLUNAR_LOI: {
    ...LAUNCH_META,
    descriptor: CISLUNAR_PLACEHOLDER_DESCRIPTOR,
    selectable: false,
    brandTitle: "PERILUNE // CSM-107 COLUMBIA",
    vehicleShortName: "CSM",
    vehicleFullName: "CSM-107 Columbia",
    initialSoundTrackId: "launch-orbit",
    initialSoundTrackTitle: SOUNDTRACK_TRACKS["launch-orbit"].title,
    capabilities: { ...LAUNCH_META.capabilities, hasAero: false },
  },
  LUNAR_ASCENT_RENDEZVOUS: {
    ...DESCENT_META,
    descriptor: ASCENT_PLACEHOLDER_DESCRIPTOR,
    selectable: false,
    brandTitle: "PERILUNE // LM-5 EAGLE ASCENT",
    capabilities: {
      ...DESCENT_META.capabilities,
      hasLandingRadar: false,
      hasLpd: false,
      hasRod: false,
      hasDpsThrottle: false,
      hasContactProbes: false,
    },
  },
  TEI_REENTRY_SPLASHDOWN: {
    ...LAUNCH_META,
    descriptor: REENTRY_PLACEHOLDER_DESCRIPTOR,
    selectable: false,
    brandTitle: "PERILUNE // CSM-107 COLUMBIA",
    vehicleShortName: "CM",
    vehicleFullName: "Apollo 11 Command Module",
  },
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
