/**
 * Guidance, Digital Autopilot (DAP), mission timeline, and Worker <-> UI
 * telemetry contracts for Perilune.
 */

import type { CrewSwitchId, TranslationInput } from "./physics";
import type { AgcSnapshot, DskyKey } from "./agc";
import type { AscentPhase, AscentRendezvousTelemetry, AscentScenarioPreset } from "./ascent";
import type { CislunarPhase, CislunarScenarioPreset, CislunarTelemetry } from "./cislunar";
import type { CrewTelemetry, OperationMode } from "./crew";
import type {
  LaunchPhase,
  LaunchScenarioPreset,
  LaunchVehicleTelemetry,
  PoweredDescentPreset,
} from "./launch";
import type { LvdcSnapshot } from "./lvdc";
import type { Quat, Vec3 } from "./math";
import type { ContinuousMissionPreset, MissionContinuityTelemetry } from "./mission";
import type {
  CrewTapeEvent,
  ManualControlInput,
  PerturbationConfig,
  TerrainPatchMeta,
  VehicleState6Dof,
} from "./physics";
import type { ReceivedMessageView } from "./received";
import type { ReentryPhase, ReentryScenarioPreset, ReentryTelemetry } from "./reentry";
import type { CompanionBodyState, MissionStageDescriptor, MissionStageId } from "./stages";

/** Powered Descent guidance phase (Luminary 099 programs P63–P68, P70/71), Saturn V Launch, Cislunar, or Ascent/Rendezvous phase. */
export type GuidancePhase =
  | "PRE_PDI"
  | "P63_BRAKING"
  | "P64_APPROACH"
  | "P65_AUTO_LAND"
  | "P66_TERMINAL"
  | "P68_LANDED"
  | "ABORT"
  | "LM_UNDOCKING"
  | "DOI_BURN"
  | LaunchPhase
  | CislunarPhase
  | AscentPhase
  | ReentryPhase;

/** Active flight control authority mode. */
export type ControlMode = "PGNS_AUTO" | "PGNS_ATT_HOLD" | "P66_ROD" | "MANUAL_DIRECT";

/** Entry-point scenario presets for instant exploration of key Apollo 11 moments. */
export type SimScenarioPreset =
  | PoweredDescentPreset
  | LaunchScenarioPreset
  | CislunarScenarioPreset
  | AscentScenarioPreset
  | ReentryScenarioPreset
  | ContinuousMissionPreset;

/** Allan Klumpp quartic/quadratic Powered Descent / Launch guidance telemetry. */
export interface KlumppState {
  /** Active AGC/CMC program number (e.g., P11/P12/P15 launch & TLI, P20/P30/P40 orbital, P61–P68 landing, P70/P71 abort). */
  program: number;
  /** Time-to-go to active phase target (s). */
  tgoSec: number;
  /** Active guidance target position in ENU frame (m). */
  targetPosEnuM: Vec3;
  /** Active guidance target velocity in ENU frame (m / s). */
  targetVelEnuMps: Vec3;
  /** Commanded net acceleration vector in ENU frame (m / s^2). */
  commandedAccelEnuMps2: Vec3;
  /** Commanded DPS thrust vector in ENU frame (N). */
  commandedThrustEnuN: Vec3;
  /** Desired LM attitude quaternion aligning `+Z` thrust axis with commanded thrust. */
  commandedAttitude: Quat;
  /** Commanded DPS throttle fraction in `[0, 1]`. */
  commandedThrottle: number;
  /**
   * Landing Point Designator (LPD) elevation look angle below LM forward `+X` window axis (deg).
   * Displayed on Commander window scale (`0`..`45` deg) during P64 approach.
   */
  lpdAngleDeg: number;
  /** Projected landing point on lunar terrain corresponding to current LPD target (m). */
  lpdTargetEnuM: Vec3;
  /** Cumulative P64 LPD redesignation offset `[east, north]` from nominal site (m). */
  redesignationOffsetEnuM: readonly [number, number];
  /** Attitude error `[rollErr, pitchErr, yawErr]` in body frame (deg). */
  attitudeErrorDeg: Vec3;
}

/** Single sample on a Digital Autopilot (DAP) phase-plane plot `(e, e_dot)`. */
export interface DapPhasePoint {
  /** Attitude error `e` (deg). */
  angleErrorDeg: number;
  /** Angular rate error `e_dot` (deg / s). */
  rateErrorDegPerSec: number;
  /** Jet firing state: `-1` negative torque jet, `0` coast/deadband, `+1` positive torque jet. */
  firing: -1 | 0 | 1;
}

/** Phase-plane switching state for a single LM control axis (Pitch, Roll, or Yaw). */
export interface DapAxisPhasePlane {
  axis: "PITCH" | "ROLL" | "YAW";
  current: DapPhasePoint;
  /** Recent phase-plane trajectory history for oscilloscope persistence trail. */
  trail: readonly DapPhasePoint[];
  /** Deadband half-width (deg; tight ~0.3 deg in powered flight, wide ~5.0 deg). */
  deadbandDeg: number;
  /** Maximum coast rate limit (deg / s). */
  rateLimitDegPerSec: number;
  /**
   * Switching curves of the flight software: jets fire outside
   * `e = +-deadband + w * switchLinearSec + w|w| * switchQuadSec2PerDeg` (deg, deg / s).
   */
  switchLinearSec: number;
  switchQuadSec2PerDeg: number;
}

/** Three-axis LM Digital Autopilot phase-plane telemetry. */
export interface DapPhasePlaneState {
  pitch: DapAxisPhasePlane;
  roll: DapAxisPhasePlane;
  yaw: DapAxisPhasePlane;
  wideDeadband: boolean;
  minImpulseMode: boolean;
}

/** Structured telemetry event recorded in the mission event log. */
export interface MissionEvent {
  id: string;
  missionTimeSec: number;
  kind: "PHASE" | "STAGE" | "ALARM" | "RADAR" | "PROP" | "CONTACT" | "CREW" | "DSKY";
  severity: "info" | "warn" | "critical" | "success";
  title: string;
  detail: string;
}

/** Performance diagnostics from the simulation Web Worker. */
export interface SimPerfStats {
  /** Wall-clock compute time of the most recent physics+AGC tick (ms). */
  stepMs: number;
  /** AGC Memory Cycle Times executed during the most recent tick. */
  agcCyclesPerStep: number;
  /** Target UI render frame rate (Hz). */
  fpsTarget: number;
}

/** Full immutable telemetry snapshot broadcast from simulation worker to UI and renderer. */
export interface ObservatorySnapshot {
  /** Active mission stage & coordinate reference frame descriptor. */
  stage: MissionStageDescriptor;
  /** Secondary / companion vehicles in the active reference frame (e.g. CSM Columbia). */
  companionBodies?: readonly CompanionBodyState[];
  /** Saturn V launch-stage propulsion, staging, and atmospheric telemetry (present during launch). */
  launch?: LaunchVehicleTelemetry;
  /** Cislunar 3-body navigation, propulsion, docking, and LOS telemetry (present during TLI/Coast/LOI). */
  readonly cislunar?: CislunarTelemetry;
  /** Lunar Ascent & Rendezvous propulsion, CSM radar, and docking telemetry (present during Stage 4). */
  readonly ascent?: AscentRendezvousTelemetry;
  /** TEI, Transearth Coast, atmospheric reentry, parachute & splashdown telemetry (present during Stage 5). */
  readonly reentry?: ReentryTelemetry;
  /** IBM Saturn V LVDC + ST-124M flight computer telemetry (present during Saturn V Launch & S-IVB TLI). */
  readonly lvdc?: LvdcSnapshot;
  /** Unified continuous-mission continuity, propellant tree, and dynamic maneuver telemetry. */
  readonly mission?: MissionContinuityTelemetry;
  /** Mission time since PDI (s). */
  simTimeSec: number;
  paused: boolean;
  /** Simulation time multiplier (e.g., `0.25`, `0.5`, `1`, `2`, `4`, `8`). */
  timeScale: number;
  /** True when adaptive AUTO time warp is active (cruises fast, slows near mission events). */
  autoTimeScale?: boolean;
  phase: GuidancePhase;
  controlMode: ControlMode;
  perturbations: PerturbationConfig;
  vehicle: VehicleState6Dof;
  klumpp: KlumppState;
  dap: DapPhasePlaneState;
  agc: AgcSnapshot;
  crew: CrewTelemetry;
  events: readonly MissionEvent[];
  /**
   * Mission Control's messages that have reached the spacecraft, oldest first. Nothing that is
   * still on its way, was lost, or exists only on the ground.
   */
  received?: readonly ReceivedMessageView[];
  activeCrewCallout: CrewTapeEvent | null;
  /** Downsampled historical flight path positions in ENU frame (m). */
  trajectoryHistoryEnuM: readonly Vec3[];
  /** Predicted forward trajectory to touchdown in ENU frame (m). */
  predictedTrajectoryEnuM: readonly Vec3[];
  perf: SimPerfStats;
}

/** Discriminated union of commands sent from the React UI to the simulation Web Worker. */
export type SimCommand =
  | {
      type: "INIT";
      stageId?: MissionStageId;
      preset?: SimScenarioPreset;
      perturbations?: Partial<PerturbationConfig>;
    }
  | { type: "LOAD_STAGE"; stageId: MissionStageId; preset?: SimScenarioPreset }
  | { type: "SET_PAUSED"; paused: boolean }
  | { type: "STEP_SINGLE_CYCLE" }
  | { type: "STEP_FRAME"; dtSec: number }
  | { type: "SET_TIME_SCALE"; timeScale: number }
  | { type: "SET_AUTO_TIME_SCALE"; enabled: boolean }
  | { type: "LOAD_PRESET"; preset: SimScenarioPreset }
  | { type: "DSKY_KEY"; key: DskyKey }
  | { type: "SET_OPERATION_MODE"; mode: OperationMode }
  | { type: "SET_CONTROL_MODE"; mode: ControlMode }
  | { type: "SET_MANUAL_INPUT"; input: Partial<ManualControlInput> }
  | { type: "SET_TRANSLATION"; translation: TranslationInput }
  | { type: "OPERATE_SWITCH"; switch: CrewSwitchId }
  | { type: "SET_PERTURBATIONS"; perturbations: Partial<PerturbationConfig> }
  | { type: "INJECT_RR_OVERLOAD" }
  | { type: "REDESIGNATE_LPD"; downrangeClicks: number; crossrangeClicks: number }
  | { type: "ROD_CLICK"; deltaClicks: number }
  | { type: "ENGAGE_P66" }
  /** The button latches. `pressed: false` lets it out again, which only Eagle's can do. */
  | { type: "ENGINE_STOP"; pressed?: boolean }
  /** The guarded CM/SM SEP switches. */
  | { type: "SEPARATE_SM" };

/** Discriminated union of messages broadcast from the simulation Web Worker to the React UI. */
export type WorkerToUiMessage =
  | {
      type: "READY";
      romName: string;
      romVersion: string;
      terrainMeta: TerrainPatchMeta | null;
      stage: MissionStageDescriptor;
    }
  | {
      type: "SNAPSHOT";
      /** First sample after loading a stage or preset, even at the same clock reading. */
      loaded?: boolean;
      snapshot: ObservatorySnapshot;
    }
  | {
      type: "ERROR";
      message: string;
      stack?: string;
    };
