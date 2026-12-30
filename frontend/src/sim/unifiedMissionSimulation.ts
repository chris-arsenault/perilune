/**
 * Unified Zero-Reset Continuous Apollo 11 Mission Simulation Controller
 * (KSC LC-39A T+0 -> Saturn V Ascent -> Earth Parking Orbit -> Dynamic LVDC TLI ->
 * TD&E -> 73h Translunar Coast & MCC-2 -> Far-Side LOI-1 & LOI-2 -> LM-5 Undocking &
 * Landing Gear Deploy -> DOI Burn -> Powered Descent P63/P64/P65/P68 -> Statio Tranquillitatis).
 *
 * CORE ARCHITECTURAL INVARIANTS:
 * - Zero background state resets and zero checkpoint value-warping across all 3 legs!
 * - Exact invertible coordinate transforms at Handoff 1 (`EARTH_KSC_ENU -> EARTH_INERTIAL`)
 *   and Handoff 2 (`MOON_INERTIAL -> MOON_TRANQUILITY_ENU`), preserving exact 3D inertial
 *   state, total vehicle mass, full propellant tree, and strictly monotonic GET.
 * - Strict Block II AGC hardware boundary: ZERO mid-flight `cpu.memory.erasable` writes;
 *   memory is only written when a jump-in preset sets up its computer. Eagle's LGC is switched on
 *   at undocking with nothing but the time, takes its state vector from Mission Control's digital
 *   uplink (`INLINK`/`UPRUPT`), and runs without a restart to touchdown.
 * - Strict IBM Saturn V LVDC boundary: ZERO truth position/velocity in `LvdcLaunchSensors`
 *   or `LvdcTliSensors`; independent ST-124M inertial navigation throughout Launch & TLI.
 * - `AutomatedCrew` presses genuine DSKY keys across all legs in `AUTO` and yields
 *   immediately to the user in `MANUAL`.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import {
  APOLLO11_TPI_TRANSFER_ANGLE_RAD,
  APS_ISP_VAC_SEC,
  buildCislunarAttitude,
  CislunarPhysicsEngine,
  CISLUNAR_CMC_REFSMMAT,
  clamp,
  landingSitePlatform,
  LmOrbitPhysicsEngine,
  quatMul,
  CmReentryPhysicsEngine,
  composeRcsChannelWords,
  computeAscentRcsChannelWords,
  computeCdhBurnPlanMci,
  computeCduGimbalAngles,
  computeCislunarGravityEci,
  computeCsiBurnPlanMci,
  computeEarthGravityEnu,
  computeLmAscentMassProperties,
  computeLunarLiftoffWindowSec,
  computeLunarOrbitElements,
  predictCislunarTrajectoryEci,
  computeLunarOrbitalElementsMci,
  computeMidcourseRendezvousTrimMci,
  computeP12AscentSteering,
  computeRendezvousGeometryMci,
  computeSoloCsmDryMassKg,
  computeTpfBrakingDeltaVMci,
  computeTpiBurnPlanMci,
  convertAscentStateToLunarOrbitMci,
  convertLaunchStateToCislunarInitial,
  convertLunarOrbitToLmInitial,
  createAscentPresetInitialState,
  createPresetInitialState,
  createInitialFullPropellantTree,
  createInitialRcsJets,
  createInitialSmRcsJets,
  createSaturnVPresetInitialCondition,
  getEarthAltitudeM,
  getMoonStateEci,
  lookThroughDockingSight,
  getTerrainMeta,
  getTranquilityBasisMci,
  isOccultedByMoon,
  LM_RCS_4JET_TRANSLATION_THRUST_N,
  LM5_APS_PROP_INITIAL_KG,
  LM5_DPS_FUEL_INITIAL_KG,
  LM5_DPS_OXIDIZER_INITIAL_KG,
  LM5_DRY_PLUS_ASCENT_KG,
  LM5_RCS_PROP_INITIAL_KG,
  LmAscentPhysicsEngine,
  LmPhysicsEngine,
  LUNAR_DOCKING_MAX_RANGE_M,
  LUNAR_DOCKING_MAX_SPEED_MPS,
  mat3MulVec,
  mat3Transpose,
  moonInertialToTranquilityEnu,
  predictEntryInterfaceEci,
  quatDerivative,
  quatInvRotateVec,
  quatNormalize,
  quatRotateVec,
  quatToEulerZYX,
  rk4CombineVec3,
  SaturnVPhysicsEngine,
  stepMciOrbitalBody,
  torquePlatform,
  torqueToYAxis,
  tranquilityEnuToMoonInertial,
  vecAdd,
  vecAddScaled,
  vecCross,
  vecDistance,
  vecDot,
  vecNorm,
  vecNormalize,
  vecScale,
  vecSub,
  type AscentPhysicsStepResult,
  type CislunarActuatorCommand,
  type CislunarStepResult,
  type CmReentryStepResult,
  type CsiBurnPlanMci,
  type EntryInterfacePrediction,
  type LmAscentActuatorCommand,
  type LunarLiftoffWindowPlan,
  type P12AscentSteeringOutput,
  type SaturnVActuatorCommand,
  type SaturnVStepResult,
  type TpiBurnPlanMci,
  alignmentErrorDeg,
  alignmentFromMarks,
  chooseStars,
  LUNAR_EQUATOR_FRAME,
  torqueToAlignment,
  type Star,
} from "../physics";
import {
  PDI_MAX_ALTITUDE_M,
  formatAlarmCode,
  P63_REFUSAL_ALARMS,
  programAlarmMeaning,
  AgcChannelIds,
  CISLUNAR_LOI_STAGE,
  CM_REENTRY_SPEC,
  CSM_SPEC,
  DEFAULT_PERTURBATIONS,
  DEG_TO_RAD,
  EARTH_INERTIAL_FRAME_DESCRIPTOR,
  EARTH_RADIUS,
  EARTH_RECOVERY_FRAME_DESCRIPTOR,
  LAUNCH_COUNTDOWN_SEC,
  LAUNCH_TLI_STAGE,
  LM_ASCENT_SPEC,
  LUNAR_ASCENT_RENDEZVOUS_STAGE,
  LUNAR_SOI_RADIUS_M,
  MOON_INERTIAL_FRAME_DESCRIPTOR,
  MOON_MU,
  MOON_RADIUS,
  POWERED_DESCENT_STAGE,
  RAD_TO_DEG,
  SATURN_V_STAGES,
  SIVB_TLI_SPEC,
  STANDARD_G0,
  TEI_REENTRY_SPLASHDOWN_STAGE,
  ZERO_VEC3,
  type AgcRomImage,
  type AscentManeuverId,
  type AscentPhase,
  type AscentRendezvousTelemetry,
  type AscentScenarioPreset,
  type CelestialBodyId,
  type CislunarEngineId,
  type CislunarScenarioPreset,
  type CislunarStackConfig,
  type CislunarTelemetry,
  type CompanionBodyState,
  type CrewKeypress,
  type CrewTapeEvent,
  type CrewTaskId,
  type DpsState,
  type DskyKey,
  type GuidancePhase,
  type LaunchScenarioPreset,
  type LaunchVehicleTelemetry,
  type LgcLoadStatus,
  type LvdcAuthority,
  type MissionContinuityTelemetry,
  type MissionEvent,
  type MissionLegId,
  type MissionStageDescriptor,
  type MutableFullVehiclePropellantTree,
  type ObservatorySnapshot,
  type ControlMode,
  type OperationMode,
  type PerturbationConfig,
  type PoweredDescentPreset,
  type Quat,
  type RcsJetState,
  type ReentryPhase,
  type ReentryScenarioPreset,
  type ReentryTelemetry,
  type SimScenarioPreset,
  type SaturnVStageIndex,
  type TerrainPatchMeta,
  type Vec3,
  type VehicleState6Dof,
  formatGet,
  type BurnId,
  type EntryPad,
  type GroundMessage,
  type ManeuverPad,
  type Mat3,
  type CrewSwitchId,
} from "../contracts";
import {
  APOLLO11_PROCEDURES,
  ASCENT_MILESTONE_KEYS,
  AutomatedCrew,
  entryPadKeys,
  maneuverPadKeys,
  PlatformTurn,
  platformTorqueKeys,
  PadBook,
  buildAscentCrewCallout,
  buildContinuousCrewCallout,
  buildReentryCrewCallout,
  dapEquivalentStick,
  DockingPilot,
  gimbalEquivalentStick,
  injectionPadKeys,
  LAUNCH_PROCEDURES,
  PARKING_ORBIT_KEYS,
  REENTRY_MILESTONE_KEYS,
  SELECT_P66_KEYS,
  SELECT_P00_KEYS,
  START_PTC_KEYS,
  type AscentMilestoneCalloutId,
  type ContinuousMilestoneCalloutId,
  type ReentryMilestoneCalloutId,
  ignitionTimeKeys,
  SELECT_P63_KEYS,
} from "../crew";
import { CISLUNAR_SUBPHASE } from "../fsw";
import { LVDC_ROLL_TORQUE_FULL_SCALE_NM } from "../lvdc";
import { predictTrajectory, withTargetRanges } from "./agcDownlink";
import {
  BaseStageSimulation,
  FIXED_TICK_SEC,
  type StageComputerHandle,
  type StageSpecificCommand,
} from "./baseSimulation";
import { CislunarComputerHarness } from "./cislunarComputerHarness";
import {
  ascentCheckpoint,
  cislunarCheckpoint,
  columbiaAt,
  FLIGHT_PLAN,
  flightPlanPad,
  lunarOrbitCheckpoint,
  MissionControl,
  planEntry,
  returnCheckpoint,
  SEPARATION_BEFORE_ENTRY_SEC,
  stateUplink,
  type TrackedPhase,
  type TrajectoryState,
} from "../mission-control";
import { RadioLink, TelemetryLink } from "../radio";
import { LuminaryLgcHarness } from "./computerHarness";
import { FlightRecorder } from "./flightRecorder";
import { InstrumentUnit, launchPlatform } from "./instrumentUnit";
import { LaunchComputerHarness } from "./launchComputerHarness";
import { MissionLog } from "./missionLog";
import { ProgramRequest } from "./programRequest";
import { RendezvousRadarInterference } from "./rendezvousRadar";
import { computeContinuousAutoTimeScale } from "./timeWarp";
import {
  AFTER_UPLINK_SEC,
  P61_LEAD_SEC,
  P62_LEAD_SEC,
  PAD_ENTRY_LEAD_SEC,
  PLATFORM_SIGHTINGS_SEC,
  PLATFORM_TORQUE_MARGIN_SEC,
  platformTurnSec,
  TLI_PAD_ENTRY_LEAD_SEC,
} from "./crewTimetable";
import { ReceivedMessages } from "./receivedMessages";
import { UplinkReceiver } from "./uplinkReceiver";

// ---------------------------------------------------------------------------
// Constants & Preset Classification
// ---------------------------------------------------------------------------

const LAUNCH_PRESETS: ReadonlySet<string> = new Set<LaunchScenarioPreset>([
  "LAUNCH_FULL",
  "MAX_Q",
  "STAGING_S1C",
  "SII_BURN",
  "ORBIT_INSERT",
]);

const CISLUNAR_PRESETS: ReadonlySet<string> = new Set<CislunarScenarioPreset>([
  "TLI_FULL",
  "TLI_BURN",
  "TDE_DOCKING",
  "TRANSLUNAR_COAST",
  "LOI_BURN",
]);

const DESCENT_PRESETS: ReadonlySet<string> = new Set<PoweredDescentPreset>([
  "PDI_FULL",
  "ALARM_1202",
  "HIGH_GATE_P64",
  "LOW_GATE_P66",
  "FINAL_HOVER",
]);

const ASCENT_PRESETS: ReadonlySet<string> = new Set<AscentScenarioPreset>([
  "ASCENT_FULL",
  "ASCENT_LIFTOFF",
  "CSI_BURN",
  "TPI_RENDEZVOUS",
  "LUNAR_DOCKING",
]);

const REENTRY_PRESETS: ReadonlySet<string> = new Set<ReentryScenarioPreset>([
  "TEI_FULL",
  "TRANSEARTH_COAST",
  "SM_JETTISON",
  "ENTRY_INTERFACE",
  "CHUTES_SPLASHDOWN",
]);

/** Stage 4 descriptor with `MOON_INERTIAL` reference frame after Handoff 3 (orbital rendezvous & docking). */
const LUNAR_ASCENT_ORBIT_STAGE: MissionStageDescriptor = {
  ...LUNAR_ASCENT_RENDEZVOUS_STAGE,
  frame: MOON_INERTIAL_FRAME_DESCRIPTOR,
};

/** Stage 5 descriptor during ECI lunar-orbit TEI, Transearth Coast, MCC-5 & SM Jettison. */
const RETURN_ECI_STAGE: MissionStageDescriptor = {
  ...TEI_REENTRY_SPLASHDOWN_STAGE,
  frame: EARTH_INERTIAL_FRAME_DESCRIPTOR,
  maxTimeScale: 4096,
};

/** Stage 5 descriptor during `EARTH_RECOVERY_ENU` atmospheric entry, parachutes & splashdown. */
const RETURN_ENTRY_STAGE: MissionStageDescriptor = {
  ...TEI_REENTRY_SPLASHDOWN_STAGE,
  frame: EARTH_RECOVERY_FRAME_DESCRIPTOR,
  maxTimeScale: 16,
};

/** Viewing hold in `DOCKED_LUNAR_ORBIT` before seamless `ASCENT -> RETURN` handoff (s). */
const DOCKED_HOLD_BEFORE_RETURN_SEC = 15.0;

/** Eagle against Columbia while docked: turned half round about the shared X axis. */
const LM_DOCKED_ATTITUDE: Quat = [0, 1, 0, 0];

/** Keying a turn of the platform, and the ship catching up with it (s). */
const PLATFORM_KEYING_SEC = 15;
/** The ship is steady enough to sight on a star. Holding an attitude keeps it below this (deg/s). */
const SIGHTING_RATE_LIMIT_DPS = 0.25;
/** An alignment this close needs no more turning (deg). */
const ALIGNED_DEG = 0.02;
/** The largest torquing angle a DSKY register takes. A longer turn is keyed in two goes (deg). */
const TORQUE_LIMIT_DEG = 99.999;

/** A gimbal angle as it is keyed in: to 0.01 deg, below 360. */
const formatGimbalDeg = (deg: number): string =>
  ((Math.round(deg * 100) % 36_000) / 100).toFixed(2);

/** What the crew does next to prepare the entry. */
type EntryCrewStep = "PLATFORM" | "P61" | "P62" | "SEPARATE" | "DONE";

type CoastBurnId = "MCC2" | "LOI1" | "LOI2" | "TEI" | "MCC5";

const FLOWN_BY_SIMULATOR = "Flown by the simulator, not yet by the flight computer.";
const BURN_NAMES: Readonly<Record<BurnId, string>> = {
  TLI: "TLI",
  MCC2: "MCC-2",
  LOI1: "LOI-1",
  LOI2: "LOI-2",
  DOI: "DOI",
  TEI: "TEI",
  MCC5: "MCC-5",
};
/** The latest that P62 may wait for a star sighting: the ship still has to turn (s before separation). */
const P62_LATEST_LEAD_SEC = 100;
/** Farthest from the Earth's surface that the capsule can be flown on its own (m). */
const CAPSULE_MAX_ALTITUDE_M = 10_000_000;
/** Event horizon while the platform turns in lunar orbit, which holds automatic warp at 8x (s). */
const PLATFORM_WATCH_SEC = 200;
/** How long the crew stays after cutoff, or waits for a late ignition, before moving on (s). */
const BURN_WATCH_SEC = 30;
/** One revolution of a low lunar orbit (s). In orbit, a burn can always be put off by one. */
const LUNAR_REVOLUTION_SEC = 7_100;

/** Why Mission Control sees no way down from an orbit, given the height descent would start at. */
function noDescentReason(altitudeM: number | null): string {
  if (altitudeM === null) return "this orbit does not come over the landing site from the east.";
  if (altitudeM < 0) return "this orbit meets the surface before descent can start, too low.";
  const verdict = altitudeM > PDI_MAX_ALTITUDE_M ? "too high" : "too low";
  return `Eagle would be ${(altitudeM / 1000).toFixed(1)} km up where descent has to start, ${verdict}.`;
}
/** Automatic warp stays low for this long after somebody at the page presses a DSKY key (s). */
const TYPING_PAUSE_SEC = 60;
/** A burn keyed by hand may light this far ahead of its PAD and still be that burn (s). */
const HAND_KEYED_EARLY_SEC = 3_600;
/** How far a keyed burn may be from its PAD's size and still be that burn: a part of it, or m/s. */
const SAME_BURN_SIZE_FRACTION = 0.25;
const SAME_BURN_SIZE_MPS = 1;
/** SM RCS propellant at which the jets no longer fire (kg). */
const SM_RCS_EMPTY_KG = 1e-6;
/** How long after the last key, or the end of a platform turn, somebody may still be at it (s). */
const HAND_WORK_SEC = 300;
/** Ignition time that never comes (s). */
const NEVER_SEC = 1e9;
/** In orbit with nothing scheduled, automatic warp goes as if the next event were this far off (s). */
const NOTHING_DUE_SEC = 7_200;
/** Time allowed to turn the docked stack to a burn attitude (s). */
/** Largest gap between perilune and apolune in an orbit called circular (m). */
const CIRCULAR_ORBIT_SPREAD_M = 30_000;
/** The landing-site alignment Eagle's platform is given before undocking. */
const LM_PLATFORM = landingSitePlatform(FLIGHT_PLAN.landingSec);
/** S-IVB propellant left when the J-2 can no longer run (kg). */
const S4B_DEPLETED_KG = 1;
/** Farthest splashdown from the ship that still counts as on target (m). */
const RECOVERY_ZONE_RADIUS_M = 25_000;
/** The liftoff window search starts this long before the planned liftoff (s). */
const LIFTOFF_WINDOW_LEAD_SEC = 3_600;

/** High-warp 3-body Transearth Coast substep ceiling (s). */
const RETURN_HIGH_WARP_DEEP_SUBSTEP_SEC = 30.0;

/** High-warp lunar-orbit coast substep before TEI (s). */
const RETURN_HIGH_WARP_ORBIT_SUBSTEP_SEC = 2.0;

/** Idle Descent Propulsion System state enforced on every Stage 4 snapshot (Descent Stage left behind). */
const IDLE_DPS_STATE: DpsState = {
  armed: false,
  ignited: false,
  throttleCmd: 0,
  throttleActual: 0,
  thrustN: 0,
  massFlowKgPerSec: 0,
  ispSec: 0,
  gimbalPitchRad: 0,
  gimbalRollRad: 0,
  gimbalPitchCmdRad: 0,
  gimbalRollCmdRad: 0,
  chamberTempK: 280,
  exhaustPlumeFactor: 0,
};

/** Tranquility Base touchdown hold in `P68_LANDED` before seamless transition to Stage 4 `SURFACE_STAY` (s). */
const LANDED_HOLD_BEFORE_ASCENT_SEC = 15.0;

/** Lead time before Stage 4 liftoff window at which high-warp surface stay returns to 40 Hz ticks (s). */
const ASCENT_STAY_EXIT_BEFORE_LIFTOFF_SEC = 25.0;

/** Lead time before orbital rendezvous maneuvers at which high-warp coast returns to 40 Hz ticks (s). */
const ASCENT_COAST_EXIT_LEAD_SEC = 30.0;

/** Settling duration in EARTH_ORBIT after SECO-1 before exact Handoff 1 into ECI EPO coast (s). */
const EPO_HANDOFF_SETTLE_SEC = 15.0;

/** High-warp coast substeps (s). */
const HIGH_WARP_TRANSLUNAR_SUBSTEP_SEC = 10.0;
const HIGH_WARP_ORBIT_SUBSTEP_SEC = 2.0;

/** Lead time before MCC-2 at which high-warp coast returns to 40 Hz ticks (s). */
const COAST_EXIT_BEFORE_CREW_SEC = 30;

/** Slowest roll the crew takes for an established PTC (rad/s). */
const PTC_ESTABLISHED_RAD_S = (0.2 * Math.PI) / 180;
/**
 * Rate on any axis under which the CMC has the ship held (rad/s). Its limit cycle stays below this
 * in both configurations, and a long step leaves out the rest of that cycle.
 */
const HELD_RAD_S = (0.15 * Math.PI) / 180;
/** Eagle turning no faster than this is held (rad/s). */
const EAGLE_HELD_RAD_S = (0.5 * Math.PI) / 180;
/** Rate across the roll axis that the CMC goes on taking out in PTC: 3 of its counts (rad/s). */
const PTC_WOBBLE_RAD_S = (0.33 * Math.PI) / 180;
/** Lead time before the crew or the LVDC next acts at which EPO coast returns to 40 Hz ticks (s). */
const EPO_COAST_EXIT_BEFORE_EVENT_SEC = 10;
/** How long after the planned ignition the crew gives up on an injection that has not come (s). */
const TLI_OVERDUE_SEC = 15;

/** Time needed to key a PAD into the CMC again (s). P40 refuses the burn if the turn takes longer. */
const PAD_REKEY_SEC = 30;
/** Time needed to key in the DOI PAD (s). */
const DOI_PAD_ENTRY_SEC = 30.0;
/** Time allowed for keying in the descent ignition time (s). */
const DESCENT_PAD_ENTRY_SEC = 15.0;
/** 40 Hz ticks resume this long before P63, for the LGC to bring its state vector up to date (s). */
const COAST_EXIT_BEFORE_P63_SEC = 30.0;
/** Reported while Eagle's crew or computer is at work, to hold the time scale at 8x (s). */
const EAGLE_BUSY_EVENT_SEC = 100;

/** Landing gear deployment duration during LM_UNDOCKING (s). */
const LM_GEAR_DEPLOY_DURATION_SEC = 25.0;

/** Coast time between lightweight AGC monitor updates during high-warp coast (s). */
const COAST_AGC_MONITOR_INTERVAL_SEC = 60.0;
const COAST_AGC_MONITOR_MCTS = 1_000;

/** Deterministic trajectory predictor refresh intervals (s). */
const ACTIVE_PREDICT_INTERVAL_SEC = 5.0;
const COAST_PREDICT_INTERVAL_DEEP_SEC = 600.0;
const COAST_PREDICT_INTERVAL_SOI_SEC = 60.0;

const PREDICTED_LAUNCH_ARC_POINTS = 64;

type CislunarSubMode =
  | "EPO_COAST"
  | "AGC_TLI_TDE_COAST"
  | "SPS_TLI_COMPLETION"
  | "LOI1_AGC"
  | "LOI2_COAST"
  | "LOI2_AGC"
  | "CIRCULAR_ORBIT"
  | "LM_UNDOCKING"
  | "DOI_BURN"
  | "DOI_COAST_TO_PDI"
  | "LM_ORBIT"
  | "LM_LOST";

type AscentSubMode =
  | "SURFACE_STAY"
  | "ASCENT_BURN"
  | "COAST_TO_CSI"
  | "CSI_BURN"
  | "COAST_TO_CDH"
  | "CDH_BURN"
  | "COAST_TO_TPI"
  | "TPI_BURN"
  | "COAST_TO_TPF"
  | "TPF_BRAKING"
  | "LUNAR_DOCKING"
  | "DOCKED_LUNAR_ORBIT";

type ReturnSubMode =
  | "LM_JETTISON"
  | "TEI_BURN"
  | "TRANSEARTH_COAST"
  | "MCC_RETURN_BURN"
  | "SM_JETTISON"
  | "ATMOSPHERIC_ENTRY";

interface AscentOrbitBodyMci {
  posMci: Vec3;
  velMci: Vec3;
  attMci: Quat;
  omegaBody: Vec3;
}

interface AscentRcsBurnState {
  readonly maneuver: AscentManeuverId;
  readonly label: string;
  readonly dirMci: Vec3;
  readonly targetDvMps: number;
  dvDoneMps: number;
  elapsedSec: number;
}

interface FreeBodyEciState {
  posEci: Vec3;
  velEci: Vec3;
  attitude: Quat;
  omegaBody: Vec3;
}

// ---------------------------------------------------------------------------
// Pure Math & Trajectory Helpers
// ---------------------------------------------------------------------------

function stepReturn3BodyEci(
  pos: Vec3,
  vel: Vec3,
  t: number,
  h: number,
  pert: Pick<PerturbationConfig, "j2Gravity">,
  thrustAccelFn?: (p: Vec3, v: Vec3, tEval: number) => Vec3
): { readonly pos: Vec3; readonly vel: Vec3 } {
  const halfH = 0.5 * h;

  const g1 = computeCislunarGravityEci(pos, t, pert);
  const a1 = thrustAccelFn ? vecAdd(g1, thrustAccelFn(pos, vel, t)) : g1;

  const p2 = vecAddScaled(pos, vel, halfH);
  const v2 = vecAddScaled(vel, a1, halfH);
  const g2 = computeCislunarGravityEci(p2, t + halfH, pert);
  const a2 = thrustAccelFn ? vecAdd(g2, thrustAccelFn(p2, v2, t + halfH)) : g2;

  const p3 = vecAddScaled(pos, v2, halfH);
  const v3 = vecAddScaled(vel, a2, halfH);
  const g3 = computeCislunarGravityEci(p3, t + halfH, pert);
  const a3 = thrustAccelFn ? vecAdd(g3, thrustAccelFn(p3, v3, t + halfH)) : g3;

  const p4 = vecAddScaled(pos, v3, h);
  const v4 = vecAddScaled(vel, a3, h);
  const g4 = computeCislunarGravityEci(p4, t + h, pert);
  const a4 = thrustAccelFn ? vecAdd(g4, thrustAccelFn(p4, v4, t + h)) : g4;

  return {
    pos: rk4CombineVec3(pos, vel, v2, v3, v4, h),
    vel: rk4CombineVec3(vel, a1, a2, a3, a4, h),
  };
}

function predictReturnEciArc(
  pos0: Vec3,
  vel0: Vec3,
  t0: number,
  pert: Pick<PerturbationConfig, "j2Gravity">,
  isLunarOrbit: boolean
): Vec3[] {
  const pts: Vec3[] = [pos0];
  let pos = pos0;
  let vel = vel0;
  let t = t0;
  const eiRadius = EARTH_RADIUS + CM_REENTRY_SPEC.entryInterfaceAltM;

  if (isLunarOrbit) {
    const dt = 150;
    for (let i = 0; i < 48; i++) {
      const next = stepReturn3BodyEci(pos, vel, t, dt, pert);
      pos = next.pos;
      vel = next.vel;
      t += dt;
      pts.push(pos);
    }
    return pts;
  }

  const tEnd = t0 + 80 * 3600;
  let stepsSinceEmit = 0;
  for (let i = 0; i < 640 && t < tEnd && pts.length < 96; i++) {
    const rE = vecNorm(pos);
    if (rE <= eiRadius) break;
    const rM = vecDistance(pos, getMoonStateEci(t).positionEciM);
    const h = rE < 12_000_000 ? 30 : rE < 40_000_000 ? 120 : rM < 10_000_000 ? 90 : 450;
    const next = stepReturn3BodyEci(pos, vel, t, h, pert);
    pos = next.pos;
    vel = next.vel;
    t += h;
    stepsSinceEmit += 1;
    if (stepsSinceEmit >= 4 || vecNorm(pos) <= eiRadius) {
      pts.push(pos);
      stepsSinceEmit = 0;
    }
  }
  return pts;
}

function predictReturnEntryArc(posEnu: Vec3, splashedDown: boolean): Vec3[] {
  if (splashedDown) return [posEnu];
  const pts: Vec3[] = [posEnu];
  const segments = 18;
  for (let i = 1; i <= segments; i++) {
    const u = i / segments;
    const oneMinusU = 1 - u;
    pts.push([
      posEnu[0] * oneMinusU,
      posEnu[1] * oneMinusU,
      Math.max(0, posEnu[2] * oneMinusU * oneMinusU),
    ]);
  }
  return pts;
}

function rk4Step3BodyPointMass(
  pos: Vec3,
  vel: Vec3,
  t: number,
  h: number,
  pert: Pick<PerturbationConfig, "j2Gravity">,
  thrustAccelEci: Vec3 = ZERO_VEC3
): { readonly pos: Vec3; readonly vel: Vec3 } {
  const halfH = 0.5 * h;
  const a1 = vecAdd(computeCislunarGravityEci(pos, t, pert), thrustAccelEci);
  const p2 = vecAddScaled(pos, vel, halfH);
  const v2 = vecAddScaled(vel, a1, halfH);
  const a2 = vecAdd(computeCislunarGravityEci(p2, t + halfH, pert), thrustAccelEci);
  const p3 = vecAddScaled(pos, v2, halfH);
  const v3 = vecAddScaled(vel, a2, halfH);
  const a3 = vecAdd(computeCislunarGravityEci(p3, t + halfH, pert), thrustAccelEci);
  const p4 = vecAddScaled(pos, v3, h);
  const v4 = vecAddScaled(vel, a3, h);
  const a4 = vecAdd(computeCislunarGravityEci(p4, t + h, pert), thrustAccelEci);
  return {
    pos: rk4CombineVec3(pos, vel, v2, v3, v4, h),
    vel: rk4CombineVec3(vel, a1, a2, a3, a4, h),
  };
}

function predictLaunchOrbitalArc(
  vehicle: VehicleState6Dof,
  launch: LaunchVehicleTelemetry,
  perturbations: PerturbationConfig
): Vec3[] {
  const points: Vec3[] = [vehicle.positionEnuM];
  let pos: Vec3 = vehicle.positionEnuM;
  let vel: Vec3 = vehicle.velocityEnuMps;

  if (!launch.holdDownReleased) {
    return points;
  }

  const poweredBoost =
    launch.activeStage < 4 &&
    launch.enginesActive > 0 &&
    launch.engineThrustN > 1_000 &&
    vehicle.mass.totalMassKg > 1_000;

  if (!poweredBoost && Math.hypot(vel[0], vel[1], vel[2]) < 10) {
    return points;
  }

  const horizonSec = poweredBoost
    ? launch.activeStage === 1
      ? 45
      : launch.activeStage === 2
        ? 90
        : 120
    : launch.activeStage === 4
      ? 900
      : 180;
  const h = horizonSec / PREDICTED_LAUNCH_ARC_POINTS;
  const halfH = 0.5 * h;

  const bodyZEnu = quatRotateVec(vehicle.attitude, [0, 0, 1]);
  const thrustDir0 = vecNormalize(bodyZEnu, [0, 0, 1]);
  const m0 = Math.max(1_000, vehicle.mass.totalMassKg);
  const dryFloor = Math.max(1_000, m0 - Math.max(0, launch.stagePropellantKg));
  const mdot =
    poweredBoost && launch.engineIspSec > 10
      ? launch.engineThrustN / (launch.engineIspSec * STANDARD_G0)
      : 0;

  const evalAccel = (p: Vec3, v: Vec3, tElapsed: number): Vec3 => {
    const g = computeEarthGravityEnu(p, v, perturbations);
    if (!poweredBoost) return g;
    const mNow = Math.max(dryFloor, m0 - mdot * tElapsed);
    if (mNow <= dryFloor + 1) return g;
    const aThrust = launch.engineThrustN / mNow;
    const vMag = Math.hypot(v[0], v[1], v[2]);
    let dx = thrustDir0[0];
    let dy = thrustDir0[1];
    let dz = thrustDir0[2];
    if (vMag > 25) {
      const blend = clamp(tElapsed / horizonSec, 0, 1) * (launch.activeStage === 1 ? 0.55 : 0.35);
      dx = dx * (1 - blend) + (v[0] / vMag) * blend;
      dy = dy * (1 - blend) + (v[1] / vMag) * blend;
      dz = dz * (1 - blend) + (v[2] / vMag) * blend;
      const dMag = Math.hypot(dx, dy, dz);
      if (dMag > 1e-6) {
        dx /= dMag;
        dy /= dMag;
        dz /= dMag;
      }
    }
    return [g[0] + dx * aThrust, g[1] + dy * aThrust, g[2] + dz * aThrust];
  };

  for (let i = 0; i < PREDICTED_LAUNCH_ARC_POINTS; i++) {
    const t0 = i * h;
    const a1 = evalAccel(pos, vel, t0);
    const p2 = vecAddScaled(pos, vel, halfH);
    const v2 = vecAddScaled(vel, a1, halfH);
    const a2 = evalAccel(p2, v2, t0 + halfH);
    const p3 = vecAddScaled(pos, v2, halfH);
    const v3 = vecAddScaled(vel, a2, halfH);
    const a3 = evalAccel(p3, v3, t0 + halfH);
    const p4 = vecAddScaled(pos, v3, h);
    const v4 = vecAddScaled(vel, a3, h);
    const a4 = evalAccel(p4, v4, t0 + h);

    pos = rk4CombineVec3(pos, vel, v2, v3, v4, h);
    vel = rk4CombineVec3(vel, a1, a2, a3, a4, h);
    const r = Math.hypot(pos[0], pos[1], pos[2] + EARTH_RADIUS);
    if (r < EARTH_RADIUS) {
      const scale = EARTH_RADIUS / Math.max(1, r);
      points.push([pos[0] * scale, pos[1] * scale, (pos[2] + EARTH_RADIUS) * scale - EARTH_RADIUS]);
      break;
    }
    points.push(pos);
  }
  return points;
}

function predictOrbitalLunarArcEci(
  pos0: Vec3,
  vel0: Vec3,
  t0: number,
  horizonSec: number,
  pert: Pick<PerturbationConfig, "j2Gravity">,
  samples = 80
): Vec3[] {
  const pts: Vec3[] = [pos0];
  let pos = pos0;
  let vel = vel0;
  let t = t0;
  const h = Math.max(1, horizonSec / Math.max(1, samples - 1));
  for (let i = 1; i < samples; i++) {
    const substeps = Math.max(1, Math.ceil(h / 10));
    const subH = h / substeps;
    for (let s = 0; s < substeps; s++) {
      const next = rk4Step3BodyPointMass(pos, vel, t, subH, pert);
      pos = next.pos;
      vel = next.vel;
      t += subH;
    }
    pts.push(pos);
  }
  return pts;
}

function predictAscentOrbitalArcMci(
  pos0: Vec3,
  vel0: Vec3,
  horizonSec: number,
  j2Gravity: boolean,
  samples = 72
): Vec3[] {
  const pts: Vec3[] = [pos0];
  let pos = pos0;
  let vel = vel0;
  const h = Math.max(1, horizonSec / Math.max(1, samples - 1));
  for (let i = 1; i < samples; i++) {
    const next = stepMciOrbitalBody(pos, vel, h, j2Gravity, ZERO_VEC3, 15.0);
    pos = next.posMciM;
    vel = next.velMciMps;
    pts.push(pos);
  }
  return pts;
}

function makeAscentTranslationRcsJets(
  template: readonly RcsJetState[],
  thrustN: number,
  thrustDirBody: Vec3 = [0, 0, 1]
): RcsJetState[] {
  const firing = thrustN > 1;
  if (!firing) {
    return template.map((jet) => ({
      ...jet,
      firing: false,
      dutyCycle: 0,
      thrustN: 0,
    }));
  }
  const dirUnit = vecNormalize(thrustDirBody, [0, 0, 1]);
  const alignedCount = template.reduce(
    (count, jet) => count + (vecDot(jet.forceDirBody, dirUnit) > 0.35 ? 1 : 0),
    0
  );
  const activeCount = Math.max(1, alignedCount);
  return template.map((jet) => {
    const proj = vecDot(jet.forceDirBody, dirUnit);
    const active = proj > 0.35;
    return {
      ...jet,
      firing: active,
      dutyCycle: active ? clamp(proj, 0.25, 1) : 0,
      thrustN: active ? thrustN / activeCount : 0,
    };
  });
}

// ---------------------------------------------------------------------------
// UnifiedMissionSimulation
// ---------------------------------------------------------------------------

/**
 * Seamless zero-reset continuous Apollo 11 mission controller spanning all 4 legs
 * (`LAUNCH` -> `CISLUNAR` -> `DESCENT` -> `ASCENT`) through one `MissionStageController` interface.
 */
export class UnifiedMissionSimulation extends BaseStageSimulation {
  public readonly terrainMeta: TerrainPatchMeta = getTerrainMeta();

  // Sub-engines & flight computers for all 5 mission legs
  private readonly launchPhysics: SaturnVPhysicsEngine;
  private readonly cislunarPhysics: CislunarPhysicsEngine;
  private readonly cislunarComputer = new CislunarComputerHarness();
  /** The same computer and platform, wired for the launch. */
  private readonly launchComputer = new LaunchComputerHarness(this.cislunarComputer.cpu, () =>
    this.cislunarComputer.readPlatform()
  );
  private readonly lmPhysics: LmPhysicsEngine;
  private readonly ascentPhysics: LmAscentPhysicsEngine;
  private readonly reentryPhysics: CmReentryPhysicsEngine;
  private readonly descentComputer = new LuminaryLgcHarness();
  private readonly instrumentUnit = new InstrumentUnit();
  private readonly rendezvousRadar = new RendezvousRadarInterference();

  // Scripted Apollo 11 crews for each leg
  private readonly launchCrew = new AutomatedCrew(LAUNCH_PROCEDURES);
  private readonly cislunarCrew = new AutomatedCrew([]);
  private readonly dockingPilot = new DockingPilot((id, keys) => {
    const { missionTimeSec } = this.cislunarStep.state;
    this.cislunarCrew.scheduleProcedure({ id, missionTimeSec, keys });
  });
  private readonly descentCrew = new AutomatedCrew(APOLLO11_PROCEDURES);
  private readonly ascentCrew = new AutomatedCrew([]);
  private readonly returnCrew = new AutomatedCrew([]);

  // Unified event log + per-leg trajectory history recorders
  private readonly eventRecorder = new FlightRecorder({
    idPrefix: "mission-evt",
    maxEvents: 120,
    maxHistoryPoints: 500,
    minSpacingFn: (pos) => {
      if (this.activeLeg === "LAUNCH") {
        const alt = getEarthAltitudeM(pos);
        return alt < 2_000 ? 50 : alt < 50_000 ? 1_000 : 12_000;
      }
      if (
        this.activeLeg === "CISLUNAR" ||
        (this.activeLeg === "RETURN" && this.returnMode !== "ATMOSPHERIC_ENTRY")
      ) {
        const rE = vecNorm(pos);
        if (rE < 15_000_000) return 50_000;
        if (rE > 320_000_000) return 100_000;
        return 2_000_000;
      }
      if (this.activeLeg === "RETURN" && this.returnMode === "ATMOSPHERIC_ENTRY") {
        const alt = pos[2];
        return alt < 10_000 ? 250 : 12_000;
      }
      if (this.activeLeg === "ASCENT" && this.isAscentInMciOrbit()) {
        return 10_000;
      }
      return 100;
    },
  });
  private readonly descentLog = new MissionLog();

  // Active leg & continuous mission state
  private activeLeg: MissionLegId = "LAUNCH";
  private currentPreset: SimScenarioPreset = "FULL_MISSION";
  private handoffCount = 0;
  private perturbations: PerturbationConfig;
  private propTree: MutableFullVehiclePropellantTree = { ...createInitialFullPropellantTree() };

  // Leg 1 (Launch) state
  private launchStep!: SaturnVStepResult;
  private epoSettleElapsedSec = 0;
  private prevLaunchStage: SaturnVStageIndex = 1;
  private prevHoldDownReleased = false;
  private prevTowerCleared = false;
  private prevCenterCutoff = false;
  private prevInterstageAttached = true;
  private prevLesAttached = true;
  private maxQLogged = false;

  // Leg 2 (Cislunar) state
  private cislunarStep!: CislunarStepResult;
  private cislunarMode: CislunarSubMode = "EPO_COAST";
  private isDynamicContinuousCislunar = true;
  private radio = new RadioLink();
  private missionControl = new MissionControl(() => undefined);
  private crewPads = new PadBook();
  /** What the page shows of the messages aboard. */
  private received = new ReceivedMessages();
  /** Eagle's digital uplink, straight into the LGC. */
  private eagleUplink = new UplinkReceiver();
  /** When the crew has finished keying in the descent ignition time, once they have started. */
  private descentPadKeyedSec: number | null = null;
  /** When to see whether the LGC took the uplink, and whether it did not. */
  private eagleLoadCheckSec: number | null = null;
  private eagleLoadFailed = false;
  private eagleDownlink = new TelemetryLink<LgcLoadStatus>();
  private p63Request = new ProgramRequest(63);
  /** P63 was running in orbit when last seen, on its way to ignition. */
  private eagleInP63 = false;
  /** Why P63 last ended before ignition, unless it has been selected again since. */
  private p63Ended: string | null = null;
  /** Last LGC alarm logged in orbit, with the restart count then. */
  private eagleAlarm: { readonly code: number; readonly restarts: number } | null = null;
  /** Powered descent has a scheduled ignition that has not happened yet. */
  private awaitingPdi = false;
  /** The descent leg has logged that the ignition time passed without a burn. */
  private descentGivenUp = false;
  /** Burns still ahead that the crew keys into the CMC on this coast. */
  private coastBurns: CoastBurnId[] = [];
  /** The last burn whose time went by without it, or that fell short: it may still be keyed in. */
  private burnLeftUndone: CoastBurnId | null = null;
  /** The burn the crew has keyed in and is seeing through. */
  private keyedBurn: { readonly pad: ManeuverPad; lit: boolean; cutoffSec: number | null } | null =
    null;
  /** The burn the platform was last turned for. */
  private platformTurnedFor: BurnId | null = null;
  /** When the platform was last seen turning. */
  private platformLastTurningSec = -Infinity;
  private mcc2DeltaVMps: number | null = null;
  private epoCoastElapsedSec = 0;
  private doiWindowSec: number | null = null;
  /** The crew has keyed the injection PAD into P15. */
  private injectionKeyed = false;
  private injectionFlown = false;
  private injectionMissed = false;
  /** The LVDC was counting down to an ignition of its own. */
  private lvdcCountedDown = false;
  /** Guarded switches thrown since the last tick. */
  private readonly thrownSwitches = new Set<CrewSwitchId>();
  private lastDockingContactSec: number | null = null;
  private cachedPredictedArc: readonly Vec3[] = [];
  private simTimeSincePredictSec = 0;
  private coastAgcAccumSec = 0;

  // Cislunar event observers
  private prevCislunarPhase: GuidancePhase = "EARTH_ORBIT";
  private prevCislunarIgnited = false;
  private prevCislunarEngine: CislunarEngineId = "NONE";
  private prevStackConfig: CislunarStackConfig = "SIVB_STACK";
  private prevDominantBody: CelestialBodyId = "EARTH";
  private prevLosBehindMoon = false;
  private prevPtcRolling = false;

  // Free-flying LM-5 Eagle & CSM-107 Columbia state during LM_UNDOCKING / DOI / DESCENT
  private lmOrbit: LmOrbitPhysicsEngine | null = null;
  private csmOrbital: FreeBodyEciState | null = null;
  private gearDeployElapsedSec = 0;
  private gearLockedLogged = false;
  private doiBurnDurationSec = 0;
  private doiMissed = false;
  /** The descent engine has lit for DOI. */
  private doiFlown = false;
  /** Eagle is making a burn that is not DOI, and when it last finished one (s). */
  private eagleExtraBurnLit = false;
  private eagleExtraBurnSec: number | null = null;
  private pdiEstimatedTimeSec: number | null = null;

  // Dynamic continuous callout tracker (used during Leg 2 dynamic flight)
  private activeContinuousCallout: CrewTapeEvent | null = null;

  // Leg 3 (Descent) state
  private lmVehicle!: VehicleState6Dof;
  private pdiStartTimeSec = 0;
  private landedStayElapsedSec = 0;
  private hasLiveCsmCompanion = false;
  private cachedCsmCompanionEnu: CompanionBodyState | null = null;

  // Leg 4 (Lunar Ascent & Rendezvous) state
  private ascentMode: AscentSubMode = "SURFACE_STAY";
  private ascentStep!: AscentPhysicsStepResult;
  private ascentSteering: P12AscentSteeringOutput | null = null;
  private liftoffWindowPlan: LunarLiftoffWindowPlan | null = null;
  private surfaceStayElapsedSec = 0;
  private ascentPitchoverLogged = false;
  private ascentEngineStopLogged = false;
  private ascentApsDepletedLogged = false;
  private ascentOrbitLm: AscentOrbitBodyMci | null = null;
  private ascentOrbitCsm: AscentOrbitBodyMci | null = null;
  private ascentOrbitTimeSec = 0;
  private ascentOrbitGetSec = 0;
  private ascentRcsBurn: AscentRcsBurnState | null = null;
  private ascentRcsThrustN = 0;
  private ascentRcsDirMci: Vec3 = ZERO_VEC3;
  private ascentRcsTemplate: RcsJetState[] = createInitialRcsJets();
  private ascentCoastElapsedSec = 0;
  private ascentCoastPrevVr = 0;
  private ascentCsiPlan: CsiBurnPlanMci | null = null;
  private ascentTpiPlan: TpiBurnPlanMci | null = null;
  private ascentCdhTargetTimeSec: number | null = null;
  private ascentTpiInterceptTimeSec: number | null = null;
  private ascentMc1Done = false;
  private ascentMc2Done = false;
  private ascentDocked = false;
  private ascentDockedOffsetMci: Vec3 = ZERO_VEC3;
  private ascentActiveCallout: CrewTapeEvent | null = null;
  private ascentCachedArcMci: readonly Vec3[] = [];
  private ascentPredictAccumSec = 0;
  private ascentCoastAgcAccumSec = 0;
  private ascentLastDesiredAttEnuOrMci: Quat = [1, 0, 0, 0];
  private dockedHoldElapsedSec = 0;

  // Leg 5 (TEI, Transearth Coast, Atmospheric Entry & Pacific Splashdown) state
  private returnMode: ReturnSubMode = "LM_JETTISON";
  private returnCsm: FreeBodyEciState | null = null;
  private returnCompanion: FreeBodyEciState | null = null;
  private returnCompanionKind: "LM_ASCENT" | "SM" | null = null;
  private returnTimeSec = 0;
  private returnGetSec = 0;
  private returnLmJettisoned = false;
  private returnSmJettisoned = false;
  private returnSpsIgnited = false;
  private returnSpsThrustN = 0;
  private returnMccCompleted = false;
  private returnEntryStep: EntryCrewStep = "PLATFORM";
  /** The crew aligning the platform for entry, until a sighting shows it is right. */
  private entryPlatformTurn: PlatformTurn | null = null;
  private entryPlatformTurns = 0;
  private entryFirstMark: { readonly stars: readonly [Star, Star]; readonly mark: Vec3 } | null =
    null;
  private returnMccDeltaVMps: number | null = null;
  private returnPredEi: EntryInterfacePrediction | null = null;
  private returnCmRcsPropKg = CM_REENTRY_SPEC.cmRcsPropellantKg;
  private returnCoastElapsedSec = 0;
  private returnCoastAgcAccumSec = 0;
  private returnPredictAccumSec = 0;
  private returnCachedArc: readonly Vec3[] = [];
  private returnActiveCallout: CrewTapeEvent | null = null;
  private returnEntryProgId = 0;
  private returnSawBlackout = false;
  private returnBlackoutExitLogged = false;
  private returnDrogueLogged = false;
  private returnMainChutesLogged = false;
  private returnSplashdownLogged = false;
  private reentryStep: CmReentryStepResult | null = null;

  constructor(
    preset: SimScenarioPreset = "FULL_MISSION",
    perturbations: Partial<PerturbationConfig> = {}
  ) {
    super();
    this.perturbations = { ...DEFAULT_PERTURBATIONS, ...perturbations };
    this.launchPhysics = new SaturnVPhysicsEngine("LAUNCH_FULL", this.perturbations);
    this.cislunarPhysics = new CislunarPhysicsEngine(
      cislunarCheckpoint("TLI_FULL"),
      this.perturbations
    );
    this.lmPhysics = new LmPhysicsEngine("PDI_FULL", this.perturbations);
    this.ascentPhysics = new LmAscentPhysicsEngine("ASCENT_FULL", this.perturbations);
    this.reentryPhysics = new CmReentryPhysicsEngine(undefined, this.perturbations);
    this.loadPreset(preset);
  }

  /** Active mission stage descriptor dynamically reflecting the current leg and coordinate frame. */
  public get stage(): MissionStageDescriptor {
    if (this.activeLeg === "LAUNCH") return LAUNCH_TLI_STAGE;
    if (this.activeLeg === "CISLUNAR") return CISLUNAR_LOI_STAGE;
    if (this.activeLeg === "DESCENT") return POWERED_DESCENT_STAGE;
    if (this.activeLeg === "RETURN") {
      return this.returnMode === "ATMOSPHERIC_ENTRY" ? RETURN_ENTRY_STAGE : RETURN_ECI_STAGE;
    }
    return this.isAscentInMciOrbit() ? LUNAR_ASCENT_ORBIT_STAGE : LUNAR_ASCENT_RENDEZVOUS_STAGE;
  }

  /** Active Block II AGC ROM dynamically reflecting the active onboard computer. */
  public get rom(): AgcRomImage {
    if (this.activeLeg === "LAUNCH") return this.launchComputer.rom;
    if (this.activeLeg === "CISLUNAR") return this.orbitComputer.rom;
    if (this.activeLeg === "RETURN") return this.cislunarComputer.rom;
    return this.descentComputer.rom;
  }

  /** Current active mission leg (`LAUNCH`, `CISLUNAR`, `DESCENT`, or `ASCENT`). */
  public getActiveLeg(): MissionLegId {
    return this.activeLeg;
  }

  /** The computer flying this leg: Columbia's, then Eagle's own from undocking. */
  private get orbitComputer(): CislunarComputerHarness | LuminaryLgcHarness {
    return this.lmOrbit ? this.descentComputer : this.cislunarComputer;
  }

  /** Where a burn can be keyed in now. Not for the entry, which no coasting ship comes with. */
  private get burnDeck() {
    const eagle = this.lmOrbit;
    return eagle
      ? {
          computer: this.descentComputer,
          nowSec: eagle.state.missionTimeSec,
          engineLit: eagle.state.dps.thrustN > 0,
        }
      : {
          computer: this.cislunarComputer,
          nowSec: this.cislunarStep.state.missionTimeSec,
          engineLit: this.cislunarStep.cislunar.engineIgnited,
        };
  }

  private isAscentInMciOrbit(): boolean {
    return this.ascentMode !== "SURFACE_STAY" && this.ascentMode !== "ASCENT_BURN";
  }

  // The crew's PADs are the only burn targets aboard; each is null until it has been read up.
  private get tliPlan(): ManeuverPad | null {
    return this.crewPads.pad("TLI");
  }
  private get doiPlan(): ManeuverPad | null {
    return this.crewPads.pad("DOI");
  }
  /** Eagle in free flight, or `null` while it is docked. */
  private get lmOrbital(): FreeBodyEciState | null {
    const s = this.lmOrbit?.state;
    return s
      ? {
          posEci: s.positionEciM,
          velEci: s.velocityEciMps,
          attitude: s.attitude,
          omegaBody: s.angularVelocityBodyRadPerSec,
        }
      : null;
  }
  private get lmOrbitalTimeSec(): number {
    return this.lmOrbit?.state.missionTimeSec ?? 0;
  }
  private get returnTeiPlan(): ManeuverPad | null {
    return this.crewPads.pad("TEI");
  }

  private openMissionControl(): void {
    const radio = new RadioLink();
    this.radio = radio;
    this.missionControl = new MissionControl((message, sentSec) =>
      radio.transmit(message, sentSec)
    );
    this.crewPads = new PadBook();
    this.received = new ReceivedMessages();
    this.eagleUplink = new UplinkReceiver();
    this.descentPadKeyedSec = null;
    this.eagleLoadCheckSec = null;
    this.eagleLoadFailed = false;
    this.eagleDownlink = new TelemetryLink();
    this.p63Request = new ProgramRequest(63);
    this.awaitingPdi = false;
    this.eagleInP63 = false;
    this.p63Ended = null;
    this.eagleAlarm = null;
  }

  /** Let Mission Control follow the flight, and hand the crew whatever has reached them. */
  private workGroundLoop(
    phase: TrackedPhase | null,
    state: TrajectoryState,
    burnMassKg: number
  ): void {
    if (phase) {
      const platform = this.cislunarComputer.readPlatform();
      this.missionControl.track(phase, state, burnMassKg, platform);
    }
    for (const { message, sentSec } of this.radio.receive(state.tSec, state.posEciM)) {
      this.crewPads.copy(message);
      let accepted =
        message.kind !== "LVDC_INJECTION_COMMAND" || this.instrumentUnit.uplinkInjection(message);
      if (message.kind === "LGC_UPLINK") this.eagleUplink.accept(message);
      if (message.kind === "CMC_STATE_UPLINK") {
        this.mctResidual -= this.cislunarComputer.uplinkState(message); // The next ticks owe it
        accepted = this.cislunarComputer.hasEntryState();
      }
      this.received.receive(message, state.tSec, accepted);
      this.logGroundMessage(message, state.tSec - sentSec, accepted);
    }
  }

  /** A PAD that is aboard when a checkpoint begins, with these tasks behind the crew. */
  private haveAboard(pad: ManeuverPad | EntryPad, tSec: number, ...done: CrewTaskId[]): void {
    this.crewPads.copy(pad);
    this.received.haveAboard(pad, tSec, done);
  }

  private logGroundMessage(message: GroundMessage, delaySec: number, accepted: boolean): void {
    const delay = `Received ${delaySec.toFixed(2)} s after transmission.`;
    if (message.kind === "MANEUVER_PAD") {
      const name = BURN_NAMES[message.burn];
      this.recordEvent(
        message.onTarget ? "PHASE" : "ALARM",
        message.onTarget ? "info" : "warn",
        message.onTarget ? `${name} PAD RECEIVED` : `${name} PAD RECEIVED — OFF TARGET`,
        `Ignition ${formatGet(message.tIgnSec)}, ${message.deltaVMps.toFixed(1)} m/s${message.onTarget ? "" : ", the best burn found, does not reach its target"}. Roll, pitch, yaw ${message.gimbalDeg.map(formatGimbalDeg).join(", ")}°${message.gyroTorqueDeg ? `, after torquing the platform ${message.gyroTorqueDeg.map((deg) => deg.toFixed(3)).join(", ")}°` : ""}. ${delay}`
      );
    } else if (message.kind === "NO_BURN") {
      this.recordEvent(
        "ALARM",
        "warn",
        `NO ${BURN_NAMES[message.burn]} SOLUTION`,
        `Mission Control found no burn from this trajectory. ${delay}`
      );
    } else if (message.kind === "BURN_NOT_NEEDED") {
      this.recordEvent(
        "PHASE",
        "info",
        `${BURN_NAMES[message.burn]} NOT NEEDED`,
        `Mission Control: only ${message.deltaVMps.toFixed(2)} m/s is wanted, less than the SPS can give. The coast goes on without it. ${delay}`
      );
    } else if (message.kind === "DESCENT_PAD") {
      this.recordEvent(
        "PHASE",
        "info",
        "PDI PAD RECEIVED",
        `Select P63 at ${formatGet(message.selectP63Sec)}, ignition ${formatGet(message.tIgnSec)} at ${(message.altitudeM / 1000).toFixed(1)} km.${message.stateVectorLater ? " Eagle goes behind the Moon first: its computer's data and a final PAD follow when it comes back into sight." : ""} ${delay}`
      );
    } else if (message.kind === "LGC_UPLINK") {
      this.recordEvent(
        "PHASE",
        "info",
        "LGC UPLINK — STATE VECTOR & LANDING SITE",
        `Mission Control is loading Eagle's computer: position and velocity at ${formatGet(message.stateVector.tSec)}, the landing site and a mass of ${Math.round(message.landingSite.lmMassKg)} kg. ${delay}`
      );
    } else if (message.kind === "NO_DESCENT") {
      this.giveUpDescent(`Mission Control: ${noDescentReason(message.altitudeM)} ${delay}`);
    } else if (message.kind === "LVDC_INJECTION_COMMAND") {
      this.recordEvent(
        accepted ? "PHASE" : "ALARM",
        accepted ? "info" : "warn",
        accepted ? "TLI TARGET UPLINKED TO LVDC" : "LVDC REFUSED THE TLI TARGET",
        `Ignition ${formatGet(message.tIgnSec)}, ${message.deltaVMps.toFixed(1)} m/s. ${delay}`
      );
    } else if (message.kind === "ENTRY_PAD") {
      this.recordEvent(
        "PHASE",
        "info",
        "ENTRY PAD RECEIVED",
        `Separate at ${formatGet(message.tSeparationSec)}, roll, pitch, yaw ${message.gimbalDeg.map(formatGimbalDeg).join(", ")}°, after torquing the platform ${message.gyroTorqueDeg.map((deg) => deg.toFixed(3)).join(", ")}°. 400,000 ft at ${formatGet(message.tEntryInterfaceSec)}, ${Math.round(message.speedMps)} m/s, ${message.flightPathDeg.toFixed(2)}°, ${Math.round(message.rangeToGoM / 1_000)} km to go. ${delay}`
      );
    } else if (message.kind === "CMC_STATE_UPLINK") {
      this.recordEvent(
        accepted ? "PHASE" : "ALARM",
        accepted ? "info" : "warn",
        accepted ? "STATE VECTOR UPLINKED" : "CMC DID NOT TAKE THE STATE VECTOR",
        `${accepted ? "Mission Control loaded the CMC with" : "The CMC threw out"} the position and velocity for ${formatGet(message.timeSec)}. ${delay}`
      );
    } else {
      const { speedErrorMps } = message;
      this.recordEvent(
        "PHASE",
        "info",
        "MISSION CONTROL — INJECTION TRACKED",
        `${Math.abs(speedErrorMps).toFixed(1)} m/s ${speedErrorMps < 0 ? "below" : "above"} the target. ${delay}`
      );
    }
  }

  private cislunarGroundLoop(): void {
    const { totalMassKg } = this.cislunarStep.state.mass;
    const state = this.trackSpacecraft();
    if (this.cislunarMode === "LOI2_COAST") {
      this.workGroundLoop("LUNAR_CAPTURE_ORBIT", state, totalMassKg);
    } else if (this.cislunarMode === "CIRCULAR_ORBIT") {
      const { lmDpsFuelKg, lmDpsOxKg, lmRcsPropKg } = this.propTree;
      const lmMassKg = LM5_DRY_PLUS_ASCENT_KG + lmDpsFuelKg + lmDpsOxKg + lmRcsPropKg;
      this.workGroundLoop("LUNAR_PARKING_ORBIT", state, lmMassKg);
    } else {
      const coasting =
        this.cislunarMode === "AGC_TLI_TDE_COAST" &&
        this.getEffectiveCislunarPhase() === "TRANSLUNAR_COAST";
      this.workGroundLoop(coasting ? "TRANSLUNAR_COAST" : null, state, totalMassKg);
    }
  }

  /** Eagle on the descent orbit: ground support, then the crew's part in starting P63. */
  private eagleGroundLoop(lm: LmOrbitPhysicsEngine): void {
    const { missionTimeSec: tSec, positionEciM, velocityEciMps, mass } = lm.state;
    const { hasStateVector, hasLandingSite, canTakeUplink } =
      this.descentComputer.readDescentPreparation();
    const loaded = hasStateVector && hasLandingSite;
    this.eagleDownlink.transmit({ loaded, canTakeUplink }, tSec, positionEciM);
    this.missionControl.trackLgcLoad(this.eagleDownlink.latest(tSec));
    this.workGroundLoop(
      "DESCENT_ORBIT",
      { tSec, posEciM: positionEciM, velEciMps: velocityEciMps },
      mass.totalMassKg
    );
    this.checkEagleLoad(loaded, canTakeUplink, tSec);
    const pad = this.crewPads.descent;
    if (!pad || pad.stateVectorLater || this.eagleUplink.busy || this.eagleLoadFailed) return;
    if (this.descentPadKeyedSec !== null) return;
    this.descentPadKeyedSec = tSec + AFTER_UPLINK_SEC + DESCENT_PAD_ENTRY_SEC;
    this.cislunarCrew.scheduleProcedure({
      id: "cont-PDI-tig",
      missionTimeSec: tSec + AFTER_UPLINK_SEC,
      keys: ignitionTimeKeys(pad.tIgnSec),
    });
    this.cislunarCrew.scheduleProcedure({
      id: "cont-PDI-p63",
      missionTimeSec: Math.max(pad.selectP63Sec, this.descentPadKeyedSec),
      keys: SELECT_P63_KEYS,
    });
  }

  /** See whether the LGC took the uplink. The crew keys nothing more until it has. */
  private checkEagleLoad(loaded: boolean, canTakeUplink: boolean, tSec: number): void {
    if (this.eagleUplink.busy) {
      this.eagleLoadCheckSec = tSec + AFTER_UPLINK_SEC;
      this.eagleLoadFailed = false;
      return;
    }
    if (this.eagleLoadCheckSec === null || tSec < this.eagleLoadCheckSec) return;
    this.eagleLoadCheckSec = null;
    this.received.eagleData(loaded, tSec, canTakeUplink);
    if (loaded) return;
    this.eagleLoadFailed = true;
    this.cislunarCrew.cancelProcedure("cont-PDI-tig");
    this.cislunarCrew.cancelProcedure("cont-PDI-p63");
    this.descentPadKeyedSec = null;
    this.freeEagleComputer(tSec);
    this.recordEvent(
      "ALARM",
      "warn",
      "LGC DID NOT TAKE THE UPLINK",
      "Eagle's computer has no state vector and landing site: it takes them only in P00 with the keyboard free. Mission Control sends them again when its telemetry shows that, if there is time."
    );
  }

  /** The crew clears the keyboard and selects P00, so that Mission Control can send again. */
  private freeEagleComputer(tSec: number): void {
    if (!this.eagleLoadFailed) return;
    if (this.descentComputer.readDescentPreparation().canTakeUplink) return;
    this.cislunarCrew.scheduleProcedure({
      id: "cont-PDI-uplink",
      missionTimeSec: tSec,
      keys: ["KEY_REL", ...SELECT_P00_KEYS],
    });
  }

  /**
   * Back from MANUAL: keys the crew was in the middle of, or missed meanwhile, are typed again
   * from the start, unless the LGC is past needing them or no time is left.
   */
  private resumeEagleKeys(tSec: number): void {
    const burn = this.keyedBurn;
    if (this.cislunarMode === "DOI_BURN" && burn && !burn.lit) {
      const { progId } = this.descentComputer.readProgramState();
      if (progId === 40 || tSec + DOI_PAD_ENTRY_SEC > burn.pad.tIgnSec) return;
      this.cislunarCrew.scheduleProcedure({
        id: "cont-DOI-pad",
        missionTimeSec: tSec,
        keys: maneuverPadKeys(burn.pad),
      });
    } else if (this.cislunarMode === "DOI_COAST_TO_PDI") {
      this.freeEagleComputer(tSec);
      const pad = this.crewPads.descent;
      if (!pad || this.descentPadKeyedSec === null || tSec > pad.tIgnSec) return;
      if (this.descentComputer.readDescentPreparation().inP63) return;
      this.cislunarCrew.cancelProcedure("cont-PDI-p63");
      this.descentPadKeyedSec = null;
    }
  }

  private returnGroundLoop(): void {
    const csm = this.returnCsm;
    if (!csm) return;
    const coasting = this.returnMode === "TRANSEARTH_COAST";
    this.workGroundLoop(
      coasting ? "TRANSEARTH_COAST" : null,
      this.trackReturnCsm(),
      computeSoloCsmDryMassKg(this.propTree.smRcsPropKg) + this.propTree.spsPropKg
    );
  }

  /** Reset and load any Apollo 11 preset (continuous full mission or any mid-flight checkpoint). */
  public loadPreset(preset: SimScenarioPreset): ObservatorySnapshot {
    this.currentPreset = preset;
    this.resetTickAccumulators();
    this.handoffCount = 0;
    this.openMissionControl();
    // Aligned for launch, and left so unless the crew torques it. Later checkpoints start from the
    // alignment their PADs were worked out for.
    const fromLaunch = preset === "FULL_MISSION" || LAUNCH_PRESETS.has(preset);
    this.cislunarComputer.resetPlatform(fromLaunch ? launchPlatform() : CISLUNAR_CMC_REFSMMAT);
    this.dockingPilot.standDown();
    this.thrownSwitches.clear();
    this.injectionKeyed = false;
    this.injectionFlown = false;
    this.injectionMissed = false;
    this.lvdcCountedDown = false;
    this.lastDockingContactSec = null;
    this.coastBurns = [];
    this.burnLeftUndone = null;
    this.keyedBurn = null;
    this.platformTurnedFor = null;
    this.platformLastTurningSec = -Infinity;
    this.mcc2DeltaVMps = null;
    this.epoCoastElapsedSec = 0;
    this.doiWindowSec = null;
    this.lmOrbit = null;
    this.csmOrbital = null;
    this.doiBurnDurationSec = 0;
    this.doiMissed = false;
    this.doiFlown = false;
    this.eagleExtraBurnLit = false;
    this.eagleExtraBurnSec = null;
    this.pdiEstimatedTimeSec = null;
    this.hasLiveCsmCompanion = false;
    this.cachedCsmCompanionEnu = null;
    this.activeContinuousCallout = null;
    this.simTimeSincePredictSec = 0;
    this.coastAgcAccumSec = 0;
    this.landedStayElapsedSec = 0;
    this.resetAscentStateFields();
    this.resetReturnStateFields();

    if (preset === "FULL_MISSION" || LAUNCH_PRESETS.has(preset)) {
      this.initLaunchPreset(
        preset === "FULL_MISSION" ? "LAUNCH_FULL" : (preset as LaunchScenarioPreset)
      );
    } else if (preset === "LUNAR_ORBIT_DOI") {
      this.initLunarOrbitDoiPreset();
    } else if (CISLUNAR_PRESETS.has(preset)) {
      this.initCislunarPreset(preset as CislunarScenarioPreset);
    } else if (DESCENT_PRESETS.has(preset)) {
      this.initDescentPreset(preset as PoweredDescentPreset);
    } else if (ASCENT_PRESETS.has(preset)) {
      this.initAscentPreset(preset as AscentScenarioPreset);
    } else if (REENTRY_PRESETS.has(preset)) {
      this.initReentryPreset(preset as ReentryScenarioPreset);
    } else {
      this.initLaunchPreset("LAUNCH_FULL");
    }

    this.refreshAutoTimeScale();
    this.timeScale = clamp(this.timeScale, 0.1, this.stage.maxTimeScale);
    return this.getSnapshot();
  }

  /**
   * Dual-mode deterministic stepping supporting exact 40 Hz (`0.025 s`) closed-loop Block II AGC
   * ticks during all active maneuvers AND fast deterministic high-warp 3-body orbital coast across
   * EPO coast, Translunar Coast, Lunar Orbit coast, and DOI -> PDI transfer coast without ever
   * overshooting any maneuver or frame handoff!
   */
  public override step(dtSec: number): ObservatorySnapshot {
    const t0 = performance.now();
    if (Number.isFinite(dtSec) && dtSec > 0) {
      let remaining = dtSec;
      let totalMcts = 0;

      while (remaining > 1e-12) {
        if (this.activeLeg === "CISLUNAR") {
          const coastCap = this.computeHighWarpCoastBudget(remaining);
          if (coastCap !== null) {
            const { budgetSec, maxSubstepSec } = coastCap;
            const legBefore = this.activeLeg;
            const modeBefore = this.cislunarMode;
            if (budgetSec >= maxSubstepSec - 1e-9) {
              totalMcts += this.stepCislunarHighWarpSubstep(maxSubstepSec);
              remaining -= maxSubstepSec;
              this.refreshAutoTimeScale();
              if (
                this.activeLeg !== legBefore ||
                (this.cislunarMode !== modeBefore && this.autoTimeScale && this.timeScale <= 16)
              ) {
                break;
              }
              continue;
            }
            if (budgetSec > 1e-6) {
              totalMcts += this.stepCislunarHighWarpSubstep(budgetSec);
              remaining -= budgetSec;
              this.refreshAutoTimeScale();
              if (this.activeLeg !== legBefore || (this.autoTimeScale && this.timeScale <= 16)) {
                break;
              }
              continue;
            }
            this.refreshAutoTimeScale();
            if (this.autoTimeScale && this.timeScale <= 16) {
              break;
            }
          }
        }

        if (this.activeLeg === "ASCENT") {
          const ascentCoastCap = this.computeAscentHighWarpCoastBudget(remaining);
          if (ascentCoastCap !== null) {
            const { budgetSec, maxSubstepSec } = ascentCoastCap;
            const modeBefore = this.ascentMode;
            if (budgetSec >= maxSubstepSec - 1e-9) {
              totalMcts += this.stepAscentHighWarpSubstep(maxSubstepSec);
              remaining -= maxSubstepSec;
              this.refreshAutoTimeScale();
              if (
                (this.ascentMode !== modeBefore || this.ascentRcsBurn !== null) &&
                this.autoTimeScale &&
                this.timeScale <= 16
              ) {
                break;
              }
              continue;
            }
            if (budgetSec > 1e-6) {
              totalMcts += this.stepAscentHighWarpSubstep(budgetSec);
              remaining -= budgetSec;
              this.refreshAutoTimeScale();
              if (this.autoTimeScale && this.timeScale <= 16) {
                break;
              }
              continue;
            }
            this.refreshAutoTimeScale();
            if (this.autoTimeScale && this.timeScale <= 16) {
              break;
            }
          }
        }

        if (this.activeLeg === "RETURN") {
          const returnCoastCap = this.computeReturnHighWarpCoastBudget(remaining);
          if (returnCoastCap !== null) {
            const { budgetSec, maxSubstepSec } = returnCoastCap;
            const modeBefore = this.returnMode;
            if (budgetSec >= maxSubstepSec - 1e-9) {
              totalMcts += this.stepReturnHighWarpSubstep(maxSubstepSec);
              remaining -= maxSubstepSec;
              this.refreshAutoTimeScale();
              if (this.returnMode !== modeBefore && this.autoTimeScale && this.timeScale <= 16) {
                break;
              }
              continue;
            }
            if (budgetSec > 1e-6) {
              totalMcts += this.stepReturnHighWarpSubstep(budgetSec);
              remaining -= budgetSec;
              this.refreshAutoTimeScale();
              if (this.autoTimeScale && this.timeScale <= 16) {
                break;
              }
              continue;
            }
            this.refreshAutoTimeScale();
            if (this.autoTimeScale && this.timeScale <= 16) {
              break;
            }
          }
        }

        // Exact 40 Hz (`FIXED_TICK_SEC = 0.025 s`) closed-loop stepping
        this.tickResidualSec += remaining;
        remaining = 0;
        while (this.tickResidualSec >= FIXED_TICK_SEC - 1e-12) {
          this.tickResidualSec = Math.max(0, this.tickResidualSec - FIXED_TICK_SEC);
          const legBefore = this.activeLeg;
          const returnModeBefore = this.returnMode;
          totalMcts += this.stepClosedLoopTick(FIXED_TICK_SEC);

          // If a frame handoff just occurred or we entered a high-warp coast window mid-call,
          // hand control back cleanly so time warp & stage state adjust immediately.
          const crossedEntryInterface =
            this.activeLeg === "RETURN" &&
            returnModeBefore !== "ATMOSPHERIC_ENTRY" &&
            this.returnMode === "ATMOSPHERIC_ENTRY";
          if (this.activeLeg !== legBefore || crossedEntryInterface) {
            this.refreshAutoTimeScale();
            if (crossedEntryInterface || (this.autoTimeScale && this.timeScale <= 16)) {
              this.tickResidualSec = 0;
              remaining = 0;
            } else {
              remaining = this.tickResidualSec;
              this.tickResidualSec = 0;
            }
            break;
          }

          if (
            this.activeLeg === "CISLUNAR" &&
            this.tickResidualSec >= HIGH_WARP_ORBIT_SUBSTEP_SEC
          ) {
            this.refreshAutoTimeScale();
            if (
              this.timeScale > 16 &&
              this.computeHighWarpCoastBudget(this.tickResidualSec) !== null
            ) {
              remaining = this.tickResidualSec;
              this.tickResidualSec = 0;
              break;
            }
          }

          if (this.activeLeg === "ASCENT" && this.tickResidualSec >= HIGH_WARP_ORBIT_SUBSTEP_SEC) {
            this.refreshAutoTimeScale();
            if (
              this.timeScale > 16 &&
              this.computeAscentHighWarpCoastBudget(this.tickResidualSec) !== null
            ) {
              remaining = this.tickResidualSec;
              this.tickResidualSec = 0;
              break;
            }
          }

          if (
            this.activeLeg === "RETURN" &&
            this.tickResidualSec >= RETURN_HIGH_WARP_ORBIT_SUBSTEP_SEC
          ) {
            this.refreshAutoTimeScale();
            if (
              this.timeScale > 16 &&
              this.computeReturnHighWarpCoastBudget(this.tickResidualSec) !== null
            ) {
              remaining = this.tickResidualSec;
              this.tickResidualSec = 0;
              break;
            }
          }
        }
      }

      this.perf = {
        stepMs: performance.now() - t0,
        agcCyclesPerStep: totalMcts,
        fpsTarget: 60,
      };
    }

    this.refreshAutoTimeScale();
    return this.getSnapshot();
  }

  /** Build the complete immutable `ObservatorySnapshot` for the active leg. */
  public getSnapshot(): ObservatorySnapshot {
    return { ...this.buildLegSnapshot(), received: this.received.view };
  }

  private buildLegSnapshot(): ObservatorySnapshot {
    if (this.activeLeg === "LAUNCH") {
      return this.buildLaunchSnapshot();
    }
    if (this.activeLeg === "CISLUNAR") {
      return this.buildCislunarSnapshot();
    }
    if (this.activeLeg === "ASCENT") {
      return this.buildAscentSnapshot();
    }
    if (this.activeLeg === "RETURN") {
      return this.buildReturnSnapshot();
    }
    return this.buildDescentSnapshot();
  }

  // -------------------------------------------------------------------------
  // BaseStageSimulation Hooks
  // -------------------------------------------------------------------------

  protected getComputer(): StageComputerHandle {
    if (this.activeLeg === "LAUNCH") return this.launchComputer;
    if (this.activeLeg === "CISLUNAR") return this.orbitComputer;
    if (this.activeLeg === "RETURN") return this.cislunarComputer;
    return this.descentComputer;
  }

  protected getActiveVehicle(): VehicleState6Dof {
    if (this.activeLeg === "LAUNCH") return this.launchStep.state;
    if (this.activeLeg === "CISLUNAR") {
      if (this.lmOrbital) return this.buildLmOrbitalVehicleState();
      return this.cislunarStep.state;
    }
    if (this.activeLeg === "ASCENT") {
      return this.isAscentInMciOrbit()
        ? this.buildAscentOrbitVehicleState()
        : this.buildAscentEnuVehicleState();
    }
    if (this.activeLeg === "RETURN") {
      return this.returnMode === "ATMOSPHERIC_ENTRY" && this.reentryStep
        ? this.reentryStep.state
        : this.buildReturnEciVehicleState();
    }
    return this.lmVehicle;
  }

  protected getCurrentPreset(): SimScenarioPreset {
    return this.currentPreset;
  }

  protected setPerturbations(patch: Partial<PerturbationConfig>): void {
    this.perturbations = { ...this.perturbations, ...patch };
    this.launchPhysics.setPerturbations(this.perturbations);
    this.cislunarPhysics.setPerturbations(this.perturbations);
    this.lmPhysics.setPerturbations(this.perturbations);
    this.ascentPhysics.setPerturbations(this.perturbations);
    if (this.activeLeg === "CISLUNAR" && !this.lmOrbital) {
      this.refreshCislunarPrediction(true);
    }
  }

  protected recordEvent(
    kind: MissionEvent["kind"],
    severity: MissionEvent["severity"],
    title: string,
    detail: string
  ): void {
    const t = this.getActiveVehicle().missionTimeSec;
    this.eventRecorder.addEvent(t, kind, severity, title, detail);
  }

  protected override defaultControlMode(mode: OperationMode): ControlMode {
    // In lunar orbit Eagle's computer has no attitude hold to fly on, so the stick works the jets
    if (this.lmOrbit && mode === "MANUAL") return "MANUAL_DIRECT";
    return super.defaultControlMode(mode);
  }

  protected override onOperationModeChanged(mode: OperationMode): void {
    const t = this.getActiveVehicle().missionTimeSec;
    if (this.activeLeg === "LAUNCH") {
      if (mode === "AUTO") {
        this.launchCrew.takeOver(t);
        this.recordEvent(
          "PHASE",
          "info",
          "LVDC PRIMARY AUTHORITY",
          "LV Guidance switch set to IBM Saturn V LVDC primary ascent steering."
        );
      } else {
        this.recordEvent(
          "PHASE",
          "warn",
          "CMC BACKUP AUTHORITY",
          "LV Guidance switch set to Block II AGC (CMC) manual backup steering."
        );
      }
      return;
    }

    if (this.activeLeg === "CISLUNAR") {
      if (mode === "AUTO") {
        if (this.isDynamicContinuousCislunar) {
          this.cislunarCrew.resumeDynamic(t);
        } else {
          this.cislunarCrew.takeOver(t);
        }
        if (this.lmOrbit) this.resumeEagleKeys(t);
        else this.resumeColumbiaKeys();
        this.startDocking();
      } else {
        this.dockingPilot.standDown();
      }
      if (!this.lmOrbital && this.cislunarStep.cislunar.stackConfig === "SIVB_STACK") {
        if (mode === "AUTO") {
          this.recordEvent(
            "PHASE",
            "info",
            "LVDC PRIMARY AUTHORITY",
            "S-IVB TLI steering authority returned to IBM Saturn V LVDC."
          );
        } else if (this.getCislunarLvdcAuthority() === "CMC_BACKUP") {
          this.recordEvent(
            "PHASE",
            "warn",
            "CMC BACKUP AUTHORITY",
            "S-IVB TLI steering authority switched to Block II AGC (CMC) manual backup."
          );
        }
      }
      return;
    }

    if (this.activeLeg === "ASCENT") {
      if (mode === "AUTO") {
        this.ascentCrew.resumeDynamic(t);
      }
      return;
    }

    if (this.activeLeg === "RETURN") {
      if (mode === "AUTO") {
        this.returnCrew.resumeDynamic(t);
        this.resumeColumbiaKeys();
        this.sightAgainBeforeEntry();
      }
      return;
    }

    if (mode === "AUTO") {
      this.descentCrew.takeOver(Math.max(0, t - this.pdiStartTimeSec));
    }
  }

  protected override pressDskyKey(key: DskyKey, by: CrewKeypress["by"]): void {
    super.pressDskyKey(key, by);
    this.received.keyPressed(key);
    if (this.getComputer() === this.descentComputer) {
      this.p63Request.press(key, this.getActiveVehicle().missionTimeSec);
    }
  }

  protected override handleStageCommand(cmd: StageSpecificCommand, by: CrewKeypress["by"]): void {
    if (cmd.type === "SEPARATE_SM") return this.throwSeparationSwitch(by);
    if (this.activeLeg !== "DESCENT") return;

    switch (cmd.type) {
      case "INJECT_RR_OVERLOAD":
        this.rendezvousRadar.startTestBurst();
        this.refreshAutoTimeScale();
        return;

      case "REDESIGNATE_LPD": {
        this.descentComputer.clickLpd(cmd.downrangeClicks, cmd.crossrangeClicks);
        const [east, north] = this.descentComputer.readGuidance(
          this.lmVehicle,
          this.perturbations.boulderFieldAtLanding
        ).redesignationOffsetEnuM;
        this.recordEvent(
          "PHASE",
          "info",
          "LPD Redesignation",
          `Landing target shifted to E ${east} m, N ${north} m via HANDRUPT.`
        );
        return;
      }

      case "ROD_CLICK":
        this.descentComputer.clickRod(cmd.deltaClicks);
        this.recordEvent(
          "PHASE",
          "info",
          "P66 ROD Click",
          `Vertical descent rate target set to ${this.descentComputer.readNavigation().rodCmdMps.toFixed(2)} m/s via HANDRUPT.`
        );
        return;

      case "ENGAGE_P66":
        this.setControlMode("P66_ROD");
        for (const key of SELECT_P66_KEYS) {
          this.pressDskyKey(key, by);
        }
        return;
    }
  }

  protected stepClosedLoopTick(dtSec: number): number {
    if (this.activeLeg === "LAUNCH") {
      return this.stepLaunchTick(dtSec);
    }
    if (this.activeLeg === "CISLUNAR") {
      return this.stepCislunarTick(dtSec);
    }
    if (this.activeLeg === "ASCENT") {
      return this.stepAscentTick(dtSec);
    }
    if (this.activeLeg === "RETURN") {
      return this.stepReturnTick(dtSec);
    }
    return this.stepDescentTick(dtSec);
  }

  protected observe(): void {
    if (this.activeLeg === "LAUNCH") {
      this.observeLaunch();
    } else if (this.activeLeg === "CISLUNAR") {
      this.observeCislunar();
    } else if (this.activeLeg === "ASCENT") {
      this.descentComputer.syncDisplayAlarms();
    } else if (this.activeLeg === "RETURN") {
      this.cislunarComputer.syncDisplayAlarms();
    } else {
      this.observeDescent();
    }
  }

  protected refreshAutoTimeScale(): void {
    if (!this.autoTimeScale) return;
    this.paceForLeg();
    if (this.operationMode === "MANUAL") {
      const { missionTimeSec } = this.getActiveVehicle();
      this.timeScale = Math.min(this.timeScale, this.received.warpLimit(missionTimeSec));
    }
  }

  private paceForLeg(): void {
    if (this.activeLeg === "LAUNCH") {
      const { phase, alarmCode } = this.launchComputer.readProgramState();
      this.timeScale = computeContinuousAutoTimeScale({
        activeLeg: "LAUNCH",
        vehicle: this.launchStep.state,
        launch: this.launchStep.launch,
        phase,
        alarmCode,
      });
      return;
    }

    if (this.activeLeg === "CISLUNAR") {
      const { alarmCode } = this.orbitComputer.readProgramState();
      const phase = this.getEffectiveCislunarPhase();
      const cislunar = this.lmOrbital
        ? this.buildLmOrbitalCislunarTelemetry()
        : this.cislunarStep.cislunar;
      const vehicle = this.lmOrbital ? this.buildLmOrbitalVehicleState() : this.cislunarStep.state;

      this.timeScale = computeContinuousAutoTimeScale({
        activeLeg: "CISLUNAR",
        vehicle,
        cislunar,
        phase,
        alarmCode,
        epoCoastElapsedSec: this.epoCoastElapsedSec,
        timeToNextEventSec: this.estimateTimeToNextCislunarEventSec(),
        doiBurnActive: this.keyedBurn?.lit ?? false,
      });
      if (this.isFlownByHand()) this.timeScale = Math.min(this.timeScale, 1);
      else if (alarmCode === null) this.timeScale = this.paceBurnInHand(this.timeScale);
      if (!this.lmOrbit && this.cislunarMode !== "EPO_COAST") this.waitForCmc();
      return;
    }

    if (this.activeLeg === "ASCENT") {
      const { alarmCode } = this.descentComputer.readProgramState();
      const phase = this.getEffectiveAscentPhase();
      const ascent = this.buildAscentTelemetry();
      const vehicle = this.getActiveVehicle();
      this.timeScale = computeContinuousAutoTimeScale({
        activeLeg: "ASCENT",
        vehicle,
        ascent,
        phase,
        alarmCode,
        surfaceStayElapsedSec: this.surfaceStayElapsedSec,
        ascentCoastElapsedSec: this.ascentCoastElapsedSec,
        timeToNextEventSec: ascent.nextManeuverEtaSec,
      });
      return;
    }

    if (this.activeLeg === "RETURN") {
      const { alarmCode } = this.cislunarComputer.readProgramState();
      const phase = this.getEffectiveReturnPhase();
      const reentry =
        this.returnMode === "ATMOSPHERIC_ENTRY" && this.reentryStep
          ? this.reentryStep.reentry
          : this.buildReturnEciReentryTelemetry();
      const vehicle = this.getActiveVehicle();
      this.timeScale = computeContinuousAutoTimeScale({
        activeLeg: "RETURN",
        vehicle,
        reentry,
        phase,
        alarmCode,
        returnCoastElapsedSec: this.returnCoastElapsedSec,
        timeToNextEventSec: this.estimateReturnNextEventEtaSec(),
      });
      if (this.isFlownByHand() || (!this.reentryStep && this.isUnscheduledBurnLit())) {
        this.timeScale = Math.min(this.timeScale, 1);
      }
      if (this.returnMode === "LM_JETTISON" || this.returnMode === "TRANSEARTH_COAST") {
        this.waitForCmc();
      }
      return;
    }

    const { phase, alarmCode } = this.descentComputer.readProgramState();
    this.timeScale = computeContinuousAutoTimeScale({
      activeLeg: "DESCENT",
      vehicle: this.lmVehicle,
      phase,
      alarmCode,
      radarOverloadActive: this.rendezvousRadar.isActive(),
      descentElapsedSec: Math.max(0, this.lmVehicle.missionTimeSec - this.pdiStartTimeSec),
    });
  }

  // -------------------------------------------------------------------------
  // Preset Initializers
  // -------------------------------------------------------------------------

  private initLaunchPreset(launchPreset: LaunchScenarioPreset): void {
    this.activeLeg = "LAUNCH";
    this.isDynamicContinuousCislunar = true;
    this.propTree = { ...createInitialFullPropellantTree() };

    this.launchComputer.resetSwitches(LAUNCH_TLI_STAGE.defaultControlMode[this.operationMode]);
    const stepRes =
      this.currentPreset === "FULL_MISSION"
        ? this.launchPhysics.resetFromInitialCondition({
            ...createSaturnVPresetInitialCondition(launchPreset),
            missionTimeSec: -LAUNCH_COUNTDOWN_SEC,
            getSec: -LAUNCH_COUNTDOWN_SEC,
          })
        : this.launchPhysics.loadPreset(launchPreset);
    this.launchStep = stepRes;
    this.epoSettleElapsedSec = 0;

    // Synchronize initial propellant tree to the loaded launch preset stage
    if (stepRes.launch.activeStage === 1) {
      this.propTree.s1cPropKg = stepRes.launch.stagePropellantKg;
    } else if (stepRes.launch.activeStage === 2) {
      this.propTree.s1cPropKg = 0;
      this.propTree.s2PropKg = stepRes.launch.stagePropellantKg;
    } else {
      this.propTree.s1cPropKg = 0;
      this.propTree.s2PropKg = 0;
      this.propTree.s4bPropKg = stepRes.launch.stagePropellantKg;
    }

    if (launchPreset === "LAUNCH_FULL") this.instrumentUnit.prepareForLaunch(stepRes.state);
    else this.instrumentUnit.loadLaunchCheckpoint(stepRes.state, stepRes.launch.activeStage);
    this.launchCrew.takeOver(stepRes.state.missionTimeSec);

    const { progId } =
      launchPreset === "LAUNCH_FULL"
        ? this.launchComputer.powerUpOnPad(stepRes.state, stepRes.launch)
        : this.launchComputer.loadCheckpoint(stepRes.state, stepRes.launch);

    this.eventRecorder.reset(stepRes.state.positionEnuM);
    this.prevLaunchStage = stepRes.launch.activeStage;
    this.prevHoldDownReleased = stepRes.launch.holdDownReleased;
    this.prevTowerCleared = stepRes.launch.towerCleared;
    this.prevCenterCutoff = stepRes.launch.centerEngineCutoff;
    this.prevInterstageAttached = stepRes.launch.interstageAttached;
    this.prevLesAttached = stepRes.launch.lesAttached;
    this.maxQLogged = stepRes.state.missionTimeSec > 90;

    this.recordEvent(
      "PHASE",
      "info",
      `Mission Loaded: ${this.currentPreset}`,
      `CMC ${this.launchComputer.rom.name} initialized in P${progId} (${stepRes.launch.stageName}) at T${stepRes.state.missionTimeSec < 0 ? "" : "+"}${stepRes.state.missionTimeSec.toFixed(1)} s.`
    );
  }

  private initCislunarPreset(cislunarPreset: CislunarScenarioPreset): void {
    this.activeLeg = "CISLUNAR";
    this.isDynamicContinuousCislunar = true;
    this.cislunarComputer.resetSwitches(CISLUNAR_LOI_STAGE.defaultControlMode[this.operationMode]);

    const tli = flightPlanPad("TLI");
    this.haveAboard(tli, cislunarCheckpoint(cislunarPreset).missionTimeSec, "KEY_INJECTION");
    this.injectionKeyed = true;
    const stepRes = this.cislunarPhysics.resetFromExactEciState(cislunarCheckpoint(cislunarPreset));
    this.cislunarStep = stepRes;
    this.cachedPredictedArc = this.cislunarPhysics.predictTrajectory(80).pointsEciM;

    this.propTree = {
      ...createInitialFullPropellantTree(),
      s1cPropKg: 0,
      s2PropKg: 0,
      s4bPropKg: stepRes.cislunar.s4bPropellantKg,
      spsPropKg: stepRes.cislunar.spsPropellantKg,
      smRcsPropKg: stepRes.cislunar.smRcsPropellantKg,
      lmGearDeployFrac: 0,
      lmUndocked: false,
    };

    this.instrumentUnit.loadOrbitCheckpoint(stepRes.state.attitude, {
      missionTimeSec: stepRes.state.missionTimeSec,
      stage: 4,
      positionEciM: stepRes.state.positionEnuM,
      velocityEciMps: stepRes.state.velocityEnuMps,
      injection: { tIgnSec: tli.tIgnSec, deltaVMps: tli.deltaVMps },
      detached: stepRes.cislunar.stackConfig !== "SIVB_STACK",
    });
    this.injectionFlown = stepRes.cislunar.stackConfig !== "SIVB_STACK";
    if (this.injectionFlown || stepRes.cislunar.engineIgnited) this.received.actedOn("TLI");
    this.cislunarCrew.resetDynamic(stepRes.state.missionTimeSec);
    const { progId, phase } = this.cislunarComputer.loadCheckpoint(
      cislunarPreset,
      stepRes.state,
      stepRes.cislunar,
      { tliPad: tli }
    );

    this.cislunarMode = "AGC_TLI_TDE_COAST";
    this.coastBurns =
      stepRes.state.missionTimeSec < FLIGHT_PLAN.mcc2Sec ? ["MCC2", "LOI1"] : ["LOI1"];
    // Behind the Moon by now, with the PAD read up before contact was lost.
    if (cislunarPreset === "LOI_BURN") {
      this.haveAboard(flightPlanPad("LOI1"), stepRes.state.missionTimeSec);
    }

    this.eventRecorder.reset(stepRes.state.positionEnuM);
    this.prevCislunarPhase = phase;
    this.prevCislunarIgnited = stepRes.cislunar.engineIgnited;
    this.prevCislunarEngine = stepRes.cislunar.engineIgnited
      ? stepRes.cislunar.activeEngine
      : "NONE";
    this.prevStackConfig = stepRes.cislunar.stackConfig;
    this.prevDominantBody = stepRes.cislunar.dominantBody;
    this.prevLosBehindMoon = stepRes.cislunar.losBehindMoon;
    this.prevPtcRolling = this.cislunarComputer.isRollingForPtc();

    this.recordEvent(
      "PHASE",
      "info",
      `Preset Loaded: ${cislunarPreset}`,
      `CMC ${this.cislunarComputer.rom.name} initialized in P${String(progId).padStart(2, "0")} (${stepRes.cislunar.stackConfig}) at T+${stepRes.state.missionTimeSec.toFixed(1)} s.`
    );
    if (cislunarPreset === "LOI_BURN") this.workNextCoastBurn();
    this.startDocking();
  }

  private initLunarOrbitDoiPreset(): void {
    this.activeLeg = "CISLUNAR";
    this.isDynamicContinuousCislunar = true;
    this.cislunarComputer.resetSwitches(CISLUNAR_LOI_STAGE.defaultControlMode[this.operationMode]);

    const init = lunarOrbitCheckpoint();
    this.cislunarStep = this.cislunarPhysics.resetFromExactEciState(init);

    this.propTree = {
      s1cPropKg: 0,
      s2PropKg: 0,
      s4bPropKg: 0,
      spsPropKg: init.spsPropellantKg,
      smRcsPropKg: init.smRcsPropellantKg,
      lmDpsFuelKg: LM5_DPS_FUEL_INITIAL_KG,
      lmDpsOxKg: LM5_DPS_OXIDIZER_INITIAL_KG,
      lmApsPropKg: LM5_APS_PROP_INITIAL_KG,
      lmRcsPropKg: LM5_RCS_PROP_INITIAL_KG,
      lmGearDeployFrac: 0,
      lmUndocked: false,
    };

    this.instrumentUnit.loadOrbitCheckpoint(init.attitude, {
      missionTimeSec: init.missionTimeSec,
      stage: 4,
      positionEciM: init.positionEciM,
      velocityEciMps: init.velocityEciMps,
      detached: true,
    });
    this.cislunarComputer.loadCheckpoint(
      "LOI_BURN",
      this.cislunarStep.state,
      this.cislunarStep.cislunar,
      { inLunarOrbit: true }
    );
    this.cislunarCrew.resetDynamic(this.cislunarStep.state.missionTimeSec);
    this.eventRecorder.reset(this.cislunarStep.state.positionEnuM);

    this.prevCislunarPhase = "LUNAR_ORBIT";
    this.prevCislunarIgnited = false;
    this.prevCislunarEngine = "NONE";
    this.prevStackConfig = "CSM_LM_DOCKED";
    this.prevDominantBody = "MOON";
    this.prevLosBehindMoon = this.cislunarStep.cislunar.losBehindMoon;

    this.recordEvent(
      "PHASE",
      "info",
      "Preset Loaded: LUNAR_ORBIT_DOI",
      "Apollo 11 in 110 km circular retrograde lunar orbit over Statio Tranquillitatis corridor; initiating LM-5 Eagle undocking."
    );

    this.haveAboard(flightPlanPad("DOI"), this.cislunarStep.state.missionTimeSec);
    // Begin LM-5 Eagle undocking immediately so gear unfolds 0 -> 1 before DOI ignition
    this.beginLmUndocking();
  }

  private initDescentPreset(descentPreset: PoweredDescentPreset): void {
    this.activeLeg = "DESCENT";
    this.descentComputer.resetSwitches(
      POWERED_DESCENT_STAGE.defaultControlMode[this.operationMode]
    );
    const init = createPresetInitialState(descentPreset);
    const elapsedSec = init.missionTimeSec;
    this.pdiStartTimeSec = FLIGHT_PLAN.poweredDescentSec;
    const missionTimeSec = this.pdiStartTimeSec + elapsedSec;
    const vehicle = this.lmPhysics.resetFromExactState({
      ...init,
      missionTimeSec,
      getSec: missionTimeSec,
    });
    this.lmVehicle = vehicle;
    this.hasLiveCsmCompanion = false;
    this.cachedCsmCompanionEnu = null;

    this.propTree = {
      s1cPropKg: 0,
      s2PropKg: 0,
      s4bPropKg: 0,
      spsPropKg: 6_800,
      smRcsPropKg: 520,
      lmDpsFuelKg: vehicle.propellant.dpsFuelKg,
      lmDpsOxKg: vehicle.propellant.dpsOxidizerKg,
      lmApsPropKg: LM5_APS_PROP_INITIAL_KG,
      lmRcsPropKg: vehicle.propellant.rcsPropellantKg,
      lmGearDeployFrac: 1.0,
      lmUndocked: true,
    };

    this.rendezvousRadar.reset(elapsedSec);
    this.descentCrew.takeOver(elapsedSec);

    const { progId, phase } = this.descentComputer.loadCheckpoint(
      descentPreset,
      vehicle,
      [0, 0, 0]
    );
    this.descentLog.reset(vehicle, phase);
    this.eventRecorder.reset(vehicle.positionEnuM);
    this.recordEvent(
      "PHASE",
      "info",
      `Preset Loaded: ${descentPreset}`,
      `AGC ${this.descentComputer.rom.name} initialized in P${progId} at alt ${Math.round(vehicle.altitudeM)} m.`
    );
  }

  // -------------------------------------------------------------------------
  // LEG 1: Saturn V Launch -> Exact Zero-Reset Handoff 1
  // -------------------------------------------------------------------------

  private stepLaunchTick(dtSec: number): number {
    // The ground sequencer holds the launch vehicle, still clamped down, until T+0. Columbia's
    // computer is already running, its clock counting up to zero.
    if (this.launchStep.state.missionTimeSec < -1e-9) {
      const waiting = this.launchPhysics.step(dtSec);
      this.launchStep = waiting;
      this.launchComputer.pushSensors(waiting.state, waiting.pipaDeltaPulses, waiting.launch);
      return this.advanceFixedAgcTick(dtSec);
    }

    if (this.operationMode === "AUTO") {
      const seen = {
        missionTimeSec: this.launchStep.state.missionTimeSec,
        progLampLit: this.launchComputer.isProgLampLit(),
      };
      for (const action of this.launchCrew.step(seen)) {
        this.executeCommand(action, "CREW");
      }
    }

    const authority = this.getLaunchLvdcAuthority();
    const lvdcCmd = this.instrumentUnit.stepLaunch(
      dtSec,
      this.launchStep.state.missionTimeSec,
      this.launchStep.launch,
      this.launchComputer.switches.input.engineStop,
      authority
    );
    const lvdcSnap = this.instrumentUnit.getSnapshot(authority);

    const agcActuator = this.launchComputer.readActuators();
    const actuatorCmd: SaturnVActuatorCommand =
      authority === "LVDC_PRIMARY"
        ? {
            enginesIgnited: lvdcCmd.ignited,
            throttleCmd: lvdcCmd.throttleCmd,
            centerEngineCutoff: lvdcCmd.centerEngineCutoff,
            commandedStage: lvdcSnap.activeStage,
            jettisonInterstage: lvdcCmd.jettisonInterstage,
            jettisonLes: lvdcCmd.jettisonLes,
            gimbalPitchRad: lvdcCmd.gimbalPitchRad,
            gimbalYawRad: lvdcCmd.gimbalYawRad,
            rollTorqueCmd: clamp(
              lvdcCmd.rcsTorqueCmdBodyNm[2] / LVDC_ROLL_TORQUE_FULL_SCALE_NM,
              -1,
              1
            ),
          }
        : agcActuator;

    const result = this.launchPhysics.step(dtSec, actuatorCmd);
    this.launchStep = result;
    this.instrumentUnit.senseLaunch(dtSec, result.state);

    // Continuously update full vehicle propellant tree from actual burned stages
    if (result.launch.activeStage === 1) {
      this.propTree.s1cPropKg = result.launch.stagePropellantKg;
    } else if (result.launch.activeStage === 2) {
      this.propTree.s1cPropKg = 0;
      this.propTree.s2PropKg = result.launch.stagePropellantKg;
    } else {
      this.propTree.s1cPropKg = 0;
      this.propTree.s2PropKg = 0;
      this.propTree.s4bPropKg = result.launch.stagePropellantKg;
    }

    this.launchComputer.pushSensors(result.state, result.pipaDeltaPulses, result.launch);
    const mctsAdvanced = this.advanceFixedAgcTick(dtSec);

    this.observeLaunch();
    this.launchComputer.recordTelemetry(mctsAdvanced);
    this.eventRecorder.recordPosition(result.state.positionEnuM);

    // After SECO-1 settles briefly in Earth Parking Orbit, perform exact zero-reset Handoff 1
    if (result.launch.activeStage === 4) {
      this.epoSettleElapsedSec += dtSec;
      const orbit = convertLaunchStateToCislunarInitial(result.state, result.launch, this.propTree);
      this.workGroundLoop(
        "PARKING_ORBIT",
        {
          tSec: orbit.missionTimeSec,
          posEciM: orbit.positionEciM,
          velEciMps: orbit.velocityEciMps,
        },
        result.state.mass.totalMassKg
      );
      if (this.epoSettleElapsedSec >= EPO_HANDOFF_SETTLE_SEC - 1e-9) {
        this.performHandoff1LaunchToCislunar();
      }
    }

    return mctsAdvanced;
  }

  private performHandoff1LaunchToCislunar(): void {
    const secoState = this.launchStep.state;
    const secoLaunch = this.launchStep.launch;

    // Exact mathematical EARTH_KSC_ENU -> EARTH_INERTIAL transform (zero propellant/mass reset!)
    const cislunarInit = convertLaunchStateToCislunarInitial(secoState, secoLaunch, this.propTree);
    this.cislunarStep = this.cislunarPhysics.resetFromExactEciState(cislunarInit);

    // The computer and its platform fly on. Only the wiring around them changes.
    this.cislunarComputer.takeOver(this.launchComputer.switches);
    const { missionTimeSec } = this.cislunarStep.state;
    this.cislunarCrew.resetDynamic(missionTimeSec);
    this.cislunarCrew.scheduleProcedure({
      id: "epo-p00",
      missionTimeSec: missionTimeSec + 2,
      keys: PARKING_ORBIT_KEYS,
    });

    this.handoffCount += 1;
    this.activeLeg = "CISLUNAR";
    this.cislunarMode = "EPO_COAST";
    // The stick that could steer the Saturn in ascent now belongs to a ship in orbit
    if (this.operationMode === "MANUAL") {
      this.setControlMode(CISLUNAR_LOI_STAGE.defaultControlMode.MANUAL);
    }
    this.epoCoastElapsedSec = 0;
    this.isDynamicContinuousCislunar = true;
    this.coastBurns = ["MCC2", "LOI1"];
    this.cachedPredictedArc = this.cislunarPhysics.predictTrajectory(80).pointsEciM;

    this.prevCislunarPhase = "EARTH_ORBIT";
    this.prevCislunarIgnited = false;
    this.prevCislunarEngine = "NONE";
    this.prevStackConfig = "SIVB_STACK";
    this.prevDominantBody = "EARTH";
    this.prevLosBehindMoon = false;
    this.prevPtcRolling = false;

    // Preserve unified mission event log while resetting trajectory history to the new ECI frame
    this.eventRecorder.resetHistoryOnly(this.cislunarStep.state.positionEnuM);
    this.triggerContinuousCallout("EPO_COAST");
    this.recordEvent(
      "STAGE",
      "success",
      "HANDOFF 1 — EARTH PARKING ORBIT (ECI)",
      `Zero-reset KSC ENU -> ECI transform complete (${Math.round(this.propTree.s4bPropKg)} kg S-IVB fuel, ${this.injectionTimeSec === null ? "no TLI target in the LVDC" : `TLI at T+${Math.round(this.injectionTimeSec)} s`}).`
    );
  }

  private getLaunchLvdcAuthority(): LvdcAuthority {
    return this.operationMode === "AUTO" ? "LVDC_PRIMARY" : "CMC_BACKUP";
  }

  private observeLaunch(): void {
    this.launchComputer.syncDisplayAlarms();
    const v = this.launchStep.state;
    const l = this.launchStep.launch;

    if (l.holdDownReleased && !this.prevHoldDownReleased) {
      this.recordEvent(
        "STAGE",
        "success",
        "LIFTOFF — LC-39A",
        "5x F-1 mainstage thrust confirmed; hold-down arms released."
      );
      this.prevHoldDownReleased = true;
    }
    if (l.towerCleared && !this.prevTowerCleared) {
      this.recordEvent(
        "STAGE",
        "info",
        "TOWER CLEARED",
        `Saturn V cleared 120 m LUT at T+${v.missionTimeSec.toFixed(1)} s.`
      );
      this.prevTowerCleared = true;
    }
    if (
      !this.maxQLogged &&
      l.aero.maxQPa > 20_000 &&
      l.aero.dynamicPressurePa < l.aero.maxQPa * 0.96
    ) {
      this.maxQLogged = true;
      this.recordEvent(
        "PHASE",
        "info",
        "MAX-Q PASSED",
        `Peak dynamic pressure ${(l.aero.maxQPa / 1000).toFixed(1)} kPa at Mach ${l.aero.machNumber.toFixed(2)}.`
      );
    }
    if (l.centerEngineCutoff && !this.prevCenterCutoff) {
      const label = l.activeStage === 1 ? "S-IC IECO" : "S-II CECO";
      this.recordEvent(
        "PROP",
        "info",
        label,
        `Inboard center engine cut off at T+${v.missionTimeSec.toFixed(1)} s (4 outboard engines active).`
      );
    }
    this.prevCenterCutoff = l.centerEngineCutoff;

    if (!l.interstageAttached && this.prevInterstageAttached) {
      this.recordEvent(
        "STAGE",
        "info",
        "INTERSTAGE JETTISON",
        `S-IC/S-II interstage skirt separated at T+${v.missionTimeSec.toFixed(1)} s.`
      );
      this.prevInterstageAttached = false;
    }
    if (!l.lesAttached && this.prevLesAttached) {
      this.recordEvent(
        "STAGE",
        "info",
        "LES TOWER JETTISON",
        `Launch Escape System tower jettisoned at T+${v.missionTimeSec.toFixed(1)} s.`
      );
      this.prevLesAttached = false;
    }
    if (l.activeStage !== this.prevLaunchStage) {
      if (l.activeStage === 2) {
        this.recordEvent(
          "STAGE",
          "success",
          "S-IC / S-II STAGING",
          `S-IC separated at alt ${(v.altitudeM / 1000).toFixed(1)} km; 5x J-2 S-II ignition.`
        );
      } else if (l.activeStage === 3) {
        this.recordEvent(
          "STAGE",
          "success",
          "S-II / S-IVB STAGING",
          `S-II separated at alt ${(v.altitudeM / 1000).toFixed(1)} km; single J-2 S-IVB ignition.`
        );
      } else if (l.activeStage === 4) {
        this.recordEvent(
          "STAGE",
          "success",
          "SECO-1 — EARTH PARKING ORBIT",
          `S-IVB cutoff at T+${v.missionTimeSec.toFixed(1)} s, alt ${(v.altitudeM / 1000).toFixed(1)} km, ${Math.round(l.stagePropellantKg)} kg TLI propellant remaining.`
        );
      }
      this.prevLaunchStage = l.activeStage;
    }
  }

  // -------------------------------------------------------------------------
  // LEG 2: Cislunar (EPO Coast -> TLI -> TD&E -> Coast/MCC-2 -> LOI-1/2 -> Undock -> DOI -> PDI)
  // -------------------------------------------------------------------------

  private computeHighWarpCoastBudget(remaining: number): {
    readonly budgetSec: number;
    readonly maxSubstepSec: number;
  } | null {
    // Long steps do not carry the CMC's attitude loop, which the stick works through
    if (this.timeScale <= 16 || this.isFlownByHand()) return null;
    // Nor the keyboard, nor P40 turning the ship and burning the engine
    const beforeBurnSec = this.coastBeforeKeyedBurnSec();
    if (beforeBurnSec === null) return null;
    remaining = Math.min(remaining, beforeBurnSec);
    const awaitingBurn = beforeBurnSec < Infinity;
    const flownByCmc = !this.lmOrbit && this.cislunarMode !== "EPO_COAST";
    if (flownByCmc && this.isCmcSettling()) return null;

    if (this.cislunarMode === "EPO_COAST") {
      if (this.isCrewBusy() || this.cislunarComputer.readProgramState().progId === 15) return null;
      // Only the LVDC's attitude loop is carried through long steps, not the CMC's
      if (this.getCislunarLvdcAuthority() !== "LVDC_PRIMARY") return null;
      const nextSec = this.nextParkingOrbitEventSec();
      const dist =
        nextSec === null
          ? remaining
          : nextSec - EPO_COAST_EXIT_BEFORE_EVENT_SEC - this.cislunarStep.state.missionTimeSec;
      if (dist <= 1e-6) return null;
      return {
        budgetSec: Math.min(remaining, dist),
        maxSubstepSec: HIGH_WARP_ORBIT_SUBSTEP_SEC,
      };
    }

    if (this.cislunarMode === "AGC_TLI_TDE_COAST") {
      const phase = this.getEffectiveCislunarPhase();
      const coasting = phase === "TRANSLUNAR_COAST" || (awaitingBurn && phase === "MCC_BURN");
      if (!coasting || this.isCrewBusy()) return null;

      const tNow = this.cislunarStep.state.missionTimeSec;
      if (!awaitingBurn && (this.keyedBurn || this.isTurningPlatform())) return null;
      const crewStartSec = this.nextCrewStartSec();
      const dist =
        crewStartSec === null ? remaining : crewStartSec - COAST_EXIT_BEFORE_CREW_SEC - tNow;
      if (dist <= 1e-6) return null;
      return {
        budgetSec: Math.min(remaining, dist),
        maxSubstepSec: HIGH_WARP_TRANSLUNAR_SUBSTEP_SEC,
      };
    }

    if (awaitingBurn && (this.cislunarMode === "LOI1_AGC" || this.cislunarMode === "LOI2_AGC")) {
      // Keyed for long after its PAD's time
      return { budgetSec: remaining, maxSubstepSec: HIGH_WARP_ORBIT_SUBSTEP_SEC };
    }

    if (this.cislunarMode === "CIRCULAR_ORBIT" && !this.doiPlan) {
      // Coasting until the next PAD comes up.
      return { budgetSec: remaining, maxSubstepSec: HIGH_WARP_ORBIT_SUBSTEP_SEC };
    }

    if (this.cislunarMode === "LOI2_COAST") {
      if (!awaitingBurn && this.isTurningPlatform()) return null;
      const tToCrew = this.estimateTimeToCrewStartSec();
      if (tToCrew !== null && tToCrew <= COAST_EXIT_BEFORE_CREW_SEC) return null;
      return {
        budgetSec: Math.min(remaining, (tToCrew ?? Infinity) - COAST_EXIT_BEFORE_CREW_SEC),
        maxSubstepSec: HIGH_WARP_ORBIT_SUBSTEP_SEC,
      };
    }

    if (this.cislunarMode === "CIRCULAR_ORBIT") {
      const tToUndock = this.estimateTimeToUndockingSec();
      if (tToUndock !== null && tToUndock > 45) {
        return {
          budgetSec: Math.min(remaining, tToUndock - 30),
          maxSubstepSec: HIGH_WARP_ORBIT_SUBSTEP_SEC,
        };
      }
      return null;
    }

    // The LGC has to run without gaps from P63 selection to ignition.
    if (this.lmOrbit && this.descentComputer.readDescentPreparation().inP63) return null;

    if (this.cislunarMode === "LM_ORBIT") {
      return { budgetSec: remaining, maxSubstepSec: HIGH_WARP_ORBIT_SUBSTEP_SEC };
    }

    if (this.cislunarMode === "DOI_COAST_TO_PDI") {
      if (this.isEagleBusy()) return null;
      const pad = this.crewPads.descent;
      const dist = pad
        ? pad.selectP63Sec - COAST_EXIT_BEFORE_P63_SEC - this.lmOrbitalTimeSec
        : remaining;
      if (dist <= 1e-6) return null;
      return {
        budgetSec: Math.min(remaining, dist),
        maxSubstepSec: HIGH_WARP_ORBIT_SUBSTEP_SEC,
      };
    }

    return null;
  }

  private stepCislunarHighWarpSubstep(hSec: number): number {
    if (this.lmOrbit) return this.coastLm(this.lmOrbit, hSec);

    const isEpo = this.cislunarMode === "EPO_COAST";
    const isLunarOrb = this.cislunarMode === "LOI2_COAST" || this.cislunarMode === "CIRCULAR_ORBIT";
    const ptcActive = this.cislunarComputer.isRollingForPtc();
    // In parking orbit the LVDC goes on holding the attitude, with the same loop as at 40 Hz
    const holding = isEpo
      ? this.instrumentUnit.stepOrbit(
          hSec,
          this.cislunarStep,
          this.cislunarComputer.switches.input.engineStop,
          this.getCislunarLvdcAuthority()
        )
      : null;

    const result = this.cislunarPhysics.stepCoast(hSec, {
      ptcRollActive: ptcActive,
      freeTurnRadPerSec: this.driftRates(),
      holdTorqueBodyNm: holding?.rcsTorqueCmdBodyNm,
    });
    this.cislunarStep = result;

    if (isEpo) {
      this.epoCoastElapsedSec += hSec;
      this.instrumentUnit.senseOrbit(hSec, result.state);
      this.watchForMissedInjection();
    }

    this.cislunarGroundLoop();
    if (this.cislunarMode === "LOI2_COAST") {
      this.workNextCoastBurn();
    } else if (this.cislunarMode === "CIRCULAR_ORBIT") {
      this.checkCircularOrbitUndockingWindow();
    }

    // Refresh trajectory predictor deterministically by sim time
    this.simTimeSincePredictSec += hSec;
    const predictInterval =
      isEpo || isLunarOrb
        ? 120.0
        : this.cislunarStep.cislunar.moonDistanceM < LUNAR_SOI_RADIUS_M
          ? COAST_PREDICT_INTERVAL_SOI_SEC
          : COAST_PREDICT_INTERVAL_DEEP_SEC;
    if (this.simTimeSincePredictSec >= predictInterval - 1e-9) {
      this.refreshCislunarPrediction(false);
    }

    // Periodic lightweight AGC monitor slice so DSKY remains live during high-warp coast
    let mctsAdvanced = 0;
    this.coastAgcAccumSec += hSec;
    if (this.coastAgcAccumSec >= COAST_AGC_MONITOR_INTERVAL_SEC - 1e-9) {
      this.coastAgcAccumSec = 0;
      this.cislunarComputer.pushSensors(
        this.cislunarStep.state,
        [0, 0, 0],
        this.cislunarStep.cislunar
      );
      mctsAdvanced = this.cislunarComputer.advanceMcts(COAST_AGC_MONITOR_MCTS).mctsAdvanced;
      this.cislunarComputer.recordTelemetry(mctsAdvanced);
    }
    this.cislunarComputer.runClockOnly(hSec - (mctsAdvanced * 3) / 256_000);

    this.observeCislunar();
    this.eventRecorder.recordPosition(this.cislunarStep.state.positionEnuM);
    return mctsAdvanced;
  }

  private stepCislunarTick(dtSec: number): number {
    // 1. Scripted Apollo 11 crew operates CMC DSKY in AUTO
    if (this.operationMode === "AUTO") {
      const tCrew = this.lmOrbital ? this.lmOrbitalTimeSec : this.cislunarStep.state.missionTimeSec;
      const seen = {
        missionTimeSec: tCrew,
        progLampLit: this.orbitComputer.isProgLampLit(),
      };
      for (const action of this.cislunarCrew.step(seen)) {
        this.executeCommand(action, "CREW");
      }
      this.flyDocking();
    }

    // 2. Dispatch active Cislunar sub-mode
    if (this.lmOrbit) return this.stepLmOrbitalTick(dtSec);

    // Standard 40 Hz closed-loop LVDC + COLOSSUS-249 stepping
    const isEpoCoast = this.cislunarMode === "EPO_COAST";
    if (isEpoCoast) {
      this.epoCoastElapsedSec += dtSec;
    }
    if (isEpoCoast) this.watchParkingOrbit();
    else if (this.lvdcCountedDown) this.watchForMissedInjection();

    const authority = this.getCislunarLvdcAuthority();
    const lvdcCmd = this.instrumentUnit.stepOrbit(
      dtSec,
      this.cislunarStep,
      this.cislunarComputer.switches.input.engineStop,
      authority
    );
    const lvdcSnap = this.instrumentUnit.getSnapshot(authority);

    // Until the spacecraft leaves it, the Saturn obeys its own computer or, on backup, the CMC.
    const flown: CislunarActuatorCommand =
      authority === "LVDC_PRIMARY"
        ? {
            engineId: lvdcCmd.engineId,
            ignited: lvdcCmd.ignited,
            gimbalPitchRad: lvdcCmd.gimbalPitchRad,
            gimbalYawRad: lvdcCmd.gimbalYawRad,
            rcsTorqueCmdBodyNm: lvdcCmd.rcsTorqueCmdBodyNm,
            rcsTranslationCmdBodyN: ZERO_VEC3,
            vgoMps: lvdcSnap.velocityToGoMps,
          }
        : this.cislunarComputer.readActuators();
    const actuatorCmd: CislunarActuatorCommand = {
      ...flown,
      separateLv: this.thrownSwitches.has("CSM_LV_SEP"),
      extractLm: this.thrownSwitches.has("SIVB_LM_SEP"),
    };
    this.thrownSwitches.clear();

    const result = this.cislunarPhysics.step(dtSec, actuatorCmd);
    this.cislunarStep = result;
    if (authority !== "DETACHED") this.instrumentUnit.senseOrbit(dtSec, result.state);
    this.syncPropTreeFromCislunar();

    this.simTimeSincePredictSec += dtSec;
    if (this.simTimeSincePredictSec >= ACTIVE_PREDICT_INTERVAL_SEC - 1e-9) {
      this.refreshCislunarPrediction(false);
    }

    this.cislunarComputer.pushSensors(result.state, result.pipaDeltaPulses, result.cislunar);
    const mctsAdvanced = this.advanceFixedAgcTick(dtSec);

    this.observeCislunar();
    this.cislunarComputer.recordTelemetry(mctsAdvanced);
    this.eventRecorder.recordPosition(result.state.positionEnuM);

    this.cislunarGroundLoop();
    // Check continuous state-machine transitions after AGC & physics step
    this.evaluateCislunarModeTransitions();

    return mctsAdvanced;
  }

  /** Whether the hand controllers are off centre on the ship being followed. */
  private isFlownByHand(): boolean {
    const { input, translation } = this.orbitComputer.switches;
    return (
      this.operationMode === "MANUAL" &&
      this.reentryStep === null &&
      [input.pitchRateCmd, input.rollRateCmd, input.yawRateCmd, ...translation].some((c) => c !== 0)
    );
  }

  /** The CMC's autopilot has the jets, and they have propellant. */
  private isCmcSteering(): boolean {
    return (
      this.cislunarComputer.switches.controlMode !== "MANUAL_DIRECT" &&
      this.cislunarStep.cislunar.smRcsPropellantKg > SM_RCS_EMPTY_KG
    );
  }

  /** Fastest the ship is turning about any of its axes (rad/s). */
  private fastestRateRadPerSec(): number {
    return Math.max(...this.cislunarStep.state.angularVelocityBodyRadPerSec.map(Math.abs));
  }

  /**
   * How long the ship coasts before the CMC is needed for a burn somebody has keyed in: `null` if
   * it is needed now, `Infinity` if there is no burn. Long steps leave the engine and the
   * autopilot out, so they wait until the engine is off and P40 has finished turning the ship.
   */
  private coastBeforeKeyedBurnSec(): number | null {
    if (this.burnDeck.engineLit) return null;
    if (this.lmOrbit) return this.isBurnInHand() ? null : Infinity;
    if (!this.isBurnInHand()) return Infinity;
    const { tIgnSec, armed } = this.cislunarComputer.readPendingBurn()!;
    if (tIgnSec === null || this.isHandWorkRecent()) return null;
    if (this.cislunarComputer.isTorquingPlatform()) return null;
    const pointed =
      this.cislunarComputer.isAtBurnAttitude() && this.fastestRateRadPerSec() <= HELD_RAD_S;
    // An autopilot that is off, or has no jets, will not turn the ship however long it is given
    if (armed && this.isCmcSteering() && !pointed) return null;
    const waitSec = tIgnSec - PAD_ENTRY_LEAD_SEC - this.cislunarStep.state.missionTimeSec;
    return waitSec > 1e-6 ? waitSec : null;
  }

  /** Turn a long coast step carries on. Rates are the CMC's to remove, so none is dropped here. */
  private driftRates(): Vec3 {
    const cmc = this.cislunarComputer;
    // What is left once held is a limit cycle about the attitude held, with no net turn
    return this.isCmcSteering() && (cmc.isHoldingAttitude() || cmc.isAtBurnAttitude())
      ? ZERO_VEC3
      : this.cislunarStep.state.angularVelocityBodyRadPerSec;
  }

  /** The CMC is still damping a turn, or starting the PTC roll: too soon for long steps. */
  private isCmcSettling(): boolean {
    if (!this.isCmcSteering()) return false;
    const [yaw, pitch, roll] = this.cislunarStep.state.angularVelocityBodyRadPerSec;
    const across = Math.max(Math.abs(yaw), Math.abs(pitch));
    if (this.cislunarComputer.isRollingForPtc()) {
      return roll < PTC_ESTABLISHED_RAD_S || across > PTC_WOBBLE_RAD_S;
    }
    return this.cislunarComputer.isHoldingAttitude() && this.fastestRateRadPerSec() > HELD_RAD_S;
  }

  /** The crew is at the DSKY, or watching the PTC roll build up. */
  private isCrewBusy(): boolean {
    const { missionTimeSec, angularVelocityBodyRadPerSec } = this.cislunarStep.state;
    const typing = this.operationMode === "AUTO" && this.cislunarCrew.isTyping(missionTimeSec);
    const rollRate = angularVelocityBodyRadPerSec[2];
    const startingPtc = this.isCmcSteering() && this.cislunarComputer.isRollingForPtc();
    return typing || (startingPtc && rollRate < PTC_ESTABLISHED_RAD_S);
  }

  /** Injection time the LVDC is waiting for or flying, or `null` with no target aboard. */
  private get injectionTimeSec(): number | null {
    return this.instrumentUnit.getSnapshot().injectionTimeSec;
  }

  /** The crew's PAD entry or the LVDC's ignition, whichever is next, or `null` for neither. */
  private nextParkingOrbitEventSec(): number | null {
    const now = this.cislunarStep.state.missionTimeSec;
    const pad = this.tliPlan;
    const times = [this.injectionTimeSec ?? NEVER_SEC];
    if (pad && !this.injectionKeyed && pad.tIgnSec > now) {
      times.push(pad.tIgnSec - TLI_PAD_ENTRY_LEAD_SEC);
    }
    if (!this.injectionMissed) times.push(this.expectedInjectionSec());
    const next = Math.min(...times);
    return next === NEVER_SEC ? null : next;
  }

  /** When the crew expects the S-IVB to light: from their PAD, or from the flight plan. */
  private expectedInjectionSec(): number {
    return (this.tliPlan ?? flightPlanPad("TLI")).tIgnSec;
  }

  /** The last minutes in parking orbit: the crew keys P15, and the LVDC counts down by itself. */
  private watchParkingOrbit(): void {
    const { missionTimeSec } = this.cislunarStep.state;
    const pad = this.tliPlan;
    if (
      pad &&
      !this.injectionKeyed &&
      missionTimeSec >= pad.tIgnSec - TLI_PAD_ENTRY_LEAD_SEC &&
      missionTimeSec < pad.tIgnSec
    ) {
      this.injectionKeyed = true;
      this.cislunarCrew.scheduleProcedure({
        id: "epo-p15",
        missionTimeSec,
        keys: injectionPadKeys(pad),
      });
    }

    const tIgnSec = this.injectionTimeSec;
    if (this.cislunarStep.cislunar.engineIgnited) {
      this.cislunarMode = "AGC_TLI_TDE_COAST";
    } else if (tIgnSec !== null && tIgnSec - missionTimeSec <= 10) {
      this.cislunarMode = "AGC_TLI_TDE_COAST";
      this.lvdcCountedDown = true;
      this.triggerContinuousCallout("TLI_GO");
      const onCmc = this.getCislunarLvdcAuthority() === "CMC_BACKUP";
      const cmcReady = this.cislunarComputer.hasInjectionLoaded();
      const who = onCmc
        ? cmcReady
          ? "The CMC has the S-IVB, and P15 will relight it at the time keyed in."
          : "The CMC has the S-IVB, but its P15 has no injection keyed in and will not relight it."
        : `The LVDC will relight the S-IVB at T+${tIgnSec.toFixed(1)} s for ${this.instrumentUnit.getSnapshot().velocityToGoMps.toFixed(1)} m/s`;
      this.recordEvent(
        onCmc && !cmcReady ? "ALARM" : "PHASE",
        onCmc && !cmcReady ? "warn" : "info",
        "GO FOR TLI — 10-SECOND COUNTDOWN",
        `${who}${onCmc ? "" : ` (${Math.round(this.propTree.s4bPropKg)} kg S-IVB propellant).`}`
      );
    }
    this.watchForMissedInjection();
  }

  /** Say so when the injection time goes by and the S-IVB is still cold. The flight stays in orbit. */
  private watchForMissedInjection(): void {
    if (this.injectionMissed || this.injectionFlown || this.injectionTimeSec !== null) return;
    const { state, cislunar } = this.cislunarStep;
    if (cislunar.engineIgnited || cislunar.stackConfig !== "SIVB_STACK") return;
    const countedDown = this.lvdcCountedDown;
    if (!countedDown && state.missionTimeSec < this.expectedInjectionSec() + TLI_OVERDUE_SEC)
      return;
    this.injectionMissed = true;
    this.lvdcCountedDown = false;
    this.cislunarMode = "EPO_COAST";
    const [cause, detail] = this.whyInjectionWasMissed(countedDown);
    this.recordEvent(
      "ALARM",
      "warn",
      `TLI NOT FLOWN — ${cause}`,
      `The planned ignition time passed. ${detail} The stack stays in parking orbit.`
    );
  }

  private whyInjectionWasMissed(
    lvdcCountedDown: boolean
  ): readonly [cause: string, detail: string] {
    if (!lvdcCountedDown) {
      return [
        "NO TARGET IN THE LVDC",
        "No usable injection command reached the LVDC from Mission Control, so it did not relight the S-IVB.",
      ];
    }
    if (this.cislunarComputer.switches.input.engineStop) {
      return [
        "ENGINE STOP",
        "The crew held the engine stop, and the LVDC's ignition window closed.",
      ];
    }
    return [
      "CMC HAD THE S-IVB",
      "The crew had taken the S-IVB from the LVDC and given it to the CMC, whose P15 did not light it. By now it is too late for the LVDC to.",
    ];
  }

  /** The crew takes the hand controllers for transposition and docking, if there is any left. */
  private startDocking(): void {
    const { stackConfig, lmDocked } = this.cislunarStep.cislunar;
    if (this.operationMode !== "AUTO" || !this.injectionFlown || this.lmOrbit) return;
    if (stackConfig === "CSM_LM_DOCKED") return;
    this.dockingPilot.takeOver(
      this.cislunarStep.state.missionTimeSec,
      stackConfig === "SIVB_STACK" ? "ON_SATURN" : lmDocked ? "CAPTURED" : "LOOSE"
    );
  }

  /** What the crew sees through the docking window, and what their hands do about it. */
  private flyDocking(): void {
    if (!this.dockingPilot.flying) return;
    const { lmDocked } = this.cislunarStep.cislunar;
    const bodies = lmDocked ? null : this.cislunarPhysics.dockingBodies();
    const actions = this.dockingPilot.step({
      missionTimeSec: this.cislunarStep.state.missionTimeSec,
      sight: bodies ? lookThroughDockingSight(...bodies) : null,
      captured: lmDocked,
    });
    for (const action of actions) this.executeCommand(action, "CREW");
  }

  protected override operateSwitch(id: CrewSwitchId): void {
    if (this.activeLeg !== "CISLUNAR" || this.lmOrbit) return;
    this.thrownSwitches.add(id);
  }

  private evaluateCislunarModeTransitions(): void {
    const phase = this.getEffectiveCislunarPhase();

    if (this.cislunarMode === "AGC_TLI_TDE_COAST") {
      if (this.keyedBurn) this.watchKeyedBurn(this.keyedBurn);
      else if (phase === "TRANSLUNAR_COAST") this.workNextCoastBurn();
      return;
    }

    if (this.cislunarMode === "LOI1_AGC" || this.cislunarMode === "LOI2_AGC") {
      if (this.keyedBurn) this.watchKeyedBurn(this.keyedBurn);
      return;
    }

    if (this.cislunarMode === "LOI2_COAST") {
      this.workNextCoastBurn();
      return;
    }

    if (this.cislunarMode === "CIRCULAR_ORBIT") {
      this.checkCircularOrbitUndockingWindow();
    }
  }

  /** Ignition time of a burn: from its PAD, or from the flight plan. */
  private coastBurnTimeSec(burn: CoastBurnId): number {
    const pad = this.crewPads.pad(burn);
    if (pad) return pad.tIgnSec;
    if (burn === "MCC2") return FLIGHT_PLAN.mcc2Sec;
    if (burn === "MCC5") return FLIGHT_PLAN.mcc5Sec;
    return flightPlanPad(burn).tIgnSec;
  }

  /** When the crew next has something to key in, or `null`. */
  private nextCrewStartSec(): number | null {
    const burn = this.coastBurns[0];
    if (!burn) return null;
    const torque = this.crewPads.pad(burn)?.gyroTorqueDeg;
    const torqueSec =
      torque && this.platformTurnedFor !== burn
        ? platformTurnSec(torque) + PLATFORM_TORQUE_MARGIN_SEC
        : 0;
    return this.coastBurnTimeSec(burn) - PAD_ENTRY_LEAD_SEC - torqueSec;
  }

  /** From the crew keying the torquing angles until they key the burn itself. */
  private isTurningPlatform(): boolean {
    return (
      this.cislunarComputer.isTorquingPlatform() ||
      (this.platformTurnedFor !== null && this.platformTurnedFor === this.coastBurns[0])
    );
  }

  /** The crew turns the platform if the PAD says so, then keys the burn in. The CMC flies it. */
  private workNextCoastBurn(): void {
    const { missionTimeSec } = this.cislunarStep.state;
    const crew = this.activeLeg === "RETURN" ? this.returnCrew : this.cislunarCrew;
    const burn = this.coastBurns[0];
    const startSec = this.nextCrewStartSec();
    if (!burn || startSec === null || missionTimeSec < startSec) return;

    const pad = this.crewPads.pad(burn);
    if (pad?.gyroTorqueDeg && this.platformTurnedFor !== burn) {
      this.platformTurnedFor = burn;
      crew.scheduleProcedure({
        id: `cont-${burn}-platform`,
        missionTimeSec,
        keys: platformTorqueKeys(pad.gyroTorqueDeg),
      });
      this.recordEvent(
        "PHASE",
        "info",
        `${this.operationMode === "AUTO" ? "TURNING" : "TIME TO TURN"} THE PLATFORM FOR ${BURN_NAMES[burn]}`,
        "The burn attitude would be too near gimbal lock at the present alignment."
      );
      return;
    }

    this.coastBurns.shift();
    if (!pad) {
      if (!this.crewPads.isNotNeeded(burn)) this.reportMissingPad(burn);
      else if (burn === "LOI2") this.enterLunarParkingOrbit();
      if (burn === "MCC5") this.finishReturnMidcourse(false);
      return;
    }
    this.reportPadDue(burn, "The CMC turns the ship, ignites and cuts off.");
    crew.scheduleProcedure({
      id: `cont-${burn}-pad`,
      missionTimeSec,
      keys: maneuverPadKeys(pad),
    });
    this.keyedBurn = { pad, lit: false, cutoffSec: null };
    if (burn === "LOI1") this.cislunarMode = "LOI1_AGC";
    else if (burn === "LOI2") this.cislunarMode = "LOI2_AGC";
    else if (burn === "TEI") this.returnMode = "TEI_BURN";
    else if (burn === "MCC5") this.returnMode = "MCC_RETURN_BURN";
    else this.triggerContinuousCallout("MCC2_BURN");
  }

  /** See a keyed burn through to its cutoff, or give it up if the engine never lights. */
  private watchKeyedBurn(burn: NonNullable<typeof this.keyedBurn>): void {
    const { missionTimeSec } = this.cislunarStep.state;
    const { burn: id } = burn.pad;
    if (burn.cutoffSec !== null) {
      if (id === "LOI1") this.checkLunarCapture();
      else if (id === "LOI2") this.enterLunarParkingOrbit();
      else if (missionTimeSec < burn.cutoffSec + BURN_WATCH_SEC) return;
      else if (id === "MCC2") {
        this.cislunarCrew.scheduleProcedure({ id: "ptc", missionTimeSec, keys: START_PTC_KEYS });
      }
    } else {
      if (this.cislunarComputer.isTorquingPlatform()) this.platformLastTurningSec = missionTimeSec;
      if (burn.lit || this.cislunarStep.cislunar.engineIgnited) return;
      if (missionTimeSec < burn.pad.tIgnSec + BURN_WATCH_SEC) return;
      // Somebody may be keying it for later than the PAD says, or P40 waiting for that time.
      if (this.isTurningPlatform() || this.isHandWorkRecent() || this.isBurnInHand()) return;
      this.reportBurnNotFlown(id);
      this.coastWithout(id);
      this.burnLeftUndone = id === "LOI1" || id === "LOI2" ? id : "MCC2";
    }
    this.keyedBurn = null;
  }

  /**
   * The SPS has lit: whichever scheduled burn this is, follow it to its cutoff. It may have been
   * keyed ahead of its time, or after that had passed. `null` for a burn that is none of them,
   * which leaves the timetable as it was.
   */
  private takeUpKeyedBurn(): typeof this.keyedBurn {
    if (this.keyedBurn) {
      if (!this.isLitFor(this.keyedBurn.pad)) return null;
      this.keyedBurn.lit = true;
      this.received.actedOn(this.keyedBurn.pad.burn);
      return this.keyedBurn;
    }
    const next = this.coastBurns[0];
    const now = this.cislunarStep.state.missionTimeSec;
    const pad = [next, this.burnLeftUndone]
      .map((id) => (id ? this.crewPads.pad(id) : null))
      .filter((p): p is ManeuverPad => p !== null && this.isLitFor(p))
      .sort((p, q) => Math.abs(p.tIgnSec - now) - Math.abs(q.tIgnSec - now))[0];
    if (!pad) return null;
    if (pad.burn === next) this.coastBurns.shift();
    if (pad.burn === this.burnLeftUndone) this.burnLeftUndone = null;
    if (pad.burn === "LOI1") this.cislunarMode = "LOI1_AGC";
    else if (pad.burn === "LOI2") this.cislunarMode = "LOI2_AGC";
    this.keyedBurn = { pad, lit: true, cutoffSec: null };
    this.received.actedOn(pad.burn);
    return this.keyedBurn;
  }

  /** Back to the coast that this burn was to end. */
  private coastWithout(burn: BurnId): void {
    if (burn === "LOI2") this.cislunarMode = "LOI2_COAST";
    else if (burn === "LOI1" || burn === "MCC2") this.cislunarMode = "AGC_TLI_TDE_COAST";
    else if (burn === "TEI") this.returnMode = "LM_JETTISON";
    else if (burn === "MCC5") this.returnMode = "TRANSEARTH_COAST";
  }

  /** There is time to key the burn being seen through into the CMC again. */
  private canKeyAgain(): boolean {
    const now = this.cislunarStep.state.missionTimeSec;
    return !!this.keyedBurn && now + PAD_REKEY_SEC < this.keyedBurn.pad.tIgnSec;
  }

  /** Back from MANUAL: a scheduled burn that did not get as far as P40 is keyed in from the start. */
  private resumeColumbiaKeys(): void {
    const pending = this.cislunarComputer.readPendingBurn();
    if (!pending?.armed) {
      this.putKeyedBurnBack();
      return;
    }
    const pad = this.keyedBurn?.lit ? null : this.keyedBurn?.pad;
    if (!pad || pending.tIgnSec === null || pending.tIgnSec < pad.tIgnSec + BURN_WATCH_SEC) return;
    this.recordEvent(
      "ALARM",
      "warn",
      `${BURN_NAMES[pad.burn]} IS NOT IN THE CMC`,
      `P40 holds a burn keyed in by hand, for ${(pending.tIgnSec - pad.tIgnSec).toFixed(0)} s after ${BURN_NAMES[pad.burn]} is due. The crew leaves it alone.`
    );
  }

  /** The crew has the ship, and the CMC no longer has the scheduled burn: it is to be keyed again. */
  private putKeyedBurnBack(): void {
    if (!this.keyedBurn || this.keyedBurn.lit || !this.canKeyAgain()) return;
    const { burn } = this.keyedBurn.pad;
    this.keyedBurn = null;
    this.coastBurns.unshift(burn as CoastBurnId);
    this.coastWithout(burn);
  }

  /** The burn now starting is the one on this PAD, going by its time and the velocity keyed. */
  private isLitFor(pad: ManeuverPad): boolean {
    const earlySec = pad.tIgnSec - this.cislunarStep.state.missionTimeSec;
    if (Math.abs(earlySec) < BURN_WATCH_SEC) return true;
    const offMps = Math.abs(this.cislunarComputer.readKeyedDeltaVMps() - pad.deltaVMps);
    return (
      earlySec < HAND_KEYED_EARLY_SEC &&
      offMps <= Math.max(SAME_BURN_SIZE_FRACTION * pad.deltaVMps, SAME_BURN_SIZE_MPS)
    );
  }

  /** The ship's own engine is burning for something that is not on the crew's timetable. */
  private isUnscheduledBurnLit(): boolean {
    if (this.keyedBurn?.lit) return false;
    const onSaturn = !this.lmOrbit && this.cislunarStep.cislunar.activeEngine !== "SPS";
    return this.burnDeck.engineLit && !onSaturn;
  }

  private reportUnscheduledIgnition(): void {
    if (this.lmOrbit) {
      const { vgoMps, gainedMps } = this.descentComputer.readOrbitBurn();
      this.recordEvent(
        "PROP",
        "info",
        "UNSCHEDULED BURN IGNITION — LM-5 EAGLE DPS",
        `LGC P40 lit the engine for ${(vgoMps + gainedMps).toFixed(1)} m/s keyed in by hand. It changes the orbit that descent was planned from.`
      );
      return;
    }
    this.recordEvent(
      "PROP",
      "info",
      "UNSCHEDULED BURN IGNITION — AJ10-137 SPS",
      `CMC P40 lit the engine for ${this.cislunarComputer.readKeyedDeltaVMps().toFixed(1)} m/s keyed in by hand. It is none of the scheduled burns.`
    );
  }

  private reportUnscheduledCutoff(consequence = ""): void {
    if (this.lmOrbit) {
      this.recordEvent(
        "PROP",
        "info",
        "UNSCHEDULED BURN CUTOFF",
        `The engine stopped after ${this.descentComputer.readOrbitBurn().gainedMps.toFixed(1)} m/s on the LGC's accelerometers. Perilune ${this.periluneAhead().text}. Mission Control will look at the new orbit.`
      );
      return;
    }
    this.recordEvent(
      "PROP",
      "info",
      "UNSCHEDULED BURN CUTOFF",
      `The engine stopped after ${this.cislunarComputer.readAccumulatedDeltaVMps().toFixed(1)} m/s on the CMC's accelerometers. ${consequence}`.trim()
    );
  }

  /** The timetable goes on after an unscheduled burn. P40 holds one burn, so it displaced any other. */
  private resumeTimetable(): void {
    const next = this.coastBurns[0];
    if (this.keyedBurn) {
      const name = BURN_NAMES[this.keyedBurn.pad.burn];
      const crewKeys = this.operationMode === "AUTO";
      this.reportUnscheduledCutoff(
        !this.canKeyAgain()
          ? `It took the place of ${name} in the CMC, too late to key that in again for its PAD's time.`
          : `It took the place of ${name} in the CMC. ${crewKeys ? "The crew keys that in again." : "That has to be keyed in again."}`
      );
      if (crewKeys) this.putKeyedBurnBack();
    } else if (next && this.coastBurnTimeSec(next) > this.cislunarStep.state.missionTimeSec) {
      this.reportUnscheduledCutoff(`${BURN_NAMES[next]} is still on the crew's list.`);
    } else {
      this.reportUnscheduledCutoff();
    }
  }

  /** What counts is where a burn leaves the ship: one that put it in lunar orbit was LOI-1. */
  private endUnscheduledBurn(): void {
    const { positionEnuM, velocityEnuMps, missionTimeSec } = this.cislunarStep.state;
    const captured =
      (this.cislunarMode === "AGC_TLI_TDE_COAST" || this.cislunarMode === "LOI1_AGC") &&
      this.cislunarStep.cislunar.dominantBody === "MOON" &&
      computeLunarOrbitElements(positionEnuM, velocityEnuMps, missionTimeSec).isClosedOrbit;
    if (!captured) {
      this.resumeTimetable();
      return;
    }
    this.reportUnscheduledCutoff();
    this.keyedBurn = null;
    this.burnLeftUndone = null;
    this.checkLunarCapture();
  }

  private checkLunarCapture(): void {
    const { positionEnuM, velocityEnuMps, missionTimeSec } = this.cislunarStep.state;
    const orbit = computeLunarOrbitElements(positionEnuM, velocityEnuMps, missionTimeSec);
    if (!orbit.isClosedOrbit) {
      this.cislunarMode = "AGC_TLI_TDE_COAST";
      this.burnLeftUndone = "LOI1";
      this.recordEvent(
        "ALARM",
        "warn",
        "NOT CAPTURED BY THE MOON",
        "LOI-1 ended without a closed lunar orbit; the spacecraft is leaving the Moon."
      );
      return;
    }
    this.cislunarMode = "LOI2_COAST";
    this.coastBurns = ["LOI2"];
    const { moonAltitudeM, spsPropellantKg } = this.cislunarStep.cislunar;
    this.recordEvent(
      "PHASE",
      "success",
      "LUNAR ORBIT ACHIEVED",
      `Captured into closed lunar orbit at alt ${(moonAltitudeM / 1000).toFixed(1)} km, SPS prop ${Math.round(spsPropellantKg)} kg remaining.`
    );
    this.recordEvent(
      "PHASE",
      "info",
      "COASTING TO LOI-2 PERILUNE",
      `Captured lunar orbit (${Math.round(orbit.periluneAltM / 1000)} x ${Math.round(orbit.apoluneAltM / 1000)} km); coasting to perilune for LOI-2 circularization.`
    );
  }

  /** The spacecraft's track, as Mission Control's targeting takes it. */
  private trackSpacecraft(): TrajectoryState {
    const { missionTimeSec, positionEnuM, velocityEnuMps } = this.cislunarStep.state;
    return { tSec: missionTimeSec, posEciM: positionEnuM, velEciMps: velocityEnuMps };
  }

  private reportInjection(): void {
    const { s4bPropellantKg, earthSpeedMps } = this.cislunarStep.cislunar;
    const depleted = s4bPropellantKg < S4B_DEPLETED_KG;
    this.recordEvent(
      "PROP",
      depleted ? "warn" : "success",
      depleted ? "SECO-2 — S-IVB PROPELLANT DEPLETED" : "SECO-2 — TRANSLUNAR INJECTION",
      `Cutoff at T+${this.cislunarStep.state.missionTimeSec.toFixed(1)} s, ${earthSpeedMps.toFixed(1)} m/s.`
    );
    this.missionControl.trackInjection(this.trackSpacecraft());
  }

  private reportBurnNotFlown(burn: BurnId): void {
    this.recordEvent(
      "ALARM",
      "warn",
      `${BURN_NAMES[burn]} NOT FLOWN`,
      "The ignition time passed and the engine did not light for it."
    );
  }

  /** A burn whose PAD never reached the crew is not flown. */
  private reportMissingPad(burn: BurnId): void {
    this.recordEvent(
      "ALARM",
      "warn",
      `${BURN_NAMES[burn]} NOT FLOWN`,
      `The crew has no ${BURN_NAMES[burn]} PAD from Mission Control.`
    );
  }

  /** LOI-2 is done: coast in whatever orbit it left until undocking. */
  private enterLunarParkingOrbit(): void {
    const { positionEnuM, velocityEnuMps, missionTimeSec } = this.cislunarStep.state;
    const { periluneAltM, apoluneAltM } = computeLunarOrbitElements(
      positionEnuM,
      velocityEnuMps,
      missionTimeSec
    );
    this.cislunarMode = "CIRCULAR_ORBIT";
    const tToUndock = this.estimateTimeToUndockingSec();
    this.doiWindowSec =
      tToUndock !== null ? missionTimeSec + tToUndock + FLIGHT_PLAN.undockBeforeDoiSec : null;
    const orbit = `${Math.round(periluneAltM / 1000)} x ${Math.round(apoluneAltM / 1000)} km`;
    const circular = apoluneAltM - periluneAltM < CIRCULAR_ORBIT_SPREAD_M;
    this.recordEvent(
      circular ? "PHASE" : "ALARM",
      circular ? "success" : "warn",
      circular
        ? "CIRCULAR LUNAR ORBIT — STATIO TRANQUILLITATIS PLANE"
        : "LUNAR ORBIT NOT CIRCULARIZED",
      `The orbit after LOI-2 is ${orbit}, retrograde.`
    );
  }

  private checkCircularOrbitUndockingWindow(): void {
    if (!this.doiPlan) {
      const late = this.cislunarStep.state.missionTimeSec > flightPlanPad("DOI").tIgnSec;
      if (late && !this.doiMissed) this.reportMissingPad("DOI");
      this.doiMissed ||= late;
      return;
    }
    const tToUndock = this.estimateTimeToUndockingSec();
    if (tToUndock !== null) {
      this.doiWindowSec =
        this.cislunarStep.state.missionTimeSec + tToUndock + FLIGHT_PLAN.undockBeforeDoiSec;
      if (tToUndock <= 0) {
        this.beginLmUndocking();
      }
    }
  }

  private beginLmUndocking(): void {
    const state = this.cislunarStep.state;
    const moon = getMoonStateEci(state.missionTimeSec);
    const rRel = vecSub(state.positionEnuM, moon.positionEciM);
    const vRel = vecSub(state.velocityEnuMps, moon.velocityEciMps);
    const uR = vecNormalize(rRel, LUNAR_EQUATOR_FRAME.basisX);
    const csmAtt = buildCislunarAttitude(vRel, LUNAR_EQUATOR_FRAME.basisZ);

    this.propTree.lmUndocked = true;
    this.propTree.lmGearDeployFrac = 0;
    this.gearDeployElapsedSec = 0;
    this.gearLockedLogged = false;

    // Eagle leaves with the attitude it had while docked, top to Columbia's nose.
    const { lmDpsFuelKg, lmDpsOxKg, lmRcsPropKg } = this.propTree;
    this.lmOrbit = new LmOrbitPhysicsEngine(
      {
        missionTimeSec: state.missionTimeSec,
        positionEciM: state.positionEnuM,
        velocityEciMps: state.velocityEnuMps,
        attitude: quatMul(state.attitude, LM_DOCKED_ATTITUDE),
        dpsFuelKg: lmDpsFuelKg,
        dpsOxidizerKg: lmDpsOxKg,
        rcsPropellantKg: lmRcsPropKg,
        platform: LM_PLATFORM,
      },
      this.perturbations
    );
    // CSM-107 Columbia separates gently upward (+3 m, +0.12 m/s radial) and continues in ~110 km orbit
    this.csmOrbital = {
      posEci: vecAddScaled(state.positionEnuM, uR, 3.0),
      velEci: vecAddScaled(state.velocityEnuMps, uR, 0.12),
      attitude: csmAtt,
      omegaBody: ZERO_VEC3,
    };
    this.keyedBurn = null;
    const leftInP40 = this.cislunarComputer.readPendingBurn();
    if (leftInP40?.armed && leftInP40.tIgnSec !== null) {
      this.recordEvent(
        "ALARM",
        "warn",
        "COLUMBIA'S BURN WILL NOT BE FLOWN",
        `Columbia's P40 was holding for ignition at ${formatGet(leftInP40.tIgnSec)}. From undocking on this simulation follows Eagle's computer, and Columbia only coasts.`
      );
    }
    this.descentComputer.resetSwitches(this.defaultControlMode(this.operationMode));
    this.descentComputer.powerUpInOrbit(this.buildLmOrbitalVehicleState());
    this.cislunarMode = "LM_UNDOCKING";
    this.hasLiveCsmCompanion = true;
    this.cachedPredictedArc = predictOrbitalLunarArcEci(
      state.positionEnuM,
      state.velocityEnuMps,
      state.missionTimeSec,
      3_600,
      this.perturbations
    );

    this.triggerContinuousCallout("LM_UNDOCKING");
    this.recordEvent(
      "STAGE",
      "success",
      "LM-5 EAGLE UNDOCKING — COLUMBIA & EAGLE SEPARATE",
      `LM-5 Eagle undocked from CSM-107 Columbia at alt ${(this.cislunarStep.cislunar.moonAltitudeM / 1000).toFixed(1)} km; unfolding landing gear. Eagle's own computer is in control, idling in P00.`
    );
    const { gimbalAnglesRad, gimbalLockWarning } = this.lmOrbit.state.imu;
    if (gimbalLockWarning) {
      this.recordEvent(
        "ALARM",
        "warn",
        "EAGLE UNDOCKED NEAR GIMBAL LOCK",
        `Eagle's platform has its middle gimbal at ${(gimbalAnglesRad[2] * RAD_TO_DEG).toFixed(0)}°, beyond the 70° warning. At 90° it cannot hold its alignment.`
      );
    }
  }

  /** Eagle under its own computer, from undocking to powered descent. */
  private stepLmOrbitalTick(dtSec: number): number {
    const lm = this.lmOrbit;
    if (!lm || this.cislunarMode === "LM_LOST") return 0;

    if (this.cislunarMode === "LM_UNDOCKING") this.unfoldLandingGear(dtSec);
    const pulses = lm.step(dtSec, this.descentComputer.readActuators(), this.perturbations);
    this.propTree.lmDpsFuelKg = lm.state.dpsFuelKg;
    this.propTree.lmDpsOxKg = lm.state.dpsOxidizerKg;
    this.propTree.lmRcsPropKg = lm.state.rcsPropellantKg;
    this.coastColumbia(dtSec);

    this.descentComputer.pushSensors(this.buildLmOrbitalVehicleState(), pulses);
    const uplinkWord = this.eagleUplink.step(dtSec);
    if (uplinkWord !== null) this.descentComputer.receiveUplinkWord(uplinkWord);
    const mctsAdvanced = this.advanceFixedAgcTick(dtSec);
    this.observeEagleAlarm();
    this.descentComputer.recordTelemetry(mctsAdvanced);
    this.eventRecorder.recordPosition(lm.state.positionEciM);

    if (lm.state.dps.thrustN > 0) this.takeUpHandKeyedDoi();
    this.watchEagleExtraBurn();
    if (this.cislunarMode === "LM_UNDOCKING") this.keyInDoi();
    else if (this.cislunarMode === "DOI_BURN") this.watchDoi(lm, dtSec);
    else this.watchLmOrbit(dtSec);
    return mctsAdvanced;
  }

  private unfoldLandingGear(dtSec: number): void {
    this.gearDeployElapsedSec += dtSec;
    this.propTree.lmGearDeployFrac = clamp(
      this.gearDeployElapsedSec / LM_GEAR_DEPLOY_DURATION_SEC,
      0,
      1
    );
    if (this.gearLockedLogged || this.propTree.lmGearDeployFrac < 1) return;
    this.gearLockedLogged = true;
    this.triggerContinuousCallout("GEAR_DEPLOYED");
    this.recordEvent(
      "STAGE",
      "success",
      "LANDING GEAR DEPLOYED & LOCKED",
      "All four legs are down and locked."
    );
  }

  /** At the usual time before ignition, the crew keys the DOI PAD into the LGC. */
  private keyInDoi(): void {
    const pad = this.doiPlan;
    if (!pad || this.lmOrbitalTimeSec < pad.tIgnSec - PAD_ENTRY_LEAD_SEC) return;
    this.cislunarCrew.scheduleProcedure({
      id: "cont-DOI-pad",
      missionTimeSec: this.lmOrbitalTimeSec,
      keys: maneuverPadKeys(pad),
    });
    this.keyedBurn = { pad, lit: false, cutoffSec: null };
    this.cislunarMode = "DOI_BURN";
    this.reportPadDue("DOI", "The LGC turns Eagle, ignites and cuts off.");
  }

  /** The usual time to key a PAD in has come. In MANUAL nobody but the person at the page will. */
  private reportPadDue(burn: BurnId, whatFollows: string): void {
    const name = BURN_NAMES[burn];
    const byCrew = this.operationMode === "AUTO";
    this.recordEvent(
      "PHASE",
      "info",
      `${byCrew ? "KEYING" : "TIME TO KEY"} IN ${name}`,
      `${byCrew ? `The crew is entering the ${name} PAD.` : `The ${name} PAD is yours to enter: see MESSAGES.`} ${whatFollows}`
    );
  }

  /** The engine lit for DOI ahead of the crew's timetable, or after DOI was given up: follow it. */
  private takeUpHandKeyedDoi(): void {
    const pad = this.doiPlan;
    if (this.keyedBurn || this.doiFlown || !pad) return;
    this.keyedBurn = { pad, lit: false, cutoffSec: null };
    this.cislunarMode = "DOI_BURN";
  }

  /** Eagle burning again after DOI: log it, and have Mission Control look at the new orbit. */
  private watchEagleExtraBurn(): void {
    if (!this.keyedBurn && this.isUnscheduledBurnLit()) {
      if (!this.eagleExtraBurnLit) this.reportUnscheduledIgnition();
      this.eagleExtraBurnLit = true;
      return;
    }
    if (!this.eagleExtraBurnLit) return;
    this.eagleExtraBurnLit = false;
    this.eagleExtraBurnSec = this.lmOrbitalTimeSec;
    this.reportUnscheduledCutoff();
    // The PAD aboard and the keys planned from it belong to the old orbit
    this.crewPads.dropDescent();
    this.received.voidDescent();
    this.cislunarCrew.cancelProcedure("cont-PDI-tig");
    this.cislunarCrew.cancelProcedure("cont-PDI-p63");
    this.descentPadKeyedSec = null;
    this.p63Ended = null;
    this.missionControl.trackDescentOrbitChange();
    this.pdiEstimatedTimeSec = this.periluneAhead().tSec;
    this.cislunarMode = "DOI_COAST_TO_PDI";
    this.refreshLmArc();
  }

  /** See DOI through from ignition to cutoff, or give it up if the engine never lights. */
  private watchDoi(lm: LmOrbitPhysicsEngine, dtSec: number): void {
    const burn = this.keyedBurn;
    if (!burn) return;
    const { missionTimeSec, dps } = lm.state;
    if (dps.thrustN > 0) {
      this.doiBurnDurationSec += dtSec;
      if (burn.lit) return;
      burn.lit = true;
      this.received.actedOn("DOI");
      this.doiFlown = true;
      this.doiWindowSec = missionTimeSec;
      this.triggerContinuousCallout("DOI_IGNITION");
      this.recordEvent(
        "PROP",
        "success",
        "DOI IGNITION — LM-5 EAGLE DPS",
        `LGC P40 lit the descent engine at T+${missionTimeSec.toFixed(1)} s.`
      );
      return;
    }
    if (!burn.lit) {
      if (missionTimeSec < burn.pad.tIgnSec + BURN_WATCH_SEC) return;
      // Somebody may be keying it for later than the PAD says, or P40 waiting for that time.
      if (this.isHandWorkRecent()) return;
      const waiting = this.descentComputer.readPendingBurn();
      const tooLate = waiting?.armed && (waiting.tIgnSec ?? 0) > this.latestBurnSec();
      if (this.isBurnInHand() && !tooLate) return;
      this.recordEvent(
        "ALARM",
        "warn",
        "DOI NOT FLOWN",
        tooLate
          ? `P40 is holding for ignition at ${formatGet(waiting.tIgnSec!)}, after descent should have started. Eagle stays in orbit until then.`
          : "The ignition time passed and the descent engine did not light. Eagle stays in orbit."
      );
      this.keyedBurn = null;
      this.cislunarMode = "LM_ORBIT";
      return;
    }

    this.keyedBurn = null;
    const perilune = this.periluneAhead();
    this.pdiEstimatedTimeSec = perilune.tSec;
    this.cislunarMode = "DOI_COAST_TO_PDI";
    this.refreshLmArc();
    const stopped = this.descentComputer.switches.input.engineStop;
    if (!stopped) this.triggerContinuousCallout("DOI_COAST");
    this.recordEvent(
      "PROP",
      stopped ? "warn" : "success",
      stopped ? "DOI ABORTED — ENGINE STOP" : "DOI CUTOFF — DESCENT TRANSFER ORBIT",
      `LGC P40 cut off after ${this.descentComputer.readOrbitBurn().gainedMps.toFixed(1)} m/s on its accelerometers. Perilune ${perilune.text}, ${Math.round(this.propTree.lmDpsFuelKg + this.propTree.lmDpsOxKg)} kg of descent propellant left.`
    );
  }

  /** Where Eagle's orbit next comes closest to the Moon. */
  private periluneAhead(): { readonly tSec: number; readonly text: string } {
    const { positionEciM, velocityEciMps, missionTimeSec } = this.lmOrbit!.state;
    const { timeToPeriluneSec, lunarPeriluneAltM } = predictCislunarTrajectoryEci(
      positionEciM,
      velocityEciMps,
      missionTimeSec,
      this.perturbations
    );
    return {
      tSec: missionTimeSec + (timeToPeriluneSec ?? LUNAR_REVOLUTION_SEC / 2),
      text: lunarPeriluneAltM === null ? "unknown" : `${(lunarPeriluneAltM / 1000).toFixed(2)} km`,
    };
  }

  /** Coast without running the autopilot, holding attitude. */
  private coastLm(lm: LmOrbitPhysicsEngine, hSec: number): number {
    lm.coast(hSec, this.perturbations);
    this.coastColumbia(hSec);
    let mctsAdvanced = 0;
    this.coastAgcAccumSec += hSec;
    if (this.coastAgcAccumSec >= COAST_AGC_MONITOR_INTERVAL_SEC - 1e-9) {
      this.coastAgcAccumSec = 0;
      this.descentComputer.pushSensors(this.buildLmOrbitalVehicleState(), ZERO_VEC3);
      mctsAdvanced = this.descentComputer.advanceMcts(COAST_AGC_MONITOR_MCTS).mctsAdvanced;
      this.descentComputer.recordTelemetry(mctsAdvanced);
    }
    this.descentComputer.runClockOnly(hSec - (mctsAdvanced * 3) / 256_000);
    this.eventRecorder.recordPosition(lm.state.positionEciM);
    this.observeEagleAlarm();
    this.watchLmOrbit(hSec);
    return mctsAdvanced;
  }

  private coastColumbia(hSec: number): void {
    const csm = this.csmOrbital;
    if (!csm) return;
    const next = rk4Step3BodyPointMass(
      csm.posEci,
      csm.velEci,
      this.lmOrbitalTimeSec - hSec,
      hSec,
      this.perturbations
    );
    csm.posEci = next.pos;
    csm.velEci = next.vel;
    csm.attitude = buildCislunarAttitude(
      vecSub(csm.velEci, getMoonStateEci(this.lmOrbitalTimeSec).velocityEciMps),
      LUNAR_EQUATOR_FRAME.basisZ
    );
  }

  private refreshLmArc(): void {
    const { positionEciM, velocityEciMps, missionTimeSec } = this.lmOrbit!.state;
    const endSec = this.pdiEstimatedTimeSec ?? missionTimeSec + 3_600;
    this.simTimeSincePredictSec = 0;
    this.cachedPredictedArc = predictOrbitalLunarArcEci(
      positionEciM,
      velocityEciMps,
      missionTimeSec,
      Math.max(60, endSec - missionTimeSec),
      this.perturbations
    );
  }

  /** The crew or the uplink is putting data into Eagle's computer. */
  private isEagleBusy(): boolean {
    return (
      this.eagleUplink.busy ||
      (this.descentPadKeyedSec !== null && this.lmOrbitalTimeSec < this.descentPadKeyedSec)
    );
  }

  /** Show an LGC alarm raised in orbit on the panel and in the log. */
  private observeEagleAlarm(): void {
    const { alarmCode, restartCount } = this.descentComputer.syncDisplayAlarms();
    const last = this.eagleAlarm;
    this.eagleAlarm = alarmCode === null ? null : { code: alarmCode, restarts: restartCount };
    if (alarmCode === null) return;
    if (last?.code === alarmCode && last.restarts === restartCount) return;
    const { name, detail } = programAlarmMeaning(alarmCode);
    this.recordEvent(
      "ALARM",
      "critical",
      `PROGRAM ALARM ${formatAlarmCode(alarmCode)}`,
      `${name}. ${detail}`
    );
  }

  /** Why P63 stopped before ignition, from the downlink and the panel. */
  private p63EndReason(): string {
    // The LGC drops the ignition time when it gives up P63, but not when the crew leaves it.
    if (this.descentComputer.readDescentPreparation().hasIgnitionTime) {
      return "The crew left P63 for P00 before ignition.";
    }
    const { alarmCode } = this.descentComputer.readProgramState();
    if (!this.descentComputer.switches.input.engineStop && alarmCode !== null) {
      if (P63_REFUSAL_ALARMS.has(alarmCode)) {
        const { name, detail } = programAlarmMeaning(alarmCode);
        return `The LGC gave up P63 with alarm ${formatAlarmCode(alarmCode)}: ${name}. ${detail}`;
      }
    }
    return "ENGINE STOP ended P63 before ignition.";
  }

  /** Log it when P63 ends before ignition. The crew can still select it again. */
  private watchP63(inP63: boolean): void {
    if (inP63) {
      this.p63Ended = null;
    } else if (this.eagleInP63) {
      this.p63Ended = this.p63EndReason();
      this.received.p63Stopped(this.descentComputer.readDescentPreparation().hasIgnitionTime);
      this.recordEvent("ALARM", "warn", "P63 ENDED BEFORE IGNITION", this.p63Ended);
    }
    this.eagleInP63 = inP63;
  }

  /** Log why P63 did not start for whoever selected it. The LGC only lights `OPR ERR`. */
  private watchP63Request(inP63: boolean, tSec: number): void {
    if (!this.p63Request.hasFailed(inP63, tSec)) return;
    const lgc = this.descentComputer.readDescentPreparation();
    let reason = "Its engine is on.";
    if (!lgc.hasStateVector || !lgc.hasLandingSite) {
      reason = "It has no state vector and landing site from Mission Control.";
    } else if (!lgc.hasIgnitionTime) {
      reason =
        "It has no ignition time. It drops the time when it gives up P63, so key it again in P30.";
    }
    this.received.p63Stopped(lgc.hasIgnitionTime);
    this.recordEvent("ALARM", "warn", "P63 DID NOT START", `The LGC refused it. ${reason}`);
  }

  /** Watch Eagle's orbit, and follow it into powered descent once P63 is flying. */
  private watchLmOrbit(dtSec: number): void {
    const lm = this.lmOrbit!;
    const { positionEciM, missionTimeSec } = lm.state;
    this.simTimeSincePredictSec += dtSec;
    if (this.simTimeSincePredictSec >= 60) this.refreshLmArc();

    const moon = getMoonStateEci(missionTimeSec);
    if (vecNorm(vecSub(positionEciM, moon.positionEciM)) <= MOON_RADIUS) {
      this.cislunarMode = "LM_LOST";
      this.recordEvent("ALARM", "critical", "EAGLE HIT THE MOON", "The orbit met the surface.");
      return;
    }
    // Go by what the LGC is doing, whatever time was keyed in and whatever was expected of it.
    const lgc = this.descentComputer.readDescentPreparation();
    if (lgc.averageG) {
      this.performHandoff2CislunarToDescent(lm);
      return;
    }
    this.watchP63(lgc.inP63);
    this.watchP63Request(lgc.inP63, missionTimeSec);
    if (this.cislunarMode !== "DOI_COAST_TO_PDI") return;

    this.eagleGroundLoop(lm);
    if (lgc.inP63 || this.cislunarMode !== "DOI_COAST_TO_PDI") return;

    const pad = this.crewPads.descent;
    // After another burn the next approach may be a revolution away, and contact half of one
    const expectedSec = this.eagleExtraBurnSec
      ? this.eagleExtraBurnSec + LUNAR_REVOLUTION_SEC
      : (this.pdiEstimatedTimeSec ?? missionTimeSec);
    const lastChanceSec = (pad?.tIgnSec ?? expectedSec) + BURN_WATCH_SEC;
    if (missionTimeSec < lastChanceSec) return;
    this.giveUpDescent(
      this.p63Ended ??
        (!pad
          ? "No descent PAD reached Eagle."
          : lgc.hasStateVector && lgc.hasLandingSite
            ? "The ignition time passed and P63 was not running."
            : "The LGC has no state vector and landing site from Mission Control, so it cannot run P63.")
    );
  }

  private giveUpDescent(reason: string): void {
    if (this.activeLeg === "CISLUNAR") this.cislunarMode = "LM_ORBIT";
    this.pdiEstimatedTimeSec = null;
    this.recordEvent("ALARM", "warn", "NO POWERED DESCENT", `${reason} Eagle is still in orbit.`);
  }

  /**
   * Follow Eagle on landing-site axes from here on. This changes the axes it is described in and
   * nothing else: the vehicle, its platform and its computer carry on as they were.
   */
  private performHandoff2CislunarToDescent(orbiting: LmOrbitPhysicsEngine): void {
    const lm = this.lmOrbital!;
    const csm = this.csmOrbital!;
    const tCur = this.lmOrbitalTimeSec;
    const moon = getMoonStateEci(tCur);

    const handoff = convertLunarOrbitToLmInitial(
      vecSub(lm.posEci, moon.positionEciM),
      vecSub(lm.velEci, moon.velocityEciMps),
      lm.attitude,
      lm.omegaBody,
      tCur,
      this.propTree,
      {
        getSec: tCur,
        csmStateMci: {
          positionMciM: vecSub(csm.posEci, moon.positionEciM),
          velocityMciMps: vecSub(csm.velEci, moon.velocityEciMps),
          attitudeMci: csm.attitude,
        },
      }
    );

    this.lmVehicle = this.lmPhysics.resetFromExactState({
      ...handoff.lmInitial,
      platform: LM_PLATFORM,
      carried: orbiting.carried,
    });
    const { tIgnSec } = this.descentComputer.readDescentPreparation();
    this.pdiStartTimeSec = tIgnSec;
    this.awaitingPdi = true;
    this.descentGivenUp = false;
    this.hasLiveCsmCompanion = true;
    this.cachedCsmCompanionEnu = handoff.csmCompanion;

    const { progId, phase } = this.descentComputer.readProgramState();
    this.rendezvousRadar.reset(0);
    this.descentCrew.takeOver(0);
    this.descentLog.reset(this.lmVehicle, phase);

    this.handoffCount += 1;
    this.activeLeg = "DESCENT";
    this.lmOrbit = null; // From here on Eagle is `lmVehicle`
    this.timeScale = clamp(this.timeScale, 0.1, this.stage.maxTimeScale);
    this.activeContinuousCallout = null;
    this.eventRecorder.resetHistoryOnly(this.lmVehicle.positionEnuM);

    this.recordEvent(
      "STAGE",
      "success",
      "HANDOFF 2 — P63 AVERAGE-G",
      `The LGC is in P${progId}, navigating on its accelerometers from the state vector it was sent, with ignition in ${(tIgnSec - tCur).toFixed(1)} s. Alt ${(this.lmVehicle.altitudeM / 1000).toFixed(2)} km, ${(this.lmVehicle.downrangeToTargetM / 1000).toFixed(1)} km East (${Math.round(this.propTree.lmDpsFuelKg + this.propTree.lmDpsOxKg)} kg DPS prop carried). Only the simulator's axes change here.`
    );
  }

  /** Log powered descent ignition, or that it did not happen. */
  private watchPdi(): void {
    if (!this.awaitingPdi) return;
    const { dps, missionTimeSec, altitudeM } = this.lmVehicle;
    if (dps.thrustN > 0) {
      this.awaitingPdi = false;
      this.received.actedOn("DESCENT");
      this.recordEvent(
        "PROP",
        "success",
        "PDI — POWERED DESCENT IGNITION",
        `LGC P63 lit the descent engine at T+${missionTimeSec.toFixed(1)} s, ${(altitudeM / 1000).toFixed(2)} km up.`
      );
      return;
    }
    // P63 stays the program from average-G to ignition, unless it ends early.
    const inP63 = this.descentComputer.readProgramState().progId === 63;
    this.watchP63(inP63);
    this.watchP63Request(inP63, missionTimeSec);
    if (inP63 || this.p63Ended === null || this.descentGivenUp) return;
    if (missionTimeSec < this.pdiStartTimeSec + BURN_WATCH_SEC) return;
    this.descentGivenUp = true;
    this.giveUpDescent(this.p63Ended);
  }

  private getCislunarLvdcAuthority(): LvdcAuthority {
    if (this.lmOrbital || this.cislunarStep.cislunar.stackConfig !== "SIVB_STACK") {
      return "DETACHED";
    }
    // The CMC can only steer the Saturn while it runs P15.
    const backup =
      this.operationMode === "MANUAL" && this.cislunarComputer.readProgramState().progId === 15;
    return backup ? "CMC_BACKUP" : "LVDC_PRIMARY";
  }

  private syncPropTreeFromCislunar(): void {
    const c = this.cislunarStep.cislunar;
    this.propTree.s4bPropKg = c.s4bPropellantKg;
    this.propTree.spsPropKg = c.spsPropellantKg;
    this.propTree.smRcsPropKg = c.smRcsPropellantKg;
  }

  private refreshCislunarPrediction(forceSnapshotSync: boolean): void {
    this.simTimeSincePredictSec = 0;
    const pred = this.cislunarPhysics.predictTrajectory(80);
    this.cachedPredictedArc = pred.pointsEciM;
    if (forceSnapshotSync || this.cislunarStep) {
      this.cislunarStep = this.cislunarPhysics.getSnapshot(false);
    }
  }

  private observeCislunar(): void {
    this.orbitComputer.syncDisplayAlarms();
    if (this.lmOrbit) return;

    const v = this.cislunarStep.state;
    const c = this.cislunarStep.cislunar;

    if (c.engineIgnited && !this.prevCislunarIgnited) {
      this.prevCislunarEngine = c.activeEngine;
      const burn = c.activeEngine === "SPS" ? this.takeUpKeyedBurn()?.pad.burn : null;
      if (c.activeEngine === "J2_TLI") {
        this.triggerContinuousCallout("TLI_IGNITION");
        this.received.actedOn("TLI");
      } else if (burn === "LOI1") this.triggerContinuousCallout("LOI1_IGNITION");
      else if (burn === "LOI2") this.triggerContinuousCallout("LOI2_BURN");
      if (c.activeEngine === "SPS" && !burn) {
        this.reportUnscheduledIgnition();
      } else {
        this.recordEvent(
          "PROP",
          "success",
          burn ? `${BURN_NAMES[burn]} IGNITION — AJ10-137 SPS` : "TLI IGNITION — S-IVB J-2",
          `${c.activeEngine} ignited at T+${v.missionTimeSec.toFixed(1)} s.`
        );
      }
    } else if (c.engineIgnited) {
      this.prevCislunarEngine = c.activeEngine;
    } else if (!c.engineIgnited && this.prevCislunarIgnited) {
      if (this.prevCislunarEngine === "J2_TLI") {
        this.triggerContinuousCallout("TLI_SECO2");
        this.reportInjection();
        this.injectionFlown = true;
        this.startDocking();
      } else if (!this.keyedBurn?.lit) {
        this.endUnscheduledBurn();
      } else {
        const gainedMps = this.cislunarComputer.readAccumulatedDeltaVMps();
        const { burn } = this.keyedBurn.pad;
        this.keyedBurn.cutoffSec = v.missionTimeSec;
        if (burn === "MCC2") this.mcc2DeltaVMps = gainedMps;
        if (burn === "LOI1") this.triggerContinuousCallout("LOI1_SECO");
        this.recordEvent(
          "PROP",
          "success",
          `${BURN_NAMES[burn]} CUTOFF`,
          `CMC P40 cut off after ${gainedMps.toFixed(1)} m/s on its accelerometers.`
        );
      }
      this.refreshCislunarPrediction(true);
      this.prevCislunarEngine = "NONE";
    }
    this.prevCislunarIgnited = c.engineIgnited;

    if (c.stackConfig !== this.prevStackConfig) {
      if (c.stackConfig === "CSM_FREE_TDE") {
        this.triggerContinuousCallout("TDE_SEP");
        this.recordEvent(
          "STAGE",
          "info",
          "CSM SEPARATION & SLA DEPLOY",
          "The crew threw the separation switch: the adapter panels are open and Columbia is loose."
        );
      } else if (c.stackConfig === "CSM_LM_DOCKED") {
        this.recordEvent(
          "STAGE",
          "success",
          "EAGLE EXTRACTED FROM THE S-IVB",
          `The crew threw the S-IVB/LM separation switch. ${Math.round(c.smRcsPropellantKg)} kg of SM RCS propellant left.`
        );
      }
      this.prevStackConfig = c.stackConfig;
    }

    const contact = c.dockingContact;
    if (contact && contact.missionTimeSec !== this.lastDockingContactSec) {
      this.lastDockingContactSec = contact.missionTimeSec;
      const how = `Contact at ${contact.closingMps.toFixed(3)} m/s, ${(contact.lateralM * 100).toFixed(1)} cm and ${contact.misalignmentDeg.toFixed(1)}° off.`;
      if (contact.captured) this.triggerContinuousCallout("TDE_DOCK");
      this.recordEvent(
        contact.captured ? "STAGE" : "ALARM",
        contact.captured ? "success" : "warn",
        contact.captured ? "LM-5 EAGLE HARD-DOCKED" : "NO CAPTURE — PROBE BOUNCED OFF",
        contact.captured ? how : `${how} The probe cannot latch at that.`
      );
    }

    if (c.dominantBody !== this.prevDominantBody) {
      if (c.dominantBody === "MOON") {
        const moonDistKm = (vecDistance(v.positionEnuM, c.moonPositionEciM) / 1000).toFixed(0);
        if (this.isDynamicContinuousCislunar) {
          this.triggerContinuousCallout("LUNAR_SOI");
        }
        this.recordEvent(
          "PHASE",
          "success",
          "LUNAR SPHERE OF INFLUENCE",
          `Entered Lunar SOI at ${moonDistKm} km from Moon; Moon gravity now dominant.`
        );
      }
      this.prevDominantBody = c.dominantBody;
    }

    if (c.losBehindMoon !== this.prevLosBehindMoon) {
      if (c.losBehindMoon) {
        if (this.isDynamicContinuousCislunar && this.cislunarMode !== "CIRCULAR_ORBIT") {
          this.triggerContinuousCallout("FARSIDE_LOS");
        }
        this.recordEvent(
          "PHASE",
          "warn",
          "LOSS OF SIGNAL (FAR SIDE)",
          "Passed behind the Moon. No radio contact with Earth."
        );
      } else {
        this.recordEvent(
          "PHASE",
          "info",
          "ACQUISITION OF SIGNAL (AOS)",
          "Emerged from behind the Moon — Earth telemetry link restored."
        );
      }
      this.prevLosBehindMoon = c.losBehindMoon;
    }

    const ptcRolling = this.cislunarComputer.isRollingForPtc();
    if (ptcRolling && !this.prevPtcRolling) {
      this.recordEvent(
        "PHASE",
        "info",
        "PASSIVE THERMAL CONTROL ROLL",
        "V79 has the CMC roll the ship slowly, so that the Sun warms every side alike."
      );
    }
    this.prevPtcRolling = ptcRolling;

    const phase = this.getEffectiveCislunarPhase();
    if (phase !== this.prevCislunarPhase) {
      if (phase === "TRANSLUNAR_COAST") {
        if (this.isDynamicContinuousCislunar) {
          this.triggerContinuousCallout("TRANSLUNAR_COAST");
        }
        this.recordEvent(
          "PHASE",
          "info",
          "TRANSLUNAR COAST",
          "Engines off, on the way to the Moon."
        );
      }
      this.prevCislunarPhase = phase;
    }
  }

  private getEffectiveCislunarPhase(): GuidancePhase {
    switch (this.cislunarMode) {
      case "EPO_COAST":
        return "EARTH_ORBIT";
      case "LOI1_AGC":
      case "LOI2_AGC":
        return "LOI_BURN";
      case "LOI2_COAST":
      case "CIRCULAR_ORBIT":
        return "LUNAR_ORBIT";
      case "LM_UNDOCKING":
        return "LM_UNDOCKING";
      case "DOI_BURN":
      case "DOI_COAST_TO_PDI":
        return "DOI_BURN";
      case "LM_ORBIT":
      case "LM_LOST":
        return "LUNAR_ORBIT";
      default:
        return this.getCoastingShipPhase();
    }
  }

  /** From injection to LOI: what the CMC is doing, if the state of the ship allows it. */
  private getCoastingShipPhase(): GuidancePhase {
    const { phase } = this.cislunarComputer.readProgramState();
    const { stackConfig } = this.cislunarStep.cislunar;
    if (stackConfig === "SIVB_STACK") return this.injectionFlown ? "TDE_DOCKING" : "TLI_BURN";
    if (stackConfig === "CSM_FREE_TDE") return "TDE_DOCKING";
    // P30 or P40 left running with nobody working on a burn is a coast like any other.
    const idle = !this.keyedBurn && !this.cislunarStep.cislunar.engineIgnited;
    if (phase === "MCC_BURN" && idle && !this.isBurnInHand()) return "TRANSLUNAR_COAST";
    // P20 left running after the job is done is only holding attitude.
    return phase === "TDE_DOCKING" && !this.dockingPilot.flying ? "TRANSLUNAR_COAST" : phase;
  }

  /** Automatic warp stays where every autopilot pass is run while the CMC steadies the ship. */
  private waitForCmc(): void {
    if (this.isCmcSettling()) this.timeScale = Math.min(this.timeScale, 8);
  }

  /** Automatic warp that lets the computer keep up with the keys, and stops for the ignition. */
  private paceBurnInHand(timeScale: number): number {
    const { computer, nowSec, engineLit } = this.burnDeck;
    // A scheduled burn runs at the pace of its phase
    if (this.isUnscheduledBurnLit()) return Math.min(timeScale, 1);
    if (engineLit) return timeScale;
    const key = this.lastKeypress;
    const typing = key?.by === "USER" && nowSec - key.missionTimeSec < TYPING_PAUSE_SEC;
    if (!this.isBurnInHand()) return typing ? Math.min(timeScale, 8) : timeScale;
    const { tIgnSec, armed } = computer.readPendingBurn()!;
    if (tIgnSec === null || (!armed && this.isHandWorkRecent())) return Math.min(timeScale, 8);
    const waitSec = tIgnSec - nowSec;
    if (waitSec > PAD_ENTRY_LEAD_SEC) return 64;
    return Math.min(timeScale, waitSec > 60 ? 8 : 1);
  }

  private estimateTimeToNextCislunarEventSec(): number | null {
    if (this.cislunarMode === "EPO_COAST") {
      const nextSec = this.nextParkingOrbitEventSec();
      return nextSec === null
        ? null
        : Math.max(0, nextSec - this.cislunarStep.state.missionTimeSec);
    }
    if (this.cislunarMode === "AGC_TLI_TDE_COAST") {
      if (this.keyedBurn) return 0;
      if (this.isTurningPlatform() || this.isCrewBusy()) return PAD_ENTRY_LEAD_SEC;
      const crewStartSec = this.nextCrewStartSec();
      return crewStartSec === null
        ? null
        : Math.max(0, crewStartSec + PAD_ENTRY_LEAD_SEC - this.cislunarStep.state.missionTimeSec);
    }
    if (this.cislunarMode === "LOI2_COAST") {
      if (this.isTurningPlatform()) return PLATFORM_WATCH_SEC;
      return this.estimateTimeToCrewStartSec() ?? NOTHING_DUE_SEC;
    }
    if (this.cislunarMode === "CIRCULAR_ORBIT") {
      if (!this.doiPlan && (this.doiMissed || this.crewPads.hasAnswer("DOI"))) {
        return NOTHING_DUE_SEC;
      }
      return this.estimateTimeToUndockingSec();
    }
    if (this.cislunarMode === "LM_UNDOCKING" && this.doiPlan && this.gearLockedLogged) {
      return this.doiPlan.tIgnSec - PAD_ENTRY_LEAD_SEC - this.lmOrbitalTimeSec;
    }
    if (this.cislunarMode === "DOI_BURN" && this.keyedBurn) {
      // Kept within the 8x band: the autopilot is flying.
      return clamp(this.timeToDoiSec(this.keyedBurn.pad), 0, PLATFORM_WATCH_SEC);
    }
    if (this.lmOrbit) {
      const { inP63, tIgnSec } = this.descentComputer.readDescentPreparation();
      if (inP63) return Math.max(0, tIgnSec - this.lmOrbitalTimeSec);
    }
    if (this.cislunarMode === "DOI_COAST_TO_PDI" && this.pdiEstimatedTimeSec !== null) {
      if (this.isEagleBusy()) return EAGLE_BUSY_EVENT_SEC;
      const now = this.lmOrbitalTimeSec;
      const pad = this.crewPads.descent;
      const nextSec =
        pad && now < pad.selectP63Sec
          ? pad.selectP63Sec
          : (pad?.tIgnSec ?? this.pdiEstimatedTimeSec);
      return Math.max(0, nextSec - now);
    }
    if (this.cislunarMode === "LM_ORBIT") {
      // A long step stops Eagle turning, so the autopilot has to have done that first.
      const turning = Math.hypot(...this.lmOrbit!.state.angularVelocityBodyRadPerSec);
      return turning > EAGLE_HELD_RAD_S ? PLATFORM_WATCH_SEC : NOTHING_DUE_SEC;
    }
    return null;
  }

  /** Time to DOI's ignition: the PAD's, or in MANUAL the one keyed in, if there is one (s). */
  private timeToDoiSec(pad: ManeuverPad): number {
    const now = this.lmOrbitalTimeSec;
    if (this.operationMode === "AUTO") return pad.tIgnSec - now;
    const keyedSec = this.descentComputer.readPendingBurn()?.tIgnSec ?? null;
    if (keyedSec !== null && now < keyedSec + BURN_WATCH_SEC) return keyedSec - now;
    // Past the PAD's time, somebody is still at the keys.
    return now < pad.tIgnSec ? pad.tIgnSec - now : PLATFORM_WATCH_SEC;
  }

  private estimateTimeToCrewStartSec(): number | null {
    const startSec = this.nextCrewStartSec();
    return startSec === null
      ? null
      : Math.max(0, startSec - this.cislunarStep.state.missionTimeSec);
  }

  private estimateTimeToUndockingSec(): number | null {
    if (!this.doiPlan) return null;
    return (
      this.doiPlan.tIgnSec - FLIGHT_PLAN.undockBeforeDoiSec - this.cislunarStep.state.missionTimeSec
    );
  }

  private triggerContinuousCallout(id: ContinuousMilestoneCalloutId): void {
    const v = this.getActiveVehicle();
    this.activeContinuousCallout = buildContinuousCrewCallout(id, v.missionTimeSec, v.getSec);
  }

  // -------------------------------------------------------------------------
  // LEG 3: Lunar Powered Descent (Block II LGC LUMINARY-099-PERILUNE)
  // -------------------------------------------------------------------------

  private stepDescentTick(dtSec: number): number {
    const descentElapsedSec = Math.max(0, this.lmVehicle.missionTimeSec - this.pdiStartTimeSec);

    if (this.operationMode === "AUTO") {
      const seen = {
        missionTimeSec: descentElapsedSec,
        progLampLit: this.descentComputer.isProgLampLit(),
        onSurface: this.lmVehicle.touchdownStatus.startsWith("LANDED"),
      };
      for (const action of this.descentCrew.step(seen)) {
        this.executeCommand(action, "CREW");
      }
    }

    this.descentComputer.injectCycleSteal(
      this.rendezvousRadar.step(descentElapsedSec, dtSec, this.perturbations.rrSlewAlarm1202)
    );

    const result = this.lmPhysics.step(dtSec, this.descentComputer.readActuators());
    this.lmVehicle = result.state;

    // Continuously synchronize LM propellant tree from actual DPS/RCS burn
    this.propTree.lmDpsFuelKg = result.state.propellant.dpsFuelKg;
    this.propTree.lmDpsOxKg = result.state.propellant.dpsOxidizerKg;
    this.propTree.lmRcsPropKg = result.state.propellant.rcsPropellantKg;

    // Propagate live overhead CSM-107 Columbia companion in 3-body lunar orbit
    if (this.hasLiveCsmCompanion && this.csmOrbital) {
      const nextCsm = rk4Step3BodyPointMass(
        this.csmOrbital.posEci,
        this.csmOrbital.velEci,
        this.lmVehicle.missionTimeSec - dtSec,
        dtSec,
        this.perturbations
      );
      this.csmOrbital.posEci = nextCsm.pos;
      this.csmOrbital.velEci = nextCsm.vel;
      const moonNow = getMoonStateEci(this.lmVehicle.missionTimeSec);
      const csmPosMci = vecSub(this.csmOrbital.posEci, moonNow.positionEciM);
      const csmVelMci = vecSub(this.csmOrbital.velEci, moonNow.velocityEciMps);
      this.csmOrbital.attitude = buildCislunarAttitude(csmVelMci, LUNAR_EQUATOR_FRAME.basisZ);
      const csmEnu = moonInertialToTranquilityEnu(
        csmPosMci,
        csmVelMci,
        this.csmOrbital.attitude,
        this.lmVehicle.missionTimeSec
      );
      this.cachedCsmCompanionEnu = {
        id: "csm-columbia",
        label: "CSM-107 Columbia",
        vehicleModel: "CSM_COLUMBIA",
        positionM: csmEnu.positionEnuM,
        velocityMps: csmEnu.velocityEnuMps,
        attitude: csmEnu.attitudeEnu,
        docked: false,
      };
    }

    this.descentComputer.pushSensors(result.state, result.pipaDeltaPulses);
    const mctsAdvanced = this.advanceFixedAgcTick(dtSec);

    this.watchPdi();
    this.observeDescent();
    this.descentComputer.recordTelemetry(mctsAdvanced);
    this.descentLog.recordPosition(result.state);
    this.eventRecorder.recordPosition(result.state.positionEnuM);

    // Seamless DESCENT -> ASCENT continuation after a brief Tranquility Base surface hold
    const { phase } = this.descentComputer.readProgramState();
    if (
      phase === "P68_LANDED" &&
      (this.lmVehicle.touchdownStatus === "LANDED_NOMINAL" ||
        this.lmVehicle.touchdownStatus === "LANDED_HARD") &&
      !this.descentComputer.switches.input.engineStop
    ) {
      this.landedStayElapsedSec += dtSec;
      if (this.landedStayElapsedSec >= LANDED_HOLD_BEFORE_ASCENT_SEC - 1e-9) {
        this.transitionDescentToAscent();
      }
    }

    return mctsAdvanced;
  }

  private observeDescent(): void {
    const program = this.descentComputer.syncDisplayAlarms();
    // By identity, not by count: a full log drops an old event for each new one
    const before = new Set(this.descentLog.getEvents());
    this.descentLog.observe(program, this.lmVehicle);
    for (const evt of this.descentLog.getEvents()) {
      if (before.has(evt)) continue;
      this.eventRecorder.addEvent(
        this.lmVehicle.missionTimeSec,
        evt.kind,
        evt.severity,
        evt.title,
        evt.detail
      );
    }
  }

  // -------------------------------------------------------------------------
  // Snapshot Builders
  // -------------------------------------------------------------------------

  private buildMissionContinuity(vehicle: VehicleState6Dof): MissionContinuityTelemetry {
    const getOffset = vehicle.getSec - vehicle.missionTimeSec;
    return {
      continuousMission:
        this.currentPreset === "FULL_MISSION" || this.currentPreset === "LAUNCH_FULL",
      activeLeg: this.activeLeg,
      missionElapsedSec: vehicle.getSec,
      propellants: { ...this.propTree },
      handoffCount: this.handoffCount,
      tliWindowSec: this.tliPlan ? this.tliPlan.tIgnSec : null,
      mcc2DeltaVMps: this.mcc2DeltaVMps,
      doiWindowSec: this.doiWindowSec,
      ascentWindowSec: this.liftoffWindowPlan
        ? this.liftoffWindowPlan.tLiftoffSec + getOffset
        : null,
      teiWindowSec: this.returnTeiPlan ? this.returnTeiPlan.tIgnSec + getOffset : null,
      mccReturnDeltaVMps: this.returnMccDeltaVMps,
      smJettisoned: this.propTree.smJettisoned === true,
    };
  }

  private buildLaunchSnapshot(): ObservatorySnapshot {
    const { phase } = this.launchComputer.readProgramState();
    const vehicle = this.launchStep.state;
    const launch = this.launchStep.launch;
    const klumpp = this.launchComputer.readGuidance(vehicle);
    const dap = this.launchComputer.readDap();
    const { controlMode, input } = this.launchComputer.switches;
    const authority = this.getLaunchLvdcAuthority();

    const gimbalMaxRad =
      launch.activeStage <= 3 ? SATURN_V_STAGES[launch.activeStage - 1].gimbalMaxRad : 0;
    const autoStick =
      gimbalMaxRad > 0
        ? gimbalEquivalentStick(launch.gimbalPitchRad, launch.gimbalYawRad, gimbalMaxRad, dap.roll)
        : dapEquivalentStick(dap);

    return {
      stage: LAUNCH_TLI_STAGE,
      companionBodies: this.launchStep.companionBodies,
      launch,
      lvdc: this.instrumentUnit.getSnapshot(authority),
      mission: this.buildMissionContinuity(vehicle),
      simTimeSec: vehicle.missionTimeSec,
      paused: this.paused,
      timeScale: this.timeScale,
      autoTimeScale: this.autoTimeScale,
      phase: launch.holdDownReleased ? phase : "PRE_LAUNCH",
      controlMode,
      perturbations: this.perturbations,
      vehicle,
      klumpp,
      dap,
      agc: this.launchComputer.readSnapshot(),
      crew: {
        operationMode: this.operationMode,
        stick:
          this.operationMode === "AUTO"
            ? autoStick
            : { pitch: input.pitchRateCmd, roll: input.rollRateCmd, yaw: input.yawRateCmd },
        lastKeypress: this.lastKeypress,
      },
      events: this.eventRecorder.getEvents(),
      activeCrewCallout: null,
      trajectoryHistoryEnuM: this.eventRecorder.getTrajectoryHistory(),
      predictedTrajectoryEnuM: predictLaunchOrbitalArc(vehicle, launch, this.perturbations),
      perf: { ...this.perf },
    };
  }

  private buildLmOrbitalVehicleState(): VehicleState6Dof {
    const lm = this.lmOrbital!;
    const { mass, dps, rcsJets, imu, slosh } = this.lmOrbit!.state;
    const moon = getMoonStateEci(this.lmOrbitalTimeSec);
    const rRel = vecSub(lm.posEci, moon.positionEciM);
    const vRel = vecSub(lm.velEci, moon.velocityEciMps);
    const moonDist = vecNorm(rRel);
    const moonAlt = moonDist - MOON_RADIUS;
    const uUp = vecNormalize(rRel, [0, 0, 1]);
    const vr = vecDot(vRel, uUp);
    const vh = vecNorm(vecAddScaled(vRel, uUp, -vr));
    const dpsPropTotal = this.propTree.lmDpsFuelKg + this.propTree.lmDpsOxKg;
    const dpsPropInit = LM5_DPS_FUEL_INITIAL_KG + LM5_DPS_OXIDIZER_INITIAL_KG;
    return {
      ...this.cislunarStep.state,
      missionTimeSec: this.lmOrbitalTimeSec,
      getSec: this.lmOrbitalTimeSec,
      positionEnuM: lm.posEci,
      velocityEnuMps: lm.velEci,
      attitude: lm.attitude,
      angularVelocityBodyRadPerSec: lm.omegaBody,
      eulerAnglesRad: quatToEulerZYX(lm.attitude),
      altitudeM: moonAlt,
      verticalSpeedMps: vr,
      horizontalSpeedMps: vh,
      slantRangeToTargetM: moonDist,
      downrangeToTargetM: vecNorm(lm.posEci),
      mass,
      propellant: {
        dpsFuelKg: this.propTree.lmDpsFuelKg,
        dpsOxidizerKg: this.propTree.lmDpsOxKg,
        dpsPropellantTotalKg: dpsPropTotal,
        dpsPropellantInitialKg: dpsPropInit,
        dpsPropellantPct: clamp((dpsPropTotal / dpsPropInit) * 100, 0, 100),
        hoverSecondsRemaining:
          dps.massFlowKgPerSec > 1e-6 ? dpsPropTotal / dps.massFlowKgPerSec : 0,
        rcsPropellantKg: this.propTree.lmRcsPropKg,
        rcsPropellantInitialKg: LM5_RCS_PROP_INITIAL_KG,
        sloshAngleRad: slosh.angleRad,
        lowLevelLight: dpsPropTotal < 400,
      },
      dps,
      rcsJets,
      imu,
    };
  }

  private buildLmOrbitalCislunarTelemetry(): CislunarTelemetry {
    const lm = this.lmOrbital!;
    const moon = getMoonStateEci(this.lmOrbitalTimeSec);
    const rRel = vecSub(lm.posEci, moon.positionEciM);
    const vRel = vecSub(lm.velEci, moon.velocityEciMps);
    const moonDist = vecNorm(rRel);
    const elems = computeLunarOrbitElements(lm.posEci, lm.velEci, this.lmOrbitalTimeSec);
    const earthDist = vecNorm(lm.posEci);
    let dockingRangeM = 0;
    let dockingClosureMps = 0;
    if (this.csmOrbital) {
      const relToCsm = vecSub(this.csmOrbital.posEci, lm.posEci);
      dockingRangeM = vecNorm(relToCsm);
      if (dockingRangeM > 1e-6) {
        const losDir = vecScale(relToCsm, 1 / dockingRangeM);
        dockingClosureMps = vecDot(vecSub(lm.velEci, this.csmOrbital.velEci), losDir);
      }
    }
    return {
      ...this.cislunarStep.cislunar,
      stackConfig: "CSM_FREE_TDE",
      // CSM main propulsion is idle during free-flying LM phases; live LM DPS thrust lives on `vehicle.dps`
      activeEngine: "NONE",
      engineIgnited: false,
      engineThrustN: 0,
      engineIspSec: 0,
      s4bPropellantKg: this.propTree.s4bPropKg,
      spsPropellantKg: this.propTree.spsPropKg,
      smRcsPropellantKg: this.propTree.smRcsPropKg,
      dominantBody: "MOON",
      earthDistanceM: earthDist,
      earthAltitudeM: earthDist - EARTH_RADIUS,
      earthSpeedMps: vecNorm(lm.velEci),
      moonPositionEciM: moon.positionEciM,
      moonVelocityEciMps: moon.velocityEciMps,
      moonDistanceM: moonDist,
      moonAltitudeM: moonDist - MOON_RADIUS,
      moonRelativeSpeedMps: vecNorm(vRel),
      lunarPeriluneAltM: elems.periluneAltM,
      timeToPeriluneSec:
        this.pdiEstimatedTimeSec !== null
          ? Math.max(0, this.pdiEstimatedTimeSec - this.lmOrbitalTimeSec)
          : null,
      losBehindMoon: isOccultedByMoon(lm.posEci, moon.positionEciM),
      lmDocked: false,
      dockingRangeM,
      dockingClosureMps,
      vgoMps: this.cislunarMode === "DOI_BURN" ? this.descentComputer.readOrbitBurn().vgoMps : 0,
      burnDurationSec: this.doiBurnDurationSec,
      ptcRollActive: false,
      coastIntegratorActive: this.cislunarMode === "DOI_COAST_TO_PDI" && this.timeScale > 16,
    };
  }

  private buildCislunarSnapshot(): ObservatorySnapshot {
    const phase = this.getEffectiveCislunarPhase();
    const vehicle = this.lmOrbital ? this.buildLmOrbitalVehicleState() : this.cislunarStep.state;
    const cislunar = this.lmOrbital
      ? this.buildLmOrbitalCislunarTelemetry()
      : this.cislunarStep.cislunar;

    const companionBodies: CompanionBodyState[] =
      this.lmOrbital && this.csmOrbital
        ? [
            {
              id: "csm-columbia",
              label: "CSM-107 Columbia",
              vehicleModel: "CSM_COLUMBIA",
              positionM: this.csmOrbital.posEci,
              velocityMps: this.csmOrbital.velEci,
              attitude: this.csmOrbital.attitude,
              docked: false,
            },
          ]
        : [...this.cislunarStep.companionBodies];

    const computer = this.orbitComputer;
    const klumpp = this.lmOrbit
      ? this.descentComputer.readOrbitGuidance(vehicle, cislunar, LM_PLATFORM)
      : this.cislunarComputer.readGuidance(vehicle, cislunar);
    const dap = computer.readDap();
    const { controlMode, input } = computer.switches;
    const authority = this.getCislunarLvdcAuthority();

    const gimbalMaxRad =
      cislunar.activeEngine === "J2_TLI"
        ? SIVB_TLI_SPEC.gimbalMaxRad
        : cislunar.activeEngine === "SPS"
          ? CSM_SPEC.spsGimbalMaxRad
          : 0;
    const autoStick =
      cislunar.engineIgnited && gimbalMaxRad > 0
        ? gimbalEquivalentStick(
            cislunar.gimbalPitchRad,
            cislunar.gimbalYawRad,
            gimbalMaxRad,
            dap.roll
          )
        : dapEquivalentStick(dap);

    const recentContinuous =
      this.activeContinuousCallout &&
      vehicle.missionTimeSec - this.activeContinuousCallout.missionTimeSec <= 30
        ? this.activeContinuousCallout
        : null;

    return {
      stage: CISLUNAR_LOI_STAGE,
      companionBodies,
      cislunar,
      lvdc: this.instrumentUnit.getSnapshot(authority),
      mission: this.buildMissionContinuity(vehicle),
      simTimeSec: vehicle.missionTimeSec,
      paused: this.paused,
      timeScale: this.timeScale,
      autoTimeScale: this.autoTimeScale,
      phase,
      controlMode,
      perturbations: this.perturbations,
      vehicle,
      klumpp,
      dap,
      agc: computer.readSnapshot(),
      crew: {
        operationMode: this.operationMode,
        stick:
          this.operationMode === "AUTO" && !this.dockingPilot.flying
            ? autoStick
            : { pitch: input.pitchRateCmd, roll: input.rollRateCmd, yaw: input.yawRateCmd },
        lastKeypress: this.lastKeypress,
      },
      events: this.eventRecorder.getEvents(),
      activeCrewCallout: recentContinuous,
      trajectoryHistoryEnuM: this.eventRecorder.getTrajectoryHistory(),
      predictedTrajectoryEnuM: this.cachedPredictedArc,
      perf: { ...this.perf },
    };
  }

  private buildDescentSnapshot(): ObservatorySnapshot {
    const { phase } = this.descentComputer.readProgramState();
    const klumpp = this.descentComputer.readGuidance(
      this.lmVehicle,
      this.perturbations.boulderFieldAtLanding
    );
    const vehicle = withTargetRanges(this.lmVehicle, klumpp.lpdTargetEnuM);
    const dap = this.descentComputer.readDap();
    const { controlMode, input } = this.descentComputer.switches;

    return {
      stage: POWERED_DESCENT_STAGE,
      companionBodies: this.cachedCsmCompanionEnu ? [this.cachedCsmCompanionEnu] : [],
      mission: this.buildMissionContinuity(vehicle),
      simTimeSec: vehicle.missionTimeSec,
      paused: this.paused,
      timeScale: this.timeScale,
      autoTimeScale: this.autoTimeScale,
      phase,
      controlMode,
      perturbations: this.perturbations,
      vehicle,
      klumpp,
      dap,
      agc: this.descentComputer.readSnapshot(),
      crew: {
        operationMode: this.operationMode,
        stick:
          this.operationMode === "AUTO"
            ? dapEquivalentStick(dap)
            : { pitch: input.pitchRateCmd, roll: input.rollRateCmd, yaw: input.yawRateCmd },
        lastKeypress: this.lastKeypress,
      },
      events: this.eventRecorder.getEvents(),
      activeCrewCallout: null,
      trajectoryHistoryEnuM: this.descentLog.getTrajectory(),
      predictedTrajectoryEnuM: predictTrajectory(vehicle, klumpp),
      perf: { ...this.perf },
    };
  }

  // -------------------------------------------------------------------------
  // LEG 4: Lunar Ascent, Coelliptic Rendezvous & Lunar Orbit Docking
  // -------------------------------------------------------------------------

  private resetAscentStateFields(): void {
    this.ascentMode = "SURFACE_STAY";
    this.ascentSteering = null;
    this.liftoffWindowPlan = null;
    this.surfaceStayElapsedSec = 0;
    this.ascentPitchoverLogged = false;
    this.ascentEngineStopLogged = false;
    this.ascentApsDepletedLogged = false;
    this.ascentOrbitLm = null;
    this.ascentOrbitCsm = null;
    this.ascentOrbitTimeSec = 0;
    this.ascentOrbitGetSec = 0;
    this.ascentRcsBurn = null;
    this.ascentRcsThrustN = 0;
    this.ascentRcsDirMci = ZERO_VEC3;
    this.ascentRcsTemplate = createInitialRcsJets();
    this.ascentCoastElapsedSec = 0;
    this.ascentCoastPrevVr = 0;
    this.ascentCsiPlan = null;
    this.ascentTpiPlan = null;
    this.ascentCdhTargetTimeSec = null;
    this.ascentTpiInterceptTimeSec = null;
    this.ascentMc1Done = false;
    this.ascentMc2Done = false;
    this.ascentDocked = false;
    this.ascentDockedOffsetMci = ZERO_VEC3;
    this.ascentActiveCallout = null;
    this.ascentCachedArcMci = [];
    this.ascentPredictAccumSec = 0;
    this.ascentCoastAgcAccumSec = 0;
    this.ascentLastDesiredAttEnuOrMci = [1, 0, 0, 0];
    this.dockedHoldElapsedSec = 0;
  }

  private initAscentPreset(preset: AscentScenarioPreset): void {
    this.activeLeg = "ASCENT";
    this.resetAscentStateFields();

    const bundle = ascentCheckpoint(preset);
    this.propTree = {
      s1cPropKg: 0,
      s2PropKg: 0,
      s4bPropKg: 0,
      spsPropKg: 6_800,
      smRcsPropKg: 520,
      lmDpsFuelKg: 0,
      lmDpsOxKg: 0,
      lmApsPropKg: bundle.lmApsPropKg,
      lmRcsPropKg: bundle.lmRcsPropKg,
      lmGearDeployFrac: 1.0,
      lmUndocked: true,
      lmStaged: preset !== "ASCENT_FULL",
    };

    this.ascentOrbitCsm = {
      posMci: bundle.csmPosMciM,
      velMci: bundle.csmVelMciMps,
      attMci: bundle.csmAttMci,
      omegaBody: ZERO_VEC3,
    };

    this.descentComputer.resetSwitches(
      LUNAR_ASCENT_RENDEZVOUS_STAGE.defaultControlMode[this.operationMode]
    );

    if (preset === "ASCENT_FULL" || preset === "ASCENT_LIFTOFF") {
      this.ascentPhysics.resetFromInitialCondition({
        ...createAscentPresetInitialState(preset),
        missionTimeSec: bundle.missionTimeSec,
        getSec: bundle.getSec,
      });
      this.ascentStep = this.ascentPhysics.step(0);
      const ascState = this.ascentStep.state;
      this.ascentLastDesiredAttEnuOrMci = ascState.attitude;
      this.ascentCrew.resetDynamic(ascState.missionTimeSec);

      const basis0 = getTranquilityBasisMci(ascState.missionTimeSec);
      const csmH = vecNormalize(
        vecCross(bundle.csmPosMciM, bundle.csmVelMciMps),
        vecScale(LUNAR_EQUATOR_FRAME.basisZ, -1)
      );
      const orbitNormalEnu = vecNormalize(
        mat3MulVec(mat3Transpose(basis0.rotMatEnuToMci), csmH),
        [0, -1, 0]
      );

      if (preset === "ASCENT_FULL") {
        this.ascentMode = "SURFACE_STAY";
        this.liftoffWindowPlan = computeLunarLiftoffWindowSec(
          ascState.positionEnuM,
          bundle.csmPosMciM,
          bundle.csmVelMciMps,
          ascState.missionTimeSec,
          {
            minStaySec: 20,
            targetLeadPhaseDeg: 14.5,
            j2Gravity: this.perturbations.j2Gravity,
          }
        );
        this.ascentCrew.scheduleProcedure({
          id: "ascent-prep-p12-n76",
          missionTimeSec: ascState.missionTimeSec + 1.5,
          keys: ASCENT_MILESTONE_KEYS.P12_SELECT_AND_MONITOR,
        });
        this.ascentCrew.scheduleProcedure({
          id: "ascent-pro-liftoff",
          missionTimeSec: Math.max(
            ascState.missionTimeSec + 6.0,
            this.liftoffWindowPlan.tLiftoffSec - 5.0
          ),
          keys: ASCENT_MILESTONE_KEYS.P12_PROCEED,
        });
        this.triggerAscentCallout("SURFACE_STAY", ascState.missionTimeSec, ascState.getSec);
      } else {
        this.ascentMode = "ASCENT_BURN";
        this.liftoffWindowPlan = {
          tLiftoffSec: ascState.missionTimeSec,
          waitDurationSec: 0,
          csmPhaseAtLiftoffDeg: 14.5,
          csmPosAtLiftoffMciM: bundle.csmPosMciM,
          csmVelAtLiftoffMciMps: bundle.csmVelMciMps,
          orbitPlaneNormalMci: csmH,
          orbitPlaneNormalEnuAtLiftoff: orbitNormalEnu,
        };
        this.ascentSteering = computeP12AscentSteering(
          ascState.positionEnuM,
          ascState.velocityEnuMps,
          ascState.mass.totalMassKg,
          this.ascentStep.burnElapsedSec,
          { targetOrbitNormalEnu: orbitNormalEnu }
        );
        this.ascentLastDesiredAttEnuOrMci = this.ascentSteering.commandedAttitude;
        this.ascentCrew.scheduleProcedure({
          id: "ascent-liftoff-n76",
          missionTimeSec: ascState.missionTimeSec + 1.0,
          keys: ASCENT_MILESTONE_KEYS.P12_SELECT_AND_MONITOR,
        });
        this.triggerAscentCallout("ASCENT_LIFTOFF", ascState.missionTimeSec, ascState.getSec);
      }

      const initVeh = this.buildAscentEnuVehicleState();
      const { progId } = this.descentComputer.loadCheckpoint(preset, initVeh, [0, 0, 0]);
      this.pushAscentSensorsToLgc(initVeh, [0, 0, 0]);
      this.eventRecorder.reset(ascState.positionEnuM);
      this.recordEvent(
        "PHASE",
        "info",
        `Preset Loaded: ${preset}`,
        `LGC ${this.descentComputer.rom.name} initialized in P${String(progId).padStart(2, "0")} at Tranquility Base (${Math.round(this.propTree.lmApsPropKg)} kg APS, ${Math.round(this.propTree.lmRcsPropKg)} kg RCS).`
      );
      return;
    }

    // Orbital Stage 4 jump-in presets (CSI_BURN, TPI_RENDEZVOUS, LUNAR_DOCKING)
    this.ascentOrbitLm = {
      posMci: bundle.lmPosMciM,
      velMci: bundle.lmVelMciMps,
      attMci: bundle.lmAttMci,
      omegaBody: ZERO_VEC3,
    };
    this.ascentOrbitTimeSec = bundle.missionTimeSec;
    this.ascentOrbitGetSec = bundle.getSec;
    this.ascentLastDesiredAttEnuOrMci = bundle.lmAttMci;
    this.ascentCrew.resetDynamic(bundle.missionTimeSec);

    if (preset === "CSI_BURN") {
      this.ascentMode = "CSI_BURN";
      this.beginCsiBurn();
      this.ascentCrew.scheduleProcedure({
        id: "ascent-preset-csi-p32",
        missionTimeSec: bundle.missionTimeSec + 0.5,
        keys: ASCENT_MILESTONE_KEYS.P32_CSI_SELECT,
      });
    } else if (preset === "TPI_RENDEZVOUS") {
      this.ascentMode = "COAST_TO_TPI";
      this.ascentCoastElapsedSec = 0;
      this.ascentCrew.scheduleProcedure({
        id: "ascent-preset-tpi-p34",
        missionTimeSec: bundle.missionTimeSec + 1.0,
        keys: ASCENT_MILESTONE_KEYS.P34_TPI_SELECT,
      });
    } else {
      this.ascentMode = "LUNAR_DOCKING";
      this.ascentCrew.scheduleProcedure({
        id: "ascent-preset-dock-p35",
        missionTimeSec: bundle.missionTimeSec + 0.5,
        keys: ASCENT_MILESTONE_KEYS.P35_TPF_SELECT,
      });
      this.triggerAscentCallout("DOCKING_APPROACH", bundle.missionTimeSec, bundle.getSec);
    }

    this.ascentCachedArcMci = predictAscentOrbitalArcMci(
      bundle.lmPosMciM,
      bundle.lmVelMciMps,
      2_400,
      this.perturbations.j2Gravity
    );

    const initOrbVeh = this.buildAscentOrbitVehicleState();
    const { progId } = this.descentComputer.loadCheckpoint(preset, initOrbVeh, [0, 0, 0]);
    this.pushAscentSensorsToLgc(initOrbVeh, [0, 0, 0]);
    this.eventRecorder.reset(bundle.lmPosMciM);
    this.recordEvent(
      "PHASE",
      "info",
      `Preset Loaded: ${preset}`,
      `LGC ${this.descentComputer.rom.name} initialized in P${String(progId).padStart(2, "0")} in lunar orbit (${Math.round(this.propTree.lmRcsPropKg)} kg LM RCS remaining).`
    );
  }

  /**
   * Seamless zero-reset `DESCENT -> ASCENT` continuation directly from Tranquility Base `P68_LANDED`:
   * preserves exact landed ENU position, attitude, `GET`, carried `lmApsPropKg` (2,319 kg),
   * actual remaining `lmRcsPropKg`, and the exact live orbiting `CSM-107 Columbia`!
   * Zero writes to LGC erasable RAM — `AutomatedCrew` keys `V37E 12E`, `V16 N76 E`, and `PRO`.
   */
  private transitionDescentToAscent(): void {
    const landed = this.lmVehicle;
    const tCur = landed.missionTimeSec;
    const getCur = landed.getSec;

    this.resetAscentStateFields();
    this.ascentPhysics.resetFromExactLandedState({
      landedState: landed,
      lmApsPropKg: this.propTree.lmApsPropKg,
      lmRcsPropKg: this.propTree.lmRcsPropKg,
      missionTimeSec: tCur,
      getSec: getCur,
    });
    this.ascentStep = this.ascentPhysics.step(0);
    this.propTree.lmStaged = false;
    this.ascentLastDesiredAttEnuOrMci = this.ascentStep.state.attitude;

    // Carry the exact live orbiting CSM-107 Columbia from Leg 2/3 into Stage 4 MCI!
    if (this.hasLiveCsmCompanion && this.csmOrbital) {
      const moonNow = getMoonStateEci(tCur);
      const csmPosMci = vecSub(this.csmOrbital.posEci, moonNow.positionEciM);
      const csmVelMci = vecSub(this.csmOrbital.velEci, moonNow.velocityEciMps);
      this.ascentOrbitCsm = {
        posMci: csmPosMci,
        velMci: csmVelMci,
        attMci: this.csmOrbital.attitude,
        omegaBody: ZERO_VEC3,
      };
    } else {
      // A descent checkpoint has no Columbia of its own; use the planned mission's.
      const csm = columbiaAt(tCur);
      this.ascentOrbitCsm = {
        posMci: csm.posMciM,
        velMci: csm.velMciMps,
        attMci: buildCislunarAttitude(csm.velMciMps, LUNAR_EQUATOR_FRAME.basisZ),
        omegaBody: ZERO_VEC3,
      };
    }

    // Solve optimal liftoff window against actual live orbiting CSM-107 Columbia
    this.liftoffWindowPlan = computeLunarLiftoffWindowSec(
      landed.positionEnuM,
      this.ascentOrbitCsm.posMci,
      this.ascentOrbitCsm.velMci,
      tCur,
      {
        minStaySec: Math.max(60, FLIGHT_PLAN.lunarLiftoffSec - LIFTOFF_WINDOW_LEAD_SEC - tCur),
        targetLeadPhaseDeg: 14.5,
        maxSearchSec: 14_400,
        j2Gravity: this.perturbations.j2Gravity,
      }
    );

    this.activeLeg = "ASCENT";
    this.ascentMode = "SURFACE_STAY";
    this.surfaceStayElapsedSec = 0;
    this.timeScale = clamp(this.timeScale, 0.1, this.stage.maxTimeScale);
    this.descentComputer.switches = {
      ...this.descentComputer.switches,
      controlMode: LUNAR_ASCENT_RENDEZVOUS_STAGE.defaultControlMode[this.operationMode],
    };

    // Schedule real DSKY keystrokes on existing booted LGC (zero erasable RAM writes!)
    this.ascentCrew.resetDynamic(tCur);
    this.ascentCrew.scheduleProcedure({
      id: "cont-ascent-p12-n76",
      missionTimeSec: tCur + 1.5,
      keys: ASCENT_MILESTONE_KEYS.P12_SELECT_AND_MONITOR,
    });
    this.ascentCrew.scheduleProcedure({
      id: "cont-ascent-pro",
      missionTimeSec: Math.max(tCur + 8.0, this.liftoffWindowPlan.tLiftoffSec - 5.0),
      keys: ASCENT_MILESTONE_KEYS.P12_PROCEED,
    });

    this.triggerAscentCallout("SURFACE_STAY", tCur, getCur);
    this.recordEvent(
      "STAGE",
      "success",
      "STAGE 4 — TRANQUILITY BASE SURFACE STAY & ASCENT PREP",
      `Seamless zero-reset continuation from P68_LANDED (${Math.round(this.propTree.lmApsPropKg)} kg APS, ${Math.round(this.propTree.lmRcsPropKg)} kg RCS). Liftoff window solved in ${Math.round(this.liftoffWindowPlan.waitDurationSec)} s for CSM-107 Columbia overflight.`
    );
  }

  private computeAscentHighWarpCoastBudget(remaining: number): {
    readonly budgetSec: number;
    readonly maxSubstepSec: number;
  } | null {
    if (this.timeScale <= 16 || this.ascentRcsBurn !== null) return null;

    if (this.ascentMode === "SURFACE_STAY" && this.liftoffWindowPlan) {
      if (this.surfaceStayElapsedSec < 8) return null;
      const dist =
        this.liftoffWindowPlan.tLiftoffSec -
        ASCENT_STAY_EXIT_BEFORE_LIFTOFF_SEC -
        this.ascentStep.state.missionTimeSec;
      if (dist > 1e-6) {
        return {
          budgetSec: Math.min(remaining, dist),
          maxSubstepSec: HIGH_WARP_ORBIT_SUBSTEP_SEC,
        };
      }
      return null;
    }

    if (
      this.ascentMode === "COAST_TO_CSI" ||
      this.ascentMode === "COAST_TO_CDH" ||
      this.ascentMode === "COAST_TO_TPI" ||
      this.ascentMode === "COAST_TO_TPF"
    ) {
      if (this.ascentCoastElapsedSec < 8) return null;
      const eta = this.estimateAscentNextEventEtaSec();
      if (eta !== null && eta > ASCENT_COAST_EXIT_LEAD_SEC + 1e-6) {
        return {
          budgetSec: Math.min(remaining, eta - ASCENT_COAST_EXIT_LEAD_SEC),
          maxSubstepSec: HIGH_WARP_ORBIT_SUBSTEP_SEC,
        };
      }
    }

    return null;
  }

  private stepAscentHighWarpSubstep(hSec: number): number {
    const csm = this.ascentOrbitCsm!;
    let mctsAdvanced = 0;

    if (this.ascentMode === "SURFACE_STAY") {
      this.surfaceStayElapsedSec += hSec;
      this.ascentStep = this.ascentPhysics.step(hSec);
      const nextCsm = stepMciOrbitalBody(
        csm.posMci,
        csm.velMci,
        hSec,
        this.perturbations.j2Gravity,
        ZERO_VEC3,
        2.0
      );
      csm.posMci = nextCsm.posMciM;
      csm.velMci = nextCsm.velMciMps;
      csm.attMci = buildCislunarAttitude(csm.velMci, LUNAR_EQUATOR_FRAME.basisZ);

      this.ascentCoastAgcAccumSec += hSec;
      if (this.ascentCoastAgcAccumSec >= 30.0 - 1e-9) {
        this.ascentCoastAgcAccumSec = 0;
        const veh = this.buildAscentEnuVehicleState();
        this.pushAscentSensorsToLgc(veh, [0, 0, 0]);
        mctsAdvanced = this.descentComputer.advanceMcts(COAST_AGC_MONITOR_MCTS).mctsAdvanced;
        this.descentComputer.recordTelemetry(mctsAdvanced);
      }
      return mctsAdvanced;
    }

    // Orbital MCI high-warp coast substep (COAST_TO_CSI / COAST_TO_CDH / COAST_TO_TPI / COAST_TO_TPF)
    const lm = this.ascentOrbitLm!;
    const nextLm = stepMciOrbitalBody(
      lm.posMci,
      lm.velMci,
      hSec,
      this.perturbations.j2Gravity,
      ZERO_VEC3,
      2.0
    );
    const nextCsm = stepMciOrbitalBody(
      csm.posMci,
      csm.velMci,
      hSec,
      this.perturbations.j2Gravity,
      ZERO_VEC3,
      2.0
    );
    lm.posMci = nextLm.posMciM;
    lm.velMci = nextLm.velMciMps;
    lm.attMci = buildCislunarAttitude(lm.velMci, LUNAR_EQUATOR_FRAME.basisZ);
    csm.posMci = nextCsm.posMciM;
    csm.velMci = nextCsm.velMciMps;
    csm.attMci = buildCislunarAttitude(csm.velMci, LUNAR_EQUATOR_FRAME.basisZ);

    this.ascentOrbitTimeSec += hSec;
    this.ascentOrbitGetSec += hSec;
    this.ascentCoastElapsedSec += hSec;
    this.ascentRcsThrustN = 0;
    this.ascentRcsDirMci = ZERO_VEC3;
    this.ascentLastDesiredAttEnuOrMci = lm.attMci;

    this.evaluateAscentOrbitCoastTransitions();

    this.ascentPredictAccumSec += hSec;
    if (this.ascentPredictAccumSec >= 60.0) {
      this.ascentPredictAccumSec = 0;
      this.ascentCachedArcMci = predictAscentOrbitalArcMci(
        lm.posMci,
        lm.velMci,
        2_400,
        this.perturbations.j2Gravity
      );
    }

    this.ascentCoastAgcAccumSec += hSec;
    if (this.ascentCoastAgcAccumSec >= 30.0 - 1e-9) {
      this.ascentCoastAgcAccumSec = 0;
      const veh = this.buildAscentOrbitVehicleState();
      this.pushAscentSensorsToLgc(veh, [0, 0, 0]);
      mctsAdvanced = this.descentComputer.advanceMcts(COAST_AGC_MONITOR_MCTS).mctsAdvanced;
      this.descentComputer.recordTelemetry(mctsAdvanced);
    }

    this.eventRecorder.recordPosition(lm.posMci);
    return mctsAdvanced;
  }

  private stepAscentTick(dtSec: number): number {
    const tNow = this.isAscentInMciOrbit()
      ? this.ascentOrbitTimeSec
      : this.ascentStep.state.missionTimeSec;

    // 1. Scripted Apollo 11 crew operates LGC DSKY via real CH15/CH32 keys in AUTO
    if (this.operationMode === "AUTO") {
      const seen = {
        missionTimeSec: tNow,
        progLampLit: this.descentComputer.isProgLampLit(),
      };
      for (const action of this.ascentCrew.step(seen)) {
        this.executeCommand(action, "CREW");
      }
    }

    // 2. Dispatch active Stage 4 sub-mode
    if (this.ascentMode === "SURFACE_STAY") {
      return this.stepAscentSurfaceStayTick(dtSec);
    }
    if (this.ascentMode === "ASCENT_BURN") {
      return this.stepAscentPoweredTick(dtSec);
    }
    if (
      this.ascentMode === "CSI_BURN" ||
      this.ascentMode === "CDH_BURN" ||
      this.ascentMode === "TPI_BURN" ||
      this.ascentRcsBurn !== null
    ) {
      return this.stepAscentRcsBurnTick(dtSec);
    }
    if (this.ascentMode === "TPF_BRAKING" || this.ascentMode === "LUNAR_DOCKING") {
      return this.stepAscentTpfDockingTick(dtSec);
    }
    if (this.ascentMode === "DOCKED_LUNAR_ORBIT") {
      return this.stepAscentDockedTick(dtSec);
    }
    return this.stepAscentOrbitCoastTick(dtSec);
  }

  private stepAscentSurfaceStayTick(dtSec: number): number {
    const csm = this.ascentOrbitCsm!;
    this.surfaceStayElapsedSec += dtSec;
    this.ascentStep = this.ascentPhysics.step(dtSec);

    const nextCsm = stepMciOrbitalBody(
      csm.posMci,
      csm.velMci,
      dtSec,
      this.perturbations.j2Gravity,
      ZERO_VEC3,
      0.1
    );
    csm.posMci = nextCsm.posMciM;
    csm.velMci = nextCsm.velMciMps;
    csm.attMci = buildCislunarAttitude(csm.velMci, LUNAR_EQUATOR_FRAME.basisZ);

    const veh = this.buildAscentEnuVehicleState();
    this.pushAscentSensorsToLgc(veh, this.ascentStep.pipaDeltaPulses);
    const mctsAdvanced = this.advanceFixedAgcTick(dtSec);
    this.descentComputer.syncDisplayAlarms();
    this.descentComputer.recordTelemetry(mctsAdvanced);

    const engineStop = this.descentComputer.switches.input.engineStop;
    const manualIgnite =
      this.operationMode === "MANUAL" &&
      !engineStop &&
      (this.descentComputer.switches.input.throttleOverride ?? 0) > 0.5;
    const autoWindowReached =
      this.operationMode === "AUTO" &&
      !engineStop &&
      this.liftoffWindowPlan !== null &&
      this.ascentStep.state.missionTimeSec >= this.liftoffWindowPlan.tLiftoffSec - 1e-6;

    if (autoWindowReached || manualIgnite) {
      this.ascentMode = "ASCENT_BURN";
      this.ascentPitchoverLogged = false;
      this.ascentEngineStopLogged = false;
      this.propTree.lmStaged = true;
      this.triggerAscentCallout(
        "PYRO_STAGING",
        this.ascentStep.state.missionTimeSec,
        this.ascentStep.state.getSec
      );
      this.triggerAscentCallout(
        "ASCENT_LIFTOFF",
        this.ascentStep.state.missionTimeSec,
        this.ascentStep.state.getSec
      );
      this.recordEvent(
        "STAGE",
        "success",
        "PYROTECHNIC STAGING & RS-18 APS IGNITION",
        `LM-5 Eagle Ascent Stage separated from Descent Stage at Tranquility Base; 15.57 kN RS-18 APS ignited for P12 Powered Ascent. ${FLOWN_BY_SIMULATOR}`
      );
    }

    return mctsAdvanced;
  }

  private stepAscentPoweredTick(dtSec: number): number {
    const csm = this.ascentOrbitCsm!;
    const curState = this.ascentStep.state;
    const targetNormalEnu = this.liftoffWindowPlan?.orbitPlaneNormalEnuAtLiftoff ?? [0, -1, 0];

    const steer = computeP12AscentSteering(
      curState.positionEnuM,
      curState.velocityEnuMps,
      curState.mass.totalMassKg,
      this.ascentStep.burnElapsedSec,
      { targetOrbitNormalEnu: targetNormalEnu }
    );
    this.ascentSteering = steer;
    this.ascentLastDesiredAttEnuOrMci = steer.commandedAttitude;

    const { input } = this.descentComputer.switches;
    const engineStop = input.engineStop;

    if (engineStop && !this.ascentEngineStopLogged) {
      this.ascentEngineStopLogged = true;
      this.recordEvent(
        "PROP",
        "warn",
        "APS ENGINE STOP — MANUAL SHUTDOWN",
        "Crew ENGINE_STOP discrete cut off fixed RS-18 Ascent Propulsion System."
      );
    }

    let cmd: LmAscentActuatorCommand;
    if (engineStop) {
      cmd = {
        fireStagingBolts: true,
        apsArmed: false,
        apsIgnited: false,
        rcsChannel5: 0,
        rcsChannel6: 0,
      };
    } else if (this.operationMode === "MANUAL") {
      const pitchSign: -1 | 0 | 1 =
        input.pitchRateCmd > 0.15 ? 1 : input.pitchRateCmd < -0.15 ? -1 : 0;
      const rollSign: -1 | 0 | 1 =
        input.rollRateCmd > 0.15 ? 1 : input.rollRateCmd < -0.15 ? -1 : 0;
      const yawSign: -1 | 0 | 1 = input.yawRateCmd > 0.15 ? 1 : input.yawRateCmd < -0.15 ? -1 : 0;
      const { ch5, ch6 } = composeRcsChannelWords(pitchSign, rollSign, yawSign, false);
      const apsOn = input.throttleOverride !== null ? input.throttleOverride > 0.1 : true;
      cmd = {
        fireStagingBolts: true,
        apsArmed: true,
        apsIgnited: apsOn,
        rcsChannel5: ch5,
        rcsChannel6: ch6,
      };
    } else {
      const rcs = computeAscentRcsChannelWords(
        curState.attitude,
        curState.angularVelocityBodyRadPerSec,
        steer.commandedAttitude
      );
      cmd = {
        fireStagingBolts: true,
        apsArmed: true,
        apsIgnited: !steer.cutoff,
        rcsChannel5: rcs.rcsChannel5,
        rcsChannel6: rcs.rcsChannel6,
      };
    }

    const res = this.ascentPhysics.step(dtSec, cmd);
    this.ascentStep = res;
    this.propTree.lmApsPropKg = res.apsPropellantKg;
    this.propTree.lmRcsPropKg = res.rcsPropellantKg;
    this.propTree.lmStaged = res.staged;

    const nextCsm = stepMciOrbitalBody(
      csm.posMci,
      csm.velMci,
      dtSec,
      this.perturbations.j2Gravity,
      ZERO_VEC3,
      0.1
    );
    csm.posMci = nextCsm.posMciM;
    csm.velMci = nextCsm.velMciMps;
    csm.attMci = buildCislunarAttitude(csm.velMci, LUNAR_EQUATOR_FRAME.basisZ);

    if (!this.ascentPitchoverLogged && res.burnElapsedSec >= 10.0) {
      this.ascentPitchoverLogged = true;
      this.triggerAscentCallout("ASCENT_PITCHOVER", res.state.missionTimeSec, res.state.getSec);
      this.recordEvent(
        "PHASE",
        "info",
        "P12 PITCHOVER — EXPLICIT PEG GUIDANCE",
        `Vertical rise cleared at T+${res.burnElapsedSec.toFixed(1)} s; pitching West into Columbia's orbital plane.`
      );
    }

    const veh = this.buildAscentEnuVehicleState();
    this.pushAscentSensorsToLgc(veh, res.pipaDeltaPulses);
    const mctsAdvanced = this.advanceFixedAgcTick(dtSec);
    this.descentComputer.syncDisplayAlarms();
    this.descentComputer.recordTelemetry(mctsAdvanced);
    this.eventRecorder.recordPosition(res.state.positionEnuM);

    // Check P12 insertion cutoff or APS dry-out -> zero-reset Handoff 3 (MOON_TRANQUILITY_ENU -> MOON_INERTIAL)
    if (steer.cutoff && this.operationMode === "AUTO" && !engineStop) {
      this.performHandoff3AscentToLunarOrbit();
    } else if (res.apsPropellantKg <= 1e-4 && !steer.cutoff) {
      if (!this.ascentApsDepletedLogged) {
        this.ascentApsDepletedLogged = true;
        this.recordEvent(
          "PROP",
          "warn",
          "APS PROPELLANT DEPLETED",
          `RS-18 APS propellant exhausted at alt ${(res.state.altitudeM / 1000).toFixed(2)} km; terminating powered ascent.`
        );
      }
      if (res.state.altitudeM > 1_000) {
        this.performHandoff3AscentToLunarOrbit();
      }
    }

    return mctsAdvanced;
  }

  private performHandoff3AscentToLunarOrbit(): void {
    const ascState = this.ascentStep.state;
    const handed = convertAscentStateToLunarOrbitMci(ascState, this.propTree);

    this.ascentOrbitLm = {
      posMci: handed.positionMciM,
      velMci: handed.velocityMciMps,
      attMci: handed.attitudeMci,
      omegaBody: handed.angularVelocityBodyRadPerSec,
    };
    this.ascentOrbitTimeSec = handed.missionTimeSec;
    this.ascentOrbitGetSec = handed.getSec;
    this.ascentLastDesiredAttEnuOrMci = handed.attitudeMci;
    this.ascentCoastElapsedSec = 0;
    this.ascentRcsThrustN = 0;
    this.ascentRcsDirMci = ZERO_VEC3;
    this.ascentRcsBurn = null;

    const orbit = computeLunarOrbitalElementsMci(handed.positionMciM, handed.velocityMciMps);
    this.ascentCoastPrevVr = orbit.radialSpeedMps;

    this.handoffCount += 1;
    this.ascentMode = "COAST_TO_CSI";
    this.ascentCachedArcMci = predictAscentOrbitalArcMci(
      handed.positionMciM,
      handed.velocityMciMps,
      3_600,
      this.perturbations.j2Gravity
    );
    this.eventRecorder.resetHistoryOnly(handed.positionMciM);

    // Schedule real DSKY keystrokes V37E 32E + V16 N81 E for P32 CSI Rendezvous monitoring
    this.ascentCrew.scheduleProcedure({
      id: "ascent-handoff3-p32-n81",
      missionTimeSec: handed.missionTimeSec + 1.0,
      keys: ASCENT_MILESTONE_KEYS.P32_CSI_SELECT,
    });
    this.triggerAscentCallout("ASCENT_INSERTION", handed.missionTimeSec, handed.getSec);
    this.recordEvent(
      "STAGE",
      "success",
      "HANDOFF 3 — LUNAR ORBIT INSERTION (MCI)",
      `Zero-reset Tranquility ENU -> MCI handoff complete! Insertion orbit ${(orbit.periluneAltM / 1000).toFixed(1)} x ${(orbit.apoluneAltM / 1000).toFixed(1)} km (${Math.round(this.propTree.lmApsPropKg)} kg APS reserve, ${Math.round(this.propTree.lmRcsPropKg)} kg RCS).`
    );
  }

  private integrateManualOrbitalAttitude(lm: AscentOrbitBodyMci, dtSec: number): void {
    const { input } = this.descentComputer.switches;
    const maxRateRadPerSec = 10 * DEG_TO_RAD;
    const omegaBody: Vec3 = [
      clamp(input.rollRateCmd, -1, 1) * maxRateRadPerSec,
      clamp(input.pitchRateCmd, -1, 1) * maxRateRadPerSec,
      clamp(input.yawRateCmd, -1, 1) * maxRateRadPerSec,
    ];
    lm.omegaBody = omegaBody;
    const qDot = quatDerivative(lm.attMci, omegaBody);
    lm.attMci = quatNormalize([
      lm.attMci[0] + qDot[0] * dtSec,
      lm.attMci[1] + qDot[1] * dtSec,
      lm.attMci[2] + qDot[2] * dtSec,
      lm.attMci[3] + qDot[3] * dtSec,
    ]);
  }

  private stepAscentOrbitCoastTick(dtSec: number): number {
    const lm = this.ascentOrbitLm!;
    const csm = this.ascentOrbitCsm!;

    const nextLm = stepMciOrbitalBody(
      lm.posMci,
      lm.velMci,
      dtSec,
      this.perturbations.j2Gravity,
      ZERO_VEC3,
      0.1
    );
    const nextCsm = stepMciOrbitalBody(
      csm.posMci,
      csm.velMci,
      dtSec,
      this.perturbations.j2Gravity,
      ZERO_VEC3,
      0.1
    );
    lm.posMci = nextLm.posMciM;
    lm.velMci = nextLm.velMciMps;
    if (this.operationMode === "MANUAL") {
      this.integrateManualOrbitalAttitude(lm, dtSec);
    } else {
      lm.omegaBody = ZERO_VEC3;
      lm.attMci = buildCislunarAttitude(lm.velMci, LUNAR_EQUATOR_FRAME.basisZ);
    }
    csm.posMci = nextCsm.posMciM;
    csm.velMci = nextCsm.velMciMps;
    csm.attMci = buildCislunarAttitude(csm.velMci, LUNAR_EQUATOR_FRAME.basisZ);

    this.ascentOrbitTimeSec += dtSec;
    this.ascentOrbitGetSec += dtSec;
    this.ascentCoastElapsedSec += dtSec;
    this.ascentRcsThrustN = 0;
    this.ascentRcsDirMci = ZERO_VEC3;
    this.ascentLastDesiredAttEnuOrMci = lm.attMci;

    this.evaluateAscentOrbitCoastTransitions();

    const veh = this.buildAscentOrbitVehicleState();
    this.pushAscentSensorsToLgc(veh, [0, 0, 0]);
    const mctsAdvanced = this.advanceFixedAgcTick(dtSec);
    this.descentComputer.syncDisplayAlarms();
    this.descentComputer.recordTelemetry(mctsAdvanced);
    this.eventRecorder.recordPosition(lm.posMci);
    return mctsAdvanced;
  }

  private evaluateAscentOrbitCoastTransitions(): void {
    const lm = this.ascentOrbitLm!;
    const csm = this.ascentOrbitCsm!;
    const autoReady =
      this.operationMode === "AUTO" && !this.descentComputer.switches.input.engineStop;

    if (this.ascentMode === "COAST_TO_CSI") {
      const elems = computeLunarOrbitalElementsMci(lm.posMci, lm.velMci);
      const curVr = elems.radialSpeedMps;
      const reachedApolune =
        this.ascentCoastElapsedSec >= 300 &&
        ((this.ascentCoastPrevVr > 0 && curVr <= 0) || this.ascentCoastElapsedSec >= 4_200);
      this.ascentCoastPrevVr = curVr;
      if (reachedApolune && autoReady) {
        this.ascentMode = "CSI_BURN";
        this.beginCsiBurn();
      }
      return;
    }

    if (this.ascentMode === "COAST_TO_CDH") {
      const elems = computeLunarOrbitalElementsMci(lm.posMci, lm.velMci);
      const curVr = elems.radialSpeedMps;
      const minCoast = 0.7 * (this.ascentCsiPlan?.coastToCdhSec ?? 3_400);
      const reachedCdh =
        this.ascentCoastElapsedSec >= minCoast &&
        ((this.ascentCoastPrevVr < 0 && curVr >= 0) ||
          (this.ascentCdhTargetTimeSec !== null &&
            this.ascentOrbitTimeSec >= this.ascentCdhTargetTimeSec));
      this.ascentCoastPrevVr = curVr;
      if (reachedCdh && autoReady) {
        this.ascentMode = "CDH_BURN";
        this.beginCdhBurn();
      }
      return;
    }

    if (this.ascentMode === "COAST_TO_TPI") {
      const geom = computeRendezvousGeometryMci(lm.posMci, lm.velMci, csm.posMci, csm.velMci);
      const tpiWindow =
        geom.csmPhaseAngleDeg > 0 &&
        geom.csmPhaseAngleDeg < 10 &&
        geom.csmElevationDeg >= LM_ASCENT_SPEC.tpiElevationDeg &&
        geom.csmElevationDeg <= 45;
      if (tpiWindow && autoReady) {
        this.ascentMode = "TPI_BURN";
        this.beginTpiBurn(geom.csmElevationDeg);
      }
      return;
    }

    if (this.ascentMode === "COAST_TO_TPF" && this.ascentTpiInterceptTimeSec !== null) {
      const tRem = this.ascentTpiInterceptTimeSec - this.ascentOrbitTimeSec;
      const rangeM = vecDistance(lm.posMci, csm.posMci);

      if (rangeM <= 1_800 || tRem <= 45) {
        this.ascentMode = "TPF_BRAKING";
        this.ascentCrew.scheduleProcedure({
          id: "ascent-tpf-p35-n81",
          missionTimeSec: this.ascentOrbitTimeSec + 0.5,
          keys: ASCENT_MILESTONE_KEYS.P35_TPF_SELECT,
        });
        this.triggerAscentCallout("TPF_BRAKING", this.ascentOrbitTimeSec, this.ascentOrbitGetSec);
        this.recordEvent(
          "PHASE",
          "success",
          "TPF BRAKING CORRIDOR — STATIONKEEPING APPROACH",
          `Intercept arrival at range ${Math.round(rangeM)} m; initiating P35 Terminal Phase Finalization braking gates. ${FLOWN_BY_SIMULATOR}`
        );
        return;
      }

      if (!this.ascentMc1Done && tRem <= 1_200 && autoReady) {
        this.ascentMc1Done = true;
        this.beginMidcourseTrim("MC-1", tRem);
        return;
      }

      if (!this.ascentMc2Done && tRem <= 400 && autoReady) {
        this.ascentMc2Done = true;
        this.beginMidcourseTrim("MC-2", tRem);
      }
    }
  }

  private getCurrentAscentOrbitMassKg(): number {
    return LM_ASCENT_SPEC.dryMassKg + this.propTree.lmApsPropKg + this.propTree.lmRcsPropKg;
  }

  private beginCsiBurn(): void {
    const lm = this.ascentOrbitLm!;
    const csm = this.ascentOrbitCsm!;
    const plan = computeCsiBurnPlanMci(
      lm.posMci,
      lm.velMci,
      csm.posMci,
      csm.velMci,
      this.getCurrentAscentOrbitMassKg()
    );
    this.ascentCsiPlan = plan;
    this.ascentRcsBurn = {
      maneuver: "CSI",
      label: "CSI (CONCENTRIC SEQUENCE INITIATION)",
      dirMci: vecNormalize(plan.deltaVMciMps, vecNormalize(lm.velMci)),
      targetDvMps: plan.deltaVMagMps,
      dvDoneMps: 0,
      elapsedSec: 0,
    };
    this.triggerAscentCallout("CSI_BURN", this.ascentOrbitTimeSec, this.ascentOrbitGetSec);
    this.recordEvent(
      "PROP",
      "success",
      "CSI IGNITION — P32 COELLIPTIC INITIATION",
      `LM RCS 4-jet burn (${plan.deltaVMagMps.toFixed(2)} m/s) raising perilune toward ${(plan.targetCoellipticAltM / 1000).toFixed(1)} km coelliptic corridor. ${FLOWN_BY_SIMULATOR}`
    );
  }

  private beginCdhBurn(): void {
    const lm = this.ascentOrbitLm!;
    const csm = this.ascentOrbitCsm!;
    const plan = computeCdhBurnPlanMci(
      lm.posMci,
      lm.velMci,
      csm.posMci,
      csm.velMci,
      this.getCurrentAscentOrbitMassKg()
    );
    this.ascentRcsBurn = {
      maneuver: "CDH",
      label: "CDH (CONSTANT DELTA HEIGHT)",
      dirMci: vecNormalize(plan.deltaVMciMps, vecNormalize(lm.velMci)),
      targetDvMps: plan.deltaVMagMps,
      dvDoneMps: 0,
      elapsedSec: 0,
    };
    this.triggerAscentCallout("CDH_BURN", this.ascentOrbitTimeSec, this.ascentOrbitGetSec);
    this.recordEvent(
      "PROP",
      "success",
      "CDH IGNITION — P33 CONSTANT DELTA HEIGHT",
      `LM RCS 4-jet burn (${plan.deltaVMagMps.toFixed(2)} m/s, plane match ${plan.outOfPlaneDvMps.toFixed(2)} m/s) establishing Δh = ${(plan.deltaAltitudeM / 1000).toFixed(1)} km below Columbia. ${FLOWN_BY_SIMULATOR}`
    );
  }

  private beginTpiBurn(elevDeg: number): void {
    const lm = this.ascentOrbitLm!;
    const csm = this.ascentOrbitCsm!;
    const plan = computeTpiBurnPlanMci(
      lm.posMci,
      lm.velMci,
      csm.posMci,
      csm.velMci,
      APOLLO11_TPI_TRANSFER_ANGLE_RAD,
      {
        vehicleMassKg: this.getCurrentAscentOrbitMassKg(),
        j2Gravity: this.perturbations.j2Gravity,
      }
    );
    this.ascentTpiPlan = plan;
    this.ascentTpiInterceptTimeSec = this.ascentOrbitTimeSec + plan.transferDurationSec;
    this.ascentMc1Done = false;
    this.ascentMc2Done = false;
    this.ascentRcsBurn = {
      maneuver: "TPI",
      label: "TPI (TERMINAL PHASE INITIATION)",
      dirMci: vecNormalize(plan.deltaVMciMps, vecNormalize(lm.velMci)),
      targetDvMps: plan.deltaVMagMps,
      dvDoneMps: 0,
      elapsedSec: 0,
    };
    this.triggerAscentCallout("TPI_IGNITION", this.ascentOrbitTimeSec, this.ascentOrbitGetSec);
    this.recordEvent(
      "PROP",
      "success",
      "TPI IGNITION — P34 LAMBERT INTERCEPT",
      `Columbia at ${elevDeg.toFixed(1)}° elevation! LM RCS 4-jet TPI burn (${plan.deltaVMagMps.toFixed(2)} m/s, 130° transfer in ${Math.round(plan.transferDurationSec)} s, predicted miss ${plan.predictedMissDistanceM.toFixed(1)} m). ${FLOWN_BY_SIMULATOR}`
    );
  }

  private beginMidcourseTrim(tag: "MC-1" | "MC-2", tRemSec: number): void {
    const lm = this.ascentOrbitLm!;
    const csm = this.ascentOrbitCsm!;
    const trim = computeMidcourseRendezvousTrimMci(
      lm.posMci,
      lm.velMci,
      csm.posMci,
      csm.velMci,
      tRemSec,
      {
        vehicleMassKg: this.getCurrentAscentOrbitMassKg(),
        j2Gravity: this.perturbations.j2Gravity,
      }
    );
    if (trim.deltaVMagMps < 0.05) return;
    this.ascentRcsBurn = {
      maneuver: "TPI",
      label: `${tag} MIDCOURSE TRIM`,
      dirMci: vecNormalize(trim.deltaVMciMps, vecNormalize(lm.velMci)),
      targetDvMps: trim.deltaVMagMps,
      dvDoneMps: 0,
      elapsedSec: 0,
    };
    this.recordEvent(
      "PROP",
      "info",
      `${tag} MIDCOURSE RENDEZVOUS TRIM`,
      `LM RCS trim (${trim.deltaVMagMps.toFixed(2)} m/s) refining intercept at T-${Math.round(tRemSec)} s (predicted miss ${trim.predictedMissDistanceM.toFixed(1)} m). ${FLOWN_BY_SIMULATOR}`
    );
  }

  private stepAscentRcsBurnTick(dtSec: number): number {
    const lm = this.ascentOrbitLm!;
    const csm = this.ascentOrbitCsm!;
    const burn = this.ascentRcsBurn;
    if (!burn) {
      this.ascentRcsThrustN = 0;
      return this.stepAscentOrbitCoastTick(dtSec);
    }

    const { input } = this.descentComputer.switches;
    const engineStop = input.engineStop;
    const massBefore = this.getCurrentAscentOrbitMassKg();
    const veRcs = LM_ASCENT_SPEC.rcsIspVacSec * STANDARD_G0;
    const dvRem = Math.max(0, burn.targetDvMps - burn.dvDoneMps);

    let thrustN = 0;
    let burnDirMci = burn.dirMci;
    if (!engineStop && this.propTree.lmRcsPropKg > 1e-4 && dvRem > 1e-4) {
      if (this.operationMode === "MANUAL") {
        const manualFrac =
          input.throttleOverride !== null ? clamp(input.throttleOverride, 0, 1) : 0;
        thrustN = manualFrac > 0.1 ? LM_RCS_4JET_TRANSLATION_THRUST_N * manualFrac : 0;
        burnDirMci = vecNormalize(quatRotateVec(lm.attMci, [0, 0, 1]), burn.dirMci);
      } else {
        const maxAccel = LM_RCS_4JET_TRANSLATION_THRUST_N / massBefore;
        const neededAccel = dvRem / dtSec;
        const appliedAccel = Math.min(maxAccel, neededAccel);
        thrustN = appliedAccel * massBefore;
      }
    }

    const dm = thrustN > 0 ? Math.min(this.propTree.lmRcsPropKg, (thrustN / veRcs) * dtSec) : 0;
    const effThrustN = dtSec > 0 ? (dm * veRcs) / dtSec : 0;
    const massMid = massBefore - 0.5 * dm;
    const thrustAccel =
      effThrustN > 0 ? vecScale(burnDirMci, effThrustN / Math.max(massMid, 500)) : ZERO_VEC3;
    this.ascentRcsThrustN = effThrustN;
    this.ascentRcsDirMci = effThrustN > 0 ? burnDirMci : ZERO_VEC3;

    const nextLm = stepMciOrbitalBody(
      lm.posMci,
      lm.velMci,
      dtSec,
      this.perturbations.j2Gravity,
      thrustAccel,
      0.1
    );
    const nextCsm = stepMciOrbitalBody(
      csm.posMci,
      csm.velMci,
      dtSec,
      this.perturbations.j2Gravity,
      ZERO_VEC3,
      0.1
    );
    lm.posMci = nextLm.posMciM;
    lm.velMci = nextLm.velMciMps;
    if (this.operationMode === "MANUAL") {
      this.integrateManualOrbitalAttitude(lm, dtSec);
    } else {
      lm.omegaBody = ZERO_VEC3;
      lm.attMci = buildCislunarAttitude(burn.dirMci, LUNAR_EQUATOR_FRAME.basisZ);
    }
    csm.posMci = nextCsm.posMciM;
    csm.velMci = nextCsm.velMciMps;
    csm.attMci = buildCislunarAttitude(csm.velMci, LUNAR_EQUATOR_FRAME.basisZ);

    this.ascentOrbitTimeSec += dtSec;
    this.ascentOrbitGetSec += dtSec;
    burn.elapsedSec += dtSec;
    this.ascentLastDesiredAttEnuOrMci = lm.attMci;

    if (dm > 0) {
      this.propTree.lmRcsPropKg = Math.max(0, this.propTree.lmRcsPropKg - dm);
      const massAfter = this.getCurrentAscentOrbitMassKg();
      if (massAfter < massBefore) {
        burn.dvDoneMps += veRcs * Math.log(massBefore / massAfter);
      }
    }

    const done =
      engineStop || this.propTree.lmRcsPropKg <= 1e-4 || burn.dvDoneMps >= burn.targetDvMps - 0.005;

    if (done) {
      this.ascentRcsThrustN = 0;
      this.ascentRcsDirMci = ZERO_VEC3;
      this.ascentRcsBurn = null;
      this.ascentCoastElapsedSec = 0;
      const elems = computeLunarOrbitalElementsMci(lm.posMci, lm.velMci);
      this.ascentCoastPrevVr = elems.radialSpeedMps;
      this.ascentCachedArcMci = predictAscentOrbitalArcMci(
        lm.posMci,
        lm.velMci,
        2_400,
        this.perturbations.j2Gravity
      );

      this.recordEvent(
        "PROP",
        engineStop ? "warn" : "success",
        `${burn.label} ${engineStop ? "STOPPED" : "COMPLETE"}`,
        `LM RCS burned ${burn.dvDoneMps.toFixed(2)} m/s (${Math.round(this.propTree.lmRcsPropKg)} kg LM RCS remaining).`
      );

      if (this.ascentMode === "CSI_BURN") {
        this.ascentMode = "COAST_TO_CDH";
        this.ascentCdhTargetTimeSec =
          this.ascentOrbitTimeSec + (this.ascentCsiPlan?.coastToCdhSec ?? 3_500);
        this.ascentCrew.scheduleProcedure({
          id: "ascent-post-csi-p33-n81",
          missionTimeSec: this.ascentOrbitTimeSec + 1.0,
          keys: ASCENT_MILESTONE_KEYS.P33_CDH_SELECT,
        });
      } else if (this.ascentMode === "CDH_BURN") {
        this.ascentMode = "COAST_TO_TPI";
        this.ascentCrew.scheduleProcedure({
          id: "ascent-post-cdh-p34-n81",
          missionTimeSec: this.ascentOrbitTimeSec + 1.0,
          keys: ASCENT_MILESTONE_KEYS.P34_TPI_SELECT,
        });
      } else if (this.ascentMode === "TPI_BURN") {
        this.ascentMode = "COAST_TO_TPF";
      }
    }

    const veh = this.buildAscentOrbitVehicleState();
    this.pushAscentSensorsToLgc(veh, [0, 0, 0]);
    const mctsAdvanced = this.advanceFixedAgcTick(dtSec);
    this.descentComputer.syncDisplayAlarms();
    this.descentComputer.recordTelemetry(mctsAdvanced);
    this.eventRecorder.recordPosition(lm.posMci);
    return mctsAdvanced;
  }

  private stepAscentTpfDockingTick(dtSec: number): number {
    const lm = this.ascentOrbitLm!;
    const csm = this.ascentOrbitCsm!;
    const tpf = computeTpfBrakingDeltaVMci(lm.posMci, lm.velMci, csm.posMci, csm.velMci);

    if (this.ascentMode === "TPF_BRAKING" && tpf.rangeM <= 150) {
      this.ascentMode = "LUNAR_DOCKING";
      this.triggerAscentCallout(
        "DOCKING_APPROACH",
        this.ascentOrbitTimeSec,
        this.ascentOrbitGetSec
      );
      this.recordEvent(
        "PHASE",
        "success",
        "FINAL LUNAR DOCKING APPROACH",
        `Range ${Math.round(tpf.rangeM)} m — aligning Eagle overhead drogue (+Z) to Columbia nose probe (+Z). ${FLOWN_BY_SIMULATOR}`
      );
    }

    const { input } = this.descentComputer.switches;
    const engineStop = input.engineStop;
    const massBefore = this.getCurrentAscentOrbitMassKg();
    const veRcs = LM_ASCENT_SPEC.rcsIspVacSec * STANDARD_G0;

    let thrustN = 0;
    const uLos = vecNormalize(vecSub(csm.posMci, lm.posMci), vecNormalize(csm.velMci));
    let thrustDirMci: Vec3 = uLos;

    if (!engineStop && this.propTree.lmRcsPropKg > 1e-4) {
      if (this.operationMode === "MANUAL") {
        const manualFrac =
          input.throttleOverride !== null ? clamp(input.throttleOverride, 0, 1) : 0;
        if (manualFrac > 0.1) {
          thrustN = LM_RCS_4JET_TRANSLATION_THRUST_N * manualFrac;
          thrustDirMci = vecNormalize(quatRotateVec(lm.attMci, [0, 0, 1]), uLos);
        }
      } else if (tpf.deltaVMagMps > 0.008) {
        const maxAccel = LM_RCS_4JET_TRANSLATION_THRUST_N / massBefore;
        const desiredAccel = tpf.deltaVMagMps / dtSec;
        const appliedAccel = Math.min(maxAccel, desiredAccel);
        thrustN = appliedAccel * massBefore;
        thrustDirMci = vecNormalize(tpf.deltaVMciMps, uLos);
      }
    }

    const dm = thrustN > 0 ? Math.min(this.propTree.lmRcsPropKg, (thrustN / veRcs) * dtSec) : 0;
    const effThrustN = dtSec > 0 ? (dm * veRcs) / dtSec : 0;
    const massMid = massBefore - 0.5 * dm;
    const thrustAccel =
      effThrustN > 0 ? vecScale(thrustDirMci, effThrustN / Math.max(massMid, 500)) : ZERO_VEC3;
    this.ascentRcsThrustN = effThrustN;
    this.ascentRcsDirMci = effThrustN > 0 ? thrustDirMci : ZERO_VEC3;
    if (dm > 0) {
      this.propTree.lmRcsPropKg = Math.max(0, this.propTree.lmRcsPropKg - dm);
    }

    const nextLm = stepMciOrbitalBody(
      lm.posMci,
      lm.velMci,
      dtSec,
      this.perturbations.j2Gravity,
      thrustAccel,
      0.1
    );
    const nextCsm = stepMciOrbitalBody(
      csm.posMci,
      csm.velMci,
      dtSec,
      this.perturbations.j2Gravity,
      ZERO_VEC3,
      0.1
    );
    lm.posMci = nextLm.posMciM;
    lm.velMci = nextLm.velMciMps;
    csm.posMci = nextCsm.posMciM;
    csm.velMci = nextCsm.velMciMps;

    const uLosAfter = vecNormalize(vecSub(csm.posMci, lm.posMci), uLos);
    // Nose-to-drogue alignment in AUTO; ACA manual stick rate integration in MANUAL
    if (this.operationMode === "MANUAL") {
      this.integrateManualOrbitalAttitude(lm, dtSec);
    } else {
      lm.omegaBody = ZERO_VEC3;
      lm.attMci = buildCislunarAttitude(uLosAfter, LUNAR_EQUATOR_FRAME.basisZ);
    }
    csm.attMci =
      this.ascentMode === "LUNAR_DOCKING"
        ? buildCislunarAttitude(vecScale(uLosAfter, -1), LUNAR_EQUATOR_FRAME.basisZ)
        : buildCislunarAttitude(csm.velMci, LUNAR_EQUATOR_FRAME.basisZ);

    this.ascentOrbitTimeSec += dtSec;
    this.ascentOrbitGetSec += dtSec;
    this.ascentLastDesiredAttEnuOrMci = lm.attMci;

    // Check hard-dock capture latch envelope (range <= 1.0 m && relSpeed <= 0.25 m/s)
    const rangeAfter = vecDistance(lm.posMci, csm.posMci);
    const relSpeedAfter = vecNorm(vecSub(lm.velMci, csm.velMci));
    if (
      tpf.phaseRecommendation === "DOCKED" ||
      (rangeAfter <= LUNAR_DOCKING_MAX_RANGE_M && relSpeedAfter <= LUNAR_DOCKING_MAX_SPEED_MPS)
    ) {
      this.ascentDocked = true;
      this.ascentMode = "DOCKED_LUNAR_ORBIT";
      this.ascentRcsThrustN = 0;
      this.ascentRcsDirMci = ZERO_VEC3;
      const offsetVec = vecSub(csm.posMci, lm.posMci);
      this.ascentDockedOffsetMci =
        vecNorm(offsetVec) >= 0.05 ? offsetVec : vecScale(uLosAfter, 0.5);
      // Mechanical capture latch equalizes orbital velocity of the mated stack
      lm.velMci = [...csm.velMci] as Vec3;
      const dockDir = vecNormalize(this.ascentDockedOffsetMci, uLosAfter);
      lm.attMci = buildCislunarAttitude(dockDir, LUNAR_EQUATOR_FRAME.basisZ);
      csm.attMci = buildCislunarAttitude(vecScale(dockDir, -1), LUNAR_EQUATOR_FRAME.basisZ);
      this.triggerAscentCallout("HARD_DOCK", this.ascentOrbitTimeSec, this.ascentOrbitGetSec);
      this.recordEvent(
        "STAGE",
        "success",
        "HARD DOCK — EAGLE & COLUMBIA MATED IN LUNAR ORBIT",
        `Capture latch confirmed at range ${rangeAfter.toFixed(2)} m, rel speed ${relSpeedAfter.toFixed(3)} m/s (${Math.round(this.propTree.lmRcsPropKg)} kg LM RCS remaining).`
      );
    }

    const veh = this.buildAscentOrbitVehicleState();
    this.pushAscentSensorsToLgc(veh, [0, 0, 0]);
    const mctsAdvanced = this.advanceFixedAgcTick(dtSec);
    this.descentComputer.syncDisplayAlarms();
    this.descentComputer.recordTelemetry(mctsAdvanced);
    this.eventRecorder.recordPosition(lm.posMci);
    return mctsAdvanced;
  }

  private stepAscentDockedTick(dtSec: number): number {
    const lm = this.ascentOrbitLm!;
    const csm = this.ascentOrbitCsm!;

    const nextCsm = stepMciOrbitalBody(
      csm.posMci,
      csm.velMci,
      dtSec,
      this.perturbations.j2Gravity,
      ZERO_VEC3,
      0.1
    );
    csm.posMci = nextCsm.posMciM;
    csm.velMci = nextCsm.velMciMps;
    lm.posMci = vecSub(csm.posMci, this.ascentDockedOffsetMci);
    lm.velMci = [...csm.velMci] as Vec3;

    const dockDir = vecNormalize(this.ascentDockedOffsetMci, vecNormalize(csm.velMci));
    lm.attMci = buildCislunarAttitude(dockDir, LUNAR_EQUATOR_FRAME.basisZ);
    csm.attMci = buildCislunarAttitude(vecScale(dockDir, -1), LUNAR_EQUATOR_FRAME.basisZ);

    this.ascentOrbitTimeSec += dtSec;
    this.ascentOrbitGetSec += dtSec;
    this.ascentRcsThrustN = 0;
    this.ascentRcsDirMci = ZERO_VEC3;
    this.ascentLastDesiredAttEnuOrMci = lm.attMci;

    const veh = this.buildAscentOrbitVehicleState();
    this.pushAscentSensorsToLgc(veh, [0, 0, 0]);
    const mctsAdvanced = this.advanceFixedAgcTick(dtSec);
    this.descentComputer.syncDisplayAlarms();
    this.descentComputer.recordTelemetry(mctsAdvanced);
    this.eventRecorder.recordPosition(lm.posMci);

    if (!this.descentComputer.switches.input.engineStop) {
      this.dockedHoldElapsedSec += dtSec;
      const moon = getMoonStateEci(this.ascentOrbitTimeSec);
      this.workGroundLoop(
        "RENDEZVOUS_COMPLETE",
        {
          tSec: this.ascentOrbitTimeSec,
          posEciM: vecAdd(moon.positionEciM, csm.posMci),
          velEciMps: vecAdd(moon.velocityEciMps, csm.velMci),
        },
        computeSoloCsmDryMassKg(this.propTree.smRcsPropKg) + this.propTree.spsPropKg
      );
      // The crew stays docked until Mission Control has answered about the way home.
      if (
        this.dockedHoldElapsedSec >= DOCKED_HOLD_BEFORE_RETURN_SEC - 1e-9 &&
        this.crewPads.hasAnswer("TEI")
      ) {
        this.transitionAscentToReturn();
      }
    }

    return mctsAdvanced;
  }

  private pushAscentSensorsToLgc(vehicle: VehicleState6Dof, pipaDeltaPulses: Vec3): void {
    const ascent = this.buildAscentTelemetry();
    const horizVelMps = this.isAscentInMciOrbit()
      ? vehicle.horizontalSpeedMps
      : (this.ascentSteering?.horizVelMps ?? vehicle.horizontalSpeedMps);
    const radialVelMps = this.isAscentInMciOrbit()
      ? vehicle.verticalSpeedMps
      : (this.ascentSteering?.radialVelMps ?? vehicle.verticalSpeedMps);
    const n81R3Tenths =
      ascent.activeManeuver !== "NONE" && ascent.velocityToGoMps > 0.05
        ? ascent.velocityToGoMps * 10
        : ascent.csmElevationDeg * 10;
    const desiredCdu = computeCduGimbalAngles(this.ascentLastDesiredAttEnuOrMci).gimbalAnglesRad;

    this.descentComputer.pushAscentSensors(vehicle, pipaDeltaPulses, {
      horizVelMps,
      radialVelMps,
      altitudeM: vehicle.altitudeM,
      csmRangeM: ascent.csmRangeM,
      csmRangeRateMps: ascent.csmRangeRateMps,
      n81R3Tenths,
      radarLocked: ascent.radarLocked,
      desiredCduAnglesRad: desiredCdu,
    });
  }

  private triggerAscentCallout(
    id: AscentMilestoneCalloutId,
    missionTimeSec: number,
    getSec: number
  ): void {
    this.ascentActiveCallout = buildAscentCrewCallout(id, missionTimeSec, getSec);
  }

  private getEffectiveAscentPhase(): AscentPhase {
    switch (this.ascentMode) {
      case "SURFACE_STAY":
        return "SURFACE_STAY";
      case "ASCENT_BURN":
        return "ASCENT_BURN";
      case "CSI_BURN":
        return "CSI_BURN";
      case "CDH_BURN":
        return "CDH_BURN";
      case "TPI_BURN":
        return "TPI_BURN";
      case "TPF_BRAKING":
        return "TPF_BRAKING";
      case "LUNAR_DOCKING":
        return "LUNAR_DOCKING";
      case "DOCKED_LUNAR_ORBIT":
        return "DOCKED_LUNAR_ORBIT";
      default:
        return "ASCENT_ORBIT";
    }
  }

  private estimateAscentNextEventEtaSec(): number | null {
    if (this.ascentMode === "SURFACE_STAY") {
      return this.liftoffWindowPlan
        ? Math.max(0, this.liftoffWindowPlan.tLiftoffSec - this.ascentStep.state.missionTimeSec)
        : null;
    }
    if (!this.ascentOrbitLm || !this.ascentOrbitCsm) return null;

    if (this.ascentMode === "COAST_TO_CSI") {
      const elems = computeLunarOrbitalElementsMci(
        this.ascentOrbitLm.posMci,
        this.ascentOrbitLm.velMci
      );
      if (elems.radialSpeedMps <= 0) return 0;
      if (!Number.isFinite(elems.periodSec) || elems.eccentricity < 1e-4) {
        return Math.max(0, 3_000 - this.ascentCoastElapsedSec);
      }
      const r = vecNorm(this.ascentOrbitLm.posMci);
      const cosE = clamp((1 - r / elems.semiMajorAxisM) / elems.eccentricity, -1, 1);
      const E = Math.acos(cosE);
      const M = E - elems.eccentricity * Math.sin(E);
      return Math.max(0, ((Math.PI - M) / (2 * Math.PI)) * elems.periodSec);
    }

    if (this.ascentMode === "COAST_TO_CDH") {
      return this.ascentCdhTargetTimeSec !== null
        ? Math.max(0, this.ascentCdhTargetTimeSec - this.ascentOrbitTimeSec)
        : null;
    }

    if (this.ascentMode === "COAST_TO_TPI") {
      const geom = computeRendezvousGeometryMci(
        this.ascentOrbitLm.posMci,
        this.ascentOrbitLm.velMci,
        this.ascentOrbitCsm.posMci,
        this.ascentOrbitCsm.velMci
      );
      if (
        geom.csmPhaseAngleDeg > 0 &&
        geom.csmPhaseAngleDeg < 10 &&
        geom.csmElevationDeg >= LM_ASCENT_SPEC.tpiElevationDeg
      ) {
        return 0;
      }
      const rLm = vecNorm(this.ascentOrbitLm.posMci);
      const rCsm = vecNorm(this.ascentOrbitCsm.posMci);
      const tpiElevRad = LM_ASCENT_SPEC.tpiElevationDeg * DEG_TO_RAD;
      const sinGamma = clamp((rLm / Math.max(rCsm, rLm + 1_000)) * Math.cos(tpiElevRad), -1, 1);
      const tpiPhaseRad = Math.max(0.005, 0.5 * Math.PI - tpiElevRad - Math.asin(sinGamma));
      const nLm = Math.sqrt(MOON_MU / Math.max(MOON_RADIUS, rLm) ** 3);
      const nCsm = Math.sqrt(MOON_MU / Math.max(MOON_RADIUS, rCsm) ** 3);
      const catchup = Math.max(1e-7, nLm - nCsm);
      const curPhase = geom.csmPhaseAngleDeg * DEG_TO_RAD;
      const toClose =
        curPhase >= tpiPhaseRad ? curPhase - tpiPhaseRad : curPhase + 2 * Math.PI - tpiPhaseRad;
      return toClose / catchup;
    }

    if (this.ascentMode === "COAST_TO_TPF" && this.ascentTpiInterceptTimeSec !== null) {
      const tRem = this.ascentTpiInterceptTimeSec - this.ascentOrbitTimeSec;
      if (!this.ascentMc1Done) return Math.max(0, tRem - 1_200);
      if (!this.ascentMc2Done) return Math.max(0, tRem - 400);
      return Math.max(0, tRem - 45);
    }

    return null;
  }

  private buildAscentTelemetry(): AscentRendezvousTelemetry {
    const csm = this.ascentOrbitCsm!;
    const inMci = this.isAscentInMciOrbit() && this.ascentOrbitLm !== null;

    let lmPosMci: Vec3;
    let lmVelMci: Vec3;
    if (inMci) {
      lmPosMci = this.ascentOrbitLm!.posMci;
      lmVelMci = this.ascentOrbitLm!.velMci;
    } else {
      const ascState = this.ascentStep.state;
      const converted = tranquilityEnuToMoonInertial(
        ascState.positionEnuM,
        ascState.velocityEnuMps,
        ascState.attitude,
        ascState.missionTimeSec
      );
      lmPosMci = converted.positionMciM;
      lmVelMci = converted.velocityMciMps;
    }

    const geom = computeRendezvousGeometryMci(lmPosMci, lmVelMci, csm.posMci, csm.velMci);

    const apsPropKg = this.propTree.lmApsPropKg;
    const apsInitKg = LM_ASCENT_SPEC.apsPropellantLoadedKg;
    const apsPct = clamp((apsPropKg / apsInitKg) * 100, 0, 100);
    const staged = inMci ? true : this.ascentStep.staged;
    const apsIgnited = !inMci && this.ascentStep.aps.ignited;
    const apsThrustN = apsIgnited ? this.ascentStep.aps.thrustN : 0;

    let activeManeuver: AscentManeuverId = "NONE";
    let velocityToGoMps = 0;
    let timeToCutoffSec = 0;
    let nextManeuverDvMps: number | null = null;

    if (this.ascentMode === "ASCENT_BURN") {
      activeManeuver = "P12_ASCENT";
      velocityToGoMps = this.ascentSteering?.velocityToGoMps ?? 0;
      timeToCutoffSec = this.ascentSteering?.timeToCutoffSec ?? 0;
    } else if (this.ascentRcsBurn) {
      activeManeuver = this.ascentRcsBurn.maneuver;
      velocityToGoMps = Math.max(0, this.ascentRcsBurn.targetDvMps - this.ascentRcsBurn.dvDoneMps);
      const accel = LM_RCS_4JET_TRANSLATION_THRUST_N / this.getCurrentAscentOrbitMassKg();
      timeToCutoffSec = velocityToGoMps / Math.max(accel, 0.05);
    } else if (this.ascentMode === "TPF_BRAKING" || this.ascentMode === "LUNAR_DOCKING") {
      activeManeuver = this.ascentMode === "LUNAR_DOCKING" ? "DOCKING" : "TPF";
      const tpf = computeTpfBrakingDeltaVMci(lmPosMci, lmVelMci, csm.posMci, csm.velMci);
      velocityToGoMps = tpf.deltaVMagMps;
      timeToCutoffSec =
        tpf.targetClosureSpeedMps > 0.05 ? tpf.rangeM / tpf.targetClosureSpeedMps : 0;
    } else if (this.ascentMode === "SURFACE_STAY") {
      nextManeuverDvMps = LM_ASCENT_SPEC.targetInsertionHorizVelMps;
    } else if (this.ascentMode === "COAST_TO_CSI") {
      nextManeuverDvMps = 15.0;
    } else if (this.ascentMode === "COAST_TO_CDH") {
      nextManeuverDvMps = 14.0;
    } else if (this.ascentMode === "COAST_TO_TPI") {
      nextManeuverDvMps = 8.5;
    } else if (this.ascentMode === "COAST_TO_TPF") {
      nextManeuverDvMps = this.ascentTpiPlan?.predictedBrakingDvMps ?? 10.0;
    }

    return {
      staged,
      apsIgnited,
      apsThrustN,
      apsIspSec: APS_ISP_VAC_SEC,
      apsPropellantKg: apsPropKg,
      apsPropellantInitialKg: apsInitKg,
      apsPropellantPct: apsPct,
      burnElapsedSec: this.ascentStep?.burnElapsedSec ?? 0,
      targetInsertionAltM: LM_ASCENT_SPEC.targetInsertionAltM,
      targetHorizVelMps: LM_ASCENT_SPEC.targetInsertionHorizVelMps,
      velocityToGoMps,
      timeToCutoffSec,
      csmRangeM: geom.csmRangeM,
      csmRangeRateMps: this.ascentDocked ? 0 : geom.csmRangeRateMps,
      csmElevationDeg: geom.csmElevationDeg,
      csmPhaseAngleDeg: geom.csmPhaseAngleDeg,
      csmAltitudeM: geom.csmAltitudeM,
      deltaAltitudeM: geom.deltaAltitudeM,
      radarLocked: geom.radarLocked,
      activeManeuver,
      nextManeuverEtaSec: this.estimateAscentNextEventEtaSec(),
      nextManeuverDvMps,
      docked: this.ascentDocked,
      descentStagePosEnuM: inMci ? null : this.ascentStep.descentStagePosEnuM,
      lunarOrbitPeriluneAltM: geom.eagleOrbit.periluneAltM,
      lunarOrbitApoluneAltM: geom.eagleOrbit.apoluneAltM,
      lunarOrbitEccentricity: geom.eagleOrbit.eccentricity,
    };
  }

  private buildAscentEnuVehicleState(): VehicleState6Dof {
    const raw = this.ascentStep.state;
    // Shared Stage 4 contract: Descent Stage is left behind / DPS strictly idle (`vehicle.dps.ignited === false`)
    return {
      ...raw,
      dps: IDLE_DPS_STATE,
    };
  }

  private buildAscentOrbitVehicleState(): VehicleState6Dof {
    const lm = this.ascentOrbitLm!;
    const csm = this.ascentOrbitCsm!;
    const elems = computeLunarOrbitalElementsMci(lm.posMci, lm.velMci);
    const mass = computeLmAscentMassProperties(
      this.propTree.lmApsPropKg,
      this.propTree.lmRcsPropKg,
      true,
      this.perturbations.cgShiftWithBurn,
      0
    );
    const cdu = computeCduGimbalAngles(lm.attMci);
    const apsFuelKg = this.propTree.lmApsPropKg / 2.6;
    const apsOxKg = this.propTree.lmApsPropKg - apsFuelKg;
    const apsPct = clamp(
      (this.propTree.lmApsPropKg / LM_ASCENT_SPEC.apsPropellantLoadedKg) * 100,
      0,
      100
    );
    const rangeToCsm = vecDistance(lm.posMci, csm.posMci);
    const thrustDirBody =
      this.ascentRcsThrustN > 1 && vecNorm(this.ascentRcsDirMci) > 1e-6
        ? quatInvRotateVec(lm.attMci, this.ascentRcsDirMci)
        : ([0, 0, 1] as Vec3);
    const rcsJets = makeAscentTranslationRcsJets(
      this.ascentRcsTemplate,
      this.ascentRcsThrustN,
      thrustDirBody
    );

    return {
      missionTimeSec: this.ascentOrbitTimeSec,
      getSec: this.ascentOrbitGetSec,
      positionEnuM: lm.posMci,
      velocityEnuMps: lm.velMci,
      accelerationEnuMps2: ZERO_VEC3,
      attitude: quatNormalize(lm.attMci),
      angularVelocityBodyRadPerSec: lm.omegaBody,
      eulerAnglesRad: quatToEulerZYX(lm.attMci),
      altitudeM: elems.altitudeM,
      terrainElevationM: 0,
      verticalSpeedMps: elems.radialSpeedMps,
      horizontalSpeedMps: elems.horizontalSpeedMps,
      slantRangeToTargetM: rangeToCsm,
      downrangeToTargetM: rangeToCsm,
      crossrangeToTargetM: 0,
      mass,
      propellant: {
        dpsFuelKg: apsFuelKg,
        dpsOxidizerKg: apsOxKg,
        dpsPropellantTotalKg: this.propTree.lmApsPropKg,
        dpsPropellantInitialKg: LM_ASCENT_SPEC.apsPropellantLoadedKg,
        dpsPropellantPct: apsPct,
        hoverSecondsRemaining: 0,
        rcsPropellantKg: this.propTree.lmRcsPropKg,
        rcsPropellantInitialKg: LM5_RCS_PROP_INITIAL_KG,
        sloshAngleRad: [0, 0],
        lowLevelLight: this.propTree.lmRcsPropKg < 25,
      },
      dps: IDLE_DPS_STATE,
      rcsJets,
      legs: [],
      imu: {
        gimbalAnglesRad: cdu.gimbalAnglesRad,
        gimbalLockWarning: cdu.gimbalLockWarning,
        sensedAccelBodyMps2: ZERO_VEC3,
        pipaVelocityAccumMps: ZERO_VEC3,
        pipaPulsesTotal: ZERO_VEC3,
        bodyRatesRadPerSec: lm.omegaBody,
      },
      radar: {
        powered: false,
        antennaPosition: 2,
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
    };
  }

  private buildAscentSnapshot(): ObservatorySnapshot {
    const inMci = this.isAscentInMciOrbit() && this.ascentOrbitLm !== null;
    const phase = this.getEffectiveAscentPhase();
    const ascent = this.buildAscentTelemetry();
    const vehicle = inMci ? this.buildAscentOrbitVehicleState() : this.buildAscentEnuVehicleState();
    const csm = this.ascentOrbitCsm!;

    const companionBodies: CompanionBodyState[] = [];
    if (inMci) {
      companionBodies.push({
        id: "csm-columbia",
        label: "CSM-107 COLUMBIA",
        vehicleModel: "CSM_COLUMBIA",
        positionM: csm.posMci,
        velocityMps: csm.velMci,
        attitude: csm.attMci,
        docked: ascent.docked,
      });
    } else {
      if (ascent.staged && this.ascentStep.descentStagePosEnuM) {
        companionBodies.push({
          id: "lm-descent-stage",
          label: "LM-5 DESCENT STAGE",
          vehicleModel: "LM_EAGLE_DESCENT",
          positionM: this.ascentStep.descentStagePosEnuM,
          velocityMps: ZERO_VEC3,
          attitude: this.ascentStep.descentStageAttEnu ?? this.ascentStep.state.attitude,
          docked: false,
        });
      }
      const csmEnu = moonInertialToTranquilityEnu(
        csm.posMci,
        csm.velMci,
        csm.attMci,
        vehicle.missionTimeSec
      );
      companionBodies.push({
        id: "csm-columbia",
        label: "CSM-107 COLUMBIA",
        vehicleModel: "CSM_COLUMBIA",
        positionM: csmEnu.positionEnuM,
        velocityMps: csmEnu.velocityEnuMps,
        attitude: csmEnu.attitudeEnu,
        docked: false,
      });
    }

    const klumpp = this.descentComputer.readGuidance(
      vehicle,
      this.perturbations.boulderFieldAtLanding
    );
    const dap = this.descentComputer.readDap();
    const { controlMode, input } = this.descentComputer.switches;
    const recentCallout =
      this.ascentActiveCallout &&
      vehicle.missionTimeSec - this.ascentActiveCallout.missionTimeSec <= 30
        ? this.ascentActiveCallout
        : null;

    return {
      stage: this.stage,
      companionBodies,
      ascent,
      mission: this.buildMissionContinuity(vehicle),
      simTimeSec: vehicle.missionTimeSec,
      paused: this.paused,
      timeScale: this.timeScale,
      autoTimeScale: this.autoTimeScale,
      phase,
      controlMode,
      perturbations: this.perturbations,
      vehicle,
      klumpp,
      dap,
      agc: this.descentComputer.readSnapshot(),
      crew: {
        operationMode: this.operationMode,
        stick:
          this.operationMode === "AUTO"
            ? dapEquivalentStick(dap)
            : { pitch: input.pitchRateCmd, roll: input.rollRateCmd, yaw: input.yawRateCmd },
        lastKeypress: this.lastKeypress,
      },
      events: this.eventRecorder.getEvents(),
      activeCrewCallout: recentCallout,
      trajectoryHistoryEnuM: this.eventRecorder.getTrajectoryHistory(),
      predictedTrajectoryEnuM: inMci ? this.ascentCachedArcMci : [vehicle.positionEnuM],
      perf: { ...this.perf },
    };
  }

  // -------------------------------------------------------------------------
  // LEG 5: Trans-Earth Injection (TEI), Transearth Coast, Atmospheric Reentry & Splashdown
  // -------------------------------------------------------------------------

  private resetReturnStateFields(): void {
    this.returnMode = "LM_JETTISON";
    this.burnLeftUndone = null;
    this.returnCsm = null;
    this.returnCompanion = null;
    this.returnCompanionKind = null;
    this.returnTimeSec = 0;
    this.returnGetSec = 0;
    this.returnLmJettisoned = false;
    this.returnSmJettisoned = false;
    this.returnSpsIgnited = false;
    this.returnSpsThrustN = 0;
    this.returnMccCompleted = false;
    this.returnMccDeltaVMps = null;
    this.returnEntryStep = "PLATFORM";
    this.entryPlatformTurn = null;
    this.entryPlatformTurns = 0;
    this.entryFirstMark = null;
    this.returnPredEi = null;
    this.returnCmRcsPropKg = CM_REENTRY_SPEC.cmRcsPropellantKg;
    this.returnCoastElapsedSec = 0;
    this.returnCoastAgcAccumSec = 0;
    this.returnPredictAccumSec = 0;
    this.returnCachedArc = [];
    this.returnActiveCallout = null;
    this.returnEntryProgId = 0;
    this.returnSawBlackout = false;
    this.returnBlackoutExitLogged = false;
    this.returnDrogueLogged = false;
    this.returnMainChutesLogged = false;
    this.returnSplashdownLogged = false;
    this.reentryStep = null;
  }

  private initReentryPreset(preset: ReentryScenarioPreset): void {
    this.activeLeg = "RETURN";
    this.resetReturnStateFields();
    this.cislunarComputer.resetSwitches(
      TEI_REENTRY_SPLASHDOWN_STAGE.defaultControlMode[this.operationMode]
    );

    const init = returnCheckpoint(preset);
    if (preset === "TEI_FULL") this.haveAboard(flightPlanPad("TEI"), init.missionTimeSec);
    this.returnTimeSec = init.missionTimeSec;
    this.returnGetSec = init.missionTimeSec;
    this.returnLmJettisoned = init.lmJettisoned;
    this.returnSmJettisoned = init.smJettisoned;
    this.returnCmRcsPropKg = init.cmRcsPropellantKg;

    this.propTree = {
      s1cPropKg: 0,
      s2PropKg: 0,
      s4bPropKg: 0,
      spsPropKg: init.spsPropellantKg,
      smRcsPropKg: init.smRcsPropellantKg,
      lmDpsFuelKg: 0,
      lmDpsOxKg: 0,
      lmApsPropKg: 0,
      lmRcsPropKg: 0,
      lmGearDeployFrac: 1.0,
      lmUndocked: true,
      lmStaged: true,
      smJettisoned: init.smJettisoned,
    };

    if (init.frameId === "EARTH_RECOVERY_ENU") {
      this.returnMode = "ATMOSPHERIC_ENTRY";
      this.returnMccCompleted = true;
      this.reentryPhysics.reset(
        {
          missionTimeSec: init.missionTimeSec,
          getSec: init.missionTimeSec,
          positionEnuM: init.positionM,
          velocityEnuMps: init.velocityMps,
          attitude: init.attitude,
          angularVelocityBodyRadPerSec: ZERO_VEC3,
          cmRcsPropellantKg: init.cmRcsPropellantKg,
          spsPropellantKg: 0,
        },
        this.perturbations
      );
      const progId = preset === "CHUTES_SPLASHDOWN" ? 67 : 63;
      const inertial = this.reentryPhysics.getInertialState();
      const state = {
        tSec: init.missionTimeSec,
        posEciM: inertial.positionEciM,
        velEciMps: inertial.velocityEciMps,
      };
      const across = vecNormalize(vecCross(state.posEciM, state.velEciMps));
      const platform = torquePlatform(
        CISLUNAR_CMC_REFSMMAT,
        torqueToYAxis(CISLUNAR_CMC_REFSMMAT, across)
      );
      this.followCapsule(this.reentryPhysics.step(0, { platform }));
      this.cislunarComputer.loadReturnCheckpoint({
        vehicle: this.buildReturnEciVehicleState(),
        cislunar: this.buildReturnEciCislunarTelemetry(),
        platform,
        progId,
      });
      this.mctResidual -= this.cislunarComputer.uplinkState(stateUplink(state, platform));
      this.returnEntryStep = "DONE";
      this.returnEntryProgId = progId;
      this.returnCachedArc = predictReturnEntryArc(init.positionM, false);

      const isChutes = preset === "CHUTES_SPLASHDOWN";
      this.returnCrew.resetDynamic(init.missionTimeSec);
      this.eventRecorder.reset(init.positionM);
      if (!isChutes) {
        this.triggerReturnCallout("ENTRY_INTERFACE", init.missionTimeSec, init.missionTimeSec);
      }
      this.recordEvent(
        "PHASE",
        "info",
        `Preset Loaded: ${preset}`,
        isChutes
          ? "CM-107 Columbia descending subsonically at 8.5 km over the Pacific Recovery Zone — ready for drogue and Ringsail main parachutes."
          : `CM-107 Columbia at Earth Entry Interface (121.92 km, Mach 36, -6.48 deg). The CMC flies the entry from its own navigation.`
      );
      return;
    }

    // ECI presets: TEI_FULL, TRANSEARTH_COAST, SM_JETTISON
    this.returnCsm = {
      posEci: init.positionM,
      velEci: init.velocityMps,
      attitude: init.attitude,
      omegaBody: ZERO_VEC3,
    };

    if (preset === "TEI_FULL") {
      this.returnMode = "LM_JETTISON";
      this.coastBurns = ["TEI"];
      const fwd = quatRotateVec(init.attitude, [0, 0, 1]);
      this.returnCompanion = {
        posEci: vecAddScaled(init.positionM, fwd, 7.9),
        velEci: [...init.velocityMps] as Vec3,
        attitude: buildCislunarAttitude(vecScale(fwd, -1), LUNAR_EQUATOR_FRAME.basisZ),
        omegaBody: ZERO_VEC3,
      };
      this.returnCompanionKind = "LM_ASCENT";
      this.returnCachedArc = predictReturnEciArc(
        init.positionM,
        init.velocityMps,
        init.missionTimeSec,
        this.perturbations,
        true
      );
    } else if (preset === "TRANSEARTH_COAST") {
      this.returnMode = "TRANSEARTH_COAST";
      this.returnPredEi = predictEntryInterfaceEci(
        init.positionM,
        init.velocityMps,
        init.missionTimeSec,
        84 * 3600,
        this.perturbations
      );
      this.coastBurns = ["MCC5"];
      this.returnCachedArc = predictReturnEciArc(
        init.positionM,
        init.velocityMps,
        init.missionTimeSec,
        this.perturbations,
        false
      );
    } else {
      // SM_JETTISON
      this.returnMode = "SM_JETTISON";
      this.returnMccCompleted = true;
      this.returnPredEi = predictEntryInterfaceEci(
        init.positionM,
        init.velocityMps,
        init.missionTimeSec,
        12 * 3600,
        this.perturbations
      );
      this.returnCachedArc = predictReturnEciArc(
        init.positionM,
        init.velocityMps,
        init.missionTimeSec,
        this.perturbations,
        false
      );
    }

    this.flyReturnCsmFrom(this.returnCsm);
    const veh = this.buildReturnEciVehicleState();
    const cis = this.buildReturnEciCislunarTelemetry();
    const earthDistanceKm = Math.round(cis.earthDistanceM / 1_000);

    if (preset === "SM_JETTISON") {
      const plan = planEntry(this.trackReturnCsm(), CISLUNAR_CMC_REFSMMAT);
      if (!plan) throw new Error("The SM_JETTISON checkpoint does not reach the atmosphere");
      this.returnCsm = { ...this.returnCsm, attitude: plan.separationAttitude };
      this.flyReturnCsmFrom(this.returnCsm);
      this.haveAboard(plan.pad, init.missionTimeSec, "TURN_PLATFORM", "KEY_ENTRY");
      this.cislunarComputer.loadReturnCheckpoint({
        vehicle: this.buildReturnEciVehicleState(),
        cislunar: cis,
        platform: plan.platform,
        progId: 61,
        keyedGimbalDeg: plan.pad.gimbalDeg,
      });
      this.mctResidual -= this.cislunarComputer.uplinkState(plan.uplink);
      this.returnEntryStep = "P62";
    } else {
      this.cislunarComputer.resetWithReturnUplink(
        veh,
        cis,
        preset === "TRANSEARTH_COAST" ? CISLUNAR_SUBPHASE.COAST : CISLUNAR_SUBPHASE.LUNAR_ORBIT
      );
    }
    const countdownSec = this.estimateReturnNextEventEtaSec() ?? 0;

    this.returnCrew.resetDynamic(init.missionTimeSec);

    this.eventRecorder.reset(init.positionM);
    this.recordEvent(
      "PHASE",
      "info",
      `Preset Loaded: ${preset}`,
      preset === "TEI_FULL"
        ? `CSM-107 Columbia in 110 km retrograde lunar orbit (${Math.round(this.propTree.spsPropKg)} kg SPS prop); LM jettison & far-side TEI ignition in ${Math.round(countdownSec)} s.`
        : preset === "TRANSEARTH_COAST"
          ? `CSM-107 Columbia 15 hours into Transearth Coast (${earthDistanceKm} km from Earth); MCC-5 return trim pending.`
          : "CSM-107 Columbia approaching Earth Entry Interface (EI - 15 min) — preparing P62 Service Module jettison."
    );
  }

  /**
   * Seamless zero-reset `ASCENT -> RETURN` handoff from `DOCKED_LUNAR_ORBIT`:
   * transforms Columbia's exact live MCI state into `EARTH_INERTIAL` (`posEci = moonPos + csmPosMci`,
   * `velEci = moonVel + csmVelMci`), carries exact remaining `spsPropKg` & `smRcsPropKg`, continuous
   * `GET`, and `moonPlane`, increments `handoffCount`, powers on Block II CMC (`COLOSSUS-249`)
   * with one-time uplink, jettisons empty LM-5 Ascent Stage, and solves the exact far-side TEI window!
   */
  private transitionAscentToReturn(): void {
    const csm = this.ascentOrbitCsm!;
    const lm = this.ascentOrbitLm!;
    const tCur = this.ascentOrbitTimeSec;
    const getCur = this.ascentOrbitGetSec;

    const moonNow = getMoonStateEci(tCur);
    const csmPosEci = vecAdd(moonNow.positionEciM, csm.posMci);
    const csmVelEci = vecAdd(moonNow.velocityEciMps, csm.velMci);
    const lmVelEci = vecAdd(moonNow.velocityEciMps, lm.velMci);

    const teiPlan = this.crewPads.pad("TEI");

    this.resetReturnStateFields();
    this.activeLeg = "RETURN";
    this.returnMode = "LM_JETTISON";
    this.returnTimeSec = tCur;
    this.returnGetSec = getCur;
    this.returnLmJettisoned = false;
    this.returnSmJettisoned = false;
    this.propTree.smJettisoned = false;
    this.returnCmRcsPropKg = CM_REENTRY_SPEC.cmRcsPropellantKg;

    const csmFwd = quatRotateVec(csm.attMci, [0, 0, 1]);
    this.returnCsm = {
      posEci: csmPosEci,
      velEci: csmVelEci,
      attitude: csm.attMci,
      omegaBody: ZERO_VEC3,
    };
    this.returnCompanion = {
      posEci: vecAddScaled(csmPosEci, csmFwd, 7.9),
      velEci: lmVelEci,
      attitude: lm.attMci,
      omegaBody: ZERO_VEC3,
    };
    this.returnCompanionKind = "LM_ASCENT";

    this.returnCachedArc = predictReturnEciArc(
      csmPosEci,
      csmVelEci,
      tCur,
      this.perturbations,
      true
    );

    this.handoffCount += 1;

    // Power on Block II CMC (COLOSSUS-249) with ONE-TIME return uplink (zero mid-flight writes!)
    this.cislunarComputer.resetSwitches(
      TEI_REENTRY_SPLASHDOWN_STAGE.defaultControlMode[this.operationMode]
    );
    this.coastBurns = ["TEI"];
    this.flyReturnCsmFrom(this.returnCsm);
    this.cislunarComputer.resetWithReturnUplink(
      this.buildReturnEciVehicleState(),
      this.buildReturnEciCislunarTelemetry(),
      CISLUNAR_SUBPHASE.LUNAR_ORBIT
    );
    this.returnCrew.resetDynamic(tCur);

    this.eventRecorder.resetHistoryOnly(csmPosEci);
    this.timeScale = clamp(this.timeScale, 0.1, this.stage.maxTimeScale);
    this.recordEvent(
      "STAGE",
      "success",
      "HANDOFF — MCI -> ECI RETURN & TEI PREP",
      `Zero-reset MCI -> ECI handoff complete (${Math.round(this.propTree.spsPropKg)} kg SPS prop carried). ${teiPlan ? `TEI is ${teiPlan.deltaVMps.toFixed(1)} m/s in ${Math.round(teiPlan.tIgnSec - tCur)} s.` : "The crew has no TEI PAD."}`
    );
  }

  private computeReturnHighWarpCoastBudget(remaining: number): {
    readonly budgetSec: number;
    readonly maxSubstepSec: number;
  } | null {
    if (this.timeScale <= 16 || this.isFlownByHand()) return null;
    if (!this.returnCsm) return null;
    if (this.returnCoastElapsedSec < 8.0) return null;

    if (this.isReturnCrewTyping() || this.isCmcSettling()) return null;
    // The CMC must have time to answer a key, and turn the ship before it lights the engine.
    if (this.isHandWorkRecent()) return null;
    const beforeBurnSec = this.coastBeforeKeyedBurnSec();
    if (beforeBurnSec === null) return null;
    remaining = Math.min(remaining, beforeBurnSec);
    const awaitingBurn = beforeBurnSec < Infinity;
    if (!awaitingBurn && this.isTurningPlatform()) return null;
    const crewStartSec = this.nextCrewStartSec();
    // Keyed by hand for later than the PAD says: the crew's own time to start has gone by
    const keyedLater = awaitingBurn && this.operationMode === "MANUAL";
    const beforeCrew =
      crewStartSec === null || (keyedLater && crewStartSec <= this.returnTimeSec)
        ? remaining
        : crewStartSec - COAST_EXIT_BEFORE_CREW_SEC - this.returnTimeSec;
    if (beforeCrew <= 1e-6) return null;

    if (this.returnMode === "LM_JETTISON" && this.returnLmJettisoned) {
      return {
        budgetSec: Math.min(remaining, beforeCrew),
        maxSubstepSec: RETURN_HIGH_WARP_ORBIT_SUBSTEP_SEC,
      };
    }

    if (this.returnMode === "TRANSEARTH_COAST") {
      if (vecNorm(this.returnCsm.posEci) <= EARTH_RADIUS + 2_500_000) return null;
      let maxBeforeEvent = Math.min(remaining, beforeCrew);
      const entryStepSec = this.nextEntryStepSec();
      if (entryStepSec !== null) {
        const beforeStep = entryStepSec - COAST_EXIT_BEFORE_CREW_SEC - this.returnTimeSec;
        if (beforeStep <= 1e-6) return null;
        maxBeforeEvent = Math.min(maxBeforeEvent, beforeStep);
      }

      const rE = vecNorm(this.returnCsm.posEci);
      const rM = vecDistance(
        this.returnCsm.posEci,
        getMoonStateEci(this.returnTimeSec).positionEciM
      );
      const maxSubstepSec =
        rM < 4_000_000
          ? 4.0
          : rE < 15_000_000
            ? 5.0
            : rE < 45_000_000
              ? 15.0
              : RETURN_HIGH_WARP_DEEP_SUBSTEP_SEC;
      return {
        budgetSec: maxBeforeEvent,
        maxSubstepSec,
      };
    }

    return null;
  }

  private isReturnCrewTyping(): boolean {
    return this.operationMode === "AUTO" && this.returnCrew.isTyping(this.returnTimeSec);
  }

  private stepReturnHighWarpSubstep(hSec: number): number {
    const tBefore = this.returnTimeSec;
    this.followReturnCsm(
      this.cislunarPhysics.stepCoast(hSec, {
        ptcRollActive: this.cislunarComputer.isRollingForPtc(),
        freeTurnRadPerSec: this.driftRates(),
      })
    );
    this.stepReturnCompanion(tBefore, hSec);
    const csm = this.returnCsm!;
    this.returnCoastElapsedSec += hSec;
    this.returnGroundLoop();

    // Refresh predicted Entry Interface & trajectory arc periodically
    this.returnPredictAccumSec += hSec;
    const predInterval = this.returnMode === "LM_JETTISON" ? 180.0 : 1_800.0;
    if (this.returnPredictAccumSec >= predInterval - 1e-9) {
      this.returnPredictAccumSec = 0;
      if (this.returnMode === "TRANSEARTH_COAST") {
        this.returnPredEi = predictEntryInterfaceEci(
          csm.posEci,
          csm.velEci,
          this.returnTimeSec,
          84 * 3600,
          this.perturbations
        );
      }
      this.returnCachedArc = predictReturnEciArc(
        csm.posEci,
        csm.velEci,
        this.returnTimeSec,
        this.perturbations,
        this.returnMode === "LM_JETTISON"
      );
    }

    // Lightweight CMC DSKY monitor slice during high-warp coast
    let mctsAdvanced = 0;
    this.returnCoastAgcAccumSec += hSec;
    if (this.returnCoastAgcAccumSec >= COAST_AGC_MONITOR_INTERVAL_SEC - 1e-9) {
      this.returnCoastAgcAccumSec = 0;
      const { state, cislunar } = this.cislunarStep;
      this.cislunarComputer.pushSensors(state, [0, 0, 0], cislunar);
      mctsAdvanced = this.cislunarComputer.advanceMcts(COAST_AGC_MONITOR_MCTS).mctsAdvanced;
      this.cislunarComputer.syncDisplayAlarms();
      this.cislunarComputer.recordTelemetry(mctsAdvanced);
    }

    this.cislunarComputer.runClockOnly(hSec - (mctsAdvanced * 3) / 256_000);

    this.eventRecorder.recordPosition(csm.posEci);
    return mctsAdvanced;
  }

  private stepReturnTick(dtSec: number): number {
    if (this.returnMode === "ATMOSPHERIC_ENTRY") {
      return this.stepReturnEntryTick(dtSec);
    }
    return this.stepReturnEciTick(dtSec);
  }

  private trackReturnCsm(): TrajectoryState {
    const { posEci, velEci } = this.returnCsm!;
    return { tSec: this.returnTimeSec, posEciM: posEci, velEciMps: velEci };
  }

  /** Put Columbia, alone, into the same vehicle model that flew the outbound leg. */
  private flyReturnCsmFrom(csm: FreeBodyEciState): void {
    this.prevCislunarIgnited = false;
    this.followReturnCsm(
      this.cislunarPhysics.resetFromExactEciState({
        missionTimeSec: this.returnTimeSec,
        getSec: this.returnGetSec,
        positionEciM: csm.posEci,
        velocityEciMps: csm.velEci,
        attitude: csm.attitude,
        angularVelocityBodyRadPerSec: csm.omegaBody,
        stackConfig: "CSM_FREE_TDE",
        activeEngine: "NONE",
        engineIgnited: false,
        s4bPropellantKg: 0,
        spsPropellantKg: this.propTree.spsPropKg,
        smRcsPropellantKg: this.propTree.smRcsPropKg,
        slaPanelsDeployed: true,
        lmDocked: false,
        ptcRollActive: false,
      })
    );
  }

  private followReturnCsm(result: CislunarStepResult): void {
    const { state, cislunar } = result;
    this.cislunarStep = result;
    this.returnCsm = {
      posEci: state.positionEnuM,
      velEci: state.velocityEnuMps,
      attitude: state.attitude,
      omegaBody: state.angularVelocityBodyRadPerSec,
    };
    this.returnTimeSec = state.missionTimeSec;
    this.returnGetSec = state.getSec;
    this.propTree.spsPropKg = cislunar.spsPropellantKg;
    this.propTree.smRcsPropKg = cislunar.smRcsPropellantKg;
    this.returnSpsIgnited = cislunar.engineIgnited;
    this.returnSpsThrustN = cislunar.engineThrustN;
  }

  private stepReturnCompanion(tBefore: number, dtSec: number): void {
    if (this.returnCompanion) {
      const nextComp = stepReturn3BodyEci(
        this.returnCompanion.posEci,
        this.returnCompanion.velEci,
        tBefore,
        dtSec,
        this.perturbations
      );
      this.returnCompanion.posEci = nextComp.pos;
      this.returnCompanion.velEci = nextComp.vel;
      if (vecNorm(this.returnCompanion.omegaBody) > 1e-6) {
        const qDot = quatDerivative(this.returnCompanion.attitude, this.returnCompanion.omegaBody);
        this.returnCompanion.attitude = quatNormalize([
          this.returnCompanion.attitude[0] + qDot[0] * dtSec,
          this.returnCompanion.attitude[1] + qDot[1] * dtSec,
          this.returnCompanion.attitude[2] + qDot[2] * dtSec,
          this.returnCompanion.attitude[3] + qDot[3] * dtSec,
        ]);
      }
    }
  }

  private refreshReturnPrediction(): void {
    const { posEci, velEci } = this.returnCsm!;
    this.returnPredEi = predictEntryInterfaceEci(
      posEci,
      velEci,
      this.returnTimeSec,
      84 * 3600,
      this.perturbations
    );
    this.returnCachedArc = predictReturnEciArc(
      posEci,
      velEci,
      this.returnTimeSec,
      this.perturbations,
      this.returnMode === "LM_JETTISON"
    );
  }

  /** `AutomatedCrew` acts only in `AUTO`, on the keys and switches a person has. */
  private workReturnCrew(): void {
    if (this.operationMode !== "AUTO") return;
    const seen = {
      missionTimeSec: this.returnTimeSec,
      progLampLit: this.cislunarComputer.isProgLampLit(),
    };
    for (const action of this.returnCrew.step(seen)) this.executeCommand(action, "CREW");
  }

  private stepReturnEciTick(dtSec: number): number {
    const inCapsule = this.returnSmJettisoned;
    if (!inCapsule) this.returnGroundLoop();
    this.workReturnCrew();

    const mctsAdvanced = this.returnSmJettisoned
      ? this.stepCapsuleTick(dtSec)
      : this.stepReturnCsmTick(dtSec);
    const csm = this.returnCsm!;

    // Below 400,000 ft the same capsule is shown in the recovery frame
    if (
      (this.returnMode === "SM_JETTISON" || this.returnMode === "TRANSEARTH_COAST") &&
      vecNorm(csm.posEci) - EARTH_RADIUS <= CM_REENTRY_SPEC.entryInterfaceAltM
    ) {
      if (!this.returnSmJettisoned) {
        this.separateServiceModule(
          `Nobody had separated the Service Module by 400,000 ft. ${FLOWN_BY_SIMULATOR}`
        );
      }
      this.performHandoffEntryInterface();
    }
    return mctsAdvanced;
  }

  /** Columbia with its Service Module: the CMC commands every jet and the engine. */
  private stepReturnCsmTick(dtSec: number): number {
    const tBefore = this.returnTimeSec;
    this.returnCoastElapsedSec += dtSec;
    if (this.returnMode === "LM_JETTISON") this.jettisonLmAscentStage();

    const result = this.cislunarPhysics.step(dtSec, this.cislunarComputer.readActuators());
    this.followReturnCsm(result);
    this.stepReturnCompanion(tBefore, dtSec);
    this.cislunarComputer.pushSensors(result.state, result.pipaDeltaPulses, result.cislunar);
    const mctsAdvanced = this.advanceFixedAgcTick(dtSec);
    this.cislunarComputer.syncDisplayAlarms();
    this.cislunarComputer.recordTelemetry(mctsAdvanced);
    this.eventRecorder.recordPosition(result.state.positionEnuM);

    this.observeReturnEngine();
    this.workReturnBurns();
    return mctsAdvanced;
  }

  private jettisonLmAscentStage(): void {
    const moonBefore = getMoonStateEci(this.returnTimeSec);
    const csm = this.returnCsm!;
    if (!this.returnLmJettisoned && this.returnCoastElapsedSec >= 2.0 - 1e-9) {
      this.returnLmJettisoned = true;
      if (this.returnCompanion) {
        const uRadMoon = vecNormalize(
          vecSub(csm.posEci, moonBefore.positionEciM),
          LUNAR_EQUATOR_FRAME.basisX
        );
        // Gentle pyro separation pulse pushing empty Eagle ascent stage away from Columbia
        this.returnCompanion.velEci = vecAddScaled(this.returnCompanion.velEci, uRadMoon, -0.4);
        this.returnCompanion.omegaBody = [0.02, -0.015, 0.01];
      }
      this.triggerReturnCallout("LM_JETTISON", this.returnTimeSec, this.returnGetSec);
      this.recordEvent(
        "STAGE",
        "success",
        "LM-5 ASCENT STAGE JETTISONED",
        "Empty Eagle ascent stage separated in lunar orbit; CM/SM-107 Columbia solo for Trans-Earth Injection."
      );
    }
  }

  /** Report the engine lighting and cutting off, whoever keyed the burn. */
  private observeReturnEngine(): void {
    const { engineIgnited } = this.cislunarStep.cislunar;
    if (engineIgnited === this.prevCislunarIgnited) return;
    this.prevCislunarIgnited = engineIgnited;

    if (engineIgnited) {
      if (!this.takeUpKeyedBurn()) {
        this.reportUnscheduledIgnition();
        return;
      }
      const leavingMoon = this.returnMode === "LM_JETTISON" || this.returnMode === "TEI_BURN";
      this.returnMode = leavingMoon ? "TEI_BURN" : "MCC_RETURN_BURN";
      if (leavingMoon) {
        this.triggerReturnCallout("TEI_IGNITION", this.returnTimeSec, this.returnGetSec);
      }
      this.recordEvent(
        "PROP",
        "success",
        `${leavingMoon ? "TEI" : "MCC-5"} IGNITION — AJ10-137 SPS`,
        `CMC P40 lit the engine with ${Math.round(this.propTree.spsPropKg)} kg of SPS propellant aboard.`
      );
      return;
    }

    if (!this.keyedBurn?.lit) {
      this.endUnscheduledReturnBurn();
      return;
    }
    this.keyedBurn = null;
    if (this.returnMode === "TEI_BURN") this.finishTransearthInjection();
    else this.finishReturnMidcourse(true);
  }

  /** As on the way out: a burn that took the ship away from the Moon was TEI. */
  private endUnscheduledReturnBurn(): void {
    const { positionEnuM, velocityEnuMps, missionTimeSec } = this.cislunarStep.state;
    const aroundMoon = this.returnMode === "LM_JETTISON" || this.returnMode === "TEI_BURN";
    if (
      aroundMoon &&
      !computeLunarOrbitElements(positionEnuM, velocityEnuMps, missionTimeSec).isClosedOrbit
    ) {
      this.reportUnscheduledCutoff();
      this.keyedBurn = null;
      this.burnLeftUndone = null;
      this.finishTransearthInjection();
    } else {
      this.resumeTimetable();
      this.refreshReturnPrediction();
    }
  }

  private keyReturnCoastMonitor(id: string, keys: readonly DskyKey[]): void {
    this.returnCrew.scheduleProcedure({
      id,
      missionTimeSec: this.returnTimeSec + 1.0,
      keys,
    });
  }

  private finishTransearthInjection(): void {
    const { positionEnuM, velocityEnuMps, missionTimeSec } = this.cislunarStep.state;
    const gained = `CMC P40 cut off after ${this.cislunarComputer.readAccumulatedDeltaVMps().toFixed(1)} m/s on its accelerometers (${Math.round(this.propTree.spsPropKg)} kg SPS prop remaining).`;
    this.returnCoastElapsedSec = 0;
    const stuck = computeLunarOrbitElements(
      positionEnuM,
      velocityEnuMps,
      missionTimeSec
    ).isClosedOrbit;
    const { P00_COAST_MONITOR, P00_COAST_PTC } = REENTRY_MILESTONE_KEYS;
    this.keyReturnCoastMonitor(
      "return-post-tei-p00-n62",
      stuck ? P00_COAST_MONITOR : P00_COAST_PTC
    );
    this.triggerReturnCallout("TEI_CUTOFF", this.returnTimeSec, this.returnGetSec);

    if (stuck) {
      this.returnMode = "LM_JETTISON";
      this.refreshReturnPrediction();
      this.recordEvent(
        "ALARM",
        "warn",
        "TEI CUTOFF — STILL IN LUNAR ORBIT",
        `${gained} Too little to leave the Moon.`
      );
      return;
    }
    this.returnCompanion = null;
    this.returnCompanionKind = null;
    this.returnMode = "TRANSEARTH_COAST";
    this.coastBurns = ["MCC5"];
    this.refreshReturnPrediction();
    this.recordEvent(
      "PROP",
      "success",
      "TEI CUTOFF — TRANSEARTH COAST INITIATED",
      `${gained} ${this.describeEntryAngle()}`
    );
  }

  private describeEntryAngle(): string {
    const gammaDeg = this.returnPredEi?.entryGammaDeg;
    return gammaDeg === null || gammaDeg === undefined
      ? "This path does not reach the Earth's atmosphere."
      : `Predicted entry angle ${gammaDeg.toFixed(2)} deg.`;
  }

  /** The midcourse correction is over, flown or not: coast on to entry. */
  private finishReturnMidcourse(flown: boolean): void {
    this.returnMode = "TRANSEARTH_COAST";
    this.returnCoastElapsedSec = 0;
    this.returnMccCompleted = true;
    this.refreshReturnPrediction();
    this.keyReturnCoastMonitor("return-post-mcc-p00-n62", REENTRY_MILESTONE_KEYS.P00_COAST_PTC);
    if (flown) {
      this.returnMccDeltaVMps = this.cislunarComputer.readAccumulatedDeltaVMps();
      this.triggerReturnCallout("MCC_RETURN", this.returnTimeSec, this.returnGetSec);
    }
    this.recordEvent(
      flown ? "PROP" : "PHASE",
      flown ? "success" : "info",
      flown ? "MCC-5 COMPLETE" : "CONTINUING WITHOUT MCC-5",
      `${flown ? `CMC P40 cut off after ${this.returnMccDeltaVMps!.toFixed(2)} m/s on its accelerometers. ` : ""}${this.describeEntryAngle()}`
    );
  }

  /** When the crew takes the next step towards entry, or `null` if there is none. */
  private nextEntryStepSec(): number | null {
    if (!this.returnMccCompleted || this.returnEntryStep === "DONE") return null;
    const pad = this.crewPads.entryPad();
    // Without a PAD the crew has the flight plan, if the path comes down to the atmosphere at all.
    if (!pad && !this.returnPredEi?.entryTimeSec) return null;
    const separationSec =
      pad?.tSeparationSec ?? FLIGHT_PLAN.entryInterfaceSec - SEPARATION_BEFORE_ENTRY_SEC;
    switch (this.returnEntryStep) {
      case "PLATFORM": {
        const turnSec = pad ? platformTurnSec(pad.gyroTorqueDeg) + PLATFORM_SIGHTINGS_SEC : 0;
        return separationSec - P61_LEAD_SEC - turnSec - PLATFORM_TORQUE_MARGIN_SEC;
      }
      case "P61":
        return separationSec - P61_LEAD_SEC;
      case "P62":
        return separationSec - P62_LEAD_SEC;
      case "SEPARATE":
        return separationSec;
    }
  }

  /**
   * P40 has a burn whose time has not gone by, or somebody at the page is keying one in: P30 is
   * open, and either the whole PAD is in for a time that can still be meant, or a key was just
   * pressed.
   */
  private isBurnInHand(): boolean {
    const { computer, nowSec } = this.burnDeck;
    const burn = computer.readPendingBurn();
    if (!burn) return false;
    const isAhead = burn.tIgnSec !== null && nowSec < burn.tIgnSec + BURN_WATCH_SEC;
    if (burn.armed) return isAhead;
    if (isAhead && this.operationMode === "MANUAL" && burn.tIgnSec! <= this.latestBurnSec()) {
      return true;
    }
    return this.isHandWorkRecent();
  }

  /** The next thing the flight cannot put off. A later ignition left in P30 holds nothing up. */
  private latestBurnSec(): number {
    if (this.activeLeg === "RETURN") {
      if (this.returnMode !== "TRANSEARTH_COAST" && this.returnMode !== "MCC_RETURN_BURN") {
        return this.returnTimeSec + LUNAR_REVOLUTION_SEC;
      }
      const entrySec = this.crewPads.entryPad()?.tEntryInterfaceSec;
      return entrySec ?? this.returnPredEi?.entryTimeSec ?? FLIGHT_PLAN.entryInterfaceSec;
    }
    if (this.lmOrbit) {
      const pdiSec = this.crewPads.descent?.tIgnSec ?? this.pdiEstimatedTimeSec;
      const doiEndSec = this.doiFlown ? null : this.doiPlan?.perilune?.tSec;
      return pdiSec ?? doiEndSec ?? this.lmOrbitalTimeSec + LUNAR_REVOLUTION_SEC;
    }
    if (this.cislunarMode === "CIRCULAR_ORBIT" && this.doiPlan) {
      return this.doiPlan.tIgnSec - FLIGHT_PLAN.undockBeforeDoiSec;
    }
    if (this.cislunarMode !== "AGC_TLI_TDE_COAST" && this.cislunarMode !== "LOI1_AGC") {
      return this.cislunarStep.state.missionTimeSec + LUNAR_REVOLUTION_SEC;
    }
    // LOI-1 itself may be keyed late, while the ship is still passing the Moon.
    const loiSec = this.coastBurnTimeSec("LOI1");
    return this.coastBurns.includes("LOI1") ? loiSec : loiSec + HAND_KEYED_EARLY_SEC;
  }

  /** In MANUAL, a key was just pressed or the platform has just been turned. */
  private isHandWorkRecent(): boolean {
    if (this.operationMode !== "MANUAL") return false;
    const lastKeySec = this.lastKeypress?.missionTimeSec ?? -Infinity;
    const lastSec = Math.max(lastKeySec, this.platformLastTurningSec);
    return this.burnDeck.nowSec < lastSec + HAND_WORK_SEC;
  }

  private workReturnBurns(): void {
    if (this.cislunarComputer.isTorquingPlatform())
      this.platformLastTurningSec = this.returnTimeSec;
    if (this.keyedBurn) {
      const { pad, lit } = this.keyedBurn;
      if (lit || this.returnSpsIgnited) return;
      if (this.returnTimeSec < pad.tIgnSec + BURN_WATCH_SEC) return;
      // Somebody may have keyed a later time since: P40 is still waiting for it.
      if (this.isBurnInHand()) return;
      this.keyedBurn = null;
      this.reportBurnNotFlown(pad.burn);
      this.burnLeftUndone = pad.burn === "TEI" ? "TEI" : "MCC5";
      if (pad.burn === "TEI") this.returnMode = "LM_JETTISON";
      else this.finishReturnMidcourse(false);
      return;
    }
    if (this.returnSpsIgnited) return;
    const due = this.coastBurns[0];
    const isDueNow = due === "MCC5" || due === "TEI";
    if (this.operationMode === "AUTO" && isDueNow && this.crewPads.pad(due)) {
      // Back from MANUAL with the time gone, the crew leaves the burn unless P40 already has it.
      const lateSec = this.returnTimeSec - this.coastBurnTimeSec(due);
      if (lateSec > 0) {
        if (!this.isBurnInHand()) this.dropReturnBurn(due);
        return;
      }
    }
    // In MANUAL the person at the page keys the burn in.
    if (this.operationMode === "AUTO" && (this.returnLmJettisoned || !this.returnCompanion)) {
      this.workNextCoastBurn();
    }
    if (
      this.operationMode === "MANUAL" &&
      isDueNow &&
      this.returnTimeSec >= this.coastBurnTimeSec(due) + BURN_WATCH_SEC &&
      // Whatever the PAD said, the burn is not off while somebody is working on it.
      !this.isHandWorkRecent() &&
      !this.isBurnInHand()
    ) {
      this.dropReturnBurn(due);
    }
    if (this.operationMode === "AUTO") this.workEntryPreparation();
  }

  private dropReturnBurn(burn: "TEI" | "MCC5"): void {
    this.coastBurns.shift();
    this.burnLeftUndone = burn;
    if (burn === "TEI") this.reportBurnNotFlown(burn);
    else this.finishReturnMidcourse(false);
  }

  /** The crew has the ship back, and somebody else may have turned the platform. */
  private sightAgainBeforeEntry(): void {
    if (this.returnEntryStep === "PLATFORM" || this.returnEntryStep === "DONE") return;
    if (!this.crewPads.entryPad()) return;
    this.entryPlatformTurn = new PlatformTurn();
    this.entryPlatformTurns = 0;
  }

  /**
   * Sight on stars, turn the platform to the alignment in the entry PAD, and sight again.
   *
   * Besides the sextant the crew uses two things here that come straight from the simulator: the
   * ship's position, to choose stars the Earth does not hide, and its turn rate, to judge when it is
   * steady. A real crew had these from the window and the rate needles.
   */
  private workEntryPlatformTurn(turn: PlatformTurn, pad: EntryPad): void {
    const now = this.returnTimeSec;
    const { posEci, omegaBody } = this.returnCsm!;
    const isSteady = vecNorm(omegaBody) * RAD_TO_DEG < SIGHTING_RATE_LIMIT_DPS;
    const step = turn.step(now, isSteady, this.returnCrew.isTyping(now));
    if (step === "HOLD") {
      // From P61 on the CMC holds an attitude anyway
      if (this.returnEntryStep === "P61") {
        this.returnCrew.scheduleProcedure({
          id: "return-entry-hold",
          missionTimeSec: now,
          keys: SELECT_P00_KEYS,
        });
      }
    } else if (step === "FIRST_MARK") {
      const stars = chooseStars(posEci);
      this.entryFirstMark = { stars, mark: this.cislunarComputer.markStar(stars[0]) };
    } else if (step === "SECOND_MARK" && this.entryFirstMark) {
      const { stars, mark } = this.entryFirstMark;
      const alignment = alignmentFromMarks(stars, [mark, this.cislunarComputer.markStar(stars[1])]);
      if (alignment) this.useEntrySighting(turn, pad, stars, alignment);
    }
  }

  /** The sighting shows where the platform points: key the turn that is left, if any. */
  private useEntrySighting(
    turn: PlatformTurn,
    pad: EntryPad,
    stars: readonly [Star, Star],
    alignment: Mat3
  ): void {
    const now = this.returnTimeSec;
    const offDeg = alignmentErrorDeg(alignment, pad.alignment);
    const aligned = offDeg < ALIGNED_DEG;
    const inTrouble = this.entryPlatformTurns > 1;
    // A turn that never takes is sighted again and again: twice in the log is enough
    if (aligned || !inTrouble) {
      this.recordEvent(
        "PHASE",
        "info",
        "STAR SIGHTING",
        `${stars[0].name} and ${stars[1].name} in the sextant: the platform is ${offDeg.toFixed(2)}° from the alignment Mission Control wants for entry. The simulator makes the sighting and its working free of error.`
      );
    }
    if (aligned) {
      this.entryPlatformTurn = null;
      this.received.taskDone("TURN_PLATFORM"); // Perhaps not by the PAD's own angles
      return;
    }
    const wholeDeg = torqueToAlignment(alignment, pad.alignment);
    const torqueDeg = wholeDeg.map((deg) =>
      clamp(deg, -TORQUE_LIMIT_DEG, TORQUE_LIMIT_DEG)
    ) as unknown as Vec3;
    const isPart = wholeDeg.some((deg) => Math.abs(deg) > TORQUE_LIMIT_DEG);
    const turnSec = platformTurnSec(torqueDeg) + PLATFORM_KEYING_SEC;
    if (now + turnSec > pad.tSeparationSec) {
      this.entryPlatformTurn = null;
      this.recordEvent(
        "ALARM",
        "warn",
        "PLATFORM NOT ALIGNED FOR ENTRY",
        `It is ${offDeg.toFixed(1)}° off, and there is no time to turn it before separation. The CMC will have the capsule's attitude wrong by that much.`
      );
      return;
    }
    this.returnCrew.scheduleProcedure({
      id: "return-entry-platform",
      missionTimeSec: now,
      keys: platformTorqueKeys(torqueDeg),
    });
    turn.turnKeyed(now, turnSec);
    if (!isPart) this.entryPlatformTurns += 1;
    if (isPart || this.entryPlatformTurns === 1) {
      this.recordEvent(
        "PHASE",
        "info",
        "TURNING THE PLATFORM FOR ENTRY",
        "Its Y axis goes square to the trajectory, clear of gimbal lock at every bank angle."
      );
    } else if (this.entryPlatformTurns === 2) {
      this.recordEvent(
        "ALARM",
        "warn",
        "PLATFORM STILL NOT ALIGNED",
        `It is ${offDeg.toFixed(2)}° off after the turn. The crew keys what is left, as often as there is time for.`
      );
    }
  }

  /** The crew works through the entry PAD: turn the platform, `P61`, `P62`, separation. */
  private workEntryPreparation(): void {
    const entryPad = this.crewPads.entryPad();
    if (this.entryPlatformTurn && entryPad) {
      this.workEntryPlatformTurn(this.entryPlatformTurn, entryPad);
      // P61 waits for the platform, but the ship still has to turn before separation. If the crew
      // got it back late, P62 waits for a sighting, which its turn would spoil.
      const leadSec = this.entryPlatformTurn?.isFirstSighting ? P62_LATEST_LEAD_SEC : P62_LEAD_SEC;
      if (this.entryPlatformTurn && this.returnTimeSec < entryPad.tSeparationSec - leadSec) return;
    }
    const dueSec = this.nextEntryStepSec();
    if (dueSec === null || this.returnTimeSec < dueSec) return;
    const pad = this.crewPads.entryPad();
    const missionTimeSec = this.returnTimeSec;
    const schedule = (id: string, keys: readonly DskyKey[], action?: "SEPARATE_SM") =>
      this.returnCrew.scheduleProcedure({ id, missionTimeSec, keys, action });

    switch (this.returnEntryStep) {
      case "PLATFORM":
        this.returnEntryStep = "P61";
        if (!pad) {
          this.recordEvent(
            "ALARM",
            "warn",
            "NO ENTRY PAD",
            "No entry PAD reached the crew. They will separate at the flight-plan time."
          );
          return;
        }
        this.entryPlatformTurn = new PlatformTurn();
        return;
      case "P61":
        this.returnEntryStep = "P62";
        schedule(
          "return-p61-prep",
          pad ? entryPadKeys(pad) : REENTRY_MILESTONE_KEYS.P61_ENTRY_PREP
        );
        return;
      case "P62":
        this.returnEntryStep = "SEPARATE";
        this.returnMode = "SM_JETTISON";
        schedule("return-p62-smsep", REENTRY_MILESTONE_KEYS.P62_SM_SEP);
        this.recordEvent(
          "PHASE",
          "info",
          "PROGRAM 62 — CM/SM SEPARATION PREP",
          pad
            ? "The CMC turns the ship to the PAD's separation attitude."
            : "Without a PAD the CMC has no attitude to turn to."
        );
        return;
      case "SEPARATE":
        this.returnEntryStep = "DONE";
        if (this.entryPlatformTurn) {
          this.recordEvent(
            "ALARM",
            "warn",
            "PLATFORM NOT SEEN TO BE ALIGNED",
            "The crew had no steady star sighting in time to know where the platform points."
          );
        }
        schedule("return-cm-sm-sep", [], "SEPARATE_SM");
    }
  }

  /** The CM/SM SEP switches, thrown by the scripted crew or from the page. */
  private throwSeparationSwitch(by: CrewKeypress["by"]): void {
    if (this.activeLeg !== "RETURN" || this.returnSmJettisoned) return;
    const altitudeM = vecNorm(this.returnCsm!.posEci) - EARTH_RADIUS;
    const coasting = this.returnMode === "TRANSEARTH_COAST" || this.returnMode === "SM_JETTISON";
    if (!coasting || altitudeM > CAPSULE_MAX_ALTITUDE_M) {
      this.recordEvent(
        "ALARM",
        "warn",
        "CM/SM SEP SWITCHES GUARDED",
        `The capsule cannot last on its own yet: separate below ${CAPSULE_MAX_ALTITUDE_M / 1_000} km on the way in.`
      );
      return;
    }
    this.separateServiceModule(
      `${by === "CREW" ? "The crew" : "You"} threw the CM/SM SEP switches. ${this.describeEntryPilot()}`
    );
  }

  /** Who has the Command Module's jets now. */
  private entryPilot(): "HAND" | "CMC" | "UNGUIDED" {
    if (this.cislunarComputer.switches.controlMode === "MANUAL_DIRECT") return "HAND";
    return this.cislunarComputer.hasEntryState() ? "CMC" : "UNGUIDED";
  }

  private describeEntryPilot(): string {
    return {
      HAND: "You have the Command Module's jets on the hand controller: the CMC does not steer.",
      CMC: "The CMC flies the Command Module on its own jets.",
      UNGUIDED:
        "The CMC only stops the Command Module turning: it has no state vector to steer by.",
    }[this.entryPilot()];
  }

  /** Cut the modules apart. The capsule keeps the exact motion the ship had. */
  private separateServiceModule(detail: string): void {
    const csm = this.returnCsm!;
    this.returnSmJettisoned = true;
    this.received.actedOn("ENTRY_PAD");
    this.propTree.smJettisoned = true;
    this.returnSpsIgnited = false;
    this.returnSpsThrustN = 0;
    this.returnMode = "SM_JETTISON";
    this.returnEntryStep = "DONE";
    this.returnCoastElapsedSec = 0;

    this.reentryPhysics.resetFromExactEntryState(
      csm.posEci,
      csm.velEci,
      csm.attitude,
      csm.omegaBody,
      this.returnTimeSec,
      this.returnGetSec,
      this.returnCmRcsPropKg,
      0,
      this.perturbations
    );
    // The Service Module backs away on its own jets.
    const bodyZ = quatRotateVec(csm.attitude, [0, 0, 1]);
    const uRadE = vecNormalize(csm.posEci, [0, 0, 1]);
    const side = vecNormalize(vecCross(uRadE, bodyZ), LUNAR_EQUATOR_FRAME.basisZ);
    this.returnCompanion = {
      posEci: vecAddScaled(csm.posEci, bodyZ, -4.0),
      velEci: vecAdd(vecAddScaled(csm.velEci, bodyZ, -0.9), vecScale(side, 0.25)),
      attitude: csm.attitude,
      omegaBody: [0.04, 0.03, -0.02],
    };
    this.returnCompanionKind = "SM";
    this.cislunarComputer.setModulesSeparated(true);
    const { platform } = this.cislunarComputer.readEntryJets();
    this.followCapsule(this.reentryPhysics.step(0, { platform }));

    this.returnCrew.scheduleProcedure({
      id: "return-n64",
      missionTimeSec: this.returnTimeSec + 1.0,
      keys: REENTRY_MILESTONE_KEYS.ENTRY_N64_MONITOR,
    });
    this.triggerReturnCallout("SM_JETTISON", this.returnTimeSec, this.returnGetSec);
    this.recordEvent("STAGE", "success", "SM-107 SERVICE MODULE JETTISONED", detail);
  }

  private followCapsule(result: CmReentryStepResult): void {
    this.reentryStep = result;
    this.returnTimeSec = result.state.missionTimeSec;
    this.returnGetSec = result.state.getSec;
    this.returnCmRcsPropKg = result.reentry.cmRcsPropellantKg;
    const { positionEciM, velocityEciMps, attitudeEci } = this.reentryPhysics.getInertialState();
    this.returnCsm = {
      posEci: positionEciM,
      velEci: velocityEciMps,
      attitude: attitudeEci,
      omegaBody: result.state.angularVelocityBodyRadPerSec,
    };
  }

  /** One tick of the capsule, from separation to the water. Only the CMC's channels fire jets. */
  private stepCapsuleTick(dtSec: number): number {
    const tBefore = this.returnTimeSec;
    const result = this.reentryPhysics.step(dtSec, this.cislunarComputer.readEntryJets());
    this.followCapsule(result);
    this.stepReturnCompanion(tBefore, dtSec);
    this.returnCoastElapsedSec += dtSec;

    this.cislunarComputer.pushEntrySensors(result.state.imu, result.pipaDeltaPulses);
    const mctsAdvanced = this.advanceFixedAgcTick(dtSec);
    this.cislunarComputer.syncDisplayAlarms();
    this.cislunarComputer.recordTelemetry(mctsAdvanced);
    this.eventRecorder.recordPosition(
      this.returnMode === "ATMOSPHERIC_ENTRY" ? result.state.positionEnuM : this.returnCsm!.posEci
    );
    this.noteEntryProgram();
    return mctsAdvanced;
  }

  /** Log each program the CMC goes on to, and call up `N67` for the final phase. */
  private noteEntryProgram(): void {
    const { progId } = this.cislunarComputer.readProgramState();
    if (progId === this.returnEntryProgId) return;
    this.returnEntryProgId = progId;
    const meaning: Readonly<Record<number, readonly [noticed: string, does: string]>> = {
      63: ["Entry preparation.", "The CMC turns the heat shield into the flight path."],
      64: ["The CMC felt 0.05 g.", "It holds lift up through the pull-out."],
      65: ["The capsule has pulled out.", "The CMC steers for the range the ship needs."],
      67: ["Final phase.", "The CMC flies down its reference trajectory."],
    };
    if (!(progId in meaning)) return;
    const [noticed, does] = meaning[progId];
    const detail = this.entryPilot() === "CMC" ? does : this.describeEntryPilot();
    this.recordEvent("PHASE", "info", `CMC PROGRAM ${progId}`, `${noticed} ${detail}`);
    if (progId === 67) {
      this.returnCrew.scheduleProcedure({
        id: "return-n67",
        missionTimeSec: this.returnTimeSec + 1.0,
        keys: REENTRY_MILESTONE_KEYS.FINAL_N67_MONITOR,
      });
    }
  }

  /**
   * At 400,000 ft the display goes over from inertial axes to the recovery frame at the ship. The
   * capsule, its computer and its clock carry on untouched.
   */
  private performHandoffEntryInterface(): void {
    const { state, reentry } = this.reentryStep!;
    this.returnCompanion = null;
    this.returnCompanionKind = null;
    this.returnMode = "ATMOSPHERIC_ENTRY";
    this.returnCoastElapsedSec = 0;
    this.handoffCount += 1;
    this.timeScale = clamp(this.timeScale, 0.1, RETURN_ENTRY_STAGE.maxTimeScale);
    this.returnCachedArc = predictReturnEntryArc(state.positionEnuM, false);
    this.eventRecorder.resetHistoryOnly(state.positionEnuM);

    this.triggerReturnCallout("ENTRY_INTERFACE", this.returnTimeSec, this.returnGetSec);
    this.recordEvent(
      "STAGE",
      "success",
      "HANDOFF — EARTH ENTRY INTERFACE (400,000 FT)",
      `ECI -> Pacific Recovery ENU at alt ${(reentry.earthAltitudeM / 1_000).toFixed(2)} km, speed ${Math.round(reentry.earthSpeedMps)} m/s, FPA ${reentry.flightPathAngleDeg.toFixed(2)} deg. ${this.describeEntryPilot()}`
    );
  }

  private stepReturnEntryTick(dtSec: number): number {
    this.workReturnCrew();
    const mctsAdvanced = this.stepCapsuleTick(dtSec);
    const res = this.reentryStep!;

    // 1. Refresh predicted atmospheric entry arc periodically
    this.returnPredictAccumSec += dtSec;
    if (this.returnPredictAccumSec >= 2.0 - 1e-9) {
      this.returnPredictAccumSec = 0;
      this.returnCachedArc = predictReturnEntryArc(
        res.state.positionEnuM,
        res.reentry.splashedDown
      );
    }

    // 2. Report what happens to the capsule
    if (res.reentry.commBlackout && !this.returnSawBlackout) {
      this.returnSawBlackout = true;
      this.triggerReturnCallout("ENTRY_BLACKOUT", res.state.missionTimeSec, res.state.getSec);
      this.recordEvent(
        "PHASE",
        "warn",
        "S-BAND COMMUNICATIONS BLACKOUT",
        `Ionized plasma sheath exceeding ${CM_REENTRY_SPEC.blackoutHeatFluxThresholdWcm2} W/cm^2. No radio contact.`
      );
    }

    if (!res.reentry.commBlackout && this.returnSawBlackout && !this.returnBlackoutExitLogged) {
      this.returnBlackoutExitLogged = true;
      this.triggerReturnCallout("BLACKOUT_EXIT", res.state.missionTimeSec, res.state.getSec);
      this.recordEvent(
        "PHASE",
        "success",
        "AOS — COMMUNICATIONS BLACKOUT EXIT",
        `Signal restored! Peak G ${res.reentry.peakGLoad.toFixed(2)} G, range to USS Hornet ${(res.reentry.rangeToHornetM / 1_000).toFixed(1)} km.`
      );
    }

    if (res.reentry.drogueDeployed && !this.returnDrogueLogged) {
      this.returnDrogueLogged = true;
      this.triggerReturnCallout("DROGUE_DEPLOY", res.state.missionTimeSec, res.state.getSec);
      this.recordEvent(
        "STAGE",
        "success",
        "DROGUE PARACHUTES DEPLOYED (24,000 FT)",
        `Two 5.0 m conical ribbon drogues deployed at alt ${Math.round(res.reentry.earthAltitudeM)} m, speed ${Math.round(res.reentry.earthSpeedMps)} m/s.`
      );
    }

    if (res.reentry.mainChutesDeployed && !this.returnMainChutesLogged) {
      this.returnMainChutesLogged = true;
      this.triggerReturnCallout("MAIN_CHUTES", res.state.missionTimeSec, res.state.getSec);
      this.recordEvent(
        "STAGE",
        "success",
        "MAIN RINGSAIL PARACHUTES DEPLOYED (10,000 FT)",
        `Three 25.4 m orange-and-white Ringsail main parachutes deployed at alt ${Math.round(res.reentry.earthAltitudeM)} m.`
      );
    }

    if (res.reentry.splashedDown && !this.returnSplashdownLogged) {
      this.returnSplashdownLogged = true;
      this.triggerReturnCallout("SPLASHDOWN", res.state.missionTimeSec, res.state.getSec);
      const missM = res.reentry.rangeToHornetM;
      const onTarget = missM <= RECOVERY_ZONE_RADIUS_M;
      this.recordEvent(
        "CONTACT",
        onTarget ? "success" : "warn",
        onTarget
          ? "SPLASHDOWN — USS HORNET RECOVERY ZONE"
          : `SPLASHDOWN — ${Math.round(missM / 1_000)} KM FROM USS HORNET`,
        `Water contact at ${(res.reentry.splashdownSpeedMps ?? 0).toFixed(2)} m/s, ${(missM / 1_000).toFixed(1)} km from the ship, peak ${res.reentry.peakGLoad.toFixed(2)} G, AVCOAT ablated ${res.reentry.avcoatAblatedKg.toFixed(1)} kg.`
      );
    }

    return mctsAdvanced;
  }

  private triggerReturnCallout(
    id: ReentryMilestoneCalloutId,
    missionTimeSec: number,
    getSec: number
  ): void {
    this.returnActiveCallout = buildReentryCrewCallout(id, missionTimeSec, getSec);
  }

  private getEffectiveReturnPhase(): ReentryPhase {
    if (this.returnMode === "ATMOSPHERIC_ENTRY" && this.reentryStep) {
      return this.reentryStep.phase;
    }
    switch (this.returnMode) {
      case "LM_JETTISON":
        return "LM_JETTISON";
      case "TEI_BURN":
        return "TEI_BURN";
      case "TRANSEARTH_COAST":
        return "TRANSEARTH_COAST";
      case "MCC_RETURN_BURN":
        return "MCC_RETURN_BURN";
      case "SM_JETTISON":
        return "SM_JETTISON";
      default:
        return "ENTRY_INTERFACE";
    }
  }

  private estimateReturnNextEventEtaSec(): number | null {
    const sinceNow = (tSec: number) => Math.max(0, tSec - this.returnTimeSec);
    if (!this.returnSmJettisoned && !this.returnSpsIgnited && this.isBurnInHand()) {
      // While it is being keyed the CMC has to keep up with the keys.
      const { tIgnSec, armed } = this.cislunarComputer.readPendingBurn()!;
      const keying = !armed && this.isHandWorkRecent();
      return tIgnSec === null || keying ? PLATFORM_WATCH_SEC : sinceNow(tIgnSec);
    }
    const burning = this.returnMode === "TEI_BURN" || this.returnMode === "MCC_RETURN_BURN";
    if (burning || this.returnSpsIgnited) {
      if (!this.returnSpsIgnited && this.keyedBurn && !this.keyedBurn.lit)
        return sinceNow(this.keyedBurn.pad.tIgnSec);
      const { state, cislunar } = this.cislunarStep;
      return (cislunar.vgoMps * state.mass.totalMassKg) / CSM_SPEC.spsThrustVacN;
    }
    if (this.returnMode === "LM_JETTISON" || this.returnMode === "TRANSEARTH_COAST") {
      if (this.isTurningPlatform()) return PLATFORM_WATCH_SEC;
      const crewStartSec = this.nextCrewStartSec();
      // Counted to ignition, which keeps automatic warp up until the crew starts keying.
      if (crewStartSec !== null) return sinceNow(crewStartSec + PAD_ENTRY_LEAD_SEC);
      const entryStepSec = this.nextEntryStepSec();
      if (entryStepSec !== null) return sinceNow(entryStepSec);
      if (this.returnMode !== "LM_JETTISON") return null;
      return this.isHandWorkRecent() ? PLATFORM_WATCH_SEC : NOTHING_DUE_SEC;
    }
    if (this.returnMode === "SM_JETTISON") {
      if (!this.returnSmJettisoned) {
        const separationSec = this.nextEntryStepSec();
        return separationSec === null ? null : sinceNow(separationSec);
      }
      if (this.returnPredEi && this.returnPredEi.entryTimeSec !== null) {
        return Math.max(0, this.returnPredEi.entryTimeSec - this.returnTimeSec);
      }
      return null;
    }
    return null;
  }

  private buildReturnEciVehicleState(): VehicleState6Dof {
    const csm = this.returnCsm!;
    const rE = vecNorm(csm.posEci);
    const vE = vecNorm(csm.velEci);
    const radialSpeedE = rE > 1 ? vecDot(csm.posEci, csm.velEci) / rE : 0;
    const horizSpeedE = Math.sqrt(Math.max(0, vE * vE - radialSpeedE * radialSpeedE));
    if (this.returnSmJettisoned && this.reentryStep) {
      const altitudeM = Math.max(0, rE - EARTH_RADIUS);
      return {
        ...this.reentryStep.state,
        positionEnuM: csm.posEci,
        velocityEnuMps: csm.velEci,
        attitude: quatNormalize(csm.attitude),
        eulerAnglesRad: quatToEulerZYX(csm.attitude),
        altitudeM,
        verticalSpeedMps: radialSpeedE,
        horizontalSpeedMps: horizSpeedE,
        slantRangeToTargetM: altitudeM,
        downrangeToTargetM: altitudeM,
        crossrangeToTargetM: 0,
      };
    }
    const dryMassKg = computeSoloCsmDryMassKg(this.propTree.smRcsPropKg);
    const totalMassKg = dryMassKg + this.propTree.spsPropKg;
    const cdu = computeCduGimbalAngles(csm.attitude);
    const baseJets = createInitialSmRcsJets("CSM_FREE_TDE");
    const hasRcsProp = this.propTree.smRcsPropKg > 1e-6;
    const ch5 = this.cislunarComputer.cpu.getChannel(AgcChannelIds.CHAN_PYJETS);
    const ch6 = this.cislunarComputer.cpu.getChannel(AgcChannelIds.CHAN_ROLLJETS);
    const rcsJets: RcsJetState[] = baseJets.map((jet) => {
      const chWord = jet.channel === AgcChannelIds.CHAN_ROLLJETS ? ch6 : ch5;
      const firing = hasRcsProp && (chWord & jet.bitMask) !== 0;
      return {
        ...jet,
        firing,
        thrustN: firing ? CSM_SPEC.smRcsJetThrustN : 0,
        dutyCycle: firing ? 1 : 0,
      };
    });

    return {
      missionTimeSec: this.returnTimeSec,
      getSec: this.returnGetSec,
      positionEnuM: csm.posEci,
      velocityEnuMps: csm.velEci,
      accelerationEnuMps2: ZERO_VEC3,
      attitude: quatNormalize(csm.attitude),
      angularVelocityBodyRadPerSec: csm.omegaBody,
      eulerAnglesRad: quatToEulerZYX(csm.attitude),
      altitudeM: Math.max(0, rE - EARTH_RADIUS),
      terrainElevationM: 0,
      verticalSpeedMps: radialSpeedE,
      horizontalSpeedMps: horizSpeedE,
      slantRangeToTargetM: Math.max(0, rE - EARTH_RADIUS),
      downrangeToTargetM: Math.max(0, rE - EARTH_RADIUS),
      crossrangeToTargetM: 0,
      mass: {
        dryMassKg,
        totalMassKg,
        cgBodyM: [0, 0, 5.0],
        inertiaDiagKgM2: [35_000, 35_000, 18_000],
        inertiaProductsKgM2: ZERO_VEC3,
      },
      propellant: {
        dpsFuelKg: 0,
        dpsOxidizerKg: 0,
        dpsPropellantTotalKg: 0,
        dpsPropellantInitialKg: 0,
        dpsPropellantPct: 0,
        hoverSecondsRemaining: 0,
        rcsPropellantKg: this.propTree.smRcsPropKg,
        rcsPropellantInitialKg: CSM_SPEC.smRcsPropellantInitialKg,
        sloshAngleRad: [0, 0],
        lowLevelLight: false,
      },
      dps: IDLE_DPS_STATE,
      rcsJets,
      legs: [],
      imu: {
        gimbalAnglesRad: cdu.gimbalAnglesRad,
        gimbalLockWarning: cdu.gimbalLockWarning,
        sensedAccelBodyMps2: ZERO_VEC3,
        pipaVelocityAccumMps: ZERO_VEC3,
        pipaPulsesTotal: ZERO_VEC3,
        bodyRatesRadPerSec: csm.omegaBody,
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
    };
  }

  private buildReturnEciCislunarTelemetry(): CislunarTelemetry {
    const csm = this.returnCsm!;
    const moon = getMoonStateEci(this.returnTimeSec);
    const rE = vecNorm(csm.posEci);
    const vE = vecNorm(csm.velEci);
    const relMoonPos = vecSub(csm.posEci, moon.positionEciM);
    const relMoonVel = vecSub(csm.velEci, moon.velocityEciMps);
    const moonDistM = vecNorm(relMoonPos);
    const dominantBody: CelestialBodyId = moonDistM < LUNAR_SOI_RADIUS_M ? "MOON" : "EARTH";

    const flown = this.returnSmJettisoned ? null : this.cislunarStep.cislunar;

    return {
      stackConfig: "CSM_FREE_TDE",
      activeEngine: this.returnSpsIgnited ? "SPS" : "NONE",
      engineIgnited: this.returnSpsIgnited,
      engineThrustN: this.returnSpsThrustN,
      engineIspSec: this.returnSpsIgnited ? CSM_SPEC.spsIspVacSec : 0,
      gimbalPitchRad: flown?.gimbalPitchRad ?? 0,
      gimbalYawRad: flown?.gimbalYawRad ?? 0,
      s4bPropellantKg: 0,
      s4bPropellantInitialKg: SIVB_TLI_SPEC.initialPropellantKg,
      spsPropellantKg: this.returnSmJettisoned ? 0 : this.propTree.spsPropKg,
      spsPropellantInitialKg: CSM_SPEC.spsPropellantLoadedKg,
      smRcsPropellantKg: this.returnSmJettisoned ? 0 : this.propTree.smRcsPropKg,
      dominantBody,
      earthDistanceM: rE,
      earthAltitudeM: Math.max(0, rE - EARTH_RADIUS),
      earthSpeedMps: vE,
      moonPositionEciM: moon.positionEciM,
      moonVelocityEciMps: moon.velocityEciMps,
      moonDistanceM: moonDistM,
      moonAltitudeM: Math.max(0, moonDistM - MOON_RADIUS),
      moonRelativeSpeedMps: vecNorm(relMoonVel),
      lunarPeriluneAltM: null,
      timeToPeriluneSec: null,
      losBehindMoon: isOccultedByMoon(csm.posEci, moon.positionEciM),
      slaPanelsDeployed: true,
      lmDocked: false,
      dockingRangeM: this.returnCompanion
        ? vecDistance(csm.posEci, this.returnCompanion.posEci)
        : 0,
      dockingClosureMps: 0,
      vgoMps: flown?.vgoMps ?? 0,
      burnDurationSec: flown?.burnDurationSec ?? 0,
      ptcRollActive: flown?.ptcRollActive ?? false,
      coastIntegratorActive: this.timeScale > 16,
    };
  }

  /** The capsule's telemetry, with the bank angle the CMC is flying to. */
  private capsuleTelemetry(): ReentryTelemetry {
    const { reentry } = this.reentryStep!;
    const steering = !reentry.drogueDeployed;
    return {
      ...reentry,
      commandedBankAngleDeg: steering ? this.cislunarComputer.readCommandedBankDeg() : 0,
    };
  }

  private buildReturnEciReentryTelemetry(): ReentryTelemetry {
    const csm = this.returnCsm!;
    const rE = vecNorm(csm.posEci);
    const vE = vecNorm(csm.velEci);
    const fpaDeg =
      rE > 1 && vE > 1
        ? Math.asin(clamp(vecDot(csm.posEci, csm.velEci) / (rE * vE), -1, 1)) * RAD_TO_DEG
        : 0;
    if (this.returnSmJettisoned) {
      return {
        ...this.capsuleTelemetry(),
        earthSpeedMps: vE,
        flightPathAngleDeg: fpaDeg,
        predictedEntryPerigeeAltM: this.returnPredEi?.vacuumPerigeeAltM ?? null,
        predictedEntryGammaDeg: this.returnPredEi?.entryGammaDeg ?? null,
      };
    }
    const burning =
      this.returnMode === "TEI_BURN" ||
      this.returnMode === "MCC_RETURN_BURN" ||
      this.returnSpsIgnited;
    const teiVgoMps = burning
      ? this.cislunarStep.cislunar.vgoMps
      : this.returnMode === "LM_JETTISON" && this.returnTeiPlan
        ? this.returnTeiPlan.deltaVMps
        : 0;
    const teiBurnTimeRemSec =
      burning && this.returnSpsIgnited ? (this.estimateReturnNextEventEtaSec() ?? 0) : 0;

    return {
      lmJettisoned: this.returnLmJettisoned,
      smJettisoned: false,
      spsIgnited: this.returnSpsIgnited,
      spsThrustN: this.returnSpsThrustN,
      spsPropellantKg: this.propTree.spsPropKg,
      teiVgoMps,
      teiBurnTimeRemSec,
      earthDistanceM: rE,
      earthAltitudeM: Math.max(0, rE - EARTH_RADIUS),
      earthSpeedMps: vE,
      flightPathAngleDeg: fpaDeg,
      predictedEntryPerigeeAltM: this.returnPredEi?.vacuumPerigeeAltM ?? null,
      predictedEntryGammaDeg: this.returnPredEi?.entryGammaDeg ?? null,
      machNumber: 0,
      dynamicPressurePa: 0,
      gLoad: 0,
      peakGLoad: 0,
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
      rangeToHornetM: Math.max(0, rE - EARTH_RADIUS),
      cmRcsPropellantKg: this.returnCmRcsPropKg,
      cmRcsPropellantInitialKg: CM_REENTRY_SPEC.cmRcsPropellantKg,
    };
  }

  private buildReturnSnapshot(): ObservatorySnapshot {
    const isEntry = this.returnMode === "ATMOSPHERIC_ENTRY" && this.reentryStep !== null;
    const phase = this.getEffectiveReturnPhase();
    const vehicle = isEntry ? this.reentryStep!.state : this.buildReturnEciVehicleState();
    const reentry = isEntry ? this.capsuleTelemetry() : this.buildReturnEciReentryTelemetry();
    const cislunar = isEntry ? undefined : this.buildReturnEciCislunarTelemetry();

    const companionBodies: CompanionBodyState[] = [];
    if (!isEntry && this.returnCompanion) {
      if (this.returnCompanionKind === "LM_ASCENT") {
        companionBodies.push({
          id: "lm-ascent-jettisoned",
          label: "LM-5 ASCENT STAGE (JETTISONED)",
          vehicleModel: "LM_EAGLE_ASCENT",
          positionM: this.returnCompanion.posEci,
          velocityMps: this.returnCompanion.velEci,
          attitude: this.returnCompanion.attitude,
          docked: !this.returnLmJettisoned,
        });
      } else if (this.returnCompanionKind === "SM" && this.returnSmJettisoned) {
        companionBodies.push({
          id: "sm-jettisoned",
          label: "SM-107 SERVICE MODULE (JETTISONED)",
          vehicleModel: "CSM_COLUMBIA",
          positionM: this.returnCompanion.posEci,
          velocityMps: this.returnCompanion.velEci,
          attitude: this.returnCompanion.attitude,
          docked: false,
        });
      }
    }

    const klumpp = this.cislunarComputer.readReturnGuidance(vehicle, reentry, cislunar);
    const dap = this.cislunarComputer.readDap();
    const { controlMode, input } = this.cislunarComputer.switches;

    const rawBankErrDeg = reentry.commandedBankAngleDeg - reentry.bankAngleDeg;
    const wrappedBankErrDeg = ((((rawBankErrDeg + 180) % 360) + 360) % 360) - 180;
    const autoStick = isEntry
      ? {
          pitch: 0,
          roll: clamp(wrappedBankErrDeg / 45, -1, 1),
          yaw: 0,
        }
      : dapEquivalentStick(dap);

    const recentCallout =
      this.returnActiveCallout &&
      vehicle.missionTimeSec - this.returnActiveCallout.missionTimeSec <= 30
        ? this.returnActiveCallout
        : null;

    return {
      stage: this.stage,
      companionBodies,
      cislunar,
      reentry,
      mission: this.buildMissionContinuity(vehicle),
      simTimeSec: vehicle.missionTimeSec,
      paused: this.paused,
      timeScale: this.timeScale,
      autoTimeScale: this.autoTimeScale,
      phase,
      controlMode,
      perturbations: this.perturbations,
      vehicle,
      klumpp,
      dap,
      agc: this.cislunarComputer.readSnapshot(),
      crew: {
        operationMode: this.operationMode,
        stick:
          this.operationMode === "AUTO"
            ? autoStick
            : { pitch: input.pitchRateCmd, roll: input.rollRateCmd, yaw: input.yawRateCmd },
        lastKeypress: this.lastKeypress,
      },
      events: this.eventRecorder.getEvents(),
      activeCrewCallout: recentCallout,
      trajectoryHistoryEnuM: this.eventRecorder.getTrajectoryHistory(),
      predictedTrajectoryEnuM: this.returnCachedArc,
      perf: { ...this.perf },
    };
  }
}
