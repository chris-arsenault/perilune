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
  buildCislunarAttitude,
  CislunarPhysicsEngine,
  clamp,
  landingSitePlatform,
  LmOrbitPhysicsEngine,
  quatMul,
  CmReentryPhysicsEngine,
  computeCduGimbalAngles,
  computeCislunarGravityEci,
  computeEarthGravityEnu,
  computeLunarOrbitElements,
  computeSoloCsmDryMassKg,
  convertLaunchStateToCislunarInitial,
  convertLunarOrbitToLmInitial,
  createPresetInitialState,
  createInitialCmRcsJets,
  createInitialFullPropellantTree,
  createInitialSmRcsJets,
  createSaturnVPresetInitialCondition,
  getEarthAltitudeM,
  getMoonStateEci,
  GYRO_TORQUE_RATE_DPS,
  getTerrainMeta,
  isOccultedByMoon,
  LM5_APS_PROP_INITIAL_KG,
  LM5_DPS_FUEL_INITIAL_KG,
  LM5_DPS_OXIDIZER_INITIAL_KG,
  LM5_DRY_PLUS_ASCENT_KG,
  LM5_RCS_PROP_INITIAL_KG,
  LmPhysicsEngine,
  moonInertialToTranquilityEnu,
  predictEntryInterfaceEci,
  quatDerivative,
  quatNormalize,
  quatRotateVec,
  quatToEulerZYX,
  rk4CombineVec3,
  SaturnVPhysicsEngine,
  vecAdd,
  vecAddScaled,
  vecCross,
  vecDistance,
  vecDot,
  vecNorm,
  vecNormalize,
  vecScale,
  vecSub,
  type CislunarActuatorCommand,
  type CislunarStepResult,
  type CmReentryStepResult,
  type EntryInterfacePrediction,
  type SaturnVActuatorCommand,
  type SaturnVStepResult,
  LUNAR_EQUATOR_FRAME,
} from "../physics";
import {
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
  LUNAR_ASCENT_RENDEZVOUS_STAGE,
  LUNAR_SOI_RADIUS_M,
  MOON_INERTIAL_FRAME_DESCRIPTOR,
  MOON_RADIUS,
  POWERED_DESCENT_STAGE,
  RAD_TO_DEG,
  SATURN_V_STAGES,
  SIVB_TLI_SPEC,
  STANDARD_G0,
  TEI_REENTRY_SPLASHDOWN_STAGE,
  ZERO_VEC3,
  type AgcRomImage,
  type AscentScenarioPreset,
  type CelestialBodyId,
  type CislunarEngineId,
  type CislunarScenarioPreset,
  type CislunarStackConfig,
  type CislunarTelemetry,
  type CompanionBodyState,
  type CrewKeypress,
  type CrewSwitchId,
  type CrewTapeEvent,
  type GuidancePhase,
  type LaunchScenarioPreset,
  type LaunchVehicleTelemetry,
  type LvdcAuthority,
  type MissionContinuityTelemetry,
  type MissionEvent,
  type MissionLegId,
  type MissionStageDescriptor,
  type MutableFullVehiclePropellantTree,
  type ObservatorySnapshot,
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
  type GroundMessage,
  type ManeuverPad,
} from "../contracts";
import {
  APOLLO11_PROCEDURES,
  AutomatedCrew,
  maneuverPadKeys,
  platformTorqueKeys,
  PadBook,
  buildContinuousCrewCallout,
  buildReentryCrewCallout,
  CISLUNAR_PROCEDURES,
  CONTINUOUS_MILESTONE_KEYS,
  dapEquivalentStick,
  gimbalEquivalentStick,
  LAUNCH_PROCEDURES,
  REENTRY_MILESTONE_KEYS,
  SELECT_P66_KEYS,
  type ContinuousMilestoneCalloutId,
  type ReentryMilestoneCalloutId,
  ignitionTimeKeys,
  SELECT_P63_KEYS,
} from "../crew";
import { CISLUNAR_SUBPHASE } from "../fsw";
import {
  LVDC_ROLL_TORQUE_FULL_SCALE_NM,
  SaturnVLvdc,
  type LvdcLaunchSensors,
  type LvdcTliSensors,
} from "../lvdc";
import { predictTrajectory, withTargetRanges } from "./agcDownlink";
import { AscentLeg, IDLE_DPS_STATE, loadAscentCheckpoint, type AscentLegStart } from "./ascentLeg";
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
  columbiaSpsPropellantKg,
  FLIGHT_PLAN,
  flightPlanPad,
  lunarOrbitCheckpoint,
  MissionControl,
  returnCheckpoint,
  type TrackedPhase,
  type TrajectoryState,
} from "../mission-control";
import { RadioLink } from "../radio";
import { LuminaryLgcHarness } from "./computerHarness";
import { FlightRecorder } from "./flightRecorder";
import { LaunchComputerHarness } from "./launchComputerHarness";
import { MissionLog } from "./missionLog";
import { RendezvousRadarInterference } from "./rendezvousRadar";
import { computeContinuousAutoTimeScale } from "./timeWarp";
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
/** When the crew starts keying a PAD into the CMC, before ignition (s). */
const PAD_ENTRY_LEAD_SEC = 300;
/** Margin around torquing the platform, for the keys and for settling (s). */
const PLATFORM_TORQUE_MARGIN_SEC = 30;
/** How long before separating the Service Module the crew selects P61 (s). */
const ENTRY_PREP_LEAD_SEC = 300;
/** Event horizon while the platform turns in lunar orbit, which holds automatic warp at 8x (s). */
const PLATFORM_WATCH_SEC = 200;
/** How long the crew stays after cutoff, or waits for a late ignition, before moving on (s). */
const BURN_WATCH_SEC = 30;
/** Ignition time that never comes (s). */
const NEVER_SEC = 1e9;
/** Time allowed to turn the docked stack to a burn attitude (s). */
/** Largest gap between perilune and apolune in an orbit called circular (m). */
const CIRCULAR_ORBIT_SPREAD_M = 30_000;
/** Smallest correction worth lighting the SPS for (m/s). */
const MIN_SPS_BURN_MPS = 0.1;
/** The landing-site alignment Eagle's platform is given before undocking. */
const LM_PLATFORM = landingSitePlatform(FLIGHT_PLAN.landingSec);
/** S-IVB propellant left when the J-2 can no longer run (kg). */
const S4B_DEPLETED_KG = 30;
/** Farthest splashdown from the ship that still counts as on target (m). */
const RECOVERY_ZONE_RADIUS_M = 25_000;

/** Lead time before Earth Entry Interface at which `SM_JETTISON` begins (s; 4 min, ~2,000 km alt). */
const SM_JETTISON_BEFORE_EI_SEC = 240.0;

/** High-warp 3-body Transearth Coast substep ceiling (s). */
const RETURN_HIGH_WARP_DEEP_SUBSTEP_SEC = 30.0;

/** High-warp lunar-orbit coast substep before TEI (s). */
const RETURN_HIGH_WARP_ORBIT_SUBSTEP_SEC = 2.0;

/** Max CM-RCS rotational couple torque for manual stick authority during atmospheric entry (N*m). */
const CM_RCS_MANUAL_MAX_TORQUE_NM = 2 * CM_REENTRY_SPEC.cmRcsJetThrustN * 1.65;

/** Tick of the ascent leg (s). */
const ASCENT_TICK_SEC = 0.05;

/** Tranquility Base touchdown hold in `P68_LANDED` before seamless transition to Stage 4 `SURFACE_STAY` (s). */
const LANDED_HOLD_BEFORE_ASCENT_SEC = 15.0;

/** Settling duration in EARTH_ORBIT after SECO-1 before exact Handoff 1 into ECI EPO coast (s). */
const EPO_HANDOFF_SETTLE_SEC = 15.0;

/** High-warp coast substeps (s). */
const HIGH_WARP_TRANSLUNAR_SUBSTEP_SEC = 10.0;
const HIGH_WARP_ORBIT_SUBSTEP_SEC = 2.0;

/** Lead time before MCC-2 at which high-warp coast returns to 40 Hz ticks (s). */
const COAST_EXIT_BEFORE_CREW_SEC = 30;

/** Lead time before dynamic TLI ignition at which EPO coast hands off to 40 Hz pre-TLI countdown (s). */
const EPO_COAST_EXIT_BEFORE_TLI_SEC = 30.0;

/** Time needed to key in the DOI PAD (s). */
const DOI_PAD_ENTRY_SEC = 30.0;
/** Pause between the end of the uplink and the crew's first key for powered descent (s). */
const AFTER_UPLINK_SEC = 2.0;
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

type ReturnSubMode =
  | "LM_JETTISON"
  | "TEI_BURN"
  | "TRANSEARTH_COAST"
  | "MCC_RETURN_BURN"
  | "SM_JETTISON"
  | "ATMOSPHERIC_ENTRY";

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
  private readonly launchComputer = new LaunchComputerHarness();
  private readonly cislunarPhysics: CislunarPhysicsEngine;
  private readonly cislunarComputer = new CislunarComputerHarness();
  private readonly lmPhysics: LmPhysicsEngine;
  private readonly reentryPhysics: CmReentryPhysicsEngine;
  private readonly descentComputer = new LuminaryLgcHarness();
  private readonly lvdc = new SaturnVLvdc();
  private readonly rendezvousRadar = new RendezvousRadarInterference();

  // Scripted Apollo 11 crews for each leg
  private readonly launchCrew = new AutomatedCrew(LAUNCH_PROCEDURES);
  private readonly cislunarCrew = new AutomatedCrew(CISLUNAR_PROCEDURES);
  private readonly descentCrew = new AutomatedCrew(APOLLO11_PROCEDURES);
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
  /** Eagle's digital uplink, straight into the LGC. */
  private eagleUplink = new UplinkReceiver();
  /** When the crew has finished keying in the descent ignition time, once they have started. */
  private descentPadKeyedSec: number | null = null;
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
  /** The burn the crew has keyed in and is seeing through. */
  private keyedBurn: { readonly pad: ManeuverPad; lit: boolean; cutoffSec: number | null } | null =
    null;
  /** The burn the platform was last turned for. */
  private platformTurnedFor: BurnId | null = null;
  private mcc2DeltaVMps: number | null = null;
  private epoCoastElapsedSec = 0;
  private doiWindowSec: number | null = null;
  private lvdcSeco2HandedOff = false;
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

  // Free-flying LM-5 Eagle & CSM-107 Columbia state during LM_UNDOCKING / DOI / DESCENT
  private lmOrbit: LmOrbitPhysicsEngine | null = null;
  private csmOrbital: FreeBodyEciState | null = null;
  private gearDeployElapsedSec = 0;
  private gearLockedLogged = false;
  private doiBurnDurationSec = 0;
  private doiMissed = false;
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
  private ascentLeg: AscentLeg | null = null;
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
  private returnEntryPrepKeyed = false;
  private returnMccDeltaVMps: number | null = null;
  private returnPredEi: EntryInterfacePrediction | null = null;
  private returnCmRcsPropKg = CM_REENTRY_SPEC.cmRcsPropellantKg;
  private returnCoastElapsedSec = 0;
  private returnCoastAgcAccumSec = 0;
  private returnPredictAccumSec = 0;
  private returnCachedArc: readonly Vec3[] = [];
  private returnActiveCallout: CrewTapeEvent | null = null;
  private returnP64Scheduled = false;
  private returnP67Scheduled = false;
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

  private isAscentInMciOrbit(): boolean {
    return this.ascentLeg?.inOrbit ?? false;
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
    this.eagleUplink = new UplinkReceiver();
    this.descentPadKeyedSec = null;
    this.awaitingPdi = false;
    this.eagleInP63 = false;
    this.p63Ended = null;
    this.eagleAlarm = null;
  }

  /** Let Mission Control follow the flight, and hand the crew whatever has reached them. */
  private workGroundLoop(
    phase: TrackedPhase | null,
    state: TrajectoryState,
    burnMassKg: number,
    receiverEciM: Vec3 = state.posEciM
  ): void {
    if (phase) {
      const platform = this.cislunarComputer.readPlatform();
      this.missionControl.track(phase, state, burnMassKg, platform);
    }
    for (const { message, sentSec } of this.radio.receive(state.tSec, receiverEciM)) {
      this.crewPads.copy(message);
      if (message.kind === "LGC_UPLINK" || message.kind === "COLUMBIA_UPLINK") {
        this.eagleUplink.accept(message);
      }
      this.logGroundMessage(message, state.tSec - sentSec);
    }
  }

  private logGroundMessage(message: GroundMessage, delaySec: number): void {
    const delay = `Received ${delaySec.toFixed(2)} s after transmission.`;
    if (message.kind === "MANEUVER_PAD") {
      const name = BURN_NAMES[message.burn];
      this.recordEvent(
        message.onTarget ? "PHASE" : "ALARM",
        message.onTarget ? "info" : "warn",
        message.onTarget ? `${name} PAD RECEIVED` : `${name} PAD RECEIVED — OFF TARGET`,
        `Ignition ${formatGet(message.tIgnSec)}, ${message.deltaVMps.toFixed(1)} m/s${message.onTarget ? "" : ", the best burn found, does not reach its target"}. Roll, pitch, yaw ${message.gimbalDeg.map((deg) => deg.toFixed(2)).join(", ")}°${message.gyroTorqueDeg ? `, after torquing the platform ${message.gyroTorqueDeg.map((deg) => deg.toFixed(3)).join(", ")}°` : ""}. ${delay}`
      );
    } else if (message.kind === "NO_BURN") {
      this.recordEvent(
        "ALARM",
        "warn",
        `NO ${BURN_NAMES[message.burn]} SOLUTION`,
        `Mission Control found no burn from this trajectory. ${delay}`
      );
    } else if (message.kind === "DESCENT_PAD") {
      this.recordEvent(
        "PHASE",
        "info",
        "PDI PAD RECEIVED",
        `Select P63 at ${formatGet(message.selectP63Sec)}, ignition ${formatGet(message.tIgnSec)} at ${(message.altitudeM / 1000).toFixed(1)} km. ${delay}`
      );
    } else if (message.kind === "LGC_UPLINK") {
      this.recordEvent(
        "PHASE",
        "info",
        "LGC UPLINK — STATE VECTOR & LANDING SITE",
        `Mission Control is loading Eagle's computer: position and velocity at ${formatGet(message.stateVector.tSec)}, the landing site and a mass of ${Math.round(message.landingSite.lmMassKg)} kg. ${delay}`
      );
    } else if (message.kind === "ASCENT_PAD") {
      this.recordEvent(
        "PHASE",
        "info",
        "ASCENT PAD RECEIVED",
        `Liftoff ${formatGet(message.liftoffSec)}, insertion at ${message.horizontalMps.toFixed(1)} m/s across and ${message.radialMps.toFixed(1)} m/s up, CSI ${formatGet(message.csiSec)}, TPI ${formatGet(message.tpiSec)}. ${delay}`
      );
    } else if (message.kind === "NO_ASCENT") {
      this.recordEvent(
        "ALARM",
        "warn",
        "NO LIFTOFF TIME",
        `Mission Control found no liftoff in the next two revolutions that leads to a rendezvous with Columbia. ${delay}`
      );
    } else if (message.kind === "COLUMBIA_UPLINK") {
      const { progId } = this.descentComputer.readProgramState();
      this.recordEvent(
        progId === 0 ? "PHASE" : "ALARM",
        progId === 0 ? "info" : "warn",
        progId === 0 ? "LGC UPLINK — COLUMBIA'S STATE VECTOR" : "LGC UPLINK WILL BE REFUSED",
        `${progId === 0 ? "Mission Control is loading Eagle's computer with Columbia's" : `The LGC is in P${progId} and takes uplinks only in P00. Lost: Columbia's`} position and velocity at ${formatGet(message.stateVector.tSec)}. ${delay}`
      );
    } else if (message.kind === "NO_DESCENT") {
      this.giveUpDescent(
        `Mission Control: ${
          message.altitudeM === null
            ? "this orbit does not come over the landing site from the east."
            : `Eagle would be ${(message.altitudeM / 1000).toFixed(1)} km up where descent has to start, too high.`
        } ${delay}`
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
        this.cislunarComputer.readProgramState().phase === "TRANSLUNAR_COAST";
      this.workGroundLoop(coasting ? "TRANSLUNAR_COAST" : null, state, totalMassKg);
    }
  }

  /** Eagle on the descent orbit: ground support, then the crew's part in starting P63. */
  private eagleGroundLoop(lm: LmOrbitPhysicsEngine): void {
    const { missionTimeSec: tSec, positionEciM, velocityEciMps, mass } = lm.state;
    this.workGroundLoop(
      "DESCENT_ORBIT",
      { tSec, posEciM: positionEciM, velEciMps: velocityEciMps },
      mass.totalMassKg
    );
    const pad = this.crewPads.descent;
    if (!pad || this.eagleUplink.busy || this.descentPadKeyedSec !== null) return;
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
    const coasting = this.returnMode === "TRANSEARTH_COAST" && !this.returnMccCompleted;
    this.workGroundLoop(
      coasting ? "TRANSEARTH_COAST" : null,
      { tSec: this.returnTimeSec, posEciM: csm.posEci, velEciMps: csm.velEci },
      computeSoloCsmDryMassKg(this.propTree.smRcsPropKg) + this.propTree.spsPropKg
    );
  }

  /** Reset and load any Apollo 11 preset (continuous full mission or any mid-flight checkpoint). */
  public loadPreset(preset: SimScenarioPreset): ObservatorySnapshot {
    this.currentPreset = preset;
    this.resetTickAccumulators();
    this.handoffCount = 0;
    this.openMissionControl();
    this.cislunarComputer.resetPlatform();
    this.coastBurns = [];
    this.keyedBurn = null;
    this.platformTurnedFor = null;
    this.mcc2DeltaVMps = null;
    this.epoCoastElapsedSec = 0;
    this.doiWindowSec = null;
    this.lmOrbit = null;
    this.csmOrbital = null;
    this.doiBurnDurationSec = 0;
    this.doiMissed = false;
    this.pdiEstimatedTimeSec = null;
    this.hasLiveCsmCompanion = false;
    this.cachedCsmCompanionEnu = null;
    this.activeContinuousCallout = null;
    this.simTimeSincePredictSec = 0;
    this.coastAgcAccumSec = 0;
    this.landedStayElapsedSec = 0;
    this.ascentLeg = null;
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

        if (this.activeLeg === "ASCENT" && this.timeScale > 16) {
          const hSec = Math.min(remaining, HIGH_WARP_ORBIT_SUBSTEP_SEC);
          if (this.ascentLeg!.canCoast(this.operationMode)) {
            this.stepAscentCoast(hSec);
            remaining -= hSec;
            this.refreshAutoTimeScale();
            continue;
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
        while (this.tickResidualSec >= this.tickSec - 1e-12) {
          const tickSec = this.tickSec;
          this.tickResidualSec = Math.max(0, this.tickResidualSec - tickSec);
          const legBefore = this.activeLeg;
          const returnModeBefore = this.returnMode;
          totalMcts += this.stepClosedLoopTick(tickSec);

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

  /** The ascent leg divides its own ticks to follow the computer's outputs. */
  private get tickSec(): number {
    return this.activeLeg === "ASCENT" ? ASCENT_TICK_SEC : FIXED_TICK_SEC;
  }

  /** Build the complete immutable `ObservatorySnapshot` for the active leg. */
  public getSnapshot(): ObservatorySnapshot {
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
    if (this.activeLeg === "ASCENT" && this.ascentLeg) return this.ascentLeg.cockpit;
    return this.descentComputer;
  }

  protected getActiveVehicle(): VehicleState6Dof {
    if (this.activeLeg === "LAUNCH") return this.launchStep.state;
    if (this.activeLeg === "CISLUNAR") {
      if (this.lmOrbital) return this.buildLmOrbitalVehicleState();
      return this.cislunarStep.state;
    }
    if (this.activeLeg === "ASCENT") {
      return this.ascentLeg!.readVehicle();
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
    this.ascentLeg?.setPerturbations(this.perturbations);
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
      }
      if (!this.lmOrbital && this.cislunarStep.cislunar.stackConfig === "SIVB_STACK") {
        if (mode === "AUTO") {
          this.recordEvent(
            "PHASE",
            "info",
            "LVDC PRIMARY AUTHORITY",
            "S-IVB TLI steering authority returned to IBM Saturn V LVDC."
          );
        } else {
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
        this.ascentLeg!.resumeCrew();
      }
      return;
    }

    if (this.activeLeg === "RETURN") {
      if (mode === "AUTO") {
        this.returnCrew.resumeDynamic(t);
      }
      return;
    }

    if (mode === "AUTO") {
      this.descentCrew.takeOver(Math.max(0, t - this.pdiStartTimeSec));
    }
  }

  protected override handleStageCommand(cmd: StageSpecificCommand, by: CrewKeypress["by"]): void {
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

  protected override operateSwitch(id: CrewSwitchId): void {
    if (this.activeLeg === "ASCENT") this.ascentLeg!.operateSwitch(id);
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
      return;
    }

    if (this.activeLeg === "ASCENT") {
      this.timeScale = Math.min(
        this.ascentLeg!.autoTimeScale(this.operationMode),
        this.stage.maxTimeScale
      );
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

    this.lvdc.resetForLaunch(
      launchPreset,
      stepRes.state.positionEnuM,
      stepRes.state.velocityEnuMps,
      stepRes.launch.activeStage
    );
    this.launchCrew.takeOver(stepRes.state.missionTimeSec);

    const { progId } = this.launchComputer.resetWithUplink(
      launchPreset,
      stepRes.state,
      [0, 0, 0],
      stepRes.launch
    );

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

    this.crewPads.copy(flightPlanPad("TLI"));
    const tli = flightPlanPad("TLI");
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

    this.lvdc.resetForTli(
      cislunarPreset,
      stepRes.state.positionEnuM,
      stepRes.state.velocityEnuMps,
      tli.deltaVMps,
      {
        burnStartTimeSec: tli.tIgnSec,
        orbitalNormalEci: vecNormalize(
          vecCross(stepRes.state.positionEnuM, stepRes.state.velocityEnuMps)
        ),
        currentMissionTimeSec: stepRes.state.missionTimeSec,
      }
    );
    this.lvdcSeco2HandedOff = stepRes.cislunar.stackConfig !== "SIVB_STACK";
    this.cislunarCrew.resetDynamic(stepRes.state.missionTimeSec);
    if (cislunarPreset === "TLI_FULL") {
      this.cislunarCrew.scheduleProcedure({
        id: "cont-tli-prep-n40",
        missionTimeSec: stepRes.state.missionTimeSec + 1,
        keys: CONTINUOUS_MILESTONE_KEYS.EPO_TLI_PREP,
      });
    }

    const { progId, phase } = this.cislunarComputer.resetWithUplink(
      cislunarPreset,
      stepRes.state,
      [0, 0, 0],
      stepRes.cislunar,
      { tliVgMps: tli.deltaVMps }
    );

    this.cislunarMode = "AGC_TLI_TDE_COAST";
    this.coastBurns =
      stepRes.state.missionTimeSec < FLIGHT_PLAN.mcc2Sec ? ["MCC2", "LOI1"] : ["LOI1"];
    // Behind the Moon by now, with the PAD read up before contact was lost.
    if (cislunarPreset === "LOI_BURN") this.crewPads.copy(flightPlanPad("LOI1"));

    this.eventRecorder.reset(stepRes.state.positionEnuM);
    this.prevCislunarPhase = phase;
    this.prevCislunarIgnited = stepRes.cislunar.engineIgnited;
    this.prevCislunarEngine = stepRes.cislunar.engineIgnited
      ? stepRes.cislunar.activeEngine
      : "NONE";
    this.prevStackConfig = stepRes.cislunar.stackConfig;
    this.prevDominantBody = stepRes.cislunar.dominantBody;
    this.prevLosBehindMoon = stepRes.cislunar.losBehindMoon;

    this.recordEvent(
      "PHASE",
      "info",
      `Preset Loaded: ${cislunarPreset}`,
      `CMC ${this.cislunarComputer.rom.name} initialized in P${String(progId).padStart(2, "0")} (${stepRes.cislunar.stackConfig}) at T+${stepRes.state.missionTimeSec.toFixed(1)} s.`
    );
    if (cislunarPreset === "LOI_BURN") this.workNextCoastBurn();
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

    this.lvdc.resetForTli(
      "LOI_BURN",
      this.cislunarStep.state.positionEnuM,
      this.cislunarStep.state.velocityEnuMps,
      0
    );
    this.lvdcSeco2HandedOff = true;

    this.cislunarComputer.resetWithUplink(
      "LOI_BURN",
      this.cislunarStep.state,
      [0, 0, 0],
      this.cislunarStep.cislunar,
      {
        initialSubphaseOverride: CISLUNAR_SUBPHASE.LUNAR_ORBIT,
      }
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

    this.crewPads.copy(flightPlanPad("DOI"));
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
    // The ground sequencer holds the launch programs at their initial tick.
    // Advance the same clamped vehicle and IMU all the way to the T+0 start.
    if (this.launchStep.state.missionTimeSec < -1e-9) {
      this.launchStep = this.launchPhysics.step(dtSec);
      return 0;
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
    const curState = this.launchStep.state;
    const curLaunch = this.launchStep.launch;
    const lvdcSensors: LvdcLaunchSensors = {
      missionTimeSec: curState.missionTimeSec,
      activeStage: curLaunch.activeStage,
      stagePropellantKg: curLaunch.stagePropellantKg,
      stagePropellantPct: curLaunch.stagePropellantPct,
      attitude: curState.attitude,
      angularVelocityBodyRadPerSec: curState.angularVelocityBodyRadPerSec,
      sensedSpecificForceBodyMps2: curState.imu.sensedAccelBodyMps2,
      holdDownReleased: curLaunch.holdDownReleased,
      interstageAttached: curLaunch.interstageAttached,
      lesAttached: curLaunch.lesAttached,
      centerEngineCutoff: curLaunch.centerEngineCutoff,
      engineStopDiscrete: this.launchComputer.switches.input.engineStop,
    };
    const lvdcCmd = this.lvdc.stepLaunch(dtSec, lvdcSensors, authority);
    const lvdcSnap = this.lvdc.getSnapshot(authority);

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

    const tliPlan = this.crewPads.pad("TLI");
    const tliVgMps = tliPlan?.deltaVMps ?? 0;
    const tliIgnSec = tliPlan?.tIgnSec ?? NEVER_SEC;

    // Re-initialize IBM LVDC ST-124M in ECI for dynamic EPO coast -> TLI burn
    this.lvdc.resetForTli(
      "TLI_FULL",
      this.cislunarStep.state.positionEnuM,
      this.cislunarStep.state.velocityEnuMps,
      tliVgMps,
      {
        burnStartTimeSec: tliIgnSec,
        orbitalNormalEci: vecNormalize(
          vecCross(this.cislunarStep.state.positionEnuM, this.cislunarStep.state.velocityEnuMps)
        ),
        currentMissionTimeSec: this.cislunarStep.state.missionTimeSec,
      }
    );
    this.lvdcSeco2HandedOff = false;

    // Power-up / uplink COLOSSUS-249-CISLUNAR ONCE at Handoff 1 (zero mid-flight erasable writes!)
    this.cislunarComputer.resetSwitches(CISLUNAR_LOI_STAGE.defaultControlMode[this.operationMode]);
    const tToTli = Math.max(0, tliIgnSec - this.cislunarStep.state.missionTimeSec);
    this.cislunarComputer.resetWithUplink(
      "TLI_FULL",
      this.cislunarStep.state,
      [0, 0, 0],
      this.cislunarStep.cislunar,
      {
        tliVgMps: tliVgMps,
        epoCoastHold: true,
        countdownOverrideSec: tToTli,
      }
    );

    // Clear static standalone cislunar procedures and schedule dynamic continuous TLI procedure
    this.cislunarCrew.resetDynamic(this.cislunarStep.state.missionTimeSec);
    if (tliPlan) {
      this.cislunarCrew.scheduleProcedure({
        id: "cont-tli-prep-n40",
        missionTimeSec: Math.max(this.cislunarStep.state.missionTimeSec + 1, tliIgnSec - 8),
        keys: CONTINUOUS_MILESTONE_KEYS.EPO_TLI_PREP,
      });
    }

    this.handoffCount += 1;
    this.activeLeg = "CISLUNAR";
    this.cislunarMode = "EPO_COAST";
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

    // Preserve unified mission event log while resetting trajectory history to the new ECI frame
    this.eventRecorder.resetHistoryOnly(this.cislunarStep.state.positionEnuM);
    this.triggerContinuousCallout("EPO_COAST");
    this.recordEvent(
      "STAGE",
      "success",
      "HANDOFF 1 — EARTH PARKING ORBIT (ECI)",
      `Zero-reset KSC ENU -> ECI transform complete (${Math.round(this.propTree.s4bPropKg)} kg S-IVB fuel, ${tliPlan ? `TLI TIG at T+${Math.round(tliIgnSec)} s, Vgo ${tliVgMps.toFixed(1)} m/s` : "no TLI PAD aboard"}).`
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
    if (this.timeScale <= 16) return null;

    if (this.cislunarMode === "EPO_COAST" && this.tliPlan) {
      const tNow = this.cislunarStep.state.missionTimeSec;
      const dist = this.tliPlan.tIgnSec - EPO_COAST_EXIT_BEFORE_TLI_SEC - tNow;
      if (dist > 1e-6) {
        return {
          budgetSec: Math.min(remaining, dist),
          maxSubstepSec: HIGH_WARP_ORBIT_SUBSTEP_SEC,
        };
      }
      return null;
    }

    if (this.cislunarMode === "AGC_TLI_TDE_COAST") {
      const { phase } = this.cislunarComputer.readProgramState();
      if (phase !== "TRANSLUNAR_COAST") return null;

      const tNow = this.cislunarStep.state.missionTimeSec;
      if (this.keyedBurn || this.isTurningPlatform()) return null;
      const crewStartSec = this.nextCrewStartSec();
      const dist =
        crewStartSec === null ? remaining : crewStartSec - COAST_EXIT_BEFORE_CREW_SEC - tNow;
      if (dist <= 1e-6) return null;
      return {
        budgetSec: Math.min(remaining, dist),
        maxSubstepSec: HIGH_WARP_TRANSLUNAR_SUBSTEP_SEC,
      };
    }

    if (this.cislunarMode === "CIRCULAR_ORBIT" && !this.doiPlan) {
      // Coasting until the next PAD comes up.
      return { budgetSec: remaining, maxSubstepSec: HIGH_WARP_ORBIT_SUBSTEP_SEC };
    }

    if (this.cislunarMode === "LOI2_COAST") {
      if (this.isTurningPlatform()) return null;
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
    const ptcActive =
      !isEpo && !isLunarOrb && this.cislunarStep.cislunar.moonDistanceM > LUNAR_SOI_RADIUS_M;

    const result = this.cislunarPhysics.stepCoast(hSec, { ptcRollActive: ptcActive });
    this.cislunarStep = result;

    if (isEpo) {
      this.epoCoastElapsedSec += hSec;
      // Keep S-IVB stack oriented prograde during high-warp EPO coast (APS attitude hold)
      const qPrograde = buildCislunarAttitude(
        result.state.velocityEnuMps,
        LUNAR_EQUATOR_FRAME.basisZ
      );
      this.cislunarPhysics.setAttitude(qPrograde, ZERO_VEC3);
      this.cislunarStep = this.cislunarPhysics.getSnapshot(false);
      // Step independent LVDC ST-124M IMU during EPO coast (ZERO truth position/velocity!)
      this.lvdc.stepTli(
        hSec,
        {
          missionTimeSec: this.cislunarStep.state.missionTimeSec,
          stackConfig: this.cislunarStep.cislunar.stackConfig,
          s4bPropellantKg: this.cislunarStep.cislunar.s4bPropellantKg,
          attitude: this.cislunarStep.state.attitude,
          angularVelocityBodyRadPerSec: ZERO_VEC3,
          sensedSpecificForceBodyMps2: ZERO_VEC3,
          engineStopDiscrete: this.cislunarComputer.switches.input.engineStop,
        },
        this.getCislunarLvdcAuthority()
      );
    } else if (this.lvdc.getSnapshot("DETACHED").mode !== "DETACHED") {
      this.lvdc.stepTli(
        0,
        {
          missionTimeSec: result.state.missionTimeSec,
          stackConfig: result.cislunar.stackConfig,
          s4bPropellantKg: result.cislunar.s4bPropellantKg,
          attitude: result.state.attitude,
          angularVelocityBodyRadPerSec: result.state.angularVelocityBodyRadPerSec,
          sensedSpecificForceBodyMps2: result.state.imu.sensedAccelBodyMps2,
          engineStopDiscrete: this.cislunarComputer.switches.input.engineStop,
        },
        "DETACHED"
      );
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
      const epoCountdown =
        isEpo && this.tliPlan
          ? Math.max(0, this.tliPlan.tIgnSec - this.cislunarStep.state.missionTimeSec)
          : null;
      this.cislunarComputer.pushSensors(
        this.cislunarStep.state,
        [0, 0, 0],
        this.cislunarStep.cislunar,
        this.lvdcSeco2HandedOff,
        isEpo,
        epoCountdown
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
    }

    // 2. Dispatch active Cislunar sub-mode
    if (this.lmOrbit) return this.stepLmOrbitalTick(dtSec);

    // Standard 40 Hz closed-loop LVDC + COLOSSUS-249-CISLUNAR stepping
    const isEpoCoast = this.cislunarMode === "EPO_COAST";
    if (isEpoCoast) {
      this.epoCoastElapsedSec += dtSec;
    }
    if (isEpoCoast && this.tliPlan) {
      const tToTli = this.tliPlan.tIgnSec - this.cislunarStep.state.missionTimeSec;
      if (tToTli <= 10.0) {
        this.cislunarMode = "AGC_TLI_TDE_COAST";
        this.triggerContinuousCallout("TLI_GO");
        this.recordEvent(
          "PHASE",
          "info",
          "GO FOR TLI — 10-SECOND COUNTDOWN",
          `Dynamic TLI window reached (Vgo ${this.tliPlan.deltaVMps.toFixed(1)} m/s, ${Math.round(this.propTree.s4bPropKg)} kg S-IVB propellant).`
        );
      }
    }

    const authority = this.getCislunarLvdcAuthority();
    const curState = this.cislunarStep.state;
    const curCis = this.cislunarStep.cislunar;
    const tliSensors: LvdcTliSensors = {
      missionTimeSec: curState.missionTimeSec,
      stackConfig: curCis.stackConfig,
      s4bPropellantKg: curCis.s4bPropellantKg,
      attitude: curState.attitude,
      angularVelocityBodyRadPerSec: curState.angularVelocityBodyRadPerSec,
      sensedSpecificForceBodyMps2: curState.imu.sensedAccelBodyMps2,
      engineStopDiscrete: this.cislunarComputer.switches.input.engineStop,
    };
    const lvdcCmd = this.lvdc.stepTli(dtSec, tliSensors, authority);
    const lvdcSnap = this.lvdc.getSnapshot(authority);

    if (authority === "LVDC_PRIMARY" && lvdcCmd.seco2Complete) {
      this.lvdcSeco2HandedOff = true;
    }

    const agcActuator = this.cislunarComputer.readActuators();
    const agcPhase = this.cislunarComputer.readProgramState().phase;
    let actuatorCmd: CislunarActuatorCommand;

    if (authority === "LVDC_PRIMARY" && !this.lvdcSeco2HandedOff) {
      actuatorCmd = {
        engineId: lvdcCmd.engineId,
        ignited: lvdcCmd.ignited,
        gimbalPitchRad: lvdcCmd.gimbalPitchRad,
        gimbalYawRad: lvdcCmd.gimbalYawRad,
        rcsTorqueCmdBodyNm: lvdcCmd.rcsTorqueCmdBodyNm,
        rcsTranslationCmdBodyN: ZERO_VEC3,
        vgoMps: lvdcSnap.velocityToGoMps,
      };
    } else if (authority === "LVDC_PRIMARY" && this.lvdcSeco2HandedOff && agcPhase === "TLI_BURN") {
      actuatorCmd = {
        engineId: "NONE",
        ignited: false,
        gimbalPitchRad: 0,
        gimbalYawRad: 0,
        rcsTorqueCmdBodyNm: ZERO_VEC3,
        rcsTranslationCmdBodyN: ZERO_VEC3,
        vgoMps: 0,
      };
    } else {
      actuatorCmd = agcActuator;
    }

    const result = this.cislunarPhysics.step(dtSec, actuatorCmd);
    this.cislunarStep = result;
    this.syncPropTreeFromCislunar();

    this.simTimeSincePredictSec += dtSec;
    if (this.simTimeSincePredictSec >= ACTIVE_PREDICT_INTERVAL_SEC - 1e-9) {
      this.refreshCislunarPrediction(false);
    }

    const stillEpo = this.cislunarMode === "EPO_COAST";
    const epoCountdown =
      stillEpo && this.tliPlan
        ? Math.max(0, this.tliPlan.tIgnSec - result.state.missionTimeSec)
        : null;

    this.cislunarComputer.pushSensors(
      result.state,
      result.pipaDeltaPulses,
      result.cislunar,
      this.lvdcSeco2HandedOff,
      stillEpo,
      epoCountdown
    );
    const mctsAdvanced = this.advanceFixedAgcTick(dtSec);

    this.observeCislunar();
    this.cislunarComputer.recordTelemetry(mctsAdvanced);
    this.eventRecorder.recordPosition(result.state.positionEnuM);

    this.cislunarGroundLoop();
    // Check continuous state-machine transitions after AGC & physics step
    this.evaluateCislunarModeTransitions();

    return mctsAdvanced;
  }

  private evaluateCislunarModeTransitions(): void {
    const { phase } = this.cislunarComputer.readProgramState();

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
        ? torque.reduce((sum, deg) => sum + Math.abs(deg), 0) / GYRO_TORQUE_RATE_DPS +
          PLATFORM_TORQUE_MARGIN_SEC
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
        `TURNING THE PLATFORM FOR ${BURN_NAMES[burn]}`,
        "The burn attitude would be too near gimbal lock at the present alignment."
      );
      return;
    }

    this.coastBurns.shift();
    if (!pad) this.reportMissingPad(burn);
    if (!pad) {
      if (burn === "MCC5") this.finishReturnMidcourse(false);
      return;
    }
    if (pad.deltaVMps <= MIN_SPS_BURN_MPS) {
      if (burn === "LOI2") this.enterLunarParkingOrbit();
      if (burn === "MCC5") this.finishReturnMidcourse(false);
      return;
    }
    this.recordEvent(
      "PHASE",
      "info",
      `KEYING IN ${BURN_NAMES[burn]}`,
      `The crew is entering the ${BURN_NAMES[burn]} PAD. The CMC turns the ship, ignites and cuts off.`
    );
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
    } else {
      if (burn.lit || missionTimeSec < burn.pad.tIgnSec + BURN_WATCH_SEC) return;
      this.recordEvent(
        "ALARM",
        "warn",
        `${BURN_NAMES[id]} NOT FLOWN`,
        "The ignition time passed and the engine did not light."
      );
      this.cislunarMode = id === "LOI2" ? "LOI2_COAST" : "AGC_TLI_TDE_COAST";
    }
    this.keyedBurn = null;
  }

  private checkLunarCapture(): void {
    const { positionEnuM, velocityEnuMps, missionTimeSec } = this.cislunarStep.state;
    const orbit = computeLunarOrbitElements(positionEnuM, velocityEnuMps, missionTimeSec);
    if (!orbit.isClosedOrbit) {
      this.cislunarMode = "AGC_TLI_TDE_COAST";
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
    this.descentComputer.resetSwitches(CISLUNAR_LOI_STAGE.defaultControlMode[this.operationMode]);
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
    this.recordEvent(
      "PHASE",
      "info",
      "KEYING IN DOI",
      "The crew is entering the DOI PAD. The LGC turns Eagle, ignites and cuts off."
    );
  }

  /** See DOI through from ignition to cutoff, or give it up if the engine never lights. */
  private watchDoi(lm: LmOrbitPhysicsEngine, dtSec: number): void {
    const burn = this.keyedBurn;
    if (!burn) return;
    const { missionTimeSec, dps, positionEciM, velocityEciMps } = lm.state;
    if (dps.thrustN > 0) {
      this.doiBurnDurationSec += dtSec;
      if (burn.lit) return;
      burn.lit = true;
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
      this.recordEvent(
        "ALARM",
        "warn",
        "DOI NOT FLOWN",
        "The ignition time passed and the descent engine did not light. Eagle stays in orbit."
      );
      this.keyedBurn = null;
      this.cislunarMode = "LM_ORBIT";
      return;
    }

    this.keyedBurn = null;
    this.pdiEstimatedTimeSec = burn.pad.perilune?.tSec ?? missionTimeSec + 3_420;
    this.cislunarMode = "DOI_COAST_TO_PDI";
    this.refreshLmArc();
    const { periluneAltM } = computeLunarOrbitElements(
      positionEciM,
      velocityEciMps,
      missionTimeSec
    );
    const stopped = this.descentComputer.switches.input.engineStop;
    if (!stopped) this.triggerContinuousCallout("DOI_COAST");
    this.recordEvent(
      "PROP",
      stopped ? "warn" : "success",
      stopped ? "DOI ABORTED — ENGINE STOP" : "DOI CUTOFF — DESCENT TRANSFER ORBIT",
      `LGC P40 cut off after ${this.descentComputer.readOrbitBurn().gainedMps.toFixed(1)} m/s on its accelerometers. Perilune ${(periluneAltM / 1000).toFixed(2)} km, ${Math.round(this.propTree.lmDpsFuelKg + this.propTree.lmDpsOxKg)} kg of descent propellant left.`
    );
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
      this.recordEvent("ALARM", "warn", "P63 ENDED BEFORE IGNITION", this.p63Ended);
    }
    this.eagleInP63 = inP63;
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
    if (this.cislunarMode !== "DOI_COAST_TO_PDI") return;

    this.eagleGroundLoop(lm);
    if (lgc.inP63 || this.cislunarMode !== "DOI_COAST_TO_PDI") return;

    const pad = this.crewPads.descent;
    const lastChanceSec =
      (pad?.tIgnSec ?? this.pdiEstimatedTimeSec ?? missionTimeSec) + BURN_WATCH_SEC;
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
    if (inP63 || this.p63Ended === null || this.descentGivenUp) return;
    if (missionTimeSec < this.pdiStartTimeSec + BURN_WATCH_SEC) return;
    this.descentGivenUp = true;
    this.giveUpDescent(this.p63Ended);
  }

  private getCislunarLvdcAuthority(): LvdcAuthority {
    if (this.lmOrbital || this.cislunarStep.cislunar.stackConfig !== "SIVB_STACK") {
      return "DETACHED";
    }
    return this.operationMode === "AUTO" ? "LVDC_PRIMARY" : "CMC_BACKUP";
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
      const keyed = this.keyedBurn;
      if (keyed) keyed.lit = true;
      const label =
        c.activeEngine === "J2_TLI"
          ? "TLI IGNITION — S-IVB J-2"
          : `${keyed ? BURN_NAMES[keyed.pad.burn] : "SPS"} IGNITION — AJ10-137 SPS`;
      if (c.activeEngine === "J2_TLI") this.triggerContinuousCallout("TLI_IGNITION");
      else if (keyed?.pad.burn === "LOI1") this.triggerContinuousCallout("LOI1_IGNITION");
      else if (keyed?.pad.burn === "LOI2") this.triggerContinuousCallout("LOI2_BURN");
      this.recordEvent(
        "PROP",
        "success",
        label,
        `${c.activeEngine} ignited at T+${v.missionTimeSec.toFixed(1)} s (${(c.engineThrustN / 1000).toFixed(1)} kN thrust).`
      );
    } else if (c.engineIgnited) {
      this.prevCislunarEngine = c.activeEngine;
    } else if (!c.engineIgnited && this.prevCislunarIgnited) {
      if (this.prevCislunarEngine === "J2_TLI") {
        this.triggerContinuousCallout("TLI_SECO2");
        this.reportInjection();
      } else {
        const gainedMps = this.cislunarComputer.readAccumulatedDeltaVMps();
        const burn = this.keyedBurn?.pad.burn;
        if (this.keyedBurn) this.keyedBurn.cutoffSec = v.missionTimeSec;
        if (burn === "MCC2") this.mcc2DeltaVMps = gainedMps;
        if (burn === "LOI1") this.triggerContinuousCallout("LOI1_SECO");
        this.recordEvent(
          "PROP",
          "success",
          `${burn ? BURN_NAMES[burn] : "SPS"} CUTOFF`,
          `CMC P40 cut off after ${gainedMps.toFixed(1)} m/s on its accelerometers.`
        );
      }
      this.refreshCislunarPrediction(true);
      this.prevCislunarEngine = "NONE";
    }
    this.prevCislunarIgnited = c.engineIgnited;

    if (c.stackConfig !== this.prevStackConfig) {
      if (c.stackConfig === "CSM_FREE_TDE") {
        if (this.isDynamicContinuousCislunar) {
          this.triggerContinuousCallout("TDE_SEP");
          this.cislunarCrew.scheduleProcedure({
            id: "cont-tde-n62",
            missionTimeSec: v.missionTimeSec + 1.0,
            keys: CONTINUOUS_MILESTONE_KEYS.TDE_DOCKING,
          });
        }
        this.recordEvent(
          "STAGE",
          "info",
          "CSM SEPARATION & SLA DEPLOY",
          "4 SLA petal panels deployed; CSM Columbia pitching 180 deg for LM-5 Eagle extraction."
        );
      } else if (c.stackConfig === "CSM_LM_DOCKED") {
        if (this.isDynamicContinuousCislunar) {
          this.triggerContinuousCallout("TDE_DOCK");
        }
        this.recordEvent(
          "STAGE",
          "success",
          "LM-5 EAGLE HARD-DOCKED",
          "Capture latch confirmed; Columbia + Eagle extracting away from spent S-IVB-506."
        );
      }
      this.prevStackConfig = c.stackConfig;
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

    const phase = this.getEffectiveCislunarPhase();
    if (phase !== this.prevCislunarPhase) {
      if (phase === "TRANSLUNAR_COAST") {
        if (this.isDynamicContinuousCislunar) {
          this.triggerContinuousCallout("TRANSLUNAR_COAST");
        }
        this.recordEvent(
          "PHASE",
          "info",
          "TRANSLUNAR COAST (PTC ROLL)",
          "CMC Program P00 monitoring Translunar Coast in Passive Thermal Control."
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
        return this.cislunarComputer.readProgramState().phase;
    }
  }

  private estimateTimeToNextCislunarEventSec(): number | null {
    if (this.cislunarMode === "EPO_COAST" && this.tliPlan) {
      return Math.max(0, this.tliPlan.tIgnSec - this.cislunarStep.state.missionTimeSec);
    }
    if (this.cislunarMode === "AGC_TLI_TDE_COAST") {
      if (this.keyedBurn) return 0;
      if (this.isTurningPlatform()) return PAD_ENTRY_LEAD_SEC;
      const crewStartSec = this.nextCrewStartSec();
      return crewStartSec === null
        ? null
        : Math.max(0, crewStartSec + PAD_ENTRY_LEAD_SEC - this.cislunarStep.state.missionTimeSec);
    }
    if (this.cislunarMode === "LOI2_COAST") {
      return this.isTurningPlatform() ? PLATFORM_WATCH_SEC : this.estimateTimeToCrewStartSec();
    }
    if (this.cislunarMode === "CIRCULAR_ORBIT") {
      return this.estimateTimeToUndockingSec();
    }
    if (this.cislunarMode === "LM_UNDOCKING" && this.doiPlan && this.gearLockedLogged) {
      return this.doiPlan.tIgnSec - PAD_ENTRY_LEAD_SEC - this.lmOrbitalTimeSec;
    }
    if (this.cislunarMode === "DOI_BURN" && this.keyedBurn) {
      // Kept within the 8x band: the autopilot is flying.
      return clamp(this.keyedBurn.pad.tIgnSec - this.lmOrbitalTimeSec, 0, PLATFORM_WATCH_SEC);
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
    return null;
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
    const prevCount = this.descentLog.getEvents().length;
    this.descentLog.observe(program, this.lmVehicle);
    const allDescentEvents = this.descentLog.getEvents();
    for (let i = prevCount; i < allDescentEvents.length; i++) {
      const evt = allDescentEvents[i];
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
      ascentWindowSec: this.crewPads.ascent ? this.crewPads.ascent.liftoffSec + getOffset : null,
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
      lvdc: this.lvdc.getSnapshot(authority),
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
      lvdc: this.lvdc.getSnapshot(authority),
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
          this.operationMode === "AUTO"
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

  private initAscentPreset(preset: AscentScenarioPreset): void {
    this.activeLeg = "ASCENT";
    this.descentComputer.resetSwitches(
      LUNAR_ASCENT_RENDEZVOUS_STAGE.defaultControlMode[this.operationMode]
    );
    const checkpoint = ascentCheckpoint(preset);
    this.propTree = {
      s1cPropKg: 0,
      s2PropKg: 0,
      s4bPropKg: 0,
      spsPropKg: columbiaSpsPropellantKg(),
      smRcsPropKg: 520,
      lmDpsFuelKg: 0,
      lmDpsOxKg: 0,
      lmApsPropKg: checkpoint.apsPropellantKg,
      lmRcsPropKg: checkpoint.rcsPropellantKg,
      lmGearDeployFrac: 1.0,
      lmUndocked: true,
      lmStaged: checkpoint.eagle !== null,
    };
    // Read up before the checkpoint, except where the crew is still waiting for it
    if (preset !== "ASCENT_FULL") this.crewPads.copy(checkpoint.pad);
    const start = loadAscentCheckpoint(this.descentComputer, checkpoint);
    const leg = this.beginAscentLeg(start);
    this.eventRecorder.reset(leg.displayPositionM);
    const { progId } = this.descentComputer.readProgramState();
    this.recordEvent(
      "PHASE",
      "info",
      `Preset Loaded: ${preset}`,
      `The LGC is in P${String(progId).padStart(2, "0")} with what it would know by now written into its memory. ${Math.round(leg.apsPropellantKg)} kg of ascent propellant and ${Math.round(leg.rcsPropellantKg)} kg of RCS propellant aboard.`
    );
  }

  private beginAscentLeg(start: AscentLegStart): AscentLeg {
    const { spsPropKg, smRcsPropKg } = this.propTree;
    this.dockedHoldElapsedSec = 0;
    this.ascentLeg = new AscentLeg(start, {
      computer: this.descentComputer,
      uplink: this.eagleUplink,
      perturbations: () => this.perturbations,
      pad: () => this.crewPads.ascent,
      columbiaPropellant: { spsKg: spsPropKg, smRcsKg: smRcsPropKg },
      recordEvent: (kind, severity, title, detail) =>
        this.recordEvent(kind, severity, title, detail),
      act: (action) => this.executeCommand(action, "CREW"),
    });
    return this.ascentLeg;
  }

  /**
   * `DESCENT -> ASCENT` on the surface: Eagle, her tanks, her computer's memory and Columbia's
   * orbit carry on as they are. The crew idles the computer and waits for Mission Control.
   */
  private transitionDescentToAscent(): void {
    const { missionTimeSec, positionEnuM, attitude } = this.lmVehicle;
    const planned = columbiaAt(missionTimeSec);
    const moon = getMoonStateEci(missionTimeSec);
    // A descent checkpoint has no Columbia of its own; use the planned mission's.
    const columbia =
      this.hasLiveCsmCompanion && this.csmOrbital
        ? { positionEciM: this.csmOrbital.posEci, velocityEciMps: this.csmOrbital.velEci }
        : {
            positionEciM: vecAdd(moon.positionEciM, planned.posMciM),
            velocityEciMps: vecAdd(moon.velocityEciMps, planned.velMciMps),
          };
    const { lmApsPropKg, lmRcsPropKg, lmDpsFuelKg, lmDpsOxKg } = this.propTree;
    this.activeLeg = "ASCENT";
    this.timeScale = clamp(this.timeScale, 0.1, this.stage.maxTimeScale);
    this.descentComputer.switches = {
      ...this.descentComputer.switches,
      controlMode: LUNAR_ASCENT_RENDEZVOUS_STAGE.defaultControlMode[this.operationMode],
    };
    this.beginAscentLeg({
      missionTimeSec,
      start: { positionEnuM, attitudeEnu: attitude },
      staged: false,
      descentStageKg: lmDpsFuelKg + lmDpsOxKg,
      apsPropellantKg: lmApsPropKg,
      rcsPropellantKg: lmRcsPropKg,
      columbia,
      situation: "LANDED",
    });
    this.recordEvent(
      "STAGE",
      "success",
      "TRANQUILITY BASE — SURFACE STAY",
      `${Math.round(lmApsPropKg)} kg of ascent propellant and ${Math.round(lmRcsPropKg)} kg of RCS propellant aboard. Mission Control sends the liftoff time, the insertion target and Columbia's state vector about an hour before liftoff.`
    );
  }

  private stepAscentTick(dtSec: number): number {
    const leg = this.ascentLeg!;
    const wasInOrbit = leg.inOrbit;
    const mctsAdvanced = leg.step(dtSec, this.operationMode);
    if (leg.inOrbit && !wasInOrbit) {
      // The display changes to the Moon's inertial axes. Nothing about the flight does.
      this.handoffCount += 1;
      this.eventRecorder.resetHistoryOnly(leg.displayPositionM);
    }
    this.eventRecorder.recordPosition(leg.displayPositionM);
    this.followAscentLeg(dtSec);
    return mctsAdvanced;
  }

  /** The surface stay with only the clocks running. */
  private stepAscentCoast(dtSec: number): void {
    this.ascentLeg!.coast(dtSec);
    this.followAscentLeg(dtSec);
  }

  private followAscentLeg(dtSec: number): void {
    const leg = this.ascentLeg!;
    this.propTree.lmApsPropKg = leg.apsPropellantKg;
    this.propTree.lmRcsPropKg = leg.rcsPropellantKg;
    this.propTree.lmStaged = leg.staged;
    if (leg.lost) return;
    const { positionEciM, velocityEciMps } = leg.flight.columbia;
    const columbia = { tSec: leg.missionTimeSec, posEciM: positionEciM, velEciMps: velocityEciMps };
    const massKg = computeSoloCsmDryMassKg(this.propTree.smRcsPropKg) + this.propTree.spsPropKg;
    this.workGroundLoop(
      leg.docked ? "RENDEZVOUS_COMPLETE" : this.crewPads.ascent ? null : "LUNAR_SURFACE",
      columbia,
      massKg,
      leg.flight.eagle.state.positionEciM
    );
    if (!leg.docked) return;
    // The crew stays docked until Mission Control has answered about the way home.
    this.dockedHoldElapsedSec += dtSec;
    if (
      this.dockedHoldElapsedSec >= DOCKED_HOLD_BEFORE_RETURN_SEC - 1e-9 &&
      this.crewPads.hasAnswer("TEI")
    ) {
      this.transitionAscentToReturn();
    }
  }

  private buildAscentSnapshot(): ObservatorySnapshot {
    const leg = this.ascentLeg!;
    const vehicle = leg.readVehicle();
    const dap = this.descentComputer.readDap();
    const { controlMode, input } = this.descentComputer.switches;
    return {
      stage: this.stage,
      companionBodies: leg.readCompanions(),
      ascent: leg.readTelemetry(),
      mission: this.buildMissionContinuity(vehicle),
      simTimeSec: vehicle.missionTimeSec,
      paused: this.paused,
      timeScale: this.timeScale,
      autoTimeScale: this.autoTimeScale,
      phase: leg.readPhase(),
      controlMode,
      perturbations: this.perturbations,
      vehicle,
      klumpp: this.descentComputer.readGuidance(vehicle, this.perturbations.boulderFieldAtLanding),
      dap,
      agc: this.descentComputer.readSnapshot(),
      crew: {
        operationMode: this.operationMode,
        // The crew's own hand is on the stick once they dock
        stick:
          this.operationMode === "AUTO" && controlMode === "PGNS_AUTO"
            ? dapEquivalentStick(dap)
            : { pitch: input.pitchRateCmd, roll: input.rollRateCmd, yaw: input.yawRateCmd },
        lastKeypress: this.lastKeypress,
      },
      events: this.eventRecorder.getEvents(),
      activeCrewCallout: leg.callout,
      trajectoryHistoryEnuM: this.eventRecorder.getTrajectoryHistory(),
      predictedTrajectoryEnuM: leg.inOrbit ? leg.arc : [vehicle.positionEnuM],
      perf: { ...this.perf },
    };
  }

  // -------------------------------------------------------------------------
  // LEG 5: Trans-Earth Injection (TEI), Transearth Coast, Atmospheric Reentry & Splashdown
  // -------------------------------------------------------------------------

  private resetReturnStateFields(): void {
    this.returnMode = "LM_JETTISON";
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
    this.returnEntryPrepKeyed = false;
    this.returnPredEi = null;
    this.returnCmRcsPropKg = CM_REENTRY_SPEC.cmRcsPropellantKg;
    this.returnCoastElapsedSec = 0;
    this.returnCoastAgcAccumSec = 0;
    this.returnPredictAccumSec = 0;
    this.returnCachedArc = [];
    this.returnActiveCallout = null;
    this.returnP64Scheduled = false;
    this.returnP67Scheduled = false;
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
    if (preset === "TEI_FULL") this.crewPads.copy(flightPlanPad("TEI"));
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
      this.reentryStep = this.reentryPhysics.step(0);
      this.returnCachedArc = predictReturnEntryArc(
        this.reentryStep.state.positionEnuM,
        this.reentryStep.reentry.splashedDown
      );

      const isChutes = preset === "CHUTES_SPLASHDOWN";
      if (isChutes) {
        this.returnP64Scheduled = true;
        this.returnP67Scheduled = true;
      }

      this.cislunarComputer.resetWithReturnUplink(
        this.reentryStep.state,
        [0, 0, 0],
        this.reentryStep.reentry,
        {
          progId: isChutes ? 67 : 63,
          subphase: isChutes ? CISLUNAR_SUBPHASE.ENTRY_FINAL : CISLUNAR_SUBPHASE.ENTRY_INIT,
          dispVerb: 16,
          dispNoun: isChutes ? 67 : 64,
          countdownSec: 0,
          isAtmosphericEntry: true,
        }
      );

      this.returnCrew.resetDynamic(init.missionTimeSec);
      this.eventRecorder.reset(this.reentryStep.state.positionEnuM);
      if (!isChutes) {
        this.triggerReturnCallout("ENTRY_INTERFACE", init.missionTimeSec, init.missionTimeSec);
      }
      this.recordEvent(
        "PHASE",
        "info",
        `Preset Loaded: ${preset}`,
        isChutes
          ? "CM-107 Columbia descending subsonically at 8.5 km over the Pacific Recovery Zone — ready for drogue and Ringsail main parachutes."
          : `CM-107 Columbia at Earth Entry Interface (121.92 km, Mach 36, -6.48 deg). ${FLOWN_BY_SIMULATOR}`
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

    if (preset !== "SM_JETTISON") this.flyReturnCsmFrom(this.returnCsm);
    const veh = this.buildReturnEciVehicleState();
    const cis = this.buildReturnEciCislunarTelemetry();
    const reentry = this.buildReturnEciReentryTelemetry();
    const countdownSec = this.estimateReturnNextEventEtaSec() ?? 0;

    this.cislunarComputer.resetWithReturnUplink(veh, [0, 0, 0], reentry, {
      progId: preset === "SM_JETTISON" ? 61 : 0,
      subphase:
        preset === "SM_JETTISON"
          ? CISLUNAR_SUBPHASE.ENTRY_PREP
          : preset === "TRANSEARTH_COAST"
            ? CISLUNAR_SUBPHASE.COAST
            : CISLUNAR_SUBPHASE.LUNAR_ORBIT,
      dispVerb: 16,
      dispNoun: 62,
      isAtmosphericEntry: false,
      cislunar: cis,
    });

    this.returnCrew.resetDynamic(init.missionTimeSec);
    if (preset === "SM_JETTISON") {
      this.returnCrew.scheduleProcedure({
        id: "return-p62-smsep",
        missionTimeSec: init.missionTimeSec + 1.0,
        keys: REENTRY_MILESTONE_KEYS.P62_SM_SEP,
      });
    }

    this.eventRecorder.reset(init.positionM);
    this.recordEvent(
      "PHASE",
      "info",
      `Preset Loaded: ${preset}`,
      preset === "TEI_FULL"
        ? `CSM-107 Columbia in 110 km retrograde lunar orbit (${Math.round(this.propTree.spsPropKg)} kg SPS prop); LM jettison & far-side TEI ignition in ${Math.round(countdownSec)} s.`
        : preset === "TRANSEARTH_COAST"
          ? `CSM-107 Columbia 15 hours into Transearth Coast (${Math.round(reentry.earthDistanceM / 1_000)} km from Earth); MCC-5 return trim pending.`
          : "CSM-107 Columbia approaching Earth Entry Interface (EI - 15 min) — preparing P62 Service Module jettison."
    );
  }

  /**
   * Seamless zero-reset `ASCENT -> RETURN` handoff from `DOCKED_LUNAR_ORBIT`:
   * transforms Columbia's exact live MCI state into `EARTH_INERTIAL` (`posEci = moonPos + csmPosMci`,
   * `velEci = moonVel + csmVelMci`), carries exact remaining `spsPropKg` & `smRcsPropKg`, continuous
   * `GET`, and `moonPlane`, increments `handoffCount`, powers on Block II CMC (`COLOSSUS-249-CISLUNAR`)
   * with one-time uplink, jettisons empty LM-5 Ascent Stage, and solves the exact far-side TEI window!
   */
  private transitionAscentToReturn(): void {
    const { flight, missionTimeSec: tCur } = this.ascentLeg!;
    const getCur = tCur;
    const { positionEciM: csmPosEci, velocityEciMps: csmVelEci, attitude } = flight.columbia;
    const [, eagle] = flight.dockingBodies();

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

    this.returnCsm = {
      posEci: csmPosEci,
      velEci: csmVelEci,
      attitude,
      omegaBody: ZERO_VEC3,
    };
    this.returnCompanion = {
      posEci: eagle.originM,
      velEci: csmVelEci,
      attitude: eagle.attitude,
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

    // Power on Block II CMC (COLOSSUS-249-CISLUNAR) with ONE-TIME return uplink (zero mid-flight writes!)
    this.cislunarComputer.resetSwitches(
      TEI_REENTRY_SPLASHDOWN_STAGE.defaultControlMode[this.operationMode]
    );
    this.coastBurns = ["TEI"];
    this.flyReturnCsmFrom(this.returnCsm);
    this.cislunarComputer.resetWithReturnUplink(
      this.buildReturnEciVehicleState(),
      [0, 0, 0],
      this.buildReturnEciReentryTelemetry(),
      {
        progId: 0,
        subphase: CISLUNAR_SUBPHASE.LUNAR_ORBIT,
        dispVerb: 16,
        dispNoun: 62,
        isAtmosphericEntry: false,
        cislunar: this.buildReturnEciCislunarTelemetry(),
      }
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
    if (this.timeScale <= 16) return null;
    if (!this.returnCsm) return null;
    if (this.returnCoastElapsedSec < 8.0) return null;

    if (this.isTurningPlatform()) return null;
    const crewStartSec = this.nextCrewStartSec();
    const beforeCrew =
      crewStartSec === null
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
      if (this.returnPredEi && this.returnPredEi.entryTimeSec !== null) {
        const distSmJet = this.returnPrepSec()! - 30.0 - this.returnTimeSec;
        if (distSmJet <= 1e-6) return null;
        if (distSmJet < maxBeforeEvent) maxBeforeEvent = distSmJet;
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

  private stepReturnHighWarpSubstep(hSec: number): number {
    const tBefore = this.returnTimeSec;
    const farFromMoon = this.cislunarStep.cislunar.moonDistanceM > LUNAR_SOI_RADIUS_M;
    this.followReturnCsm(
      this.cislunarPhysics.stepCoast(hSec, {
        ptcRollActive: this.returnMode === "TRANSEARTH_COAST" && farFromMoon,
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

  private integrateReturnManualAttitude(body: FreeBodyEciState, dtSec: number): void {
    const { input } = this.cislunarComputer.switches;
    const maxRateRadS = 10.0 * DEG_TO_RAD;
    const omega: Vec3 = [
      clamp(input.yawRateCmd, -1, 1) * maxRateRadS,
      clamp(input.pitchRateCmd, -1, 1) * maxRateRadS,
      clamp(input.rollRateCmd, -1, 1) * maxRateRadS,
    ];
    body.omegaBody = omega;
    const qDot = quatDerivative(body.attitude, omega);
    body.attitude = quatNormalize([
      body.attitude[0] + qDot[0] * dtSec,
      body.attitude[1] + qDot[1] * dtSec,
      body.attitude[2] + qDot[2] * dtSec,
      body.attitude[3] + qDot[3] * dtSec,
    ]);
  }

  /** The spacecraft still has its Service Module and is flown by the CMC. */
  private isReturnCsm(): boolean {
    return this.returnMode !== "SM_JETTISON" && this.returnMode !== "ATMOSPHERIC_ENTRY";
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

  private stepReturnEciTick(dtSec: number): number {
    const altBeforeM = vecNorm(this.returnCsm!.posEci) - EARTH_RADIUS;
    this.returnGroundLoop();

    // AutomatedCrew acts ONLY in AUTO mode and presses genuine DSKY keys
    if (this.operationMode === "AUTO") {
      const seen = {
        missionTimeSec: this.returnTimeSec,
        progLampLit: this.cislunarComputer.isProgLampLit(),
      };
      for (const action of this.returnCrew.step(seen)) {
        this.executeCommand(action, "CREW");
      }
    }

    const mctsAdvanced = this.isReturnCsm()
      ? this.stepReturnCsmTick(dtSec)
      : this.stepSmJettisonTick(dtSec);
    const csm = this.returnCsm!;

    // Detect exact downward crossing of 121.92 km Entry Interface -> Zero-Reset Handoff!
    const altAfterM = vecNorm(csm.posEci) - EARTH_RADIUS;
    if (
      (this.returnMode === "SM_JETTISON" || this.returnMode === "TRANSEARTH_COAST") &&
      altAfterM <= CM_REENTRY_SPEC.entryInterfaceAltM &&
      (altBeforeM > CM_REENTRY_SPEC.entryInterfaceAltM || vecDot(csm.posEci, csm.velEci) < 0)
    ) {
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
      const leavingMoon = this.returnMode === "LM_JETTISON" || this.returnMode === "TEI_BURN";
      this.returnMode = leavingMoon ? "TEI_BURN" : "MCC_RETURN_BURN";
      if (this.keyedBurn) this.keyedBurn.lit = true;
      // Keyed in by hand at the page: it still uses up the burn.
      else this.coastBurns.shift();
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

    this.keyedBurn = null;
    if (this.returnMode === "TEI_BURN") this.finishTransearthInjection();
    else this.finishReturnMidcourse(true);
  }

  private keyReturnCoastMonitor(id: string): void {
    this.returnCrew.scheduleProcedure({
      id,
      missionTimeSec: this.returnTimeSec + 1.0,
      keys: REENTRY_MILESTONE_KEYS.P00_COAST_MONITOR,
    });
  }

  private finishTransearthInjection(): void {
    const { positionEnuM, velocityEnuMps, missionTimeSec } = this.cislunarStep.state;
    const gained = `CMC P40 cut off after ${this.cislunarComputer.readAccumulatedDeltaVMps().toFixed(1)} m/s on its accelerometers (${Math.round(this.propTree.spsPropKg)} kg SPS prop remaining).`;
    this.returnCoastElapsedSec = 0;
    this.keyReturnCoastMonitor("return-post-tei-p00-n62");
    this.triggerReturnCallout("TEI_CUTOFF", this.returnTimeSec, this.returnGetSec);

    if (computeLunarOrbitElements(positionEnuM, velocityEnuMps, missionTimeSec).isClosedOrbit) {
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
    this.keyReturnCoastMonitor("return-post-mcc-p00-n62");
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

  /** When the crew selects P61, or separates the Service Module once P61 is running. */
  private returnPrepSec(): number | null {
    const entrySec = this.returnPredEi?.entryTimeSec ?? null;
    if (entrySec === null) return null;
    const separationSec = entrySec - SM_JETTISON_BEFORE_EI_SEC;
    return this.returnEntryPrepKeyed ? separationSec : separationSec - ENTRY_PREP_LEAD_SEC;
  }

  private workReturnBurns(): void {
    if (this.keyedBurn) {
      const { pad, lit } = this.keyedBurn;
      if (lit || this.returnTimeSec < pad.tIgnSec + BURN_WATCH_SEC) return;
      this.keyedBurn = null;
      this.recordEvent(
        "ALARM",
        "warn",
        `${BURN_NAMES[pad.burn]} NOT FLOWN`,
        "The ignition time passed and the engine did not light."
      );
      if (pad.burn === "TEI") this.returnMode = "LM_JETTISON";
      else this.finishReturnMidcourse(false);
      return;
    }
    if (this.returnSpsIgnited) return;
    // In MANUAL the person at the page keys the burn in.
    if (this.operationMode === "AUTO" && (this.returnLmJettisoned || !this.returnCompanion)) {
      this.workNextCoastBurn();
    }
    if (this.returnMode !== "TRANSEARTH_COAST" || !this.returnMccCompleted) return;

    const prepSec = this.returnPrepSec();
    if (prepSec === null || this.returnTimeSec < prepSec) return;
    if (!this.returnEntryPrepKeyed) {
      this.returnEntryPrepKeyed = true;
      this.returnCrew.scheduleProcedure({
        id: "return-p61-prep",
        missionTimeSec: this.returnTimeSec,
        keys: REENTRY_MILESTONE_KEYS.P61_ENTRY_PREP,
      });
      return;
    }
    const csm = this.returnCsm!;
    const tToEi = this.returnPredEi!.entryTimeSec! - this.returnTimeSec;
    this.returnMode = "SM_JETTISON";
    this.returnCoastElapsedSec = 0;
    this.returnCrew.scheduleProcedure({
      id: "return-p62-smsep",
      missionTimeSec: this.returnTimeSec + 1.0,
      keys: REENTRY_MILESTONE_KEYS.P62_SM_SEP,
    });
    this.recordEvent(
      "PHASE",
      "info",
      "PROGRAM 62 — CM/SM SEPARATION PREP",
      `${Math.max(1, Math.round(tToEi / 60))} minutes (${Math.round(tToEi)} s) to Earth Entry Interface (alt ${Math.round((vecNorm(csm.posEci) - EARTH_RADIUS) / 1_000)} km); preparing Service Module jettison.`
    );
  }

  /** The capsule around separation from the Service Module: still steered by the simulator. */
  private stepSmJettisonTick(dtSec: number): number {
    const csm = this.returnCsm!;
    const tBefore = this.returnTimeSec;
    this.returnSpsIgnited = false;
    this.returnSpsThrustN = 0;
    this.returnCoastElapsedSec += dtSec;

    if (!this.returnSmJettisoned && this.returnCoastElapsedSec >= 3.5 - 1e-9) {
      this.returnSmJettisoned = true;
      this.propTree.smJettisoned = true;
      const bodyZ = quatRotateVec(csm.attitude, [0, 0, 1]);
      const uRadE = vecNormalize(csm.posEci, [0, 0, 1]);
      const side = vecNormalize(vecCross(uRadE, bodyZ), LUNAR_EQUATOR_FRAME.basisZ);
      // Service Module separates aft along -bodyZ cleanly behind CM-107 heat shield
      this.returnCompanion = {
        posEci: vecAddScaled(csm.posEci, bodyZ, -4.0),
        velEci: vecAdd(vecAddScaled(csm.velEci, bodyZ, -0.9), vecScale(side, 0.25)),
        attitude: csm.attitude,
        omegaBody: [0.04, 0.03, -0.02],
      };
      this.returnCompanionKind = "SM";
      this.triggerReturnCallout("SM_JETTISON", this.returnTimeSec, this.returnGetSec);
      this.recordEvent(
        "STAGE",
        "success",
        "SM-107 SERVICE MODULE JETTISONED",
        "Umbilical guillotine severed and SM separated — CM-107 Columbia solo, orienting AVCOAT heat shield forward for Entry Interface."
      );
    }

    if (this.operationMode === "MANUAL") {
      this.integrateReturnManualAttitude(csm, dtSec);
    } else {
      // Align CM-107 heat shield (-Z) into velocity vector at 22 deg offset-CG trim AoA (+X lift-up)
      const vHat = vecNormalize(csm.velEci, [1, 0, 0]);
      const uRad = vecNormalize(csm.posEci, [0, 0, 1]);
      const lUp = vecNormalize(vecAddScaled(uRad, vHat, -vecDot(uRad, vHat)), uRad);
      const alpha = CM_REENTRY_SPEC.trimAngleOfAttackDeg * DEG_TO_RAD;
      const zBody = vecNormalize(
        vecAdd(vecScale(vHat, -Math.cos(alpha)), vecScale(lUp, Math.sin(alpha)))
      );
      csm.attitude = buildCislunarAttitude(zBody, lUp);
      csm.omegaBody = ZERO_VEC3;
    }

    const next = stepReturn3BodyEci(csm.posEci, csm.velEci, tBefore, dtSec, this.perturbations);
    csm.posEci = next.pos;
    csm.velEci = next.vel;
    this.stepReturnCompanion(tBefore, dtSec);
    this.returnTimeSec += dtSec;
    this.returnGetSec += dtSec;

    this.cislunarComputer.pushReentrySensors(
      this.buildReturnEciVehicleState(),
      [0, 0, 0],
      this.buildReturnEciReentryTelemetry(),
      {
        cislunar: this.buildReturnEciCislunarTelemetry(),
        countdownSec: this.estimateReturnNextEventEtaSec(),
        isAtmosphericEntry: false,
      }
    );
    const mctsAdvanced = this.advanceFixedAgcTick(dtSec);
    this.cislunarComputer.syncDisplayAlarms();
    this.cislunarComputer.recordTelemetry(mctsAdvanced);
    this.eventRecorder.recordPosition(csm.posEci);
    return mctsAdvanced;
  }

  /**
   * Exact zero-reset Entry Interface Handoff (`EARTH_INERTIAL -> EARTH_RECOVERY_ENU`) at 121.92 km!
   * Anchors USS Hornet CV-12 downrange along CM-107's actual Entry Interface ground track,
   * transfers exact ECI state via `CmReentryPhysicsEngine.resetFromExactEntryState`, increments
   * `handoffCount`, clamps `timeScale <= 16`, and schedules CMC `V37E 63E V16 N64 E`!
   */
  private performHandoffEntryInterface(): void {
    const csm = this.returnCsm!;
    if (!this.returnSmJettisoned) {
      this.returnSmJettisoned = true;
      this.propTree.smJettisoned = true;
    }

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
    this.reentryStep = this.reentryPhysics.step(0);

    this.returnCompanion = null;
    this.returnCompanionKind = null;
    this.returnMode = "ATMOSPHERIC_ENTRY";
    this.returnCoastElapsedSec = 0;
    this.handoffCount += 1;
    this.timeScale = clamp(this.timeScale, 0.1, RETURN_ENTRY_STAGE.maxTimeScale);
    this.returnCachedArc = predictReturnEntryArc(this.reentryStep.state.positionEnuM, false);
    this.eventRecorder.resetHistoryOnly(this.reentryStep.state.positionEnuM);

    // Schedule CMC P63 + V16 N64 via genuine DSKY keystrokes (zero erasable RAM writes!)
    this.returnCrew.scheduleProcedure({
      id: "return-p63-ei",
      missionTimeSec: this.returnTimeSec + 0.5,
      keys: REENTRY_MILESTONE_KEYS.P63_ENTRY_INIT,
    });

    this.triggerReturnCallout("ENTRY_INTERFACE", this.returnTimeSec, this.returnGetSec);
    this.recordEvent(
      "STAGE",
      "success",
      "HANDOFF — EARTH ENTRY INTERFACE (400,000 FT)",
      `Zero-reset ECI -> Pacific Recovery ENU handoff at alt ${(this.reentryStep.reentry.earthAltitudeM / 1_000).toFixed(2)} km, speed ${Math.round(this.reentryStep.reentry.earthSpeedMps)} m/s, FPA ${this.reentryStep.reentry.flightPathAngleDeg.toFixed(2)} deg. ${FLOWN_BY_SIMULATOR}`
    );
  }

  private stepReturnEntryTick(dtSec: number): number {
    const prevState = this.reentryStep!.state;

    // 1. AutomatedCrew presses genuine DSKY keys in AUTO and yields immediately in MANUAL
    if (this.operationMode === "AUTO") {
      const seen = {
        missionTimeSec: prevState.missionTimeSec,
        progLampLit: this.cislunarComputer.isProgLampLit(),
      };
      for (const action of this.returnCrew.step(seen)) {
        this.executeCommand(action, "CREW");
      }
    }

    const { input } = this.cislunarComputer.switches;
    const engineStop = input.engineStop;

    let cmd: {
      readonly useAutoBankGuidance: boolean;
      readonly manualRcsTorqueBodyNm?: Vec3;
    };
    if (engineStop) {
      cmd = {
        useAutoBankGuidance: false,
        manualRcsTorqueBodyNm: ZERO_VEC3,
      };
    } else if (this.operationMode === "MANUAL") {
      cmd = {
        useAutoBankGuidance: false,
        manualRcsTorqueBodyNm: [
          clamp(input.yawRateCmd, -1, 1) * CM_RCS_MANUAL_MAX_TORQUE_NM,
          clamp(input.pitchRateCmd, -1, 1) * CM_RCS_MANUAL_MAX_TORQUE_NM,
          clamp(input.rollRateCmd, -1, 1) * CM_RCS_MANUAL_MAX_TORQUE_NM,
        ],
      };
    } else {
      cmd = { useAutoBankGuidance: true };
    }

    const res = this.reentryPhysics.step(dtSec, cmd);
    this.reentryStep = res;
    this.returnTimeSec = res.state.missionTimeSec;
    this.returnGetSec = res.state.getSec;
    this.returnCmRcsPropKg = res.reentry.cmRcsPropellantKg;
    this.returnCoastElapsedSec += dtSec;

    // 2. Refresh predicted atmospheric entry arc periodically
    this.returnPredictAccumSec += dtSec;
    if (this.returnPredictAccumSec >= 2.0 - 1e-9) {
      this.returnPredictAccumSec = 0;
      this.returnCachedArc = predictReturnEntryArc(
        res.state.positionEnuM,
        res.reentry.splashedDown
      );
    }

    // 3. Detect authentic Apollo 11 atmospheric entry & ELS parachute milestones
    if (res.phase === "ENTRY_PLASMA" && !this.returnP64Scheduled) {
      this.returnP64Scheduled = true;
      this.returnCoastElapsedSec = 0;
      this.returnCrew.scheduleProcedure({
        id: "return-p64-guid",
        missionTimeSec: res.state.missionTimeSec + 0.5,
        keys: REENTRY_MILESTONE_KEYS.P64_ENTRY_GUID,
      });
    }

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
      if (!this.returnP67Scheduled) {
        this.returnP67Scheduled = true;
        this.returnCrew.scheduleProcedure({
          id: "return-p67-chutes",
          missionTimeSec: res.state.missionTimeSec + 0.5,
          keys: REENTRY_MILESTONE_KEYS.P67_FINAL_CHUTES,
        });
      }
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

    // 4. Push hardware entry counters to Block II CMC & advance 40 Hz AGC tick
    this.cislunarComputer.pushReentrySensors(res.state, res.pipaDeltaPulses, res.reentry, {
      countdownSec: 0,
      isAtmosphericEntry: true,
    });
    const mctsAdvanced = this.advanceFixedAgcTick(dtSec);
    this.cislunarComputer.syncDisplayAlarms();
    this.cislunarComputer.recordTelemetry(mctsAdvanced);
    this.eventRecorder.recordPosition(res.state.positionEnuM);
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
    if (this.returnMode === "TEI_BURN" || this.returnMode === "MCC_RETURN_BURN") {
      if (this.keyedBurn && !this.keyedBurn.lit) return sinceNow(this.keyedBurn.pad.tIgnSec);
      const { state, cislunar } = this.cislunarStep;
      return (cislunar.vgoMps * state.mass.totalMassKg) / CSM_SPEC.spsThrustVacN;
    }
    if (this.returnMode === "LM_JETTISON" || this.returnMode === "TRANSEARTH_COAST") {
      if (this.isTurningPlatform()) return PLATFORM_WATCH_SEC;
      const crewStartSec = this.nextCrewStartSec();
      // Counted to ignition, which keeps automatic warp up until the crew starts keying.
      if (crewStartSec !== null) return sinceNow(crewStartSec + PAD_ENTRY_LEAD_SEC);
      const prepSec = this.returnMode === "TRANSEARTH_COAST" ? this.returnPrepSec() : null;
      return prepSec === null ? null : sinceNow(prepSec);
    }
    if (this.returnMode === "SM_JETTISON") {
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
    const dryMassKg = this.returnSmJettisoned
      ? CM_REENTRY_SPEC.cmEntryDryMassKg
      : computeSoloCsmDryMassKg(this.propTree.smRcsPropKg);
    const propMassKg = this.returnSmJettisoned ? this.returnCmRcsPropKg : this.propTree.spsPropKg;
    const totalMassKg = dryMassKg + propMassKg;
    const cdu = computeCduGimbalAngles(csm.attitude);
    const baseJets = this.returnSmJettisoned
      ? createInitialCmRcsJets()
      : createInitialSmRcsJets("CSM_FREE_TDE");
    const nominalJetThrustN = this.returnSmJettisoned
      ? CM_REENTRY_SPEC.cmRcsJetThrustN
      : CSM_SPEC.smRcsJetThrustN;
    const hasRcsProp = this.returnSmJettisoned
      ? this.returnCmRcsPropKg > 1e-6
      : this.propTree.smRcsPropKg > 1e-6;
    const ch5 = this.cislunarComputer.cpu.getChannel(AgcChannelIds.CHAN_PYJETS);
    const ch6 = this.cislunarComputer.cpu.getChannel(AgcChannelIds.CHAN_ROLLJETS);
    const rcsJets: RcsJetState[] = baseJets.map((jet) => {
      const chWord = jet.channel === AgcChannelIds.CHAN_ROLLJETS ? ch6 : ch5;
      const firing = hasRcsProp && (chWord & jet.bitMask) !== 0;
      return {
        ...jet,
        firing,
        thrustN: firing ? nominalJetThrustN : 0,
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
        cgBodyM: this.returnSmJettisoned ? [-0.18, 0, -0.35] : [0, 0, 5.0],
        inertiaDiagKgM2: this.returnSmJettisoned ? [6_100, 5_850, 6_900] : [35_000, 35_000, 18_000],
        inertiaProductsKgM2: ZERO_VEC3,
      },
      propellant: {
        dpsFuelKg: 0,
        dpsOxidizerKg: 0,
        dpsPropellantTotalKg: 0,
        dpsPropellantInitialKg: 0,
        dpsPropellantPct: 0,
        hoverSecondsRemaining: 0,
        rcsPropellantKg: this.returnSmJettisoned
          ? this.returnCmRcsPropKg
          : this.propTree.smRcsPropKg,
        rcsPropellantInitialKg: this.returnSmJettisoned
          ? CM_REENTRY_SPEC.cmRcsPropellantKg
          : CSM_SPEC.smRcsPropellantInitialKg,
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

    const flown = this.isReturnCsm() ? this.cislunarStep.cislunar : null;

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

  private buildReturnEciReentryTelemetry(): ReentryTelemetry {
    const csm = this.returnCsm!;
    const rE = vecNorm(csm.posEci);
    const vE = vecNorm(csm.velEci);
    const fpaDeg =
      rE > 1 && vE > 1
        ? Math.asin(clamp(vecDot(csm.posEci, csm.velEci) / (rE * vE), -1, 1)) * RAD_TO_DEG
        : 0;
    const burning = this.returnMode === "TEI_BURN" || this.returnMode === "MCC_RETURN_BURN";
    const teiVgoMps = burning
      ? this.cislunarStep.cislunar.vgoMps
      : this.returnMode === "LM_JETTISON" && this.returnTeiPlan
        ? this.returnTeiPlan.deltaVMps
        : 0;
    const teiBurnTimeRemSec =
      burning && this.returnSpsIgnited ? (this.estimateReturnNextEventEtaSec() ?? 0) : 0;

    return {
      lmJettisoned: this.returnLmJettisoned,
      smJettisoned: this.returnSmJettisoned,
      spsIgnited: this.returnSpsIgnited,
      spsThrustN: this.returnSpsThrustN,
      spsPropellantKg: this.returnSmJettisoned ? 0 : this.propTree.spsPropKg,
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
    const reentry = isEntry ? this.reentryStep!.reentry : this.buildReturnEciReentryTelemetry();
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
