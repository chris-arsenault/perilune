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
 *   uplink occurs strictly inside `resetWithUplink` at initial setup / computer power-on
 *   (e.g., LGC power-on at PDI), with all mid-flight I/O strictly over hardware counters
 *   and channels (`0o05/06/10/12/13/14/15/30–33`).
 * - Strict IBM Saturn V LVDC boundary: ZERO truth position/velocity in `LvdcLaunchSensors`
 *   or `LvdcTliSensors`; independent ST-124M inertial navigation throughout Launch & TLI.
 * - `AutomatedCrew` presses genuine DSKY keys across all legs in `AUTO` and yields
 *   immediately to the user in `MANUAL`.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import {
  APOLLO11_PDI_DOWNRANGE_ARC_M,
  APOLLO11_TARGET_PERILUNE_ALT_M,
  APOLLO11_DOI_PERILUNE_ALT_M,
  APOLLO11_TPI_TRANSFER_ANGLE_RAD,
  APS_ISP_VAC_SEC,
  buildCislunarAttitude,
  CislunarPhysicsEngine,
  clamp,
  CmReentryPhysicsEngine,
  composeRcsChannelWords,
  computeApollo11FarSidePeriluneOutOfPlaneM,
  computeAscentRcsChannelWords,
  computeCdhBurnPlanMci,
  computeCduGimbalAngles,
  computeCislunarGravityEci,
  computeCsiBurnPlanMci,
  computeDoiBurnDeltaVMci,
  computeDynamicTliPlan,
  computeEarthGravityEnu,
  computeLmAscentMassProperties,
  computeLmMassProperties,
  computeLoi2CircularizationDeltaVMci,
  computeLunarLiftoffWindowSec,
  computeLunarOrbitElements,
  computeLunarOrbitalElementsMci,
  computeMcc2DeltaVEci,
  computeMidcourseRendezvousTrimMci,
  computeP12AscentSteering,
  computeRendezvousGeometryMci,
  computeReturnMccDeltaVEci,
  computeSoloCsmDryMassKg,
  computeSpsTliCompletionDeltaVEci,
  computeTeiBurnPlanMci,
  computeTpfBrakingDeltaVMci,
  computeTpiBurnPlanMci,
  computeTranquilitySiteEpochLonRad,
  convertAscentStateToLunarOrbitMci,
  convertLaunchStateToCislunarInitial,
  convertLunarOrbitToLmInitial,
  createApollo11InclinedMoonPlane,
  createAscentRendezvousPresetState,
  createInitialCmRcsJets,
  createInitialFullPropellantTree,
  createInitialRcsJets,
  createInitialSmRcsJets,
  createReturnRecoverySiteFromEntryEci,
  createSaturnVPresetInitialCondition,
  createTeiPresetInitialCondition,
  DPS_ISP_MAX_SEC,
  DPS_MAX_THRUST_N,
  EQUATORIAL_MOON_PLANE,
  getEarthAltitudeM,
  getMoonStateInPlaneEci,
  getTerrainMeta,
  getTranquilityBasisMci,
  isOccultedByMoon,
  LM_RCS_4JET_TRANSLATION_THRUST_N,
  LM5_APS_PROP_INITIAL_KG,
  LM5_DPS_FUEL_INITIAL_KG,
  LM5_DPS_OF_RATIO,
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
  NOMINAL_ENTRY_DOWNRANGE_ARC_M,
  NOMINAL_LOI_DV_MPS,
  NOMINAL_TLI_DV_MPS,
  predictEntryInterfaceEci,
  quatConj,
  quatDerivative,
  quatInvRotateVec,
  quatMul,
  quatNormalize,
  quatRotateVec,
  quatToEulerZYX,
  rk4CombineVec3,
  SaturnVPhysicsEngine,
  stepMciOrbitalBody,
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
  wrapAngleRad,
  type AscentPhysicsStepResult,
  type CislunarActuatorCommand,
  type CislunarInitialCondition,
  type CislunarStepResult,
  type CmReentryStepResult,
  type CsiBurnPlanMci,
  type DoiBurnPlan,
  type DynamicTliPlan,
  type EntryInterfacePrediction,
  type LmAscentActuatorCommand,
  type LunarLiftoffWindowPlan,
  type MoonOrbitPlane,
  type P12AscentSteeringOutput,
  type SaturnVActuatorCommand,
  type SaturnVStepResult,
  type TeiBurnPlan,
  type TpiBurnPlanMci,
} from "../physics";
import {
  AGC_PIPA_PULSE_MPS,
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
  TRANQUILITY_LAT_DEG,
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
  type DpsState,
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
} from "../contracts";
import {
  APOLLO11_PROCEDURES,
  ASCENT_MILESTONE_KEYS,
  AutomatedCrew,
  buildAscentCrewCallout,
  buildContinuousCrewCallout,
  buildReentryCrewCallout,
  CISLUNAR_PROCEDURES,
  CONTINUOUS_MILESTONE_KEYS,
  dapEquivalentStick,
  gimbalEquivalentStick,
  LAUNCH_PROCEDURES,
  REENTRY_MILESTONE_KEYS,
  SELECT_P66_KEYS,
  type AscentMilestoneCalloutId,
  type ContinuousMilestoneCalloutId,
  type ReentryMilestoneCalloutId,
} from "../crew";
import { CISLUNAR_SUBPHASE } from "../fsw";
import {
  LVDC_ROLL_TORQUE_FULL_SCALE_NM,
  SaturnVLvdc,
  type LvdcLaunchSensors,
  type LvdcTliSensors,
} from "../lvdc";
import { predictTrajectory, withTargetRanges } from "./agcDownlink";
import {
  BaseStageSimulation,
  FIXED_TICK_SEC,
  type StageComputerHandle,
  type StageSpecificCommand,
} from "./baseSimulation";
import { CislunarComputerHarness } from "./cislunarComputerHarness";
import { CISLUNAR_LOI_APPROACH_LEAD_SEC, computeTimeToLoiIgnitionSec } from "./cislunarInterface";
import { LuminaryLgcHarness } from "./computerHarness";
import { FlightRecorder } from "./flightRecorder";
import { LaunchComputerHarness } from "./launchComputerHarness";
import { MissionLog } from "./missionLog";
import { RendezvousRadarInterference } from "./rendezvousRadar";
import { computeContinuousAutoTimeScale } from "./timeWarp";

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

/** Lead time before Earth Entry Interface at which `SM_JETTISON` begins (s; 4 min, ~2,000 km alt). */
const SM_JETTISON_BEFORE_EI_SEC = 240.0;

/** High-warp 3-body Transearth Coast substep ceiling (s). */
const RETURN_HIGH_WARP_DEEP_SUBSTEP_SEC = 30.0;

/** High-warp lunar-orbit coast substep before TEI (s). */
const RETURN_HIGH_WARP_ORBIT_SUBSTEP_SEC = 2.0;

/** Max CM-RCS rotational couple torque for manual stick authority during atmospheric entry (N*m). */
const CM_RCS_MANUAL_MAX_TORQUE_NM = 2 * CM_REENTRY_SPEC.cmRcsJetThrustN * 1.65;

/** AJ10-137 SPS vacuum mass flow rate (kg / s). */
const RETURN_SPS_MDOT_KG_S = CSM_SPEC.spsThrustVacN / (CSM_SPEC.spsIspVacSec * STANDARD_G0);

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

/** Lead time before LOI-1 TIG at which high-warp coast returns to 40 Hz closed-loop ticks (s). */
const COAST_EXIT_BEFORE_LOI_SEC = CISLUNAR_LOI_APPROACH_LEAD_SEC + 30; // 210 s

/** Lead time before MCC-2 at which high-warp coast returns to 40 Hz ticks (s). */
const COAST_EXIT_BEFORE_MCC2_SEC = 60.0;

/** Lead time before dynamic TLI ignition at which EPO coast hands off to 40 Hz pre-TLI countdown (s). */
const EPO_COAST_EXIT_BEFORE_TLI_SEC = 30.0;

/** Lead time before PDI perilune at which DOI coast returns to 40 Hz ticks (s). */
const DOI_COAST_EXIT_BEFORE_PDI_SEC = 90.0;

/** Landing gear deployment duration during LM_UNDOCKING (s). */
const LM_GEAR_DEPLOY_DURATION_SEC = 25.0;

/** Authentic Apollo 11 DOI DPS throttle (~40% = 18 kN, ~18 s burn). */
const DOI_DPS_THROTTLE = 0.4;

/** Coast time between lightweight AGC monitor updates during high-warp coast (s). */
const COAST_AGC_MONITOR_INTERVAL_SEC = 60.0;
const COAST_AGC_MONITOR_MCTS = 1_000;

/** Deterministic trajectory predictor refresh intervals (s). */
const ACTIVE_PREDICT_INTERVAL_SEC = 5.0;
const COAST_PREDICT_INTERVAL_DEEP_SEC = 600.0;
const COAST_PREDICT_INTERVAL_SOI_SEC = 60.0;

/** SM RCS physical torque maxima for closed-loop 6-DOF SPS slews (N*m). */
const SM_RCS_QUAD_RADIUS_M = 1.98;
const SM_RCS_MAX_TORQUE_XY_NM = 2 * CSM_SPEC.smRcsJetThrustN * SM_RCS_QUAD_RADIUS_M;
const SM_RCS_MAX_TORQUE_Z_NM = 4 * CSM_SPEC.smRcsJetThrustN * SM_RCS_QUAD_RADIUS_M;

const PREDICTED_LAUNCH_ARC_POINTS = 64;

type CislunarSubMode =
  | "EPO_COAST"
  | "AGC_TLI_TDE_COAST"
  | "SPS_TLI_COMPLETION"
  | "MCC2_BURN"
  | "LOI1_AGC"
  | "LOI2_COAST"
  | "LOI2_BURN"
  | "CIRCULAR_ORBIT"
  | "LM_UNDOCKING"
  | "DOI_BURN"
  | "DOI_COAST_TO_PDI";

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

interface SpsManeuverState {
  readonly label: string;
  readonly targetDirEci: Vec3;
  readonly targetDvMps: number;
  dvDoneMps: number;
  slewElapsedSec: number;
  aligned: boolean;
  burnStarted: boolean;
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
  plane: MoonOrbitPlane,
  pert: Pick<PerturbationConfig, "j2Gravity">,
  thrustAccelFn?: (p: Vec3, v: Vec3, tEval: number) => Vec3
): { readonly pos: Vec3; readonly vel: Vec3 } {
  const halfH = 0.5 * h;

  const g1 = computeCislunarGravityEci(pos, t, pert, plane);
  const a1 = thrustAccelFn ? vecAdd(g1, thrustAccelFn(pos, vel, t)) : g1;

  const p2 = vecAddScaled(pos, vel, halfH);
  const v2 = vecAddScaled(vel, a1, halfH);
  const g2 = computeCislunarGravityEci(p2, t + halfH, pert, plane);
  const a2 = thrustAccelFn ? vecAdd(g2, thrustAccelFn(p2, v2, t + halfH)) : g2;

  const p3 = vecAddScaled(pos, v2, halfH);
  const v3 = vecAddScaled(vel, a2, halfH);
  const g3 = computeCislunarGravityEci(p3, t + halfH, pert, plane);
  const a3 = thrustAccelFn ? vecAdd(g3, thrustAccelFn(p3, v3, t + halfH)) : g3;

  const p4 = vecAddScaled(pos, v3, h);
  const v4 = vecAddScaled(vel, a3, h);
  const g4 = computeCislunarGravityEci(p4, t + h, pert, plane);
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
  plane: MoonOrbitPlane,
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
      const next = stepReturn3BodyEci(pos, vel, t, dt, plane, pert);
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
    const rM = vecDistance(pos, getMoonStateInPlaneEci(t, plane).positionEciM);
    const h = rE < 12_000_000 ? 30 : rE < 40_000_000 ? 120 : rM < 10_000_000 ? 90 : 450;
    const next = stepReturn3BodyEci(pos, vel, t, h, plane, pert);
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

function computeBodyAttitudeErrorRad(qCurrent: Quat, qDesired: Quat): Vec3 {
  let qErr = quatMul(quatConj(qCurrent), qDesired);
  if (qErr[0] < 0) {
    qErr = [-qErr[0], -qErr[1], -qErr[2], -qErr[3]];
  }
  const vNorm = Math.hypot(qErr[1], qErr[2], qErr[3]);
  if (vNorm < 1e-10) {
    return [2 * qErr[1], 2 * qErr[2], 2 * qErr[3]];
  }
  const angle = 2 * Math.atan2(vNorm, clamp(qErr[0], -1, 1));
  const scale = angle / vNorm;
  return [qErr[1] * scale, qErr[2] * scale, qErr[3] * scale];
}

function rk4Step3BodyPointMass(
  pos: Vec3,
  vel: Vec3,
  t: number,
  h: number,
  plane: MoonOrbitPlane,
  pert: Pick<PerturbationConfig, "j2Gravity">,
  thrustAccelEci: Vec3 = ZERO_VEC3
): { readonly pos: Vec3; readonly vel: Vec3 } {
  const halfH = 0.5 * h;
  const a1 = vecAdd(computeCislunarGravityEci(pos, t, pert, plane), thrustAccelEci);
  const p2 = vecAddScaled(pos, vel, halfH);
  const v2 = vecAddScaled(vel, a1, halfH);
  const a2 = vecAdd(computeCislunarGravityEci(p2, t + halfH, pert, plane), thrustAccelEci);
  const p3 = vecAddScaled(pos, v2, halfH);
  const v3 = vecAddScaled(vel, a2, halfH);
  const a3 = vecAdd(computeCislunarGravityEci(p3, t + halfH, pert, plane), thrustAccelEci);
  const p4 = vecAddScaled(pos, v3, h);
  const v4 = vecAddScaled(vel, a3, h);
  const a4 = vecAdd(computeCislunarGravityEci(p4, t + h, pert, plane), thrustAccelEci);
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
  plane: MoonOrbitPlane,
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
      const next = rk4Step3BodyPointMass(pos, vel, t, subH, plane, pert);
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
  plane: MoonOrbitPlane,
  j2Gravity: boolean,
  samples = 72
): Vec3[] {
  const pts: Vec3[] = [pos0];
  let pos = pos0;
  let vel = vel0;
  const h = Math.max(1, horizonSec / Math.max(1, samples - 1));
  for (let i = 1; i < samples; i++) {
    const next = stepMciOrbitalBody(pos, vel, h, plane, j2Gravity, ZERO_VEC3, 15.0);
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

/** Construct a 110 km circular retrograde lunar orbit initial condition in the Tranquility overflight plane. */
function buildLunarOrbitDoiInitialCondition(moonPlane: MoonOrbitPlane): {
  readonly init: CislunarInitialCondition;
  readonly doiTriggerLonRad: number;
  readonly tranquilityApexLonRad: number;
} {
  const t0 = 363_000; // ~100:50:00 GET (Apollo 11 Rev 13, ready for LM-5 Eagle undocking & DOI)
  const rOrb = MOON_RADIUS + 110_000;
  const vCirc = Math.sqrt(MOON_MU / rOrb);
  const angularRate = Math.sqrt(MOON_MU / rOrb ** 3);
  const lonApex = 0.0;
  const arcRad = APOLLO11_PDI_DOWNRANGE_ARC_M / MOON_RADIUS;
  const doiTriggerLonRad = wrapAngleRad(lonApex + arcRad + Math.PI);
  // Start 35 s ahead of DOI trigger longitude in retrograde sense (+lon) so undocking + 25 s
  // landing gear deployment completes right before DOI ignition!
  const lonStart = wrapAngleRad(doiTriggerLonRad + 35.0 * angularRate);

  const incRad = TRANQUILITY_LAT_DEG * DEG_TO_RAD;
  const sinInc = Math.sin(incRad);
  const cosInc = Math.cos(incRad);

  // Orbit angular momentum normal `-northApex` where northApex is local North at (lat=+0.67408 deg, lon=lonApex)
  const northApex: Vec3 = vecNormalize([
    -sinInc * Math.cos(lonApex) * moonPlane.basisX[0] -
      sinInc * Math.sin(lonApex) * moonPlane.basisY[0] +
      cosInc * moonPlane.basisZ[0],
    -sinInc * Math.cos(lonApex) * moonPlane.basisX[1] -
      sinInc * Math.sin(lonApex) * moonPlane.basisY[1] +
      cosInc * moonPlane.basisZ[1],
    -sinInc * Math.cos(lonApex) * moonPlane.basisX[2] -
      sinInc * Math.sin(lonApex) * moonPlane.basisY[2] +
      cosInc * moonPlane.basisZ[2],
  ]);

  // Construct exact point on the great circle at longitude lonStart:
  // uR · northApex = 0 => tan(latStart) = tan(incRad) * cos(lonStart - lonApex)
  const latStart = Math.atan(Math.tan(incRad) * Math.cos(lonStart - lonApex));
  const cosLat = Math.cos(latStart);
  const sinLat = Math.sin(latStart);
  const uR: Vec3 = vecNormalize([
    cosLat * Math.cos(lonStart) * moonPlane.basisX[0] +
      cosLat * Math.sin(lonStart) * moonPlane.basisY[0] +
      sinLat * moonPlane.basisZ[0],
    cosLat * Math.cos(lonStart) * moonPlane.basisX[1] +
      cosLat * Math.sin(lonStart) * moonPlane.basisY[1] +
      sinLat * moonPlane.basisZ[1],
    cosLat * Math.cos(lonStart) * moonPlane.basisX[2] +
      cosLat * Math.sin(lonStart) * moonPlane.basisY[2] +
      sinLat * moonPlane.basisZ[2],
  ]);
  const uT = vecNormalize(vecCross(uR, northApex), moonPlane.basisY);

  const moon0 = getMoonStateInPlaneEci(t0, moonPlane);
  const posEciM = vecAdd(moon0.positionEciM, vecScale(uR, rOrb));
  const velEciMps = vecAdd(moon0.velocityEciMps, vecScale(uT, vCirc));
  const attitude = buildCislunarAttitude(vecScale(uT, -1), vecScale(moonPlane.basisZ, -1));

  return {
    init: {
      missionTimeSec: t0,
      getSec: t0,
      positionEciM: posEciM,
      velocityEciMps: velEciMps,
      attitude,
      angularVelocityBodyRadPerSec: ZERO_VEC3,
      stackConfig: "CSM_LM_DOCKED",
      activeEngine: "NONE",
      engineIgnited: false,
      s4bPropellantKg: 0,
      spsPropellantKg: 6_800,
      smRcsPropellantKg: 520,
      slaPanelsDeployed: true,
      lmDocked: true,
      ptcRollActive: false,
    },
    doiTriggerLonRad,
    tranquilityApexLonRad: lonApex,
  };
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
  private readonly ascentPhysics: LmAscentPhysicsEngine;
  private readonly reentryPhysics: CmReentryPhysicsEngine;
  private readonly descentComputer = new LuminaryLgcHarness();
  private readonly lvdc = new SaturnVLvdc();
  private readonly rendezvousRadar = new RendezvousRadarInterference();

  // Scripted Apollo 11 crews for each leg
  private readonly launchCrew = new AutomatedCrew(LAUNCH_PROCEDURES);
  private readonly cislunarCrew = new AutomatedCrew(CISLUNAR_PROCEDURES);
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
  private moonPlane: MoonOrbitPlane = createApollo11InclinedMoonPlane();
  private cislunarStep!: CislunarStepResult;
  private cislunarMode: CislunarSubMode = "EPO_COAST";
  private isDynamicContinuousCislunar = true;
  private tliPlan: DynamicTliPlan | null = null;
  private spsCompletionDone = false;
  private mcc2ScheduledTimeSec: number | null = null;
  private mcc2Completed = false;
  private mcc2DeltaVMps: number | null = null;
  private activeSpsManeuver: SpsManeuverState | null = null;
  private loi1CaptureChecked = false;
  private loi2PrevVr = Number.POSITIVE_INFINITY;
  private epoCoastElapsedSec = 0;
  private loi2CoastElapsedSec = 0;
  private doiTriggerLonRad: number | null = null;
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
  private lmOrbital: FreeBodyEciState | null = null;
  private csmOrbital: FreeBodyEciState | null = null;
  private lmOrbitalTimeSec = 0;
  private lmOrbitalGetSec = 0;
  private gearDeployElapsedSec = 0;
  private gearLockedLogged = false;
  private undockElapsedSec = 0;
  private doiPlan: DoiBurnPlan | null = null;
  private doiBurnDirMci: Vec3 = ZERO_VEC3;
  private doiTargetDvMps = 0;
  private doiDvDoneMps = 0;
  private doiDpsIgnited = false;
  private doiDpsThrottle = 0;
  private doiDpsThrustN = 0;
  private doiBurnDurationSec = 0;
  private doiCoastElapsedSec = 0;
  private doiCoastPrevVr = Number.POSITIVE_INFINITY;
  private pdiEstimatedTimeSec: number | null = null;
  private tranquilitySiteEpochLonRad = 0;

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
  private returnTeiPlan: TeiBurnPlan | null = null;
  private returnTeiTargetDvMps = 0;
  private returnTeiDvDoneMps = 0;
  private returnTeiBurnElapsedSec = 0;
  private returnPipaZAccumMps = 0;
  private returnMccScheduledTimeSec: number | null = null;
  private returnMccCompleted = false;
  private returnMccDeltaVMps: number | null = null;
  private returnMccDirEci: Vec3 = ZERO_VEC3;
  private returnMccTargetDvMps = 0;
  private returnMccDvDoneMps = 0;
  private returnPredEi: EntryInterfacePrediction | null = null;
  private returnCmRcsPropKg = CM_REENTRY_SPEC.cmRcsPropellantKg;
  private returnCoastElapsedSec = 0;
  private returnCoastAgcAccumSec = 0;
  private returnPredictAccumSec = 0;
  private returnCachedArc: readonly Vec3[] = [];
  private returnActiveCallout: CrewTapeEvent | null = null;
  private returnEngineStopLogged = false;
  private returnSpsDepletedLogged = false;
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
    this.cislunarPhysics = new CislunarPhysicsEngine("TLI_FULL", this.perturbations);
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
    if (this.activeLeg === "CISLUNAR" || this.activeLeg === "RETURN") {
      return this.cislunarComputer.rom;
    }
    return this.descentComputer.rom;
  }

  /** Current active mission leg (`LAUNCH`, `CISLUNAR`, `DESCENT`, or `ASCENT`). */
  public getActiveLeg(): MissionLegId {
    return this.activeLeg;
  }

  private isAscentInMciOrbit(): boolean {
    return this.ascentMode !== "SURFACE_STAY" && this.ascentMode !== "ASCENT_BURN";
  }

  /** Reset and load any Apollo 11 preset (continuous full mission or any mid-flight checkpoint). */
  public loadPreset(preset: SimScenarioPreset): ObservatorySnapshot {
    this.currentPreset = preset;
    this.resetTickAccumulators();
    this.handoffCount = 0;
    this.tliPlan = null;
    this.spsCompletionDone = false;
    this.mcc2ScheduledTimeSec = null;
    this.mcc2Completed = false;
    this.mcc2DeltaVMps = null;
    this.activeSpsManeuver = null;
    this.loi1CaptureChecked = false;
    this.loi2PrevVr = Number.POSITIVE_INFINITY;
    this.epoCoastElapsedSec = 0;
    this.loi2CoastElapsedSec = 0;
    this.doiTriggerLonRad = null;
    this.doiWindowSec = null;
    this.lmOrbital = null;
    this.csmOrbital = null;
    this.doiPlan = null;
    this.doiDpsIgnited = false;
    this.doiDpsThrottle = 0;
    this.doiDpsThrustN = 0;
    this.doiBurnDurationSec = 0;
    this.doiCoastElapsedSec = 0;
    this.doiCoastPrevVr = Number.POSITIVE_INFINITY;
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
            const { budgetSec, maxSubstepSec, onBoundary } = coastCap;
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
              onBoundary?.();
              this.refreshAutoTimeScale();
              if (this.activeLeg !== legBefore || (this.autoTimeScale && this.timeScale <= 16)) {
                break;
              }
              continue;
            }
            onBoundary?.();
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
    if (this.activeLeg === "CISLUNAR" || this.activeLeg === "RETURN") {
      return this.cislunarComputer;
    }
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
        this.ascentCrew.resumeDynamic(t);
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
      const { alarmCode } = this.cislunarComputer.readProgramState();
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
        doiBurnActive: this.cislunarMode === "DOI_BURN" || this.doiDpsIgnited,
      });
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
    this.moonPlane = createApollo11InclinedMoonPlane();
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
    this.isDynamicContinuousCislunar = false;
    this.moonPlane = EQUATORIAL_MOON_PLANE;
    this.cislunarComputer.resetSwitches(CISLUNAR_LOI_STAGE.defaultControlMode[this.operationMode]);

    const stepRes = this.cislunarPhysics.loadPreset(cislunarPreset);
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
      NOMINAL_TLI_DV_MPS
    );
    this.lvdcSeco2HandedOff = stepRes.cislunar.stackConfig !== "SIVB_STACK";
    this.cislunarCrew.takeOver(stepRes.state.missionTimeSec);

    const { progId, phase } = this.cislunarComputer.resetWithUplink(
      cislunarPreset,
      stepRes.state,
      [0, 0, 0],
      stepRes.cislunar,
      { moonPlane: EQUATORIAL_MOON_PLANE }
    );

    this.cislunarMode = cislunarPreset === "LOI_BURN" ? "LOI1_AGC" : "AGC_TLI_TDE_COAST";
    this.spsCompletionDone = true;
    this.mcc2Completed = true; // Equatorial standalone presets are pre-calibrated to ~110 km perilune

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
  }

  private initLunarOrbitDoiPreset(): void {
    this.activeLeg = "CISLUNAR";
    this.isDynamicContinuousCislunar = true;
    this.moonPlane = createApollo11InclinedMoonPlane();
    this.cislunarComputer.resetSwitches(CISLUNAR_LOI_STAGE.defaultControlMode[this.operationMode]);

    const { init, doiTriggerLonRad } = buildLunarOrbitDoiInitialCondition(this.moonPlane);
    this.cislunarStep = this.cislunarPhysics.resetFromExactEciState(init, this.moonPlane);
    this.doiTriggerLonRad = doiTriggerLonRad;
    this.doiWindowSec = init.missionTimeSec + 35.0;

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
    this.spsCompletionDone = true;
    this.mcc2Completed = true;
    this.loi1CaptureChecked = true;

    this.cislunarComputer.resetWithUplink(
      "LOI_BURN",
      this.cislunarStep.state,
      [0, 0, 0],
      this.cislunarStep.cislunar,
      {
        moonPlane: this.moonPlane,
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

    // Begin LM-5 Eagle undocking immediately so gear unfolds 0 -> 1 before DOI ignition
    this.beginLmUndocking();
  }

  private initDescentPreset(descentPreset: PoweredDescentPreset): void {
    this.activeLeg = "DESCENT";
    this.descentComputer.resetSwitches(
      POWERED_DESCENT_STAGE.defaultControlMode[this.operationMode]
    );
    const vehicle = this.lmPhysics.loadPreset(descentPreset);
    this.lmVehicle = vehicle;
    this.pdiStartTimeSec = 0;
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

    this.rendezvousRadar.reset(vehicle.missionTimeSec);
    this.descentCrew.takeOver(vehicle.missionTimeSec);

    const { progId, phase } = this.descentComputer.resetWithUplink(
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
    this.moonPlane = createApollo11InclinedMoonPlane();
    this.cislunarStep = this.cislunarPhysics.resetFromExactEciState(cislunarInit, this.moonPlane);

    // Solve dynamic TLI ignition window & Vgo directly from ACTUAL achieved EPO & remaining S-IVB fuel
    const tliPlan = computeDynamicTliPlan(
      this.cislunarStep.state.positionEnuM,
      this.cislunarStep.state.velocityEnuMps,
      this.cislunarStep.state.missionTimeSec,
      this.cislunarStep.cislunar.s4bPropellantKg,
      this.moonPlane,
      this.perturbations,
      {
        spsPropKg: this.cislunarStep.cislunar.spsPropellantKg,
        s4bDryMassKg: cislunarInit.s4bDryMassKg,
      }
    );
    this.tliPlan = tliPlan;

    // Re-initialize IBM LVDC ST-124M in ECI for dynamic EPO coast -> TLI burn
    this.lvdc.resetForTli(
      "TLI_FULL",
      this.cislunarStep.state.positionEnuM,
      this.cislunarStep.state.velocityEnuMps,
      tliPlan.targetVgoMps,
      {
        burnStartTimeSec: tliPlan.tTliIgnSec,
        orbitalNormalEci: this.moonPlane.basisZ,
        currentMissionTimeSec: this.cislunarStep.state.missionTimeSec,
      }
    );
    this.lvdcSeco2HandedOff = false;

    // Power-up / uplink COLOSSUS-249-CISLUNAR ONCE at Handoff 1 (zero mid-flight erasable writes!)
    this.cislunarComputer.resetSwitches(CISLUNAR_LOI_STAGE.defaultControlMode[this.operationMode]);
    const tToTli = Math.max(0, tliPlan.tTliIgnSec - this.cislunarStep.state.missionTimeSec);
    this.cislunarComputer.resetWithUplink(
      "TLI_FULL",
      this.cislunarStep.state,
      [0, 0, 0],
      this.cislunarStep.cislunar,
      {
        tliVgMps: tliPlan.targetVgoMps,
        loiVgMps: NOMINAL_LOI_DV_MPS,
        moonPlane: this.moonPlane,
        epoCoastHold: true,
        countdownOverrideSec: tToTli,
      }
    );

    // Clear static standalone cislunar procedures and schedule dynamic continuous TLI procedure
    this.cislunarCrew.resetDynamic(this.cislunarStep.state.missionTimeSec);
    this.cislunarCrew.scheduleProcedure({
      id: "cont-tli-prep-n40",
      missionTimeSec: Math.max(this.cislunarStep.state.missionTimeSec + 1, tliPlan.tTliIgnSec - 8),
      keys: CONTINUOUS_MILESTONE_KEYS.EPO_TLI_PREP,
    });

    this.handoffCount += 1;
    this.activeLeg = "CISLUNAR";
    this.cislunarMode = "EPO_COAST";
    this.epoCoastElapsedSec = 0;
    this.isDynamicContinuousCislunar = true;
    this.spsCompletionDone = tliPlan.s4bMarginSufficient;
    this.mcc2ScheduledTimeSec = tliPlan.tTliIgnSec + 26 * 3600;
    this.mcc2Completed = false;
    this.loi1CaptureChecked = false;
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
      `Zero-reset KSC ENU -> ECI transform complete (${Math.round(this.propTree.s4bPropKg)} kg S-IVB fuel, TLI TIG at T+${Math.round(tliPlan.tTliIgnSec)} s, Vgo ${tliPlan.targetVgoMps.toFixed(1)} m/s).`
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
    readonly onBoundary?: () => void;
  } | null {
    if (this.timeScale <= 16) return null;

    if (this.cislunarMode === "EPO_COAST" && this.tliPlan) {
      const tNow = this.cislunarStep.state.missionTimeSec;
      const dist = this.tliPlan.tTliIgnSec - EPO_COAST_EXIT_BEFORE_TLI_SEC - tNow;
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
      const tLoi = computeTimeToLoiIgnitionSec(this.cislunarStep.cislunar);
      let maxBeforeEvent = remaining;
      let hittingLoiBoundary = false;

      if (!this.mcc2Completed && this.mcc2ScheduledTimeSec !== null) {
        const distMcc = this.mcc2ScheduledTimeSec - COAST_EXIT_BEFORE_MCC2_SEC - tNow;
        if (distMcc <= 1e-6) return null;
        if (distMcc < maxBeforeEvent) {
          maxBeforeEvent = distMcc;
        }
      }

      if (tLoi !== null) {
        const distLoi = tLoi - COAST_EXIT_BEFORE_LOI_SEC;
        if (distLoi <= 1e-6) return null;
        if (distLoi <= maxBeforeEvent) {
          maxBeforeEvent = distLoi;
          hittingLoiBoundary = true;
        }
      }

      return {
        budgetSec: maxBeforeEvent,
        maxSubstepSec: HIGH_WARP_TRANSLUNAR_SUBSTEP_SEC,
        onBoundary: hittingLoiBoundary ? () => this.refreshCislunarPrediction(true) : undefined,
      };
    }

    if (this.cislunarMode === "LOI2_COAST") {
      const tToPe = this.estimateTimeToNextPeriluneSec();
      if (tToPe !== null && tToPe > 60) {
        return {
          budgetSec: Math.min(remaining, tToPe - 45),
          maxSubstepSec: HIGH_WARP_ORBIT_SUBSTEP_SEC,
        };
      }
      return null;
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

    if (this.cislunarMode === "DOI_COAST_TO_PDI" && this.pdiEstimatedTimeSec !== null) {
      const dist = this.pdiEstimatedTimeSec - DOI_COAST_EXIT_BEFORE_PDI_SEC - this.lmOrbitalTimeSec;
      if (dist > 1e-6) {
        return {
          budgetSec: Math.min(remaining, dist),
          maxSubstepSec: HIGH_WARP_ORBIT_SUBSTEP_SEC,
        };
      }
      return null;
    }

    return null;
  }

  private stepCislunarHighWarpSubstep(hSec: number): number {
    if (this.cislunarMode === "DOI_COAST_TO_PDI") {
      return this.stepDoiCoastSubstep(hSec);
    }

    const isEpo = this.cislunarMode === "EPO_COAST";
    const isLunarOrb = this.cislunarMode === "LOI2_COAST" || this.cislunarMode === "CIRCULAR_ORBIT";
    const ptcActive =
      !isEpo && !isLunarOrb && this.cislunarStep.cislunar.moonDistanceM > LUNAR_SOI_RADIUS_M;

    const result = this.cislunarPhysics.stepCoast(hSec, { ptcRollActive: ptcActive });
    this.cislunarStep = result;

    if (isEpo) {
      this.epoCoastElapsedSec += hSec;
      // Keep S-IVB stack oriented prograde during high-warp EPO coast (APS attitude hold)
      const qPrograde = buildCislunarAttitude(result.state.velocityEnuMps, this.moonPlane.basisZ);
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

    if (this.cislunarMode === "LOI2_COAST") {
      this.loi2CoastElapsedSec += hSec;
      this.updateLoi2PeriluneTracker();
    } else if (this.cislunarMode === "CIRCULAR_ORBIT") {
      this.checkCircularOrbitUndockingWindow();
    }

    // Skip deep-coast preset procedures during standalone Translunar Coast
    if (this.operationMode === "AUTO" && !this.isDynamicContinuousCislunar) {
      const tLoiIgn = computeTimeToLoiIgnitionSec(this.cislunarStep.cislunar);
      if (tLoiIgn === null || tLoiIgn > 600) {
        this.cislunarCrew.takeOver(this.cislunarStep.state.missionTimeSec);
      }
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
          ? Math.max(0, this.tliPlan.tTliIgnSec - this.cislunarStep.state.missionTimeSec)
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
        progLampLit: this.cislunarComputer.isProgLampLit(),
      };
      for (const action of this.cislunarCrew.step(seen)) {
        this.executeCommand(action, "CREW");
      }
    }

    // 2. Dispatch active Cislunar sub-mode
    if (
      this.cislunarMode === "LM_UNDOCKING" ||
      this.cislunarMode === "DOI_BURN" ||
      this.cislunarMode === "DOI_COAST_TO_PDI"
    ) {
      return this.stepLmOrbitalTick(dtSec);
    }

    if (
      this.cislunarMode === "SPS_TLI_COMPLETION" ||
      this.cislunarMode === "MCC2_BURN" ||
      this.cislunarMode === "LOI2_BURN"
    ) {
      return this.stepManagedSpsBurnTick(dtSec);
    }

    // Standard 40 Hz closed-loop LVDC + COLOSSUS-249-CISLUNAR stepping
    const isEpoCoast = this.cislunarMode === "EPO_COAST";
    if (isEpoCoast) {
      this.epoCoastElapsedSec += dtSec;
    }
    if (isEpoCoast && this.tliPlan) {
      const tToTli = this.tliPlan.tTliIgnSec - this.cislunarStep.state.missionTimeSec;
      if (tToTli <= 10.0) {
        this.cislunarMode = "AGC_TLI_TDE_COAST";
        this.triggerContinuousCallout("TLI_GO");
        this.recordEvent(
          "PHASE",
          "info",
          "GO FOR TLI — 10-SECOND COUNTDOWN",
          `Dynamic TLI window reached (Vgo ${this.tliPlan.targetVgoMps.toFixed(1)} m/s, ${Math.round(this.propTree.s4bPropKg)} kg S-IVB propellant).`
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
        ? Math.max(0, this.tliPlan.tTliIgnSec - result.state.missionTimeSec)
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

    // Check continuous state-machine transitions after AGC & physics step
    this.evaluateCislunarModeTransitions(dtSec);

    return mctsAdvanced;
  }

  private evaluateCislunarModeTransitions(dtSec: number): void {
    const { phase } = this.cislunarComputer.readProgramState();
    const state = this.cislunarStep.state;
    const cis = this.cislunarStep.cislunar;

    if (this.cislunarMode === "AGC_TLI_TDE_COAST") {
      // Optional post-TD&E SPS TLI completion burn if S-IVB depleted slightly short
      if (
        phase === "TRANSLUNAR_COAST" &&
        cis.stackConfig === "CSM_LM_DOCKED" &&
        !this.spsCompletionDone &&
        this.tliPlan
      ) {
        this.spsCompletionDone = true;
        const comp = computeSpsTliCompletionDeltaVEci(
          state.positionEnuM,
          state.velocityEnuMps,
          this.tliPlan.targetTransferEnergyJPerKg
        );
        if (comp.deltaVMagMps > 0.5 && cis.spsPropellantKg > 500) {
          this.startManagedSpsManeuver(
            "SPS_TLI_COMPLETION",
            "SPS TLI COMPLETION",
            vecNormalize(comp.deltaVEciMps, [1, 0, 0]),
            comp.deltaVMagMps
          );
          return;
        }
      }

      // Scheduled Translunar MCC-2 midcourse correction (~26 h post-TLI)
      if (
        phase === "TRANSLUNAR_COAST" &&
        !this.mcc2Completed &&
        this.mcc2ScheduledTimeSec !== null &&
        state.missionTimeSec >= this.mcc2ScheduledTimeSec
      ) {
        this.mcc2Completed = true;
        const targetOutOfPlaneM = computeApollo11FarSidePeriluneOutOfPlaneM(
          APOLLO11_TARGET_PERILUNE_ALT_M,
          APOLLO11_PDI_DOWNRANGE_ARC_M
        );
        const mcc2 = computeMcc2DeltaVEci(
          state.positionEnuM,
          state.velocityEnuMps,
          state.missionTimeSec,
          APOLLO11_TARGET_PERILUNE_ALT_M,
          this.moonPlane,
          this.perturbations,
          targetOutOfPlaneM
        );
        this.mcc2DeltaVMps = mcc2.deltaVMagMps;
        if (mcc2.deltaVMagMps > 0.1 && cis.spsPropellantKg > 500) {
          this.cislunarCrew.scheduleProcedure({
            id: "cont-mcc2-n40",
            missionTimeSec: state.missionTimeSec + 0.5,
            keys: CONTINUOUS_MILESTONE_KEYS.MCC2_BURN,
          });
          this.triggerContinuousCallout("MCC2_BURN");
          this.startManagedSpsManeuver(
            "MCC2_BURN",
            "MCC-2 MIDCOURSE CORRECTION",
            vecNormalize(mcc2.deltaVEciMps, [1, 0, 0]),
            mcc2.deltaVMagMps
          );
          return;
        }
      }

      // Entering P40 LOI-1 approach/burn
      if (phase === "LOI_BURN") {
        this.cislunarMode = "LOI1_AGC";
        if (this.isDynamicContinuousCislunar) {
          this.cislunarCrew.scheduleProcedure({
            id: "cont-loi1-n40",
            missionTimeSec: state.missionTimeSec + 0.5,
            keys: CONTINUOUS_MILESTONE_KEYS.LOI1_APPROACH,
          });
        }
      }
    }

    if (this.cislunarMode === "LOI1_AGC" && phase === "LUNAR_ORBIT" && !this.loi1CaptureChecked) {
      this.loi1CaptureChecked = true;
      const elems = computeLunarOrbitElements(
        state.positionEnuM,
        state.velocityEnuMps,
        state.missionTimeSec,
        this.moonPlane
      );

      // If arrival hyperbolic excess speed left apolune high (> 500 km) or uncaptured, execute immediate capture trim
      if (!elems.isClosedOrbit || elems.apoluneAltM > 500_000) {
        const moon = getMoonStateInPlaneEci(state.missionTimeSec, this.moonPlane);
        const rRel = vecSub(state.positionEnuM, moon.positionEciM);
        const vRel = vecSub(state.velocityEnuMps, moon.velocityEciMps);
        const r = Math.max(vecNorm(rRel), MOON_RADIUS + 10_000);
        const rApTarget = MOON_RADIUS + 315_000;
        const aTarget = 0.5 * (r + rApTarget);
        const vTarget = Math.sqrt(Math.max(0, MOON_MU * (2 / r - 1 / aTarget)));
        const dvTrim = Math.max(0, vecNorm(vRel) - vTarget);
        if (dvTrim > 2.0 && cis.spsPropellantKg > 500) {
          this.startManagedSpsManeuver(
            "LOI2_BURN",
            "LOI-1 CAPTURE TRIM",
            vecNormalize(vecScale(vRel, -1), [1, 0, 0]),
            dvTrim
          );
          return;
        }
      }

      // Coast forward in captured lunar orbit to next perilune for LOI-2 circularization & plane alignment
      this.cislunarMode = "LOI2_COAST";
      this.loi2PrevVr = Number.POSITIVE_INFINITY;
      this.loi2CoastElapsedSec = 0;
      this.recordEvent(
        "PHASE",
        "info",
        "COASTING TO LOI-2 PERILUNE",
        `Captured lunar orbit (${Math.round(elems.periluneAltM / 1000)} x ${Math.round(elems.apoluneAltM / 1000)} km); coasting to perilune for LOI-2 circularization.`
      );
      return;
    }

    if (this.cislunarMode === "LOI2_COAST") {
      this.loi2CoastElapsedSec += dtSec;
      this.updateLoi2PeriluneTracker();
      return;
    }

    if (this.cislunarMode === "CIRCULAR_ORBIT") {
      this.checkCircularOrbitUndockingWindow();
    }
  }

  private updateLoi2PeriluneTracker(): void {
    const state = this.cislunarStep.state;
    const moon = getMoonStateInPlaneEci(state.missionTimeSec, this.moonPlane);
    const rRel = vecSub(state.positionEnuM, moon.positionEciM);
    const vRel = vecSub(state.velocityEnuMps, moon.velocityEciMps);
    const vr = vecDot(vRel, vecNormalize(rRel));

    const hitPerilune =
      (this.loi2PrevVr < 0 && vr >= 0) || (this.loi2CoastElapsedSec > 7_800 && Math.abs(vr) < 5);
    this.loi2PrevVr = vr;

    if (!hitPerilune) return;

    const loi2Plan = computeLoi2CircularizationDeltaVMci(
      rRel,
      vRel,
      this.moonPlane,
      true,
      APOLLO11_PDI_DOWNRANGE_ARC_M
    );
    this.doiTriggerLonRad = loi2Plan.doiTriggerLonRad;

    if (loi2Plan.deltaVMagMps > 1.0 && this.cislunarStep.cislunar.spsPropellantKg > 300) {
      this.cislunarCrew.scheduleProcedure({
        id: "cont-loi2-n40",
        missionTimeSec: state.missionTimeSec + 0.5,
        keys: CONTINUOUS_MILESTONE_KEYS.LOI2_BURN,
      });
      this.triggerContinuousCallout("LOI2_BURN");
      this.startManagedSpsManeuver(
        "LOI2_BURN",
        "LOI-2 CIRCULARIZATION",
        vecNormalize(loi2Plan.deltaVMciMps, [1, 0, 0]),
        loi2Plan.deltaVMagMps
      );
    } else {
      this.enterCircularLunarOrbit();
    }
  }

  private startManagedSpsManeuver(
    mode: "SPS_TLI_COMPLETION" | "MCC2_BURN" | "LOI2_BURN",
    label: string,
    targetDirEci: Vec3,
    targetDvMps: number
  ): void {
    this.cislunarMode = mode;
    this.activeSpsManeuver = {
      label,
      targetDirEci: vecNormalize(targetDirEci, [1, 0, 0]),
      targetDvMps,
      dvDoneMps: 0,
      slewElapsedSec: 0,
      aligned: false,
      burnStarted: false,
    };
    this.recordEvent(
      "PROP",
      "info",
      `${label} INITIATED`,
      `Slewing CSM+LM to burn attitude for ${targetDvMps.toFixed(2)} m/s AJ10-137 SPS maneuver.`
    );
  }

  private stepManagedSpsBurnTick(dtSec: number): number {
    const man = this.activeSpsManeuver;
    if (!man) {
      this.cislunarMode = "AGC_TLI_TDE_COAST";
      return 0;
    }

    const state = this.cislunarStep.state;
    const cis = this.cislunarStep.cislunar;
    const engineStop = this.cislunarComputer.switches.input.engineStop;
    const qDesired = buildCislunarAttitude(man.targetDirEci, this.moonPlane.basisZ);
    const err = computeBodyAttitudeErrorRad(state.attitude, qDesired);
    const omega = state.angularVelocityBodyRadPerSec;

    const bodyZ = quatRotateVec(state.attitude, [0, 0, 1]);
    const alignErrRad = Math.acos(clamp(vecDot(bodyZ, man.targetDirEci), -1, 1));
    const rateNorm = vecNorm(omega);

    let actuatorCmd: CislunarActuatorCommand;

    if (engineStop) {
      actuatorCmd = {
        engineId: "NONE",
        ignited: false,
        gimbalPitchRad: 0,
        gimbalYawRad: 0,
        rcsTorqueCmdBodyNm: ZERO_VEC3,
        rcsTranslationCmdBodyN: ZERO_VEC3,
        vgoMps: 0,
        ptcRollActive: false,
      };
    } else if (this.operationMode === "MANUAL") {
      actuatorCmd = this.cislunarComputer.readActuators();
    } else if (!man.aligned) {
      man.slewElapsedSec += dtSec;
      if ((alignErrRad < 1.8 * DEG_TO_RAD && rateNorm < 0.015) || man.slewElapsedSec >= 85.0) {
        man.aligned = true;
      }

      // Square-root phase-plane rate-limited pure-couple SM RCS slew
      const alphaMax = 0.0012;
      const maxRate = 0.055;
      const slewTorque = (eAxis: number, wAxis: number, maxT: number): number => {
        const wCmd =
          Math.sign(eAxis) * Math.min(maxRate, Math.sqrt(2 * 0.55 * alphaMax * Math.abs(eAxis)));
        return clamp(240_000 * (wCmd - wAxis), -maxT, maxT);
      };
      actuatorCmd = {
        engineId: "NONE",
        ignited: false,
        gimbalPitchRad: 0,
        gimbalYawRad: 0,
        rcsTorqueCmdBodyNm: [
          slewTorque(err[0], omega[0], SM_RCS_MAX_TORQUE_XY_NM),
          slewTorque(err[1], omega[1], SM_RCS_MAX_TORQUE_XY_NM),
          slewTorque(err[2], omega[2], SM_RCS_MAX_TORQUE_Z_NM),
        ],
        rcsTranslationCmdBodyN: ZERO_VEC3,
        vgoMps: man.targetDvMps,
        ptcRollActive: false,
      };
    } else {
      if (!man.burnStarted) {
        man.burnStarted = true;
        this.recordEvent(
          "PROP",
          "success",
          `${man.label} — SPS IGNITION`,
          `AJ10-137 SPS ignited for ${man.targetDvMps.toFixed(2)} m/s burn.`
        );
      }

      const dvRem = Math.max(0, man.targetDvMps - man.dvDoneMps);
      const aMax = CSM_SPEC.spsThrustVacN / Math.max(state.mass.totalMassKg, 1_000);
      const throttle = clamp(dvRem / (aMax * dtSec), 0.05, 1.0);
      const gMax = CSM_SPEC.spsGimbalMaxRad;

      actuatorCmd = {
        engineId: "SPS",
        ignited: true,
        throttleCmd: throttle,
        gimbalPitchRad: clamp(0.8 * err[1] - 2.4 * omega[1], -gMax, gMax),
        gimbalYawRad: clamp(0.8 * err[0] - 2.4 * omega[0], -gMax, gMax),
        rcsTorqueCmdBodyNm: [
          0,
          0,
          clamp(
            12_000 * err[2] - 40_000 * omega[2],
            -SM_RCS_MAX_TORQUE_Z_NM,
            SM_RCS_MAX_TORQUE_Z_NM
          ),
        ],
        rcsTranslationCmdBodyN: ZERO_VEC3,
        vgoMps: dvRem,
        ptcRollActive: false,
      };
    }

    const mBefore = state.mass.totalMassKg;
    const result = this.cislunarPhysics.step(dtSec, actuatorCmd);
    this.cislunarStep = result;
    this.syncPropTreeFromCislunar();

    if (!engineStop && result.cislunar.engineIgnited && result.state.mass.totalMassKg < mBefore) {
      man.dvDoneMps +=
        CSM_SPEC.spsIspVacSec * STANDARD_G0 * Math.log(mBefore / result.state.mass.totalMassKg);
    }

    // Keep CMC AGC synchronized across hardware counters & channels (zero erasable writes!)
    this.cislunarComputer.pushSensors(
      result.state,
      result.pipaDeltaPulses,
      result.cislunar,
      this.lvdcSeco2HandedOff,
      false,
      null
    );
    const mctsAdvanced = this.advanceFixedAgcTick(dtSec);
    this.cislunarComputer.recordTelemetry(mctsAdvanced);
    this.eventRecorder.recordPosition(result.state.positionEnuM);

    // Check crew ENGINE_STOP, burn completion, or propellant floor
    if (
      engineStop ||
      (man.aligned &&
        (man.dvDoneMps >= man.targetDvMps - 0.02 || result.cislunar.spsPropellantKg <= 100))
    ) {
      this.finishManagedSpsManeuver(man, cis.spsPropellantKg);
    }

    return mctsAdvanced;
  }

  private finishManagedSpsManeuver(man: SpsManeuverState, _prevSpsKg: number): void {
    const completedMode = this.cislunarMode;
    this.activeSpsManeuver = null;

    // Issue one zero-thrust snapshot refresh cleanly
    this.cislunarStep = this.cislunarPhysics.step(0, {
      engineId: "NONE",
      ignited: false,
      gimbalPitchRad: 0,
      gimbalYawRad: 0,
      rcsTorqueCmdBodyNm: ZERO_VEC3,
      rcsTranslationCmdBodyN: ZERO_VEC3,
      vgoMps: 0,
    });
    this.refreshCislunarPrediction(true);

    this.recordEvent(
      "PROP",
      "success",
      `${man.label} COMPLETE`,
      `SPS cutoff after ${man.dvDoneMps.toFixed(2)} m/s (${Math.round(this.propTree.spsPropKg)} kg SPS prop remaining).`
    );

    if (completedMode === "SPS_TLI_COMPLETION" || completedMode === "MCC2_BURN") {
      this.cislunarMode = "AGC_TLI_TDE_COAST";
      return;
    }

    if (completedMode === "LOI2_BURN") {
      // If this was a LOI-1 capture trim (doiTriggerLonRad not set yet), proceed to LOI2_COAST;
      // otherwise circularization + Tranquility plane alignment is complete!
      if (this.doiTriggerLonRad === null) {
        this.cislunarMode = "LOI2_COAST";
        this.loi2PrevVr = Number.POSITIVE_INFINITY;
        this.loi2CoastElapsedSec = 0;
      } else {
        this.enterCircularLunarOrbit();
      }
    }
  }

  private enterCircularLunarOrbit(): void {
    const state = this.cislunarStep.state;
    const elems = computeLunarOrbitElements(
      state.positionEnuM,
      state.velocityEnuMps,
      state.missionTimeSec,
      this.moonPlane
    );
    this.cislunarMode = "CIRCULAR_ORBIT";
    const tToUndock = this.estimateTimeToUndockingSec();
    this.doiWindowSec = tToUndock !== null ? state.missionTimeSec + tToUndock + 40 : null;
    this.recordEvent(
      "PHASE",
      "success",
      "CIRCULAR LUNAR ORBIT — STATIO TRANQUILLITATIS PLANE",
      `Circularized at ${Math.round(elems.periluneAltM / 1000)} x ${Math.round(elems.apoluneAltM / 1000)} km retrograde; aligned for LM-5 Eagle undocking & DOI.`
    );
  }

  private checkCircularOrbitUndockingWindow(): void {
    const tToUndock = this.estimateTimeToUndockingSec();
    if (tToUndock !== null) {
      this.doiWindowSec = this.cislunarStep.state.missionTimeSec + tToUndock + 40;
      if (tToUndock <= 0) {
        this.beginLmUndocking();
      }
    }
  }

  private beginLmUndocking(): void {
    const state = this.cislunarStep.state;
    const moon = getMoonStateInPlaneEci(state.missionTimeSec, this.moonPlane);
    const rRel = vecSub(state.positionEnuM, moon.positionEciM);
    const vRel = vecSub(state.velocityEnuMps, moon.velocityEciMps);
    const uR = vecNormalize(rRel, this.moonPlane.basisX);
    const lmAtt = buildCislunarAttitude(vecScale(vRel, -1), vecScale(this.moonPlane.basisZ, -1));
    const csmAtt = buildCislunarAttitude(vRel, this.moonPlane.basisZ);

    this.propTree.lmUndocked = true;
    this.propTree.lmGearDeployFrac = 0;
    this.gearDeployElapsedSec = 0;
    this.gearLockedLogged = false;
    this.undockElapsedSec = 0;

    // LM-5 Eagle begins free flight from exact orbital state (zero velocity/position discontinuity!)
    this.lmOrbital = {
      posEci: state.positionEnuM,
      velEci: state.velocityEnuMps,
      attitude: lmAtt,
      omegaBody: ZERO_VEC3,
    };
    // CSM-107 Columbia separates gently upward (+3 m, +0.12 m/s radial) and continues in ~110 km orbit
    this.csmOrbital = {
      posEci: vecAddScaled(state.positionEnuM, uR, 3.0),
      velEci: vecAddScaled(state.velocityEnuMps, uR, 0.12),
      attitude: csmAtt,
      omegaBody: ZERO_VEC3,
    };
    this.lmOrbitalTimeSec = state.missionTimeSec;
    this.lmOrbitalGetSec = state.getSec;
    this.cislunarMode = "LM_UNDOCKING";
    this.hasLiveCsmCompanion = true;
    this.cachedPredictedArc = predictOrbitalLunarArcEci(
      this.lmOrbital.posEci,
      this.lmOrbital.velEci,
      this.lmOrbitalTimeSec,
      3_600,
      this.moonPlane,
      this.perturbations
    );

    this.cislunarCrew.scheduleProcedure({
      id: "cont-undock-n81",
      missionTimeSec: this.lmOrbitalTimeSec + 1.0,
      keys: CONTINUOUS_MILESTONE_KEYS.LM_UNDOCKING,
    });
    this.triggerContinuousCallout("LM_UNDOCKING");
    this.recordEvent(
      "STAGE",
      "success",
      "LM-5 EAGLE UNDOCKING — COLUMBIA & EAGLE SEPARATE",
      `LM-5 Eagle undocked from CSM-107 Columbia at alt ${(this.cislunarStep.cislunar.moonAltitudeM / 1000).toFixed(1)} km; unfolding landing gear.`
    );
  }

  private stepLmOrbitalTick(dtSec: number): number {
    const lm = this.lmOrbital!;
    const csm = this.csmOrbital!;

    if (this.cislunarMode === "LM_UNDOCKING") {
      this.undockElapsedSec += dtSec;
      this.gearDeployElapsedSec += dtSec;
      this.propTree.lmGearDeployFrac = clamp(
        this.gearDeployElapsedSec / LM_GEAR_DEPLOY_DURATION_SEC,
        0,
        1
      );

      if (!this.gearLockedLogged && this.propTree.lmGearDeployFrac >= 1.0) {
        this.gearLockedLogged = true;
        this.triggerContinuousCallout("GEAR_DEPLOYED");
        this.recordEvent(
          "STAGE",
          "success",
          "LANDING GEAR DEPLOYED & LOCKED",
          "LM-5 Eagle four-leg landing gear unfolded (100%) and locked; armed for DOI burn."
        );
      }

      const nextLm = rk4Step3BodyPointMass(
        lm.posEci,
        lm.velEci,
        this.lmOrbitalTimeSec,
        dtSec,
        this.moonPlane,
        this.perturbations
      );
      const nextCsm = rk4Step3BodyPointMass(
        csm.posEci,
        csm.velEci,
        this.lmOrbitalTimeSec,
        dtSec,
        this.moonPlane,
        this.perturbations
      );
      this.lmOrbitalTimeSec += dtSec;
      this.lmOrbitalGetSec += dtSec;
      lm.posEci = nextLm.pos;
      lm.velEci = nextLm.vel;
      csm.posEci = nextCsm.pos;
      csm.velEci = nextCsm.vel;

      const moon = getMoonStateInPlaneEci(this.lmOrbitalTimeSec, this.moonPlane);
      const rRel = vecSub(lm.posEci, moon.positionEciM);
      const vRel = vecSub(lm.velEci, moon.velocityEciMps);
      lm.attitude = buildCislunarAttitude(vecScale(vRel, -1), vecScale(this.moonPlane.basisZ, -1));
      csm.attitude = buildCislunarAttitude(
        vecSub(csm.velEci, moon.velocityEciMps),
        this.moonPlane.basisZ
      );

      // Trigger DOI burn automatically in AUTO once landing gear is deployed & we cross DOI longitude
      if (
        this.propTree.lmGearDeployFrac >= 1.0 &&
        this.operationMode === "AUTO" &&
        !this.cislunarComputer.switches.input.engineStop
      ) {
        let readyForDoi = this.undockElapsedSec >= 35.0;
        if (this.doiTriggerLonRad !== null) {
          const lonNow = Math.atan2(
            vecDot(rRel, this.moonPlane.basisY),
            vecDot(rRel, this.moonPlane.basisX)
          );
          const lonAhead = wrapAngleRad(lonNow - this.doiTriggerLonRad);
          if (lonAhead <= 0.002) {
            readyForDoi = true;
          }
        }
        if (readyForDoi) {
          const doiPlan = computeDoiBurnDeltaVMci(rRel, vRel, APOLLO11_DOI_PERILUNE_ALT_M);
          this.doiPlan = doiPlan;
          this.doiBurnDirMci = vecNormalize(doiPlan.deltaVMciMps, [1, 0, 0]);
          this.doiTargetDvMps = doiPlan.deltaVMagMps;
          this.doiDvDoneMps = 0;
          this.doiBurnDurationSec = 0;
          this.doiDpsIgnited = true;
          this.doiDpsThrottle = DOI_DPS_THROTTLE;
          this.doiWindowSec = this.lmOrbitalTimeSec;
          this.cislunarMode = "DOI_BURN";

          this.cislunarCrew.scheduleProcedure({
            id: "cont-doi-n40",
            missionTimeSec: this.lmOrbitalTimeSec + 0.5,
            keys: CONTINUOUS_MILESTONE_KEYS.DOI_BURN,
          });
          this.triggerContinuousCallout("DOI_IGNITION");
          this.recordEvent(
            "PROP",
            "success",
            "DOI IGNITION — LM-5 EAGLE DPS",
            `Descent Orbit Insertion retrograde burn (${doiPlan.deltaVMagMps.toFixed(2)} m/s) lowering perilune to ${(doiPlan.targetPeriluneAltM / 1000).toFixed(2)} km.`
          );
        }
      }
    } else if (this.cislunarMode === "DOI_BURN") {
      // Real finite LM-5 Eagle DPS retrograde burn consuming carried lmDpsFuelKg / lmDpsOxKg
      const dpsPropAvailKg = this.propTree.lmDpsFuelKg + this.propTree.lmDpsOxKg;
      const engineStop = this.cislunarComputer.switches.input.engineStop;
      const manualThrottleOverride = this.cislunarComputer.switches.input.throttleOverride;
      const lmMassBefore = LM5_DRY_PLUS_ASCENT_KG + dpsPropAvailKg + this.propTree.lmRcsPropKg;
      const dvRem = Math.max(0, this.doiTargetDvMps - this.doiDvDoneMps);
      const aMax = DPS_MAX_THRUST_N / Math.max(lmMassBefore, 2_000);

      let throttle = 0;
      let ignited = false;
      if (!engineStop && dpsPropAvailKg > 1e-6) {
        if (this.operationMode === "MANUAL") {
          throttle = manualThrottleOverride !== null ? clamp(manualThrottleOverride, 0, 1) : 0;
          ignited = throttle > 0.01;
        } else {
          throttle = clamp(Math.min(DOI_DPS_THROTTLE, dvRem / (aMax * dtSec)), 0.05, 1.0);
          ignited = true;
        }
      }

      const thrustN = ignited ? DPS_MAX_THRUST_N * throttle : 0;
      const mdot = ignited ? thrustN / (DPS_ISP_MAX_SEC * STANDARD_G0) : 0;
      const thrustAccel = ignited
        ? vecScale(this.doiBurnDirMci, thrustN / Math.max(lmMassBefore, 2_000))
        : ZERO_VEC3;

      this.doiDpsIgnited = ignited;
      this.doiDpsThrottle = ignited ? throttle : 0;
      this.doiDpsThrustN = thrustN;
      if (ignited) {
        this.doiBurnDurationSec += dtSec;
      }

      const nextLm = rk4Step3BodyPointMass(
        lm.posEci,
        lm.velEci,
        this.lmOrbitalTimeSec,
        dtSec,
        this.moonPlane,
        this.perturbations,
        thrustAccel
      );
      const nextCsm = rk4Step3BodyPointMass(
        csm.posEci,
        csm.velEci,
        this.lmOrbitalTimeSec,
        dtSec,
        this.moonPlane,
        this.perturbations
      );
      this.lmOrbitalTimeSec += dtSec;
      this.lmOrbitalGetSec += dtSec;
      lm.posEci = nextLm.pos;
      lm.velEci = nextLm.vel;
      csm.posEci = nextCsm.pos;
      csm.velEci = nextCsm.vel;

      // Consume exact Aerozine-50 fuel and N2O4 oxidizer at O/F = 1.60
      if (ignited && mdot > 0) {
        const dm = Math.min(dpsPropAvailKg, mdot * dtSec);
        const dFuel = dm / (1 + LM5_DPS_OF_RATIO);
        const dOx = dm - dFuel;
        this.propTree.lmDpsFuelKg = Math.max(0, this.propTree.lmDpsFuelKg - dFuel);
        this.propTree.lmDpsOxKg = Math.max(0, this.propTree.lmDpsOxKg - dOx);

        const lmMassAfter =
          LM5_DRY_PLUS_ASCENT_KG +
          this.propTree.lmDpsFuelKg +
          this.propTree.lmDpsOxKg +
          this.propTree.lmRcsPropKg;
        if (lmMassAfter < lmMassBefore) {
          this.doiDvDoneMps += DPS_ISP_MAX_SEC * STANDARD_G0 * Math.log(lmMassBefore / lmMassAfter);
        }
      }

      const moon = getMoonStateInPlaneEci(this.lmOrbitalTimeSec, this.moonPlane);
      lm.attitude = buildCislunarAttitude(this.doiBurnDirMci, vecScale(this.moonPlane.basisZ, -1));
      csm.attitude = buildCislunarAttitude(
        vecSub(csm.velEci, moon.velocityEciMps),
        this.moonPlane.basisZ
      );

      const dpsRemainingKg = this.propTree.lmDpsFuelKg + this.propTree.lmDpsOxKg;
      if (engineStop || dpsRemainingKg <= 1e-6 || this.doiDvDoneMps >= this.doiTargetDvMps - 0.01) {
        this.doiDpsIgnited = false;
        this.doiDpsThrottle = 0;
        this.doiDpsThrustN = 0;
        this.doiCoastElapsedSec = 0;
        this.doiCoastPrevVr = Number.POSITIVE_INFINITY;
        this.pdiEstimatedTimeSec = this.lmOrbitalTimeSec + (this.doiPlan?.coastToPdiSec ?? 3_420);
        this.cislunarMode = "DOI_COAST_TO_PDI";

        const postElems = computeLunarOrbitElements(
          lm.posEci,
          lm.velEci,
          this.lmOrbitalTimeSec,
          this.moonPlane
        );
        this.cachedPredictedArc = predictOrbitalLunarArcEci(
          lm.posEci,
          lm.velEci,
          this.lmOrbitalTimeSec,
          this.doiPlan?.coastToPdiSec ?? 3_420,
          this.moonPlane,
          this.perturbations
        );
        this.triggerContinuousCallout("DOI_COAST");
        this.recordEvent(
          "PROP",
          engineStop || dpsRemainingKg <= 1e-6 ? "warn" : "success",
          engineStop ? "DOI ABORTED — ENGINE STOP" : "DOI CUTOFF — DESCENT TRANSFER ORBIT",
          `DPS burned ${this.doiDvDoneMps.toFixed(2)} m/s -> perilune ${(postElems.periluneAltM / 1000).toFixed(2)} km (${Math.round(dpsRemainingKg)} kg DPS prop remaining).`
        );
      }
    } else if (this.cislunarMode === "DOI_COAST_TO_PDI") {
      this.stepDoiCoastSubstep(dtSec);
    }

    // Keep CMC AGC monitor ticking cleanly over hardware channels while still in Leg 2
    if (this.activeLeg === "CISLUNAR") {
      const lmState = this.buildLmOrbitalVehicleState();
      const lmCis = this.buildLmOrbitalCislunarTelemetry();
      this.cislunarComputer.pushSensors(lmState, [0, 0, 0], lmCis, true, false, null);
      const mctsAdvanced = this.advanceFixedAgcTick(dtSec);
      this.cislunarComputer.recordTelemetry(mctsAdvanced);
      this.eventRecorder.recordPosition(lm.posEci);
      return mctsAdvanced;
    }

    return 0;
  }

  private stepDoiCoastSubstep(hSec: number): number {
    const lm = this.lmOrbital!;
    const csm = this.csmOrbital!;
    const nextLm = rk4Step3BodyPointMass(
      lm.posEci,
      lm.velEci,
      this.lmOrbitalTimeSec,
      hSec,
      this.moonPlane,
      this.perturbations
    );
    const nextCsm = rk4Step3BodyPointMass(
      csm.posEci,
      csm.velEci,
      this.lmOrbitalTimeSec,
      hSec,
      this.moonPlane,
      this.perturbations
    );
    this.lmOrbitalTimeSec += hSec;
    this.lmOrbitalGetSec += hSec;
    this.doiCoastElapsedSec += hSec;
    lm.posEci = nextLm.pos;
    lm.velEci = nextLm.vel;
    csm.posEci = nextCsm.pos;
    csm.velEci = nextCsm.vel;

    const moon = getMoonStateInPlaneEci(this.lmOrbitalTimeSec, this.moonPlane);
    const rRel = vecSub(lm.posEci, moon.positionEciM);
    const vRel = vecSub(lm.velEci, moon.velocityEciMps);
    lm.attitude = buildCislunarAttitude(vecScale(vRel, -1), vecScale(this.moonPlane.basisZ, -1));
    csm.attitude = buildCislunarAttitude(
      vecSub(csm.velEci, moon.velocityEciMps),
      this.moonPlane.basisZ
    );

    // Refresh predicted descent transfer arc periodically
    this.simTimeSincePredictSec += hSec;
    if (this.simTimeSincePredictSec >= 60.0) {
      this.simTimeSincePredictSec = 0;
      const remHorizon = Math.max(
        60,
        (this.pdiEstimatedTimeSec ?? this.lmOrbitalTimeSec + 600) - this.lmOrbitalTimeSec
      );
      this.cachedPredictedArc = predictOrbitalLunarArcEci(
        lm.posEci,
        lm.velEci,
        this.lmOrbitalTimeSec,
        remHorizon,
        this.moonPlane,
        this.perturbations
      );
    }

    // Detect exact PDI perilune arrival: vRadial crosses from negative to non-negative after ~80% of half-orbit
    const vr = vecDot(vRel, vecNormalize(rRel));
    const minCoastSec = 0.75 * (this.doiPlan?.coastToPdiSec ?? 3_400);
    const reachedPerilune =
      this.doiCoastElapsedSec >= minCoastSec &&
      ((this.doiCoastPrevVr < 0 && vr >= 0) ||
        this.doiCoastElapsedSec >= (this.doiPlan?.coastToPdiSec ?? 3_420) + 120);
    this.doiCoastPrevVr = vr;

    this.eventRecorder.recordPosition(lm.posEci);

    if (reachedPerilune) {
      this.performHandoff2CislunarToDescent();
    }

    return 0;
  }

  private performHandoff2CislunarToDescent(): void {
    const lm = this.lmOrbital!;
    const csm = this.csmOrbital!;
    const tCur = this.lmOrbitalTimeSec;
    const getCur = this.lmOrbitalGetSec;

    const moonAtPdi = getMoonStateInPlaneEci(tCur, this.moonPlane);
    const pdiPosMci = vecSub(lm.posEci, moonAtPdi.positionEciM);
    const pdiVelMci = vecSub(lm.velEci, moonAtPdi.velocityEciMps);
    const csmPosMci = vecSub(csm.posEci, moonAtPdi.positionEciM);
    const csmVelMci = vecSub(csm.velEci, moonAtPdi.velocityEciMps);

    // Face-up retrograde braking attitude matching LmPhysicsEngine / LUMINARY-099 convention
    const pdiAttMci = buildCislunarAttitude(
      vecScale(pdiVelMci, -1),
      vecScale(this.moonPlane.basisZ, -1)
    );
    this.tranquilitySiteEpochLonRad = computeTranquilitySiteEpochLonRad(
      pdiPosMci,
      pdiVelMci,
      tCur,
      this.moonPlane,
      APOLLO11_PDI_DOWNRANGE_ARC_M
    );

    // Exact zero-reset MOON_INERTIAL -> MOON_TRANQUILITY_ENU handoff!
    const handoff = convertLunarOrbitToLmInitial(
      pdiPosMci,
      pdiVelMci,
      pdiAttMci,
      ZERO_VEC3,
      tCur,
      this.moonPlane,
      this.tranquilitySiteEpochLonRad,
      this.propTree,
      {
        getSec: getCur,
        csmStateMci: {
          positionMciM: csmPosMci,
          velocityMciMps: csmVelMci,
          attitudeMci: csm.attitude,
        },
      }
    );

    this.lmVehicle = this.lmPhysics.resetFromExactState(handoff.lmInitial);
    this.pdiStartTimeSec = handoff.lmInitial.missionTimeSec;
    this.hasLiveCsmCompanion = true;
    this.cachedCsmCompanionEnu = handoff.csmCompanion;

    // Power-up Block II LGC (LUMINARY-099-PERILUNE) with ONE-TIME PDI uplink (zero mid-flight writes!)
    this.descentComputer.resetSwitches(
      POWERED_DESCENT_STAGE.defaultControlMode[this.operationMode]
    );
    const { progId, phase } = this.descentComputer.resetWithUplink(
      "PDI_FULL",
      this.lmVehicle,
      [0, 0, 0]
    );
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
      "HANDOFF 2 — POWERED DESCENT INITIATION (PDI)",
      `Zero-reset MCI -> Tranquility ENU handoff complete! LGC ${this.descentComputer.rom.name} powered on in P${progId} at alt ${(this.lmVehicle.altitudeM / 1000).toFixed(2)} km, ${(this.lmVehicle.downrangeToTargetM / 1000).toFixed(1)} km East (${Math.round(this.propTree.lmDpsFuelKg + this.propTree.lmDpsOxKg)} kg DPS prop carried).`
    );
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
    const program = this.cislunarComputer.syncDisplayAlarms();
    if (this.lmOrbital) return;

    const v = this.cislunarStep.state;
    const c = this.cislunarStep.cislunar;

    if (c.engineIgnited && !this.prevCislunarIgnited) {
      this.prevCislunarEngine = c.activeEngine;
      if (this.activeSpsManeuver === null) {
        const label =
          c.activeEngine === "J2_TLI"
            ? "TLI IGNITION — S-IVB J-2"
            : "LOI-1 IGNITION — AJ10-137 SPS";
        if (this.isDynamicContinuousCislunar) {
          this.triggerContinuousCallout(
            c.activeEngine === "J2_TLI" ? "TLI_IGNITION" : "LOI1_IGNITION"
          );
        }
        this.recordEvent(
          "PROP",
          "success",
          label,
          `${c.activeEngine} ignited at T+${v.missionTimeSec.toFixed(1)} s (${(c.engineThrustN / 1000).toFixed(1)} kN thrust).`
        );
      }
    } else if (c.engineIgnited) {
      this.prevCislunarEngine = c.activeEngine;
    } else if (!c.engineIgnited && this.prevCislunarIgnited) {
      if (this.activeSpsManeuver === null) {
        const label =
          this.prevCislunarEngine === "J2_TLI"
            ? "SECO-2 — TRANSLUNAR INJECTION COMPLETE"
            : "SPS SECO — LUNAR ORBIT CAPTURE";
        if (this.isDynamicContinuousCislunar) {
          this.triggerContinuousCallout(
            this.prevCislunarEngine === "J2_TLI" ? "TLI_SECO2" : "LOI1_SECO"
          );
        }
        this.recordEvent(
          "PROP",
          "success",
          label,
          `Closed-loop PIPA VG cutoff at T+${v.missionTimeSec.toFixed(1)} s, Earth speed ${c.earthSpeedMps.toFixed(1)} m/s.`
        );
        this.refreshCislunarPrediction(true);
      }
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
          "Passed behind the Moon — Earth occulted; CMC P40 flying autonomous LOI-1."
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

    if (program.phase !== this.prevCislunarPhase) {
      if (program.phase === "LUNAR_ORBIT") {
        this.recordEvent(
          "PHASE",
          "success",
          "LUNAR ORBIT ACHIEVED",
          `Captured into closed lunar orbit at alt ${(c.moonAltitudeM / 1000).toFixed(1)} km, SPS prop ${Math.round(c.spsPropellantKg)} kg remaining.`
        );
      } else if (program.phase === "LOI_BURN") {
        this.recordEvent(
          "PHASE",
          "info",
          "CMC PROGRAM P40 — LOI-1",
          "Autonomous retrograde slew and AJ10-137 SPS lunar orbit insertion initiated."
        );
      } else if (program.phase === "TRANSLUNAR_COAST") {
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
      this.prevCislunarPhase = program.phase;
    }
  }

  private getEffectiveCislunarPhase(): GuidancePhase {
    switch (this.cislunarMode) {
      case "EPO_COAST":
        return "EARTH_ORBIT";
      case "SPS_TLI_COMPLETION":
      case "MCC2_BURN":
        return "MCC_BURN";
      case "LOI2_BURN":
        return "LOI_BURN";
      case "LOI2_COAST":
      case "CIRCULAR_ORBIT":
        return "LUNAR_ORBIT";
      case "LM_UNDOCKING":
        return "LM_UNDOCKING";
      case "DOI_BURN":
      case "DOI_COAST_TO_PDI":
        return "DOI_BURN";
      default:
        return this.cislunarComputer.readProgramState().phase;
    }
  }

  private estimateTimeToNextCislunarEventSec(): number | null {
    if (this.cislunarMode === "EPO_COAST" && this.tliPlan) {
      return Math.max(0, this.tliPlan.tTliIgnSec - this.cislunarStep.state.missionTimeSec);
    }
    if (this.cislunarMode === "AGC_TLI_TDE_COAST") {
      if (!this.mcc2Completed && this.mcc2ScheduledTimeSec !== null) {
        return Math.max(0, this.mcc2ScheduledTimeSec - this.cislunarStep.state.missionTimeSec);
      }
      return null;
    }
    if (this.cislunarMode === "LOI2_COAST") {
      return this.estimateTimeToNextPeriluneSec();
    }
    if (this.cislunarMode === "CIRCULAR_ORBIT") {
      return this.estimateTimeToUndockingSec();
    }
    if (this.cislunarMode === "DOI_COAST_TO_PDI" && this.pdiEstimatedTimeSec !== null) {
      return Math.max(0, this.pdiEstimatedTimeSec - this.lmOrbitalTimeSec);
    }
    return null;
  }

  private estimateTimeToNextPeriluneSec(): number | null {
    const state = this.cislunarStep.state;
    const elems = computeLunarOrbitElements(
      state.positionEnuM,
      state.velocityEnuMps,
      state.missionTimeSec,
      this.moonPlane
    );
    if (!elems.isClosedOrbit || !Number.isFinite(elems.semiMajorAxisM)) return null;
    const periodSec = 2 * Math.PI * Math.sqrt(elems.semiMajorAxisM ** 3 / MOON_MU);
    const moon = getMoonStateInPlaneEci(state.missionTimeSec, this.moonPlane);
    const rRel = vecSub(state.positionEnuM, moon.positionEciM);
    const vRel = vecSub(state.velocityEnuMps, moon.velocityEciMps);
    const r = Math.max(vecNorm(rRel), MOON_RADIUS + 1_000);
    const vr = vecDot(vRel, vecNormalize(rRel));
    if (elems.eccentricity < 0.005) {
      return Math.max(0, 0.25 * periodSec - this.loi2CoastElapsedSec);
    }
    const cosE = clamp((1 - r / elems.semiMajorAxisM) / elems.eccentricity, -1, 1);
    let E = Math.acos(cosE);
    if (vr < 0) E = 2 * Math.PI - E;
    const M = E - elems.eccentricity * Math.sin(E);
    const remM = 2 * Math.PI - M;
    return (remM / (2 * Math.PI)) * periodSec;
  }

  private estimateTimeToUndockingSec(): number | null {
    if (this.doiTriggerLonRad === null) return 0;
    const state = this.cislunarStep.state;
    const moon = getMoonStateInPlaneEci(state.missionTimeSec, this.moonPlane);
    const rRel = vecSub(state.positionEnuM, moon.positionEciM);
    const r = Math.max(vecNorm(rRel), MOON_RADIUS + 10_000);
    const lonNow = Math.atan2(
      vecDot(rRel, this.moonPlane.basisY),
      vecDot(rRel, this.moonPlane.basisX)
    );
    const rawDiff = wrapAngleRad(lonNow - this.doiTriggerLonRad);
    const retroLonAhead = rawDiff >= 0 ? rawDiff : rawDiff + 2 * Math.PI;
    const angularRate = Math.sqrt(MOON_MU / r ** 3);
    const timeToDoi = retroLonAhead / angularRate;
    return timeToDoi - 40.0;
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
        this.moonPlane,
        this.perturbations
      );
      this.csmOrbital.posEci = nextCsm.pos;
      this.csmOrbital.velEci = nextCsm.vel;
      const moonNow = getMoonStateInPlaneEci(this.lmVehicle.missionTimeSec, this.moonPlane);
      const csmPosMci = vecSub(this.csmOrbital.posEci, moonNow.positionEciM);
      const csmVelMci = vecSub(this.csmOrbital.velEci, moonNow.velocityEciMps);
      this.csmOrbital.attitude = buildCislunarAttitude(csmVelMci, this.moonPlane.basisZ);
      const csmEnu = moonInertialToTranquilityEnu(
        csmPosMci,
        csmVelMci,
        this.csmOrbital.attitude,
        this.lmVehicle.missionTimeSec,
        this.moonPlane,
        this.tranquilitySiteEpochLonRad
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
      tliWindowSec: this.tliPlan ? this.tliPlan.tTliIgnSec : null,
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
    const moon = getMoonStateInPlaneEci(this.lmOrbitalTimeSec, this.moonPlane);
    const rRel = vecSub(lm.posEci, moon.positionEciM);
    const vRel = vecSub(lm.velEci, moon.velocityEciMps);
    const moonDist = vecNorm(rRel);
    const moonAlt = moonDist - MOON_RADIUS;
    const uUp = vecNormalize(rRel, [0, 0, 1]);
    const vr = vecDot(vRel, uUp);
    const vh = vecNorm(vecAddScaled(vRel, uUp, -vr));
    const mass = computeLmMassProperties(
      this.propTree.lmDpsFuelKg,
      this.propTree.lmDpsOxKg,
      this.propTree.lmRcsPropKg,
      this.perturbations.cgShiftWithBurn
    );
    const dpsPropTotal = this.propTree.lmDpsFuelKg + this.propTree.lmDpsOxKg;
    const dpsPropInit = LM5_DPS_FUEL_INITIAL_KG + LM5_DPS_OXIDIZER_INITIAL_KG;
    const mdot =
      this.doiDpsIgnited && this.doiDpsThrustN > 0
        ? this.doiDpsThrustN / (DPS_ISP_MAX_SEC * STANDARD_G0)
        : 0;

    return {
      ...this.cislunarStep.state,
      missionTimeSec: this.lmOrbitalTimeSec,
      getSec: this.lmOrbitalGetSec,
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
        hoverSecondsRemaining: mdot > 1e-6 ? dpsPropTotal / mdot : 0,
        rcsPropellantKg: this.propTree.lmRcsPropKg,
        rcsPropellantInitialKg: LM5_RCS_PROP_INITIAL_KG,
        sloshAngleRad: [0, 0],
        lowLevelLight: dpsPropTotal < 400,
      },
      dps: {
        armed: true,
        ignited: this.doiDpsIgnited,
        throttleCmd: this.doiDpsThrottle,
        throttleActual: this.doiDpsIgnited ? this.doiDpsThrottle : 0,
        thrustN: this.doiDpsThrustN,
        massFlowKgPerSec: mdot,
        ispSec: this.doiDpsIgnited ? DPS_ISP_MAX_SEC : 0,
        gimbalPitchRad: 0,
        gimbalRollRad: 0,
        gimbalPitchCmdRad: 0,
        gimbalRollCmdRad: 0,
        chamberTempK: this.doiDpsIgnited ? 3_050 : 280,
        exhaustPlumeFactor: this.doiDpsIgnited ? this.doiDpsThrottle : 0,
      },
      rcsJets: this.cislunarStep.state.rcsJets.map((jet) =>
        jet.firing || jet.dutyCycle > 0 || jet.thrustN > 0
          ? { ...jet, firing: false, dutyCycle: 0, thrustN: 0 }
          : jet
      ),
    };
  }

  private buildLmOrbitalCislunarTelemetry(): CislunarTelemetry {
    const lm = this.lmOrbital!;
    const moon = getMoonStateInPlaneEci(this.lmOrbitalTimeSec, this.moonPlane);
    const rRel = vecSub(lm.posEci, moon.positionEciM);
    const vRel = vecSub(lm.velEci, moon.velocityEciMps);
    const moonDist = vecNorm(rRel);
    const elems = computeLunarOrbitElements(
      lm.posEci,
      lm.velEci,
      this.lmOrbitalTimeSec,
      this.moonPlane
    );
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
      vgoMps:
        this.cislunarMode === "DOI_BURN" ? Math.max(0, this.doiTargetDvMps - this.doiDvDoneMps) : 0,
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

    const klumpp = this.cislunarComputer.readGuidance(vehicle, cislunar);
    const dap = this.cislunarComputer.readDap();
    const { controlMode, input } = this.cislunarComputer.switches;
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
    this.moonPlane = createApollo11InclinedMoonPlane();
    this.tranquilitySiteEpochLonRad = 0;

    const bundle = createAscentRendezvousPresetState(preset, this.moonPlane);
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
      this.ascentPhysics.loadPreset(preset);
      this.ascentStep = this.ascentPhysics.step(0);
      const ascState = this.ascentStep.state;
      this.ascentLastDesiredAttEnuOrMci = ascState.attitude;
      this.ascentCrew.resetDynamic(ascState.missionTimeSec);

      const basis0 = getTranquilityBasisMci(
        ascState.missionTimeSec,
        this.moonPlane,
        this.tranquilitySiteEpochLonRad
      );
      const csmH = vecNormalize(
        vecCross(bundle.csmPosMciM, bundle.csmVelMciMps),
        vecScale(this.moonPlane.basisZ, -1)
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
          this.moonPlane,
          this.tranquilitySiteEpochLonRad,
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
      const { progId } = this.descentComputer.resetWithUplink(preset, initVeh, [0, 0, 0]);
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
      this.moonPlane,
      this.perturbations.j2Gravity
    );

    const initOrbVeh = this.buildAscentOrbitVehicleState();
    const { progId } = this.descentComputer.resetWithUplink(preset, initOrbVeh, [0, 0, 0]);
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
      const moonNow = getMoonStateInPlaneEci(tCur, this.moonPlane);
      const csmPosMci = vecSub(this.csmOrbital.posEci, moonNow.positionEciM);
      const csmVelMci = vecSub(this.csmOrbital.velEci, moonNow.velocityEciMps);
      this.ascentOrbitCsm = {
        posMci: csmPosMci,
        velMci: csmVelMci,
        attMci: this.csmOrbital.attitude,
        omegaBody: ZERO_VEC3,
      };
    } else {
      // Standalone DESCENT preset fallback: spawn overhead 110 km retrograde Columbia aligned with site
      this.moonPlane = EQUATORIAL_MOON_PLANE;
      this.tranquilitySiteEpochLonRad = 0;
      const siteMci = tranquilityEnuToMoonInertial(
        landed.positionEnuM,
        ZERO_VEC3,
        landed.attitude,
        tCur,
        this.moonPlane,
        this.tranquilitySiteEpochLonRad
      );
      const siteLon = Math.atan2(
        vecDot(siteMci.positionMciM, this.moonPlane.basisY),
        vecDot(siteMci.positionMciM, this.moonPlane.basisX)
      );
      const csmLon = siteLon - 8.5 * DEG_TO_RAD;
      const rCsm = MOON_RADIUS + LM_ASCENT_SPEC.nominalCsmOrbitAltM;
      const vCsm = Math.sqrt(MOON_MU / rCsm);
      const csmPosMci: Vec3 = [
        rCsm *
          (Math.cos(csmLon) * this.moonPlane.basisX[0] +
            Math.sin(csmLon) * this.moonPlane.basisY[0]),
        rCsm *
          (Math.cos(csmLon) * this.moonPlane.basisX[1] +
            Math.sin(csmLon) * this.moonPlane.basisY[1]),
        rCsm *
          (Math.cos(csmLon) * this.moonPlane.basisX[2] +
            Math.sin(csmLon) * this.moonPlane.basisY[2]),
      ];
      const csmVelMci: Vec3 = [
        vCsm *
          (Math.sin(csmLon) * this.moonPlane.basisX[0] -
            Math.cos(csmLon) * this.moonPlane.basisY[0]),
        vCsm *
          (Math.sin(csmLon) * this.moonPlane.basisX[1] -
            Math.cos(csmLon) * this.moonPlane.basisY[1]),
        vCsm *
          (Math.sin(csmLon) * this.moonPlane.basisX[2] -
            Math.cos(csmLon) * this.moonPlane.basisY[2]),
      ];
      this.ascentOrbitCsm = {
        posMci: csmPosMci,
        velMci: csmVelMci,
        attMci: buildCislunarAttitude(csmVelMci, this.moonPlane.basisZ),
        omegaBody: ZERO_VEC3,
      };
    }

    // Solve optimal liftoff window against actual live orbiting CSM-107 Columbia
    this.liftoffWindowPlan = computeLunarLiftoffWindowSec(
      landed.positionEnuM,
      this.ascentOrbitCsm.posMci,
      this.ascentOrbitCsm.velMci,
      tCur,
      this.moonPlane,
      this.tranquilitySiteEpochLonRad,
      {
        minStaySec: 60,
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
        this.moonPlane,
        this.perturbations.j2Gravity,
        ZERO_VEC3,
        2.0
      );
      csm.posMci = nextCsm.posMciM;
      csm.velMci = nextCsm.velMciMps;
      csm.attMci = buildCislunarAttitude(csm.velMci, this.moonPlane.basisZ);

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
      this.moonPlane,
      this.perturbations.j2Gravity,
      ZERO_VEC3,
      2.0
    );
    const nextCsm = stepMciOrbitalBody(
      csm.posMci,
      csm.velMci,
      hSec,
      this.moonPlane,
      this.perturbations.j2Gravity,
      ZERO_VEC3,
      2.0
    );
    lm.posMci = nextLm.posMciM;
    lm.velMci = nextLm.velMciMps;
    lm.attMci = buildCislunarAttitude(lm.velMci, this.moonPlane.basisZ);
    csm.posMci = nextCsm.posMciM;
    csm.velMci = nextCsm.velMciMps;
    csm.attMci = buildCislunarAttitude(csm.velMci, this.moonPlane.basisZ);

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
        this.moonPlane,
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
      this.moonPlane,
      this.perturbations.j2Gravity,
      ZERO_VEC3,
      0.1
    );
    csm.posMci = nextCsm.posMciM;
    csm.velMci = nextCsm.velMciMps;
    csm.attMci = buildCislunarAttitude(csm.velMci, this.moonPlane.basisZ);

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
        `LM-5 Eagle Ascent Stage separated from Descent Stage at Tranquility Base; 15.57 kN RS-18 APS ignited for P12 Powered Ascent.`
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
      this.moonPlane,
      this.perturbations.j2Gravity,
      ZERO_VEC3,
      0.1
    );
    csm.posMci = nextCsm.posMciM;
    csm.velMci = nextCsm.velMciMps;
    csm.attMci = buildCislunarAttitude(csm.velMci, this.moonPlane.basisZ);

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
    const handed = convertAscentStateToLunarOrbitMci(
      ascState,
      this.propTree,
      this.moonPlane,
      this.tranquilitySiteEpochLonRad
    );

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

    const orbit = computeLunarOrbitalElementsMci(
      handed.positionMciM,
      handed.velocityMciMps,
      this.moonPlane
    );
    this.ascentCoastPrevVr = orbit.radialSpeedMps;

    this.handoffCount += 1;
    this.ascentMode = "COAST_TO_CSI";
    this.ascentCachedArcMci = predictAscentOrbitalArcMci(
      handed.positionMciM,
      handed.velocityMciMps,
      3_600,
      this.moonPlane,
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
      this.moonPlane,
      this.perturbations.j2Gravity,
      ZERO_VEC3,
      0.1
    );
    const nextCsm = stepMciOrbitalBody(
      csm.posMci,
      csm.velMci,
      dtSec,
      this.moonPlane,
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
      lm.attMci = buildCislunarAttitude(lm.velMci, this.moonPlane.basisZ);
    }
    csm.posMci = nextCsm.posMciM;
    csm.velMci = nextCsm.velMciMps;
    csm.attMci = buildCislunarAttitude(csm.velMci, this.moonPlane.basisZ);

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
      const elems = computeLunarOrbitalElementsMci(lm.posMci, lm.velMci, this.moonPlane);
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
      const elems = computeLunarOrbitalElementsMci(lm.posMci, lm.velMci, this.moonPlane);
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
      const geom = computeRendezvousGeometryMci(
        lm.posMci,
        lm.velMci,
        csm.posMci,
        csm.velMci,
        this.moonPlane
      );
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
          `Intercept arrival at range ${Math.round(rangeM)} m; initiating P35 Terminal Phase Finalization braking gates.`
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
      this.moonPlane,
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
      `LM RCS 4-jet burn (${plan.deltaVMagMps.toFixed(2)} m/s) raising perilune toward ${(plan.targetCoellipticAltM / 1000).toFixed(1)} km coelliptic corridor.`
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
      this.moonPlane,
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
      `LM RCS 4-jet burn (${plan.deltaVMagMps.toFixed(2)} m/s, plane match ${plan.outOfPlaneDvMps.toFixed(2)} m/s) establishing Δh = ${(plan.deltaAltitudeM / 1000).toFixed(1)} km below Columbia.`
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
      this.moonPlane,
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
      `Columbia at ${elevDeg.toFixed(1)}° elevation! LM RCS 4-jet TPI burn (${plan.deltaVMagMps.toFixed(2)} m/s, 130° transfer in ${Math.round(plan.transferDurationSec)} s, predicted miss ${plan.predictedMissDistanceM.toFixed(1)} m).`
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
      this.moonPlane,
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
      `LM RCS trim (${trim.deltaVMagMps.toFixed(2)} m/s) refining intercept at T-${Math.round(tRemSec)} s (predicted miss ${trim.predictedMissDistanceM.toFixed(1)} m).`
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
      this.moonPlane,
      this.perturbations.j2Gravity,
      thrustAccel,
      0.1
    );
    const nextCsm = stepMciOrbitalBody(
      csm.posMci,
      csm.velMci,
      dtSec,
      this.moonPlane,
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
      lm.attMci = buildCislunarAttitude(burn.dirMci, this.moonPlane.basisZ);
    }
    csm.posMci = nextCsm.posMciM;
    csm.velMci = nextCsm.velMciMps;
    csm.attMci = buildCislunarAttitude(csm.velMci, this.moonPlane.basisZ);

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
      const elems = computeLunarOrbitalElementsMci(lm.posMci, lm.velMci, this.moonPlane);
      this.ascentCoastPrevVr = elems.radialSpeedMps;
      this.ascentCachedArcMci = predictAscentOrbitalArcMci(
        lm.posMci,
        lm.velMci,
        2_400,
        this.moonPlane,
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
    const tpf = computeTpfBrakingDeltaVMci(
      lm.posMci,
      lm.velMci,
      csm.posMci,
      csm.velMci,
      this.moonPlane
    );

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
        `Range ${Math.round(tpf.rangeM)} m — aligning Eagle overhead drogue (+Z) to Columbia nose probe (+Z).`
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
      this.moonPlane,
      this.perturbations.j2Gravity,
      thrustAccel,
      0.1
    );
    const nextCsm = stepMciOrbitalBody(
      csm.posMci,
      csm.velMci,
      dtSec,
      this.moonPlane,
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
      lm.attMci = buildCislunarAttitude(uLosAfter, this.moonPlane.basisZ);
    }
    csm.attMci =
      this.ascentMode === "LUNAR_DOCKING"
        ? buildCislunarAttitude(vecScale(uLosAfter, -1), this.moonPlane.basisZ)
        : buildCislunarAttitude(csm.velMci, this.moonPlane.basisZ);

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
      lm.attMci = buildCislunarAttitude(dockDir, this.moonPlane.basisZ);
      csm.attMci = buildCislunarAttitude(vecScale(dockDir, -1), this.moonPlane.basisZ);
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
      this.moonPlane,
      this.perturbations.j2Gravity,
      ZERO_VEC3,
      0.1
    );
    csm.posMci = nextCsm.posMciM;
    csm.velMci = nextCsm.velMciMps;
    lm.posMci = vecSub(csm.posMci, this.ascentDockedOffsetMci);
    lm.velMci = [...csm.velMci] as Vec3;

    const dockDir = vecNormalize(this.ascentDockedOffsetMci, vecNormalize(csm.velMci));
    lm.attMci = buildCislunarAttitude(dockDir, this.moonPlane.basisZ);
    csm.attMci = buildCislunarAttitude(vecScale(dockDir, -1), this.moonPlane.basisZ);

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
      if (this.dockedHoldElapsedSec >= DOCKED_HOLD_BEFORE_RETURN_SEC - 1e-9) {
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
        this.ascentOrbitLm.velMci,
        this.moonPlane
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
        this.ascentOrbitCsm.velMci,
        this.moonPlane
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
        ascState.missionTimeSec,
        this.moonPlane,
        this.tranquilitySiteEpochLonRad
      );
      lmPosMci = converted.positionMciM;
      lmVelMci = converted.velocityMciMps;
    }

    const geom = computeRendezvousGeometryMci(
      lmPosMci,
      lmVelMci,
      csm.posMci,
      csm.velMci,
      this.moonPlane
    );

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
      const tpf = computeTpfBrakingDeltaVMci(
        lmPosMci,
        lmVelMci,
        csm.posMci,
        csm.velMci,
        this.moonPlane
      );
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
    const elems = computeLunarOrbitalElementsMci(lm.posMci, lm.velMci, this.moonPlane);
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
        vehicle.missionTimeSec,
        this.moonPlane,
        this.tranquilitySiteEpochLonRad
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
    this.returnCsm = null;
    this.returnCompanion = null;
    this.returnCompanionKind = null;
    this.returnTimeSec = 0;
    this.returnGetSec = 0;
    this.returnLmJettisoned = false;
    this.returnSmJettisoned = false;
    this.returnSpsIgnited = false;
    this.returnSpsThrustN = 0;
    this.returnTeiPlan = null;
    this.returnTeiTargetDvMps = 0;
    this.returnTeiDvDoneMps = 0;
    this.returnTeiBurnElapsedSec = 0;
    this.returnPipaZAccumMps = 0;
    this.returnMccScheduledTimeSec = null;
    this.returnMccCompleted = false;
    this.returnMccDeltaVMps = null;
    this.returnMccDirEci = ZERO_VEC3;
    this.returnMccTargetDvMps = 0;
    this.returnMccDvDoneMps = 0;
    this.returnPredEi = null;
    this.returnCmRcsPropKg = CM_REENTRY_SPEC.cmRcsPropellantKg;
    this.returnCoastElapsedSec = 0;
    this.returnCoastAgcAccumSec = 0;
    this.returnPredictAccumSec = 0;
    this.returnCachedArc = [];
    this.returnActiveCallout = null;
    this.returnEngineStopLogged = false;
    this.returnSpsDepletedLogged = false;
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
    this.moonPlane = EQUATORIAL_MOON_PLANE;
    this.cislunarComputer.resetSwitches(
      TEI_REENTRY_SPLASHDOWN_STAGE.defaultControlMode[this.operationMode]
    );

    const init = createTeiPresetInitialCondition(preset, this.moonPlane);
    this.returnTeiPlan = init.teiPlan;
    this.returnTimeSec = init.missionTimeSec;
    this.returnGetSec = init.getSec;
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
          getSec: init.getSec,
          positionEnuM: init.positionM,
          velocityEnuMps: init.velocityMps,
          attitude: init.attitude,
          angularVelocityBodyRadPerSec: init.angularVelocityBodyRadPerSec,
          cmRcsPropellantKg: init.cmRcsPropellantKg,
          recoverySite: init.recoverySite,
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
          moonPlane: this.moonPlane,
          isAtmosphericEntry: true,
        }
      );

      this.returnCrew.resetDynamic(init.missionTimeSec);
      this.eventRecorder.reset(this.reentryStep.state.positionEnuM);
      if (!isChutes) {
        this.triggerReturnCallout("ENTRY_INTERFACE", init.missionTimeSec, init.getSec);
      }
      this.recordEvent(
        "PHASE",
        "info",
        `Preset Loaded: ${preset}`,
        isChutes
          ? "CM-107 Columbia descending subsonically at 8.5 km over the Pacific Recovery Zone — ready for drogue and Ringsail main parachutes."
          : "CM-107 Columbia at Earth Entry Interface (121.92 km, Mach 36, -6.48 deg) — CMC P63/P64 lifting entry guidance active."
      );
      return;
    }

    // ECI presets: TEI_FULL, TRANSEARTH_COAST, SM_JETTISON
    this.returnCsm = {
      posEci: init.positionM,
      velEci: init.velocityMps,
      attitude: init.attitude,
      omegaBody: init.angularVelocityBodyRadPerSec,
    };

    if (preset === "TEI_FULL") {
      this.returnMode = "LM_JETTISON";
      const fwd = quatRotateVec(init.attitude, [0, 0, 1]);
      this.returnCompanion = {
        posEci: vecAddScaled(init.positionM, fwd, 7.9),
        velEci: [...init.velocityMps] as Vec3,
        attitude: buildCislunarAttitude(vecScale(fwd, -1), this.moonPlane.basisZ),
        omegaBody: ZERO_VEC3,
      };
      this.returnCompanionKind = "LM_ASCENT";
      this.returnCachedArc = predictReturnEciArc(
        init.positionM,
        init.velocityMps,
        init.missionTimeSec,
        this.moonPlane,
        this.perturbations,
        true
      );
    } else if (preset === "TRANSEARTH_COAST") {
      this.returnMode = "TRANSEARTH_COAST";
      this.returnPredEi = predictEntryInterfaceEci(
        init.positionM,
        init.velocityMps,
        init.missionTimeSec,
        this.moonPlane,
        84 * 3600,
        this.perturbations
      );
      this.returnMccScheduledTimeSec = init.missionTimeSec + 20.0;
      this.returnCachedArc = predictReturnEciArc(
        init.positionM,
        init.velocityMps,
        init.missionTimeSec,
        this.moonPlane,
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
        this.moonPlane,
        12 * 3600,
        this.perturbations
      );
      this.returnCachedArc = predictReturnEciArc(
        init.positionM,
        init.velocityMps,
        init.missionTimeSec,
        this.moonPlane,
        this.perturbations,
        false
      );
    }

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
      dispNoun: preset === "TEI_FULL" ? 40 : 62,
      teiVgMps: init.teiPlan?.deltaVMps ?? 0,
      countdownSec,
      moonPlane: this.moonPlane,
      isAtmosphericEntry: false,
      cislunar: cis,
    });

    this.returnCrew.resetDynamic(init.missionTimeSec);
    if (preset === "TEI_FULL") {
      this.returnCrew.scheduleProcedure({
        id: "return-tei-p40",
        missionTimeSec: init.missionTimeSec + 1.0,
        keys: REENTRY_MILESTONE_KEYS.TEI_P40_SELECT,
      });
    } else if (preset === "SM_JETTISON") {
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
          ? `CSM-107 Columbia 20 hours into Transearth Coast (${Math.round(reentry.earthDistanceM / 1_000)} km from Earth); MCC-5 return trim pending.`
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
    const csm = this.ascentOrbitCsm!;
    const lm = this.ascentOrbitLm!;
    const tCur = this.ascentOrbitTimeSec;
    const getCur = this.ascentOrbitGetSec;

    const moonNow = getMoonStateInPlaneEci(tCur, this.moonPlane);
    const csmPosEci = vecAdd(moonNow.positionEciM, csm.posMci);
    const csmVelEci = vecAdd(moonNow.velocityEciMps, csm.velMci);
    const lmVelEci = vecAdd(moonNow.velocityEciMps, lm.velMci);

    const teiPlan = computeTeiBurnPlanMci(
      csm.posMci,
      csm.velMci,
      tCur,
      this.moonPlane,
      this.propTree.spsPropKg,
      this.propTree.smRcsPropKg,
      this.perturbations
    );

    this.resetReturnStateFields();
    this.activeLeg = "RETURN";
    this.returnMode = "LM_JETTISON";
    this.returnTimeSec = tCur;
    this.returnGetSec = getCur;
    this.returnTeiPlan = teiPlan;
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
      this.moonPlane,
      this.perturbations,
      true
    );

    this.handoffCount += 1;

    // Power on Block II CMC (COLOSSUS-249-CISLUNAR) with ONE-TIME return uplink (zero mid-flight writes!)
    this.cislunarComputer.resetSwitches(
      TEI_REENTRY_SPLASHDOWN_STAGE.defaultControlMode[this.operationMode]
    );
    const veh = this.buildReturnEciVehicleState();
    const cis = this.buildReturnEciCislunarTelemetry();
    const reentry = this.buildReturnEciReentryTelemetry();
    const countdownSec = Math.max(0, teiPlan.tIgnSec - tCur);

    this.cislunarComputer.resetWithReturnUplink(veh, [0, 0, 0], reentry, {
      progId: 0,
      subphase: CISLUNAR_SUBPHASE.LUNAR_ORBIT,
      dispVerb: 16,
      dispNoun: 40,
      teiVgMps: teiPlan.deltaVMps,
      countdownSec,
      moonPlane: this.moonPlane,
      isAtmosphericEntry: false,
      cislunar: cis,
    });

    this.returnCrew.resetDynamic(tCur);
    this.returnCrew.scheduleProcedure({
      id: "cont-return-tei-p40",
      missionTimeSec: tCur + 1.0,
      keys: REENTRY_MILESTONE_KEYS.TEI_P40_SELECT,
    });

    this.eventRecorder.resetHistoryOnly(csmPosEci);
    this.timeScale = clamp(this.timeScale, 0.1, this.stage.maxTimeScale);
    this.recordEvent(
      "STAGE",
      "success",
      "HANDOFF — MCI -> ECI RETURN & TEI PREP",
      `Zero-reset MCI -> ECI handoff complete (${Math.round(this.propTree.spsPropKg)} kg SPS prop carried). Far-side TEI solved: dV ${teiPlan.deltaVMps.toFixed(1)} m/s in ${Math.round(countdownSec)} s.`
    );
  }

  private computeReturnHighWarpCoastBudget(remaining: number): {
    readonly budgetSec: number;
    readonly maxSubstepSec: number;
  } | null {
    if (this.timeScale <= 16) return null;
    if (!this.returnCsm) return null;
    if (this.returnCoastElapsedSec < 8.0) return null;

    if (this.returnMode === "LM_JETTISON" && this.returnLmJettisoned && this.returnTeiPlan) {
      const dist = this.returnTeiPlan.tIgnSec - 30.0 - this.returnTimeSec;
      if (dist > 1e-6) {
        return {
          budgetSec: Math.min(remaining, dist),
          maxSubstepSec: RETURN_HIGH_WARP_ORBIT_SUBSTEP_SEC,
        };
      }
      return null;
    }

    if (this.returnMode === "TRANSEARTH_COAST") {
      if (vecNorm(this.returnCsm.posEci) <= EARTH_RADIUS + 2_500_000) return null;
      let maxBeforeEvent = remaining;
      if (!this.returnMccCompleted && this.returnMccScheduledTimeSec !== null) {
        const distMcc = this.returnMccScheduledTimeSec - 30.0 - this.returnTimeSec;
        if (distMcc <= 1e-6) return null;
        if (distMcc < maxBeforeEvent) maxBeforeEvent = distMcc;
      }

      if (this.returnPredEi && this.returnPredEi.entryTimeSec !== null) {
        const distSmJet =
          this.returnPredEi.entryTimeSec - SM_JETTISON_BEFORE_EI_SEC - 30.0 - this.returnTimeSec;
        if (distSmJet <= 1e-6) return null;
        if (distSmJet < maxBeforeEvent) maxBeforeEvent = distSmJet;
      }

      const rE = vecNorm(this.returnCsm.posEci);
      const rM = vecDistance(
        this.returnCsm.posEci,
        getMoonStateInPlaneEci(this.returnTimeSec, this.moonPlane).positionEciM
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
    const csm = this.returnCsm!;
    const next = stepReturn3BodyEci(
      csm.posEci,
      csm.velEci,
      this.returnTimeSec,
      hSec,
      this.moonPlane,
      this.perturbations
    );
    csm.posEci = next.pos;
    csm.velEci = next.vel;

    if (this.returnCompanion) {
      const nextComp = stepReturn3BodyEci(
        this.returnCompanion.posEci,
        this.returnCompanion.velEci,
        this.returnTimeSec,
        hSec,
        this.moonPlane,
        this.perturbations
      );
      this.returnCompanion.posEci = nextComp.pos;
      this.returnCompanion.velEci = nextComp.vel;
    }

    this.returnTimeSec += hSec;
    this.returnGetSec += hSec;
    this.returnCoastElapsedSec += hSec;

    // Keep attitude aligned cleanly in high-warp coast
    if (this.returnMode === "LM_JETTISON") {
      const moon = getMoonStateInPlaneEci(this.returnTimeSec, this.moonPlane);
      const vMci = vecSub(csm.velEci, moon.velocityEciMps);
      csm.attitude = buildCislunarAttitude(vecNormalize(vMci), this.moonPlane.basisZ);
    } else {
      csm.attitude = buildCislunarAttitude(vecNormalize(csm.velEci), this.moonPlane.basisZ);
    }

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
          this.moonPlane,
          84 * 3600,
          this.perturbations
        );
      }
      this.returnCachedArc = predictReturnEciArc(
        csm.posEci,
        csm.velEci,
        this.returnTimeSec,
        this.moonPlane,
        this.perturbations,
        this.returnMode === "LM_JETTISON"
      );
    }

    // Lightweight CMC DSKY monitor slice during high-warp coast
    let mctsAdvanced = 0;
    this.returnCoastAgcAccumSec += hSec;
    if (this.returnCoastAgcAccumSec >= COAST_AGC_MONITOR_INTERVAL_SEC - 1e-9) {
      this.returnCoastAgcAccumSec = 0;
      const veh = this.buildReturnEciVehicleState();
      const cis = this.buildReturnEciCislunarTelemetry();
      const reentry = this.buildReturnEciReentryTelemetry();
      this.cislunarComputer.pushReentrySensors(veh, [0, 0, 0], reentry, {
        cislunar: cis,
        countdownSec: this.estimateReturnNextEventEtaSec(),
        isAtmosphericEntry: false,
        spsIgnWin: false,
      });
      mctsAdvanced = this.cislunarComputer.advanceMcts(COAST_AGC_MONITOR_MCTS).mctsAdvanced;
      this.cislunarComputer.syncDisplayAlarms();
      this.cislunarComputer.recordTelemetry(mctsAdvanced);
    }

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

  private stepReturnEciTick(dtSec: number): number {
    const csm = this.returnCsm!;
    const tBefore = this.returnTimeSec;

    // 1. AutomatedCrew acts ONLY in AUTO mode and presses genuine DSKY keys
    if (this.operationMode === "AUTO") {
      const seen = {
        missionTimeSec: tBefore,
        progLampLit: this.cislunarComputer.isProgLampLit(),
      };
      for (const action of this.returnCrew.step(seen)) {
        this.executeCommand(action, "CREW");
      }
    }

    const engineStop = this.cislunarComputer.switches.input.engineStop;
    const { input } = this.cislunarComputer.switches;
    const moonBefore = getMoonStateInPlaneEci(tBefore, this.moonPlane);
    const vMciBefore = vecSub(csm.velEci, moonBefore.velocityEciMps);
    const altBeforeM = vecNorm(csm.posEci) - EARTH_RADIUS;

    let pipaZPulses = 0;
    let spsIgnWin = false;
    let thrustAccelFn: ((p: Vec3, v: Vec3, tEval: number) => Vec3) | undefined;

    // 2. Mode-specific attitude, staging, and real finite-thrust AJ10-137 SPS propulsion
    if (this.returnMode === "LM_JETTISON") {
      this.returnSpsIgnited = false;
      this.returnSpsThrustN = 0;
      this.returnCoastElapsedSec += dtSec;

      if (!this.returnLmJettisoned && this.returnCoastElapsedSec >= 2.0 - 1e-9) {
        this.returnLmJettisoned = true;
        if (this.returnCompanion) {
          const uRadMoon = vecNormalize(
            vecSub(csm.posEci, moonBefore.positionEciM),
            this.moonPlane.basisX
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

      if (this.operationMode === "MANUAL") {
        this.integrateReturnManualAttitude(csm, dtSec);
      } else {
        csm.attitude = buildCislunarAttitude(vecNormalize(vMciBefore), this.moonPlane.basisZ);
        csm.omegaBody = ZERO_VEC3;
      }

      // Trigger far-side TEI ignition at solved window (AUTO mode only)
      if (
        this.operationMode === "AUTO" &&
        this.returnLmJettisoned &&
        this.returnTeiPlan &&
        this.returnTimeSec >= this.returnTeiPlan.tIgnSec - 1e-6 &&
        !engineStop &&
        this.propTree.spsPropKg > 10
      ) {
        this.returnMode = "TEI_BURN";
        this.returnTeiTargetDvMps = this.returnTeiPlan.deltaVMps;
        this.returnTeiDvDoneMps = 0;
        this.returnTeiBurnElapsedSec = 0;
        this.returnPipaZAccumMps = 0;
        this.returnSpsIgnited = true;
        this.returnCoastElapsedSec = 0;
        this.returnEngineStopLogged = false;
        this.returnSpsDepletedLogged = false;
        this.triggerReturnCallout("TEI_IGNITION", this.returnTimeSec, this.returnGetSec);
        this.recordEvent(
          "PROP",
          "success",
          "TEI IGNITION — AJ10-137 SPS BURN",
          `Far-side Trans-Earth Injection ignited: target dV ${this.returnTeiTargetDvMps.toFixed(1)} m/s (${Math.round(this.propTree.spsPropKg)} kg SPS prop).`
        );
      }
    } else if (this.returnMode === "TEI_BURN") {
      if (engineStop) {
        this.returnSpsIgnited = false;
        this.returnSpsThrustN = 0;
        if (!this.returnEngineStopLogged) {
          this.returnEngineStopLogged = true;
          this.recordEvent(
            "PROP",
            "warn",
            "TEI ENGINE STOP",
            "Crew ENGINE STOP discrete cut AJ10-137 SPS thrust immediately."
          );
        }
        if (this.operationMode === "MANUAL") {
          this.integrateReturnManualAttitude(csm, dtSec);
        }
      } else if (this.propTree.spsPropKg <= 1e-6) {
        this.returnSpsIgnited = false;
        this.returnSpsThrustN = 0;
        if (!this.returnSpsDepletedLogged) {
          this.returnSpsDepletedLogged = true;
          this.recordEvent(
            "PROP",
            "warn",
            "SPS PROPELLANT DEPLETED",
            "AJ10-137 SPS propellant exhausted — thrust zeroed."
          );
        }
      } else {
        if (this.operationMode === "MANUAL") {
          this.integrateReturnManualAttitude(csm, dtSec);
        } else {
          csm.attitude = buildCislunarAttitude(vecNormalize(vMciBefore), this.moonPlane.basisZ);
          csm.omegaBody = ZERO_VEC3;
        }

        const mBefore =
          computeSoloCsmDryMassKg(this.propTree.smRcsPropKg) + this.propTree.spsPropKg;
        const dvRem = Math.max(0, this.returnTeiTargetDvMps - this.returnTeiDvDoneMps);
        const aMax = CSM_SPEC.spsThrustVacN / Math.max(mBefore, 1_000);
        const throttle =
          this.operationMode === "MANUAL"
            ? input.throttleOverride !== null
              ? clamp(input.throttleOverride, 0, 1)
              : 0
            : clamp(dvRem / (aMax * dtSec), 0.05, 1.0);

        if (throttle > 0.01 && (this.operationMode === "MANUAL" || dvRem > 1e-4)) {
          const dm = Math.min(this.propTree.spsPropKg, RETURN_SPS_MDOT_KG_S * throttle * dtSec);
          const massMid = mBefore - 0.5 * dm;
          const thrustN = (dm / dtSec) * CSM_SPEC.spsIspVacSec * STANDARD_G0;
          const accelMid = thrustN / Math.max(massMid, 1_000);
          this.returnSpsIgnited = true;
          this.returnSpsThrustN = thrustN;
          this.returnTeiBurnElapsedSec += dtSec;
          spsIgnWin = true;

          if (this.operationMode === "MANUAL") {
            const thrustDir = quatRotateVec(csm.attitude, [0, 0, 1]);
            thrustAccelFn = () => vecScale(thrustDir, accelMid);
          } else {
            thrustAccelFn = (_pEval, vEval, tEval) => {
              const mEval = getMoonStateInPlaneEci(tEval, this.moonPlane);
              const vRelM = vecSub(vEval, mEval.velocityEciMps);
              return vecScale(vecNormalize(vRelM, [1, 0, 0]), accelMid);
            };
          }

          this.propTree.spsPropKg = Math.max(0, this.propTree.spsPropKg - dm);
          const dvStep =
            CSM_SPEC.spsIspVacSec * STANDARD_G0 * Math.log(mBefore / Math.max(1, mBefore - dm));
          this.returnTeiDvDoneMps += dvStep;
          this.returnPipaZAccumMps += dvStep;
          const pulses = Math.trunc(this.returnPipaZAccumMps / AGC_PIPA_PULSE_MPS);
          this.returnPipaZAccumMps -= pulses * AGC_PIPA_PULSE_MPS;
          pipaZPulses = pulses;
        } else {
          this.returnSpsIgnited = false;
          this.returnSpsThrustN = 0;
        }
      }
    } else if (this.returnMode === "MCC_RETURN_BURN") {
      if (engineStop) {
        this.returnSpsIgnited = false;
        this.returnSpsThrustN = 0;
        this.returnMccCompleted = true;
        this.returnMode = "TRANSEARTH_COAST";
        this.returnCoastElapsedSec = 0;
        this.recordEvent(
          "PROP",
          "warn",
          "MCC-5 ABORTED — ENGINE STOP",
          "Crew ENGINE STOP terminated return midcourse correction."
        );
      } else if (this.propTree.spsPropKg <= 1e-6) {
        this.returnSpsIgnited = false;
        this.returnSpsThrustN = 0;
        this.returnMccCompleted = true;
        this.returnMode = "TRANSEARTH_COAST";
        this.returnCoastElapsedSec = 0;
      } else {
        if (this.operationMode === "MANUAL") {
          this.integrateReturnManualAttitude(csm, dtSec);
        } else {
          csm.attitude = buildCislunarAttitude(this.returnMccDirEci, this.moonPlane.basisZ);
          csm.omegaBody = ZERO_VEC3;
        }
        const mBefore =
          computeSoloCsmDryMassKg(this.propTree.smRcsPropKg) + this.propTree.spsPropKg;
        const dvRem = Math.max(0, this.returnMccTargetDvMps - this.returnMccDvDoneMps);
        const aMax = CSM_SPEC.spsThrustVacN / Math.max(mBefore, 1_000);
        const throttle =
          this.operationMode === "MANUAL"
            ? input.throttleOverride !== null
              ? clamp(input.throttleOverride, 0, 1)
              : 0
            : clamp(dvRem / (aMax * dtSec), 0.05, 1.0);

        if (throttle > 0.01 && (this.operationMode === "MANUAL" || dvRem > 1e-4)) {
          const dm = Math.min(this.propTree.spsPropKg, RETURN_SPS_MDOT_KG_S * throttle * dtSec);
          const massMid = mBefore - 0.5 * dm;
          const thrustN = (dm / dtSec) * CSM_SPEC.spsIspVacSec * STANDARD_G0;
          const accelMid = thrustN / Math.max(massMid, 1_000);
          const burnDir =
            this.operationMode === "MANUAL"
              ? quatRotateVec(csm.attitude, [0, 0, 1])
              : this.returnMccDirEci;
          this.returnSpsIgnited = true;
          this.returnSpsThrustN = thrustN;
          thrustAccelFn = () => vecScale(burnDir, accelMid);

          this.propTree.spsPropKg = Math.max(0, this.propTree.spsPropKg - dm);
          const dvStep =
            CSM_SPEC.spsIspVacSec * STANDARD_G0 * Math.log(mBefore / Math.max(1, mBefore - dm));
          this.returnMccDvDoneMps += dvStep;
          this.returnPipaZAccumMps += dvStep;
          const pulses = Math.trunc(this.returnPipaZAccumMps / AGC_PIPA_PULSE_MPS);
          this.returnPipaZAccumMps -= pulses * AGC_PIPA_PULSE_MPS;
          pipaZPulses = pulses;
        } else {
          this.returnSpsIgnited = false;
          this.returnSpsThrustN = 0;
        }
      }
    } else if (this.returnMode === "SM_JETTISON") {
      this.returnSpsIgnited = false;
      this.returnSpsThrustN = 0;
      this.returnCoastElapsedSec += dtSec;

      if (!this.returnSmJettisoned && this.returnCoastElapsedSec >= 3.5 - 1e-9) {
        this.returnSmJettisoned = true;
        this.propTree.smJettisoned = true;
        const bodyZ = quatRotateVec(csm.attitude, [0, 0, 1]);
        const uRadE = vecNormalize(csm.posEci, [0, 0, 1]);
        const side = vecNormalize(vecCross(uRadE, bodyZ), this.moonPlane.basisZ);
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
    } else {
      // TRANSEARTH_COAST at 40 Hz
      this.returnSpsIgnited = false;
      this.returnSpsThrustN = 0;
      this.returnCoastElapsedSec += dtSec;
      if (this.operationMode === "MANUAL") {
        this.integrateReturnManualAttitude(csm, dtSec);
      } else {
        csm.attitude = buildCislunarAttitude(vecNormalize(csm.velEci), this.moonPlane.basisZ);
        csm.omegaBody = ZERO_VEC3;
      }
    }

    // 3. Advance 3-body RK4 state of CM/SM-107 & active companion (jettisoned LM or SM)
    const nextCsm = stepReturn3BodyEci(
      csm.posEci,
      csm.velEci,
      tBefore,
      dtSec,
      this.moonPlane,
      this.perturbations,
      thrustAccelFn
    );
    csm.posEci = nextCsm.pos;
    csm.velEci = nextCsm.vel;

    if (this.returnCompanion) {
      const nextComp = stepReturn3BodyEci(
        this.returnCompanion.posEci,
        this.returnCompanion.velEci,
        tBefore,
        dtSec,
        this.moonPlane,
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

    this.returnTimeSec += dtSec;
    this.returnGetSec += dtSec;

    // 4. Check burn cutoffs & phase transitions
    if (
      this.returnMode === "TEI_BURN" &&
      this.operationMode === "AUTO" &&
      !engineStop &&
      (this.returnTeiDvDoneMps >= this.returnTeiTargetDvMps - 0.02 ||
        this.propTree.spsPropKg <= 1e-3)
    ) {
      this.returnSpsIgnited = false;
      this.returnSpsThrustN = 0;
      this.returnCompanion = null;
      this.returnCompanionKind = null;
      this.returnMode = "TRANSEARTH_COAST";
      this.returnCoastElapsedSec = 0;

      this.returnPredEi = predictEntryInterfaceEci(
        csm.posEci,
        csm.velEci,
        this.returnTimeSec,
        this.moonPlane,
        84 * 3600,
        this.perturbations
      );
      this.returnMccScheduledTimeSec =
        this.returnPredEi.entryTimeSec !== null
          ? Math.min(this.returnTimeSec + 18 * 3600, this.returnPredEi.entryTimeSec - 6 * 3600)
          : this.returnTimeSec + 18 * 3600;
      this.returnCachedArc = predictReturnEciArc(
        csm.posEci,
        csm.velEci,
        this.returnTimeSec,
        this.moonPlane,
        this.perturbations,
        false
      );

      // Transition CMC cleanly from P40/N40 to P00/N62 coast monitor inside the 8 s 1x coast hold
      this.returnCrew.scheduleProcedure({
        id: "return-post-tei-p00-n62",
        missionTimeSec: this.returnTimeSec + 1.0,
        keys: REENTRY_MILESTONE_KEYS.P00_COAST_MONITOR,
      });

      this.triggerReturnCallout("TEI_CUTOFF", this.returnTimeSec, this.returnGetSec);
      this.recordEvent(
        "PROP",
        "success",
        "TEI CUTOFF — TRANSEARTH COAST INITIATED",
        `AJ10-137 SPS cutoff after ${this.returnTeiDvDoneMps.toFixed(1)} m/s (${Math.round(this.propTree.spsPropKg)} kg SPS prop remaining). Predicted EI gamma ${this.returnPredEi.entryGammaDeg?.toFixed(2) ?? "N/A"} deg.`
      );
    } else if (
      this.returnMode === "MCC_RETURN_BURN" &&
      this.operationMode === "AUTO" &&
      !engineStop &&
      (this.returnMccDvDoneMps >= this.returnMccTargetDvMps - 0.015 ||
        this.propTree.spsPropKg <= 1e-3)
    ) {
      this.returnSpsIgnited = false;
      this.returnSpsThrustN = 0;
      this.returnMccCompleted = true;
      this.returnMode = "TRANSEARTH_COAST";
      this.returnCoastElapsedSec = 0;

      this.returnPredEi = predictEntryInterfaceEci(
        csm.posEci,
        csm.velEci,
        this.returnTimeSec,
        this.moonPlane,
        84 * 3600,
        this.perturbations
      );
      this.returnCachedArc = predictReturnEciArc(
        csm.posEci,
        csm.velEci,
        this.returnTimeSec,
        this.moonPlane,
        this.perturbations,
        false
      );

      // Schedule CMC P61 (Entry Prep) via genuine DSKY keystrokes!
      this.returnCrew.scheduleProcedure({
        id: "return-p61-prep",
        missionTimeSec: this.returnTimeSec + 1.0,
        keys: REENTRY_MILESTONE_KEYS.P61_ENTRY_PREP,
      });

      this.triggerReturnCallout("MCC_RETURN", this.returnTimeSec, this.returnGetSec);
      this.recordEvent(
        "PROP",
        "success",
        "MCC-5 COMPLETE — EARTH ENTRY CORRIDOR LOCKED",
        `Transearth midcourse burn complete (${this.returnMccDvDoneMps.toFixed(2)} m/s; predicted EI gamma ${this.returnPredEi.entryGammaDeg?.toFixed(2) ?? "N/A"} deg).`
      );
    } else if (this.returnMode === "TRANSEARTH_COAST") {
      // Evaluate scheduled MCC-5 return midcourse trim (AUTO mode only)
      if (
        this.operationMode === "AUTO" &&
        !this.returnMccCompleted &&
        this.returnMccScheduledTimeSec !== null &&
        this.returnTimeSec >= this.returnMccScheduledTimeSec
      ) {
        const mcc = computeReturnMccDeltaVEci(
          csm.posEci,
          csm.velEci,
          this.returnTimeSec,
          this.moonPlane,
          CM_REENTRY_SPEC.targetEntryGammaDeg,
          this.perturbations
        );
        this.returnMccDeltaVMps = mcc.deltaVMagMps;
        if (mcc.deltaVMagMps >= 0.02 && this.propTree.spsPropKg > 2 && !engineStop) {
          this.returnMode = "MCC_RETURN_BURN";
          this.returnMccTargetDvMps = mcc.deltaVMagMps;
          this.returnMccDvDoneMps = 0;
          this.returnPipaZAccumMps = 0;
          this.returnMccDirEci = vecNormalize(mcc.deltaVEciMps, [1, 0, 0]);
          this.returnSpsIgnited = true;
          this.returnCoastElapsedSec = 0;
          this.returnCrew.scheduleProcedure({
            id: "return-mcc-p40",
            missionTimeSec: this.returnTimeSec + 0.5,
            keys: REENTRY_MILESTONE_KEYS.MCC_P40_SELECT,
          });
          this.recordEvent(
            "PROP",
            "info",
            "MCC-5 RETURN MIDCOURSE BURN INITIATED",
            `Targeting -6.48 deg Entry Interface corridor with ${mcc.deltaVMagMps.toFixed(2)} m/s AJ10-137 SPS trim.`
          );
        } else {
          this.returnMccCompleted = true;
          this.returnCoastElapsedSec = 0;
          this.returnPredEi = predictEntryInterfaceEci(
            csm.posEci,
            csm.velEci,
            this.returnTimeSec,
            this.moonPlane,
            84 * 3600,
            this.perturbations
          );
          this.returnCrew.scheduleProcedure({
            id: "return-p61-prep",
            missionTimeSec: this.returnTimeSec + 1.0,
            keys: REENTRY_MILESTONE_KEYS.P61_ENTRY_PREP,
          });
          this.triggerReturnCallout("MCC_RETURN", this.returnTimeSec, this.returnGetSec);
          this.recordEvent(
            "PHASE",
            "info",
            "MCC-5 CORRIDOR VERIFIED NOMINAL",
            `Entry corridor already on target (${this.returnPredEi.entryGammaDeg?.toFixed(2) ?? "-6.48"} deg); proceeding to P61 Entry Prep.`
          );
        }
      } else if (this.returnMccCompleted) {
        const tToEi =
          this.returnPredEi && this.returnPredEi.entryTimeSec !== null
            ? this.returnPredEi.entryTimeSec - this.returnTimeSec
            : null;
        if (tToEi !== null && tToEi <= SM_JETTISON_BEFORE_EI_SEC) {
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
      }
    }

    // 5. Push hardware sensors to Block II CMC & advance 40 Hz AGC tick
    const veh = this.buildReturnEciVehicleState();
    const cis = this.buildReturnEciCislunarTelemetry();
    const reentry = this.buildReturnEciReentryTelemetry();
    this.cislunarComputer.pushReentrySensors(veh, [0, 0, pipaZPulses], reentry, {
      cislunar: cis,
      countdownSec: this.estimateReturnNextEventEtaSec(),
      isAtmosphericEntry: false,
      spsIgnWin,
    });
    const mctsAdvanced = this.advanceFixedAgcTick(dtSec);
    this.cislunarComputer.syncDisplayAlarms();
    this.cislunarComputer.recordTelemetry(mctsAdvanced);
    this.eventRecorder.recordPosition(csm.posEci);

    // 6. Detect exact downward crossing of 121.92 km Entry Interface -> Zero-Reset Handoff!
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

    const site = createReturnRecoverySiteFromEntryEci(
      csm.posEci,
      csm.velEci,
      this.returnTimeSec,
      NOMINAL_ENTRY_DOWNRANGE_ARC_M
    );

    this.reentryPhysics.resetFromExactEntryState(
      csm.posEci,
      csm.velEci,
      csm.attitude,
      csm.omegaBody,
      this.returnTimeSec,
      this.returnGetSec,
      this.returnCmRcsPropKg,
      site,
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
      `Zero-reset ECI -> Pacific Recovery ENU handoff at alt ${(this.reentryStep.reentry.earthAltitudeM / 1_000).toFixed(2)} km, speed ${Math.round(this.reentryStep.reentry.earthSpeedMps)} m/s, FPA ${this.reentryStep.reentry.flightPathAngleDeg.toFixed(2)} deg.`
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
        `Ionized plasma sheath exceeding ${CM_REENTRY_SPEC.blackoutHeatFluxThresholdWcm2} W/cm^2 — P64 bank guidance autonomous.`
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
      this.recordEvent(
        "CONTACT",
        "success",
        "SPLASHDOWN — PACIFIC OCEAN NEAR USS HORNET (CV-12)",
        `Apollo 11 safely home! Water contact at ${(res.reentry.splashdownSpeedMps ?? 0).toFixed(2)} m/s, ${(res.reentry.rangeToHornetM / 1_000).toFixed(2)} km from USS Hornet, peak ${res.reentry.peakGLoad.toFixed(2)} G, AVCOAT ablated ${res.reentry.avcoatAblatedKg.toFixed(1)} kg.`
      );
    }

    // 4. Push hardware entry counters to Block II CMC & advance 40 Hz AGC tick
    this.cislunarComputer.pushReentrySensors(res.state, res.pipaDeltaPulses, res.reentry, {
      countdownSec: 0,
      isAtmosphericEntry: true,
      spsIgnWin: false,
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
    if (this.returnMode === "LM_JETTISON" && this.returnTeiPlan) {
      return Math.max(0, this.returnTeiPlan.tIgnSec - this.returnTimeSec);
    }
    if (this.returnMode === "TEI_BURN") {
      const dvRem = Math.max(0, this.returnTeiTargetDvMps - this.returnTeiDvDoneMps);
      const massNow = computeSoloCsmDryMassKg(this.propTree.smRcsPropKg) + this.propTree.spsPropKg;
      const accel = CSM_SPEC.spsThrustVacN / Math.max(massNow, 1_000);
      return dvRem / Math.max(accel, 0.5);
    }
    if (this.returnMode === "MCC_RETURN_BURN") {
      const dvRem = Math.max(0, this.returnMccTargetDvMps - this.returnMccDvDoneMps);
      const massNow = computeSoloCsmDryMassKg(this.propTree.smRcsPropKg) + this.propTree.spsPropKg;
      const accel = CSM_SPEC.spsThrustVacN / Math.max(massNow, 1_000);
      return dvRem / Math.max(accel, 0.5);
    }
    if (this.returnMode === "TRANSEARTH_COAST") {
      if (!this.returnMccCompleted && this.returnMccScheduledTimeSec !== null) {
        return Math.max(0, this.returnMccScheduledTimeSec - this.returnTimeSec);
      }
      if (this.returnPredEi && this.returnPredEi.entryTimeSec !== null) {
        return Math.max(
          0,
          this.returnPredEi.entryTimeSec - SM_JETTISON_BEFORE_EI_SEC - this.returnTimeSec
        );
      }
      return null;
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
    const moon = getMoonStateInPlaneEci(this.returnTimeSec, this.moonPlane);
    const rE = vecNorm(csm.posEci);
    const vE = vecNorm(csm.velEci);
    const relMoonPos = vecSub(csm.posEci, moon.positionEciM);
    const relMoonVel = vecSub(csm.velEci, moon.velocityEciMps);
    const moonDistM = vecNorm(relMoonPos);
    const dominantBody: CelestialBodyId = moonDistM < LUNAR_SOI_RADIUS_M ? "MOON" : "EARTH";

    const vgoMps =
      this.returnMode === "TEI_BURN"
        ? Math.max(0, this.returnTeiTargetDvMps - this.returnTeiDvDoneMps)
        : this.returnMode === "MCC_RETURN_BURN"
          ? Math.max(0, this.returnMccTargetDvMps - this.returnMccDvDoneMps)
          : 0;

    return {
      stackConfig: "CSM_FREE_TDE",
      activeEngine: this.returnSpsIgnited ? "SPS" : "NONE",
      engineIgnited: this.returnSpsIgnited,
      engineThrustN: this.returnSpsThrustN,
      engineIspSec: this.returnSpsIgnited ? CSM_SPEC.spsIspVacSec : 0,
      gimbalPitchRad: 0,
      gimbalYawRad: 0,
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
      vgoMps,
      burnDurationSec: this.returnTeiBurnElapsedSec,
      ptcRollActive: this.returnMode === "TRANSEARTH_COAST",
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
    const teiVgoMps =
      this.returnMode === "TEI_BURN"
        ? Math.max(0, this.returnTeiTargetDvMps - this.returnTeiDvDoneMps)
        : this.returnMode === "LM_JETTISON" && this.returnTeiPlan
          ? this.returnTeiPlan.deltaVMps
          : this.returnMode === "MCC_RETURN_BURN"
            ? Math.max(0, this.returnMccTargetDvMps - this.returnMccDvDoneMps)
            : 0;
    const teiBurnTimeRemSec =
      this.returnMode === "TEI_BURN" || this.returnMode === "MCC_RETURN_BURN"
        ? (this.estimateReturnNextEventEtaSec() ?? 0)
        : 0;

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
      predictedEntryPerigeeAltM:
        this.returnPredEi?.vacuumPerigeeAltM ??
        this.returnTeiPlan?.predictedVacuumPerigeeAltM ??
        null,
      predictedEntryGammaDeg:
        this.returnPredEi?.entryGammaDeg ?? this.returnTeiPlan?.predictedEntryGammaDeg ?? null,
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
