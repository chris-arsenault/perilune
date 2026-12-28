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
  buildCislunarAttitude,
  CislunarPhysicsEngine,
  clamp,
  computeApollo11FarSidePeriluneOutOfPlaneM,
  computeCislunarGravityEci,
  computeDoiBurnDeltaVMci,
  computeDynamicTliPlan,
  computeEarthGravityEnu,
  computeLmMassProperties,
  computeLoi2CircularizationDeltaVMci,
  computeLunarOrbitElements,
  computeMcc2DeltaVEci,
  computeSpsTliCompletionDeltaVEci,
  computeTranquilitySiteEpochLonRad,
  convertLaunchStateToCislunarInitial,
  convertLunarOrbitToLmInitial,
  createApollo11InclinedMoonPlane,
  createInitialFullPropellantTree,
  DPS_ISP_MAX_SEC,
  DPS_MAX_THRUST_N,
  EQUATORIAL_MOON_PLANE,
  getEarthAltitudeM,
  getMoonStateInPlaneEci,
  getTerrainMeta,
  isOccultedByMoon,
  LM5_APS_PROP_INITIAL_KG,
  LM5_DPS_FUEL_INITIAL_KG,
  LM5_DPS_OF_RATIO,
  LM5_DPS_OXIDIZER_INITIAL_KG,
  LM5_DRY_PLUS_ASCENT_KG,
  LM5_RCS_PROP_INITIAL_KG,
  LmPhysicsEngine,
  moonInertialToTranquilityEnu,
  NOMINAL_LOI_DV_MPS,
  NOMINAL_TLI_DV_MPS,
  quatConj,
  quatMul,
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
  wrapAngleRad,
  type CislunarActuatorCommand,
  type CislunarInitialCondition,
  type CislunarStepResult,
  type DoiBurnPlan,
  type DynamicTliPlan,
  type MoonOrbitPlane,
  type SaturnVActuatorCommand,
  type SaturnVStepResult,
} from "../physics";
import {
  CISLUNAR_LOI_STAGE,
  CSM_SPEC,
  DEFAULT_PERTURBATIONS,
  DEG_TO_RAD,
  EARTH_RADIUS,
  LAUNCH_TLI_STAGE,
  LUNAR_SOI_RADIUS_M,
  MOON_MU,
  MOON_RADIUS,
  POWERED_DESCENT_STAGE,
  SATURN_V_STAGES,
  SIVB_TLI_SPEC,
  STANDARD_G0,
  TRANQUILITY_LAT_DEG,
  ZERO_VEC3,
  type AgcRomImage,
  type CelestialBodyId,
  type CislunarEngineId,
  type CislunarScenarioPreset,
  type CislunarStackConfig,
  type CislunarTelemetry,
  type CompanionBodyState,
  type CrewKeypress,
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
  type SimScenarioPreset,
  type SaturnVStageIndex,
  type TerrainPatchMeta,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import {
  APOLLO11_PROCEDURES,
  AutomatedCrew,
  buildContinuousCrewCallout,
  CISLUNAR_PROCEDURES,
  CONTINUOUS_MILESTONE_KEYS,
  dapEquivalentStick,
  getActiveCislunarCrewCallout,
  getActiveCrewCallout,
  getActiveLaunchCrewCallout,
  gimbalEquivalentStick,
  LAUNCH_PROCEDURES,
  SELECT_P66_KEYS,
  type ContinuousMilestoneCalloutId,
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
 * Seamless zero-reset continuous Apollo 11 mission controller spanning all 3 legs
 * (`LAUNCH` -> `CISLUNAR` -> `DESCENT`) through one `MissionStageController` interface.
 */
export class UnifiedMissionSimulation extends BaseStageSimulation {
  public readonly terrainMeta: TerrainPatchMeta = getTerrainMeta();

  // Sub-engines & flight computers for all 3 mission legs
  private readonly launchPhysics: SaturnVPhysicsEngine;
  private readonly launchComputer = new LaunchComputerHarness();
  private readonly cislunarPhysics: CislunarPhysicsEngine;
  private readonly cislunarComputer = new CislunarComputerHarness();
  private readonly lmPhysics: LmPhysicsEngine;
  private readonly descentComputer = new LuminaryLgcHarness();
  private readonly lvdc = new SaturnVLvdc();
  private readonly rendezvousRadar = new RendezvousRadarInterference();

  // Scripted Apollo 11 crews for each leg
  private readonly launchCrew = new AutomatedCrew(LAUNCH_PROCEDURES);
  private readonly cislunarCrew = new AutomatedCrew(CISLUNAR_PROCEDURES);
  private readonly descentCrew = new AutomatedCrew(APOLLO11_PROCEDURES);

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
      if (this.activeLeg === "CISLUNAR") {
        const rE = vecNorm(pos);
        if (rE < 15_000_000) return 50_000;
        if (rE > 320_000_000) return 100_000;
        return 2_000_000;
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
  private hasLiveCsmCompanion = false;
  private cachedCsmCompanionEnu: CompanionBodyState | null = null;

  constructor(
    preset: SimScenarioPreset = "FULL_MISSION",
    perturbations: Partial<PerturbationConfig> = {}
  ) {
    super();
    this.perturbations = { ...DEFAULT_PERTURBATIONS, ...perturbations };
    this.launchPhysics = new SaturnVPhysicsEngine("LAUNCH_FULL", this.perturbations);
    this.cislunarPhysics = new CislunarPhysicsEngine("TLI_FULL", this.perturbations);
    this.lmPhysics = new LmPhysicsEngine("PDI_FULL", this.perturbations);
    this.loadPreset(preset);
  }

  /** Active mission stage descriptor dynamically reflecting the current leg. */
  public get stage(): MissionStageDescriptor {
    if (this.activeLeg === "LAUNCH") return LAUNCH_TLI_STAGE;
    if (this.activeLeg === "CISLUNAR") return CISLUNAR_LOI_STAGE;
    return POWERED_DESCENT_STAGE;
  }

  /** Active Block II AGC ROM dynamically reflecting the active onboard computer. */
  public get rom(): AgcRomImage {
    if (this.activeLeg === "LAUNCH") return this.launchComputer.rom;
    if (this.activeLeg === "CISLUNAR") return this.cislunarComputer.rom;
    return this.descentComputer.rom;
  }

  /** Current active mission leg (`LAUNCH`, `CISLUNAR`, or `DESCENT`). */
  public getActiveLeg(): MissionLegId {
    return this.activeLeg;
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

        // Exact 40 Hz (`FIXED_TICK_SEC = 0.025 s`) closed-loop stepping
        this.tickResidualSec += remaining;
        remaining = 0;
        while (this.tickResidualSec >= FIXED_TICK_SEC - 1e-12) {
          this.tickResidualSec = Math.max(0, this.tickResidualSec - FIXED_TICK_SEC);
          const legBefore = this.activeLeg;
          totalMcts += this.stepClosedLoopTick(FIXED_TICK_SEC);

          // If a frame handoff just occurred or we entered a high-warp coast window mid-call,
          // hand control back cleanly so time warp & stage state adjust immediately.
          if (this.activeLeg !== legBefore) {
            this.refreshAutoTimeScale();
            if (this.autoTimeScale && this.timeScale <= 16) {
              this.tickResidualSec = 0;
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
    return this.buildDescentSnapshot();
  }

  // -------------------------------------------------------------------------
  // BaseStageSimulation Hooks
  // -------------------------------------------------------------------------

  protected getComputer(): StageComputerHandle {
    if (this.activeLeg === "LAUNCH") return this.launchComputer;
    if (this.activeLeg === "CISLUNAR") return this.cislunarComputer;
    return this.descentComputer;
  }

  protected getActiveVehicle(): VehicleState6Dof {
    if (this.activeLeg === "LAUNCH") return this.launchStep.state;
    if (this.activeLeg === "CISLUNAR") {
      if (this.lmOrbital) return this.buildLmOrbitalVehicleState();
      return this.cislunarStep.state;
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
    return this.stepDescentTick(dtSec);
  }

  protected observe(): void {
    if (this.activeLeg === "LAUNCH") {
      this.observeLaunch();
    } else if (this.activeLeg === "CISLUNAR") {
      this.observeCislunar();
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
        timeToNextEventSec: this.estimateTimeToNextCislunarEventSec(),
        doiBurnActive: this.cislunarMode === "DOI_BURN" || this.doiDpsIgnited,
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
    const stepRes = this.launchPhysics.loadPreset(launchPreset);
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
      `CMC ${this.launchComputer.rom.name} initialized in P${progId} (${stepRes.launch.stageName}) at T+${stepRes.state.missionTimeSec.toFixed(1)} s.`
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
      phase,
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
      activeCrewCallout: getActiveLaunchCrewCallout(vehicle.missionTimeSec),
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
    const activeCallout =
      recentContinuous ??
      (this.isDynamicContinuousCislunar
        ? null
        : getActiveCislunarCrewCallout(vehicle.missionTimeSec));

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
      activeCrewCallout: activeCallout,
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
    const descentElapsedSec = Math.max(0, vehicle.missionTimeSec - this.pdiStartTimeSec);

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
      activeCrewCallout: getActiveCrewCallout(descentElapsedSec),
      trajectoryHistoryEnuM: this.descentLog.getTrajectory(),
      predictedTrajectoryEnuM: predictTrajectory(vehicle, klumpp),
      perf: { ...this.perf },
    };
  }
}
