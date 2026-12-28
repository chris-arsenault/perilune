/**
 * Integrated 6-DOF Apollo 11 Lunar Module Ascent Stage (LM-5 Eagle) Physics Engine
 * & Explicit P12 Powered Ascent Guidance Solver.
 *
 * Architecture:
 * - 100% pure float64 TypeScript with zero React or DOM dependencies.
 * - Reference frame: `MOON_TRANQUILITY_ENU` (`+X` East, `+Y` North, `+Z` Up).
 * - Exact 4th-order Runge-Kutta (RK4) 6-DOF rigid-body integration (`rk4StepRigid6Dof`)
 *   with lunar J2 gravity (`computeLunarGravityEnu`), rotating-Moon Coriolis/centrifugal,
 *   dynamic CG shift as APS propellant burns (`2,319 kg -> 0`), and full 3x3 inertia tensor.
 * - Authentic fixed, non-throttleable, non-gimbaled RS-18 / LMAE Ascent Propulsion System
 *   (`15,570 N`, `311 s` Isp) whose CG-offset disturbance torque is actively compensated
 *   by the 16-jet LM RCS driven strictly through Block II LGC channels `0o05` and `0o06`.
 * - Independent closed-loop IMU (`stepImu`) outputting PIPA pulses and CDU angles.
 * - Zero-reset continuation directly from `P68_LANDED` via `resetFromExactLandedState(...)`.
 */

import {
  DEFAULT_PERTURBATIONS,
  DEG_TO_RAD,
  FOOTPAD_Z_BODY_M,
  IDENTITY_QUAT,
  LM_ASCENT_SPEC,
  MOON_MU,
  MOON_RADIUS,
  STANDARD_G0,
  TRANQUILITY_TERRAIN_META,
  ZERO_VEC3,
  type AscentScenarioPreset,
  type DpsState,
  type ImuState,
  type LandingRadarState,
  type MassProperties,
  type PerturbationConfig,
  type PropellantTankState,
  type Quat,
  type RcsJetState,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import {
  computeLunarGravityEnu,
  decomposeSurfaceVelocity,
  getRadialVectorFromMoonCenter,
  MOON_TRANQUILITY_GRAVITY_FRAME,
} from "./gravity";
import { rk4StepRigid6Dof, type Rigid6DofDerivative, type Rigid6DofState } from "./integrator";
import { buildInertiaAndInverse, LM5_RCS_PROP_INITIAL_KG } from "./massProperties";
import {
  composeRcsChannelWords,
  computeRcsForceAndTorque,
  createInitialRcsJets,
  stepRcsJets,
} from "./propulsion";
import { createInitialImuState, stepImu } from "./sensors";
import { getAltitudeAboveTerrain, getSurfaceEnuZ } from "./terrain";
import {
  clamp,
  eulerAngularAccel,
  quatConj,
  quatDerivative,
  quatFromBasisEnu,
  quatInvRotateVec,
  quatMul,
  quatNormalize,
  quatRotateVec,
  quatToEulerZYX,
  vecAdd,
  vecAddScaled,
  vecCross,
  vecDistance,
  vecDot,
  vecLerp,
  vecNorm,
  vecNormalize,
  vecScale,
  vecSub,
} from "./vecMath";

// ---------------------------------------------------------------------------
// Authentic LM-5 Ascent Stage Propulsion & Structural Constants
// ---------------------------------------------------------------------------

/** RS-18 / LMAE Ascent Engine fixed vacuum thrust (N; 3,500 lbf). */
export const APS_FIXED_THRUST_N = LM_ASCENT_SPEC.apsThrustVacN;

/** RS-18 / LMAE vacuum specific impulse (s). */
export const APS_ISP_VAC_SEC = LM_ASCENT_SPEC.apsIspVacSec;

/** RS-18 / LMAE steady-state propellant mass flow rate (kg / s; ~5.105 kg/s). */
export const APS_MASS_FLOW_KG_S = APS_FIXED_THRUST_N / (APS_ISP_VAC_SEC * STANDARD_G0);

/** RS-18 / LMAE oxidizer-to-fuel mixture ratio (N2O4 / Aerozine-50 = 1.60). */
export const APS_OF_RATIO = 1.6;

/** Fast hypergolic pressure-fed APS chamber/valve response time constant (s). */
export const APS_VALVE_LAG_SEC = 0.04;

/** Fixed non-gimbaled RS-18 APS thrust line mount point in LM body frame (m). */
export const APS_NOZZLE_MOUNT_BODY_M: Vec3 = [0.0, 0.0, 0.58];

/** Default P12 vertical rise clearance duration before pitchover (s). */
export const P12_VERTICAL_RISE_SEC = 10.0;

/** Powered-off empty Landing Radar state for Lunar Ascent (LR remains on Descent Stage). */
const ASCENT_NO_RADAR: LandingRadarState = {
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
};

interface AscentRigidComponent {
  readonly massKg: number;
  readonly posBodyM: Vec3;
  readonly localInertiaDiag: Vec3;
}

/**
 * Fixed dry structural components of LM-5 Eagle Ascent Stage (sum = 2,360 kg = `LM_ASCENT_SPEC.dryMassKg`):
 * includes pressurized cabin, avionics, LGC, RS-18 engine, 2 crew, and ~21.5 kg Apollo 11 lunar samples.
 */
const ASCENT_FIXED_COMPONENTS: readonly AscentRigidComponent[] = [
  // Ascent Stage cabin, structure, RS-18 engine, ECS, avionics, 2 crew & lunar samples (2,290 kg)
  { massKg: 2_290, posBodyM: [0.042, 0.008, 1.48], localInertiaDiag: [2_350, 2_600, 2_750] },
  // Rendezvous Radar dish, S-Band steerable antenna & VHF mast (70 kg)
  { massKg: 70, posBodyM: [0.58, 0.14, 2.62], localInertiaDiag: [12, 12, 10] },
];

/** Descent Stage resting structural component included prior to pyrotechnic staging (`!staged`). */
const DESCENT_STAGE_COMPONENT: AscentRigidComponent = {
  massKg: LM_ASCENT_SPEC.descentStageLeftBehindDryMassKg,
  posBodyM: [0.0, 0.0, -0.92],
  localInertiaDiag: [2_850, 2_850, 4_200],
};

/** 4 Ascent Stage RCS propellant tank locations in LM structural body frame (m). */
const ASCENT_RCS_TANK_POSITIONS: readonly Vec3[] = [
  [0.45, 0.95, 1.35],
  [0.45, -0.95, 1.35],
  [-0.55, 0.95, 1.35],
  [-0.55, -0.95, 1.35],
];

// ---------------------------------------------------------------------------
// Public State, Actuator & Guidance Interfaces
// ---------------------------------------------------------------------------

/** Fixed non-throttleable, non-gimbaled RS-18 / LMAE Ascent Propulsion System state. */
export interface ApsEngineState {
  readonly armed: boolean;
  readonly ignited: boolean;
  /** Instantaneous normalized thrust fraction in `[0, 1]` (hypergolic valve transient only). */
  readonly thrustFraction: number;
  /** Instantaneous vacuum thrust along fixed body `+Z` axis (N). */
  readonly thrustN: number;
  /** Instantaneous propellant mass flow rate (kg / s). */
  readonly massFlowKgPerSec: number;
  /** Vacuum specific impulse (s). */
  readonly ispSec: number;
  /** Combustion chamber temperature estimate for plume/thermal telemetry (K). */
  readonly chamberTempK: number;
}

/** Actuator commands supplied to `LmAscentPhysicsEngine.step()` each tick. */
export interface LmAscentActuatorCommand {
  /** Fire pyrotechnic separation bolts releasing the Ascent Stage from the Descent Stage. */
  readonly fireStagingBolts: boolean;
  /** APS engine arm discrete. */
  readonly apsArmed: boolean;
  /** APS ignition command (fixed 15,570 N — non-throttleable, non-gimbaled). */
  readonly apsIgnited: boolean;
  /** Block II AGC output channel `0o05` (8 vertical RCS jets, bits 0..7). */
  readonly rcsChannel5: number;
  /** Block II AGC output channel `0o06` (8 horizontal RCS jets, bits 0..7). */
  readonly rcsChannel6: number;
}

/** Default quiescent ascent actuator command (engines off, un-staged). */
export const IDLE_ASCENT_ACTUATOR_COMMAND: LmAscentActuatorCommand = {
  fireStagingBolts: false,
  apsArmed: true,
  apsIgnited: false,
  rcsChannel5: 0,
  rcsChannel6: 0,
};

/**
 * Exact zero-reset initialization state for continuing directly from `P68_LANDED`
 * (or starting a surface-stay / liftoff scenario).
 */
export interface LmAscentInitialCondition {
  readonly missionTimeSec: number;
  readonly getSec: number;
  readonly positionEnuM: Vec3;
  readonly velocityEnuMps: Vec3;
  readonly attitude: Quat;
  readonly angularVelocityBodyRadPerSec: Vec3;
  readonly staged: boolean;
  readonly apsIgnited: boolean;
  readonly burnElapsedSec: number;
  readonly apsPropellantKg: number;
  readonly rcsPropellantKg: number;
  /** Residual DPS propellant left behind in the Descent Stage tanks on the surface (kg). */
  readonly descentResidualDpsPropKg: number;
  /** Recorded Tranquility Base ENU position of the Descent Stage once staged (m). */
  readonly descentStagePosEnuM: Vec3 | null;
  /** Recorded Tranquility Base ENU attitude of the Descent Stage once staged. */
  readonly descentStageAttEnu: Quat | null;
}

/** Output returned from `LmAscentPhysicsEngine.step()`. */
export interface AscentPhysicsStepResult {
  readonly state: VehicleState6Dof;
  readonly pipaDeltaPulses: Vec3;
  readonly cduAnglesRad: Vec3;
  readonly aps: ApsEngineState;
  readonly staged: boolean;
  readonly burnElapsedSec: number;
  readonly apsPropellantKg: number;
  readonly rcsPropellantKg: number;
  readonly descentStagePosEnuM: Vec3 | null;
  readonly descentStageAttEnu: Quat | null;
}

/** Optional configuration overrides for the explicit `P12` Powered Ascent Guidance Solver. */
export interface P12AscentGuidanceOptions {
  /** Target insertion altitude above mean lunar datum (m; default `18,300`). */
  readonly targetInsertionAltM?: number;
  /** Target insertion radial velocity (m / s; default `9.8`). */
  readonly targetInsertionRadialVelMps?: number;
  /** Target insertion horizontal inertial speed (m / s; default `1,686`). */
  readonly targetInsertionHorizVelMps?: number;
  /**
   * Desired orbital angular momentum unit normal in `MOON_TRANQUILITY_ENU`
   * (default `[0, -1, 0]` = South, corresponding to retrograde Westward flight along `-X`).
   */
  readonly targetOrbitNormalEnu?: Vec3;
  /** Vertical rise duration before pitchover (s; default `10.0`). */
  readonly verticalRiseSec?: number;
  /** Fixed APS vacuum thrust (N; default `15,570`). */
  readonly apsThrustN?: number;
  /** Fixed APS vacuum Isp (s; default `311`). */
  readonly apsIspSec?: number;
}

/** Explicit `P12` Powered Ascent steering, attitude, and cutoff command output. */
export interface P12AscentSteeringOutput {
  readonly subphase: "VERTICAL_RISE" | "PITCHOVER_PEG" | "TERMINAL_CUTOFF" | "CUTOFF";
  /** Commanded unit thrust direction in `MOON_TRANQUILITY_ENU`. */
  readonly commandedThrustDirEnu: Vec3;
  /** Commanded LM Ascent Stage attitude quaternion (`body -> ENU`). */
  readonly commandedAttitude: Quat;
  /** True once insertion horizontal inertial velocity target is satisfied. */
  readonly cutoff: boolean;
  /** Remaining horizontal inertial velocity-to-go (m / s). */
  readonly velocityToGoMps: number;
  /** Estimated time-to-go until APS cutoff (s). */
  readonly timeToCutoffSec: number;
  /** Current inertial radial altitude above mean lunar sphere (m). */
  readonly altitudeDatumM: number;
  /** Current inertial radial velocity (m / s). */
  readonly radialVelMps: number;
  /** Current inertial downrange horizontal speed in target orbital plane (m / s). */
  readonly horizVelMps: number;
  /** Current out-of-plane crossrange position error relative to target orbital plane (m). */
  readonly crossrangeM: number;
  /** Current out-of-plane crossrange velocity error (m / s). */
  readonly crossrangeVelMps: number;
  /** Commanded pitch angle from local vertical toward downrange (deg). */
  readonly pitchFromVerticalDeg: number;
}

// ---------------------------------------------------------------------------
// 1. Ascent Stage Mass Properties & Fixed RS-18 APS Propulsion
// ---------------------------------------------------------------------------

function finiteNonNeg(value: number): number {
  return Number.isFinite(value) && value > 0 ? value : 0;
}

function sanitizeVec3(v: Vec3, fallback: Vec3 = ZERO_VEC3): Vec3 {
  return Number.isFinite(v[0]) && Number.isFinite(v[1]) && Number.isFinite(v[2]) ? v : fallback;
}

function sanitizeQuat(q: Quat): Quat {
  return Number.isFinite(q[0]) &&
    Number.isFinite(q[1]) &&
    Number.isFinite(q[2]) &&
    Number.isFinite(q[3])
    ? q
    : IDENTITY_QUAT;
}

/**
 * Compute composite mass, 3D CG position in LM structural body frame, and full symmetric 3x3
 * inertia tensor for the LM-5 Eagle Ascent Stage (or stacked LM prior to staging).
 *
 * Authentic Grumman tank offset (Port Aerozine-50 tank + Starboard N2O4 tank) produces a
 * realistic ~1–2 cm lateral/fore-aft CG shift as APS propellant burns, generating a real
 * disturbance torque on the fixed non-gimbaled RS-18 engine that the 16-jet RCS must counter.
 */
export function computeLmAscentMassProperties(
  apsPropellantKg: number,
  rcsPropellantKg: number,
  staged = true,
  cgShiftWithBurn = true,
  descentResidualDpsPropKg = 0
): MassProperties {
  const aps = clamp(finiteNonNeg(apsPropellantKg), 0, LM_ASCENT_SPEC.apsPropellantLoadedKg * 1.1);
  const rcs = clamp(finiteNonNeg(rcsPropellantKg), 0, LM5_RCS_PROP_INITIAL_KG * 1.1);
  const descentExtra = staged ? 0 : finiteNonNeg(descentResidualDpsPropKg);
  const dryMassKg =
    LM_ASCENT_SPEC.dryMassKg + (staged ? 0 : LM_ASCENT_SPEC.descentStageLeftBehindDryMassKg);

  if (!cgShiftWithBurn) {
    const totalMassKg = dryMassKg + aps + rcs + descentExtra;
    const scale = totalMassKg / (LM_ASCENT_SPEC.dryMassKg + LM_ASCENT_SPEC.apsPropellantLoadedKg);
    return {
      dryMassKg,
      totalMassKg,
      cgBodyM: [0, 0, staged ? 1.4 : 0.4],
      inertiaDiagKgM2: [3_850 * scale, 4_150 * scale, 4_250 * scale],
      inertiaProductsKgM2: [0, 0, 0],
    };
  }

  const apsFuelKg = aps / (1 + APS_OF_RATIO);
  const apsOxKg = aps - apsFuelKg;
  const perRcsTankKg = 0.25 * rcs;
  const rcsLocalI: Vec3 = [0.04 * perRcsTankKg, 0.04 * perRcsTankKg, 0.04 * perRcsTankKg];

  const apsFill = clamp(aps / LM_ASCENT_SPEC.apsPropellantLoadedKg, 0, 1);
  const tankLiquidZ = 1.16 + 0.16 * apsFill;

  const components: AscentRigidComponent[] = [
    ...ASCENT_FIXED_COMPONENTS,
    // Port Aerozine-50 spherical fuel tank (slightly further from centerline to balance heavier N2O4)
    {
      massKg: apsFuelKg,
      posBodyM: [-0.035, 0.76, tankLiquidZ],
      localInertiaDiag: [0.16 * apsFuelKg, 0.16 * apsFuelKg, 0.16 * apsFuelKg],
    },
    // Starboard N2O4 spherical oxidizer tank (closer to centerline; slight ~1.5 cm net CG offset)
    {
      massKg: apsOxKg,
      posBodyM: [-0.035, -0.465, tankLiquidZ],
      localInertiaDiag: [0.14 * apsOxKg, 0.14 * apsOxKg, 0.14 * apsOxKg],
    },
    // 4 Ascent RCS propellant tanks
    { massKg: perRcsTankKg, posBodyM: ASCENT_RCS_TANK_POSITIONS[0], localInertiaDiag: rcsLocalI },
    { massKg: perRcsTankKg, posBodyM: ASCENT_RCS_TANK_POSITIONS[1], localInertiaDiag: rcsLocalI },
    { massKg: perRcsTankKg, posBodyM: ASCENT_RCS_TANK_POSITIONS[2], localInertiaDiag: rcsLocalI },
    { massKg: perRcsTankKg, posBodyM: ASCENT_RCS_TANK_POSITIONS[3], localInertiaDiag: rcsLocalI },
  ];

  if (!staged) {
    components.push(DESCENT_STAGE_COMPONENT);
    if (descentExtra > 0) {
      components.push({
        massKg: descentExtra,
        posBodyM: [0.0, 0.0, -1.25],
        localInertiaDiag: [0.5 * descentExtra, 0.5 * descentExtra, 0.9 * descentExtra],
      });
    }
  }

  let totalMass = 0;
  let mx = 0;
  let my = 0;
  let mz = 0;
  for (let i = 0; i < components.length; i++) {
    const c = components[i];
    totalMass += c.massKg;
    mx += c.massKg * c.posBodyM[0];
    my += c.massKg * c.posBodyM[1];
    mz += c.massKg * c.posBodyM[2];
  }

  const invM = 1 / Math.max(totalMass, 1);
  const cgX = mx * invM;
  const cgY = my * invM;
  const cgZ = mz * invM;

  let ixx = 0;
  let iyy = 0;
  let izz = 0;
  let ixy = 0;
  let ixz = 0;
  let iyz = 0;

  for (let i = 0; i < components.length; i++) {
    const c = components[i];
    const m = c.massKg;
    if (m <= 0) continue;
    const dx = c.posBodyM[0] - cgX;
    const dy = c.posBodyM[1] - cgY;
    const dz = c.posBodyM[2] - cgZ;

    ixx += c.localInertiaDiag[0] + m * (dy * dy + dz * dz);
    iyy += c.localInertiaDiag[1] + m * (dx * dx + dz * dz);
    izz += c.localInertiaDiag[2] + m * (dx * dx + dy * dy);
    ixy -= m * dx * dy;
    ixz -= m * dx * dz;
    iyz -= m * dy * dz;
  }

  return {
    dryMassKg,
    totalMassKg: totalMass,
    cgBodyM: [cgX, cgY, cgZ],
    inertiaDiagKgM2: [ixx, iyy, izz],
    inertiaProductsKgM2: [ixy, ixz, iyz],
  };
}

/** Create initial RS-18 / LMAE Ascent Propulsion System state. */
export function createInitialApsState(ignited = false): ApsEngineState {
  const frac = ignited ? 1 : 0;
  const thrustN = APS_FIXED_THRUST_N * frac;
  return {
    armed: true,
    ignited,
    thrustFraction: frac,
    thrustN,
    massFlowKgPerSec: ignited ? APS_MASS_FLOW_KG_S : 0,
    ispSec: APS_ISP_VAC_SEC,
    chamberTempK: ignited ? 2_950 : 290,
  };
}

/**
 * Advance the fixed, non-throttleable, non-gimbaled RS-18 APS engine by `dtSec`.
 */
export function stepApsEngine(
  prev: ApsEngineState,
  armed: boolean,
  ignited: boolean,
  apsPropellantRemainingKg: number,
  dtSec: number
): ApsEngineState {
  const canFire = armed && ignited && apsPropellantRemainingKg > 1e-4;
  const targetFrac = canFire ? 1 : 0;
  const alpha = dtSec > 0 ? 1 - Math.exp(-dtSec / APS_VALVE_LAG_SEC) : 0;
  let thrustFraction = prev.thrustFraction + (targetFrac - prev.thrustFraction) * alpha;
  if (!canFire && thrustFraction < 1e-4) {
    thrustFraction = 0;
  } else if (canFire && thrustFraction > 1 - 1e-4) {
    thrustFraction = 1;
  }

  const thrustN = APS_FIXED_THRUST_N * thrustFraction;
  const massFlowKgPerSec = thrustN > 0 ? thrustN / (APS_ISP_VAC_SEC * STANDARD_G0) : 0;
  const targetTempK = thrustN > 0 ? 2_950 : 290;
  const thermalTau = targetTempK > prev.chamberTempK ? 0.9 : 4.0;
  const thermalAlpha = dtSec > 0 ? 1 - Math.exp(-dtSec / thermalTau) : 0;
  const chamberTempK = prev.chamberTempK + (targetTempK - prev.chamberTempK) * thermalAlpha;

  return {
    armed,
    ignited: canFire,
    thrustFraction,
    thrustN,
    massFlowKgPerSec,
    ispSec: APS_ISP_VAC_SEC,
    chamberTempK,
  };
}

/**
 * Compute fixed non-gimbaled RS-18 APS force (`[0, 0, thrustN]`) and CG-offset disturbance
 * torque `(r_nozzle - r_cg) × F_aps` in LM body frame.
 */
export function computeApsForceAndTorque(
  aps: Pick<ApsEngineState, "thrustN">,
  cgBodyM: Vec3
): { readonly forceBodyN: Vec3; readonly torqueBodyNm: Vec3 } {
  if (aps.thrustN <= 0) {
    return { forceBodyN: ZERO_VEC3, torqueBodyNm: ZERO_VEC3 };
  }
  const forceBodyN: Vec3 = [0, 0, aps.thrustN];
  const arm = vecSub(APS_NOZZLE_MOUNT_BODY_M, cgBodyM);
  const torqueBodyNm = vecCross(arm, forceBodyN);
  return { forceBodyN, torqueBodyNm };
}

// ---------------------------------------------------------------------------
// 2. Explicit P12 Powered Ascent Guidance (Vertical Rise + Linear-Tangent PEG)
// ---------------------------------------------------------------------------

/**
 * Pure float64 explicit Apollo `P12` Lunar Powered Ascent Guidance solver.
 *
 * Implements:
 * 1. Vertical Rise (`0..10 s`) straight along local lunar vertical to clear the Descent Stage
 *    and Tranquility Base surface hazards.
 * 2. Smooth Pitchover + Powered Explicit Guidance (PEG linear-tangent radial steering +
 *    coupled out-of-plane crossrange nulling into CSM-107 Columbia's orbital plane).
 * 3. Terminal velocity-to-go cutoff steering targeting exact insertion
 *    (`alt ≈ 18.3 km`, `v_r ≈ 9.8 m/s`, `v_horiz ≈ 1,686 m/s`, `|v_crossrange| < 1 m/s`).
 */
export function computeP12AscentSteering(
  posEnuM: Vec3,
  velEnuMps: Vec3,
  totalMassKg: number,
  burnElapsedSec: number,
  options?: P12AscentGuidanceOptions
): P12AscentSteeringOutput {
  const safeMassKg = Number.isFinite(totalMassKg) && totalMassKg > 500 ? totalMassKg : 3_500;
  const safeBurnElapsed =
    Number.isFinite(burnElapsedSec) && burnElapsedSec > 0 ? burnElapsedSec : 0;

  const targetAltM =
    options?.targetInsertionAltM !== undefined && Number.isFinite(options.targetInsertionAltM)
      ? Math.max(5_000, options.targetInsertionAltM)
      : LM_ASCENT_SPEC.targetInsertionAltM;
  const targetVrMps =
    options?.targetInsertionRadialVelMps !== undefined &&
    Number.isFinite(options.targetInsertionRadialVelMps)
      ? options.targetInsertionRadialVelMps
      : LM_ASCENT_SPEC.targetInsertionRadialVelMps;
  const targetVhMps =
    options?.targetInsertionHorizVelMps !== undefined &&
    Number.isFinite(options.targetInsertionHorizVelMps)
      ? Math.max(500, options.targetInsertionHorizVelMps)
      : LM_ASCENT_SPEC.targetInsertionHorizVelMps;
  const verticalRiseSec =
    options?.verticalRiseSec !== undefined && Number.isFinite(options.verticalRiseSec)
      ? Math.max(0, options.verticalRiseSec)
      : P12_VERTICAL_RISE_SEC;
  const apsThrustN =
    options?.apsThrustN !== undefined &&
    Number.isFinite(options.apsThrustN) &&
    options.apsThrustN > 0
      ? options.apsThrustN
      : APS_FIXED_THRUST_N;
  const apsIspSec =
    options?.apsIspSec !== undefined && Number.isFinite(options.apsIspSec) && options.apsIspSec > 0
      ? options.apsIspSec
      : APS_ISP_VAC_SEC;

  // Convert local rotating ENU state into Moon-centered inertial velocity expressed in ENU basis
  const safePosEnu = sanitizeVec3(posEnuM);
  const safeVelEnu = sanitizeVec3(velEnuMps);
  const rVec = getRadialVectorFromMoonCenter(safePosEnu);
  const r = Math.max(vecNorm(rVec), MOON_RADIUS * 0.5);
  const uR = vecScale(rVec, 1 / r);
  const vInertial = vecAdd(safeVelEnu, vecCross(MOON_TRANQUILITY_GRAVITY_FRAME.omegaVec, rVec));

  // Target orbital angular momentum unit normal (default [0, -1, 0] = South for retrograde Westward orbit)
  const uH = vecNormalize(
    sanitizeVec3(options?.targetOrbitNormalEnu ?? [0, -1, 0], [0, -1, 0]),
    [0, -1, 0]
  );
  // In-plane downrange horizontal unit vector (uH x uR -> West [-1, 0, 0] at origin)
  const uTheta = vecNormalize(vecCross(uH, uR), [-1, 0, 0]);
  // Orthonormal out-of-plane unit vector aligned with uH (uR x uTheta -> South [0, -1, 0])
  const uN = vecNormalize(vecCross(uR, uTheta), uH);

  const altitudeDatumM = r - MOON_RADIUS;
  const vR = vecDot(vInertial, uR);
  const vTheta = vecDot(vInertial, uTheta);
  const zOop = vecDot(rVec, uH);
  const vOop = vecDot(vInertial, uH);

  const rTarget = MOON_RADIUS + targetAltM;
  const rAvg = 0.5 * (r + rTarget);
  const vGoHoriz = (rTarget * targetVhMps - r * vTheta) / rAvg;

  const ve = apsIspSec * STANDARD_G0;
  const mDot = apsThrustN / ve;
  const tau = safeMassKg / mDot;

  // Cutoff check: once target horizontal inertial velocity is achieved after initial climb
  const cutoff =
    safeBurnElapsed > Math.max(30, verticalRiseSec + 10) && vTheta >= targetVhMps - 0.15;
  if (cutoff) {
    const thrustDirEnu = uTheta;
    const bodyYEnu = uN;
    const bodyXEnu = vecNormalize(vecCross(bodyYEnu, thrustDirEnu), vecScale(uR, -1));
    const commandedAttitude = quatFromBasisEnu(bodyXEnu, bodyYEnu, thrustDirEnu);
    return {
      subphase: "CUTOFF",
      commandedThrustDirEnu: thrustDirEnu,
      commandedAttitude,
      cutoff: true,
      velocityToGoMps: 0,
      timeToCutoffSec: 0,
      altitudeDatumM,
      radialVelMps: vR,
      horizVelMps: vTheta,
      crossrangeM: zOop,
      crossrangeVelMps: vOop,
      pitchFromVerticalDeg: 90,
    };
  }

  // Iterative Powered Explicit Guidance (PEG) linear-tangent solve for (T_go, A, B, A_y, B_y)
  const vGoPos = Math.max(0.5, vGoHoriz);
  let tgo = clamp(tau * (1 - Math.exp(-vGoPos / ve)), 0.1, 0.92 * tau);
  let aRad = 0;
  let bRad = 0;
  let aOop = 0;
  let bOop = 0;

  const g0 = MOON_MU / (r * r) - (vTheta * vTheta) / r;
  const gT = MOON_MU / (rTarget * rTarget) - (targetVhMps * targetVhMps) / rTarget;

  for (let iter = 0; iter < 5; iter++) {
    const tEval = clamp(tgo, 0.5, 0.92 * tau);
    const b0 = -ve * Math.log(Math.max(1e-6, 1 - tEval / tau));
    const b1 = b0 * tau - ve * tEval;
    const c0 = b0 * tEval - b1;
    const c1 = c0 * tau - 0.5 * ve * tEval * tEval;

    const dvGrav = -0.5 * (g0 + gT) * tEval;
    const drGrav = -(g0 / 3 + gT / 6) * tEval * tEval;

    const dvRadReq = targetVrMps - vR - dvGrav;
    const drRadReq = rTarget - r - vR * tEval - drGrav;

    const det = b0 * c1 - b1 * c0;
    if (tEval > 14 && Math.abs(det) > 1e-6) {
      aRad = (dvRadReq * c1 - drRadReq * b1) / det;
      bRad = (b0 * drRadReq - c0 * dvRadReq) / det;

      const dvOopReq = -vOop;
      const dyOopReq = -zOop - vOop * tEval;
      aOop = (dvOopReq * c1 - dyOopReq * b1) / det;
      bOop = (b0 * dyOopReq - c0 * dvOopReq) / det;
    } else {
      // Terminal velocity-to-go steering in final ~14 s (prevents end-of-burn lever-arm chatter)
      aRad = clamp(dvRadReq / Math.max(b0, 1e-3), -0.45, 0.45);
      bRad = 0;
      aOop = clamp(-vOop / Math.max(b0, 1e-3), -0.3, 0.3);
      bOop = 0;
    }

    // 3-point quadrature of horizontal cosine factor across remaining burn
    let fThetaSum = 0;
    for (const frac of [0.15, 0.5, 0.85]) {
      const tk = frac * tEval;
      const fr = clamp(aRad + bRad * tk, -0.88, 0.96);
      const fy = clamp(aOop + bOop * tk, -0.35, 0.35);
      fThetaSum += Math.sqrt(Math.max(0.15, 1 - fr * fr - fy * fy));
    }
    const fThetaAvg = fThetaSum / 3;
    const dvTotalReq = Math.max(0, vGoHoriz) / Math.max(0.25, fThetaAvg);
    tgo = clamp(tau * (1 - Math.exp(-dvTotalReq / ve)), 0.05, 0.94 * tau);
  }

  let subphase: P12AscentSteeringOutput["subphase"];
  let thrustDirEnu: Vec3;

  if (safeBurnElapsed < verticalRiseSec) {
    subphase = "VERTICAL_RISE";
    thrustDirEnu = uR;
  } else {
    subphase = tgo <= 14 ? "TERMINAL_CUTOFF" : "PITCHOVER_PEG";
    const frCmd = clamp(aRad, -0.85, 0.96);
    const fyCmd = clamp(aOop, -0.35, 0.35);
    const ftCmd = Math.sqrt(Math.max(0, 1 - frCmd * frCmd - fyCmd * fyCmd));
    const pegDir = vecNormalize(
      vecAdd(vecAdd(vecScale(uR, frCmd), vecScale(uTheta, ftCmd)), vecScale(uN, fyCmd)),
      uTheta
    );
    // Smooth 4-second pitchover blend immediately after vertical rise
    const pitchBlend = clamp((safeBurnElapsed - verticalRiseSec) / 4.0, 0, 1);
    thrustDirEnu = vecNormalize(vecLerp(uR, pegDir, pitchBlend), pegDir);
  }

  // Build continuous LM Ascent Stage attitude aligning +Z with thrustDirEnu and +Y with South (uN)
  const bodyZEnu = thrustDirEnu;
  const bodyYRaw = vecAddScaled(uN, bodyZEnu, -vecDot(uN, bodyZEnu));
  const bodyYEnu = vecNormalize(bodyYRaw, [0, -1, 0]);
  const bodyXEnu = vecNormalize(vecCross(bodyYEnu, bodyZEnu), uTheta);
  const commandedAttitude = quatFromBasisEnu(bodyXEnu, bodyYEnu, bodyZEnu);

  const cosPitch = clamp(vecDot(thrustDirEnu, uR), -1, 1);
  const pitchFromVerticalDeg = Math.acos(cosPitch) * (180 / Math.PI);

  return {
    subphase,
    commandedThrustDirEnu: thrustDirEnu,
    commandedAttitude,
    cutoff: false,
    velocityToGoMps: Math.max(0, vGoHoriz),
    timeToCutoffSec: tgo,
    altitudeDatumM,
    radialVelMps: vR,
    horizVelMps: vTheta,
    crossrangeM: zOop,
    crossrangeVelMps: vOop,
    pitchFromVerticalDeg,
  };
}

/**
 * Phase-plane Digital Autopilot (DAP) helper translating current attitude/rate and desired
 * attitude into conflict-free Block II LGC RCS channels `0o05` and `0o06`.
 *
 * Uses quadratic braking switching curves so the Ascent Stage tracks P12 pitchover slews
 * cleanly while compensating the fixed non-gimbaled RS-18 APS CG-offset torque.
 */
export function computeAscentRcsChannelWords(
  attitude: Quat,
  omegaBodyRadPerSec: Vec3,
  desiredAttitude: Quat,
  options?: {
    readonly deadbandRad?: number;
    readonly rateDeadbandRadPerSec?: number;
    readonly brakeAccelRadPerSec2?: number;
    readonly fourJetThresholdRad?: number;
  }
): { readonly rcsChannel5: number; readonly rcsChannel6: number; readonly attitudeErrorRad: Vec3 } {
  // Authentic Apollo LM Ascent DAP phase-plane deadbands prevent pulse chatter on lightweight ascent stage
  const deadband =
    options?.deadbandRad !== undefined ? finiteNonNeg(options.deadbandRad) : 1.2 * DEG_TO_RAD;
  const rateDeadband =
    options?.rateDeadbandRadPerSec !== undefined
      ? finiteNonNeg(options.rateDeadbandRadPerSec)
      : 1.4 * DEG_TO_RAD;
  const brakeAccel = Math.max(
    1e-4,
    options?.brakeAccelRadPerSec2 !== undefined ? finiteNonNeg(options.brakeAccelRadPerSec2) : 0.25
  );
  const fourJetThreshold =
    options?.fourJetThresholdRad !== undefined
      ? finiteNonNeg(options.fourJetThresholdRad)
      : 10.0 * DEG_TO_RAD;

  const qAtt = quatNormalize(sanitizeQuat(attitude));
  const qDes = quatNormalize(sanitizeQuat(desiredAttitude));
  const omega = sanitizeVec3(omegaBodyRadPerSec);

  let qErr = quatMul(quatConj(qAtt), qDes);
  if (qErr[0] < 0) {
    qErr = [-qErr[0], -qErr[1], -qErr[2], -qErr[3]];
  }
  const errBody: Vec3 = [2 * qErr[1], 2 * qErr[2], 2 * qErr[3]];

  const axisCmd = (err: number, rate: number): -1 | 0 | 1 => {
    const quadBrake = (rate * Math.abs(rate)) / (2 * brakeAccel);
    const linearLead = 0.45 * rate;
    const switchErr = err - linearLead - quadBrake;
    if (Math.abs(err) <= deadband && Math.abs(rate) <= rateDeadband) {
      return 0;
    }
    if (switchErr > deadband) return 1;
    if (switchErr < -deadband) return -1;
    if (rate > rateDeadband * 1.35) return -1;
    if (rate < -rateDeadband * 1.35) return 1;
    return 0;
  };

  const rollSign = axisCmd(errBody[0], omega[0]);
  const pitchSign = axisCmd(errBody[1], omega[1]);
  const yawSign = axisCmd(errBody[2], omega[2]);

  const maxErr = Math.max(Math.abs(errBody[0]), Math.abs(errBody[1]), Math.abs(errBody[2]));
  const fourJet = maxErr > fourJetThreshold;
  const { ch5, ch6 } = composeRcsChannelWords(pitchSign, rollSign, yawSign, fourJet);

  return {
    rcsChannel5: ch5,
    rcsChannel6: ch6,
    attitudeErrorRad: errBody,
  };
}

// ---------------------------------------------------------------------------
// 3. Presets & Landed-State Initializers
// ---------------------------------------------------------------------------

/** Build an upright Tranquility Base attitude facing West (`+X = West`, `+Y = South`, `+Z = Up`). */
export function buildTranquilitySurfaceAttitude(posEnuM: Vec3): Quat {
  const rVec = getRadialVectorFromMoonCenter(posEnuM);
  const uR = vecNormalize(rVec, [0, 0, 1]);
  const uSouth: Vec3 = [0, -1, 0];
  const uWest = vecNormalize(vecCross(uSouth, uR), [-1, 0, 0]);
  const uPort = vecNormalize(vecCross(uR, uWest), uSouth);
  return quatFromBasisEnu(uWest, uPort, uR);
}

/**
 * Create initial 6-DOF surface condition for `ASCENT_FULL` or `ASCENT_LIFTOFF` at
 * Statio Tranquillitatis (`actualTranquilityBaseEnuM`, `124:22:00 GET`).
 */
export function createAscentPresetInitialState(
  preset: AscentScenarioPreset = "ASCENT_FULL"
): LmAscentInitialCondition {
  const siteBase = TRANQUILITY_TERRAIN_META.actualTranquilityBaseEnuM;
  const terrainZ = getSurfaceEnuZ(siteBase[0], siteBase[1], true);
  // Align surface rest height with landed LM footpad datum (terrainZ - FOOTPAD_Z_BODY_M = terrainZ + 2.35 m)
  const posEnuM: Vec3 = [siteBase[0], siteBase[1], terrainZ - FOOTPAD_Z_BODY_M];
  const attitude = buildTranquilitySurfaceAttitude(posEnuM);

  const isImmediateLiftoff = preset === "ASCENT_LIFTOFF";
  return {
    missionTimeSec: 0,
    getSec: LM_ASCENT_SPEC.apollo11AscentGetOffsetSec - (isImmediateLiftoff ? 0 : 120),
    positionEnuM: posEnuM,
    velocityEnuMps: ZERO_VEC3,
    attitude,
    angularVelocityBodyRadPerSec: ZERO_VEC3,
    staged: isImmediateLiftoff,
    apsIgnited: isImmediateLiftoff,
    burnElapsedSec: 0,
    apsPropellantKg: LM_ASCENT_SPEC.apsPropellantLoadedKg,
    rcsPropellantKg: 245,
    descentResidualDpsPropKg: 350,
    descentStagePosEnuM: isImmediateLiftoff ? posEnuM : null,
    descentStageAttEnu: isImmediateLiftoff ? attitude : null,
  };
}

// ---------------------------------------------------------------------------
// 4. LmAscentPhysicsEngine (6-DOF RK4 Surface Stay + Pyrotechnic Staging + P12 Ascent)
// ---------------------------------------------------------------------------

/**
 * High-fidelity float64 6-DOF Apollo 11 Lunar Module Ascent Stage physics engine
 * operating in `MOON_TRANQUILITY_ENU` from Surface Stay through Pyrotechnic Staging
 * and RS-18 APS Powered Ascent to Lunar Orbit Insertion.
 */
export class LmAscentPhysicsEngine {
  private missionTimeSec = 0;
  private getSec = LM_ASCENT_SPEC.apollo11AscentGetOffsetSec;

  private posEnu: Vec3 = ZERO_VEC3;
  private velEnu: Vec3 = ZERO_VEC3;
  private accelEnu: Vec3 = ZERO_VEC3;
  private attitude: Quat = [1, 0, 0, 0];
  private omegaBody: Vec3 = ZERO_VEC3;

  private staged = false;
  private burnElapsedSec = 0;
  private apsPropKg = LM_ASCENT_SPEC.apsPropellantLoadedKg;
  private apsPropInitialKg = LM_ASCENT_SPEC.apsPropellantLoadedKg;
  private rcsPropKg = LM5_RCS_PROP_INITIAL_KG;
  private rcsPropInitialKg = LM5_RCS_PROP_INITIAL_KG;
  private descentResidualDpsPropKg = 0;
  private descentStagePosEnuM: Vec3 | null = null;
  private descentStageAttEnu: Quat | null = null;

  private mass!: MassProperties;
  private aps!: ApsEngineState;
  private rcsJets!: RcsJetState[];
  private rcsMinImpulseCreditSec = new Float64Array(16);
  private imu!: ImuState;
  private perturbations: PerturbationConfig;

  constructor(
    presetOrInit: AscentScenarioPreset | LmAscentInitialCondition = "ASCENT_FULL",
    perturbations: Partial<PerturbationConfig> = {}
  ) {
    this.perturbations = { ...DEFAULT_PERTURBATIONS, ...perturbations };
    if (typeof presetOrInit === "string") {
      this.loadPreset(presetOrInit);
    } else {
      this.resetFromInitialCondition(presetOrInit);
    }
  }

  /** Update perturbation configuration live without resetting vehicle state. */
  setPerturbations(patch: Partial<PerturbationConfig>): void {
    this.perturbations = { ...this.perturbations, ...patch };
    this.mass = computeLmAscentMassProperties(
      this.apsPropKg,
      this.rcsPropKg,
      this.staged,
      this.perturbations.cgShiftWithBurn,
      this.descentResidualDpsPropKg
    );
  }

  /** Return active perturbation configuration. */
  getPerturbations(): PerturbationConfig {
    return { ...this.perturbations };
  }

  /** Load a standalone lunar ascent preset. */
  loadPreset(preset: AscentScenarioPreset): VehicleState6Dof {
    return this.resetFromInitialCondition(createAscentPresetInitialState(preset));
  }

  /**
   * Zero-reset handoff directly from a landed `P68_LANDED` LM-5 Eagle `VehicleState6Dof`,
   * preserving exact landed Tranquility Base ENU position, attitude, `GET`, remaining
   * `lmApsPropKg` & `lmRcsPropKg`, and residual DPS propellant left on the surface.
   */
  resetFromExactLandedState(params: {
    readonly landedState: VehicleState6Dof;
    readonly lmApsPropKg: number;
    readonly lmRcsPropKg: number;
    readonly missionTimeSec?: number;
    readonly getSec?: number;
  }): VehicleState6Dof {
    const landed = params.landedState;
    const residualDps =
      finiteNonNeg(landed.propellant.dpsFuelKg) + finiteNonNeg(landed.propellant.dpsOxidizerKg);
    return this.resetFromInitialCondition({
      missionTimeSec: params.missionTimeSec ?? landed.missionTimeSec,
      getSec: params.getSec ?? landed.getSec,
      positionEnuM: landed.positionEnuM,
      velocityEnuMps: ZERO_VEC3,
      attitude: quatNormalize(landed.attitude),
      angularVelocityBodyRadPerSec: ZERO_VEC3,
      staged: false,
      apsIgnited: false,
      burnElapsedSec: 0,
      apsPropellantKg: finiteNonNeg(params.lmApsPropKg),
      rcsPropellantKg: finiteNonNeg(params.lmRcsPropKg),
      descentResidualDpsPropKg: residualDps,
      descentStagePosEnuM: landed.positionEnuM,
      descentStageAttEnu: quatNormalize(landed.attitude),
    });
  }

  /** Initialize from an explicit 6-DOF Ascent Stage condition. */
  resetFromInitialCondition(init: LmAscentInitialCondition): VehicleState6Dof {
    this.missionTimeSec = Number.isFinite(init.missionTimeSec) ? init.missionTimeSec : 0;
    this.getSec = Number.isFinite(init.getSec)
      ? init.getSec
      : LM_ASCENT_SPEC.apollo11AscentGetOffsetSec;
    this.posEnu = [...init.positionEnuM] as Vec3;
    this.velEnu = [...init.velocityEnuMps] as Vec3;
    this.accelEnu = ZERO_VEC3;
    this.attitude = quatNormalize(init.attitude);
    this.omegaBody = [...init.angularVelocityBodyRadPerSec] as Vec3;

    this.staged = init.staged;
    this.burnElapsedSec = finiteNonNeg(init.burnElapsedSec);
    this.apsPropKg = finiteNonNeg(init.apsPropellantKg);
    this.apsPropInitialKg = Math.max(this.apsPropKg, LM_ASCENT_SPEC.apsPropellantLoadedKg);
    this.rcsPropKg = finiteNonNeg(init.rcsPropellantKg);
    this.rcsPropInitialKg = Math.max(this.rcsPropKg, LM5_RCS_PROP_INITIAL_KG);
    this.descentResidualDpsPropKg = finiteNonNeg(init.descentResidualDpsPropKg);
    this.descentStagePosEnuM = init.descentStagePosEnuM
      ? ([...init.descentStagePosEnuM] as Vec3)
      : ([...init.positionEnuM] as Vec3);
    this.descentStageAttEnu = init.descentStageAttEnu
      ? quatNormalize(init.descentStageAttEnu)
      : quatNormalize(init.attitude);

    this.mass = computeLmAscentMassProperties(
      this.apsPropKg,
      this.rcsPropKg,
      this.staged,
      this.perturbations.cgShiftWithBurn,
      this.descentResidualDpsPropKg
    );
    this.aps = createInitialApsState(init.apsIgnited && this.staged);
    this.rcsJets = createInitialRcsJets();
    this.rcsMinImpulseCreditSec = new Float64Array(16);
    this.imu = createInitialImuState(this.attitude, this.omegaBody);

    return this.getSnapshot();
  }

  /**
   * Advance the 6-DOF Ascent Stage physics by `dtSec`.
   *
   * - While resting on the Descent Stage (`!staged` and `!cmd.fireStagingBolts` and `!cmd.apsIgnited`),
   *   holds exact surface rest with zero numerical drift even at 256x time warp while advancing
   *   clocks and IMU gravity reaction.
   * - Once staging bolts fire (or APS ignites), locks the Descent Stage position at Tranquility
   *   Base and integrates full 6-DOF RK4 ascent dynamics.
   */
  step(
    dtSec: number,
    cmd: LmAscentActuatorCommand = IDLE_ASCENT_ACTUATOR_COMMAND
  ): AscentPhysicsStepResult {
    if (!Number.isFinite(dtSec) || dtSec <= 0) {
      return this.buildStepResult(ZERO_VEC3);
    }

    // Pyrotechnic staging bolts latch once fired (or automatically on APS ignition)
    if (!this.staged && (cmd.fireStagingBolts || (cmd.apsArmed && cmd.apsIgnited))) {
      this.staged = true;
      this.descentStagePosEnuM = [...this.posEnu] as Vec3;
      this.descentStageAttEnu = quatNormalize(this.attitude);
      this.mass = computeLmAscentMassProperties(
        this.apsPropKg,
        this.rcsPropKg,
        true,
        this.perturbations.cgShiftWithBurn,
        this.descentResidualDpsPropKg
      );
    }

    // Surface Stay rest mode (exact zero-drift support for multi-hour surface stays)
    if (!this.staged) {
      this.velEnu = ZERO_VEC3;
      this.omegaBody = ZERO_VEC3;
      this.accelEnu = ZERO_VEC3;
      const gEnu = computeLunarGravityEnu(this.posEnu, ZERO_VEC3, this.perturbations);
      const supportSpecForceBody = quatInvRotateVec(this.attitude, vecScale(gEnu, -1));
      const imuStep = stepImu(this.imu, supportSpecForceBody, this.attitude, ZERO_VEC3, dtSec);
      this.imu = imuStep.imu;
      this.missionTimeSec += dtSec;
      this.getSec += dtSec;
      return this.buildStepResult(imuStep.pipaDeltaPulses);
    }

    const maxSubstep = 0.05;
    const substeps = Math.max(1, Math.ceil(dtSec / maxSubstep));
    const h = dtSec / substeps;

    let pipaDx = 0;
    let pipaDy = 0;
    let pipaDz = 0;

    for (let s = 0; s < substeps; s++) {
      const subPipa = this.stepSingleSubstep(h, cmd);
      pipaDx += subPipa[0];
      pipaDy += subPipa[1];
      pipaDz += subPipa[2];
    }

    return this.buildStepResult([pipaDx, pipaDy, pipaDz]);
  }

  private stepSingleSubstep(h: number, cmd: LmAscentActuatorCommand): Vec3 {
    // 1. Advance fixed RS-18 APS engine
    this.aps = stepApsEngine(this.aps, cmd.apsArmed, cmd.apsIgnited, this.apsPropKg, h);
    if (this.aps.ignited) {
      this.burnElapsedSec += h;
    }

    // 2. Advance 16-jet LM RCS driven by Block II AGC channels 0o05 and 0o06
    const rcsStep = stepRcsJets(
      this.rcsJets,
      cmd.rcsChannel5,
      cmd.rcsChannel6,
      this.rcsPropKg,
      h,
      this.rcsMinImpulseCreditSec
    );
    this.rcsJets = rcsStep.jets;

    // 3. Recompute Ascent Stage mass, CG, and full 3x3 inertia tensor
    this.mass = computeLmAscentMassProperties(
      this.apsPropKg,
      this.rcsPropKg,
      true,
      this.perturbations.cgShiftWithBurn,
      0
    );
    const { inertia, invInertia } = buildInertiaAndInverse(this.mass);

    const apsFT = computeApsForceAndTorque(this.aps, this.mass.cgBodyM);
    const rcsFT = computeRcsForceAndTorque(this.rcsJets, this.mass.cgBodyM);
    const propForceBody = vecAdd(apsFT.forceBodyN, rcsFT.forceBodyN);
    const propTorqueBody = vecAdd(apsFT.torqueBodyNm, rcsFT.torqueBodyNm);
    const invMass = 1 / Math.max(this.mass.totalMassKg, 1);
    const specificForceBody = vecScale(propForceBody, invMass);

    const evaluate = (y: Rigid6DofState): Rigid6DofDerivative => {
      const qUnit = quatNormalize(y.quat);
      const gEnu = computeLunarGravityEnu(y.pos, y.vel, this.perturbations);
      const propForceEnu = quatRotateVec(qUnit, propForceBody);
      const totalAccel = vecAddScaled(gEnu, propForceEnu, invMass);
      const omegaDot = eulerAngularAccel(inertia, invInertia, y.omegaBody, propTorqueBody);
      const quatDot = quatDerivative(qUnit, y.omegaBody);
      return {
        posDot: y.vel,
        velDot: totalAccel,
        quatDot,
        omegaDot,
        specificForceBody,
        totalAccel,
      };
    };

    const rk4 = rk4StepRigid6Dof(
      {
        pos: this.posEnu,
        vel: this.velEnu,
        quat: this.attitude,
        omegaBody: this.omegaBody,
      },
      h,
      evaluate
    );

    this.posEnu = rk4.state.pos;
    this.velEnu = rk4.state.vel;
    this.attitude = rk4.state.quat;
    this.omegaBody = rk4.state.omegaBody;
    this.accelEnu = rk4.avgAccel;

    // 4. Consume real APS and RCS propellants
    if (this.aps.massFlowKgPerSec > 0 && this.apsPropKg > 0) {
      this.apsPropKg = Math.max(0, this.apsPropKg - this.aps.massFlowKgPerSec * h);
    }
    if (rcsStep.totalMassFlowKgPerSec > 0 && this.rcsPropKg > 0) {
      this.rcsPropKg = Math.max(0, this.rcsPropKg - rcsStep.totalMassFlowKgPerSec * h);
    }

    // Recompute post-burn mass properties
    this.mass = computeLmAscentMassProperties(
      this.apsPropKg,
      this.rcsPropKg,
      true,
      this.perturbations.cgShiftWithBurn,
      0
    );

    // 5. Advance closed-loop IMU (PIPA pulses + CDU gimbal angles)
    const imuStep = stepImu(this.imu, rk4.avgSpecificForceBody, this.attitude, this.omegaBody, h);
    this.imu = imuStep.imu;

    // 6. Advance clocks
    this.missionTimeSec += h;
    this.getSec += h;

    return imuStep.pipaDeltaPulses;
  }

  private buildStepResult(pipaDeltaPulses: Vec3): AscentPhysicsStepResult {
    return {
      state: this.getSnapshot(),
      pipaDeltaPulses,
      cduAnglesRad: this.imu.gimbalAnglesRad,
      aps: this.aps,
      staged: this.staged,
      burnElapsedSec: this.burnElapsedSec,
      apsPropellantKg: this.apsPropKg,
      rcsPropellantKg: this.rcsPropKg,
      descentStagePosEnuM: this.descentStagePosEnuM,
      descentStageAttEnu: this.descentStageAttEnu,
    };
  }

  /** Return current APS propellant mass (kg). */
  getApsPropellantKg(): number {
    return this.apsPropKg;
  }

  /** Return current LM RCS propellant mass (kg). */
  getRcsPropellantKg(): number {
    return this.rcsPropKg;
  }

  /** Return whether the Ascent Stage has separated from the Descent Stage. */
  isStaged(): boolean {
    return this.staged;
  }

  /** Return the exact left-behind Descent Stage ENU position (m). */
  getDescentStagePosEnuM(): Vec3 | null {
    return this.descentStagePosEnuM;
  }

  /** Produce an immutable `VehicleState6Dof` telemetry snapshot of the Ascent Stage. */
  getSnapshot(): VehicleState6Dof {
    const eulerAnglesRad = quatToEulerZYX(this.attitude);
    const altitudeM = getAltitudeAboveTerrain(
      this.posEnu,
      this.perturbations.boulderFieldAtLanding
    );
    const terrainElevationM = getSurfaceEnuZ(
      this.posEnu[0],
      this.posEnu[1],
      this.perturbations.boulderFieldAtLanding
    );
    const { verticalSpeedMps, horizontalSpeedMps } = decomposeSurfaceVelocity(
      this.posEnu,
      this.velEnu,
      MOON_TRANQUILITY_GRAVITY_FRAME
    );

    const originPos =
      this.descentStagePosEnuM ?? TRANQUILITY_TERRAIN_META.actualTranquilityBaseEnuM;
    const slantRangeToTargetM = vecDistance(this.posEnu, originPos);

    const apsFuelKg = this.apsPropKg / (1 + APS_OF_RATIO);
    const apsOxKg = this.apsPropKg - apsFuelKg;
    const apsPct = clamp((this.apsPropKg / Math.max(this.apsPropInitialKg, 1)) * 100, 0, 100);
    const burnSecondsRemaining = this.apsPropKg / APS_MASS_FLOW_KG_S;

    const propellant: PropellantTankState = {
      dpsFuelKg: apsFuelKg,
      dpsOxidizerKg: apsOxKg,
      dpsPropellantTotalKg: this.apsPropKg,
      dpsPropellantInitialKg: this.apsPropInitialKg,
      dpsPropellantPct: apsPct,
      hoverSecondsRemaining: burnSecondsRemaining,
      rcsPropellantKg: this.rcsPropKg,
      rcsPropellantInitialKg: this.rcsPropInitialKg,
      sloshAngleRad: [0, 0],
      lowLevelLight: apsPct <= 5.5,
    };

    // Mirror active RS-18 APS engine into `VehicleState6Dof.dps` so generic gauges work seamlessly
    const mainEngineMirror: DpsState = {
      armed: this.aps.armed,
      ignited: this.aps.ignited,
      throttleCmd: this.aps.ignited ? 1 : 0,
      throttleActual: this.aps.thrustFraction,
      thrustN: this.aps.thrustN,
      massFlowKgPerSec: this.aps.massFlowKgPerSec,
      ispSec: this.aps.ispSec,
      gimbalPitchRad: 0,
      gimbalRollRad: 0,
      gimbalPitchCmdRad: 0,
      gimbalRollCmdRad: 0,
      chamberTempK: this.aps.chamberTempK,
      exhaustPlumeFactor: this.aps.thrustFraction,
    };

    return {
      missionTimeSec: this.missionTimeSec,
      getSec: this.getSec,
      positionEnuM: this.posEnu,
      velocityEnuMps: this.velEnu,
      accelerationEnuMps2: this.accelEnu,
      attitude: this.attitude,
      angularVelocityBodyRadPerSec: this.omegaBody,
      eulerAnglesRad,
      altitudeM,
      terrainElevationM,
      verticalSpeedMps,
      horizontalSpeedMps,
      slantRangeToTargetM,
      downrangeToTargetM: this.posEnu[0] - originPos[0],
      crossrangeToTargetM: this.posEnu[1] - originPos[1],
      mass: this.mass,
      propellant,
      dps: mainEngineMirror,
      rcsJets: this.rcsJets,
      legs: [],
      imu: this.imu,
      radar: ASCENT_NO_RADAR,
      contactLight: !this.staged,
      touchdownStatus: this.staged ? "IN_FLIGHT" : "LANDED_NOMINAL",
      touchdownVerticalSpeedMps: null,
      touchdownHorizontalSpeedMps: null,
      touchdownTiltDeg: null,
    };
  }
}
