/**
 * High-Fidelity 6-DOF Apollo 11 Command Module (CM-107 Columbia) Atmospheric Entry,
 * Lifting Bank-Angle Guidance, Sutton-Graves Heating, Earth Landing System (ELS)
 * Parachutes & Pacific Ocean Splashdown Physics Engine.
 *
 * Architecture & Invariants:
 * - 100% pure float64 TypeScript with zero React or DOM dependencies.
 * - Strict SI units throughout (m, kg, s, rad, N, N*m, Pa, K, W/cm^2, J/cm^2).
 * - Reference frame: `EARTH_RECOVERY_ENU` anchored to the USS Hornet (CV-12) recovery beacon
 *   at `(0, 0, 0)`, with Earth center at `(0, 0, -EARTH_RADIUS)` and exact rotating-Earth
 *   J2 + Coriolis + centrifugal dynamics via `GravityFrame`.
 * - Exact zero-reset Entry Interface handoff (`resetFromExactEntryState`) from `EARTH_INERTIAL`.
 * - Vehicle body frame (`body -> ENU`):
 *   - `+Z`: CM apex / docking tunnel axis (heat shield faces `-Z` into the airflow during entry;
 *     points `+Up` under parachutes and floating on the Pacific Ocean).
 *   - `+X`: CM dorsal / aerodynamic lift axis (`0 deg` bank = `+X` lift-up).
 *   - `+Y`: CM starboard/port orthogonal axis (`X x Y = Z`).
 */

import {
  AgcChannelIds,
  CM_REENTRY_SPEC,
  DEFAULT_PERTURBATIONS,
  DEG_TO_RAD,
  EARTH_MU,
  EARTH_OMEGA,
  EARTH_RADIUS,
  IDENTITY_MAT3,
  IDENTITY_QUAT,
  RAD_TO_DEG,
  STANDARD_G0,
  ZERO_VEC3,
  type DpsState,
  type ImuState,
  type LandingRadarState,
  type MassProperties,
  type Mat3,
  type PerturbationConfig,
  type PropellantTankState,
  type Quat,
  type RcsJetState,
  type RcsQuadId,
  type ReentryPhase,
  type ReentryTelemetry,
  type TouchdownStatus,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import { evaluateUs76Atmosphere } from "./atmosphere";
import {
  computeGravity,
  decomposeSurfaceVelocity,
  getAltitudeAboveDatum,
  getDownrangeArcM,
  getLocalUpUnit,
  type GravityFrame,
} from "./gravity";
import { rk4StepRigid6Dof, type Rigid6DofDerivative, type Rigid6DofState } from "./integrator";
import { createInitialImuState, stepImu } from "./sensors";
import {
  createDefaultPacificRecoverySite,
  createRecoveryGravityFrame,
  eciToRecoveryEnu,
  type RecoverySiteFrame,
} from "./teiTargeting";
import {
  buildInertiaMatrix,
  clamp,
  eulerAngularAccel,
  invertMat3,
  lerp,
  quatDerivative,
  quatFromBasisEnu,
  quatInvRotateVec,
  quatNormalize,
  quatRotateVec,
  quatToEulerZYX,
  vecAdd,
  vecAddScaled,
  vecCross,
  vecDot,
  vecNorm,
  vecNormalize,
  vecScale,
  vecSub,
  wrapAngleRad,
} from "./vecMath";

// ---------------------------------------------------------------------------
// Authentic CM-107 Physical, Thermal, Parachute & Ocean Constants
// ---------------------------------------------------------------------------

/** Sutton-Graves convective stagnation heating constant for Earth air (W * s^3 / (m^(5/2) * kg^(1/2))). */
const SUTTON_GRAVES_EARTH_K = 1.7415e-4;

/** Stefan-Boltzmann radiation constant (W / (m^2 * K^4)). */
const STEFAN_BOLTZMANN_SIGMA = 5.670374419e-8;

/** AVCOAT 5026-39 ablative heat-shield surface emissivity. */
const AVCOAT_EMISSIVITY = 0.85;

/** Effective heat of ablation for AVCOAT 5026-39 epoxy-novolac honeycomb (J / kg). */
const AVCOAT_HEAT_OF_ABLATION_J_PER_KG = 18_000_000;

/** Thermal-inertia time constant for AVCOAT char surface temperature response (s). */
const AVCOAT_THERMAL_TAU_SEC = 3.8;

/** Maximum allowable AVCOAT ablator mass loss budget (kg). */
const AVCOAT_MAX_ABLATION_KG = 180;

/** 3-parachute Ringsail cluster wake interference factor (`1,220 * 0.88 + 12.6 ~= 1,086 m^2` -> `~9.0 m/s`). */
const MAIN_CLUSTER_EFFICIENCY = 0.88;

/** Drogue parachute smooth inflation ramp duration (s). */
const DROGUE_INFLATION_SEC = 3.0;

/** Main parachute reefed + disreefed smooth inflation duration (s; 3s reefed + 4s disreef). */
const MAIN_INFLATION_SEC = 7.0;

/** Pacific Ocean seawater density (kg / m^3). */
const SEAWATER_DENSITY_KG_M3 = 1_025;

/** CM-107 effective moment arm for 12-jet CM-RCS roll/pitch/yaw couples (m). */
const CM_RCS_LEVER_ARM_M = 1.65;

/** Max CM-RCS torque per axis from redundant 2-jet Aerojet SE-8 couples (`2 * 414 N * 1.65 m`, N*m). */
const CM_RCS_MAX_TORQUE_NM = 2 * CM_REENTRY_SPEC.cmRcsJetThrustN * CM_RCS_LEVER_ARM_M;

/** Internal max RK4 integration substep for rock-solid high-G / chute / splashdown stability (s). */
const MAX_INTERNAL_SUBSTEP_SEC = 0.05;

/** Apollo CMC P63-P67 bank-angle predictor-corrector refresh cadence (2 Hz = 0.5 s). */
const CMC_GUIDANCE_UPDATE_SEC = 0.5;

/** Inertial Platform REFSMMAT transpose for `EARTH_RECOVERY_ENU` (`I_3`). */
export const REENTRY_REFSMMAT_TRANSPOSE: Mat3 = IDENTITY_MAT3;

/** Powered-off empty Landing Radar placeholder for Stage 5 CM-107. */
const EMPTY_REENTRY_RADAR: LandingRadarState = {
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
};

/** Inactive DPS placeholder for Stage 5 CM-107 (LM is jettisoned). */
const EMPTY_REENTRY_DPS: DpsState = {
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
  chamberTempK: 300,
  exhaustPlumeFactor: 0,
};

function finiteOr(value: number, fallback: number): number {
  return Number.isFinite(value) ? value : fallback;
}

function finiteNonNeg(value: number): number {
  return Number.isFinite(value) && value > 0 ? value : 0;
}

function isFiniteVec3(v: Vec3): boolean {
  return Number.isFinite(v[0]) && Number.isFinite(v[1]) && Number.isFinite(v[2]);
}

function smoothstep(edge0: number, edge1: number, x: number): number {
  const t = clamp((x - edge0) / (edge1 - edge0), 0, 1);
  return t * t * (3 - 2 * t);
}

// ---------------------------------------------------------------------------
// Public Command, Initial Condition & Guidance Interfaces
// ---------------------------------------------------------------------------

/** Explicit initial condition for `CmReentryPhysicsEngine` in `EARTH_RECOVERY_ENU`. */
export interface CmReentryInitialCondition {
  readonly missionTimeSec: number;
  readonly getSec: number;
  readonly positionEnuM: Vec3;
  readonly velocityEnuMps: Vec3;
  readonly attitude: Quat;
  readonly angularVelocityBodyRadPerSec: Vec3;
  readonly cmRcsPropellantKg: number;
  readonly recoverySite: RecoverySiteFrame;
  /** Residual SM SPS propellant carried into telemetry (0 after SM jettison, kg). */
  readonly spsPropellantKg?: number;
  readonly initialHeatLoadJcm2?: number;
  readonly initialAvcoatAblatedKg?: number;
  readonly initialPeakGLoad?: number;
  readonly drogueDeployed?: boolean;
  readonly drogueDeployFrac?: number;
  readonly mainChutesDeployed?: boolean;
  readonly mainChutesDeployFrac?: number;
}

/** Actuator / guidance command supplied to `CmReentryPhysicsEngine.step()`. */
export interface CmReentryCommand {
  /** Explicit bank angle command (rad; `0` = lift-up, `+-pi/2` = lateral, `+-pi` = lift-down). */
  readonly commandedBankAngleRad?: number | null;
  /** Enable onboard Apollo CMC P63–P67 numerical predictor-corrector bank guidance (default `true`). */
  readonly useAutoBankGuidance?: boolean;
  /** Optional direct manual CM-RCS rotational torque override in body frame (N*m). */
  readonly manualRcsTorqueBodyNm?: Vec3 | null;
  /** Optional manual drogue deployment trigger (auto-deploys at `<= 7,315 m`). */
  readonly deployDrogue?: boolean;
  /** Optional manual main-chute deployment trigger (auto-deploys at `<= 3,048 m`). */
  readonly deployMains?: boolean;
}

/** Combined 6-DOF vehicle state, reentry telemetry, phase & IMU output per physics tick. */
export interface CmReentryStepResult {
  readonly state: VehicleState6Dof;
  readonly reentry: ReentryTelemetry;
  readonly phase: ReentryPhase;
  readonly pipaDeltaPulses: Vec3;
}

/** Pure output of Apollo CMC Entry Bank-Angle Guidance (`computeCmcEntryBankAngle`). */
export interface CmEntryGuidanceResult {
  readonly commandedBankAngleRad: number;
  readonly commandedBankAngleDeg: number;
  readonly bankSign: -1 | 1;
  readonly cosBankCmd: number;
  readonly rangeToTargetM: number;
  readonly downrangeToTargetM: number;
  readonly crossrangeErrorM: number;
  readonly predictedRangeM: number;
  readonly subphase: "PRE_ENTRY" | "CAPTURE_P63" | "RANGE_CTRL_P64" | "TERMINAL_P67" | "CHUTES";
}

// ---------------------------------------------------------------------------
// Pure Aerodynamics, Sutton-Graves Heating & CM-107 Attitude Geometry
// ---------------------------------------------------------------------------

/** Aerodynamic coefficients and total drag area for CM-107 across hypersonic -> chute flight. */
export interface CmAeroSample {
  readonly cd: number;
  readonly cl: number;
  readonly cdAreaM2: number;
  readonly liftAreaM2: number;
  readonly liftToDrag: number;
  readonly trimAlphaRad: number;
}

/**
 * Evaluate CM-107 aerodynamic drag, lift, effective chute drag area, and trim AoA
 * smoothly from Mach 36 hypersonic entry down to subsonic 3-chute splashdown.
 */
export function evaluateCmAerodynamics(
  machNumber: number,
  drogueDeployFrac: number,
  mainChutesDeployFrac: number
): CmAeroSample {
  const m = finiteNonNeg(machNumber);
  const drogueF = clamp(finiteNonNeg(drogueDeployFrac), 0, 1);
  const mainF = clamp(finiteNonNeg(mainChutesDeployFrac), 0, 1);

  // Smooth hypersonic -> transonic -> subsonic transition
  const hyperBlend = smoothstep(0.8, 4.0, m);
  const transonicBump = 0.08 * Math.exp(-0.5 * ((m - 1.15) / 0.35) ** 2);
  const cdCapsule =
    lerp(CM_REENTRY_SPEC.subsonicCd, CM_REENTRY_SPEC.hypersonicCd, hyperBlend) + transonicBump;

  // Lift vanishes cleanly once drogue chutes inflate
  const chuteMask = clamp(1 - Math.max(drogueF, mainF), 0, 1);
  const clCapsule = lerp(0.06, CM_REENTRY_SPEC.hypersonicCl, hyperBlend) * chuteMask;
  const trimAlphaRad =
    lerp(4.0, CM_REENTRY_SPEC.trimAngleOfAttackDeg, hyperBlend) * DEG_TO_RAD * chuteMask;

  // Drogues cut away cleanly as main Ringsail chutes inflate; authentic 2-stage reefing curve
  // (0..0.45: 16% reefed canopy area to avoid opening shock; 0.45..1.0: disreef to 100%)
  const reefedAreaFrac =
    mainF <= 0
      ? 0
      : mainF < 0.45
        ? 0.16 * smoothstep(0, 0.45, mainF)
        : lerp(0.16, 1.0, smoothstep(0.45, 1.0, mainF));
  const drogueAreaFrac = smoothstep(0, 1, drogueF);
  const activeDrogueArea = drogueAreaFrac * (1 - mainF) * CM_REENTRY_SPEC.drogueCdAreaM2;
  const activeMainArea = reefedAreaFrac * CM_REENTRY_SPEC.mainCdAreaM2 * MAIN_CLUSTER_EFFICIENCY;
  const cdAreaM2 =
    cdCapsule * CM_REENTRY_SPEC.cmReferenceAreaM2 + activeDrogueArea + activeMainArea;
  const liftAreaM2 = clCapsule * CM_REENTRY_SPEC.cmReferenceAreaM2;
  const liftToDrag = cdAreaM2 > 1e-6 ? liftAreaM2 / cdAreaM2 : 0;

  return {
    cd: cdCapsule,
    cl: clCapsule,
    cdAreaM2,
    liftAreaM2,
    liftToDrag,
    trimAlphaRad,
  };
}

/**
 * Evaluate Apollo CM-107 stagnation point heating (W / cm^2):
 * - Sutton-Graves convective heating: `q_conv = 1.7415e-4 * sqrt(rho / R_n) * V^3` (W / m^2)
 * - Tauber-Sutton superorbital air shock-layer radiative heating active for `V > 8.2 km/s`
 */
export function evaluateStagnationHeating(
  densityKgM3: number,
  airspeedMps: number,
  noseRadiusM: number = CM_REENTRY_SPEC.cmNoseRadiusM
): {
  readonly convectiveWcm2: number;
  readonly radiativeWcm2: number;
  readonly totalWcm2: number;
} {
  const rho = finiteNonNeg(densityKgM3);
  const v = finiteNonNeg(airspeedMps);
  const rn = Math.max(0.5, finiteOr(noseRadiusM, CM_REENTRY_SPEC.cmNoseRadiusM));

  if (rho <= 1e-12 || v < 100) {
    return { convectiveWcm2: 0, radiativeWcm2: 0, totalWcm2: 0 };
  }

  const qConvWm2 = SUTTON_GRAVES_EARTH_K * Math.sqrt(rho / rn) * v * v * v;
  const convectiveWcm2 = qConvWm2 * 1e-4;

  // Smooth superorbital Tauber-Sutton air shock-layer radiative heating (> 8.0 km/s)
  let radiativeWcm2 = 0;
  const vKms = v * 1e-3;
  if (vKms > 8.0) {
    const dvNorm = (vKms - 8.0) / 2.5;
    radiativeWcm2 = 2.5e6 * Math.sqrt(rn) * Math.pow(rho, 1.2) * Math.pow(dvNorm, 3.6);
  }

  return {
    convectiveWcm2,
    radiativeWcm2,
    totalWcm2: convectiveWcm2 + radiativeWcm2,
  };
}

/**
 * Construct wind-frame lift reference triad `(vHat, lUp, lRight)` at `(posEnuM, velEnuMps)`:
 * - `vHat`: unit relative velocity vector
 * - `lUp`: unit lift-up vector in vertical plane `(vHat, localUp)`, perpendicular to `vHat`
 * - `lRight`: unit right-starboard lateral lift vector `vHat x lUp`
 */
function computeWindLiftTriad(
  posEnuM: Vec3,
  velAirEnuMps: Vec3,
  gravityFrame: GravityFrame
): {
  readonly speedMps: number;
  readonly vHat: Vec3;
  readonly localUp: Vec3;
  readonly lUp: Vec3;
  readonly lRight: Vec3;
} {
  const localUp = getLocalUpUnit(posEnuM, gravityFrame);
  const speedMps = vecNorm(velAirEnuMps);
  const fallbackForward: Vec3 = [1, 0, 0];
  const vHat = speedMps > 1e-3 ? vecScale(velAirEnuMps, 1 / speedMps) : fallbackForward;

  const uPerp = vecAddScaled(localUp, vHat, -vecDot(localUp, vHat));
  const uPerpNorm = vecNorm(uPerp);
  const lUp =
    uPerpNorm > 1e-5
      ? vecScale(uPerp, 1 / uPerpNorm)
      : vecNormalize(vecCross([0, 1, 0], vHat), [1, 0, 0]);
  const lRight = vecNormalize(vecCross(vHat, lUp), [0, -1, 0]);

  return { speedMps, vHat, localUp, lUp, lRight };
}

/**
 * Build CM-107 body -> ENU attitude quaternion for a given bank angle `bankAngleRad`
 * and trim AoA `trimAlphaRad` (`-Z` heat shield into wind, `+X` lift vector rolled by `bankAngleRad`).
 */
export function buildCmEntryAttitudeEnu(
  posEnuM: Vec3,
  velAirEnuMps: Vec3,
  bankAngleRad: number,
  trimAlphaRad: number,
  gravityFrame: GravityFrame
): Quat {
  const { vHat, lUp, lRight } = computeWindLiftTriad(posEnuM, velAirEnuMps, gravityFrame);
  const sigma = finiteOr(bankAngleRad, 0);
  const alpha = clamp(finiteOr(trimAlphaRad, 0), 0, 0.7);
  const lDir = vecNormalize(
    vecAdd(vecScale(lUp, Math.cos(sigma)), vecScale(lRight, Math.sin(sigma))),
    lUp
  );

  // +Z points aft/wake tilted by alpha toward +lDir so blunt heat shield (-Z) deflects airflow toward -lDir
  const zBody = vecNormalize(
    vecAdd(vecScale(vHat, -Math.cos(alpha)), vecScale(lDir, Math.sin(alpha))),
    vecScale(vHat, -1)
  );
  const xBody = vecNormalize(
    vecAdd(vecScale(vHat, Math.sin(alpha)), vecScale(lDir, Math.cos(alpha))),
    lDir
  );
  const yBody = vecNormalize(vecCross(zBody, xBody), [0, 1, 0]);
  return quatFromBasisEnu(xBody, yBody, zBody);
}

/**
 * Extract the physical bank angle `sigma` (rad, in `(-pi, pi]`) from CM-107's actual 6-DOF
 * rigid-body attitude quaternion relative to the wind-frame lift-up vector `lUp`.
 */
export function extractCmBankAngleRad(
  posEnuM: Vec3,
  velAirEnuMps: Vec3,
  attitude: Quat,
  gravityFrame: GravityFrame
): number {
  const { speedMps, vHat, lUp, lRight } = computeWindLiftTriad(posEnuM, velAirEnuMps, gravityFrame);
  if (speedMps < 5) return 0;
  const xBodyEnu = quatRotateVec(attitude, [1, 0, 0]);
  const xPerp = vecAddScaled(xBodyEnu, vHat, -vecDot(xBodyEnu, vHat));
  if (vecNorm(xPerp) < 1e-6) return 0;
  return Math.atan2(vecDot(xPerp, lRight), vecDot(xPerp, lUp));
}

// ---------------------------------------------------------------------------
// Apollo CMC P63/P64/P65/P67 Numerical Predictor-Corrector Bank-Angle Guidance
// ---------------------------------------------------------------------------

/**
 * Fast 2D spherical atmospheric entry downrange predictor used inside Apollo CMC
 * predictor-corrector guidance (`computeCmcEntryBankAngle`). Predicts remaining great-circle
 * range (m) from current `(altM, speedMps, gammaRad)` down to drogue deployment (`7,315 m`)
 * assuming constant effective vertical lift `cosBank`.
 */
export function predictRemainingEntryRangeM(
  altM: number,
  speedMps: number,
  gammaRad: number,
  cosBank: number,
  massKg: number = CM_REENTRY_SPEC.cmEntryTotalMassKg,
  coriolisUpPerMps: number = 0
): { readonly rangeM: number; readonly peakG: number; readonly skippedOut: boolean } {
  let h = clamp(finiteOr(altM, CM_REENTRY_SPEC.entryInterfaceAltM), 0, 250_000);
  let v = clamp(finiteNonNeg(speedMps), 1, 14_000);
  let gamma = clamp(finiteOr(gammaRad, -0.1), -Math.PI * 0.49, Math.PI * 0.49);
  const cB = clamp(finiteOr(cosBank, 0), -1, 1);
  const m = Math.max(1_000, finiteOr(massKg, CM_REENTRY_SPEC.cmEntryTotalMassKg));
  const corPerV = finiteOr(coriolisUpPerMps, 0);

  let rangeM = 0;
  let peakG = 0;
  let skippedOut = false;
  let t = 0;
  const tMax = 1_100;

  while (h > CM_REENTRY_SPEC.drogueDeployAltM && t < tMax && v > 120) {
    const atm = evaluateUs76Atmosphere(h);
    const mach = v / Math.max(1, atm.speedOfSoundMps);
    const aero = evaluateCmAerodynamics(mach, 0, 0);
    const q = 0.5 * atm.densityKgM3 * v * v;
    const dragAcc = (q * aero.cdAreaM2) / m;
    const liftAcc = (q * aero.liftAreaM2) / m;
    const gSense = Math.hypot(dragAcc, liftAcc) / STANDARD_G0;
    if (gSense > peakG) peakG = gSense;

    const r = EARTH_RADIUS + h;
    const g = EARTH_MU / (r * r);

    const stepDt = gSense > 1.5 ? 1.5 : h < 35_000 ? 2.5 : 4.0;
    const sinG = Math.sin(gamma);
    const cosG = Math.cos(gamma);

    // Include Earth-rotation Eotvos Coriolis upward term (+2 * omega_E * v_east * cosLat)
    const coriolisUp = corPerV * v * cosG;
    const vDot = -dragAcc - g * sinG;
    const gammaDot = (liftAcc * cB + ((v * v) / r - g + coriolisUp) * cosG) / Math.max(20, v);
    const hDot = v * sinG;
    const sDot = (EARTH_RADIUS / r) * v * cosG;

    v = Math.max(40, v + vDot * stepDt);
    gamma = clamp(gamma + gammaDot * stepDt, -Math.PI * 0.49, Math.PI * 0.49);
    h += hDot * stepDt;
    rangeM += sDot * stepDt;
    t += stepDt;

    if (h > 125_000 && gamma > 0.005) {
      skippedOut = true;
      break;
    }
  }

  return { rangeM, peakG, skippedOut };
}

/**
 * Pure Apollo CMC Entry Bank-Angle Guidance (`P63`/`P64`/`P65`/`P67`):
 * - Holds lift-up during initial capture (`P63`) to bound peak deceleration cleanly inside `5.5–7.5 G`.
 * - Runs a fast numerical range predictor-corrector (`P64`/`P65`/`P67`) solving the exact
 *   vertical lift component `cos(bank)` to steer downrange onto USS Hornet (`(0, 0, 0)`).
 * - Executes smooth lateral bank reversals (`±bank`) with velocity-scheduled hysteresis
 *   deadband to null crossrange error without chatter.
 */
export function computeCmcEntryBankAngle(
  posEnuM: Vec3,
  velEnuMps: Vec3,
  gLoad: number,
  prevBankSign: -1 | 1,
  gravityFrame: GravityFrame,
  massKg: number = CM_REENTRY_SPEC.cmEntryTotalMassKg,
  chutesDeployed: boolean = false
): CmEntryGuidanceResult {
  const safeSign: -1 | 1 = prevBankSign < 0 ? -1 : 1;
  if (!isFiniteVec3(posEnuM) || !isFiniteVec3(velEnuMps)) {
    return {
      commandedBankAngleRad: 0,
      commandedBankAngleDeg: 0,
      bankSign: safeSign,
      cosBankCmd: 1,
      rangeToTargetM: 0,
      downrangeToTargetM: 0,
      crossrangeErrorM: 0,
      predictedRangeM: 0,
      subphase: "PRE_ENTRY",
    };
  }

  const altM = getAltitudeAboveDatum(posEnuM, gravityFrame);
  const rangeToTargetM = getDownrangeArcM(posEnuM, gravityFrame);
  const { localUp, verticalSpeedMps, horizontalSpeedMps, horizontalVel } = decomposeSurfaceVelocity(
    posEnuM,
    velEnuMps,
    gravityFrame
  );
  const speedMps = vecNorm(velEnuMps);

  // Great-circle tangent vector from vehicle toward USS Hornet at `(0, 0, 0)` (radial unit `[0, 0, 1]`)
  const targetUp: Vec3 = [0, 0, 1];
  const toTargetRaw = vecAddScaled(targetUp, localUp, -vecDot(targetUp, localUp));
  const toTargetUnit = vecNormalize(toTargetRaw, [1, 0, 0]);
  const hVelUnit =
    horizontalSpeedMps > 5 ? vecScale(horizontalVel, 1 / horizontalSpeedMps) : toTargetUnit;
  const rightUnit = vecNormalize(vecCross(hVelUnit, localUp), [0, -1, 0]);

  const downrangeToTargetM = rangeToTargetM * vecDot(toTargetUnit, hVelUnit);
  // Positive crossrangeErrorM = target lies to the right/starboard -> want positive bankSign (+1)
  const crossrangeErrorM = rangeToTargetM * vecDot(toTargetUnit, rightUnit);

  if (chutesDeployed || altM <= CM_REENTRY_SPEC.drogueDeployAltM) {
    return {
      commandedBankAngleRad: 0,
      commandedBankAngleDeg: 0,
      bankSign: safeSign,
      cosBankCmd: 1,
      rangeToTargetM,
      downrangeToTargetM,
      crossrangeErrorM,
      predictedRangeM: 0,
      subphase: "CHUTES",
    };
  }

  // Authentic Apollo 11 velocity-scheduled lateral deadband (~18 km hypersonic -> ~2 km terminal)
  // Freeze bankSign once past target (downrangeToTargetM < 0) to prevent terminal chatter.
  const crossDeadbandM = clamp(1_200 + 0.00028 * speedMps * speedMps, 2_000, 18_000);
  let bankSign: -1 | 1 = safeSign;
  if (downrangeToTargetM >= 0) {
    if (crossrangeErrorM > crossDeadbandM) {
      bankSign = 1;
    } else if (crossrangeErrorM < -crossDeadbandM) {
      bankSign = -1;
    }
  }

  // Pre-entry above sensible atmosphere: hold lift-up (0 deg) ready for capture
  if (gLoad < 0.05 && altM > 82_000) {
    return {
      commandedBankAngleRad: 0,
      commandedBankAngleDeg: 0,
      bankSign,
      cosBankCmd: 1,
      rangeToTargetM,
      downrangeToTargetM,
      crossrangeErrorM,
      predictedRangeM: rangeToTargetM,
      subphase: "PRE_ENTRY",
    };
  }

  const gammaRad = Math.atan2(verticalSpeedMps, Math.max(1, horizontalSpeedMps));

  // Exact rotating-Earth Eotvos Coriolis coefficient along current ground track (-2 * (omega x hVelUnit) · localUp)
  const coriolisUpPerMps = -2 * vecDot(vecCross(gravityFrame.omegaVec, hVelUnit), localUp);

  // Evaluate zero-lift (ballistic) prediction to distinguish shallow skip-out risk from steep high-G entries
  const predBallistic = predictRemainingEntryRangeM(
    altM,
    speedMps,
    gammaRad,
    0.0,
    massKg,
    coriolisUpPerMps
  );

  // Superorbital capture priority: on shallow entries (-5.4..-5.9 deg) where zero-lift would skip
  // out or barely graze (< 4.2 G peak), command full lift-down (180 deg) until safely captured sub-orbital
  if (speedMps > 7_700 && gLoad < 4.5 && (predBallistic.skippedOut || predBallistic.peakG < 4.2)) {
    const cosCap = -1.0;
    const bankRad = bankSign * Math.acos(cosCap);
    return {
      commandedBankAngleRad: bankRad,
      commandedBankAngleDeg: bankRad * RAD_TO_DEG,
      bankSign,
      cosBankCmd: cosCap,
      rangeToTargetM,
      downrangeToTargetM,
      crossrangeErrorM,
      predictedRangeM: predBallistic.rangeM,
      subphase: "CAPTURE_P63",
    };
  }

  // Initial capture phase (P63): hold lift-up through the initial deceleration dive on nominal/steep
  // entries where ballistic flight would exceed 7.2 G, capping nominal peak G cleanly near ~6.4 G
  if (
    speedMps > 8_200 &&
    verticalSpeedMps < -120 &&
    !predBallistic.skippedOut &&
    predBallistic.peakG > 7.2
  ) {
    const cosInit = 0.96;
    const bankRad = bankSign * Math.acos(cosInit);
    return {
      commandedBankAngleRad: bankRad,
      commandedBankAngleDeg: bankRad * RAD_TO_DEG,
      bankSign,
      cosBankCmd: cosInit,
      rangeToTargetM,
      downrangeToTargetM,
      crossrangeErrorM,
      predictedRangeM: predBallistic.rangeM,
      subphase: "CAPTURE_P63",
    };
  }

  // Numerical predictor-corrector: allow full lift-down (`-1.0` = 180 deg) for shallow-corridor capture
  const targetDownrangeM = Math.max(0, downrangeToTargetM);
  let lo = -1.0;
  let hi = 0.96;

  // Enforce G-load safety ceiling at all hypersonic/supersonic speeds (caps secondary peak cleanly < 7.8 G)
  if (speedMps > 800 && verticalSpeedMps < -40 && gLoad > 5.8 && !predBallistic.skippedOut) {
    lo = Math.max(lo, clamp((gLoad - 5.6) * 0.55, 0.0, 0.96));
  }
  // Prevent atmospheric skip-out if ascending at high altitude
  if (verticalSpeedMps > 12 && altM > 53_000) {
    hi = Math.min(hi, clamp(0.0 - (verticalSpeedMps - 12) * 0.025, -1.0, 0.0));
  }
  if (lo > hi) {
    lo = hi;
  }

  // Bisect 6 iterations (ultra-fast: < 0.05 ms) to match predicted range to targetDownrangeM
  let bestCos = 0.5 * (lo + hi);
  let bestPred = predictRemainingEntryRangeM(
    altM,
    speedMps,
    gammaRad,
    bestCos,
    massKg,
    coriolisUpPerMps
  );

  for (let i = 0; i < 6; i++) {
    const mid = 0.5 * (lo + hi);
    const pred = predictRemainingEntryRangeM(
      altM,
      speedMps,
      gammaRad,
      mid,
      massKg,
      coriolisUpPerMps
    );
    bestCos = mid;
    bestPred = pred;

    if (pred.skippedOut || pred.rangeM > targetDownrangeM) {
      // Overshooting or skipping -> reduce lift (more bank toward lift-down)
      hi = mid;
    } else {
      // Undershooting -> increase lift (less bank toward lift-up)
      lo = mid;
    }
  }

  // Guarantee capture if even bisected cosBank predicts skip-out (full 180 deg lift-down)
  if (bestPred.skippedOut) {
    bestCos = -1.0;
  } else if (bestPred.peakG > 7.8 && speedMps > 1_200) {
    // Enforce G-load safety ceiling if predicted remaining trajectory exceeds 7.8 G
    const gBoost = clamp((bestPred.peakG - 7.8) * 0.32, 0, 0.7);
    bestCos = clamp(bestCos + gBoost, -1.0, 0.96);
  }

  // Keep minimum lateral authority (~18 deg bank) when significant crossrange error exists
  if (Math.abs(crossrangeErrorM) > crossDeadbandM * 0.7 && bestCos > 0.94 && speedMps > 800) {
    bestCos = 0.94;
  }

  const bankRad = bankSign * Math.acos(clamp(bestCos, -1, 1));
  const subphase = speedMps < 1_200 ? "TERMINAL_P67" : "RANGE_CTRL_P64";

  return {
    commandedBankAngleRad: bankRad,
    commandedBankAngleDeg: bankRad * RAD_TO_DEG,
    bankSign,
    cosBankCmd: bestCos,
    rangeToTargetM,
    downrangeToTargetM,
    crossrangeErrorM,
    predictedRangeM: bestPred.rangeM,
    subphase,
  };
}

// ---------------------------------------------------------------------------
// 12-Jet CM-RCS Definitions & Mass Properties
// ---------------------------------------------------------------------------

interface CmRcsJetDef {
  readonly id: string;
  readonly quad: RcsQuadId;
  readonly positionBodyM: Vec3;
  readonly forceDirBody: Vec3;
  readonly axis: 0 | 1 | 2;
  readonly sign: -1 | 1;
  readonly channel: number;
  readonly bitMask: number;
}

/** 12-jet CM-RCS entry thruster ring (2 redundant 6-jet systems: Pitch, Yaw, Roll couples). */
const CM_RCS_JET_DEFS: readonly CmRcsJetDef[] = [
  // Roll jets (+Z / -Z roll couples about body Z axis)
  {
    id: "CM-R1+",
    quad: 1,
    positionBodyM: [1.65, 0, -0.4],
    forceDirBody: [0, 1, 0],
    axis: 2,
    sign: 1,
    channel: AgcChannelIds.CHAN_ROLLJETS,
    bitMask: 1 << 0,
  },
  {
    id: "CM-R2+",
    quad: 3,
    positionBodyM: [-1.65, 0, -0.4],
    forceDirBody: [0, -1, 0],
    axis: 2,
    sign: 1,
    channel: AgcChannelIds.CHAN_ROLLJETS,
    bitMask: 1 << 1,
  },
  {
    id: "CM-R1-",
    quad: 1,
    positionBodyM: [1.65, 0, -0.4],
    forceDirBody: [0, -1, 0],
    axis: 2,
    sign: -1,
    channel: AgcChannelIds.CHAN_ROLLJETS,
    bitMask: 1 << 2,
  },
  {
    id: "CM-R2-",
    quad: 3,
    positionBodyM: [-1.65, 0, -0.4],
    forceDirBody: [0, 1, 0],
    axis: 2,
    sign: -1,
    channel: AgcChannelIds.CHAN_ROLLJETS,
    bitMask: 1 << 3,
  },
  // Pitch jets (about body Y axis)
  {
    id: "CM-P1+",
    quad: 1,
    positionBodyM: [1.65, 0, -0.5],
    forceDirBody: [0, 0, -1],
    axis: 1,
    sign: 1,
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: 1 << 0,
  },
  {
    id: "CM-P2+",
    quad: 3,
    positionBodyM: [-1.65, 0, -0.5],
    forceDirBody: [0, 0, 1],
    axis: 1,
    sign: 1,
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: 1 << 1,
  },
  {
    id: "CM-P1-",
    quad: 1,
    positionBodyM: [1.65, 0, -0.5],
    forceDirBody: [0, 0, 1],
    axis: 1,
    sign: -1,
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: 1 << 2,
  },
  {
    id: "CM-P2-",
    quad: 3,
    positionBodyM: [-1.65, 0, -0.5],
    forceDirBody: [0, 0, -1],
    axis: 1,
    sign: -1,
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: 1 << 3,
  },
  // Yaw jets (about body X axis)
  {
    id: "CM-Y1+",
    quad: 2,
    positionBodyM: [0, 1.65, -0.5],
    forceDirBody: [0, 0, 1],
    axis: 0,
    sign: 1,
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: 1 << 4,
  },
  {
    id: "CM-Y2+",
    quad: 4,
    positionBodyM: [0, -1.65, -0.5],
    forceDirBody: [0, 0, -1],
    axis: 0,
    sign: 1,
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: 1 << 5,
  },
  {
    id: "CM-Y1-",
    quad: 2,
    positionBodyM: [0, 1.65, -0.5],
    forceDirBody: [0, 0, -1],
    axis: 0,
    sign: -1,
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: 1 << 6,
  },
  {
    id: "CM-Y2-",
    quad: 4,
    positionBodyM: [0, -1.65, -0.5],
    forceDirBody: [0, 0, 1],
    axis: 0,
    sign: -1,
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: 1 << 7,
  },
];

function computeCmMassProperties(
  cmRcsPropKg: number,
  avcoatAblatedKg: number,
  cgShiftEnabled: boolean
): MassProperties {
  const safeRcs = clamp(finiteNonNeg(cmRcsPropKg), 0, CM_REENTRY_SPEC.cmRcsPropellantKg);
  const safeAblated = clamp(finiteNonNeg(avcoatAblatedKg), 0, AVCOAT_MAX_ABLATION_KG);
  const dryMassKg = CM_REENTRY_SPEC.cmEntryDryMassKg - safeAblated;
  const totalMassKg = dryMassKg + safeRcs;
  const massScale = totalMassKg / CM_REENTRY_SPEC.cmEntryTotalMassKg;

  // Authentic Apollo CM offset CG (~0.18 m off symmetry axis in -X to trim at ~22 deg AoA)
  const cgX = cgShiftEnabled
    ? -0.18 - 0.01 * (1 - safeRcs / CM_REENTRY_SPEC.cmRcsPropellantKg)
    : -0.18;
  const cgZ = -0.35 + (safeAblated / AVCOAT_MAX_ABLATION_KG) * 0.04;

  return {
    dryMassKg,
    totalMassKg,
    cgBodyM: [cgX, 0, cgZ],
    // Authentic Apollo CM principal inertias (~6,100 / 5,800 / 6,900 kg*m^2)
    inertiaDiagKgM2: [6_100 * massScale, 5_850 * massScale, 6_900 * massScale],
    inertiaProductsKgM2: ZERO_VEC3,
  };
}

/** Gentle Pacific Ocean trade wind profile in `EARTH_RECOVERY_ENU` (m / s). */
function evaluatePacificWindEnuMps(altitudeM: number): Vec3 {
  if (!Number.isFinite(altitudeM) || altitudeM >= 15_000) return ZERO_VEC3;
  const h = Math.max(0, altitudeM);
  const decay = Math.exp(-h / 6_000);
  // Light ENE trade wind (~3 m/s westward, ~0.8 m/s southward near surface)
  return [-3.0 * decay, -0.8 * decay, 0];
}

// ---------------------------------------------------------------------------
// 6-DOF CM-107 Atmospheric Entry, Parachute & Splashdown Physics Engine
// ---------------------------------------------------------------------------

/** Build quiescent 12-jet CM-RCS (414 N SE-8) thruster state list for coast/pre-entry telemetry. */
export function createInitialCmRcsJets(): RcsJetState[] {
  return CM_RCS_JET_DEFS.map((def) => ({
    id: def.id,
    quad: def.quad,
    positionBodyM: def.positionBodyM,
    forceDirBody: def.forceDirBody,
    thrustN: 0,
    firing: false,
    dutyCycle: 0,
    pulseCount: 0,
    channel: def.channel,
    bitMask: def.bitMask,
  }));
}

export class CmReentryPhysicsEngine {
  private perturbations: PerturbationConfig;
  private recoverySite: RecoverySiteFrame;
  private gravityFrame: GravityFrame;

  private missionTimeSec = 0;
  private getSec = CM_REENTRY_SPEC.apollo11EiGetOffsetSec;
  private rigid: Rigid6DofState = {
    pos: ZERO_VEC3,
    vel: ZERO_VEC3,
    quat: IDENTITY_QUAT,
    omegaBody: ZERO_VEC3,
  };
  private lastAccelEnu: Vec3 = ZERO_VEC3;

  private cmRcsPropKg = CM_REENTRY_SPEC.cmRcsPropellantKg;
  private spsPropKg = 0;
  private avcoatAblatedKg = 0;
  private heatLoadJcm2 = 0;
  private heatFluxWcm2 = 0;
  private heatShieldTempK = 300;
  private plasmaIntensity = 0;
  private commBlackout = false;

  private gLoad = 0;
  private peakGLoad = 0;
  private machNumber = 0;
  private dynamicPressurePa = 0;
  private liftToDrag = 0;
  private bankAngleRad = 0;
  private commandedBankAngleRad = 0;
  private bankSign: -1 | 1 = 1;
  private guidanceElapsedSec = CMC_GUIDANCE_UPDATE_SEC;

  private drogueDeployed = false;
  private drogueDeployFrac = 0;
  private mainChutesDeployed = false;
  private mainChutesDeployFrac = 0;

  private splashedDown = false;
  private splashdownSpeedMps: number | null = null;
  private splashdownVerticalSpeedMps: number | null = null;

  private imu: ImuState = createInitialImuState(
    IDENTITY_QUAT,
    ZERO_VEC3,
    REENTRY_REFSMMAT_TRANSPOSE
  );
  private rcsPulses: number[] = CM_RCS_JET_DEFS.map(() => 0);
  private rcsJets: RcsJetState[] = [];

  constructor(
    initial?: CmReentryInitialCondition,
    perturbations: PerturbationConfig = DEFAULT_PERTURBATIONS
  ) {
    this.perturbations = { ...perturbations };
    this.recoverySite = initial?.recoverySite ?? createDefaultPacificRecoverySite();
    this.gravityFrame = createRecoveryGravityFrame(this.recoverySite);
    this.rcsJets = this.buildRcsJetStates(ZERO_VEC3);
    if (initial) {
      this.reset(initial, perturbations);
    }
  }

  /** Reset engine to an explicit `EARTH_RECOVERY_ENU` initial condition. */
  reset(initial: CmReentryInitialCondition, perturbations?: PerturbationConfig): void {
    if (perturbations) {
      this.perturbations = { ...perturbations };
    }
    this.recoverySite = initial.recoverySite;
    this.gravityFrame = createRecoveryGravityFrame(this.recoverySite);

    this.missionTimeSec = finiteOr(initial.missionTimeSec, 0);
    this.getSec = finiteOr(initial.getSec, CM_REENTRY_SPEC.apollo11EiGetOffsetSec);
    this.rigid = {
      pos: isFiniteVec3(initial.positionEnuM)
        ? initial.positionEnuM
        : [0, 0, CM_REENTRY_SPEC.entryInterfaceAltM],
      vel: isFiniteVec3(initial.velocityEnuMps) ? initial.velocityEnuMps : ZERO_VEC3,
      quat: quatNormalize(initial.attitude),
      omegaBody: isFiniteVec3(initial.angularVelocityBodyRadPerSec)
        ? initial.angularVelocityBodyRadPerSec
        : ZERO_VEC3,
    };
    this.lastAccelEnu = ZERO_VEC3;

    this.cmRcsPropKg = clamp(
      finiteNonNeg(initial.cmRcsPropellantKg),
      0,
      CM_REENTRY_SPEC.cmRcsPropellantKg
    );
    this.spsPropKg = finiteNonNeg(initial.spsPropellantKg ?? 0);
    this.avcoatAblatedKg = clamp(
      finiteNonNeg(initial.initialAvcoatAblatedKg ?? 0),
      0,
      AVCOAT_MAX_ABLATION_KG
    );
    this.heatLoadJcm2 = finiteNonNeg(initial.initialHeatLoadJcm2 ?? 0);
    this.heatFluxWcm2 = 0;
    this.heatShieldTempK = 300;
    this.plasmaIntensity = 0;
    this.commBlackout = false;

    this.gLoad = 0;
    this.peakGLoad = finiteNonNeg(initial.initialPeakGLoad ?? 0);
    this.drogueDeployed = Boolean(initial.drogueDeployed);
    this.drogueDeployFrac = clamp(
      finiteNonNeg(initial.drogueDeployFrac ?? (this.drogueDeployed ? 1 : 0)),
      0,
      1
    );
    this.mainChutesDeployed = Boolean(initial.mainChutesDeployed);
    this.mainChutesDeployFrac = clamp(
      finiteNonNeg(initial.mainChutesDeployFrac ?? (this.mainChutesDeployed ? 1 : 0)),
      0,
      1
    );

    const alt = getAltitudeAboveDatum(this.rigid.pos, this.gravityFrame);
    this.splashedDown = alt <= 0;
    this.splashdownSpeedMps = this.splashedDown ? vecNorm(this.rigid.vel) : null;
    this.splashdownVerticalSpeedMps = this.splashedDown
      ? decomposeSurfaceVelocity(this.rigid.pos, this.rigid.vel, this.gravityFrame).verticalSpeedMps
      : null;

    this.bankSign = 1;
    this.guidanceElapsedSec = CMC_GUIDANCE_UPDATE_SEC;
    this.bankAngleRad = extractCmBankAngleRad(
      this.rigid.pos,
      this.rigid.vel,
      this.rigid.quat,
      this.gravityFrame
    );
    this.commandedBankAngleRad = this.bankAngleRad;

    this.imu = createInitialImuState(
      this.rigid.quat,
      this.rigid.omegaBody,
      REENTRY_REFSMMAT_TRANSPOSE
    );
    this.rcsPulses = CM_RCS_JET_DEFS.map(() => 0);
    this.rcsJets = this.buildRcsJetStates(ZERO_VEC3);
    this.refreshInstantaneousAeroDiagnostics();
  }

  /**
   * Exact zero-reset Entry Interface handoff from `EARTH_INERTIAL` (ECI) into `EARTH_RECOVERY_ENU`.
   * Preserves exact physical position, exact velocity (`v_enu = R^T (v_eci - omega_E x r)`),
   * exact attitude (`q_enu = q_eciToEnu * q_eci`), exact body angular rate, continuous GET,
   * and actual carried `cmRcsPropellantKg`.
   */
  resetFromExactEntryState(
    posEciM: Vec3,
    velEciMps: Vec3,
    attitudeEci: Quat,
    angularVelocityBodyEciRadPerSec: Vec3,
    missionTimeSec: number,
    getSec: number,
    cmRcsPropellantKg: number,
    recoverySite: RecoverySiteFrame,
    spsPropellantKg: number = 0,
    perturbations?: PerturbationConfig
  ): void {
    const safeT = finiteOr(missionTimeSec, 0);
    const enu = eciToRecoveryEnu(posEciM, velEciMps, attitudeEci, safeT, recoverySite);
    // Convert inertial body angular rate into rotating EARTH_RECOVERY_ENU body angular rate
    const omegaEarthBody = quatInvRotateVec(quatNormalize(attitudeEci), [0, 0, EARTH_OMEGA]);
    const omegaEnuBody = isFiniteVec3(angularVelocityBodyEciRadPerSec)
      ? vecSub(angularVelocityBodyEciRadPerSec, omegaEarthBody)
      : ZERO_VEC3;

    this.reset(
      {
        missionTimeSec: safeT,
        getSec: finiteOr(getSec, safeT),
        positionEnuM: enu.positionEnuM,
        velocityEnuMps: enu.velocityEnuMps,
        attitude: enu.attitudeEnu,
        angularVelocityBodyRadPerSec: omegaEnuBody,
        cmRcsPropellantKg,
        recoverySite,
        spsPropellantKg,
      },
      perturbations
    );
  }

  /** Return the active `RecoverySiteFrame` (USS Hornet CV-12 anchor). */
  getRecoverySite(): RecoverySiteFrame {
    return this.recoverySite;
  }

  /** Return the active `GravityFrame` matching `recoverySite`. */
  getGravityFrame(): GravityFrame {
    return this.gravityFrame;
  }

  /** Return current snapshot without advancing simulation time. */
  getSnapshot(): {
    readonly state: VehicleState6Dof;
    readonly reentry: ReentryTelemetry;
    readonly phase: ReentryPhase;
  } {
    return {
      state: this.buildVehicleState(),
      reentry: this.buildReentryTelemetry(),
      phase: this.classifyPhase(),
    };
  }

  /** Advance 6-DOF CM-107 atmospheric entry, chute & ocean dynamics by `dtSec`. */
  step(dtSec: number, cmd: CmReentryCommand = {}): CmReentryStepResult {
    const totalDt = finiteNonNeg(dtSec);
    if (totalDt <= 1e-9) {
      return {
        state: this.buildVehicleState(),
        reentry: this.buildReentryTelemetry(),
        phase: this.classifyPhase(),
        pipaDeltaPulses: ZERO_VEC3,
      };
    }

    const subSteps = Math.max(1, Math.ceil(totalDt / MAX_INTERNAL_SUBSTEP_SEC));
    const h = totalDt / subSteps;
    let pipaSumX = 0;
    let pipaSumY = 0;
    let pipaSumZ = 0;

    for (let s = 0; s < subSteps; s++) {
      const pulses = this.stepInternal(h, cmd);
      pipaSumX += pulses[0];
      pipaSumY += pulses[1];
      pipaSumZ += pulses[2];
    }

    return {
      state: this.buildVehicleState(),
      reentry: this.buildReentryTelemetry(),
      phase: this.classifyPhase(),
      pipaDeltaPulses: [pipaSumX, pipaSumY, pipaSumZ],
    };
  }

  private stepInternal(h: number, cmd: CmReentryCommand): Vec3 {
    const altBefore = getAltitudeAboveDatum(this.rigid.pos, this.gravityFrame);

    // 1. Earth Landing System (ELS) Parachute Deployment Sequencing
    if (!this.splashedDown) {
      if (
        !this.drogueDeployed &&
        (cmd.deployDrogue || altBefore <= CM_REENTRY_SPEC.drogueDeployAltM)
      ) {
        this.drogueDeployed = true;
      }
      if (this.drogueDeployed && !this.mainChutesDeployed) {
        this.drogueDeployFrac = clamp(this.drogueDeployFrac + h / DROGUE_INFLATION_SEC, 0, 1);
      }
      if (
        !this.mainChutesDeployed &&
        (cmd.deployMains || altBefore <= CM_REENTRY_SPEC.mainDeployAltM)
      ) {
        this.drogueDeployed = true;
        this.mainChutesDeployed = true;
      }
      if (this.mainChutesDeployed) {
        this.mainChutesDeployFrac = clamp(this.mainChutesDeployFrac + h / MAIN_INFLATION_SEC, 0, 1);
        // Drogues release cleanly without ever jumping above existing inflation on early deployMains
        this.drogueDeployFrac = Math.min(
          this.drogueDeployFrac,
          clamp(1 - this.mainChutesDeployFrac * 1.5, 0, 1)
        );
      }
    } else {
      // Parachutes cut away upon Pacific Ocean splashdown
      this.drogueDeployFrac = 0;
      this.mainChutesDeployFrac = 0;
    }

    // 2. Apollo CMC Entry Bank-Angle Guidance (or explicit override)
    const massProps = computeCmMassProperties(
      this.cmRcsPropKg,
      this.avcoatAblatedKg,
      this.perturbations.cgShiftWithBurn
    );
    const useAuto = cmd.useAutoBankGuidance !== false && cmd.commandedBankAngleRad == null;
    if (useAuto && !this.splashedDown) {
      this.guidanceElapsedSec += h;
      if (this.guidanceElapsedSec >= CMC_GUIDANCE_UPDATE_SEC - 1e-9) {
        this.guidanceElapsedSec = 0;
        const guid = computeCmcEntryBankAngle(
          this.rigid.pos,
          this.rigid.vel,
          this.gLoad,
          this.bankSign,
          this.gravityFrame,
          massProps.totalMassKg,
          this.drogueDeployed || this.mainChutesDeployed
        );
        this.commandedBankAngleRad = guid.commandedBankAngleRad;
        this.bankSign = guid.bankSign;
      }
    } else if (cmd.commandedBankAngleRad != null && Number.isFinite(cmd.commandedBankAngleRad)) {
      this.commandedBankAngleRad = wrapAngleRad(cmd.commandedBankAngleRad);
    }

    // 3. Compute 12-Jet CM-RCS Control Torque (Roll Bank Tracking + Pitch/Yaw Rate Damping)
    const inertia = buildInertiaMatrix(massProps.inertiaDiagKgM2, massProps.inertiaProductsKgM2);
    const invInertia = invertMat3(inertia);

    const rcsTorqueBody = this.computeCmRcsControlTorque(cmd, massProps);

    // 4. Advance 6-DOF Rigid Body State via Classical RK4
    const velBefore = this.rigid.vel;
    const stepRes = rk4StepRigid6Dof(this.rigid, h, (st) =>
      this.evaluateDerivative(st, massProps, inertia, invInertia, rcsTorqueBody)
    );
    this.rigid = stepRes.state;
    this.lastAccelEnu = stepRes.avgAccel;
    this.missionTimeSec += h;
    this.getSec += h;

    // 5. Burn real CM-RCS propellant proportional to applied torque impulse
    const rcsTorqueNorm =
      Math.abs(rcsTorqueBody[0]) + Math.abs(rcsTorqueBody[1]) + Math.abs(rcsTorqueBody[2]);
    if (this.cmRcsPropKg > 0 && rcsTorqueNorm > 1e-3) {
      const rcsForceTotalN = rcsTorqueNorm / CM_RCS_LEVER_ARM_M;
      const rcsMdot = rcsForceTotalN / (CM_REENTRY_SPEC.cmRcsIspVacSec * STANDARD_G0);
      this.cmRcsPropKg = Math.max(0, this.cmRcsPropKg - rcsMdot * h);
    }
    this.rcsJets = this.buildRcsJetStates(rcsTorqueBody);

    // 6. Detect Pacific Ocean Splashdown (`alt <= 0 m`) & cut parachutes
    const altAfter = getAltitudeAboveDatum(this.rigid.pos, this.gravityFrame);
    if (!this.splashedDown && altAfter <= 0) {
      this.splashedDown = true;
      // Record exact pre-impact ocean contact speed & radial vertical speed before seawater braking
      const contactVel = altBefore > 0 ? velBefore : this.rigid.vel;
      this.splashdownSpeedMps = vecNorm(contactVel);
      this.splashdownVerticalSpeedMps = decomposeSurfaceVelocity(
        this.rigid.pos,
        contactVel,
        this.gravityFrame
      ).verticalSpeedMps;
      this.drogueDeployFrac = 0;
      this.mainChutesDeployFrac = 0;
    }

    // 7. Update Aerodynamics, Sutton-Graves Heating, AVCOAT Ablation & S-Band Blackout
    this.refreshInstantaneousAeroDiagnostics();
    if (!this.splashedDown) {
      const atm = evaluateUs76Atmosphere(Math.max(0, altAfter));
      const wind = evaluatePacificWindEnuMps(Math.max(0, altAfter));
      const vAir = vecNorm(vecSub(this.rigid.vel, wind));
      const heating = evaluateStagnationHeating(atm.densityKgM3, vAir);
      this.heatFluxWcm2 = heating.totalWcm2;
      this.heatLoadJcm2 += heating.totalWcm2 * h;

      // Active AVCOAT ablation kicks in above ~750 K, providing ~25% endothermic blowing relief
      const ablateFactor = smoothstep(700, 1_100, this.heatShieldTempK);
      const effectiveFluxWm2 = heating.totalWcm2 * 1e4 * (1 - 0.25 * ablateFactor);
      const tAmb4 = atm.temperatureK ** 4;
      const tEq = Math.pow(
        effectiveFluxWm2 / (AVCOAT_EMISSIVITY * STEFAN_BOLTZMANN_SIGMA) + tAmb4,
        0.25
      );
      this.heatShieldTempK = Math.max(
        280,
        this.heatShieldTempK + ((tEq - this.heatShieldTempK) * h) / AVCOAT_THERMAL_TAU_SEC
      );

      if (ablateFactor > 0.01 && heating.totalWcm2 > 10) {
        // Blunt-face average flux ~0.55 * stagnation flux, ~25% absorbed by char/pyrolysis
        const mdotAblate =
          (0.55 *
            heating.totalWcm2 *
            1e4 *
            CM_REENTRY_SPEC.cmReferenceAreaM2 *
            0.25 *
            ablateFactor) /
          AVCOAT_HEAT_OF_ABLATION_J_PER_KG;
        this.avcoatAblatedKg = clamp(
          this.avcoatAblatedKg + mdotAblate * h,
          0,
          AVCOAT_MAX_ABLATION_KG
        );
      }

      this.commBlackout = this.heatFluxWcm2 >= CM_REENTRY_SPEC.blackoutHeatFluxThresholdWcm2;
      this.plasmaIntensity = clamp(
        Math.log1p(this.heatFluxWcm2 / 12.0) / Math.log1p(350.0 / 12.0),
        0,
        1
      );
    } else {
      this.heatFluxWcm2 = 0;
      this.commBlackout = false;
      this.plasmaIntensity = 0;
      // Rapid seawater quenching of AVCOAT heat shield after splashdown
      this.heatShieldTempK = Math.max(
        296,
        this.heatShieldTempK + ((296 - this.heatShieldTempK) * h) / 6.0
      );
    }

    // 8. Step Independent IMU (PIPA specific force pulses + CDU gimbal angles)
    const imuRes = stepImu(
      this.imu,
      stepRes.avgSpecificForceBody,
      this.rigid.quat,
      this.rigid.omegaBody,
      h,
      REENTRY_REFSMMAT_TRANSPOSE
    );
    this.imu = imuRes.imu;
    return imuRes.pipaDeltaPulses;
  }

  private computeCmRcsControlTorque(cmd: CmReentryCommand, massProps: MassProperties): Vec3 {
    if (this.cmRcsPropKg <= 1e-6 || this.splashedDown) {
      return ZERO_VEC3;
    }

    if (cmd.manualRcsTorqueBodyNm && isFiniteVec3(cmd.manualRcsTorqueBodyNm)) {
      return [
        clamp(cmd.manualRcsTorqueBodyNm[0], -CM_RCS_MAX_TORQUE_NM, CM_RCS_MAX_TORQUE_NM),
        clamp(cmd.manualRcsTorqueBodyNm[1], -CM_RCS_MAX_TORQUE_NM, CM_RCS_MAX_TORQUE_NM),
        clamp(cmd.manualRcsTorqueBodyNm[2], -CM_RCS_MAX_TORQUE_NM, CM_RCS_MAX_TORQUE_NM),
      ];
    }

    // Under parachutes, aerodynamic riser torque handles orientation; RCS only lightly damps rates
    if (this.drogueDeployed || this.mainChutesDeployed) {
      return [
        clamp(
          -120 * this.rigid.omegaBody[0],
          -CM_RCS_MAX_TORQUE_NM * 0.2,
          CM_RCS_MAX_TORQUE_NM * 0.2
        ),
        clamp(
          -120 * this.rigid.omegaBody[1],
          -CM_RCS_MAX_TORQUE_NM * 0.2,
          CM_RCS_MAX_TORQUE_NM * 0.2
        ),
        clamp(
          -120 * this.rigid.omegaBody[2],
          -CM_RCS_MAX_TORQUE_NM * 0.2,
          CM_RCS_MAX_TORQUE_NM * 0.2
        ),
      ];
    }

    // Compute desired entry attitude quaternion at commandedBankAngleRad & current trim AoA
    const altM = Math.max(0, getAltitudeAboveDatum(this.rigid.pos, this.gravityFrame));
    const atm = evaluateUs76Atmosphere(altM);
    const wind = evaluatePacificWindEnuMps(altM);
    const vAir = vecSub(this.rigid.vel, wind);
    const mach = vecNorm(vAir) / Math.max(1, atm.speedOfSoundMps);
    const aero = evaluateCmAerodynamics(mach, this.drogueDeployFrac, this.mainChutesDeployFrac);

    const qTarget = buildCmEntryAttitudeEnu(
      this.rigid.pos,
      vAir,
      this.commandedBankAngleRad,
      aero.trimAlphaRad,
      this.gravityFrame
    );

    // Quaternion attitude error in body frame: q_err = conj(q_cur) * q_target
    const [ew, ex, ey, ez] = quatNormalize([
      this.rigid.quat[0] * qTarget[0] +
        this.rigid.quat[1] * qTarget[1] +
        this.rigid.quat[2] * qTarget[2] +
        this.rigid.quat[3] * qTarget[3],
      this.rigid.quat[0] * qTarget[1] -
        this.rigid.quat[1] * qTarget[0] -
        this.rigid.quat[2] * qTarget[3] +
        this.rigid.quat[3] * qTarget[2],
      this.rigid.quat[0] * qTarget[2] +
        this.rigid.quat[1] * qTarget[3] -
        this.rigid.quat[2] * qTarget[0] -
        this.rigid.quat[3] * qTarget[1],
      this.rigid.quat[0] * qTarget[3] -
        this.rigid.quat[1] * qTarget[2] +
        this.rigid.quat[2] * qTarget[1] -
        this.rigid.quat[3] * qTarget[0],
    ]);
    const signW = ew < 0 ? -1 : 1;
    const errBody: Vec3 = [2 * signW * ex, 2 * signW * ey, 2 * signW * ez];

    // Rate-limited PD controller respecting Apollo ~20 deg/s max bank-reversal roll rate
    const maxRateRadS = 20 * DEG_TO_RAD;
    const [ixx, iyy, izz] = massProps.inertiaDiagKgM2;
    const desiredRate: Vec3 = [
      clamp(errBody[0] * 1.4, -maxRateRadS, maxRateRadS),
      clamp(errBody[1] * 1.4, -maxRateRadS, maxRateRadS),
      clamp(errBody[2] * 1.6, -maxRateRadS, maxRateRadS),
    ];

    // Deadband prevents continuous propellant waste when aligned (< 0.4 deg & < 0.15 deg/s)
    const rateErr: Vec3 = vecSub(desiredRate, this.rigid.omegaBody);
    const deadbandAngle = 0.4 * DEG_TO_RAD;
    const deadbandRate = 0.15 * DEG_TO_RAD;

    const tx =
      Math.abs(errBody[0]) < deadbandAngle && Math.abs(this.rigid.omegaBody[0]) < deadbandRate
        ? 0
        : clamp(ixx * rateErr[0] * 2.2, -CM_RCS_MAX_TORQUE_NM, CM_RCS_MAX_TORQUE_NM);
    const ty =
      Math.abs(errBody[1]) < deadbandAngle && Math.abs(this.rigid.omegaBody[1]) < deadbandRate
        ? 0
        : clamp(iyy * rateErr[1] * 2.2, -CM_RCS_MAX_TORQUE_NM, CM_RCS_MAX_TORQUE_NM);
    const tz =
      Math.abs(errBody[2]) < deadbandAngle && Math.abs(this.rigid.omegaBody[2]) < deadbandRate
        ? 0
        : clamp(izz * rateErr[2] * 2.4, -CM_RCS_MAX_TORQUE_NM, CM_RCS_MAX_TORQUE_NM);

    return [tx, ty, tz];
  }

  private evaluateDerivative(
    st: Rigid6DofState,
    massProps: MassProperties,
    inertia: Mat3,
    invInertia: Mat3,
    rcsTorqueBody: Vec3
  ): Rigid6DofDerivative {
    const m = massProps.totalMassKg;
    const altM = getAltitudeAboveDatum(st.pos, this.gravityFrame);
    const gravAcc = computeGravity(st.pos, st.vel, this.gravityFrame, this.perturbations);
    const localUp = getLocalUpUnit(st.pos, this.gravityFrame);

    let nonGravForceEnu: Vec3 = ZERO_VEC3;
    let aeroTorqueBody: Vec3 = ZERO_VEC3;

    if (altM > 0 && !this.splashedDown) {
      const atm = evaluateUs76Atmosphere(altM);
      const wind = evaluatePacificWindEnuMps(altM);
      const vAirEnu = vecSub(st.vel, wind);
      const vAirMag = vecNorm(vAirEnu);

      if (atm.densityKgM3 > 1e-12 && vAirMag > 0.1) {
        const mach = vAirMag / Math.max(1, atm.speedOfSoundMps);
        const aero = evaluateCmAerodynamics(mach, this.drogueDeployFrac, this.mainChutesDeployFrac);
        const q = 0.5 * atm.densityKgM3 * vAirMag * vAirMag;
        const vHat = vecScale(vAirEnu, 1 / vAirMag);

        // Drag opposes relative air velocity
        const dragForceEnu = vecScale(vHat, -q * aero.cdAreaM2);

        // Lift acts along the actual physical rolled lift vector (`+X_body` projected perp to `vHat`)
        let liftForceEnu: Vec3 = ZERO_VEC3;
        if (aero.liftAreaM2 > 1e-6) {
          const xBodyEnu = quatRotateVec(st.quat, [1, 0, 0]);
          const xPerp = vecAddScaled(xBodyEnu, vHat, -vecDot(xBodyEnu, vHat));
          if (vecNorm(xPerp) > 1e-5) {
            const liftDir = vecNormalize(xPerp);
            liftForceEnu = vecScale(liftDir, q * aero.liftAreaM2);
          }
        }
        nonGravForceEnu = vecAdd(dragForceEnu, liftForceEnu);

        // Aerodynamic static stability restoring + pitch/yaw damping torque
        const zBodyEnu = quatRotateVec(st.quat, [0, 0, 1]);
        if (this.drogueDeployed || this.mainChutesDeployed) {
          // Parachute riser suspension aligns +Z apex strongly toward local zenith
          const restoreEnu = vecCross(zBodyEnu, localUp);
          const restoreBody = quatInvRotateVec(st.quat, restoreEnu);
          const chuteStiff =
            8_000 + 28_000 * Math.max(this.drogueDeployFrac, this.mainChutesDeployFrac);
          const chuteDamp =
            3_500 + 10_000 * Math.max(this.drogueDeployFrac, this.mainChutesDeployFrac);
          aeroTorqueBody = [
            chuteStiff * restoreBody[0] - chuteDamp * st.omegaBody[0],
            chuteStiff * restoreBody[1] - chuteDamp * st.omegaBody[1],
            -1_800 * st.omegaBody[2],
          ];
        } else if (q > 1.0) {
          // Offset-CG hypersonic blunt-body trim stability: restores -Z toward trimmed airflow
          const xBodyEnu = quatRotateVec(st.quat, [1, 0, 0]);
          const xPerp = vecNormalize(
            vecAddScaled(xBodyEnu, vHat, -vecDot(xBodyEnu, vHat)),
            localUp
          );
          const desiredZ = vecNormalize(
            vecAdd(
              vecScale(vHat, -Math.cos(aero.trimAlphaRad)),
              vecScale(xPerp, Math.sin(aero.trimAlphaRad))
            ),
            vecScale(vHat, -1)
          );
          const restoreEnu = vecCross(zBodyEnu, desiredZ);
          const restoreBody = quatInvRotateVec(st.quat, restoreEnu);
          const aeroStiff = Math.min(45_000, q * CM_REENTRY_SPEC.cmReferenceAreaM2 * 0.14);
          const aeroDamp = Math.min(12_000, 150 + q * 0.18);
          aeroTorqueBody = [
            aeroStiff * restoreBody[0] - aeroDamp * st.omegaBody[0],
            aeroStiff * restoreBody[1] - aeroDamp * st.omegaBody[1],
            -Math.min(2_500, 40 + q * 0.03) * st.omegaBody[2],
          ];
        }
      }
    } else {
      // Pacific Ocean buoyancy + smooth submergence-scaled hydrodynamic drag + gentle wave bobbing
      const waveHeightM = this.splashedDown ? 0.25 * Math.sin(0.85 * this.missionTimeSec) : 0;
      const submergenceM = Math.max(0, waveHeightM - altM);
      const subFrac = clamp(submergenceM / 1.2, 0, 1);
      // Displaced volume grows smoothly up to full capsule buoyancy
      const displacedAreaM2 = CM_REENTRY_SPEC.cmReferenceAreaM2 * 0.85;
      const buoyancyN = Math.min(
        m * STANDARD_G0 * 3.5,
        SEAWATER_DENSITY_KG_M3 * STANDARD_G0 * displacedAreaM2 * submergenceM
      );
      const { verticalSpeedMps, horizontalVel } = decomposeSurfaceVelocity(
        st.pos,
        st.vel,
        this.gravityFrame
      );
      // Smooth immersion-scaled vertical & horizontal hydrodynamic damping (clamped to +-80 G for RK4 stability)
      const maxVertDragN = m * STANDARD_G0 * 80;
      const vertDragN = clamp(
        subFrac *
          (-m * 2.6 * verticalSpeedMps -
            0.5 * SEAWATER_DENSITY_KG_M3 * 6.0 * verticalSpeedMps * Math.abs(verticalSpeedMps)),
        -maxVertDragN,
        maxVertDragN
      );
      const horizDragN = vecScale(horizontalVel, -m * 1.4 * Math.max(0.25, subFrac));

      nonGravForceEnu = vecAdd(vecScale(localUp, buoyancyN + vertDragN), horizDragN);

      // Righting moment floats CM-107 Stable I (apex +Z upright) with gentle ocean roll
      const zBodyEnu = quatRotateVec(st.quat, [0, 0, 1]);
      const rightingEnu = vecCross(zBodyEnu, localUp);
      const rightingBody = quatInvRotateVec(st.quat, rightingEnu);
      aeroTorqueBody = [
        14_000 * rightingBody[0] - 5_200 * st.omegaBody[0],
        14_000 * rightingBody[1] - 5_200 * st.omegaBody[1],
        -2_400 * st.omegaBody[2],
      ];
    }

    const specificForceEnu = vecScale(nonGravForceEnu, 1 / m);
    const specificForceBody = quatInvRotateVec(st.quat, specificForceEnu);
    const totalAccel = vecAdd(gravAcc, specificForceEnu);

    const netTorqueBody = vecAdd(aeroTorqueBody, rcsTorqueBody);
    const omegaDot = eulerAngularAccel(inertia, invInertia, st.omegaBody, netTorqueBody);

    return {
      posDot: st.vel,
      velDot: totalAccel,
      quatDot: quatDerivative(st.quat, st.omegaBody),
      omegaDot,
      specificForceBody,
      totalAccel,
    };
  }

  private refreshInstantaneousAeroDiagnostics(): void {
    const altM = Math.max(0, getAltitudeAboveDatum(this.rigid.pos, this.gravityFrame));
    const atm = evaluateUs76Atmosphere(altM);
    const wind = evaluatePacificWindEnuMps(altM);
    const vAir = vecSub(this.rigid.vel, wind);
    const vAirMag = vecNorm(vAir);

    this.machNumber = vAirMag / Math.max(1, atm.speedOfSoundMps);
    this.dynamicPressurePa = this.splashedDown ? 0 : 0.5 * atm.densityKgM3 * vAirMag * vAirMag;
    const aero = evaluateCmAerodynamics(
      this.machNumber,
      this.drogueDeployFrac,
      this.mainChutesDeployFrac
    );
    this.liftToDrag = this.splashedDown ? 0 : aero.liftToDrag;

    const massProps = computeCmMassProperties(
      this.cmRcsPropKg,
      this.avcoatAblatedKg,
      this.perturbations.cgShiftWithBurn
    );
    if (!this.splashedDown) {
      const aeroForceMag = this.dynamicPressurePa * Math.hypot(aero.cdAreaM2, aero.liftAreaM2);
      this.gLoad = aeroForceMag / (massProps.totalMassKg * STANDARD_G0);
    } else {
      this.gLoad = 1.0;
    }
    if (this.gLoad > this.peakGLoad) {
      this.peakGLoad = this.gLoad;
    }

    this.bankAngleRad = extractCmBankAngleRad(
      this.rigid.pos,
      vAir,
      this.rigid.quat,
      this.gravityFrame
    );
  }

  private buildRcsJetStates(torqueBody: Vec3): RcsJetState[] {
    const hasProp = this.cmRcsPropKg > 1e-6 && !this.splashedDown;
    return CM_RCS_JET_DEFS.map((def, idx) => {
      const axisTorque = torqueBody[def.axis];
      const active = hasProp && axisTorque * def.sign > 5.0;
      const dutyCycle = active ? clamp(Math.abs(axisTorque) / CM_RCS_MAX_TORQUE_NM, 0, 1) : 0;
      if (active) {
        this.rcsPulses[idx] += 1;
      }
      return {
        id: def.id,
        quad: def.quad,
        positionBodyM: def.positionBodyM,
        forceDirBody: def.forceDirBody,
        thrustN: active ? CM_REENTRY_SPEC.cmRcsJetThrustN * dutyCycle : 0,
        firing: active,
        dutyCycle,
        pulseCount: this.rcsPulses[idx],
        channel: def.channel,
        bitMask: def.bitMask,
      };
    });
  }

  private classifyPhase(): ReentryPhase {
    if (this.splashedDown) return "SPLASHDOWN";
    if (this.mainChutesDeployed) return "MAIN_CHUTES";
    if (this.drogueDeployed) return "DROGUE_DEPLOY";
    if (this.heatFluxWcm2 >= 5.0 || this.gLoad >= 0.15 || this.commBlackout) return "ENTRY_PLASMA";
    return "ENTRY_INTERFACE";
  }

  private buildReentryTelemetry(): ReentryTelemetry {
    const altM = getAltitudeAboveDatum(this.rigid.pos, this.gravityFrame);
    const earthDistanceM = EARTH_RADIUS + altM;
    const { verticalSpeedMps, horizontalSpeedMps } = decomposeSurfaceVelocity(
      this.rigid.pos,
      this.rigid.vel,
      this.gravityFrame
    );
    const speedMps = vecNorm(this.rigid.vel);
    const fpaDeg =
      speedMps > 0.1
        ? Math.atan2(verticalSpeedMps, Math.max(1e-6, horizontalSpeedMps)) * RAD_TO_DEG
        : 0;
    const rangeToHornetM = getDownrangeArcM(this.rigid.pos, this.gravityFrame);

    return {
      lmJettisoned: true,
      smJettisoned: true,
      spsIgnited: false,
      spsThrustN: 0,
      spsPropellantKg: this.spsPropKg,
      teiVgoMps: 0,
      teiBurnTimeRemSec: 0,
      earthDistanceM,
      earthAltitudeM: altM,
      earthSpeedMps: speedMps,
      flightPathAngleDeg: fpaDeg,
      predictedEntryPerigeeAltM: null,
      predictedEntryGammaDeg: null,
      machNumber: this.machNumber,
      dynamicPressurePa: this.dynamicPressurePa,
      gLoad: this.gLoad,
      peakGLoad: this.peakGLoad,
      bankAngleDeg: this.bankAngleRad * RAD_TO_DEG,
      commandedBankAngleDeg: this.commandedBankAngleRad * RAD_TO_DEG,
      liftToDrag: this.liftToDrag,
      heatFluxWcm2: this.heatFluxWcm2,
      heatLoadJcm2: this.heatLoadJcm2,
      heatShieldTempK: this.heatShieldTempK,
      avcoatAblatedKg: this.avcoatAblatedKg,
      plasmaIntensity: this.plasmaIntensity,
      commBlackout: this.commBlackout,
      drogueDeployed: this.drogueDeployed,
      drogueDeployFrac: this.drogueDeployFrac,
      mainChutesDeployed: this.mainChutesDeployed,
      mainChutesDeployFrac: this.mainChutesDeployFrac,
      splashedDown: this.splashedDown,
      splashdownSpeedMps: this.splashdownSpeedMps,
      rangeToHornetM,
      cmRcsPropellantKg: this.cmRcsPropKg,
      cmRcsPropellantInitialKg: CM_REENTRY_SPEC.cmRcsPropellantKg,
    };
  }

  private buildVehicleState(): VehicleState6Dof {
    const altM = getAltitudeAboveDatum(this.rigid.pos, this.gravityFrame);
    const { localUp, verticalSpeedMps, horizontalSpeedMps, horizontalVel } =
      decomposeSurfaceVelocity(this.rigid.pos, this.rigid.vel, this.gravityFrame);
    const mass = computeCmMassProperties(
      this.cmRcsPropKg,
      this.avcoatAblatedKg,
      this.perturbations.cgShiftWithBurn
    );
    const rangeToHornetM = getDownrangeArcM(this.rigid.pos, this.gravityFrame);

    // Compute signed spherical downrange & crossrange relative to USS Hornet `(0, 0, 0)`
    const targetUp: Vec3 = [0, 0, 1];
    const toTargetUnit = vecNormalize(
      vecAddScaled(targetUp, localUp, -vecDot(targetUp, localUp)),
      [1, 0, 0]
    );
    const hVelUnit =
      horizontalSpeedMps > 0.5 ? vecScale(horizontalVel, 1 / horizontalSpeedMps) : toTargetUnit;
    const rightUnit = vecNormalize(vecCross(hVelUnit, localUp), [0, -1, 0]);
    const crossrangeToTargetM = rangeToHornetM * vecDot(toTargetUnit, rightUnit);

    const propellant: PropellantTankState = {
      dpsFuelKg: 0,
      dpsOxidizerKg: 0,
      dpsPropellantTotalKg: 0,
      dpsPropellantInitialKg: 0,
      dpsPropellantPct: 0,
      hoverSecondsRemaining: 0,
      rcsPropellantKg: this.cmRcsPropKg,
      rcsPropellantInitialKg: CM_REENTRY_SPEC.cmRcsPropellantKg,
      sloshAngleRad: [0, 0],
      lowLevelLight: this.cmRcsPropKg < CM_REENTRY_SPEC.cmRcsPropellantKg * 0.15,
    };

    const touchdownStatus: TouchdownStatus = this.splashedDown ? "LANDED_NOMINAL" : "IN_FLIGHT";

    return {
      missionTimeSec: this.missionTimeSec,
      getSec: this.getSec,
      positionEnuM: this.rigid.pos,
      velocityEnuMps: this.rigid.vel,
      accelerationEnuMps2: this.lastAccelEnu,
      attitude: this.rigid.quat,
      angularVelocityBodyRadPerSec: this.rigid.omegaBody,
      eulerAnglesRad: quatToEulerZYX(this.rigid.quat),
      altitudeM: Math.max(0, altM),
      terrainElevationM: 0,
      verticalSpeedMps,
      horizontalSpeedMps,
      slantRangeToTargetM: vecNorm(this.rigid.pos),
      downrangeToTargetM: rangeToHornetM,
      crossrangeToTargetM,
      mass,
      propellant,
      dps: EMPTY_REENTRY_DPS,
      rcsJets: this.rcsJets,
      legs: [],
      imu: this.imu,
      radar: EMPTY_REENTRY_RADAR,
      contactLight: this.splashedDown,
      touchdownStatus,
      touchdownVerticalSpeedMps: this.splashdownVerticalSpeedMps,
      touchdownHorizontalSpeedMps: this.splashedDown ? horizontalSpeedMps : null,
      touchdownTiltDeg: this.splashedDown ? 0 : null,
    };
  }
}
