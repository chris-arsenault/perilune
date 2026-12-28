/**
 * Unified Continuous Apollo 11 Mission Physics Core (LC-39A -> EPO -> TLI ->
 * Translunar Coast -> MCC-2 -> LOI -> LM Undocking -> DOI -> PDI -> Tranquility Base).
 *
 * CORE INVARIANT:
 * Zero background resets or checkpoint value-warping! Every coordinate conversion
 * (`EARTH_KSC_ENU <-> ECI`, `ECI <-> MCI`, `MCI <-> MOON_TRANQUILITY_ENU`) is an exact
 * mathematical rigid/rotating-frame transform preserving actual position, actual velocity,
 * actual attitude, actual angular velocity, actual GET/MET, and actual propellant masses
 * carried from `T+0` on KSC LC-39A.
 *
 * 100% pure float64 TypeScript with zero React or DOM dependencies.
 */

import {
  CSM_SPEC,
  DEFAULT_PERTURBATIONS,
  EARTH_MU,
  EARTH_OMEGA,
  LM_STACK_MASS_KG,
  LUNAR_SOI_RADIUS_M,
  MOON_MU,
  MOON_OMEGA,
  MOON_ORBIT_OMEGA_RAD_S,
  MOON_RADIUS,
  SATURN_V_STAGES,
  SIVB_TLI_SPEC,
  STANDARD_G0,
  ZERO_VEC3,
  type CompanionBodyState,
  type FullVehiclePropellantTree,
  type LaunchVehicleTelemetry,
  type PerturbationConfig,
  type Quat,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import {
  buildCislunarAttitude,
  computeCislunarGravityEci,
  isOccultedByMoon,
  type CislunarInitialCondition,
} from "./cislunarPhysics";
import {
  getMoonStateInPlaneEci,
  kscEnuToEci,
  moonInertialToTranquilityEnu,
  type MoonOrbitPlane,
} from "./ephemeris";
import { rk4CombineVec3 } from "./integrator";
import type { LmInitialCondition } from "./lmPhysics";
import {
  LM5_DPS_FUEL_INITIAL_KG,
  LM5_DPS_OXIDIZER_INITIAL_KG,
  LM5_RCS_PROP_INITIAL_KG,
} from "./massProperties";
import {
  clamp,
  quatInvRotateVec,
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
} from "./vecMath";

// ---------------------------------------------------------------------------
// Authentic Apollo 11 Continuous Mission Constants
// ---------------------------------------------------------------------------

/** LM-5 Eagle Ascent Propulsion System propellant mass (892 kg fuel + 1,427 kg oxidizer, kg). */
export const LM5_APS_PROP_INITIAL_KG = 2_319;

/** Default Apollo 11 lunar capture perilune altitude target (110 km, m). */
export const APOLLO11_TARGET_PERILUNE_ALT_M = 110_000;

/** Default Apollo 11 Descent Orbit Insertion perilune altitude target (50,000 ft = 15,240 m). */
export const APOLLO11_DOI_PERILUNE_ALT_M = 15_240;

/** Nominal great-circle downrange arc from PDI perilune to Statio Tranquillitatis (480 km, m). */
export const APOLLO11_PDI_DOWNRANGE_ARC_M = 480_000;

/** Default circular CSM-107 Columbia lunar orbit altitude during LM descent (110 km, m). */
export const APOLLO11_CSM_LUNAR_ORBIT_ALT_M = 110_000;

/** Combined dry mass of the S-IVB + SLA + wet CSM + wet LM stack during TLI (kg). */
const SIVB_TLI_DRY_STACK_KG =
  SIVB_TLI_SPEC.dryMassKg + CSM_SPEC.dryMassKg + CSM_SPEC.spsPropellantLoadedKg + LM_STACK_MASS_KG;

/** Nominal S-IVB J-2 vacuum propellant mass flow rate during TLI (kg / s). */
const SIVB_TLI_MDOT_KG_S = SIVB_TLI_SPEC.thrustVacN / (SIVB_TLI_SPEC.ispVacSec * STANDARD_G0);

// ---------------------------------------------------------------------------
// Public Plan & Handoff Result Interfaces
// ---------------------------------------------------------------------------

/** Dynamically computed S-IVB Trans-Lunar Injection window and delta-V plan from live EPO state. */
export interface DynamicTliPlan {
  /** Optimal TLI ignition mission time (s). */
  readonly tTliIgnSec: number;
  /** EPO coast wait duration from current `tSec` to `tTliIgnSec` (s). */
  readonly coastDurationSec: number;
  /** Target prograde delta-V for S-IVB J-2 TLI burn (m / s). */
  readonly targetVgoMps: number;
  /** Estimated finite J-2 burn duration (s). */
  readonly estimatedBurnSec: number;
  /** Maximum ideal delta-V physically available from actual `s4bPropKg` (m / s). */
  readonly maxAvailableDvMps: number;
  /** True when `s4bPropKg` covers the nominal TLI delta-V without depletion. */
  readonly s4bMarginSufficient: boolean;
  /** Residual prograde delta-V shortfall at perigee requiring post-TD&E SPS completion (`0` when sufficient, m / s). */
  readonly spsCompletionDvMps: number;
  /** Target geocentric specific orbital energy after TLI completion (J / kg = m^2 / s^2). */
  readonly targetTransferEnergyJPerKg: number;
  /** Predicted closest lunar approach time (s). */
  readonly predictedArrivalTimeSec: number;
  /** Predicted lunar perilune altitude before MCC-2 trim (m), or `null` if outside Lunar SOI. */
  readonly predictedPeriluneAltM: number | null;
}

/** Computed Midcourse Correction (MCC-2) SPS burn vector and post-trim lunar encounter diagnostics. */
export interface Mcc2BurnSolution {
  /** Required instantaneous velocity impulse in `EARTH_INERTIAL` (m / s). */
  readonly deltaVEciMps: Vec3;
  /** Magnitude `||deltaVEciMps||` (m / s). */
  readonly deltaVMagMps: number;
  /** Predicted post-MCC lunar perilune altitude (m). */
  readonly predictedPeriluneAltM: number;
  /** Predicted post-MCC lunar perilune time (s). */
  readonly predictedPeriluneTimeSec: number;
  /** True when post-MCC perilune lies on the lunar far side (Earth LOS occulted). */
  readonly predictedLosBehindMoon: boolean;
  /** True when post-MCC lunar approach is retrograde (`h · plane.basisZ < 0`). */
  readonly predictedRetrograde: boolean;
  /** Out-of-plane perilune offset along `plane.basisZ` after correction (m). */
  readonly predictedOutOfPlaneM: number;
  /** Differential corrector iterations executed. */
  readonly iterations: number;
}

/** Computed Descent Orbit Insertion (DOI) retrograde burn in `MOON_INERTIAL` (MCI). */
export interface DoiBurnPlan {
  /** Required retrograde velocity impulse vector in `MOON_INERTIAL` (m / s). */
  readonly deltaVMciMps: Vec3;
  /** Magnitude `||deltaVMciMps||` (m / s). */
  readonly deltaVMagMps: number;
  /** Target perilune altitude `180 deg` ahead (m). */
  readonly targetPeriluneAltM: number;
  /** Current apolune altitude at DOI ignition (m). */
  readonly apoluneAltM: number;
  /** Semi-major axis of the resulting DOI transfer ellipse (m). */
  readonly semiMajorAxisM: number;
  /** Exact half-orbit coast time from DOI ignition to PDI perilune (s). */
  readonly coastToPdiSec: number;
}

/** Optional extra context when converting Lunar Orbit PDI state into `LmInitialCondition`. */
export interface LunarOrbitToLmOptions {
  /** Continuous Ground Elapsed Time (s; defaults to `tSec`). */
  readonly getSec?: number;
  /** Optional actual tracked CSM-107 Columbia state in `MOON_INERTIAL` at PDI. */
  readonly csmStateMci?: {
    readonly positionMciM: Vec3;
    readonly velocityMciMps: Vec3;
    readonly attitudeMci?: Quat;
  };
}

/** Zero-reset Lunar Orbit -> Powered Descent handoff bundle. */
export interface LunarOrbitToLmHandoff {
  readonly lmInitial: LmInitialCondition;
  readonly csmCompanion: CompanionBodyState;
}

// ---------------------------------------------------------------------------
// 1. Unified Vehicle Propellant Tree & Launch -> ECI Bridge
// ---------------------------------------------------------------------------

/**
 * Create the authentic Apollo 11 full-vehicle wet propellant tree at KSC LC-39A `T+0`.
 * LM-5 Eagle landing gear begins stowed/folded (`lmGearDeployFrac = 0`, `lmUndocked = false`)
 * inside the Saturn V Spacecraft-LM Adapter (SLA).
 */
export function createInitialFullPropellantTree(): FullVehiclePropellantTree {
  return {
    s1cPropKg: SATURN_V_STAGES[0].propellantMassKg,
    s2PropKg: SATURN_V_STAGES[1].propellantMassKg,
    s4bPropKg: SATURN_V_STAGES[2].propellantMassKg,
    spsPropKg: CSM_SPEC.spsPropellantLoadedKg,
    smRcsPropKg: CSM_SPEC.smRcsPropellantInitialKg,
    lmDpsFuelKg: LM5_DPS_FUEL_INITIAL_KG,
    lmDpsOxKg: LM5_DPS_OXIDIZER_INITIAL_KG,
    lmApsPropKg: LM5_APS_PROP_INITIAL_KG,
    lmRcsPropKg: LM5_RCS_PROP_INITIAL_KG,
    lmGearDeployFrac: 0,
    lmUndocked: false,
  };
}

/**
 * Exact zero-reset bridge from Saturn V Launch (`EARTH_KSC_ENU`, e.g. at SECO-1) into
 * `CislunarInitialCondition` (`EARTH_INERTIAL`, `stackConfig: "SIVB_STACK"`).
 *
 * Preserves exact ECI position, velocity, attitude, inertial angular velocity, `missionTimeSec`,
 * `getSec`, and actual carried propellant masses (`s4bPropKg`, `spsPropKg`, `smRcsPropKg`)
 * with zero checkpoint resets or value warping.
 */
export function convertLaunchStateToCislunarInitial(
  launchState: VehicleState6Dof,
  launchTelemetry: LaunchVehicleTelemetry,
  propTree: FullVehiclePropellantTree
): CislunarInitialCondition {
  const eci = kscEnuToEci(
    launchState.positionEnuM,
    launchState.velocityEnuMps,
    launchState.attitude,
    launchState.missionTimeSec
  );

  // Convert body angular rate from rotating EARTH_KSC_ENU frame to inertial EARTH_INERTIAL frame
  const omegaEarthBody = quatInvRotateVec(eci.attitudeEci, [0, 0, EARTH_OMEGA]);
  const angularVelocityBodyRadPerSec = vecAdd(
    launchState.angularVelocityBodyRadPerSec,
    omegaEarthBody
  );

  // Preserve exact residual S-IVB propellant from live Stage 3/4 telemetry when available
  const s4bPropellantKg =
    launchTelemetry.activeStage >= 3
      ? Math.max(0, launchTelemetry.stagePropellantKg)
      : Math.max(0, propTree.s4bPropKg);

  return {
    missionTimeSec: launchState.missionTimeSec,
    getSec: launchState.getSec,
    positionEciM: eci.positionEciM,
    velocityEciMps: eci.velocityEciMps,
    attitude: eci.attitudeEci,
    angularVelocityBodyRadPerSec,
    stackConfig: "SIVB_STACK",
    activeEngine: "NONE",
    engineIgnited: false,
    s4bPropellantKg,
    spsPropellantKg: Math.max(0, propTree.spsPropKg),
    smRcsPropellantKg: Math.max(0, propTree.smRcsPropKg),
    slaPanelsDeployed: false,
    lmDocked: false,
    ptcRollActive: false,
  };
}

// ---------------------------------------------------------------------------
// Internal Fast 3-Body RK4 Propagators for TLI & MCC-2 Solvers
// ---------------------------------------------------------------------------

function rk4Step3BodyEci(
  pos: Vec3,
  vel: Vec3,
  t: number,
  h: number,
  plane: MoonOrbitPlane,
  pert: Pick<PerturbationConfig, "j2Gravity">,
  thrustAccelFn?: (v: Vec3) => Vec3
): { readonly pos: Vec3; readonly vel: Vec3 } {
  const halfH = 0.5 * h;

  const g1 = computeCislunarGravityEci(pos, t, pert, plane);
  const a1 = thrustAccelFn ? vecAdd(g1, thrustAccelFn(vel)) : g1;

  const p2 = vecAddScaled(pos, vel, halfH);
  const v2 = vecAddScaled(vel, a1, halfH);
  const g2 = computeCislunarGravityEci(p2, t + halfH, pert, plane);
  const a2 = thrustAccelFn ? vecAdd(g2, thrustAccelFn(v2)) : g2;

  const p3 = vecAddScaled(pos, v2, halfH);
  const v3 = vecAddScaled(vel, a2, halfH);
  const g3 = computeCislunarGravityEci(p3, t + halfH, pert, plane);
  const a3 = thrustAccelFn ? vecAdd(g3, thrustAccelFn(v3)) : g3;

  const p4 = vecAddScaled(pos, v3, h);
  const v4 = vecAddScaled(vel, a3, h);
  const g4 = computeCislunarGravityEci(p4, t + h, pert, plane);
  const a4 = thrustAccelFn ? vecAdd(g4, thrustAccelFn(v4)) : g4;

  return {
    pos: rk4CombineVec3(pos, vel, v2, v3, v4, h),
    vel: rk4CombineVec3(vel, a1, a2, a3, a4, h),
  };
}

/**
 * Propagate an ECI ballistic state forward in 3-body gravity for `durationSec` using adaptive RK4.
 */
function propagate3BodyEci(
  pos0: Vec3,
  vel0: Vec3,
  t0: number,
  durationSec: number,
  plane: MoonOrbitPlane,
  pert: Pick<PerturbationConfig, "j2Gravity">
): { readonly pos: Vec3; readonly vel: Vec3; readonly t: number } {
  let pos = pos0;
  let vel = vel0;
  let t = t0;
  let rem = Math.max(0, durationSec);
  while (rem > 1e-9) {
    const rE = vecNorm(pos);
    const rM = vecDistance(pos, getMoonStateInPlaneEci(t, plane).positionEciM);
    const maxH = rM < 12_000_000 ? 2.0 : rM < 45_000_000 ? 15.0 : rE < 15_000_000 ? 5.0 : 60.0;
    const h = Math.min(rem, maxH);
    const next = rk4Step3BodyEci(pos, vel, t, h, plane, pert);
    pos = next.pos;
    vel = next.vel;
    t += h;
    rem -= h;
  }
  return { pos, vel, t };
}

/**
 * Simulate a finite-burn prograde TLI burn from `(pos0, vel0, t0)` up to `targetVgoMps`.
 * Uses S-IVB J-2 propulsion while `s4bPropKg` remains; if `continueWithSpsMakeup` is true
 * and `s4bPropKg` depletes before `targetVgoMps`, continues with docked CSM+LM SPS thrust
 * so the TLI departure window optimizer always locks onto the exact lunar arrival corridor.
 */
function simulateFiniteProgradeTliBurn(
  pos0: Vec3,
  vel0: Vec3,
  t0: number,
  s4bPropKg0: number,
  targetVgoMps: number,
  plane: MoonOrbitPlane,
  pert: Pick<PerturbationConfig, "j2Gravity">,
  continueWithSpsMakeup = false
): {
  readonly pos: Vec3;
  readonly vel: Vec3;
  readonly t: number;
  readonly s4bPropKg: number;
  readonly burnSec: number;
  readonly achievedDvMps: number;
} {
  let pos = pos0;
  let vel = vel0;
  let t = t0;
  let prop = Math.max(0, s4bPropKg0);
  let spsProp = CSM_SPEC.spsPropellantLoadedKg;
  let dv = 0;
  let burnSec = 0;
  const maxStep = 1.0;
  const csmLmDryKg = CSM_SPEC.dryMassKg + LM_STACK_MASS_KG;
  const spsMdot = CSM_SPEC.spsThrustVacN / (CSM_SPEC.spsIspVacSec * STANDARD_G0);

  while (dv < targetVgoMps - 1e-6 && burnSec < 900) {
    const usingS4b = prop > 1e-6;
    if (!usingS4b && (!continueWithSpsMakeup || spsProp <= 10)) {
      break;
    }

    const thrustN = usingS4b ? SIVB_TLI_SPEC.thrustVacN : CSM_SPEC.spsThrustVacN;
    const ispSec = usingS4b ? SIVB_TLI_SPEC.ispVacSec : CSM_SPEC.spsIspVacSec;
    const mdot = usingS4b ? SIVB_TLI_MDOT_KG_S : spsMdot;
    const availProp = usingS4b ? prop : spsProp;
    const massNow = usingS4b ? SIVB_TLI_DRY_STACK_KG + prop : csmLmDryKg + spsProp;

    const accelMag = thrustN / massNow;
    const dvRem = targetVgoMps - dv;
    const maxPropTime = availProp / mdot;
    const h = Math.min(maxStep, maxPropTime, Math.max(0.01, dvRem / accelMag));
    if (h <= 1e-6) break;

    const dm = Math.min(availProp, mdot * h);
    const massMid = massNow - 0.5 * dm;
    const aMid = thrustN / massMid;

    const next = rk4Step3BodyEci(pos, vel, t, h, plane, pert, (vCur) =>
      vecScale(vecNormalize(vCur, [1, 0, 0]), aMid)
    );
    pos = next.pos;
    vel = next.vel;
    t += h;
    burnSec += h;

    const massEnd = massNow - dm;
    dv += ispSec * STANDARD_G0 * Math.log(massNow / massEnd);
    if (usingS4b) {
      prop = Math.max(0, prop - dm);
    } else {
      spsProp = Math.max(0, spsProp - dm);
    }
  }

  return { pos, vel, t, s4bPropKg: prop, burnSec, achievedDvMps: dv };
}

interface LunarClosestApproach {
  readonly timeSec: number;
  readonly posEciM: Vec3;
  readonly velEciMps: Vec3;
  readonly relPosMciM: Vec3;
  readonly relVelMciMps: Vec3;
  readonly distanceM: number;
  readonly altitudeM: number;
  /** Signed in-plane retrograde miss coordinate (`+(MOON_RADIUS + alt)` on ideal far-side retrograde pass). */
  readonly retroCoordM: number;
  /** Signed out-of-plane offset along `plane.basisZ` orthogonal to `relVelMciMps` (m). */
  readonly outOfPlaneCoordM: number;
  readonly losBehindMoon: boolean;
  readonly isRetrograde: boolean;
}

function evaluateClosestApproachMetrics(
  pos: Vec3,
  vel: Vec3,
  t: number,
  plane: MoonOrbitPlane
): LunarClosestApproach {
  const moon = getMoonStateInPlaneEci(t, plane);
  const relPosMciM = vecSub(pos, moon.positionEciM);
  const relVelMciMps = vecSub(vel, moon.velocityEciMps);
  const distanceM = vecNorm(relPosMciM);
  const vHat = vecNormalize(relVelMciMps, plane.basisY);

  // Build smooth singularity-free plane perpendicular to relVelMciMps:
  // eOut points along projected lunar North pole (plane.basisZ);
  // eRetro = eOut x vHat points toward the retrograde perilune side (h = (eOut x vHat) x vHat = -eOut).
  const nDotV = vecDot(plane.basisZ, vHat);
  const eOutRaw = vecAddScaled(plane.basisZ, vHat, -nDotV);
  const eOut = vecNormalize(eOutRaw, plane.basisZ);
  const eRetro = vecNormalize(vecCross(eOut, vHat), plane.basisX);

  const retroCoordM = vecDot(relPosMciM, eRetro);
  const outOfPlaneCoordM = vecDot(relPosMciM, eOut);
  const hVec = vecCross(relPosMciM, relVelMciMps);

  return {
    timeSec: t,
    posEciM: pos,
    velEciMps: vel,
    relPosMciM,
    relVelMciMps,
    distanceM,
    altitudeM: distanceM - MOON_RADIUS,
    retroCoordM,
    outOfPlaneCoordM,
    losBehindMoon: isOccultedByMoon(pos, moon.positionEciM),
    isRetrograde: vecDot(hVec, plane.basisZ) < 0,
  };
}

/**
 * Propagate a translunar ECI state forward up to `maxHorizonSec` and find its exact
 * closest lunar approach (refined via fine RK4 search around the minimum).
 */
function findLunarClosestApproach(
  pos0: Vec3,
  vel0: Vec3,
  t0: number,
  plane: MoonOrbitPlane,
  pert: Pick<PerturbationConfig, "j2Gravity">,
  maxHorizonSec = 105 * 3600
): LunarClosestApproach {
  let pos = pos0;
  let vel = vel0;
  let t = t0;
  const tEnd = t0 + maxHorizonSec;

  let prevPos = pos;
  let prevVel = vel;
  let prevT = t;

  let bestDist = vecDistance(pos, getMoonStateInPlaneEci(t, plane).positionEciM);
  let bestState = { pos, vel, t };
  let bracketStart = { pos, vel, t };
  let bracketEndT = t;
  let prevDist = bestDist;
  let prevPrevDist = bestDist;
  let foundLocalMin = false;

  const maxSteps = 2_400;
  for (let step = 0; step < maxSteps && t < tEnd; step++) {
    const rE = vecNorm(pos);
    const rM = vecDistance(pos, getMoonStateInPlaneEci(t, plane).positionEciM);
    let h =
      rM < 4_000_000
        ? 10.0
        : rM < 15_000_000
          ? 30.0
          : rM < 50_000_000
            ? 90.0
            : rE < 15_000_000
              ? 20.0
              : rE < 50_000_000
                ? 90.0
                : 300.0;
    if (t + h > tEnd) h = tEnd - t;
    if (h <= 1e-6) break;

    const next = rk4Step3BodyEci(pos, vel, t, h, plane, pert);
    const nextT = t + h;
    const nextDist = vecDistance(next.pos, getMoonStateInPlaneEci(nextT, plane).positionEciM);

    if (nextDist < bestDist) {
      bestDist = nextDist;
      bestState = { pos: next.pos, vel: next.vel, t: nextT };
      bracketStart = { pos: prevPos, vel: prevVel, t: prevT };
      bracketEndT = nextT;
    }

    // Stop cleanly once we pass a clear closest approach inside or near Lunar SOI
    if (
      step >= 2 &&
      prevDist < prevPrevDist &&
      nextDist > prevDist &&
      prevDist < LUNAR_SOI_RADIUS_M * 1.6
    ) {
      bracketStart = { pos: prevPos, vel: prevVel, t: prevT };
      bracketEndT = nextT;
      foundLocalMin = true;
      break;
    }

    prevPrevDist = prevDist;
    prevDist = nextDist;
    prevPos = pos;
    prevVel = vel;
    prevT = t;
    pos = next.pos;
    vel = next.vel;
    t = nextT;
  }

  // Refine closest approach inside [bracketStart.t, bracketEndT] with fine RK4 scan + golden refinement
  if (foundLocalMin || bestDist < LUNAR_SOI_RADIUS_M * 3) {
    let fPos = bracketStart.pos;
    let fVel = bracketStart.vel;
    let fT = bracketStart.t;
    const span = Math.max(1, bracketEndT - bracketStart.t);
    const subH = Math.max(0.5, span / 40);
    let refineBestD = bestDist;
    let refineBest = bestState;
    let refinePrev = { pos: fPos, vel: fVel, t: fT };
    let refineBracketStart = refinePrev;
    let refineBracketEndT = fT + subH;

    while (fT < bracketEndT + 1e-6) {
      const dtF = Math.min(subH, bracketEndT - fT);
      if (dtF <= 1e-6) break;
      const next = rk4Step3BodyEci(fPos, fVel, fT, dtF, plane, pert);
      const nextT = fT + dtF;
      const d = vecDistance(next.pos, getMoonStateInPlaneEci(nextT, plane).positionEciM);
      if (d < refineBestD) {
        refineBestD = d;
        refineBest = { pos: next.pos, vel: next.vel, t: nextT };
        refineBracketStart = refinePrev;
        refineBracketEndT = Math.min(bracketEndT, nextT + subH);
      }
      refinePrev = { pos: fPos, vel: fVel, t: fT };
      fPos = next.pos;
      fVel = next.vel;
      fT = nextT;
    }

    // Second fine pass down to ~0.05 s resolution for exact r·v = 0 perilune
    let ffPos = refineBracketStart.pos;
    let ffVel = refineBracketStart.vel;
    let ffT = refineBracketStart.t;
    const fineSpan = Math.max(0.1, refineBracketEndT - refineBracketStart.t);
    const fineH = Math.max(0.05, fineSpan / 40);
    while (ffT < refineBracketEndT + 1e-6) {
      const dtF = Math.min(fineH, refineBracketEndT - ffT);
      if (dtF <= 1e-6) break;
      const next = rk4Step3BodyEci(ffPos, ffVel, ffT, dtF, plane, pert);
      const nextT = ffT + dtF;
      const d = vecDistance(next.pos, getMoonStateInPlaneEci(nextT, plane).positionEciM);
      if (d < refineBestD) {
        refineBestD = d;
        refineBest = { pos: next.pos, vel: next.vel, t: nextT };
      }
      ffPos = next.pos;
      ffVel = next.vel;
      ffT = nextT;
    }

    bestState = refineBest;
  }

  return evaluateClosestApproachMetrics(bestState.pos, bestState.vel, bestState.t, plane);
}

// ---------------------------------------------------------------------------
// 2. Dynamic TLI Window & Delta-V Planner
// ---------------------------------------------------------------------------

/**
 * Dynamically compute the optimal Earth-departure TLI ignition time (`tTliIgnSec`, ~0.75–1.75
 * orbits after SECO-1) and required prograde `targetVgoMps` (`~3,130–3,170 m/s`, physically
 * verified against actual residual `s4bPropKg`) directly from the live ECI Earth Parking Orbit.
 */
export function computeDynamicTliPlan(
  posEciM: Vec3,
  velEciMps: Vec3,
  tSec: number,
  s4bPropKg: number,
  moonPlane: MoonOrbitPlane,
  perturbations: Pick<PerturbationConfig, "j2Gravity"> = DEFAULT_PERTURBATIONS
): DynamicTliPlan {
  const safePropKg = Math.max(0, Number.isFinite(s4bPropKg) ? s4bPropKg : 0);
  const maxAvailableDvMps =
    SIVB_TLI_SPEC.ispVacSec *
    STANDARD_G0 *
    Math.log((SIVB_TLI_DRY_STACK_KG + safePropKg) / SIVB_TLI_DRY_STACK_KG);

  // Compute osculating Earth Parking Orbit period
  const r0 = Math.max(vecNorm(posEciM), 1e6);
  const v0 = vecNorm(velEciMps);
  const eps0 = 0.5 * v0 * v0 - EARTH_MU / r0;
  const a0 = eps0 < -1e3 ? -EARTH_MU / (2 * eps0) : r0;
  const orbitPeriodSec = clamp(2 * Math.PI * Math.sqrt(a0 ** 3 / EARTH_MU), 4_800, 6_500);

  // Estimate required prograde TLI delta-V from actual EPO energy to a ~73.5h translunar transfer
  const rTransferApogee = 445_000_000; // Slightly super-lunar apogee for authentic ~73-74h Apollo transit
  const aTransfer = 0.5 * (r0 + rTransferApogee);
  const vTransferNeeded = Math.sqrt(EARTH_MU * (2 / r0 - 1 / aTransfer));
  // Add ~18 m/s finite-burn gravity loss for ~275 s J-2 burn
  const nominalVgoMps = clamp(vTransferNeeded - v0 + 18.0, 3_130, 3_170);

  // Scan EPO between 0.70 and 1.75 orbits after tSec to find the optimal Earth departure phase
  // opposite the Moon's 74-hour arrival position in moonPlane.
  const minWaitSec = 0.7 * orbitPeriodSec;
  const maxWaitSec = 1.75 * orbitPeriodSec;
  const transferGuessSec = 74.0 * 3600;

  let scanState = propagate3BodyEci(posEciM, velEciMps, tSec, minWaitSec, moonPlane, perturbations);
  let bestPhaseAbs = Number.POSITIVE_INFINITY;
  let bestIgnState = scanState;

  const scanDt = 20.0;
  const scanSteps = Math.ceil((maxWaitSec - minWaitSec) / scanDt);
  for (let i = 0; i <= scanSteps; i++) {
    const tCand = scanState.t;
    const thetaSc = Math.atan2(
      vecDot(scanState.pos, moonPlane.basisY),
      vecDot(scanState.pos, moonPlane.basisX)
    );
    const thetaMoonArr =
      moonPlane.initialPhaseRad + MOON_ORBIT_OMEGA_RAD_S * (tCand + transferGuessSec);
    // Calibrated ~181.7 deg departure phase offset accounts for finite burn arc + transfer lead
    const desiredThetaSc = thetaMoonArr - Math.PI - 0.03;
    const phaseErr = Math.abs(wrapAngleRad(thetaSc - desiredThetaSc));
    if (phaseErr < bestPhaseAbs) {
      bestPhaseAbs = phaseErr;
      bestIgnState = scanState;
    }
    if (i < scanSteps) {
      scanState = propagate3BodyEci(
        scanState.pos,
        scanState.vel,
        scanState.t,
        scanDt,
        moonPlane,
        perturbations
      );
    }
  }

  // Refine ignition time tTliIgnSec around bestIgnState.t by evaluating real finite-burn TLI +
  // 3-body lunar encounter across a coarse-to-fine 1D grid targeting ~110 km far-side retrograde perilune.
  const targetR = MOON_RADIUS + APOLLO11_TARGET_PERILUNE_ALT_M;

  const evalCandidate = (tIgn: number, vgo: number) => {
    const pre = propagate3BodyEci(
      posEciM,
      velEciMps,
      tSec,
      Math.max(0, tIgn - tSec),
      moonPlane,
      perturbations
    );
    const post = simulateFiniteProgradeTliBurn(
      pre.pos,
      pre.vel,
      pre.t,
      safePropKg,
      vgo,
      moonPlane,
      perturbations,
      true
    );
    const ca = findLunarClosestApproach(
      post.pos,
      post.vel,
      post.t,
      moonPlane,
      perturbations,
      105 * 3600
    );
    // Cost strongly prefers retrograde encounter near targetR
    const retroErr = ca.retroCoordM - targetR;
    const score = Math.abs(retroErr) + 0.5 * Math.abs(ca.outOfPlaneCoordM);
    return { tIgn, vgo, post, ca, score };
  };

  // Coarse 9-point scan (+/- 480 s around geometric phase crossing)
  let bestEval = evalCandidate(bestIgnState.t, nominalVgoMps);
  for (const offsetSec of [-480, -360, -240, -120, 120, 240, 360, 480]) {
    const tCand = bestIgnState.t + offsetSec;
    if (tCand < tSec + 0.5 * orbitPeriodSec) continue;
    const ev = evalCandidate(tCand, nominalVgoMps);
    if (ev.score < bestEval.score) {
      bestEval = ev;
    }
  }

  // Fine golden-section refinement over [bestT - 120 s, bestT + 120 s]
  let loT = Math.max(tSec + 0.5 * orbitPeriodSec, bestEval.tIgn - 120);
  let hiT = bestEval.tIgn + 120;
  const phi = 0.6180339887498949;
  let cT = hiT - phi * (hiT - loT);
  let dT = loT + phi * (hiT - loT);
  let evC = evalCandidate(cT, nominalVgoMps);
  let evD = evalCandidate(dT, nominalVgoMps);
  if (evC.score < bestEval.score) bestEval = evC;
  if (evD.score < bestEval.score) bestEval = evD;

  for (let iter = 0; iter < 8; iter++) {
    if (evC.score < evD.score) {
      hiT = dT;
      dT = cT;
      evD = evC;
      cT = hiT - phi * (hiT - loT);
      evC = evalCandidate(cT, nominalVgoMps);
      if (evC.score < bestEval.score) bestEval = evC;
    } else {
      loT = cT;
      cT = dT;
      evC = evD;
      dT = loT + phi * (hiT - loT);
      evD = evalCandidate(dT, nominalVgoMps);
      if (evD.score < bestEval.score) bestEval = evD;
    }
  }

  // Optional 1D refinement of targetVgoMps within [3130, 3170]
  for (const dvOffset of [-12, -6, 6, 12]) {
    const vCand = clamp(bestEval.vgo + dvOffset, 3_130, 3_170);
    const ev = evalCandidate(bestEval.tIgn, vCand);
    if (ev.score < bestEval.score) {
      bestEval = ev;
    }
  }

  const s4bMarginSufficient = maxAvailableDvMps >= bestEval.vgo;
  const spsCompletionDvMps = s4bMarginSufficient
    ? 0
    : Math.max(0, bestEval.vgo - maxAvailableDvMps);
  const rPost = Math.max(vecNorm(bestEval.post.pos), 1e6);
  const vPost = vecNorm(bestEval.post.vel);
  const targetTransferEnergyJPerKg = 0.5 * vPost * vPost - EARTH_MU / rPost;

  return {
    tTliIgnSec: bestEval.tIgn,
    coastDurationSec: Math.max(0, bestEval.tIgn - tSec),
    targetVgoMps: bestEval.vgo,
    estimatedBurnSec: bestEval.post.burnSec,
    maxAvailableDvMps,
    s4bMarginSufficient,
    spsCompletionDvMps,
    targetTransferEnergyJPerKg,
    predictedArrivalTimeSec: bestEval.ca.timeSec,
    predictedPeriluneAltM:
      bestEval.ca.distanceM < LUNAR_SOI_RADIUS_M * 1.25 ? bestEval.ca.altitudeM : null,
  };
}

/**
 * Compute the exact prograde SPS TLI-completion velocity impulse (`deltaVEciMps`) needed after
 * TD&E extraction when S-IVB depleted slightly short of `targetTransferEnergyJPerKg`, using
 * exact vis-viva energy matching at the spacecraft's actual instantaneous radius and speed.
 */
export function computeSpsTliCompletionDeltaVEci(
  posEciM: Vec3,
  velEciMps: Vec3,
  targetTransferEnergyJPerKg: number
): { readonly deltaVEciMps: Vec3; readonly deltaVMagMps: number } {
  const r = Math.max(vecNorm(posEciM), 1e6);
  const v = vecNorm(velEciMps);
  const curEnergy = 0.5 * v * v - EARTH_MU / r;
  if (curEnergy >= targetTransferEnergyJPerKg - 1) {
    return { deltaVEciMps: ZERO_VEC3, deltaVMagMps: 0 };
  }
  const vTargetSq = Math.max(0, 2 * (targetTransferEnergyJPerKg + EARTH_MU / r));
  const vTarget = Math.sqrt(vTargetSq);
  const dvMag = Math.max(0, vTarget - v);
  const vDir = vecNormalize(velEciMps, [1, 0, 0]);
  return {
    deltaVEciMps: vecScale(vDir, dvMag),
    deltaVMagMps: dvMag,
  };
}

// ---------------------------------------------------------------------------
// 3. Damped Differential Corrector for Translunar MCC-2 Trim
// ---------------------------------------------------------------------------

/**
 * Compute the exact minimum-norm SPS Midcourse Correction (`MCC-2`) velocity impulse
 * `deltaVEciMps` in `EARTH_INERTIAL` that steers ANY real Launch + TLI dispersion straight
 * onto a `targetPeriluneAltM` (`110 km`) far-side retrograde lunar perilune (`losBehindMoon === true`)
 * lying cleanly in `moonPlane`.
 *
 * Uses a fast damped minimum-norm Levenberg-Marquardt differential corrector over 3-body ECI
 * finite-difference propagations targeting `(retroCoord = MOON_RADIUS + targetPeriluneAltM, outOfPlane = 0)`.
 */
export function computeMcc2DeltaVEci(
  posEciM: Vec3,
  velEciMps: Vec3,
  tSec: number,
  targetPeriluneAltM: number = APOLLO11_TARGET_PERILUNE_ALT_M,
  moonPlane: MoonOrbitPlane,
  perturbations: Pick<PerturbationConfig, "j2Gravity"> = DEFAULT_PERTURBATIONS
): Mcc2BurnSolution {
  const targetR = MOON_RADIUS + targetPeriluneAltM;
  const maxTotalDvMps = 80.0;
  const maxStepDvMps = 22.0;

  let dv: Vec3 = ZERO_VEC3;
  let ca = findLunarClosestApproach(posEciM, velEciMps, tSec, moonPlane, perturbations);

  const residualOf = (c: LunarClosestApproach): readonly [number, number] => [
    c.retroCoordM - targetR,
    c.outOfPlaneCoordM,
  ];
  const errNorm = (r: readonly [number, number]): number => Math.hypot(r[0], r[1]);

  let res = residualOf(ca);
  let curErr = errNorm(res);
  let lambda = 1e-4;
  let iterations = 0;

  const epsDv = 0.25; // m/s finite-difference perturbation

  for (let iter = 0; iter < 12; iter++) {
    if (curErr < 250 && ca.losBehindMoon && ca.isRetrograde) {
      break;
    }
    iterations = iter + 1;

    // 2x3 Jacobian J = d[retroCoord, outOfPlaneCoord] / d[dvx, dvy, dvz]
    const vCur = vecAdd(velEciMps, dv);
    const caX = findLunarClosestApproach(
      posEciM,
      [vCur[0] + epsDv, vCur[1], vCur[2]],
      tSec,
      moonPlane,
      perturbations
    );
    const caY = findLunarClosestApproach(
      posEciM,
      [vCur[0], vCur[1] + epsDv, vCur[2]],
      tSec,
      moonPlane,
      perturbations
    );
    const caZ = findLunarClosestApproach(
      posEciM,
      [vCur[0], vCur[1], vCur[2] + epsDv],
      tSec,
      moonPlane,
      perturbations
    );

    const rX = residualOf(caX);
    const rY = residualOf(caY);
    const rZ = residualOf(caZ);

    const j00 = (rX[0] - res[0]) / epsDv;
    const j01 = (rY[0] - res[0]) / epsDv;
    const j02 = (rZ[0] - res[0]) / epsDv;
    const j10 = (rX[1] - res[1]) / epsDv;
    const j11 = (rY[1] - res[1]) / epsDv;
    const j12 = (rZ[1] - res[1]) / epsDv;

    // 2x2 normal matrix A = J * J^T + damping * trace(J*J^T) * I_2
    const a00 = j00 * j00 + j01 * j01 + j02 * j02;
    const a01 = j00 * j10 + j01 * j11 + j02 * j12;
    const a11 = j10 * j10 + j11 * j11 + j12 * j12;
    const scaleDiag = Math.max(a00 + a11, 1);

    let accepted = false;
    for (let dampTry = 0; dampTry < 5; dampTry++) {
      const reg = lambda * scaleDiag;
      const m00 = a00 + reg;
      const m11 = a11 + reg;
      const det = m00 * m11 - a01 * a01;
      if (Math.abs(det) < 1e-18) {
        lambda *= 10;
        continue;
      }

      // w = (J * J^T + reg * I)^(-1) * (-res)
      const invDet = 1 / det;
      const w0 = (m11 * -res[0] - a01 * -res[1]) * invDet;
      const w1 = (-a01 * -res[0] + m00 * -res[1]) * invDet;

      // Minimum-norm step: stepDv = J^T * w
      let stepDv: Vec3 = [j00 * w0 + j10 * w1, j01 * w0 + j11 * w1, j02 * w0 + j12 * w1];
      const stepMag = vecNorm(stepDv);
      if (stepMag > maxStepDvMps) {
        stepDv = vecScale(stepDv, maxStepDvMps / stepMag);
      }

      let candDv = vecAdd(dv, stepDv);
      const candMag = vecNorm(candDv);
      if (candMag > maxTotalDvMps) {
        candDv = vecScale(candDv, maxTotalDvMps / candMag);
      }

      const candCa = findLunarClosestApproach(
        posEciM,
        vecAdd(velEciMps, candDv),
        tSec,
        moonPlane,
        perturbations
      );
      const candRes = residualOf(candCa);
      const candErr = errNorm(candRes);

      if (candErr < curErr) {
        dv = candDv;
        ca = candCa;
        res = candRes;
        curErr = candErr;
        lambda = Math.max(1e-7, lambda * 0.3);
        accepted = true;
        break;
      }
      lambda = Math.min(1.0, lambda * 5.0);
    }

    if (!accepted) {
      break;
    }
  }

  return {
    deltaVEciMps: dv,
    deltaVMagMps: vecNorm(dv),
    predictedPeriluneAltM: ca.altitudeM,
    predictedPeriluneTimeSec: ca.timeSec,
    predictedLosBehindMoon: ca.losBehindMoon,
    predictedRetrograde: ca.isRetrograde,
    predictedOutOfPlaneM: ca.outOfPlaneCoordM,
    iterations,
  };
}

// ---------------------------------------------------------------------------
// 4. Descent Orbit Insertion (DOI) & Tranquility Base Landing Epoch Lock
// ---------------------------------------------------------------------------

/**
 * From a captured near-circular lunar orbit (`~100–120 km` altitude) in `MOON_INERTIAL` (MCI),
 * compute the exact retrograde **Descent Orbit Insertion (`DOI`)** burn (`~22–25 m/s` DPS) that
 * nulls any residual radial velocity and lowers perilune to `targetPeriluneAltM` (`15,240 m` /
 * `50,000 ft`) exactly `180 deg` ahead.
 */
export function computeDoiBurnDeltaVMci(
  posMciM: Vec3,
  velMciMps: Vec3,
  targetPeriluneAltM: number = APOLLO11_DOI_PERILUNE_ALT_M
): DoiBurnPlan {
  const r1 = Math.max(vecNorm(posMciM), MOON_RADIUS + 1_000);
  const rP = MOON_RADIUS + targetPeriluneAltM;
  const apoluneAltM = r1 - MOON_RADIUS;

  // Decompose current velocity into radial and transverse (horizontal orbital) directions
  const uR = vecNormalize(posMciM, [1, 0, 0]);
  const vRadial = vecDot(velMciMps, uR);
  const vHoriz = vecAddScaled(velMciMps, uR, -vRadial);
  const uT = vecNormalize(vHoriz, [0, 1, 0]);

  const aDoi = 0.5 * (r1 + rP);
  const vTargetAtApolune = Math.sqrt(Math.max(0, MOON_MU * (2 / r1 - 1 / aDoi)));
  const vDesired = vecScale(uT, vTargetAtApolune);
  const deltaVMciMps = vecSub(vDesired, velMciMps);
  const coastToPdiSec = Math.PI * Math.sqrt(aDoi ** 3 / MOON_MU);

  return {
    deltaVMciMps,
    deltaVMagMps: vecNorm(deltaVMciMps),
    targetPeriluneAltM,
    apoluneAltM,
    semiMajorAxisM: aDoi,
    coastToPdiSec,
  };
}

/**
 * Lock the Moon's selenographic longitude epoch (`siteEpochLonRad` at `t = 0`) so that
 * Statio Tranquillitatis sits exactly `downrangeArcM` (`480 km`) downrange ahead of the
 * spacecraft's actual `15.2 km` PDI perilune `(pdiPosMci, pdiVelMci, pdiTimeSec)`.
 *
 * This selects the physical lunar rotational phase (mission calendar epoch) with ZERO
 * alteration to the spacecraft's actual position, velocity, attitude, or propellants.
 */
export function computeTranquilitySiteEpochLonRad(
  pdiPosMci: Vec3,
  pdiVelMci: Vec3,
  pdiTimeSec: number,
  plane: MoonOrbitPlane,
  downrangeArcM: number = APOLLO11_PDI_DOWNRANGE_ARC_M
): number {
  const lonPdiInertial = Math.atan2(
    vecDot(pdiPosMci, plane.basisY),
    vecDot(pdiPosMci, plane.basisX)
  );
  const arcRad = downrangeArcM / MOON_RADIUS;
  const hNormal = vecDot(vecCross(pdiPosMci, pdiVelMci), plane.basisZ);
  // Retrograde lunar orbit (hNormal < 0) travels East -> West (decreasing selenographic longitude),
  // so Statio Tranquillitatis lies `arcRad` West (at smaller longitude) of PDI!
  const lonSiteAtPdi = hNormal <= 0 ? lonPdiInertial - arcRad : lonPdiInertial + arcRad;
  return wrapAngleRad(lonSiteAtPdi - MOON_OMEGA * pdiTimeSec);
}

// ---------------------------------------------------------------------------
// 5. Exact Lunar Orbit -> LM Powered Descent Handoff (Zero Reset!)
// ---------------------------------------------------------------------------

/**
 * Exact zero-reset conversion from `MOON_INERTIAL` (MCI) at PDI perilune into:
 * 1. `lmInitial`: exact `LmInitialCondition` in `MOON_TRANQUILITY_ENU` preserving actual
 *    position, velocity, attitude, angular velocity, continuous `missionTimeSec` / `getSec`,
 *    and actual remaining LM propellants (`lmDpsFuelKg`, `lmDpsOxKg`, `lmRcsPropKg`) carried
 *    all the way from KSC LC-39A through DOI!
 * 2. `csmCompanion`: exact `CompanionBodyState` for CSM-107 Columbia continuing in its actual
 *    `~110 km` circular retrograde lunar orbit overhead.
 */
export function convertLunarOrbitToLmInitial(
  posMciM: Vec3,
  velMciMps: Vec3,
  attMci: Quat,
  omegaBody: Vec3,
  tSec: number,
  plane: MoonOrbitPlane,
  siteEpochLonRad: number,
  propTree: FullVehiclePropellantTree,
  options?: LunarOrbitToLmOptions
): LunarOrbitToLmHandoff {
  const enu = moonInertialToTranquilityEnu(
    posMciM,
    velMciMps,
    attMci,
    tSec,
    plane,
    siteEpochLonRad
  );

  // Convert body angular rate from inertial MCI into rotating MOON_TRANQUILITY_ENU
  const omegaMoonBody = quatInvRotateVec(attMci, vecScale(plane.basisZ, MOON_OMEGA));
  const angularVelocityBodyRadPerSec = vecSub(omegaBody, omegaMoonBody);

  const lmInitial: LmInitialCondition = {
    missionTimeSec: tSec,
    getSec: options?.getSec ?? tSec,
    positionEnuM: enu.positionEnuM,
    velocityEnuMps: enu.velocityEnuMps,
    attitude: enu.attitudeEnu,
    angularVelocityBodyRadPerSec,
    dpsFuelKg: Math.max(0, propTree.lmDpsFuelKg),
    dpsOxidizerKg: Math.max(0, propTree.lmDpsOxKg),
    rcsPropellantKg: Math.max(0, propTree.lmRcsPropKg),
    dpsIgnited: false,
    dpsThrottle: 0,
    radarAntennaPos: 1,
  };

  // Convert actual overhead CSM-107 Columbia state (or construct overhead 110 km circular orbit if omitted)
  let csmPosMci: Vec3;
  let csmVelMci: Vec3;
  let csmAttMci: Quat;

  if (options?.csmStateMci) {
    csmPosMci = options.csmStateMci.positionMciM;
    csmVelMci = options.csmStateMci.velocityMciMps;
    csmAttMci = options.csmStateMci.attitudeMci ?? buildCislunarAttitude(csmVelMci, plane.basisZ);
  } else {
    const uRadial = vecNormalize(posMciM, plane.basisX);
    const rCsm = MOON_RADIUS + APOLLO11_CSM_LUNAR_ORBIT_ALT_M;
    const vCsmMag = Math.sqrt(MOON_MU / rCsm);
    const vTangential = vecNormalize(
      vecAddScaled(velMciMps, uRadial, -vecDot(velMciMps, uRadial)),
      vecCross(uRadial, plane.basisZ)
    );
    csmPosMci = vecScale(uRadial, rCsm);
    csmVelMci = vecScale(vTangential, vCsmMag);
    csmAttMci = buildCislunarAttitude(csmVelMci, plane.basisZ);
  }

  const csmEnu = moonInertialToTranquilityEnu(
    csmPosMci,
    csmVelMci,
    csmAttMci,
    tSec,
    plane,
    siteEpochLonRad
  );

  const csmCompanion: CompanionBodyState = {
    id: "csm-columbia",
    label: "CSM-107 Columbia",
    vehicleModel: "CSM_COLUMBIA",
    positionM: csmEnu.positionEnuM,
    velocityMps: csmEnu.velocityEnuMps,
    attitude: csmEnu.attitudeEnu,
    docked: false,
  };

  return { lmInitial, csmCompanion };
}
