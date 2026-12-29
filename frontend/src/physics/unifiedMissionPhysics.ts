/**
 * Unified Continuous Apollo 11 Mission Physics Core (LC-39A -> EPO -> TLI ->
 * Translunar Coast -> MCC-2 -> LOI -> LM Undocking -> DOI -> PDI -> Tranquility Base).
 *
 * CORE INVARIANT:
 * Zero background resets or checkpoint value-warping! Every coordinate conversion
 * (`EARTH_KSC_ENU <-> ECI`, `ECI <-> MCI`, `MCI <-> MOON_TRANQUILITY_ENU`) is an exact
 * mathematical rigid/rotating-frame transform preserving actual position, actual velocity,
 * actual attitude, actual angular velocity, actual GET/MET, total vehicle mass, and actual
 * propellant masses carried from `T+0` on KSC LC-39A.
 *
 * 100% pure float64 TypeScript with zero React or DOM dependencies.
 */

import {
  CSM_SPEC,
  EARTH_OMEGA,
  LM_STACK_MASS_KG,
  MOON_OMEGA,
  SATURN_V_STAGES,
  SIVB_TLI_SPEC,
  type CompanionBodyState,
  type FullVehiclePropellantTree,
  type LaunchVehicleTelemetry,
  type Quat,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import { buildCislunarAttitude, type CislunarInitialCondition } from "./cislunarPhysics";
import { kscEnuToEci, moonInertialToTranquilityEnu, LUNAR_EQUATOR_FRAME } from "./ephemeris";
import type { LmInitialCondition } from "./lmPhysics";
import {
  LM5_DPS_FUEL_INITIAL_KG,
  LM5_DPS_OXIDIZER_INITIAL_KG,
  LM5_RCS_PROP_INITIAL_KG,
} from "./massProperties";
import { quatInvRotateVec, quatNormalize, vecAdd, vecScale, vecSub } from "./vecMath";

// ---------------------------------------------------------------------------
// Authentic Apollo 11 Continuous Mission Constants & Numeric Guards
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

function finiteOrZero(value: number): number {
  return Number.isFinite(value) ? value : 0;
}

function finiteNonNeg(value: number): number {
  return Number.isFinite(value) && value > 0 ? value : 0;
}

// ---------------------------------------------------------------------------
// Handoff Result Interfaces
// ---------------------------------------------------------------------------

/** Optional extra context when converting Lunar Orbit PDI state into `LmInitialCondition`. */
export interface LunarOrbitToLmOptions {
  /** Continuous Ground Elapsed Time (s; defaults to `tSec`). */
  readonly getSec?: number;
  /** Optional actual tracked CSM-107 Columbia state in `MOON_INERTIAL` at PDI. */
  readonly csmStateMci: {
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
 * `getSec`, total stack mass (`s4bDryMassKg` reconciled to eliminate any SLA double-counting),
 * and actual carried propellant masses (`s4bPropKg`, `spsPropKg`, `smRcsPropKg`).
 */
export function convertLaunchStateToCislunarInitial(
  launchState: VehicleState6Dof,
  launchTelemetry: LaunchVehicleTelemetry,
  propTree: FullVehiclePropellantTree
): CislunarInitialCondition {
  const missionTimeSec = finiteOrZero(launchState.missionTimeSec);
  const getSec = finiteOrZero(launchState.getSec);

  const eci = kscEnuToEci(
    launchState.positionEnuM,
    launchState.velocityEnuMps,
    launchState.attitude,
    missionTimeSec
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
      ? finiteNonNeg(launchTelemetry.stagePropellantKg)
      : finiteNonNeg(propTree.s4bPropKg);
  const spsPropellantKg = finiteNonNeg(propTree.spsPropKg);
  const smRcsPropellantKg = finiteNonNeg(propTree.smRcsPropKg);

  // Reconcile S-IVB + IU + SLA structural dry mass so total vehicle mass is strictly continuous
  // across the Saturn V -> Cislunar handoff (eliminates any SLA double-counting mass jump).
  const smStructDryKg = CSM_SPEC.smDryMassKg - CSM_SPEC.smRcsPropellantInitialKg;
  const csmWetPlusLmKg =
    CSM_SPEC.cmDryMassKg + smStructDryKg + smRcsPropellantKg + spsPropellantKg + LM_STACK_MASS_KG;
  const launchTotalMassKg = finiteNonNeg(launchState.mass.totalMassKg);
  const reconciledS4bDryKg = launchTotalMassKg - s4bPropellantKg - csmWetPlusLmKg;
  const s4bDryMassKg = reconciledS4bDryKg > 1_000 ? reconciledS4bDryKg : SIVB_TLI_SPEC.dryMassKg;

  return {
    missionTimeSec,
    getSec,
    positionEciM: eci.positionEciM,
    velocityEciMps: eci.velocityEciMps,
    attitude: eci.attitudeEci,
    angularVelocityBodyRadPerSec,
    stackConfig: "SIVB_STACK",
    activeEngine: "NONE",
    engineIgnited: false,
    s4bPropellantKg,
    s4bDryMassKg,
    spsPropellantKg,
    smRcsPropellantKg,
    slaPanelsDeployed: false,
    lmDocked: false,
    ptcRollActive: false,
  };
}

// ---------------------------------------------------------------------------
// 2. Exact Lunar Orbit -> LM Powered Descent Handoff (Zero Reset!)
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
  propTree: FullVehiclePropellantTree,
  options: LunarOrbitToLmOptions
): LunarOrbitToLmHandoff {
  const safeTSec = finiteOrZero(tSec);
  const qAttMci = quatNormalize(attMci);

  const enu = moonInertialToTranquilityEnu(posMciM, velMciMps, qAttMci, safeTSec);

  // Convert body angular rate from inertial MCI into rotating MOON_TRANQUILITY_ENU
  const omegaMoonBody = quatInvRotateVec(qAttMci, vecScale(LUNAR_EQUATOR_FRAME.basisZ, MOON_OMEGA));
  const angularVelocityBodyRadPerSec = vecSub(omegaBody, omegaMoonBody);

  const lmInitial: LmInitialCondition = {
    missionTimeSec: safeTSec,
    getSec: options.getSec !== undefined ? finiteOrZero(options.getSec) : safeTSec,
    positionEnuM: enu.positionEnuM,
    velocityEnuMps: enu.velocityEnuMps,
    attitude: enu.attitudeEnu,
    angularVelocityBodyRadPerSec,
    dpsFuelKg: finiteNonNeg(propTree.lmDpsFuelKg),
    dpsOxidizerKg: finiteNonNeg(propTree.lmDpsOxKg),
    rcsPropellantKg: finiteNonNeg(propTree.lmRcsPropKg),
    dpsIgnited: false,
    dpsThrottle: 0,
    radarAntennaPos: 1,
  };

  const { positionMciM: csmPosMci, velocityMciMps: csmVelMci, attitudeMci } = options.csmStateMci;
  const csmAttMci = attitudeMci
    ? quatNormalize(attitudeMci)
    : buildCislunarAttitude(csmVelMci, LUNAR_EQUATOR_FRAME.basisZ);

  const csmEnu = moonInertialToTranquilityEnu(csmPosMci, csmVelMci, csmAttMci, safeTSec);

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
