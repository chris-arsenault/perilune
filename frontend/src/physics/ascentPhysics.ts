/**
 * The ascent stage of LM-5: mass, centre of mass and inertia as its tanks empty, the fixed RS-18
 * engine, and the attitude in which it stands on the Moon. `ascentStageFlight.ts` flies it.
 */

import {
  LM_ASCENT_SPEC,
  STANDARD_G0,
  ZERO_VEC3,
  type MassProperties,
  type Quat,
  type Vec3,
} from "../contracts";
import { getRadialVectorFromMoonCenter } from "./gravity";
import { LM5_RCS_PROP_INITIAL_KG } from "./massProperties";
import { clamp, quatFromBasisEnu, vecCross, vecNormalize, vecSub } from "./vecMath";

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

function finiteNonNeg(value: number): number {
  return Number.isFinite(value) && value > 0 ? value : 0;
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

/** Build an upright Tranquility Base attitude facing West (`+X = West`, `+Y = South`, `+Z = Up`). */
export function buildTranquilitySurfaceAttitude(posEnuM: Vec3): Quat {
  const rVec = getRadialVectorFromMoonCenter(posEnuM);
  const uR = vecNormalize(rVec, [0, 0, 1]);
  const uSouth: Vec3 = [0, -1, 0];
  const uWest = vecNormalize(vecCross(uSouth, uR), [-1, 0, 0]);
  const uPort = vecNormalize(vecCross(uR, uWest), uSouth);
  return quatFromBasisEnu(uWest, uPort, uR);
}
