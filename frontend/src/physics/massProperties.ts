/**
 * Component-based Apollo 11 Lunar Module (LM-5 Eagle) mass properties,
 * 4-tank Descent Stage propellant model, 3D CG shift, exact full 3x3 inertia tensor
 * (via parallel-axis theorem), and 2-axis damped propellant slosh pendulum.
 *
 * Coordinate Convention (LM Structural Body Frame):
 * - `+X`: Forward (windows / LPD)
 * - `+Y`: Left / Port (Commander side)
 * - `+Z`: Up / DPS Thrust Axis
 *
 * Inertia Tensor Sign Convention:
 * - Diagonal: `Ixx = sum(Ixx_i + m_i * (dy^2 + dz^2))`, etc.
 * - Off-diagonal tensor entries: `Ixy = sum(Ixy_i - m_i * dx * dy)`, etc.
 *   so the symmetric 3x3 matrix is `[Ixx, Ixy, Ixz; Ixy, Iyy, Iyz; Ixz, Iyz, Izz]`.
 */

import {
  ZERO_VEC3,
  type MassProperties,
  type Mat3,
  type PropellantTankState,
  type Vec3,
} from "../contracts";
import { buildInertiaMatrix, clamp, invertMat3 } from "./vecMath";

/** LM-5 Eagle constant dry + ascent stage wet mass (excluding consumable DPS & RCS prop, kg). */
export const LM5_DRY_PLUS_ASCENT_KG = 6_608;

/** LM-5 Eagle initial usable DPS propellant at PDI (kg): 3,154 fuel + 5,046 oxidizer (O/F = 1.60). */
export const LM5_DPS_FUEL_INITIAL_KG = 3_154;
export const LM5_DPS_OXIDIZER_INITIAL_KG = 5_046;
export const LM5_DPS_PROP_INITIAL_KG = LM5_DPS_FUEL_INITIAL_KG + LM5_DPS_OXIDIZER_INITIAL_KG;

/** Oxidizer-to-Fuel mixture ratio of the TRW LMDE (Aerozine-50 / N2O4). */
export const LM5_DPS_OF_RATIO = LM5_DPS_OXIDIZER_INITIAL_KG / LM5_DPS_FUEL_INITIAL_KG;

/** LM-5 Eagle initial usable RCS propellant across Systems A & B at PDI (kg). */
export const LM5_RCS_PROP_INITIAL_KG = 287;

/** Nominal total LM-5 Eagle mass at PDI (kg): 6,608 + 8,200 + 287 = 15,095 kg. */
export const LM5_PDI_TOTAL_MASS_KG =
  LM5_DRY_PLUS_ASCENT_KG + LM5_DPS_PROP_INITIAL_KG + LM5_RCS_PROP_INITIAL_KG;

/** Nominal lunar surface gravity for hover-seconds remaining estimate (m / s^2). */
const LUNAR_SURFACE_G_MPS2 = 1.622;

/** DPS propellant low-level sensor threshold (~5.5% / ~60 s hover remaining, kg). */
export const DPS_LOW_LEVEL_KG = 450;

/** 2-axis propellant slosh pendulum dynamic state in LM Body frame. */
export interface SloshState {
  /** Pendulum deflection `[thetaX, thetaY]` (rad; thetaX swings in Y-Z plane, thetaY in X-Z plane). */
  angleRad: readonly [number, number];
  /** Pendulum angular rate `[thetaDotX, thetaDotY]` (rad / s). */
  rateRadPerSec: readonly [number, number];
}

/** Time derivative of the 2-axis propellant slosh pendulum state. */
export interface SloshDerivative {
  angleDotRadPerSec: readonly [number, number];
  rateDotRadPerSec2: readonly [number, number];
}

interface RigidComponent {
  readonly massKg: number;
  readonly posBodyM: Vec3;
  /** Local principal moments `[Ixx, Iyy, Izz]` about the component's own CG (kg*m^2). */
  readonly localInertiaDiag: Vec3;
}

/**
 * Fixed structural & ascent-stage components of LM-5 Eagle (total = 6,608 kg).
 * Slight lateral/forward offsets of the Ascent cabin, RR antenna, and offset Ascent
 * Fuel/Oxidizer tanks produce an authentic ~2–4 cm lateral CG shift as DPS propellant burns.
 */
const FIXED_COMPONENTS: readonly RigidComponent[] = [
  // Descent Stage octagon chassis, thermal blankets, plumbing & avionics (1,724 kg)
  { massKg: 1_724, posBodyM: [0.0, 0.0, -0.75], localInertiaDiag: [2_350, 2_350, 3_850] },
  // TRW LMDE Descent Engine, gimbal ring & nozzle bell (179 kg)
  { massKg: 179, posBodyM: [0.0, 0.0, -1.65], localInertiaDiag: [48, 48, 35] },
  // 4 deployed landing gear leg assemblies (4 x 57.75 kg = 231 kg; Descent dry sum = 2,134 kg)
  { massKg: 57.75, posBodyM: [2.15, 0.0, -1.45], localInertiaDiag: [55, 110, 95] },
  { massKg: 57.75, posBodyM: [0.0, 2.15, -1.45], localInertiaDiag: [110, 55, 95] },
  { massKg: 57.75, posBodyM: [-2.15, 0.0, -1.45], localInertiaDiag: [55, 110, 95] },
  { massKg: 57.75, posBodyM: [0.0, -2.15, -1.45], localInertiaDiag: [110, 55, 95] },
  // Ascent Stage cabin, dry structure, avionics, ECS & 2 crew (2,085 kg)
  { massKg: 2_085, posBodyM: [0.26, 0.0, 1.5], localInertiaDiag: [2_450, 2_750, 2_900] },
  // Rendezvous Radar dish, S-Band steerable antenna & VHF mast (70 kg)
  { massKg: 70, posBodyM: [0.68, 0.2, 2.65], localInertiaDiag: [12, 12, 10] },
  // Ascent Stage Aerozine-50 Fuel Tank — Port side (892 kg)
  { massKg: 892, posBodyM: [-0.14, 0.78, 1.28], localInertiaDiag: [145, 145, 145] },
  // Ascent Stage N2O4 Oxidizer Tank — Starboard side, closer to centerline (1,427 kg)
  { massKg: 1_427, posBodyM: [-0.14, -0.58, 1.28], localInertiaDiag: [220, 220, 220] },
];

/** 4 RCS propellant tank positions on the Ascent Stage (m). */
const RCS_TANK_POSITIONS: readonly Vec3[] = [
  [0.45, 0.95, 1.35],
  [0.45, -0.95, 1.35],
  [-0.55, 0.95, 1.35],
  [-0.55, -0.95, 1.35],
];

/** Descent tank horizontal radial pocket distance from centerline (m). */
const DPS_TANK_RADIAL_M = 1.26;
/** Descent tank cylinder radius (m) for local fluid inertia approximation. */
const DPS_TANK_RADIUS_M = 0.63;
/** Descent tank full liquid height (m). */
const DPS_TANK_FULL_HEIGHT_M = 1.4;
/** Descent tank bottom Z coordinate in LM body frame (m). */
const DPS_TANK_BOTTOM_Z_M = -1.35;

/** Compute local principal inertia of a vertical cylindrical fluid column in a DPS tank. */
function computeTankFluidInertia(massKg: number, fillFraction: number): Vec3 {
  if (massKg <= 1e-6) return ZERO_VEC3;
  const h = Math.max(0.05, DPS_TANK_FULL_HEIGHT_M * clamp(fillFraction, 0, 1));
  const r2 = DPS_TANK_RADIUS_M * DPS_TANK_RADIUS_M;
  const iSide = (massKg * (3 * r2 + h * h)) / 12;
  const iAxis = 0.5 * massKg * r2;
  return [iSide, iSide, iAxis];
}

/**
 * Compute composite LM-5 Eagle mass, 3D CG position in LM structural body frame,
 * and full symmetric 3x3 inertia tensor about the instantaneous CG via parallel-axis theorem.
 */
export function computeLmMassProperties(
  dpsFuelKg: number,
  dpsOxidizerKg: number,
  rcsPropellantKg: number,
  cgShiftWithBurn = true
): MassProperties {
  const fuel = Math.max(0, dpsFuelKg);
  const ox = Math.max(0, dpsOxidizerKg);
  const rcs = Math.max(0, rcsPropellantKg);

  if (!cgShiftWithBurn) {
    // Comparative perturbation mode: symmetric fixed CG and zero products of inertia
    const totalMassKg = LM5_DRY_PLUS_ASCENT_KG + fuel + ox + rcs;
    const scale = totalMassKg / LM5_PDI_TOTAL_MASS_KG;
    return {
      dryMassKg: LM5_DRY_PLUS_ASCENT_KG,
      totalMassKg,
      cgBodyM: [0, 0, -0.04],
      inertiaDiagKgM2: [33_200 * scale, 34_100 * scale, 27_400 * scale],
      inertiaProductsKgM2: [0, 0, 0],
    };
  }

  const fuelFill = clamp(fuel / LM5_DPS_FUEL_INITIAL_KG, 0, 1);
  const oxFill = clamp(ox / LM5_DPS_OXIDIZER_INITIAL_KG, 0, 1);

  // Liquid center of mass drops inside each tank as propellant drains
  const fuelLiquidZ = DPS_TANK_BOTTOM_Z_M + 0.5 * DPS_TANK_FULL_HEIGHT_M * fuelFill;
  const oxLiquidZ = DPS_TANK_BOTTOM_Z_M + 0.5 * DPS_TANK_FULL_HEIGHT_M * oxFill;

  const perFuelTankMass = 0.5 * fuel;
  const perOxTankMass = 0.5 * ox;
  const perRcsTankMass = 0.25 * rcs;

  const fuelTankLocalI = computeTankFluidInertia(perFuelTankMass, fuelFill);
  const oxTankLocalI = computeTankFluidInertia(perOxTankMass, oxFill);
  const rcsTankLocalI: Vec3 = [0.04 * perRcsTankMass, 0.04 * perRcsTankMass, 0.04 * perRcsTankMass];

  // Dynamic propellant components (4 Descent Stage tanks + 4 Ascent RCS tanks)
  const dynamicComponents: readonly RigidComponent[] = [
    // Descent Fuel Tanks (+X and -X cruciform bays)
    {
      massKg: perFuelTankMass,
      posBodyM: [DPS_TANK_RADIAL_M, 0, fuelLiquidZ],
      localInertiaDiag: fuelTankLocalI,
    },
    {
      massKg: perFuelTankMass,
      posBodyM: [-DPS_TANK_RADIAL_M, 0, fuelLiquidZ],
      localInertiaDiag: fuelTankLocalI,
    },
    // Descent Oxidizer Tanks (+Y and -Y cruciform bays)
    {
      massKg: perOxTankMass,
      posBodyM: [0, DPS_TANK_RADIAL_M, oxLiquidZ],
      localInertiaDiag: oxTankLocalI,
    },
    {
      massKg: perOxTankMass,
      posBodyM: [0, -DPS_TANK_RADIAL_M, oxLiquidZ],
      localInertiaDiag: oxTankLocalI,
    },
    // Ascent RCS propellant tanks
    { massKg: perRcsTankMass, posBodyM: RCS_TANK_POSITIONS[0], localInertiaDiag: rcsTankLocalI },
    { massKg: perRcsTankMass, posBodyM: RCS_TANK_POSITIONS[1], localInertiaDiag: rcsTankLocalI },
    { massKg: perRcsTankMass, posBodyM: RCS_TANK_POSITIONS[2], localInertiaDiag: rcsTankLocalI },
    { massKg: perRcsTankMass, posBodyM: RCS_TANK_POSITIONS[3], localInertiaDiag: rcsTankLocalI },
  ];

  // Pass 1: Total mass and center of mass
  let totalMass = 0;
  let mx = 0;
  let my = 0;
  let mz = 0;

  for (let i = 0; i < FIXED_COMPONENTS.length; i++) {
    const c = FIXED_COMPONENTS[i];
    totalMass += c.massKg;
    mx += c.massKg * c.posBodyM[0];
    my += c.massKg * c.posBodyM[1];
    mz += c.massKg * c.posBodyM[2];
  }
  for (let i = 0; i < dynamicComponents.length; i++) {
    const c = dynamicComponents[i];
    totalMass += c.massKg;
    mx += c.massKg * c.posBodyM[0];
    my += c.massKg * c.posBodyM[1];
    mz += c.massKg * c.posBodyM[2];
  }

  const invM = 1 / Math.max(totalMass, 1);
  const cgX = mx * invM;
  const cgY = my * invM;
  const cgZ = mz * invM;

  // Pass 2: Full 3x3 inertia tensor about instantaneous CG via parallel-axis theorem
  let ixx = 0;
  let iyy = 0;
  let izz = 0;
  let ixy = 0;
  let ixz = 0;
  let iyz = 0;

  const accumulate = (c: RigidComponent): void => {
    const m = c.massKg;
    if (m <= 0) return;
    const dx = c.posBodyM[0] - cgX;
    const dy = c.posBodyM[1] - cgY;
    const dz = c.posBodyM[2] - cgZ;

    ixx += c.localInertiaDiag[0] + m * (dy * dy + dz * dz);
    iyy += c.localInertiaDiag[1] + m * (dx * dx + dz * dz);
    izz += c.localInertiaDiag[2] + m * (dx * dx + dy * dy);

    // Off-diagonal inertia tensor elements: I_ab = -sum(m * da * db)
    ixy -= m * dx * dy;
    ixz -= m * dx * dz;
    iyz -= m * dy * dz;
  };

  for (let i = 0; i < FIXED_COMPONENTS.length; i++) {
    accumulate(FIXED_COMPONENTS[i]);
  }
  for (let i = 0; i < dynamicComponents.length; i++) {
    accumulate(dynamicComponents[i]);
  }

  return {
    dryMassKg: LM5_DRY_PLUS_ASCENT_KG,
    totalMassKg: totalMass,
    cgBodyM: [cgX, cgY, cgZ],
    inertiaDiagKgM2: [ixx, iyy, izz],
    inertiaProductsKgM2: [ixy, ixz, iyz],
  };
}

/** Build full 3x3 inertia matrix `I` and its exact inverse `I^-1` from `MassProperties`. */
export function buildInertiaAndInverse(mass: MassProperties): { inertia: Mat3; invInertia: Mat3 } {
  const inertia = buildInertiaMatrix(mass.inertiaDiagKgM2, mass.inertiaProductsKgM2);
  const invInertia = invertMat3(inertia);
  return { inertia, invInertia };
}

/** Effective sloshing propellant mass (kg) as a function of total remaining DPS propellant. */
export function computeSloshMassKg(dpsPropTotalKg: number): number {
  const fill = clamp(dpsPropTotalKg / LM5_DPS_PROP_INITIAL_KG, 0, 1);
  if (fill <= 0.01) return 0;
  // Peaks mid-burn when tanks have ample free surface, smaller when nearly full or empty
  return dpsPropTotalKg * 0.36 * (1 - 0.72 * fill);
}

const SLOSH_PENDULUM_LENGTH_M = 0.52;
const SLOSH_DAMPING_RATIO = 0.12;
const SLOSH_MAX_ANGLE_RAD = 0.35; // +-20 deg baffle/wall limit

/**
 * Compute time derivative of the 2-axis damped propellant slosh pendulum excited by
 * lateral specific force and angular acceleration in LM Body frame.
 */
export function computeSloshDerivative(
  slosh: SloshState,
  dpsPropTotalKg: number,
  cgBodyM: Vec3,
  specificAccelBodyMps2: Vec3,
  angularAccelBodyRadPerSec2: Vec3,
  enabled: boolean
): SloshDerivative {
  if (!enabled || dpsPropTotalKg <= 20) {
    // Exponentially relax slosh state back to zero when disabled or tanks empty
    return {
      angleDotRadPerSec: [-2.0 * slosh.angleRad[0], -2.0 * slosh.angleRad[1]],
      rateDotRadPerSec2: [-4.0 * slosh.rateRadPerSec[0], -4.0 * slosh.rateRadPerSec[1]],
    };
  }

  const axialAccel = Math.max(specificAccelBodyMps2[2], 0.35);
  const omegaN = Math.sqrt(axialAccel / SLOSH_PENDULUM_LENGTH_M);
  const omegaNSq = omegaN * omegaN;
  const twoZetaOmega = 2 * SLOSH_DAMPING_RATIO * omegaN;

  // Vertical lever arm from vehicle CG to DPS tank centroid (tankZ - cgZ < 0 since tanks sit below CG)
  const tankZ = -0.95;
  const leverZ = tankZ - cgBodyM[2];
  // Effective inertia-coupling ratio (L - leverZ) / L > 0: positive body angular acceleration drives
  // the lower-mounted fluid bob in the lagging negative direction
  const angCoupling = (SLOSH_PENDULUM_LENGTH_M - leverZ) / SLOSH_PENDULUM_LENGTH_M;

  const [tx, ty] = slosh.angleRad;
  const [vx, vy] = slosh.rateRadPerSec;

  // thetaX: lateral slosh in Y-Z plane (excited by +Y accel & roll angular accel)
  let axDot =
    -omegaNSq * tx -
    twoZetaOmega * vx -
    specificAccelBodyMps2[1] / SLOSH_PENDULUM_LENGTH_M -
    angCoupling * angularAccelBodyRadPerSec2[0];

  // thetaY: lateral slosh in X-Z plane (excited by +X accel & pitch angular accel)
  let ayDot =
    -omegaNSq * ty -
    twoZetaOmega * vy +
    specificAccelBodyMps2[0] / SLOSH_PENDULUM_LENGTH_M -
    angCoupling * angularAccelBodyRadPerSec2[1];

  // Soft tank-wall stop restoring stiffness beyond +-20 deg
  if (Math.abs(tx) > SLOSH_MAX_ANGLE_RAD) {
    axDot -= 40 * (tx - Math.sign(tx) * SLOSH_MAX_ANGLE_RAD) + 8 * vx;
  }
  if (Math.abs(ty) > SLOSH_MAX_ANGLE_RAD) {
    ayDot -= 40 * (ty - Math.sign(ty) * SLOSH_MAX_ANGLE_RAD) + 8 * vy;
  }

  return {
    angleDotRadPerSec: [vx, vy],
    rateDotRadPerSec2: [clamp(axDot, -25, 25), clamp(ayDot, -25, 25)],
  };
}

/**
 * Compute propellant slosh disturbance/restoring torque exerted ON the LM body (N*m),
 * using the signed vertical lever arm `-leverZ = cgBodyM[2] - tankZ` from the tank
 * centroid to the instantaneous vehicle CG.
 */
export function computeSloshTorqueBody(
  slosh: SloshState,
  dpsPropTotalKg: number,
  cgBodyM: Vec3,
  specificAccelBodyMps2: Vec3,
  enabled: boolean
): Vec3 {
  if (!enabled || dpsPropTotalKg <= 20) {
    return ZERO_VEC3;
  }

  const mSlosh = computeSloshMassKg(dpsPropTotalKg);
  const axialAccel = Math.max(specificAccelBodyMps2[2], 0.35);
  const omegaN = Math.sqrt(axialAccel / SLOSH_PENDULUM_LENGTH_M);

  const tankZ = -0.95;
  const signedLeverArm = cgBodyM[2] - tankZ; // -leverZ (> 0 when CG sits above DPS tanks)

  const [tx, ty] = slosh.angleRad;
  const [vx, vy] = slosh.rateRadPerSec;

  const kTorque = mSlosh * axialAccel * signedLeverArm;
  const cTorque =
    2 * SLOSH_DAMPING_RATIO * omegaN * mSlosh * SLOSH_PENDULUM_LENGTH_M * signedLeverArm;

  // Bounded realistic torque on the vehicle from shifted liquid mass & baffle damping
  const tauX = clamp(kTorque * Math.sin(tx) + cTorque * vx, -1_200, 1_200);
  const tauY = clamp(kTorque * Math.sin(ty) + cTorque * vy, -1_200, 1_200);
  return [tauX, tauY, 0];
}

/** Build a `PropellantTankState` snapshot from current tank quantities and DPS flow rate. */
export function buildPropellantTankState(
  dpsFuelKg: number,
  dpsOxidizerKg: number,
  rcsPropellantKg: number,
  slosh: SloshState,
  totalMassKg: number,
  dpsMassFlowKgPerSec: number,
  dpsIspSec: number
): PropellantTankState {
  const fuel = Math.max(0, dpsFuelKg);
  const ox = Math.max(0, dpsOxidizerKg);
  const totalDps = fuel + ox;
  const pct = clamp((totalDps / LM5_DPS_PROP_INITIAL_KG) * 100, 0, 100);

  // Estimate remaining hover seconds: use actual flow if burning, else lunar hover flow
  const hoverThrustN = totalMassKg * LUNAR_SURFACE_G_MPS2;
  const hoverFlowKgPerSec = hoverThrustN / (Math.max(dpsIspSec, 305) * 9.80665);
  const effectiveFlow = dpsMassFlowKgPerSec > 0.5 ? dpsMassFlowKgPerSec : hoverFlowKgPerSec;
  const hoverSecondsRemaining = effectiveFlow > 1e-4 ? totalDps / effectiveFlow : 0;

  return {
    dpsFuelKg: fuel,
    dpsOxidizerKg: ox,
    dpsPropellantTotalKg: totalDps,
    dpsPropellantInitialKg: LM5_DPS_PROP_INITIAL_KG,
    dpsPropellantPct: pct,
    hoverSecondsRemaining,
    rcsPropellantKg: Math.max(0, rcsPropellantKg),
    rcsPropellantInitialKg: LM5_RCS_PROP_INITIAL_KG,
    sloshAngleRad: [slosh.angleRad[0], slosh.angleRad[1]],
    lowLevelLight: totalDps <= DPS_LOW_LEVEL_KG || hoverSecondsRemaining <= 60,
  };
}
