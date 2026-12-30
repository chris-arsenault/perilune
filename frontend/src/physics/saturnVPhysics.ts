/**
 * Integrated 6-DOF Apollo 11 Saturn V (SA-506) rigid-body launch physics engine.
 *
 * Architecture:
 * - 100% pure float64 TypeScript with zero React or DOM dependencies.
 * - Spherical Earth gravity (`EARTH_BODY`: central + J2 oblateness + rotating-Earth
 *   Coriolis & centrifugal in `EARTH_KSC_ENU`, respecting `PerturbationConfig`).
 * - Authentic US-76 multi-layer atmosphere, Cape Canaveral jet-stream wind, transonic
 *   drag/normal-force/CP aerodynamics, and explicit instrumentation asymmetry torque.
 * - Ambient-pressure choked-nozzle propulsion across S-IC (5x F-1), S-II (5x J-2),
 *   and S-IVB (1x J-2) with exact mass-flow conservation and dynamic 3-stage mass/CG/inertia.
 * - Ballistic spent-stage & jettison separation tracking (`CompanionBodyState[]`).
 * - Closed-loop IMU specific-force PIPA quantization (`AGC_PIPA_PULSE_MPS = 0.0585`)
 *   and 3-axis CDU gimbal angles relative to the 72 deg launch REFSMMAT.
 *
 * Coordinate & Sign Conventions (strict SI units):
 * - Reference frame `EARTH_KSC_ENU`: Origin `(0, 0, 0)` at KSC LC-39A surface,
 *   Earth center at `[0, 0, -EARTH_RADIUS]`. Spherical altitude is `||r_earth|| - EARTH_RADIUS`.
 * - Saturn V Body frame (`body`, origin at S-IC engine gimbal plane `Z = 0`):
 *   - `+Z`: rocket centerline toward nose (main thrust pushes along `+Z`)
 *   - `+X`: downrange/forward after roll program (`X x Y = Z`)
 *   - `+Y`: port/left
 * - TVC gimbal & roll torque sign conventions:
 *   - `gimbalPitchRad > 0`: positive pitch torque about `+Y` (pitches nose `+Z` downrange toward `+X`)
 *   - `gimbalYawRad > 0`: positive yaw torque about `+X` (yaws nose `+Z` starboard toward `-Y`)
 *   - `rollTorqueCmd > 0`: positive roll torque about `+Z` (CCW about nose)
 */

import {
  APOLLO11_LAUNCH_AZIMUTH_DEG,
  APOLLO_STACK_ORBIT_PAYLOAD_MASS_KG,
  DEFAULT_PERTURBATIONS,
  DEG_TO_RAD,
  EARTH_RADIUS,
  IDENTITY_QUAT,
  RAD_TO_DEG,
  SATURN_V_GEOMETRY,
  SATURN_V_INTERSTAGE_MASS_KG,
  SATURN_V_LES_MASS_KG,
  SATURN_V_STAGES,
  STANDARD_G0,
  ZERO_VEC3,
  type AeroTelemetry,
  type AtmosphereSample,
  type CompanionBodyState,
  type DpsState,
  type ImuState,
  type LandingRadarState,
  type LaunchScenarioPreset,
  type LaunchVehicleTelemetry,
  type MassProperties,
  type Mat3,
  type PerturbationConfig,
  type PropellantTankState,
  type Quat,
  type SaturnVStageIndex,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import {
  evaluateAeroAsymmetryTorqueBodyNm,
  evaluateLaunchWindEnuMps,
  evaluateSaturnVCd,
  evaluateSaturnVCnAlpha,
  evaluateSaturnVCpBodyZM,
  evaluateUs76Atmosphere,
  SATURN_V_REF_AREA_M2,
  SEA_LEVEL_PRESSURE_PA,
} from "./atmosphere";
import {
  computeEarthGravityEnu,
  decomposeSurfaceVelocity,
  EARTH_KSC_GRAVITY_FRAME,
  getEarthAltitudeM,
  getEarthDownrangeM,
  getEarthLocalUpUnitEnu,
} from "./gravity";
import {
  rk4StepBallisticBody,
  rk4StepRigid6Dof,
  type Rigid6DofDerivative,
  type Rigid6DofState,
} from "./integrator";
import { createInitialImuState, stepImu } from "./sensors";
import {
  buildInertiaMatrix,
  clamp,
  eulerAngularAccel,
  invertMat3,
  quatDerivative,
  quatFromBasisEnu,
  quatInvRotateVec,
  quatNormalize,
  quatRotateVec,
  quatToEulerZYX,
  vecAdd,
  vecAddScaled,
  vecDot,
  vecNeg,
  vecNorm,
  vecScale,
  vecSub,
} from "./vecMath";

// ---------------------------------------------------------------------------
// Public Contracts & Constants
// ---------------------------------------------------------------------------

/** Actuator & staging discrete commands supplied to `SaturnVPhysicsEngine.step()`. */
export interface SaturnVActuatorCommand {
  readonly enginesIgnited: boolean;
  /** Throttle fraction in `[0, 1]` (F-1 / J-2 full thrust 1.0 or cutoff 0). */
  readonly throttleCmd: number;
  /** Inboard center engine cutoff discrete: IECO (S-IC) / CECO (S-II). */
  readonly centerEngineCutoff: boolean;
  /** Active stage command (monotonic: 1=S-IC, 2=S-II, 3=S-IVB, 4=Orbit). */
  readonly commandedStage: SaturnVStageIndex;
  /** Command separation of the 5,200 kg S-IC/S-II interstage skirt. */
  readonly jettisonInterstage: boolean;
  /** Command jettison of the 4,170 kg Launch Escape System tower. */
  readonly jettisonLes: boolean;
  /** Outboard TVC pitch gimbal deflection (`+/- gimbalMaxRad`, positive pitches nose `+Z` -> `+X`). */
  readonly gimbalPitchRad: number;
  /** Outboard TVC yaw gimbal deflection (`+/- gimbalMaxRad`, positive yaws nose `+Z` -> `-Y`). */
  readonly gimbalYawRad: number;
  /** Normalized roll torque command in `[-1, +1]` (outboard differential F-1/J-2 or S-IVB APS roll). */
  readonly rollTorqueCmd: number;
}

/** Default quiescent Saturn V actuator command on the pad prior to ignition. */
export const IDLE_SATURN_V_ACTUATOR_COMMAND: SaturnVActuatorCommand = {
  enginesIgnited: false,
  throttleCmd: 0,
  centerEngineCutoff: false,
  commandedStage: 1,
  jettisonInterstage: false,
  jettisonLes: false,
  gimbalPitchRad: 0,
  gimbalYawRad: 0,
  rollTorqueCmd: 0,
};

/** Explicit initial condition for Saturn V launch presets or deterministic tests. */
export interface SaturnVInitialCondition {
  readonly missionTimeSec: number;
  readonly getSec: number;
  readonly positionEnuM: Vec3;
  readonly velocityEnuMps: Vec3;
  readonly attitude: Quat;
  readonly angularVelocityBodyRadPerSec: Vec3;
  readonly activeStage: SaturnVStageIndex;
  readonly s1cPropKg: number;
  readonly s2PropKg: number;
  readonly s4bPropKg: number;
  readonly interstageAttached: boolean;
  readonly lesAttached: boolean;
  readonly holdDownReleased: boolean;
  readonly towerCleared: boolean;
  readonly enginesIgnited: boolean;
  readonly centerEngineCutoff: boolean;
}

/** Combined telemetry & sensor output returned from `SaturnVPhysicsEngine.step()`. */
export interface SaturnVStepResult {
  readonly state: VehicleState6Dof;
  readonly launch: LaunchVehicleTelemetry;
  readonly companionBodies: readonly CompanionBodyState[];
  readonly pipaDeltaPulses: Vec3;
}

/** Nominal 72 deg launch azimuth unit vectors at KSC LC-39A in `EARTH_KSC_ENU`. */
const LAUNCH_AZ_RAD = APOLLO11_LAUNCH_AZIMUTH_DEG * DEG_TO_RAD;
const LAUNCH_DOWNRANGE_UNIT_ENU: Vec3 = [Math.sin(LAUNCH_AZ_RAD), Math.cos(LAUNCH_AZ_RAD), 0];
const LAUNCH_PORT_UNIT_ENU: Vec3 = [-Math.cos(LAUNCH_AZ_RAD), Math.sin(LAUNCH_AZ_RAD), 0];

/**
 * Transpose of the KSC Launch REFSMMAT (`X_ref` = 72 deg downrange, `Y_ref` = port, `Z_ref` = Up).
 * Aligning `Y_ref` with the pitchover axis keeps the entire 0 -> 90 deg pitchover on the
 * IMU inner gimbal with zero risk of middle-gimbal lock.
 */
export const LAUNCH_REFSMMAT_TRANSPOSE: Mat3 = [
  LAUNCH_DOWNRANGE_UNIT_ENU[0],
  LAUNCH_DOWNRANGE_UNIT_ENU[1],
  0,
  LAUNCH_PORT_UNIT_ENU[0],
  LAUNCH_PORT_UNIT_ENU[1],
  0,
  0,
  0,
  1,
];

/** Powered-off empty Landing Radar placeholder for the Earth Launch stage. */
const EMPTY_LAUNCH_RADAR: LandingRadarState = {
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

/** S-IVB Auxiliary Propulsion System (APS) roll authority torque (N*m). */
const S4B_APS_ROLL_TORQUE_NM = 12_000;

/** Initial S-IVB APS hypergolic propellant mass (kg). */
const S4B_APS_PROP_INITIAL_KG = 135;

/** Retro-motor separation delta-V imparted to spent stages along `-Z` body (m / s). */
const STAGE_SEPARATION_RETRO_MPS = -3.0;

/** Powered LES jettison tower pull-away delta-V in body frame `[+X, +Y, +Z]` (m / s). */
const LES_JETTISON_IMPULSE_BODY_MPS: Vec3 = [2.5, 0, 12.0];

// ---------------------------------------------------------------------------
// Dynamic 3-Stage Mass, CG & 3x3 Inertia Tensor
// ---------------------------------------------------------------------------

interface CylinderComponent {
  readonly massKg: number;
  readonly zCgM: number;
  readonly radiusM: number;
  readonly lengthM: number;
  readonly isHollowShell: boolean;
}

/**
 * Compute composite SA-506 Saturn V mass, CG (`cgBodyM`), and full 3x3 inertia tensor
 * across all currently attached stages, interstage, payload stack, and LES tower.
 */
export function computeSaturnVMassProperties(
  activeStage: SaturnVStageIndex,
  s1cPropKg: number,
  s2PropKg: number,
  s4bPropKg: number,
  interstageAttached: boolean,
  lesAttached: boolean,
  cgShiftWithBurn: boolean
): MassProperties {
  const s1Spec = SATURN_V_STAGES[0];
  const s2Spec = SATURN_V_STAGES[1];
  const s3Spec = SATURN_V_STAGES[2];

  const components: CylinderComponent[] = [];
  let activeStagePropKg = 0;

  // Stage 1: S-IC structure + LOX/RP-1 propellant
  if (activeStage === 1) {
    const prop1 = clamp(s1cPropKg, 0, s1Spec.propellantMassKg);
    activeStagePropKg = prop1;
    const f1 = cgShiftWithBurn ? prop1 / s1Spec.propellantMassKg : 0.5;
    components.push({
      massKg: s1Spec.dryMassKg,
      zCgM: 16.5,
      radiusM: SATURN_V_GEOMETRY.s1c.radiusM,
      lengthM: SATURN_V_GEOMETRY.s1c.zTopM - SATURN_V_GEOMETRY.s1c.zBaseM,
      isHollowShell: true,
    });
    if (prop1 > 0) {
      components.push({
        massKg: prop1,
        zCgM: 15.1 + 8.9 * f1,
        radiusM: 4.85,
        lengthM: Math.max(2.0, 33.0 * Math.max(f1, 0.05)),
        isHollowShell: false,
      });
    }
  }

  // S-IC / S-II Interstage skirt (5,200 kg)
  if (interstageAttached && activeStage <= 2) {
    components.push({
      massKg: SATURN_V_INTERSTAGE_MASS_KG,
      zCgM: 0.5 * (SATURN_V_GEOMETRY.interstage.zBaseM + SATURN_V_GEOMETRY.interstage.zTopM),
      radiusM: SATURN_V_GEOMETRY.interstage.radiusM,
      lengthM: SATURN_V_GEOMETRY.interstage.zTopM - SATURN_V_GEOMETRY.interstage.zBaseM,
      isHollowShell: true,
    });
  }

  // Stage 2: S-II structure + LOX/LH2 propellant
  if (activeStage <= 2) {
    const prop2 = clamp(s2PropKg, 0, s2Spec.propellantMassKg);
    if (activeStage === 2) activeStagePropKg = prop2;
    const f2 = activeStage === 2 && !cgShiftWithBurn ? 0.5 : prop2 / s2Spec.propellantMassKg;
    components.push({
      massKg: s2Spec.dryMassKg,
      zCgM: 55.0,
      radiusM: SATURN_V_GEOMETRY.s2.radiusM,
      lengthM: SATURN_V_GEOMETRY.s2.zTopM - SATURN_V_GEOMETRY.s2.zBaseM,
      isHollowShell: true,
    });
    if (prop2 > 0) {
      components.push({
        massKg: prop2,
        zCgM: 50.5 + 5.0 * f2,
        radiusM: 4.85,
        lengthM: Math.max(1.5, 15.5 * Math.max(f2, 0.05)),
        isHollowShell: false,
      });
    }
  }

  // Stage 3: S-IVB + Instrument Unit structure + LOX/LH2 propellant (remains mated in Stage 4 orbit)
  const prop3 = clamp(s4bPropKg, 0, s3Spec.propellantMassKg);
  if (activeStage >= 3) activeStagePropKg = prop3;
  const f3 = activeStage >= 3 && !cgShiftWithBurn ? 0.5 : prop3 / s3Spec.propellantMassKg;
  components.push({
    massKg: s3Spec.dryMassKg,
    zCgM: 75.5,
    radiusM: SATURN_V_GEOMETRY.s4b.radiusM,
    lengthM: SATURN_V_GEOMETRY.s4b.zTopM - SATURN_V_GEOMETRY.s4b.zBaseM,
    isHollowShell: true,
  });
  if (prop3 > 0) {
    components.push({
      massKg: prop3,
      zCgM: 70.0 + 4.5 * f3,
      radiusM: 3.15,
      lengthM: Math.max(1.2, 13.5 * Math.max(f3, 0.05)),
      isHollowShell: false,
    });
  }

  // Apollo spacecraft payload stack: SLA + LM-5 Eagle + CSM-107 Columbia (45,530 kg)
  components.push({
    massKg: APOLLO_STACK_ORBIT_PAYLOAD_MASS_KG,
    zCgM: 94.4,
    radiusM: 2.35,
    lengthM: SATURN_V_GEOMETRY.csm.zTopM - SATURN_V_GEOMETRY.sla.zBaseM,
    isHollowShell: false,
  });

  // Launch Escape System tower (4,170 kg)
  if (lesAttached) {
    components.push({
      massKg: SATURN_V_LES_MASS_KG,
      zCgM: 105.0,
      radiusM: 0.65,
      lengthM: SATURN_V_GEOMETRY.les.zTopM - SATURN_V_GEOMETRY.les.zBaseM,
      isHollowShell: false,
    });
  }

  // Composite mass and CG along +Z centerline
  let totalMassKg = 0;
  let momentZ = 0;
  for (const c of components) {
    totalMassKg += c.massKg;
    momentZ += c.massKg * c.zCgM;
  }
  const zCgM = totalMassKg > 0 ? momentZ / totalMassKg : 50;

  // Parallel-axis theorem for principal moments of inertia about composite CG
  let ixx = 0;
  let izz = 0;
  for (const c of components) {
    const r2 = c.radiusM * c.radiusM;
    const l2 = c.lengthM * c.lengthM;
    const dz = c.zCgM - zCgM;
    const localIzz = c.isHollowShell ? c.massKg * r2 : 0.5 * c.massKg * r2;
    const localIxx = c.isHollowShell
      ? c.massKg * (0.5 * r2 + l2 / 12)
      : c.massKg * (0.25 * r2 + l2 / 12);
    izz += localIzz;
    ixx += localIxx + c.massKg * dz * dz;
  }

  const dryMassKg = Math.max(0, totalMassKg - activeStagePropKg);

  return {
    dryMassKg,
    totalMassKg,
    cgBodyM: [0, 0, zCgM],
    inertiaDiagKgM2: [Math.max(ixx, 1e3), Math.max(ixx, 1e3), Math.max(izz, 1e3)],
    inertiaProductsKgM2: ZERO_VEC3,
  };
}

/** Return the active propulsion gimbal plane Z coordinate in Saturn V body frame (m). */
function getActiveGimbalPlaneZM(activeStage: SaturnVStageIndex): number {
  if (activeStage === 1) return SATURN_V_GEOMETRY.s1c.engineGimbalPlaneZM;
  if (activeStage === 2) return SATURN_V_GEOMETRY.s2.zBaseM;
  return SATURN_V_GEOMETRY.s4b.zBaseM;
}

// ---------------------------------------------------------------------------
// Aerodynamic Evaluation
// ---------------------------------------------------------------------------

interface AeroForceResult {
  readonly forceBodyN: Vec3;
  readonly cpTorqueBodyNm: Vec3;
  readonly asymTorqueBodyNm: Vec3;
  readonly telemetry: AeroTelemetry;
  readonly atmosphere: AtmosphereSample;
}

function evaluateSaturnVAerodynamics(
  posEnu: Vec3,
  velEnu: Vec3,
  attitude: Quat,
  zCgM: number,
  activeStage: SaturnVStageIndex,
  maxQSoFarPa: number
): AeroForceResult {
  const altitudeM = Math.max(0, getEarthAltitudeM(posEnu));
  const atmosphere = evaluateUs76Atmosphere(altitudeM);
  const windEnu = evaluateLaunchWindEnuMps(altitudeM);

  const vAirEnu = vecSub(velEnu, windEnu);
  const vAir = vecNorm(vAirEnu);
  const qPa = 0.5 * atmosphere.densityKgM3 * vAir * vAir;
  const mach = atmosphere.speedOfSoundMps > 1 ? vAir / atmosphere.speedOfSoundMps : 0;
  const maxQPa = Math.max(maxQSoFarPa, qPa);

  const asymTorqueBodyNm = evaluateAeroAsymmetryTorqueBodyNm(qPa, mach, activeStage);

  if (qPa <= 1e-6 || vAir <= 1e-3) {
    return {
      forceBodyN: ZERO_VEC3,
      cpTorqueBodyNm: ZERO_VEC3,
      asymTorqueBodyNm,
      atmosphere,
      telemetry: {
        machNumber: mach,
        dynamicPressurePa: qPa,
        maxQPa,
        angleOfAttackDeg: 0,
        sideslipDeg: 0,
        dragN: 0,
        normalForceN: 0,
        aeroAsymmetryTorqueBodyNm: asymTorqueBodyNm,
        windSpeedEnuMps: windEnu,
      },
    };
  }

  const vAirBody = quatInvRotateVec(attitude, vAirEnu);
  const vx = vAirBody[0];
  const vy = vAirBody[1];
  const vz = vAirBody[2];
  const vLat = Math.hypot(vx, vy);

  // Smooth incidence angle reporting (avoids spurious 90 deg AoA from pad crosswind at zero airspeed)
  const incidenceGate = clamp((vz - 2.0) / 8.0, 0, 1);
  const alphaRad = incidenceGate * Math.atan2(vx, Math.max(Math.abs(vz), 0.1));
  const betaRad = incidenceGate * Math.atan2(vy, Math.max(Math.abs(vz), 0.1));

  const cd = evaluateSaturnVCd(mach, activeStage);
  const cnAlpha = evaluateSaturnVCnAlpha(mach, activeStage);
  const zCpM = evaluateSaturnVCpBodyZM(mach, activeStage);

  const qA = qPa * SATURN_V_REF_AREA_M2;

  // Axial drag opposing centerline air velocity
  const fz = -qA * cd * (vz / vAir);

  // Normal lift & side force opposing transverse air velocity (linear + crossflow drag)
  let fx = 0;
  let fy = 0;
  if (vLat > 1e-9) {
    const sinInc = clamp(vLat / vAir, 0, 1);
    const cosInc = Math.abs(vz) / vAir;
    const cn = cnAlpha * sinInc * cosInc + 1.8 * sinInc * sinInc;
    const fNormal = qA * cn;
    fx = -fNormal * (vx / vLat);
    fy = -fNormal * (vy / vLat);
  }

  const normalForceN = Math.hypot(fx, fy);
  const dragN = Math.max(0, -(fx * vx + fy * vy + fz * vz) / vAir);

  // Aerodynamic CP moment arm relative to CG: r_cp = [0, 0, z_cp - z_cg]
  // r_cp x F_aero = [-(z_cp - z_cg) * fy, (z_cp - z_cg) * fx, 0]
  const dzCp = zCpM - zCgM;
  const cpTorqueBodyNm: Vec3 = [-dzCp * fy, dzCp * fx, 0];

  return {
    forceBodyN: [fx, fy, fz],
    cpTorqueBodyNm,
    asymTorqueBodyNm,
    atmosphere,
    telemetry: {
      machNumber: mach,
      dynamicPressurePa: qPa,
      maxQPa,
      angleOfAttackDeg: alphaRad * RAD_TO_DEG,
      sideslipDeg: betaRad * RAD_TO_DEG,
      dragN,
      normalForceN,
      aeroAsymmetryTorqueBodyNm: asymTorqueBodyNm,
      windSpeedEnuMps: windEnu,
    },
  };
}

// ---------------------------------------------------------------------------
// Spherical Earth Launch Presets (5 Authentic SA-506 Checkpoints)
// ---------------------------------------------------------------------------

function buildCurvedLaunchCondition(params: {
  missionTimeSec: number;
  downrangeM: number;
  altitudeM: number;
  speedMps: number;
  flightPathAngleDeg: number;
  pitchFromVerticalDeg: number;
  activeStage: SaturnVStageIndex;
  s1cPropKg: number;
  s2PropKg: number;
  s4bPropKg: number;
  interstageAttached: boolean;
  lesAttached: boolean;
  enginesIgnited: boolean;
  centerEngineCutoff: boolean;
}): SaturnVInitialCondition {
  const phi = params.downrangeM / EARTH_RADIUS;
  const sinP = Math.sin(phi);
  const cosP = Math.cos(phi);
  const r = EARTH_RADIUS + params.altitudeM;

  const localUp: Vec3 = [
    LAUNCH_DOWNRANGE_UNIT_ENU[0] * sinP,
    LAUNCH_DOWNRANGE_UNIT_ENU[1] * sinP,
    cosP,
  ];
  const localDownrange: Vec3 = [
    LAUNCH_DOWNRANGE_UNIT_ENU[0] * cosP,
    LAUNCH_DOWNRANGE_UNIT_ENU[1] * cosP,
    -sinP,
  ];

  const fpaRad = params.flightPathAngleDeg * DEG_TO_RAD;
  const vHoriz = params.speedMps * Math.cos(fpaRad);
  const vVert = params.speedMps * Math.sin(fpaRad);
  const velocityEnuMps: Vec3 = [
    vHoriz * localDownrange[0] + vVert * localUp[0],
    vHoriz * localDownrange[1] + vVert * localUp[1],
    vHoriz * localDownrange[2] + vVert * localUp[2],
  ];

  const pitchRad = params.pitchFromVerticalDeg * DEG_TO_RAD;
  const cp = Math.cos(pitchRad);
  const sp = Math.sin(pitchRad);
  const bodyZEnu: Vec3 = [
    cp * localUp[0] + sp * localDownrange[0],
    cp * localUp[1] + sp * localDownrange[1],
    cp * localUp[2] + sp * localDownrange[2],
  ];
  const bodyXEnu: Vec3 = [
    cp * localDownrange[0] - sp * localUp[0],
    cp * localDownrange[1] - sp * localUp[1],
    cp * localDownrange[2] - sp * localUp[2],
  ];
  const attitude = quatFromBasisEnu(bodyXEnu, LAUNCH_PORT_UNIT_ENU, bodyZEnu);

  let positionEnuM: Vec3 = [r * localUp[0], r * localUp[1], r * localUp[2] - EARTH_RADIUS];
  if (params.activeStage === 1) {
    const stage1Mass = computeSaturnVMassProperties(
      1,
      params.s1cPropKg,
      params.s2PropKg,
      params.s4bPropKg,
      params.interstageAttached,
      params.lesAttached,
      DEFAULT_PERTURBATIONS.cgShiftWithBurn
    );
    positionEnuM = vecAddScaled(positionEnuM, bodyZEnu, stage1Mass.cgBodyM[2]);
  }

  return {
    missionTimeSec: params.missionTimeSec,
    getSec: params.missionTimeSec,
    positionEnuM,
    velocityEnuMps,
    attitude,
    angularVelocityBodyRadPerSec: ZERO_VEC3,
    activeStage: params.activeStage,
    s1cPropKg: params.s1cPropKg,
    s2PropKg: params.s2PropKg,
    s4bPropKg: params.s4bPropKg,
    interstageAttached: params.interstageAttached,
    lesAttached: params.lesAttached,
    holdDownReleased: true,
    towerCleared: true,
    enginesIgnited: params.enginesIgnited,
    centerEngineCutoff: params.centerEngineCutoff,
  };
}

/** Construct authentic SA-506 initial 6-DOF conditions for each Saturn V Launch preset. */
export function createSaturnVPresetInitialCondition(
  preset: LaunchScenarioPreset
): SaturnVInitialCondition {
  const s1PropFull = SATURN_V_STAGES[0].propellantMassKg;
  const s2PropFull = SATURN_V_STAGES[1].propellantMassKg;
  const s3PropFull = SATURN_V_STAGES[2].propellantMassKg;

  switch (preset) {
    case "LAUNCH_FULL":
    default: {
      const liftoffMass = computeSaturnVMassProperties(
        1,
        s1PropFull,
        s2PropFull,
        s3PropFull,
        true,
        true,
        DEFAULT_PERTURBATIONS.cgShiftWithBurn
      );
      return {
        missionTimeSec: 0,
        getSec: 0,
        positionEnuM: [0, 0, SATURN_V_GEOMETRY.pad.padDeckZ + liftoffMass.cgBodyM[2]],
        velocityEnuMps: ZERO_VEC3,
        attitude: IDENTITY_QUAT,
        angularVelocityBodyRadPerSec: ZERO_VEC3,
        activeStage: 1,
        s1cPropKg: s1PropFull,
        s2PropKg: s2PropFull,
        s4bPropKg: s3PropFull,
        interstageAttached: true,
        lesAttached: true,
        holdDownReleased: false,
        towerCleared: false,
        enginesIgnited: false,
        centerEngineCutoff: false,
      };
    }

    case "MAX_Q":
      return buildCurvedLaunchCondition({
        missionTimeSec: 68.0,
        downrangeM: 2_800,
        altitudeM: 9_600,
        speedMps: 460,
        flightPathAngleDeg: 55.0,
        pitchFromVerticalDeg: 35.0,
        activeStage: 1,
        s1cPropKg: 1_240_000,
        s2PropKg: s2PropFull,
        s4bPropKg: s3PropFull,
        interstageAttached: true,
        lesAttached: true,
        enginesIgnited: true,
        centerEngineCutoff: false,
      });

    case "STAGING_S1C":
      return buildCurvedLaunchCondition({
        missionTimeSec: 128.0,
        downrangeM: 42_000,
        altitudeM: 39_500,
        speedMps: 1_520,
        flightPathAngleDeg: 30.0,
        pitchFromVerticalDeg: 60.0,
        activeStage: 1,
        s1cPropKg: 440_000,
        s2PropKg: s2PropFull,
        s4bPropKg: s3PropFull,
        interstageAttached: true,
        lesAttached: true,
        enginesIgnited: true,
        centerEngineCutoff: false,
      });

    case "SII_BURN":
      return buildCurvedLaunchCondition({
        missionTimeSec: 185.0,
        downrangeM: 155_000,
        altitudeM: 78_000,
        speedMps: 2_650,
        flightPathAngleDeg: 21.0,
        pitchFromVerticalDeg: 69.0,
        activeStage: 2,
        s1cPropKg: 0,
        s2PropKg: 428_000,
        s4bPropKg: s3PropFull,
        interstageAttached: true,
        lesAttached: true,
        enginesIgnited: true,
        centerEngineCutoff: false,
      });

    case "ORBIT_INSERT":
      // As a flight from the pad arrives here. The injection leaves the S-IVB almost dry, so a
      // rough state would cost the propellant that the flight to the Moon needs.
      return {
        missionTimeSec: 610.0,
        getSec: 610.0,
        positionEnuM: [1_791_272.35, 576_091.32, -90_532.63],
        velocityEnuMps: [6_086.13, 1_757.76, -1_894.753],
        attitude: quatNormalize([0.6936034, -0.0590651, 0.7163252, 0.0479988]),
        angularVelocityBodyRadPerSec: [-0.001564, 0.003308, -0.000262],
        activeStage: 3,
        s1cPropKg: 0,
        s2PropKg: 0,
        s4bPropKg: 93_222,
        interstageAttached: false,
        lesAttached: false,
        holdDownReleased: true,
        towerCleared: true,
        enginesIgnited: true,
        centerEngineCutoff: false,
      };
  }
}

// ---------------------------------------------------------------------------
// Internal Companion Body & Numeric Helpers
// ---------------------------------------------------------------------------

interface TrackedCompanionBody {
  id: string;
  label: string;
  posEnu: Vec3;
  velEnu: Vec3;
  attitude: Quat;
  omegaBody: Vec3;
}

function finiteOrZero(value: number): number {
  return Number.isFinite(value) ? value : 0;
}

// ---------------------------------------------------------------------------
// SaturnVPhysicsEngine
// ---------------------------------------------------------------------------

/**
 * High-fidelity float64 6-DOF Apollo 11 Saturn V (SA-506) rigid-body launch physics engine.
 */
export class SaturnVPhysicsEngine {
  private missionTimeSec = 0;
  private getSec = 0;

  private posEnu: Vec3 = ZERO_VEC3;
  private velEnu: Vec3 = ZERO_VEC3;
  private accelEnu: Vec3 = ZERO_VEC3;
  private attitude: Quat = IDENTITY_QUAT;
  private omegaBody: Vec3 = ZERO_VEC3;

  private activeStage: SaturnVStageIndex = 1;
  private s1cPropKg = SATURN_V_STAGES[0].propellantMassKg;
  private s2PropKg = SATURN_V_STAGES[1].propellantMassKg;
  private s4bPropKg = SATURN_V_STAGES[2].propellantMassKg;
  private interstageAttached = true;
  private lesAttached = true;
  private holdDownReleased = false;
  private towerCleared = false;

  private enginesActive = 0;
  private enginesTotal = 5;
  private enginesIgnited = false;
  private centerEngineCutoff = false;
  private throttleCmd = 0;
  private engineThrustN = 0;
  private engineMassFlowKgPerSec = 0;
  private engineIspSec = 0;
  private gimbalPitchRad = 0;
  private gimbalYawRad = 0;

  private maxQPa = 0;
  private mass!: MassProperties;
  private imu!: ImuState;
  private lastAero!: AeroTelemetry;
  private lastAtmosphere!: AtmosphereSample;
  private companions: TrackedCompanionBody[] = [];
  private perturbations: PerturbationConfig;

  constructor(
    presetOrInit: LaunchScenarioPreset | SaturnVInitialCondition = "LAUNCH_FULL",
    perturbations: Partial<PerturbationConfig> = {}
  ) {
    this.perturbations = { ...DEFAULT_PERTURBATIONS, ...perturbations };
    if (typeof presetOrInit === "string") {
      this.loadPreset(presetOrInit);
    } else {
      this.resetFromInitialCondition(presetOrInit);
    }
  }

  /** Update perturbation configuration switches live without resetting vehicle state. */
  setPerturbations(patch: Partial<PerturbationConfig>): void {
    this.perturbations = { ...this.perturbations, ...patch };
    this.recomputeMass();
  }

  /** Get active perturbation configuration. */
  getPerturbations(): PerturbationConfig {
    return { ...this.perturbations };
  }

  /** Reset simulation to one of the 5 authentic Apollo 11 Saturn V Launch presets. */
  loadPreset(preset: LaunchScenarioPreset): SaturnVStepResult {
    return this.resetFromInitialCondition(createSaturnVPresetInitialCondition(preset));
  }

  /** Reset simulation to an explicit 6-DOF initial condition. */
  resetFromInitialCondition(init: SaturnVInitialCondition): SaturnVStepResult {
    this.missionTimeSec = init.missionTimeSec;
    this.getSec = init.getSec;

    this.posEnu = [...init.positionEnuM] as Vec3;
    this.velEnu = [...init.velocityEnuMps] as Vec3;
    this.accelEnu = ZERO_VEC3;
    this.attitude = quatNormalize(init.attitude);
    this.omegaBody = [...init.angularVelocityBodyRadPerSec] as Vec3;

    this.activeStage = init.activeStage;
    this.s1cPropKg = clamp(init.s1cPropKg, 0, SATURN_V_STAGES[0].propellantMassKg);
    this.s2PropKg = clamp(init.s2PropKg, 0, SATURN_V_STAGES[1].propellantMassKg);
    this.s4bPropKg = clamp(init.s4bPropKg, 0, SATURN_V_STAGES[2].propellantMassKg);
    this.interstageAttached = init.interstageAttached;
    this.lesAttached = init.lesAttached;
    this.holdDownReleased = init.holdDownReleased;
    this.towerCleared = init.towerCleared;

    this.enginesIgnited = init.enginesIgnited;
    this.centerEngineCutoff = init.centerEngineCutoff;
    this.throttleCmd = init.enginesIgnited ? 1 : 0;
    this.gimbalPitchRad = 0;
    this.gimbalYawRad = 0;

    this.maxQPa = 0;
    this.companions = [];

    this.recomputeMass();
    if (!this.holdDownReleased && this.activeStage === 1) {
      // Hold-down clamps lock S-IC base (Z_body = 0) flush on Mobile Launcher padDeckZ
      this.posEnu = [
        this.posEnu[0],
        this.posEnu[1],
        SATURN_V_GEOMETRY.pad.padDeckZ + this.mass.cgBodyM[2],
      ];
    }
    const aeroEval = evaluateSaturnVAerodynamics(
      this.posEnu,
      this.velEnu,
      this.attitude,
      this.mass.cgBodyM[2],
      this.activeStage,
      0
    );
    this.lastAero = aeroEval.telemetry;
    this.lastAtmosphere = aeroEval.atmosphere;
    this.maxQPa = aeroEval.telemetry.maxQPa;

    this.updatePropulsionTelemetry(
      init.enginesIgnited,
      this.throttleCmd,
      init.centerEngineCutoff,
      aeroEval.atmosphere.pressurePa
    );
    this.imu = createInitialImuState(this.attitude, this.omegaBody, LAUNCH_REFSMMAT_TRANSPOSE);

    return this.getSnapshot();
  }

  /**
   * Advance 6-DOF Saturn V dynamics, ambient-pressure propulsion, transonic aerodynamics,
   * staging/jettison separation, companion ballistic trajectories, and IMU PIPA/CDU sensors
   * by `dtSec` using 4th-order Runge-Kutta integration.
   */
  step(
    dtSec: number,
    cmd: SaturnVActuatorCommand = IDLE_SATURN_V_ACTUATOR_COMMAND
  ): SaturnVStepResult {
    if (!Number.isFinite(dtSec) || dtSec <= 0) {
      return this.getSnapshot();
    }

    const maxSubstep = 0.05;
    const substeps = Math.max(1, Math.ceil(dtSec / maxSubstep));
    const h = dtSec / substeps;

    let pipaDx = 0;
    let pipaDy = 0;
    let pipaDz = 0;

    for (let i = 0; i < substeps; i++) {
      const subPipa = this.stepSingleSubstep(h, cmd);
      pipaDx += subPipa[0];
      pipaDy += subPipa[1];
      pipaDz += subPipa[2];
    }

    const snap = this.getSnapshot();
    return {
      ...snap,
      pipaDeltaPulses: [pipaDx, pipaDy, pipaDz],
    };
  }

  /**
   * Compute reported geometric altitude above LC-39A pad deck / Earth datum (m).
   * During Stage 1 (pad & S-IC ascent), reports exact height of the S-IC engine exit plane
   * (`Z_body = 0`) so liftoff sits at `0.0 m` and tower clearance occurs when the base clears
   * the 120 m LUT. Once in space (Stages 2–4), reports COM altitude above spherical Earth.
   */
  private getReportedAltitudeM(): number {
    if (this.activeStage === 1) {
      const cgOffsetEnu = quatRotateVec(this.attitude, this.mass.cgBodyM);
      const basePosEnu = vecSub(this.posEnu, cgOffsetEnu);
      return Math.max(0, getEarthAltitudeM(basePosEnu));
    }
    return Math.max(0, getEarthAltitudeM(this.posEnu));
  }

  /** Produce an immutable telemetry snapshot of the current Saturn V vehicle state. */
  getSnapshot(): SaturnVStepResult {
    const eulerAnglesRad = quatToEulerZYX(this.attitude);
    const altitudeM = this.getReportedAltitudeM();
    const { verticalSpeedMps: radialVelMps, horizontalSpeedMps } = decomposeSurfaceVelocity(
      this.posEnu,
      this.velEnu,
      EARTH_KSC_GRAVITY_FRAME
    );
    const downrangeM = getEarthDownrangeM(this.posEnu);
    const crossrangeM = vecDot(this.posEnu, LAUNCH_PORT_UNIT_ENU);

    const { propKg, initialPropKg, ofRatio } = this.getActiveStagePropellantInfo();
    const stagePropPct = initialPropKg > 0 ? clamp((propKg / initialPropKg) * 100, 0, 100) : 0;
    const fuelKg = propKg / (1 + ofRatio);
    const oxidizerKg = propKg - fuelKg;
    const burnSecondsRemaining =
      this.engineMassFlowKgPerSec > 1e-6 ? propKg / this.engineMassFlowKgPerSec : 0;

    const propellant: PropellantTankState = {
      dpsFuelKg: fuelKg,
      dpsOxidizerKg: oxidizerKg,
      dpsPropellantTotalKg: propKg,
      dpsPropellantInitialKg: initialPropKg,
      dpsPropellantPct: stagePropPct,
      hoverSecondsRemaining: burnSecondsRemaining,
      rcsPropellantKg: S4B_APS_PROP_INITIAL_KG,
      rcsPropellantInitialKg: S4B_APS_PROP_INITIAL_KG,
      sloshAngleRad: [0, 0],
      lowLevelLight: this.activeStage <= 3 && stagePropPct < 5,
    };

    const dps: DpsState = {
      armed: this.activeStage <= 3,
      ignited: this.enginesIgnited && this.enginesActive > 0,
      throttleCmd: this.throttleCmd,
      throttleActual: this.enginesActive > 0 ? this.throttleCmd : 0,
      thrustN: this.engineThrustN,
      massFlowKgPerSec: this.engineMassFlowKgPerSec,
      ispSec: this.engineIspSec,
      gimbalPitchRad: this.gimbalPitchRad,
      gimbalRollRad: 0,
      gimbalPitchCmdRad: this.gimbalPitchRad,
      gimbalRollCmdRad: 0,
      chamberTempK: this.enginesActive > 0 ? 3300 : 300,
      exhaustPlumeFactor:
        this.enginesActive > 0
          ? clamp((this.enginesActive / Math.max(this.enginesTotal, 1)) * this.throttleCmd, 0, 1)
          : 0,
    };

    const state: VehicleState6Dof = {
      missionTimeSec: this.missionTimeSec,
      getSec: this.getSec,
      positionEnuM: this.posEnu,
      velocityEnuMps: this.velEnu,
      accelerationEnuMps2: this.accelEnu,
      attitude: this.attitude,
      angularVelocityBodyRadPerSec: this.omegaBody,
      eulerAnglesRad,
      altitudeM,
      terrainElevationM: 0,
      verticalSpeedMps: radialVelMps,
      horizontalSpeedMps,
      slantRangeToTargetM: downrangeM,
      downrangeToTargetM: downrangeM,
      crossrangeToTargetM: crossrangeM,
      mass: this.mass,
      propellant,
      dps,
      rcsJets: [],
      legs: [],
      imu: this.imu,
      radar: EMPTY_LAUNCH_RADAR,
      contactLight: false,
      touchdownStatus: "IN_FLIGHT",
      touchdownVerticalSpeedMps: null,
      touchdownHorizontalSpeedMps: null,
      touchdownTiltDeg: null,
    };

    const stageName = this.activeStage === 4 ? "ORBIT" : SATURN_V_STAGES[this.activeStage - 1].name;
    const axialGLoad = this.imu.sensedAccelBodyMps2[2] / STANDARD_G0;

    const launch: LaunchVehicleTelemetry = {
      activeStage: this.activeStage,
      stageName,
      enginesActive: this.enginesActive,
      enginesTotal: this.enginesTotal,
      centerEngineCutoff: this.centerEngineCutoff,
      interstageAttached: this.interstageAttached,
      lesAttached: this.lesAttached,
      holdDownReleased: this.holdDownReleased,
      towerCleared: this.towerCleared,
      axialGLoad,
      stagePropellantKg: propKg,
      stagePropellantInitialKg: initialPropKg,
      stagePropellantPct: stagePropPct,
      aero: this.lastAero,
      atmosphere: this.lastAtmosphere,
      launchAzimuthDeg: APOLLO11_LAUNCH_AZIMUTH_DEG,
      downrangeM,
      gimbalPitchRad: this.gimbalPitchRad,
      gimbalYawRad: this.gimbalYawRad,
      engineThrustN: this.engineThrustN,
      engineIspSec: this.engineIspSec,
    };

    const companionBodies: CompanionBodyState[] = this.companions.map((c) => ({
      id: c.id,
      label: c.label,
      vehicleModel: "SATURN_V",
      positionM: c.posEnu,
      velocityMps: c.velEnu,
      attitude: c.attitude,
      docked: false,
    }));

    return {
      state,
      launch,
      companionBodies,
      pipaDeltaPulses: ZERO_VEC3,
    };
  }

  // -------------------------------------------------------------------------
  // Internal Physics Substep & Staging Logic
  // -------------------------------------------------------------------------

  private recomputeMass(): void {
    this.mass = computeSaturnVMassProperties(
      this.activeStage,
      this.s1cPropKg,
      this.s2PropKg,
      this.s4bPropKg,
      this.interstageAttached,
      this.lesAttached,
      this.perturbations.cgShiftWithBurn
    );
  }

  private getActiveStagePropellantInfo(): {
    propKg: number;
    initialPropKg: number;
    ofRatio: number;
  } {
    if (this.activeStage === 1) {
      return {
        propKg: this.s1cPropKg,
        initialPropKg: SATURN_V_STAGES[0].propellantMassKg,
        ofRatio: 2.27, // RP-1 / LOX
      };
    }
    if (this.activeStage === 2) {
      return {
        propKg: this.s2PropKg,
        initialPropKg: SATURN_V_STAGES[1].propellantMassKg,
        ofRatio: 5.5, // LH2 / LOX
      };
    }
    return {
      propKg: this.s4bPropKg,
      initialPropKg: SATURN_V_STAGES[2].propellantMassKg,
      ofRatio: 5.5, // LH2 / LOX
    };
  }

  private handleStagingAndJettisons(cmd: SaturnVActuatorCommand): void {
    // 1. Monotonic stage separations (1 -> 2 -> 3 -> 4)
    if (this.activeStage === 1 && cmd.commandedStage >= 2) {
      const oldCgZ = this.mass.cgBodyM[2];
      this.s1cPropKg = 0;
      this.activeStage = 2;
      this.recomputeMass();
      const newCgZ = this.mass.cgBodyM[2];

      this.spawnCompanionBody(
        "s1c-spent",
        "S-IC First Stage",
        [0, 0, -(oldCgZ - 16.5) - 6.0],
        [0, 0, STAGE_SEPARATION_RETRO_MPS],
        [0.035, -0.055, 0.025]
      );

      // Shift primary vehicle COM forward along +Z body to preserve upper-stack position
      this.posEnu = vecAdd(
        this.posEnu,
        quatRotateVec(this.attitude, [0, 0, Math.max(0, newCgZ - oldCgZ)])
      );
    }

    if (this.activeStage === 2 && cmd.commandedStage >= 3) {
      if (this.interstageAttached) {
        this.interstageAttached = false;
        this.spawnCompanionBody(
          "interstage-ring",
          "S-IC/S-II Interstage",
          [0, 0, -18.0],
          [0, 0, STAGE_SEPARATION_RETRO_MPS],
          [0.05, -0.04, 0.08]
        );
      }
      const oldCgZ = this.mass.cgBodyM[2];
      this.s2PropKg = 0;
      this.activeStage = 3;
      this.recomputeMass();
      const newCgZ = this.mass.cgBodyM[2];

      this.spawnCompanionBody(
        "s2-spent",
        "S-II Second Stage",
        [0, 0, -(oldCgZ - 55.0) - 5.0],
        [0, 0, STAGE_SEPARATION_RETRO_MPS],
        [-0.03, 0.045, -0.02]
      );

      this.posEnu = vecAdd(
        this.posEnu,
        quatRotateVec(this.attitude, [0, 0, Math.max(0, newCgZ - oldCgZ)])
      );
    }

    if (this.activeStage === 3 && cmd.commandedStage === 4) {
      this.activeStage = 4;
      this.recomputeMass();
    }

    // 2. Interstage ring jettison (T+191.6 s during S-II boost)
    if (this.interstageAttached && cmd.jettisonInterstage && this.activeStage >= 2) {
      this.interstageAttached = false;
      this.recomputeMass();
      this.spawnCompanionBody(
        "interstage-ring",
        "S-IC/S-II Interstage",
        [0, 0, -16.0],
        [0, 0, STAGE_SEPARATION_RETRO_MPS],
        [0.06, -0.04, 0.09]
      );
    }

    // 3. Launch Escape System tower jettison (T+197.9 s during S-II boost)
    if (this.lesAttached && cmd.jettisonLes) {
      this.lesAttached = false;
      this.recomputeMass();
      this.spawnCompanionBody(
        "les-tower",
        "Launch Escape Tower",
        [0, 0, Math.max(20, 105.0 - this.mass.cgBodyM[2])],
        LES_JETTISON_IMPULSE_BODY_MPS,
        [0.12, 0.08, -0.15]
      );
    }
  }

  private spawnCompanionBody(
    id: string,
    label: string,
    offsetBodyM: Vec3,
    sepImpulseBodyMps: Vec3,
    tumbleOmegaBody: Vec3
  ): void {
    const offsetEnu = quatRotateVec(this.attitude, offsetBodyM);
    const dvEnu = quatRotateVec(this.attitude, sepImpulseBodyMps);
    this.companions.push({
      id,
      label,
      posEnu: vecAdd(this.posEnu, offsetEnu),
      velEnu: vecAdd(this.velEnu, dvEnu),
      attitude: this.attitude,
      omegaBody: tumbleOmegaBody,
    });
  }

  private updatePropulsionTelemetry(
    ignited: boolean,
    throttleCmd: number,
    centerCutoff: boolean,
    ambientPressurePa: number
  ): {
    thrustN: number;
    massFlowKgPerSec: number;
    ispSec: number;
    enginesActive: number;
    enginesTotal: number;
    gimbalableThrustN: number;
    fixedThrustN: number;
  } {
    this.enginesIgnited = ignited;
    this.throttleCmd = clamp(finiteOrZero(throttleCmd), 0, 1);

    if (this.activeStage === 4) {
      this.enginesTotal = 1;
      this.enginesActive = 0;
      this.centerEngineCutoff = false;
      this.engineThrustN = 0;
      this.engineMassFlowKgPerSec = 0;
      this.engineIspSec = 0;
      return {
        thrustN: 0,
        massFlowKgPerSec: 0,
        ispSec: 0,
        enginesActive: 0,
        enginesTotal: 1,
        gimbalableThrustN: 0,
        fixedThrustN: 0,
      };
    }

    const spec = SATURN_V_STAGES[this.activeStage - 1];
    const propRemaining = this.getActiveStagePropellantInfo().propKg;
    this.enginesTotal = spec.engineCount;
    this.centerEngineCutoff = spec.engineCount > 1 && centerCutoff;

    if (!ignited || this.throttleCmd <= 0 || propRemaining <= 0) {
      this.enginesActive = 0;
      this.engineThrustN = 0;
      this.engineMassFlowKgPerSec = 0;
      this.engineIspSec = 0;
      return {
        thrustN: 0,
        massFlowKgPerSec: 0,
        ispSec: 0,
        enginesActive: 0,
        enginesTotal: spec.engineCount,
        gimbalableThrustN: 0,
        fixedThrustN: 0,
      };
    }

    const activeCount = this.centerEngineCutoff ? spec.engineCount - 1 : spec.engineCount;
    const activeFrac = activeCount / spec.engineCount;
    const pRatio = clamp(ambientPressurePa / SEA_LEVEL_PRESSURE_PA, 0, 1.05);

    // Choked-nozzle ambient-pressure thrust curve & constant vacuum mass flow
    const fullStageThrustAtAltN =
      spec.thrustVacN - pRatio * (spec.thrustVacN - spec.thrustSeaLevelN);
    const thrustN = this.throttleCmd * activeFrac * fullStageThrustAtAltN;
    const massFlowKgPerSec =
      this.throttleCmd * activeFrac * (spec.thrustVacN / (spec.ispVacSec * STANDARD_G0));
    const ispSec = massFlowKgPerSec > 1e-6 ? thrustN / (massFlowKgPerSec * STANDARD_G0) : 0;

    let fixedThrustN = 0;
    let gimbalableThrustN = thrustN;
    if (spec.engineCount === 5 && !this.centerEngineCutoff) {
      // Center engine is fixed; 4 outboard engines gimbal
      fixedThrustN = thrustN * 0.2;
      gimbalableThrustN = thrustN * 0.8;
    }

    this.enginesActive = activeCount;
    this.engineThrustN = thrustN;
    this.engineMassFlowKgPerSec = massFlowKgPerSec;
    this.engineIspSec = ispSec;

    return {
      thrustN,
      massFlowKgPerSec,
      ispSec,
      enginesActive: activeCount,
      enginesTotal: spec.engineCount,
      gimbalableThrustN,
      fixedThrustN,
    };
  }

  private stepSingleSubstep(h: number, cmd: SaturnVActuatorCommand): Vec3 {
    // 1. Handle stage separation & interstage/LES jettisons instantaneously
    this.handleStagingAndJettisons(cmd);
    this.recomputeMass();

    const altStart = this.getReportedAltitudeM();
    const atmStart = evaluateUs76Atmosphere(altStart);

    // 2. Evaluate ambient-pressure propulsion
    const prop = this.updatePropulsionTelemetry(
      cmd.enginesIgnited,
      cmd.throttleCmd,
      cmd.centerEngineCutoff,
      atmStart.pressurePa
    );

    // 3. Check LC-39A hold-down clamp release before liftoff
    if (!this.holdDownReleased) {
      const gPadEnu = computeEarthGravityEnu(this.posEnu, this.velEnu, this.perturbations);
      const weightN = this.mass.totalMassKg * vecNorm(gPadEnu);
      if (cmd.enginesIgnited && prop.thrustN > weightN) {
        this.holdDownReleased = true;
      } else {
        // Still clamped on LC-39A pad deck: consume any ignition buildup propellant, sense +1g on IMU
        this.consumeActivePropellant(prop.massFlowKgPerSec * h);
        this.recomputeMass();
        if (this.activeStage === 1) {
          this.posEnu = [
            this.posEnu[0],
            this.posEnu[1],
            SATURN_V_GEOMETRY.pad.padDeckZ + this.mass.cgBodyM[2],
          ];
        }
        const aeroPad = evaluateSaturnVAerodynamics(
          this.posEnu,
          this.velEnu,
          this.attitude,
          this.mass.cgBodyM[2],
          this.activeStage,
          this.maxQPa
        );
        this.lastAero = aeroPad.telemetry;
        this.lastAtmosphere = aeroPad.atmosphere;
        this.maxQPa = aeroPad.telemetry.maxQPa;
        this.gimbalPitchRad = 0;
        this.gimbalYawRad = 0;
        this.accelEnu = ZERO_VEC3;

        const padSpecForceBody = quatInvRotateVec(this.attitude, vecNeg(gPadEnu));
        const imuPad = stepImu(
          this.imu,
          padSpecForceBody,
          this.attitude,
          ZERO_VEC3,
          h,
          LAUNCH_REFSMMAT_TRANSPOSE
        );
        this.imu = imuPad.imu;
        this.missionTimeSec += h;
        this.getSec += h;
        return imuPad.pipaDeltaPulses;
      }
    }

    // 4. TVC gimbal force & torque in Saturn V body frame
    const gimbalMax =
      this.activeStage <= 3 ? SATURN_V_STAGES[this.activeStage - 1].gimbalMaxRad : 0;
    const gp =
      prop.thrustN > 0 ? clamp(finiteOrZero(cmd.gimbalPitchRad), -gimbalMax, gimbalMax) : 0;
    const gy = prop.thrustN > 0 ? clamp(finiteOrZero(cmd.gimbalYawRad), -gimbalMax, gimbalMax) : 0;
    this.gimbalPitchRad = gp;
    this.gimbalYawRad = gy;

    const fxThrust = -prop.gimbalableThrustN * Math.sin(gp) * Math.cos(gy);
    const fyThrust = prop.gimbalableThrustN * Math.sin(gy);
    const fzThrust = prop.fixedThrustN + prop.gimbalableThrustN * Math.cos(gp) * Math.cos(gy);
    const thrustForceBody: Vec3 = [fxThrust, fyThrust, fzThrust];

    const zCg = this.mass.cgBodyM[2];
    const zGimbal = getActiveGimbalPlaneZM(this.activeStage);
    const tvcMomentArmM = Math.max(1.0, zCg - zGimbal);

    // r_arm = [0, 0, -(zCg - zGimbal)] -> r_arm x F = [+L * Fy, -L * Fx, 0]
    const tauTvcX = tvcMomentArmM * fyThrust;
    const tauTvcY = -tvcMomentArmM * fxThrust;

    const rollCmd = clamp(finiteOrZero(cmd.rollTorqueCmd), -1, 1);
    let tauRollZ = 0;
    if (this.activeStage === 1 && prop.gimbalableThrustN > 0) {
      tauRollZ = prop.gimbalableThrustN * 4.6 * Math.sin(gimbalMax) * 0.35 * rollCmd;
    } else if (this.activeStage === 2 && prop.gimbalableThrustN > 0) {
      tauRollZ = prop.gimbalableThrustN * 3.8 * Math.sin(gimbalMax) * 0.35 * rollCmd;
    } else if (this.activeStage >= 3) {
      tauRollZ = S4B_APS_ROLL_TORQUE_NM * rollCmd;
    }
    const tvcTorqueBody: Vec3 = [tauTvcX, tauTvcY, tauRollZ];

    // 5. Build 3x3 inertia & inverse inertia for RK4 rigid-body step
    const inertia = buildInertiaMatrix(this.mass.inertiaDiagKgM2, this.mass.inertiaProductsKgM2);
    const invInertia = invertMat3(inertia);
    const invMass = 1 / Math.max(this.mass.totalMassKg, 1);

    // Jet damping coefficient (Coriolis torque of propellant traveling from CG to nozzle)
    const jetDampCoeff = prop.massFlowKgPerSec * tvcMomentArmM * tvcMomentArmM;
    const structDampLat = 0.03 * this.mass.inertiaDiagKgM2[0];
    const structDampRoll = 0.08 * this.mass.inertiaDiagKgM2[2];

    const evaluate = (y: Rigid6DofState): Rigid6DofDerivative => {
      const qUnit = quatNormalize(y.quat);
      const gEnu = computeEarthGravityEnu(y.pos, y.vel, this.perturbations);
      const aero = evaluateSaturnVAerodynamics(
        y.pos,
        y.vel,
        qUnit,
        zCg,
        this.activeStage,
        this.maxQPa
      );

      const nonGravForceBody = vecAdd(thrustForceBody, aero.forceBodyN);
      const specificForceBody = vecScale(nonGravForceBody, invMass);
      const nonGravForceEnu = quatRotateVec(qUnit, nonGravForceBody);
      const totalAccel = vecAddScaled(gEnu, nonGravForceEnu, invMass);

      // Gate structural/slosh viscous damping on active propulsion or sensible dynamic pressure
      // so unpowered vacuum coast strictly conserves angular momentum.
      const dampingActive =
        this.perturbations.sloshDamping &&
        (prop.thrustN > 0 || aero.telemetry.dynamicPressurePa > 1);
      const dampLat = jetDampCoeff + (dampingActive ? structDampLat : 0);
      const dampRoll = dampingActive ? structDampRoll : 0;

      const dampTorqueBody: Vec3 = [
        -dampLat * y.omegaBody[0],
        -dampLat * y.omegaBody[1],
        -dampRoll * y.omegaBody[2],
      ];

      const totalTorqueBody = vecAdd(
        vecAdd(tvcTorqueBody, vecAdd(aero.cpTorqueBodyNm, aero.asymTorqueBodyNm)),
        dampTorqueBody
      );

      const omegaDot = eulerAngularAccel(inertia, invInertia, y.omegaBody, totalTorqueBody);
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

    // Prevent tunneling below Earth datum / ML pad deck if engines are shut off right after liftoff
    const altAfter =
      this.activeStage === 1
        ? getEarthAltitudeM(vecSub(this.posEnu, quatRotateVec(this.attitude, this.mass.cgBodyM)))
        : getEarthAltitudeM(this.posEnu);
    if (altAfter < 0) {
      const up = getEarthLocalUpUnitEnu(this.posEnu);
      this.posEnu = vecAddScaled(this.posEnu, up, -altAfter);
      const vRad = vecDot(this.velEnu, up);
      if (vRad < 0) {
        this.velEnu = vecAddScaled(this.velEnu, up, -vRad);
      }
    }

    this.accelEnu = rk4.avgAccel;
    const avgSpecForceBody = rk4.avgSpecificForceBody;

    // 6. Consume exact active-stage propellant & refresh mass properties
    this.consumeActivePropellant(prop.massFlowKgPerSec * h);
    this.recomputeMass();

    // 7. Refresh aero/atmosphere telemetry & milestones
    const finalAero = evaluateSaturnVAerodynamics(
      this.posEnu,
      this.velEnu,
      this.attitude,
      this.mass.cgBodyM[2],
      this.activeStage,
      this.maxQPa
    );
    this.lastAero = finalAero.telemetry;
    this.lastAtmosphere = finalAero.atmosphere;
    this.maxQPa = finalAero.telemetry.maxQPa;

    if (!this.towerCleared && this.getReportedAltitudeM() >= SATURN_V_GEOMETRY.pad.lutHeightM) {
      this.towerCleared = true;
    }

    // 8. Propagate ballistic spent stages / jettisoned hardware
    this.stepCompanionBodies(h);

    // 9. Advance IMU PIPA pulse accumulators & CDU gimbal angles
    const imuStep = stepImu(
      this.imu,
      avgSpecForceBody,
      this.attitude,
      this.omegaBody,
      h,
      LAUNCH_REFSMMAT_TRANSPOSE
    );
    this.imu = imuStep.imu;

    // 10. Advance clocks
    this.missionTimeSec += h;
    this.getSec += h;

    return imuStep.pipaDeltaPulses;
  }

  private consumeActivePropellant(deltaMassKg: number): void {
    if (deltaMassKg <= 0) return;
    if (this.activeStage === 1) {
      this.s1cPropKg = Math.max(0, this.s1cPropKg - deltaMassKg);
    } else if (this.activeStage === 2) {
      this.s2PropKg = Math.max(0, this.s2PropKg - deltaMassKg);
    } else if (this.activeStage === 3) {
      this.s4bPropKg = Math.max(0, this.s4bPropKg - deltaMassKg);
    }
  }

  private stepCompanionBodies(h: number): void {
    const evalGravity = (pos: Vec3, vel: Vec3): Vec3 =>
      computeEarthGravityEnu(pos, vel, this.perturbations);

    for (const c of this.companions) {
      const alt = getEarthAltitudeM(c.posEnu);
      if (alt <= 0 && vecDot(c.velEnu, getEarthLocalUpUnitEnu(c.posEnu)) <= 0) {
        c.velEnu = ZERO_VEC3;
        c.omegaBody = ZERO_VEC3;
        continue;
      }

      // RK4 ballistic propagation under spherical Earth gravity + free tumble
      const next = rk4StepBallisticBody(
        { pos: c.posEnu, vel: c.velEnu, attitude: c.attitude, omegaBody: c.omegaBody },
        h,
        evalGravity
      );
      c.posEnu = next.pos;
      c.velEnu = next.vel;
      c.attitude = next.attitude;

      // Clamp to Earth surface on impact
      if (getEarthAltitudeM(c.posEnu) < 0) {
        const up = getEarthLocalUpUnitEnu(c.posEnu);
        c.posEnu = [
          up[0] * EARTH_RADIUS,
          up[1] * EARTH_RADIUS,
          up[2] * EARTH_RADIUS - EARTH_RADIUS,
        ];
        c.velEnu = ZERO_VEC3;
        c.omegaBody = ZERO_VEC3;
      }
    }
  }
}
