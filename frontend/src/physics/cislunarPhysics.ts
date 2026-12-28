/**
 * Integrated 6-DOF Apollo 11 Earth–Moon 3-Body Cislunar Physics Engine
 * (Trans-Lunar Injection, TD&E Docking, Translunar Coast & Lunar Orbit Insertion).
 *
 * Architecture:
 * - 100% pure float64 TypeScript with zero React or DOM dependencies.
 * - Reference frame: `EARTH_INERTIAL` (ECI), Earth center at `[0, 0, 0]`, Moon on a
 *   moving circular Keplerian orbit in the XY plane (`z = 0`) at `EARTH_MOON_DISTANCE_M`.
 * - Exact 3-body gravity: Earth central + optional Earth J2 (`EARTH_INERTIAL_GRAVITY_FRAME`)
 *   + moving Moon central gravity with singularity safety floor.
 * - Authentic Apollo 11 stack mass, CG shift, and full 3x3 inertia tensor across all 3
 *   configurations (`SIVB_STACK`, `CSM_FREE_TDE`, `CSM_LM_DOCKED`).
 * - S-IVB J-2 TLI main engine (`1,023 kN`, `421 s` Isp, `+/-7.0 deg` TVC), CSM AJ10-137 SPS
 *   main engine (`91.188 kN`, `314.5 s` Isp, `+/-4.5 deg` TVC), and 16-jet Service Module
 *   R-4D RCS (`445 N` per jet, `290 s` Isp, 4 quads).
 * - Dual-mode deterministic integration:
 *   - `step(dtSec, cmd)`: full 6-DOF RK4 rigid-body + IMU + companion dynamics (`0.025 s` ticks).
 *   - `stepCoast(dtSec)`: high-speed 3-body RK4 orbital coast (`dt <= 10 s`) with moving Moon
 *     at `t`, `t + h/2`, `t + h` and smooth Passive Thermal Control (PTC) roll.
 *
 * Vehicle Body Frame (`body`, attitude quaternion maps `body -> ECI`):
 * - `+Z`: Longitudinal nose / main thrust axis (both J-2 and SPS accelerate along `+Z`).
 * - `+X`: Dorsal / radial axis (`X x Y = Z`).
 * - `+Y`: Port / pitch axis.
 * - TVC gimbal sign convention:
 *   - `gimbalPitchRad > 0`: positive pitch torque about `+Y` (deflects thrust along `-X`).
 *   - `gimbalYawRad > 0`: positive yaw torque about `+X` (deflects thrust along `+Y`).
 */

import {
  APOLLO11_PARKING_ORBIT_ALT_M,
  APOLLO_TLI_GET_OFFSET_SEC,
  AgcChannelIds,
  CSM_SPEC,
  DEFAULT_PERTURBATIONS,
  DEG_TO_RAD,
  EARTH_J2,
  EARTH_MU,
  EARTH_RADIUS,
  IDENTITY_MAT3,
  IDENTITY_QUAT,
  LM_STACK_MASS_KG,
  LUNAR_SOI_RADIUS_M,
  MOON_MU,
  MOON_ORBIT_OMEGA_RAD_S,
  MOON_RADIUS,
  SATURN_V_STAGES,
  SIVB_TLI_SPEC,
  STANDARD_G0,
  ZERO_VEC3,
  type CelestialBodyId,
  type CislunarBodyState,
  type CislunarEngineId,
  type CislunarScenarioPreset,
  type CislunarStackConfig,
  type CislunarTelemetry,
  type CompanionBodyState,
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
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import {
  EQUATORIAL_MOON_PLANE,
  getMoonStateInPlaneEci,
  MOON_INITIAL_PHASE_RAD,
  type MoonOrbitPlane,
} from "./ephemeris";
import { computeGravity, EARTH_INERTIAL_GRAVITY_FRAME } from "./gravity";
import {
  rk4CombineVec3,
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
  quatFromAxisAngle,
  quatFromBasisEnu,
  quatMul,
  quatNormalize,
  quatRotateVec,
  quatToEulerZYX,
  vecAdd,
  vecAddScaled,
  vecCross,
  vecDistance,
  vecDot,
  vecNorm,
  vecNormalize,
  vecNormSq,
  vecScale,
  vecSub,
} from "./vecMath";

// ---------------------------------------------------------------------------
// Calibrated Apollo 11 Free-Return / Lunar Capture Constants
// ---------------------------------------------------------------------------

// Re-export calibrated initial Moon phase angle from ephemeris.ts for backwards compatibility.
export { MOON_INITIAL_PHASE_RAD };

/** Nominal TLI ignition mission time relative to `TLI_FULL` `t = 0` (`02:44:16` GET, s). */
export const NOMINAL_TLI_IGNITION_SEC = 10.0;

/** Nominal S-IVB J-2 finite-burn TLI duration from 185.2 km circular EPO (s). */
export const NOMINAL_TLI_BURN_SEC = 280.75;

/** Nominal TLI cutoff ECI speed at J-2 shutdown (m / s). */
export const NOMINAL_TLI_CUTOFF_SPEED_MPS = 10_874.37;

/** Nominal TLI ideal delta-V budget (m / s). */
export const NOMINAL_TLI_DV_MPS = 3_158.63;

/** Nominal SPS retrograde LOI-1 burn duration centered on far-side perilune (s). */
export const NOMINAL_LOI_BURN_SEC = 368.0;

/** Nominal LOI-1 ideal delta-V budget (m / s). */
export const NOMINAL_LOI_DV_MPS = 851.4;

/** Default Passive Thermal Control ("barbecue") roll rate about body `+Z` during coast (0.3 deg/s). */
export const DEFAULT_PTC_ROLL_RATE_RAD_S = 0.3 * DEG_TO_RAD;

/** ECI Inertial Platform REFSMMAT transpose (`I_3` for `EARTH_INERTIAL`). */
export const CISLUNAR_REFSMMAT_TRANSPOSE: Mat3 = IDENTITY_MAT3;

/** Minimum safe distance floor from Moon center for 3-body gravity singularity protection (m). */
const MOON_GRAVITY_FLOOR_M = 1_000;

/** Earth circular parking orbit radius for `TLI_FULL` (`185.2 km` altitude, m). */
export const TLI_PARKING_ORBIT_RADIUS_M = EARTH_RADIUS + APOLLO11_PARKING_ORBIT_ALT_M;

/**
 * Exact equatorial J2-compensated circular orbital speed at `185.2 km` Earth Parking Orbit (m / s).
 * Including the equatorial J2 term `(1 + 1.5 * J2 * (R_E / r)^2)` keeps the pre-TLI orbit circular.
 */
export const TLI_PARKING_ORBIT_SPEED_MPS = Math.sqrt(
  (EARTH_MU / TLI_PARKING_ORBIT_RADIUS_M) *
    (1 + 1.5 * EARTH_J2 * (EARTH_RADIUS / TLI_PARKING_ORBIT_RADIUS_M) ** 2)
);

/** Powered-off empty Landing Radar placeholder for the cislunar stage. */
const EMPTY_CISLUNAR_RADAR: LandingRadarState = {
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

// ---------------------------------------------------------------------------
// Public Command, Initial Condition, and Result Interfaces
// ---------------------------------------------------------------------------

/** Actuator and staging/docking commands supplied to `CislunarPhysicsEngine.step()`. */
export interface CislunarActuatorCommand {
  readonly engineId: CislunarEngineId;
  readonly ignited: boolean;
  /** Optional throttle fraction in `[0, 1]` (defaults to `1` when ignited). */
  readonly throttleCmd?: number;
  /** Engine TVC pitch gimbal deflection about body `+Y` (rad, clamped to engine limit). */
  readonly gimbalPitchRad: number;
  /** Engine TVC yaw gimbal deflection about body `+X` (rad, clamped to engine limit). */
  readonly gimbalYawRad: number;
  /** Desired Service Module RCS rotational torque in body frame `[Tx, Ty, Tz]` (N*m). */
  readonly rcsTorqueCmdBodyNm: Vec3;
  /** Desired Service Module RCS linear translation force in body frame `[Fx, Fy, Fz]` (N). */
  readonly rcsTranslationCmdBodyN: Vec3;
  /** Command deployment of the 4 SLA petal panels exposing LM-5 Eagle. */
  readonly deploySla?: boolean;
  /** Command CSM-to-LM docking capture and extraction from S-IVB. */
  readonly dockLm?: boolean;
  /** Command CSM separation from S-IVB stack to begin TD&E transposition. */
  readonly separateS4b?: boolean;
  /** Optional guidance velocity-to-be-gained telemetry pass-through (m / s). */
  readonly vgoMps?: number;
  /** Optional Passive Thermal Control roll indicator flag. */
  readonly ptcRollActive?: boolean;
}

/** Default quiescent cislunar actuator command. */
export const IDLE_CISLUNAR_ACTUATOR_COMMAND: CislunarActuatorCommand = {
  engineId: "NONE",
  ignited: false,
  throttleCmd: 0,
  gimbalPitchRad: 0,
  gimbalYawRad: 0,
  rcsTorqueCmdBodyNm: ZERO_VEC3,
  rcsTranslationCmdBodyN: ZERO_VEC3,
};

/** Optional settings for high-warp 3-body orbital coast steps (`stepCoast`). */
export interface CislunarCoastOptions {
  /** Enable Passive Thermal Control slow barbecue roll about body `+Z` (default `true`). */
  readonly ptcRollActive?: boolean;
  /** PTC roll angular rate about body `+Z` (rad / s; default `0.3 deg/s`). */
  readonly ptcRollRateRadPerSec?: number;
}

/** Explicit initial condition for cislunar presets or deterministic tests. */
export interface CislunarInitialCondition {
  readonly missionTimeSec: number;
  readonly getSec: number;
  readonly positionEciM: Vec3;
  readonly velocityEciMps: Vec3;
  readonly attitude: Quat;
  readonly angularVelocityBodyRadPerSec: Vec3;
  readonly stackConfig: CislunarStackConfig;
  readonly activeEngine: CislunarEngineId;
  readonly engineIgnited: boolean;
  readonly s4bPropellantKg: number;
  /**
   * Optional explicit S-IVB + IU + SLA dry structural mass (kg) for exact mass continuity across
   * a Saturn V launch handoff (`undefined` defaults to standalone `SIVB_TLI_SPEC.dryMassKg`).
   */
  readonly s4bDryMassKg?: number;
  readonly spsPropellantKg: number;
  readonly smRcsPropellantKg: number;
  readonly slaPanelsDeployed: boolean;
  readonly lmDocked: boolean;
  readonly ptcRollActive: boolean;
  readonly companions?: readonly TrackedCislunarCompanionInit[];
}

/** Initial state for a tracked ballistic companion body in `EARTH_INERTIAL`. */
export interface TrackedCislunarCompanionInit {
  readonly id: string;
  readonly label: string;
  readonly vehicleModel: "SATURN_V" | "LM_EAGLE_DESCENT";
  readonly positionEciM: Vec3;
  readonly velocityEciMps: Vec3;
  readonly attitude: Quat;
  readonly omegaBody: Vec3;
}

/** Combined telemetry & sensor output returned from `CislunarPhysicsEngine.step()` / `stepCoast()`. */
export interface CislunarStepResult {
  readonly state: VehicleState6Dof;
  readonly cislunar: CislunarTelemetry;
  readonly companionBodies: readonly CompanionBodyState[];
  readonly pipaDeltaPulses: Vec3;
}

/** Output of the real-time 3-body perilune & orbital arc predictor. */
export interface CislunarTrajectoryPrediction {
  readonly pointsEciM: readonly Vec3[];
  readonly lunarPeriluneAltM: number | null;
  readonly timeToPeriluneSec: number | null;
  readonly entersLunarSoi: boolean;
}

/** Osculating Moon-relative Keplerian orbital elements for lunar capture analysis. */
export interface LunarOrbitElements {
  readonly altitudeM: number;
  readonly relativeSpeedMps: number;
  readonly specificEnergyJPerKg: number;
  readonly semiMajorAxisM: number;
  readonly eccentricity: number;
  readonly periluneAltM: number;
  readonly apoluneAltM: number;
  readonly isClosedOrbit: boolean;
  readonly isRetrograde: boolean;
}

// ---------------------------------------------------------------------------
// Moving Moon Ephemeris, 3-Body Gravity, Occultation & Orbital Diagnostics
// ---------------------------------------------------------------------------

/**
 * Evaluate the Moon's circular Keplerian state in `EARTH_INERTIAL` (ECI) at `missionTimeSec`.
 */
export function getMoonStateEci(
  missionTimeSec: number,
  moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE
): CislunarBodyState {
  return getMoonStateInPlaneEci(missionTimeSec, moonPlane);
}

/**
 * Compute exact Earth–Moon 3-body gravitational acceleration in `EARTH_INERTIAL` (m / s^2):
 * - Earth central gravity + optional Earth J2 via `computeGravity(..., EARTH_INERTIAL_GRAVITY_FRAME)`.
 * - Moving Moon central gravity `-MOON_MU / r_M^3 * (r - r_M(t))` with safe singularity floor.
 */
export function computeCislunarGravityEci(
  posEciM: Vec3,
  missionTimeSec: number,
  perturbations: Pick<PerturbationConfig, "j2Gravity">,
  moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE
): Vec3 {
  if (!isFiniteVec3(posEciM)) {
    return ZERO_VEC3;
  }
  const aEarth = computeGravity(posEciM, ZERO_VEC3, EARTH_INERTIAL_GRAVITY_FRAME, {
    j2Gravity: perturbations.j2Gravity,
    coriolisAndCentrifugal: false,
  });

  const moon = getMoonStateInPlaneEci(missionTimeSec, moonPlane);
  const dx = posEciM[0] - moon.positionEciM[0];
  const dy = posEciM[1] - moon.positionEciM[1];
  const dz = posEciM[2] - moon.positionEciM[2];
  const rM = Math.max(Math.hypot(dx, dy, dz), MOON_GRAVITY_FLOOR_M);
  const moonFactor = -MOON_MU / (rM * rM * rM);

  return [aEarth[0] + dx * moonFactor, aEarth[1] + dy * moonFactor, aEarth[2] + dz * moonFactor];
}

/**
 * Exact 3D geometric ray–sphere occultation check: returns `true` when the line-of-sight
 * segment from Earth center `[0, 0, 0]` to `posEciM` is blocked by the Moon's spherical body.
 */
export function isOccultedByMoon(posEciM: Vec3, moonPosEciM: Vec3): boolean {
  const d2 = vecNormSq(posEciM);
  if (!Number.isFinite(d2) || d2 < 1e-6) return false;
  const dot = vecDot(posEciM, moonPosEciM);
  // Moon must lie strictly between Earth and the spacecraft along the ray
  if (!Number.isFinite(dot) || dot <= 0 || dot >= d2) return false;
  const t = dot / d2;
  const cx = t * posEciM[0] - moonPosEciM[0];
  const cy = t * posEciM[1] - moonPosEciM[1];
  const cz = t * posEciM[2] - moonPosEciM[2];
  const distSq = cx * cx + cy * cy + cz * cz;
  return Number.isFinite(distSq) && distSq < MOON_RADIUS * MOON_RADIUS;
}

/**
 * Exact Earth–Moon 3-body Jacobi energy invariant `E_J` (J / kg = m^2 / s^2) in the
 * circular moving-Moon Earth-centered potential (strictly conserved when `j2Gravity = false`):
 *   `E_J = 0.5 * ||v||^2 - omega * (x * vy - y * vx) - mu_E / ||r|| - mu_M / ||r - r_M(t)||`.
 */
export function computeCislunarJacobiEnergy(
  posEciM: Vec3,
  velEciMps: Vec3,
  missionTimeSec: number,
  moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE
): number {
  const moon = getMoonStateInPlaneEci(missionTimeSec, moonPlane);
  const rE = Math.max(vecNorm(posEciM), 1e-3);
  const rM = Math.max(vecDistance(posEciM, moon.positionEciM), MOON_GRAVITY_FLOOR_M);
  const lNormal = vecDot(vecCross(posEciM, velEciMps), moonPlane.basisZ);
  return (
    0.5 * vecNormSq(velEciMps) - MOON_ORBIT_OMEGA_RAD_S * lNormal - EARTH_MU / rE - MOON_MU / rM
  );
}

/**
 * Compute osculating Moon-centered Keplerian orbital elements at `missionTimeSec`.
 */
export function computeLunarOrbitElements(
  posEciM: Vec3,
  velEciMps: Vec3,
  missionTimeSec: number,
  moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE
): LunarOrbitElements {
  const moon = getMoonStateInPlaneEci(missionTimeSec, moonPlane);
  const rRel = vecSub(posEciM, moon.positionEciM);
  const vRel = vecSub(velEciMps, moon.velocityEciMps);
  const r = Math.max(vecNorm(rRel), 1e-3);
  const v = vecNorm(vRel);
  const eps = 0.5 * v * v - MOON_MU / r;
  const hVec = vecCross(rRel, vRel);
  const h = vecNorm(hVec);
  const disc = Math.max(0, 1 + (2 * eps * h * h) / (MOON_MU * MOON_MU));
  const e = Math.sqrt(disc);
  const a = Math.abs(eps) > 1e-9 ? -MOON_MU / (2 * eps) : Number.POSITIVE_INFINITY;
  const isClosedOrbit = eps < 0 && e < 1;
  const periluneRadiusM = isClosedOrbit ? a * (1 - e) : (h * h) / (MOON_MU * (1 + e));
  const apoluneRadiusM = isClosedOrbit ? a * (1 + e) : Number.POSITIVE_INFINITY;

  return {
    altitudeM: r - MOON_RADIUS,
    relativeSpeedMps: v,
    specificEnergyJPerKg: eps,
    semiMajorAxisM: a,
    eccentricity: e,
    periluneAltM: periluneRadiusM - MOON_RADIUS,
    apoluneAltM: isClosedOrbit ? apoluneRadiusM - MOON_RADIUS : Number.POSITIVE_INFINITY,
    isClosedOrbit,
    isRetrograde: vecDot(hVec, moonPlane.basisZ) < 0,
  };
}

/** Build a unit quaternion aligning spacecraft `+Z` thrust axis with `thrustDirEci`. */
export function buildCislunarAttitude(
  thrustDirEci: Vec3,
  referenceNormalEci: Vec3 = [0, 0, 1]
): Quat {
  const bodyZ = vecNormalize(thrustDirEci, [1, 0, 0]);
  const ref = vecNormalize(referenceNormalEci, [0, 0, 1]);
  // Choose body +Y near referenceNormal (out of XY plane -> +Z ECI) so planar steering is pure pitch
  const rawX = vecCross(ref, bodyZ);
  const bodyX =
    vecNormSq(rawX) > 1e-10
      ? vecNormalize(rawX)
      : vecNormalize(vecCross([0, 1, 0], bodyZ), [1, 0, 0]);
  const bodyY = vecNormalize(vecCross(bodyZ, bodyX), [0, 1, 0]);
  return quatFromBasisEnu(bodyX, bodyY, bodyZ);
}

// ---------------------------------------------------------------------------
// Dynamic Mass, CG Shift & 3x3 Inertia Tensor (3 Stack Configurations)
// ---------------------------------------------------------------------------

interface StackCylinder {
  readonly massKg: number;
  readonly posBodyM: Vec3;
  readonly radiusM: number;
  readonly lengthM: number;
  readonly isHollowShell: boolean;
}

/**
 * Compute dynamic total mass, center of mass (`cgBodyM`), and full 3x3 inertia tensor
 * across all 3 cislunar spacecraft configurations (`SIVB_STACK`, `CSM_FREE_TDE`, `CSM_LM_DOCKED`).
 *
 * Note: `CSM_SPEC.dryMassKg` (`11,900 kg`) represents CM (`5,560 kg`) + SM dry/RCS/consumables
 * (`6,340 kg`). SM structural dry excluding the `600 kg` SM RCS propellant is `5,740 kg`, so at
 * full `600 kg` SM RCS load the non-SPS CSM mass equals `11,900 kg` exactly and decreases as
 * SM RCS propellant is consumed.
 */
export function computeCislunarMassProperties(
  stackConfig: CislunarStackConfig,
  s4bPropKg: number,
  spsPropKg: number,
  smRcsPropKg: number,
  cgShiftWithBurn = true,
  s4bDryMassKg: number = SIVB_TLI_SPEC.dryMassKg
): MassProperties {
  const s4bProp = clamp(finiteOrZero(s4bPropKg), 0, SATURN_V_STAGES[2].propellantMassKg);
  const spsProp = clamp(finiteOrZero(spsPropKg), 0, CSM_SPEC.spsPropellantCapacityKg);
  const rcsProp = clamp(finiteOrZero(smRcsPropKg), 0, CSM_SPEC.smRcsPropellantInitialKg);
  const safeS4bDryKg =
    Number.isFinite(s4bDryMassKg) && s4bDryMassKg > 0 ? s4bDryMassKg : SIVB_TLI_SPEC.dryMassKg;

  const smStructDryKg = CSM_SPEC.smDryMassKg - CSM_SPEC.smRcsPropellantInitialKg;
  const spsFrac = cgShiftWithBurn ? spsProp / CSM_SPEC.spsPropellantCapacityKg : 0.5;
  const s4bFrac = cgShiftWithBurn ? clamp(s4bProp / SIVB_TLI_SPEC.initialPropellantKg, 0, 1) : 0.5;

  // Axial reference offset: in SIVB_STACK z=0 is S-IVB J-2 gimbal plane;
  // in CSM_FREE_TDE / CSM_LM_DOCKED z=0 is SM SPS gimbal plane.
  const zSmBase = stackConfig === "SIVB_STACK" ? 27.0 : 0.0;
  const components: StackCylinder[] = [];

  if (stackConfig === "SIVB_STACK") {
    // S-IVB + IU + SLA structure
    components.push({
      massKg: safeS4bDryKg,
      posBodyM: [0, 0, 11.2],
      radiusM: 3.3,
      lengthM: 26.5,
      isHollowShell: true,
    });
    if (s4bProp > 0) {
      components.push({
        massKg: s4bProp,
        posBodyM: [0, 0, 5.2 + 4.8 * s4bFrac],
        radiusM: 3.15,
        lengthM: Math.max(1.2, 12.5 * Math.max(s4bFrac, 0.05)),
        isHollowShell: false,
      });
    }
    // Stowed LM-5 Eagle inside SLA fairing
    components.push({
      massKg: LM_STACK_MASS_KG,
      posBodyM: [0, 0, 22.8],
      radiusM: 2.15,
      lengthM: 6.4,
      isHollowShell: false,
    });
  }

  // Service Module structural dry mass
  components.push({
    massKg: smStructDryKg,
    posBodyM: [0, 0, zSmBase + 3.6],
    radiusM: 1.95,
    lengthM: 4.5,
    isHollowShell: true,
  });

  // Service Module SPS propellant (asymmetric sump/oxidizer bay introduces small realistic CG offset)
  if (spsProp > 0) {
    const lateralShiftM = cgShiftWithBurn ? 0.035 * (1 - spsFrac) : 0;
    components.push({
      massKg: spsProp,
      posBodyM: [lateralShiftM, -0.5 * lateralShiftM, zSmBase + 2.4 + 1.9 * spsFrac],
      radiusM: 1.65,
      lengthM: Math.max(0.6, 3.6 * Math.max(spsFrac, 0.05)),
      isHollowShell: false,
    });
  }

  // Service Module RCS propellant (4 quad tanks at SM mid-station)
  if (rcsProp > 0) {
    components.push({
      massKg: rcsProp,
      posBodyM: [0, 0, zSmBase + 4.1],
      radiusM: 1.88,
      lengthM: 1.2,
      isHollowShell: true,
    });
  }

  // Command Module (conical capsule atop SM)
  components.push({
    massKg: CSM_SPEC.cmDryMassKg,
    posBodyM: [0, 0, zSmBase + 7.2],
    radiusM: 1.95,
    lengthM: 3.2,
    isHollowShell: false,
  });

  // Nose-to-nose docked LM-5 Eagle ahead of CM docking tunnel
  if (stackConfig === "CSM_LM_DOCKED") {
    components.push({
      massKg: LM_STACK_MASS_KG,
      posBodyM: [0, 0, zSmBase + 12.6],
      radiusM: 2.15,
      lengthM: 6.4,
      isHollowShell: false,
    });
  }

  // Composite mass and CG
  let totalMassKg = 0;
  let mx = 0;
  let my = 0;
  let mz = 0;
  for (const c of components) {
    totalMassKg += c.massKg;
    mx += c.massKg * c.posBodyM[0];
    my += c.massKg * c.posBodyM[1];
    mz += c.massKg * c.posBodyM[2];
  }
  const cgX = totalMassKg > 0 ? mx / totalMassKg : 0;
  const cgY = totalMassKg > 0 ? my / totalMassKg : 0;
  const cgZ = totalMassKg > 0 ? mz / totalMassKg : 4;

  // Full 3x3 inertia tensor via parallel-axis theorem
  let ixx = 0;
  let iyy = 0;
  let izz = 0;
  let ixy = 0;
  let ixz = 0;
  let iyz = 0;

  for (const c of components) {
    const r2 = c.radiusM * c.radiusM;
    const l2 = c.lengthM * c.lengthM;
    const dx = c.posBodyM[0] - cgX;
    const dy = c.posBodyM[1] - cgY;
    const dz = c.posBodyM[2] - cgZ;

    const localIzz = c.isHollowShell ? c.massKg * r2 : 0.5 * c.massKg * r2;
    const localTrans = c.isHollowShell
      ? c.massKg * (0.5 * r2 + l2 / 12)
      : c.massKg * (0.25 * r2 + l2 / 12);

    ixx += localTrans + c.massKg * (dy * dy + dz * dz);
    iyy += localTrans + c.massKg * (dx * dx + dz * dz);
    izz += localIzz + c.massKg * (dx * dx + dy * dy);
    ixy -= c.massKg * dx * dy;
    ixz -= c.massKg * dx * dz;
    iyz -= c.massKg * dy * dz;
  }

  const activePropKg = stackConfig === "SIVB_STACK" ? s4bProp : spsProp;
  const dryMassKg = Math.max(0, totalMassKg - activePropKg);

  return {
    dryMassKg,
    totalMassKg,
    cgBodyM: [cgX, cgY, cgZ],
    inertiaDiagKgM2: [Math.max(ixx, 500), Math.max(iyy, 500), Math.max(izz, 500)],
    inertiaProductsKgM2: [ixy, ixz, iyz],
  };
}

// ---------------------------------------------------------------------------
// 16-Jet Service Module RCS Thruster Model (4 Quads x 445 N)
// ---------------------------------------------------------------------------

const SM_RCS_QUAD_RADIUS_M = 1.98;
const SM_RCS_QUAD_Z_OFFSET_M = 4.1;
const SM_RCS_MASS_FLOW_PER_JET_KG_S =
  CSM_SPEC.smRcsJetThrustN / (CSM_SPEC.smRcsIspVacSec * STANDARD_G0);

interface SmRcsJetBlueprint {
  readonly id: string;
  readonly quad: RcsQuadId;
  readonly basePos: Vec3;
  readonly forceDirBody: Vec3;
  readonly channel: number;
  readonly bitMask: number;
}

/** 16 Service Module R-4D thrusters on 4 orthogonal quads (+X, +Y, -X, -Y around SM hull). */
const SM_RCS_BLUEPRINTS: readonly SmRcsJetBlueprint[] = [
  // Quad 1 (+X dorsal)
  {
    id: "SM-Q1-F",
    quad: 1,
    basePos: [SM_RCS_QUAD_RADIUS_M, 0, 0],
    forceDirBody: [0, 0, 1],
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: 1 << 0,
  },
  {
    id: "SM-Q1-A",
    quad: 1,
    basePos: [SM_RCS_QUAD_RADIUS_M, 0, 0],
    forceDirBody: [0, 0, -1],
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: 1 << 1,
  },
  {
    id: "SM-Q1-L",
    quad: 1,
    basePos: [SM_RCS_QUAD_RADIUS_M, 0, 0],
    forceDirBody: [0, 1, 0],
    channel: AgcChannelIds.CHAN_ROLLJETS,
    bitMask: 1 << 0,
  },
  {
    id: "SM-Q1-R",
    quad: 1,
    basePos: [SM_RCS_QUAD_RADIUS_M, 0, 0],
    forceDirBody: [0, -1, 0],
    channel: AgcChannelIds.CHAN_ROLLJETS,
    bitMask: 1 << 1,
  },
  // Quad 2 (+Y port)
  {
    id: "SM-Q2-F",
    quad: 2,
    basePos: [0, SM_RCS_QUAD_RADIUS_M, 0],
    forceDirBody: [0, 0, 1],
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: 1 << 2,
  },
  {
    id: "SM-Q2-A",
    quad: 2,
    basePos: [0, SM_RCS_QUAD_RADIUS_M, 0],
    forceDirBody: [0, 0, -1],
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: 1 << 3,
  },
  {
    id: "SM-Q2-L",
    quad: 2,
    basePos: [0, SM_RCS_QUAD_RADIUS_M, 0],
    forceDirBody: [-1, 0, 0],
    channel: AgcChannelIds.CHAN_ROLLJETS,
    bitMask: 1 << 2,
  },
  {
    id: "SM-Q2-R",
    quad: 2,
    basePos: [0, SM_RCS_QUAD_RADIUS_M, 0],
    forceDirBody: [1, 0, 0],
    channel: AgcChannelIds.CHAN_ROLLJETS,
    bitMask: 1 << 3,
  },
  // Quad 3 (-X ventral)
  {
    id: "SM-Q3-F",
    quad: 3,
    basePos: [-SM_RCS_QUAD_RADIUS_M, 0, 0],
    forceDirBody: [0, 0, 1],
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: 1 << 4,
  },
  {
    id: "SM-Q3-A",
    quad: 3,
    basePos: [-SM_RCS_QUAD_RADIUS_M, 0, 0],
    forceDirBody: [0, 0, -1],
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: 1 << 5,
  },
  {
    id: "SM-Q3-L",
    quad: 3,
    basePos: [-SM_RCS_QUAD_RADIUS_M, 0, 0],
    forceDirBody: [0, -1, 0],
    channel: AgcChannelIds.CHAN_ROLLJETS,
    bitMask: 1 << 4,
  },
  {
    id: "SM-Q3-R",
    quad: 3,
    basePos: [-SM_RCS_QUAD_RADIUS_M, 0, 0],
    forceDirBody: [0, 1, 0],
    channel: AgcChannelIds.CHAN_ROLLJETS,
    bitMask: 1 << 5,
  },
  // Quad 4 (-Y starboard)
  {
    id: "SM-Q4-F",
    quad: 4,
    basePos: [0, -SM_RCS_QUAD_RADIUS_M, 0],
    forceDirBody: [0, 0, 1],
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: 1 << 6,
  },
  {
    id: "SM-Q4-A",
    quad: 4,
    basePos: [0, -SM_RCS_QUAD_RADIUS_M, 0],
    forceDirBody: [0, 0, -1],
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: 1 << 7,
  },
  {
    id: "SM-Q4-L",
    quad: 4,
    basePos: [0, -SM_RCS_QUAD_RADIUS_M, 0],
    forceDirBody: [1, 0, 0],
    channel: AgcChannelIds.CHAN_ROLLJETS,
    bitMask: 1 << 6,
  },
  {
    id: "SM-Q4-R",
    quad: 4,
    basePos: [0, -SM_RCS_QUAD_RADIUS_M, 0],
    forceDirBody: [-1, 0, 0],
    channel: AgcChannelIds.CHAN_ROLLJETS,
    bitMask: 1 << 7,
  },
];

export function createInitialSmRcsJets(stackConfig: CislunarStackConfig): RcsJetState[] {
  const zQuad = (stackConfig === "SIVB_STACK" ? 27.0 : 0.0) + SM_RCS_QUAD_Z_OFFSET_M;
  return SM_RCS_BLUEPRINTS.map((bp) => ({
    id: bp.id,
    quad: bp.quad,
    positionBodyM: [bp.basePos[0], bp.basePos[1], zQuad],
    forceDirBody: bp.forceDirBody,
    thrustN: 0,
    firing: false,
    dutyCycle: 0,
    pulseCount: 0,
    channel: bp.channel,
    bitMask: bp.bitMask,
  }));
}

/**
 * Allocate desired body-frame RCS torque and translation onto the 16 SM R-4D thrusters,
 * returning physically clamped net force/torque, propellant mass flow, and updated jet states.
 */
function evaluateSmRcs(
  prevJets: readonly RcsJetState[],
  stackConfig: CislunarStackConfig,
  torqueCmdNm: Vec3,
  transCmdN: Vec3,
  smRcsPropKg: number,
  dtSec: number
): {
  readonly jets: RcsJetState[];
  readonly appliedForceBodyN: Vec3;
  readonly appliedTorqueBodyNm: Vec3;
  readonly massFlowKgPerSec: number;
} {
  const zQuad = (stackConfig === "SIVB_STACK" ? 27.0 : 0.0) + SM_RCS_QUAD_Z_OFFSET_M;
  const fJet = CSM_SPEC.smRcsJetThrustN; // 445 N
  const rQuad = SM_RCS_QUAD_RADIUS_M;

  // Max physical pure-couple torque authority:
  // Pitch/Yaw: 2 jets on opposite quads x 445 N x 1.98 m = 1,762.2 N*m
  // Roll: 4 tangential jets x 445 N x 1.98 m = 3,524.4 N*m
  // S-IVB APS roll/pitch/yaw authority during SIVB_STACK is larger (auxiliary ullage/attitude jets)
  const scaleMult = stackConfig === "SIVB_STACK" ? 6.0 : 1.0;
  const maxTorqueXY = 2 * fJet * rQuad * scaleMult;
  const maxTorqueZ = 4 * fJet * rQuad * scaleMult;
  const maxTransZ = 4 * fJet;
  const maxTransXY = 2 * fJet;

  // Deadband thresholds for solenoid firing so no reactionless torque/force is ever applied
  const tThresh = 15;
  const fThresh = 25;

  const hasProp = smRcsPropKg > 1e-6;
  const rawTx = hasProp ? clamp(finiteOrZero(torqueCmdNm[0]), -maxTorqueXY, maxTorqueXY) : 0;
  const rawTy = hasProp ? clamp(finiteOrZero(torqueCmdNm[1]), -maxTorqueXY, maxTorqueXY) : 0;
  const rawTz = hasProp ? clamp(finiteOrZero(torqueCmdNm[2]), -maxTorqueZ, maxTorqueZ) : 0;

  const rawFx = hasProp ? clamp(finiteOrZero(transCmdN[0]), -maxTransXY, maxTransXY) : 0;
  const rawFy = hasProp ? clamp(finiteOrZero(transCmdN[1]), -maxTransXY, maxTransXY) : 0;
  const rawFz = hasProp ? clamp(finiteOrZero(transCmdN[2]), -maxTransZ, maxTransZ) : 0;

  const tx = Math.abs(rawTx) > tThresh ? rawTx : 0;
  const ty = Math.abs(rawTy) > tThresh ? rawTy : 0;
  const tz = Math.abs(rawTz) > tThresh ? rawTz : 0;

  const fx = Math.abs(rawFx) > fThresh ? rawFx : 0;
  const fy = Math.abs(rawFy) > fThresh ? rawFy : 0;
  const fz = Math.abs(rawFz) > fThresh ? rawFz : 0;

  const desiredFiring = new Set<string>();
  // +X yaw torque: Q2-F (+Y fires +Z -> +X torque) & Q4-A (-Y fires -Z -> +X torque)
  if (tx > tThresh) {
    desiredFiring.add("SM-Q2-F");
    desiredFiring.add("SM-Q4-A");
  } else if (tx < -tThresh) {
    desiredFiring.add("SM-Q2-A");
    desiredFiring.add("SM-Q4-F");
  }
  // +Y pitch torque: Q1-A (+X fires -Z -> +Y torque) & Q3-F (-X fires +Z -> +Y torque)
  if (ty > tThresh) {
    desiredFiring.add("SM-Q1-A");
    desiredFiring.add("SM-Q3-F");
  } else if (ty < -tThresh) {
    desiredFiring.add("SM-Q1-F");
    desiredFiring.add("SM-Q3-A");
  }
  // +Z roll torque (CCW about +Z): Q1-L, Q2-L, Q3-L, Q4-L
  if (tz > tThresh) {
    desiredFiring.add("SM-Q1-L");
    desiredFiring.add("SM-Q2-L");
    desiredFiring.add("SM-Q3-L");
    desiredFiring.add("SM-Q4-L");
  } else if (tz < -tThresh) {
    desiredFiring.add("SM-Q1-R");
    desiredFiring.add("SM-Q2-R");
    desiredFiring.add("SM-Q3-R");
    desiredFiring.add("SM-Q4-R");
  }
  // Linear translation (+Z fore, -Z aft, +-X, +-Y)
  if (fz > fThresh) {
    desiredFiring.add("SM-Q1-F");
    desiredFiring.add("SM-Q2-F");
    desiredFiring.add("SM-Q3-F");
    desiredFiring.add("SM-Q4-F");
  } else if (fz < -fThresh) {
    desiredFiring.add("SM-Q1-A");
    desiredFiring.add("SM-Q2-A");
    desiredFiring.add("SM-Q3-A");
    desiredFiring.add("SM-Q4-A");
  }
  if (fx > fThresh) {
    desiredFiring.add("SM-Q2-R");
    desiredFiring.add("SM-Q4-L");
  } else if (fx < -fThresh) {
    desiredFiring.add("SM-Q2-L");
    desiredFiring.add("SM-Q4-R");
  }
  if (fy > fThresh) {
    desiredFiring.add("SM-Q1-L");
    desiredFiring.add("SM-Q3-R");
  } else if (fy < -fThresh) {
    desiredFiring.add("SM-Q1-R");
    desiredFiring.add("SM-Q3-L");
  }

  const alpha = dtSec > 0 ? clamp(dtSec / 0.15, 0, 1) : 1;
  const jets: RcsJetState[] = new Array<RcsJetState>(SM_RCS_BLUEPRINTS.length);
  let activeCount = 0;

  for (let i = 0; i < SM_RCS_BLUEPRINTS.length; i++) {
    const bp = SM_RCS_BLUEPRINTS[i];
    const prev = prevJets[i];
    const firing = hasProp && desiredFiring.has(bp.id);
    if (firing) activeCount++;
    const pulseCount = (prev?.pulseCount ?? 0) + (firing && !prev?.firing ? 1 : 0);
    const prevDuty = prev?.dutyCycle ?? 0;
    const dutyCycle = prevDuty + ((firing ? 1 : 0) - prevDuty) * alpha;
    jets[i] = {
      id: bp.id,
      quad: bp.quad,
      positionBodyM: [bp.basePos[0], bp.basePos[1], zQuad],
      forceDirBody: bp.forceDirBody,
      thrustN: firing ? fJet : 0,
      firing,
      dutyCycle,
      pulseCount,
      channel: bp.channel,
      bitMask: bp.bitMask,
    };
  }

  // Exact proportional mass flow bounded by active jet count
  const equivForceN =
    Math.abs(fx) +
    Math.abs(fy) +
    Math.abs(fz) +
    (Math.abs(tx) + Math.abs(ty) + Math.abs(tz)) / rQuad;
  const massFlowKgPerSec =
    hasProp && activeCount > 0
      ? Math.min(
          activeCount * SM_RCS_MASS_FLOW_PER_JET_KG_S,
          equivForceN / (CSM_SPEC.smRcsIspVacSec * STANDARD_G0)
        )
      : 0;

  return {
    jets,
    appliedForceBodyN: [fx, fy, fz],
    appliedTorqueBodyNm: [tx, ty, tz],
    massFlowKgPerSec,
  };
}

// ---------------------------------------------------------------------------
// Real-Time 3-Body Perilune & Orbital Arc Predictor
// ---------------------------------------------------------------------------

function rk4PointMass3BodyStep(
  pos: Vec3,
  vel: Vec3,
  t: number,
  h: number,
  perturbations: Pick<PerturbationConfig, "j2Gravity">,
  moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE
): { readonly pos: Vec3; readonly vel: Vec3 } {
  const halfH = 0.5 * h;
  const a1 = computeCislunarGravityEci(pos, t, perturbations, moonPlane);
  const p2 = vecAddScaled(pos, vel, halfH);
  const v2 = vecAddScaled(vel, a1, halfH);
  const a2 = computeCislunarGravityEci(p2, t + halfH, perturbations, moonPlane);

  const p3 = vecAddScaled(pos, v2, halfH);
  const v3 = vecAddScaled(vel, a2, halfH);
  const a3 = computeCislunarGravityEci(p3, t + halfH, perturbations, moonPlane);

  const p4 = vecAddScaled(pos, v3, h);
  const v4 = vecAddScaled(vel, a3, h);
  const a4 = computeCislunarGravityEci(p4, t + h, perturbations, moonPlane);

  return {
    pos: rk4CombineVec3(pos, vel, v2, v3, v4, h),
    vel: rk4CombineVec3(vel, a1, a2, a3, a4, h),
  };
}

function choosePredictorStepSec(
  rEarthM: number,
  rMoonM: number,
  inClosedLunarOrbit: boolean
): number {
  if (inClosedLunarOrbit) {
    return rMoonM < 3_000_000 ? 15 : 30;
  }
  if (rMoonM < 5_000_000) return 10;
  if (rMoonM < 18_000_000) return 30;
  if (rMoonM < 55_000_000) return 90;
  if (rEarthM < 12_000_000) return 20;
  if (rEarthM < 40_000_000) return 60;
  return 240;
}

/**
 * Propagate forward in the Earth–Moon 3-body ECI gravity field to predict upcoming
 * `lunarPeriluneAltM`, `timeToPeriluneSec`, and a smooth `sampleCount`-point trajectory curve
 * (64–96 points, default 80) covering Earth parking orbit, cislunar transfer, or lunar capture ellipse.
 */
export function predictCislunarTrajectoryEci(
  posEciM: Vec3,
  velEciMps: Vec3,
  missionTimeSec: number,
  perturbations: Pick<PerturbationConfig, "j2Gravity">,
  opts?: {
    readonly maxHorizonSec?: number;
    readonly sampleCount?: number;
    readonly moonPlane?: MoonOrbitPlane;
  }
): CislunarTrajectoryPrediction {
  const moonPlane = opts?.moonPlane ?? EQUATORIAL_MOON_PLANE;
  const rawSamples = opts?.sampleCount;
  const sampleCount = clamp(
    Math.round(rawSamples !== undefined && Number.isFinite(rawSamples) ? rawSamples : 80),
    64,
    96
  );
  const defaultHorizon = 96 * 3600;
  const rawHorizon = opts?.maxHorizonSec;
  let horizonSec = Math.max(
    60,
    rawHorizon !== undefined && Number.isFinite(rawHorizon) ? rawHorizon : defaultHorizon
  );

  if (!isFiniteVec3(posEciM) || !isFiniteVec3(velEciMps) || !Number.isFinite(missionTimeSec)) {
    const safePos = sanitizeVec3(posEciM);
    return {
      pointsEciM: Array.from({ length: sampleCount }, () => safePos),
      lunarPeriluneAltM: null,
      timeToPeriluneSec: null,
      entersLunarSoi: false,
    };
  }

  const rEarth0 = vecNorm(posEciM);
  const vEarth0 = vecNorm(velEciMps);
  const moon0 = getMoonStateInPlaneEci(missionTimeSec, moonPlane);
  const rMoon0 = vecDistance(posEciM, moon0.positionEciM);
  const lunarElem0 = computeLunarOrbitElements(posEciM, velEciMps, missionTimeSec, moonPlane);

  // Detect flight regime to select clean prediction horizon
  const inClosedLunarOrbit = rMoon0 < LUNAR_SOI_RADIUS_M && lunarElem0.isClosedOrbit;
  const epsEarth0 = 0.5 * vEarth0 * vEarth0 - EARTH_MU / Math.max(rEarth0, 1);
  let inLowEarthOrbit = false;

  if (inClosedLunarOrbit) {
    const periodLunar =
      2 * Math.PI * Math.sqrt(Math.max(lunarElem0.semiMajorAxisM, MOON_RADIUS) ** 3 / MOON_MU);
    horizonSec = Math.min(horizonSec, clamp(periodLunar * 1.05, 3600, 24 * 3600));
  } else if (epsEarth0 < 0 && rEarth0 < 25_000_000) {
    const aEarth = -EARTH_MU / (2 * epsEarth0);
    const hEarth = vecNorm(vecCross(posEciM, velEciMps));
    const eEarth = Math.sqrt(
      Math.max(0, 1 + (2 * epsEarth0 * hEarth * hEarth) / (EARTH_MU * EARTH_MU))
    );
    const apogeeEarth = aEarth * (1 + eEarth);
    if (apogeeEarth < 120_000_000) {
      inLowEarthOrbit = true;
      const periodEarth = 2 * Math.PI * Math.sqrt(Math.max(aEarth, EARTH_RADIUS) ** 3 / EARTH_MU);
      horizonSec = Math.min(horizonSec, clamp(periodEarth * 1.02, 1800, 12 * 3600));
    }
  }

  const rawPoints: Vec3[] = [posEciM];
  let p = posEciM;
  let v = velEciMps;
  let t = missionTimeSec;
  const tEnd = missionTimeSec + horizonSec;

  let entersLunarSoi = rMoon0 < LUNAR_SOI_RADIUS_M;
  let prevDist = rMoon0;
  let prevPrevDist = rMoon0;
  let prevP = p;
  let prevV = v;
  let prevT = t;

  let minMoonDist = rMoon0;
  let periluneTimeSec: number | null = null;
  let periluneAltM: number | null = null;
  let foundPerilune = false;
  let postPeriluneCoastSec = 0;

  // For closed lunar orbit, find the next local minimum of moon distance
  const maxSteps = 2200;
  for (let step = 0; step < maxSteps && t < tEnd; step++) {
    const moonNow = getMoonStateInPlaneEci(t, moonPlane);
    const rMNow = vecDistance(p, moonNow.positionEciM);
    const rENow = vecNorm(p);
    let h = choosePredictorStepSec(rENow, rMNow, inClosedLunarOrbit);
    if (t + h > tEnd) h = tEnd - t;
    if (h <= 1e-6) break;

    const next = rk4PointMass3BodyStep(p, v, t, h, perturbations, moonPlane);
    const nextT = t + h;
    const moonNext = getMoonStateInPlaneEci(nextT, moonPlane);
    const nextDist = vecDistance(next.pos, moonNext.positionEciM);

    if (nextDist < LUNAR_SOI_RADIUS_M) {
      entersLunarSoi = true;
    }

    // Detect local minimum (perilune) when distance stops decreasing and begins increasing
    if (
      !inLowEarthOrbit &&
      !foundPerilune &&
      step >= 1 &&
      prevDist < prevPrevDist &&
      nextDist > prevDist
    ) {
      if (prevDist < LUNAR_SOI_RADIUS_M * 1.25) {
        // Refine perilune via fine RK4 sub-scan across [prevT, nextT]
        let fineP = prevP;
        let fineV = prevV;
        let fineT = prevT;
        let bestD = prevDist;
        let bestT = t;
        const fineEnd = nextT;
        const fineH = Math.max(0.5, (fineEnd - fineT) / 20);
        while (fineT < fineEnd) {
          const dtF = Math.min(fineH, fineEnd - fineT);
          const fNext = rk4PointMass3BodyStep(fineP, fineV, fineT, dtF, perturbations, moonPlane);
          fineT += dtF;
          fineP = fNext.pos;
          fineV = fNext.vel;
          const fd = vecDistance(fineP, getMoonStateInPlaneEci(fineT, moonPlane).positionEciM);
          if (fd < bestD) {
            bestD = fd;
            bestT = fineT;
          }
        }
        minMoonDist = bestD;
        periluneAltM = bestD - MOON_RADIUS;
        periluneTimeSec = Math.max(0, bestT - missionTimeSec);
        foundPerilune = true;
      }
    }

    if (!foundPerilune && nextDist < minMoonDist) {
      minMoonDist = nextDist;
    }

    prevPrevDist = prevDist;
    prevDist = nextDist;
    prevP = p;
    prevV = v;
    prevT = t;
    p = next.pos;
    v = next.vel;
    t = nextT;
    rawPoints.push(p);

    // Stop cleanly a little past lunar perilune on hyperbolic/transfer approach so arc stays focused
    if (foundPerilune && !inClosedLunarOrbit) {
      postPeriluneCoastSec += h;
      if (postPeriluneCoastSec >= 3_600) {
        break;
      }
    }
  }

  // Resample rawPoints evenly to exact `sampleCount` points
  const pointsEciM: Vec3[] = new Array<Vec3>(sampleCount);
  const lastIdx = rawPoints.length - 1;
  if (lastIdx <= 0) {
    for (let i = 0; i < sampleCount; i++) {
      pointsEciM[i] = posEciM;
    }
  } else {
    for (let i = 0; i < sampleCount; i++) {
      const f = (i / (sampleCount - 1)) * lastIdx;
      const idx0 = Math.floor(f);
      const idx1 = Math.min(lastIdx, idx0 + 1);
      const frac = f - idx0;
      const a = rawPoints[idx0];
      const b = rawPoints[idx1];
      pointsEciM[i] = [
        a[0] + (b[0] - a[0]) * frac,
        a[1] + (b[1] - a[1]) * frac,
        a[2] + (b[2] - a[2]) * frac,
      ];
    }
  }

  return {
    pointsEciM,
    lunarPeriluneAltM: foundPerilune ? periluneAltM : null,
    timeToPeriluneSec: foundPerilune ? periluneTimeSec : null,
    entersLunarSoi,
  };
}

// ---------------------------------------------------------------------------
// Calibrated 5-Preset Initial Conditions (Derived from Exact 3-Body Trajectory)
// ---------------------------------------------------------------------------

interface CalibratedCheckpoint {
  readonly missionTimeSec: number;
  readonly positionEciM: Vec3;
  readonly velocityEciMps: Vec3;
  readonly s4bPropellantKg: number;
}

/**
 * Exact checkpoints along the calibrated `TLI_FULL` -> 280.75 s J-2 TLI -> 3-body coast trajectory,
 * lazily computed once on demand from `CislunarPhysicsEngine` with `DEFAULT_PERTURBATIONS` so
 * all 5 presets (`TLI_FULL`, `TLI_BURN`, `TDE_DOCKING`, `TRANSLUNAR_COAST`, `LOI_BURN`) are
 * guaranteed bit-continuous with the live physics engine!
 */
interface CalibratedPresetCache {
  readonly tliBurn: CalibratedCheckpoint;
  readonly tdeDocking: CalibratedCheckpoint;
  readonly translunarCoast: CalibratedCheckpoint;
  readonly loiBurn: CalibratedCheckpoint;
}

let cachedCalibratedPresets: CalibratedPresetCache | null = null;

function buildTliFullInitialCondition(): CislunarInitialCondition {
  // Circular 185.2 km EPO at [-r0, 0, 0] moving CCW prograde [0, -v0, 0]
  const positionEciM: Vec3 = [-TLI_PARKING_ORBIT_RADIUS_M, 0, 0];
  const velocityEciMps: Vec3 = [0, -TLI_PARKING_ORBIT_SPEED_MPS, 0];
  const attitude = buildCislunarAttitude(velocityEciMps);

  return {
    missionTimeSec: 0,
    getSec: APOLLO_TLI_GET_OFFSET_SEC,
    positionEciM,
    velocityEciMps,
    attitude,
    angularVelocityBodyRadPerSec: ZERO_VEC3,
    stackConfig: "SIVB_STACK",
    activeEngine: "NONE",
    engineIgnited: false,
    s4bPropellantKg: SIVB_TLI_SPEC.initialPropellantKg,
    spsPropellantKg: CSM_SPEC.spsPropellantLoadedKg,
    smRcsPropellantKg: CSM_SPEC.smRcsPropellantInitialKg,
    slaPanelsDeployed: false,
    lmDocked: false,
    ptcRollActive: false,
  };
}

function getCalibratedCheckpoints(): CalibratedPresetCache {
  if (cachedCalibratedPresets) {
    return cachedCalibratedPresets;
  }

  const pert: Pick<PerturbationConfig, "j2Gravity"> = { j2Gravity: true };
  let p: Vec3 = [-TLI_PARKING_ORBIT_RADIUS_M, 0, 0];
  let v: Vec3 = [0, -TLI_PARKING_ORBIT_SPEED_MPS, 0];
  let t = 0;
  let s4bProp = SIVB_TLI_SPEC.initialPropellantKg;

  // 1. Pre-TLI 10 s coast to ignition (t = 10 s)
  const dtBurn = 0.025;
  for (let i = 0; i < Math.round(NOMINAL_TLI_IGNITION_SEC / dtBurn); i++) {
    const next = rk4PointMass3BodyStep(p, v, t, dtBurn, pert);
    p = next.pos;
    v = next.vel;
    t += dtBurn;
  }
  const tliBurn: CalibratedCheckpoint = {
    missionTimeSec: t,
    positionEciM: p,
    velocityEciMps: v,
    s4bPropellantKg: s4bProp,
  };

  // 2. Finite-burn 280.75 s prograde J-2 TLI burn (matching CislunarPhysicsEngine step)
  const mDryStack =
    SIVB_TLI_SPEC.dryMassKg +
    CSM_SPEC.dryMassKg +
    CSM_SPEC.spsPropellantLoadedKg +
    LM_STACK_MASS_KG;
  const mdotJ2 = SIVB_TLI_SPEC.thrustVacN / (SIVB_TLI_SPEC.ispVacSec * STANDARD_G0);
  const burnSteps = Math.round(NOMINAL_TLI_BURN_SEC / dtBurn);
  for (let i = 0; i < burnSteps; i++) {
    const invM = 1 / (mDryStack + s4bProp);
    const vUnit = vecNormalize(v, [0, -1, 0]);
    const aThrust = vecScale(vUnit, SIVB_TLI_SPEC.thrustVacN * invM);
    const halfH = 0.5 * dtBurn;

    const a1 = vecAdd(computeCislunarGravityEci(p, t, pert), aThrust);
    const p2 = vecAddScaled(p, v, halfH);
    const v2 = vecAddScaled(v, a1, halfH);
    const a2 = vecAdd(computeCislunarGravityEci(p2, t + halfH, pert), aThrust);
    const p3 = vecAddScaled(p, v2, halfH);
    const v3 = vecAddScaled(v, a2, halfH);
    const a3 = vecAdd(computeCislunarGravityEci(p3, t + halfH, pert), aThrust);
    const p4 = vecAddScaled(p, v3, dtBurn);
    const v4 = vecAddScaled(v, a3, dtBurn);
    const a4 = vecAdd(computeCislunarGravityEci(p4, t + dtBurn, pert), aThrust);

    p = rk4CombineVec3(p, v, v2, v3, v4, dtBurn);
    v = rk4CombineVec3(v, a1, a2, a3, a4, dtBurn);
    t += dtBurn;
    s4bProp = Math.max(0, s4bProp - mdotJ2 * dtBurn);
  }

  // 3. Coast to TDE_DOCKING (t = 1,800 s), TRANSLUNAR_COAST (t = 36 h), and LOI_BURN (perilune - 600 s)
  const tTdeTarget = 1_800;
  const tCoastTarget = 36 * 3600;
  let tdeDocking: CalibratedCheckpoint | null = null;
  let translunarCoast: CalibratedCheckpoint | null = null;
  const prePeriluneBuffer: CalibratedCheckpoint[] = [];

  let minMoonD = Number.POSITIVE_INFINITY;
  let periluneTime = 0;

  while (t < 90 * 3600) {
    const rE = vecNorm(p);
    const rM = vecDistance(p, getMoonStateEci(t).positionEciM);
    let h = rM < 12_000_000 ? 1.0 : rM < 40_000_000 ? 5.0 : rE < 25_000_000 ? 2.0 : 10.0;

    if (!tdeDocking && t < tTdeTarget && t + h >= tTdeTarget) {
      h = tTdeTarget - t;
    } else if (!translunarCoast && t < tCoastTarget && t + h >= tCoastTarget) {
      h = tCoastTarget - t;
    }

    const next = rk4PointMass3BodyStep(p, v, t, h, pert);
    p = next.pos;
    v = next.vel;
    t += h;

    if (!tdeDocking && t >= tTdeTarget - 1e-6) {
      tdeDocking = {
        missionTimeSec: t,
        positionEciM: p,
        velocityEciMps: v,
        s4bPropellantKg: s4bProp,
      };
    }
    if (!translunarCoast && t >= tCoastTarget - 1e-6) {
      translunarCoast = {
        missionTimeSec: t,
        positionEciM: p,
        velocityEciMps: v,
        s4bPropellantKg: s4bProp,
      };
    }

    const dNow = vecDistance(p, getMoonStateEci(t).positionEciM);
    if (dNow < 10_000_000) {
      prePeriluneBuffer.push({
        missionTimeSec: t,
        positionEciM: p,
        velocityEciMps: v,
        s4bPropellantKg: s4bProp,
      });
    }
    if (dNow < minMoonD) {
      minMoonD = dNow;
      periluneTime = t;
    }
    if (dNow > minMoonD + 2_000_000 && minMoonD < 60_000_000) {
      break;
    }
  }

  const loiTargetTime = periluneTime - 600;
  let loiBurn = prePeriluneBuffer[0] ?? {
    missionTimeSec: t,
    positionEciM: p,
    velocityEciMps: v,
    s4bPropellantKg: s4bProp,
  };
  for (const cp of prePeriluneBuffer) {
    if (cp.missionTimeSec >= loiTargetTime) {
      loiBurn = cp;
      break;
    }
  }

  cachedCalibratedPresets = {
    tliBurn,
    tdeDocking: tdeDocking ?? tliBurn,
    translunarCoast: translunarCoast ?? tliBurn,
    loiBurn,
  };
  return cachedCalibratedPresets;
}

/**
 * Construct authentic, physically continuous initial 6-DOF conditions for all 5
 * Apollo 11 Cislunar scenario presets along the calibrated 3-body Earth–Moon trajectory.
 */
export function createCislunarPresetInitialCondition(
  preset: CislunarScenarioPreset
): CislunarInitialCondition {
  if (preset === "TLI_FULL") {
    return buildTliFullInitialCondition();
  }

  const cp = getCalibratedCheckpoints();

  switch (preset) {
    case "TLI_BURN":
      return {
        missionTimeSec: cp.tliBurn.missionTimeSec,
        getSec: APOLLO_TLI_GET_OFFSET_SEC + cp.tliBurn.missionTimeSec,
        positionEciM: cp.tliBurn.positionEciM,
        velocityEciMps: cp.tliBurn.velocityEciMps,
        attitude: buildCislunarAttitude(cp.tliBurn.velocityEciMps),
        angularVelocityBodyRadPerSec: ZERO_VEC3,
        stackConfig: "SIVB_STACK",
        activeEngine: "J2_TLI",
        engineIgnited: true,
        s4bPropellantKg: cp.tliBurn.s4bPropellantKg,
        spsPropellantKg: CSM_SPEC.spsPropellantLoadedKg,
        smRcsPropellantKg: CSM_SPEC.smRcsPropellantInitialKg,
        slaPanelsDeployed: false,
        lmDocked: false,
        ptcRollActive: false,
      };

    case "TDE_DOCKING": {
      // CSM separated 22 m ahead of S-IVB/LM along prograde, pitched 180 deg nose-to-LM for docking
      const vDir = vecNormalize(cp.tdeDocking.velocityEciMps, [1, 0, 0]);
      const csmAttitude = buildCislunarAttitude(vecScale(vDir, -1));
      const s4bAttitude = buildCislunarAttitude(vDir);
      const s4bPos = vecAddScaled(cp.tdeDocking.positionEciM, vDir, -22.0);
      const lmPos = vecAddScaled(cp.tdeDocking.positionEciM, vDir, -16.0);

      return {
        missionTimeSec: cp.tdeDocking.missionTimeSec,
        getSec: APOLLO_TLI_GET_OFFSET_SEC + cp.tdeDocking.missionTimeSec,
        positionEciM: cp.tdeDocking.positionEciM,
        velocityEciMps: cp.tdeDocking.velocityEciMps,
        attitude: csmAttitude,
        angularVelocityBodyRadPerSec: ZERO_VEC3,
        stackConfig: "CSM_FREE_TDE",
        activeEngine: "NONE",
        engineIgnited: false,
        s4bPropellantKg: cp.tdeDocking.s4bPropellantKg,
        spsPropellantKg: CSM_SPEC.spsPropellantLoadedKg,
        smRcsPropellantKg: CSM_SPEC.smRcsPropellantInitialKg - 15,
        slaPanelsDeployed: true,
        lmDocked: false,
        ptcRollActive: false,
        companions: [
          {
            id: "s4b-spent",
            label: "S-IVB Third Stage",
            vehicleModel: "SATURN_V",
            positionEciM: s4bPos,
            velocityEciMps: cp.tdeDocking.velocityEciMps,
            attitude: s4bAttitude,
            omegaBody: ZERO_VEC3,
          },
          {
            id: "lm-eagle-stowed",
            label: "LM-5 Eagle (SLA Stowed)",
            vehicleModel: "LM_EAGLE_DESCENT",
            positionEciM: lmPos,
            velocityEciMps: cp.tdeDocking.velocityEciMps,
            attitude: s4bAttitude,
            omegaBody: ZERO_VEC3,
          },
        ],
      };
    }

    case "TRANSLUNAR_COAST":
      return {
        missionTimeSec: cp.translunarCoast.missionTimeSec,
        getSec: APOLLO_TLI_GET_OFFSET_SEC + cp.translunarCoast.missionTimeSec,
        positionEciM: cp.translunarCoast.positionEciM,
        velocityEciMps: cp.translunarCoast.velocityEciMps,
        attitude: buildCislunarAttitude(cp.translunarCoast.velocityEciMps),
        angularVelocityBodyRadPerSec: [0, 0, DEFAULT_PTC_ROLL_RATE_RAD_S],
        stackConfig: "CSM_LM_DOCKED",
        activeEngine: "NONE",
        engineIgnited: false,
        s4bPropellantKg: 0,
        spsPropellantKg: CSM_SPEC.spsPropellantLoadedKg,
        smRcsPropellantKg: CSM_SPEC.smRcsPropellantInitialKg - 40,
        slaPanelsDeployed: true,
        lmDocked: true,
        ptcRollActive: true,
      };

    case "LOI_BURN": {
      const moon = getMoonStateEci(cp.loiBurn.missionTimeSec);
      const vRelMoon = vecSub(cp.loiBurn.velocityEciMps, moon.velocityEciMps);
      // Align +Z SPS thrust axis retrograde (opposite Moon-relative velocity) ready for LOI-1
      const retroAttitude = buildCislunarAttitude(vecScale(vRelMoon, -1));
      return {
        missionTimeSec: cp.loiBurn.missionTimeSec,
        getSec: APOLLO_TLI_GET_OFFSET_SEC + cp.loiBurn.missionTimeSec,
        positionEciM: cp.loiBurn.positionEciM,
        velocityEciMps: cp.loiBurn.velocityEciMps,
        attitude: retroAttitude,
        angularVelocityBodyRadPerSec: ZERO_VEC3,
        stackConfig: "CSM_LM_DOCKED",
        activeEngine: "SPS",
        engineIgnited: false,
        s4bPropellantKg: 0,
        spsPropellantKg: CSM_SPEC.spsPropellantLoadedKg,
        smRcsPropellantKg: CSM_SPEC.smRcsPropellantInitialKg - 55,
        slaPanelsDeployed: true,
        lmDocked: true,
        ptcRollActive: false,
      };
    }
  }
}

// ---------------------------------------------------------------------------
// Internal Companion & Numeric Helpers
// ---------------------------------------------------------------------------

interface TrackedCislunarCompanion {
  id: string;
  label: string;
  vehicleModel: "SATURN_V" | "LM_EAGLE_DESCENT";
  posEci: Vec3;
  velEci: Vec3;
  attitude: Quat;
  omegaBody: Vec3;
}

function finiteOrZero(value: number): number {
  return Number.isFinite(value) ? value : 0;
}

function isFiniteVec3(v: Vec3): boolean {
  return Number.isFinite(v[0]) && Number.isFinite(v[1]) && Number.isFinite(v[2]);
}

function sanitizeVec3(v: Vec3): Vec3 {
  return [finiteOrZero(v[0]), finiteOrZero(v[1]), finiteOrZero(v[2])];
}

function sanitizeQuat(q: Quat): Quat {
  if (
    !Number.isFinite(q[0]) ||
    !Number.isFinite(q[1]) ||
    !Number.isFinite(q[2]) ||
    !Number.isFinite(q[3])
  ) {
    return IDENTITY_QUAT;
  }
  return quatNormalize(q);
}

// ---------------------------------------------------------------------------
// CislunarPhysicsEngine
// ---------------------------------------------------------------------------

/**
 * High-fidelity float64 6-DOF Earth–Moon 3-Body Cislunar physics engine.
 */
export class CislunarPhysicsEngine {
  private missionTimeSec = 0;
  private getSec = APOLLO_TLI_GET_OFFSET_SEC;

  private posEci: Vec3 = ZERO_VEC3;
  private velEci: Vec3 = ZERO_VEC3;
  private accelEci: Vec3 = ZERO_VEC3;
  private attitude: Quat = IDENTITY_QUAT;
  private omegaBody: Vec3 = ZERO_VEC3;

  private stackConfig: CislunarStackConfig = "SIVB_STACK";
  private activeEngine: CislunarEngineId = "NONE";
  private engineIgnited = false;
  private throttleCmd = 0;
  private engineThrustN = 0;
  private engineMassFlowKgPerSec = 0;
  private engineIspSec = 0;
  private gimbalPitchRad = 0;
  private gimbalYawRad = 0;

  private s4bPropKg = SIVB_TLI_SPEC.initialPropellantKg;
  private s4bPropInitKg = SIVB_TLI_SPEC.initialPropellantKg;
  private s4bDryMassKg = SIVB_TLI_SPEC.dryMassKg;
  private spsPropKg = CSM_SPEC.spsPropellantLoadedKg;
  private smRcsPropKg = CSM_SPEC.smRcsPropellantInitialKg;

  private slaPanelsDeployed = false;
  private lmDocked = false;
  private vgoMps = 0;
  private burnDurationSec = 0;
  private ptcRollActive = false;
  private coastIntegratorActive = false;

  private mass!: MassProperties;
  private imu!: ImuState;
  private rcsJets: RcsJetState[] = [];
  private companions: TrackedCislunarCompanion[] = [];
  private perturbations: PerturbationConfig;
  private moonPlane: MoonOrbitPlane;

  // Cached 3-body perilune prediction (refreshed on state change)
  private cachedPrediction: CislunarTrajectoryPrediction | null = null;
  private predictionDirty = true;

  constructor(
    presetOrInit: CislunarScenarioPreset | CislunarInitialCondition = "TLI_FULL",
    perturbations: Partial<PerturbationConfig> = {},
    moonPlane: MoonOrbitPlane = EQUATORIAL_MOON_PLANE
  ) {
    this.perturbations = { ...DEFAULT_PERTURBATIONS, ...perturbations };
    if (typeof presetOrInit === "string") {
      // Standalone calibrated cislunar presets always operate in the equatorial Moon plane.
      this.moonPlane = EQUATORIAL_MOON_PLANE;
      this.loadPreset(presetOrInit);
    } else {
      this.moonPlane = moonPlane;
      this.resetFromInitialCondition(presetOrInit);
    }
  }

  /** Get active 3D lunar orbital plane in `EARTH_INERTIAL`. */
  getMoonPlane(): MoonOrbitPlane {
    return this.moonPlane;
  }

  /**
   * Resume cislunar 3-body physics directly from an exact converted ECI state (e.g. Saturn V
   * SECO-1 handoff) with optional 3D `moonPlane`, preserving exact position, velocity, attitude,
   * angular rate, GET, and actual residual propellants with zero resets.
   */
  resetFromExactEciState(
    init: CislunarInitialCondition,
    moonPlane?: MoonOrbitPlane
  ): CislunarStepResult {
    if (moonPlane) {
      this.moonPlane = moonPlane;
    }
    return this.resetFromInitialCondition(init);
  }

  /** Update perturbation switches live without resetting vehicle state. */
  setPerturbations(patch: Partial<PerturbationConfig>): void {
    this.perturbations = { ...this.perturbations, ...patch };
    this.recomputeMass();
    this.predictionDirty = true;
  }

  /** Get active perturbation configuration. */
  getPerturbations(): PerturbationConfig {
    return { ...this.perturbations };
  }

  /** Reset simulation to one of the 5 calibrated Apollo 11 Cislunar presets (equatorial plane). */
  loadPreset(preset: CislunarScenarioPreset): CislunarStepResult {
    this.moonPlane = EQUATORIAL_MOON_PLANE;
    return this.resetFromInitialCondition(createCislunarPresetInitialCondition(preset));
  }

  /** Reset simulation to an explicit 6-DOF cislunar initial condition. */
  resetFromInitialCondition(init: CislunarInitialCondition): CislunarStepResult {
    this.missionTimeSec = finiteOrZero(init.missionTimeSec);
    this.getSec = finiteOrZero(init.getSec);

    this.posEci = sanitizeVec3(init.positionEciM);
    this.velEci = sanitizeVec3(init.velocityEciMps);
    this.accelEci = computeCislunarGravityEci(
      this.posEci,
      this.missionTimeSec,
      this.perturbations,
      this.moonPlane
    );
    this.attitude = sanitizeQuat(init.attitude);
    this.omegaBody = sanitizeVec3(init.angularVelocityBodyRadPerSec);

    this.stackConfig = init.stackConfig;
    this.activeEngine = init.activeEngine;
    this.engineIgnited = init.engineIgnited;
    this.throttleCmd = init.engineIgnited ? 1 : 0;
    this.gimbalPitchRad = 0;
    this.gimbalYawRad = 0;

    this.s4bPropKg = clamp(
      finiteOrZero(init.s4bPropellantKg),
      0,
      SATURN_V_STAGES[2].propellantMassKg
    );
    this.s4bPropInitKg = Math.max(SIVB_TLI_SPEC.initialPropellantKg, this.s4bPropKg);
    this.s4bDryMassKg =
      init.s4bDryMassKg !== undefined && Number.isFinite(init.s4bDryMassKg) && init.s4bDryMassKg > 0
        ? init.s4bDryMassKg
        : SIVB_TLI_SPEC.dryMassKg;
    this.spsPropKg = clamp(finiteOrZero(init.spsPropellantKg), 0, CSM_SPEC.spsPropellantCapacityKg);
    this.smRcsPropKg = clamp(
      finiteOrZero(init.smRcsPropellantKg),
      0,
      CSM_SPEC.smRcsPropellantInitialKg
    );

    this.slaPanelsDeployed = init.slaPanelsDeployed;
    this.lmDocked = init.lmDocked;
    this.vgoMps = 0;
    this.burnDurationSec = 0;
    this.ptcRollActive = init.ptcRollActive;
    this.coastIntegratorActive = false;

    this.companions = (init.companions ?? []).map((c) => ({
      id: c.id,
      label: c.label,
      vehicleModel: c.vehicleModel,
      posEci: sanitizeVec3(c.positionEciM),
      velEci: sanitizeVec3(c.velocityEciMps),
      attitude: sanitizeQuat(c.attitude),
      omegaBody: sanitizeVec3(c.omegaBody),
    }));

    this.recomputeMass();
    this.rcsJets = createInitialSmRcsJets(this.stackConfig);
    this.evaluateMainPropulsion(this.activeEngine, this.engineIgnited, this.throttleCmd);
    this.imu = createInitialImuState(this.attitude, this.omegaBody, CISLUNAR_REFSMMAT_TRANSPOSE);
    this.predictionDirty = true;
    this.predictTrajectory();

    return this.getSnapshot();
  }

  /**
   * Align spacecraft attitude quaternion directly (useful for open-loop verification or
   * initialization without perturbing orbital position/velocity).
   */
  setAttitude(attitude: Quat, omegaBodyRadPerSec: Vec3 = ZERO_VEC3): void {
    this.attitude = sanitizeQuat(attitude);
    this.omegaBody = sanitizeVec3(omegaBodyRadPerSec);
  }

  /**
   * Full 6-DOF RK4 rigid-body step (`0.025 s` ticks during burns, TD&E docking, and fine inspection).
   * Updates main propulsion, 16-jet SM RCS, IMU PIPA/CDU, stack reconfiguration, and companions.
   */
  step(
    dtSec: number,
    cmd: CislunarActuatorCommand = IDLE_CISLUNAR_ACTUATOR_COMMAND
  ): CislunarStepResult {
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
      const subPipa = this.stepSingleRigidSubstep(h, cmd);
      pipaDx += subPipa[0];
      pipaDy += subPipa[1];
      pipaDz += subPipa[2];
    }

    this.coastIntegratorActive = false;
    this.predictionDirty = true;
    this.advanceCachedPeriluneClock(dtSec);

    const snap = this.getSnapshot(false);
    return {
      ...snap,
      pipaDeltaPulses: [pipaDx, pipaDy, pipaDz],
    };
  }

  /**
   * High-speed deterministic 3-body RK4 orbital coast step (e.g. `dtSec = 10.0 s` in deep space)
   * with moving-Moon gravity evaluated at `t`, `t + h/2`, `t + h`, zero thrust, and smooth
   * Passive Thermal Control (PTC) roll.
   */
  stepCoast(dtSec: number, opts?: CislunarCoastOptions): CislunarStepResult {
    if (!Number.isFinite(dtSec) || dtSec <= 0) {
      return this.getSnapshot();
    }

    // Ensure main engine and RCS are off during unpowered coast
    this.activeEngine = "NONE";
    this.engineIgnited = false;
    this.throttleCmd = 0;
    this.engineThrustN = 0;
    this.engineMassFlowKgPerSec = 0;
    this.engineIspSec = 0;
    this.gimbalPitchRad = 0;
    this.gimbalYawRad = 0;
    this.vgoMps = 0;
    this.ptcRollActive = opts?.ptcRollActive ?? true;
    const ptcRate = this.ptcRollActive
      ? finiteOrZero(opts?.ptcRollRateRadPerSec ?? DEFAULT_PTC_ROLL_RATE_RAD_S)
      : 0;
    this.omegaBody = [0, 0, ptcRate];

    // Turn off any active RCS plume flags cleanly
    for (let i = 0; i < this.rcsJets.length; i++) {
      if (this.rcsJets[i].firing || this.rcsJets[i].dutyCycle > 0) {
        this.rcsJets[i] = {
          ...this.rcsJets[i],
          firing: false,
          thrustN: 0,
          dutyCycle: 0,
        };
      }
    }

    let remaining = dtSec;
    while (remaining > 1e-9) {
      const rE = vecNorm(this.posEci);
      const rM = vecDistance(
        this.posEci,
        getMoonStateInPlaneEci(this.missionTimeSec, this.moonPlane).positionEciM
      );
      const maxH = rM < 12_000_000 ? 1.0 : rM < 40_000_000 ? 5.0 : rE < 25_000_000 ? 2.0 : 10.0;
      const h = Math.min(remaining, maxH);

      const next = rk4PointMass3BodyStep(
        this.posEci,
        this.velEci,
        this.missionTimeSec,
        h,
        this.perturbations,
        this.moonPlane
      );
      this.posEci = next.pos;
      this.velEci = next.vel;

      // Analytic unit-norm PTC roll about body +Z (zero quaternion drift over 75h coast)
      if (Math.abs(ptcRate) > 1e-12) {
        this.attitude = quatNormalize(
          quatMul(this.attitude, quatFromAxisAngle([0, 0, 1], ptcRate * h))
        );
      }

      // Propagate ballistic companions under identical 3-body RK4 gravity
      this.stepCompanions3Body(h, this.missionTimeSec);

      this.missionTimeSec += h;
      this.getSec += h;
      remaining -= h;
    }

    this.accelEci = computeCislunarGravityEci(
      this.posEci,
      this.missionTimeSec,
      this.perturbations,
      this.moonPlane
    );
    const imuStep = stepImu(
      this.imu,
      ZERO_VEC3,
      this.attitude,
      this.omegaBody,
      dtSec,
      CISLUNAR_REFSMMAT_TRANSPOSE
    );
    this.imu = imuStep.imu;
    this.coastIntegratorActive = true;
    this.predictionDirty = true;
    this.advanceCachedPeriluneClock(dtSec);

    return this.getSnapshot(false);
  }

  private advanceCachedPeriluneClock(dtSec: number): void {
    if (this.cachedPrediction && this.cachedPrediction.timeToPeriluneSec !== null) {
      const nextT = this.cachedPrediction.timeToPeriluneSec - dtSec;
      this.cachedPrediction = {
        ...this.cachedPrediction,
        timeToPeriluneSec: nextT >= 0 ? nextT : null,
      };
    }
  }

  /** Compute (or return cached) 3-body perilune & 80-point ECI trajectory prediction. */
  predictTrajectory(sampleCount = 80): CislunarTrajectoryPrediction {
    if (
      !this.predictionDirty &&
      this.cachedPrediction &&
      this.cachedPrediction.pointsEciM.length === sampleCount
    ) {
      return this.cachedPrediction;
    }
    const pred = predictCislunarTrajectoryEci(
      this.posEci,
      this.velEci,
      this.missionTimeSec,
      this.perturbations,
      { sampleCount, moonPlane: this.moonPlane }
    );
    this.cachedPrediction = pred;
    this.predictionDirty = false;
    return pred;
  }

  /** Produce an immutable telemetry snapshot of the current 6-DOF cislunar state. */
  getSnapshot(refreshPrediction = false): CislunarStepResult {
    const eulerAnglesRad = quatToEulerZYX(this.attitude);
    const moon = getMoonStateInPlaneEci(this.missionTimeSec, this.moonPlane);

    const earthDistanceM = vecNorm(this.posEci);
    const earthAltitudeM = earthDistanceM - EARTH_RADIUS;
    const earthSpeedMps = vecNorm(this.velEci);

    const moonRelPos = vecSub(this.posEci, moon.positionEciM);
    const moonRelVel = vecSub(this.velEci, moon.velocityEciMps);
    const moonDistanceM = vecNorm(moonRelPos);
    const moonAltitudeM = moonDistanceM - MOON_RADIUS;
    const moonRelativeSpeedMps = vecNorm(moonRelVel);

    const dominantBody: CelestialBodyId = moonDistanceM < LUNAR_SOI_RADIUS_M ? "MOON" : "EARTH";
    const losBehindMoon = isOccultedByMoon(this.posEci, moon.positionEciM);

    // Dominant-body altitude and radial/horizontal speed for universal HUD telemetry
    const activeRelPos = dominantBody === "MOON" ? moonRelPos : this.posEci;
    const activeRelVel = dominantBody === "MOON" ? moonRelVel : this.velEci;
    const activeUp = vecNormalize(activeRelPos, [0, 0, 1]);
    const verticalSpeedMps = vecDot(activeRelVel, activeUp);
    const horizVel = vecAddScaled(activeRelVel, activeUp, -verticalSpeedMps);
    const horizontalSpeedMps = vecNorm(horizVel);
    const altitudeM = dominantBody === "MOON" ? moonAltitudeM : earthAltitudeM;

    // Docking range & closure rate against stowed LM (or S-IVB during TD&E)
    let dockingRangeM = 0;
    let dockingClosureMps = 0;
    if (!this.lmDocked && this.stackConfig === "CSM_FREE_TDE") {
      const target =
        this.companions.find((c) => c.id === "lm-eagle-stowed") ??
        this.companions.find((c) => c.id === "s4b-spent");
      if (target) {
        const relPos = vecSub(target.posEci, this.posEci);
        dockingRangeM = vecNorm(relPos);
        if (dockingRangeM > 1e-6) {
          const losDir = vecScale(relPos, 1 / dockingRangeM);
          // Positive closure rate when CSM moves toward target
          dockingClosureMps = vecDot(vecSub(this.velEci, target.velEci), losDir);
        }
      }
    }

    const pred = refreshPrediction ? this.predictTrajectory() : this.cachedPrediction;

    // Populate PropellantTankState & DpsState for cross-stage HUD/audio compatibility
    const isSivb = this.stackConfig === "SIVB_STACK";
    const activePropKg = isSivb ? this.s4bPropKg : this.spsPropKg;
    const activePropInitKg = isSivb ? this.s4bPropInitKg : CSM_SPEC.spsPropellantLoadedKg;
    const ofRatio = isSivb ? 5.5 : 1.6; // LH2/LOX vs Aerozine-50/N2O4
    const fuelKg = activePropKg / (1 + ofRatio);
    const oxidizerKg = activePropKg - fuelKg;
    const propPct =
      activePropInitKg > 0 ? clamp((activePropKg / activePropInitKg) * 100, 0, 100) : 0;
    const burnSecondsRemaining =
      this.engineMassFlowKgPerSec > 1e-6 ? activePropKg / this.engineMassFlowKgPerSec : 0;

    const propellant: PropellantTankState = {
      dpsFuelKg: fuelKg,
      dpsOxidizerKg: oxidizerKg,
      dpsPropellantTotalKg: activePropKg,
      dpsPropellantInitialKg: activePropInitKg,
      dpsPropellantPct: propPct,
      hoverSecondsRemaining: burnSecondsRemaining,
      rcsPropellantKg: this.smRcsPropKg,
      rcsPropellantInitialKg: CSM_SPEC.smRcsPropellantInitialKg,
      sloshAngleRad: [0, 0],
      lowLevelLight: propPct < 5,
    };

    const dps: DpsState = {
      armed: this.activeEngine !== "NONE",
      ignited: this.engineIgnited && this.engineThrustN > 0,
      throttleCmd: this.throttleCmd,
      throttleActual: this.engineThrustN > 0 ? this.throttleCmd : 0,
      thrustN: this.engineThrustN,
      massFlowKgPerSec: this.engineMassFlowKgPerSec,
      ispSec: this.engineIspSec,
      gimbalPitchRad: this.gimbalPitchRad,
      gimbalRollRad: this.gimbalYawRad,
      gimbalPitchCmdRad: this.gimbalPitchRad,
      gimbalRollCmdRad: this.gimbalYawRad,
      chamberTempK: this.engineThrustN > 0 ? 3150 : 280,
      exhaustPlumeFactor: this.engineThrustN > 0 ? clamp(this.throttleCmd, 0, 1) : 0,
    };

    const state: VehicleState6Dof = {
      missionTimeSec: this.missionTimeSec,
      getSec: this.getSec,
      positionEnuM: this.posEci,
      velocityEnuMps: this.velEci,
      accelerationEnuMps2: this.accelEci,
      attitude: this.attitude,
      angularVelocityBodyRadPerSec: this.omegaBody,
      eulerAnglesRad,
      altitudeM,
      terrainElevationM: 0,
      verticalSpeedMps,
      horizontalSpeedMps,
      slantRangeToTargetM: moonDistanceM,
      downrangeToTargetM: earthDistanceM,
      crossrangeToTargetM: 0,
      mass: this.mass,
      propellant,
      dps,
      rcsJets: this.rcsJets,
      legs: [],
      imu: this.imu,
      radar: EMPTY_CISLUNAR_RADAR,
      contactLight: false,
      touchdownStatus: "IN_FLIGHT",
      touchdownVerticalSpeedMps: null,
      touchdownHorizontalSpeedMps: null,
      touchdownTiltDeg: null,
    };

    const cislunar: CislunarTelemetry = {
      stackConfig: this.stackConfig,
      activeEngine: this.activeEngine,
      engineIgnited: this.engineIgnited && this.engineThrustN > 0,
      engineThrustN: this.engineThrustN,
      engineIspSec: this.engineIspSec,
      gimbalPitchRad: this.gimbalPitchRad,
      gimbalYawRad: this.gimbalYawRad,
      s4bPropellantKg: this.s4bPropKg,
      s4bPropellantInitialKg: this.s4bPropInitKg,
      spsPropellantKg: this.spsPropKg,
      spsPropellantInitialKg: CSM_SPEC.spsPropellantLoadedKg,
      smRcsPropellantKg: this.smRcsPropKg,
      dominantBody,
      earthDistanceM,
      earthAltitudeM,
      earthSpeedMps,
      moonPositionEciM: moon.positionEciM,
      moonVelocityEciMps: moon.velocityEciMps,
      moonDistanceM,
      moonAltitudeM,
      moonRelativeSpeedMps,
      lunarPeriluneAltM: pred?.lunarPeriluneAltM ?? null,
      timeToPeriluneSec: pred?.timeToPeriluneSec ?? null,
      losBehindMoon,
      slaPanelsDeployed: this.slaPanelsDeployed,
      lmDocked: this.lmDocked,
      dockingRangeM,
      dockingClosureMps,
      vgoMps: this.vgoMps,
      burnDurationSec: this.burnDurationSec,
      ptcRollActive: this.ptcRollActive,
      coastIntegratorActive: this.coastIntegratorActive,
    };

    const companionBodies: CompanionBodyState[] = this.companions.map((c) => ({
      id: c.id,
      label: c.label,
      vehicleModel: c.vehicleModel,
      positionM: c.posEci,
      velocityMps: c.velEci,
      attitude: c.attitude,
      docked: false,
    }));

    return {
      state,
      cislunar,
      companionBodies,
      pipaDeltaPulses: ZERO_VEC3,
    };
  }

  // -------------------------------------------------------------------------
  // Internal Physics Substep, Staging/Docking & Propulsion Helpers
  // -------------------------------------------------------------------------

  private recomputeMass(): void {
    this.mass = computeCislunarMassProperties(
      this.stackConfig,
      this.s4bPropKg,
      this.spsPropKg,
      this.smRcsPropKg,
      this.perturbations.cgShiftWithBurn,
      this.s4bDryMassKg
    );
  }

  private handleStackTransitions(cmd: CislunarActuatorCommand): void {
    if (cmd.deploySla) {
      this.slaPanelsDeployed = true;
    }

    // Separate CSM from S-IVB + stowed LM for TD&E transposition
    if (cmd.separateS4b && this.stackConfig === "SIVB_STACK") {
      this.stackConfig = "CSM_FREE_TDE";
      this.slaPanelsDeployed = true;
      this.lmDocked = false;
      this.recomputeMass();

      const bodyZ = quatRotateVec(this.attitude, [0, 0, 1]);
      // Spawn S-IVB and stowed LM slightly aft along -Z with gentle separation drift
      if (!this.companions.some((c) => c.id === "s4b-spent")) {
        this.companions.push({
          id: "s4b-spent",
          label: "S-IVB Third Stage",
          vehicleModel: "SATURN_V",
          posEci: vecAddScaled(this.posEci, bodyZ, -18.0),
          velEci: vecAddScaled(this.velEci, bodyZ, -0.35),
          attitude: this.attitude,
          omegaBody: [0.008, -0.012, 0.005],
        });
      }
      if (!this.companions.some((c) => c.id === "lm-eagle-stowed")) {
        this.companions.push({
          id: "lm-eagle-stowed",
          label: "LM-5 Eagle (SLA Stowed)",
          vehicleModel: "LM_EAGLE_DESCENT",
          posEci: vecAddScaled(this.posEci, bodyZ, -12.0),
          velEci: vecAddScaled(this.velEci, bodyZ, -0.35),
          attitude: this.attitude,
          omegaBody: [0.008, -0.012, 0.005],
        });
      }
    }

    // Dock CSM with LM-5 Eagle and extract from S-IVB
    if (cmd.dockLm && this.stackConfig !== "CSM_LM_DOCKED") {
      const wasSivb = this.stackConfig === "SIVB_STACK";
      this.stackConfig = "CSM_LM_DOCKED";
      this.slaPanelsDeployed = true;
      this.lmDocked = true;
      this.recomputeMass();

      // Remove stowed LM from free companions (now structurally mated to CSM)
      this.companions = this.companions.filter((c) => c.id !== "lm-eagle-stowed");

      const bodyZ = quatRotateVec(this.attitude, [0, 0, 1]);
      const existingS4b = this.companions.find((c) => c.id === "s4b-spent");
      if (existingS4b) {
        // Impart clean extraction relative drift so S-IVB separates steadily from CSM+LM
        const sepDir = vecNormalize(vecSub(existingS4b.posEci, this.posEci), vecScale(bodyZ, -1));
        existingS4b.velEci = vecAddScaled(existingS4b.velEci, sepDir, 0.55);
        existingS4b.omegaBody = [0.015, -0.02, 0.01];
      } else if (wasSivb) {
        this.companions.push({
          id: "s4b-spent",
          label: "S-IVB Third Stage",
          vehicleModel: "SATURN_V",
          posEci: vecAddScaled(this.posEci, bodyZ, -18.0),
          velEci: vecAddScaled(this.velEci, bodyZ, -0.85),
          attitude: this.attitude,
          omegaBody: [0.015, -0.02, 0.01],
        });
      }
    }
  }

  private evaluateMainPropulsion(
    engineId: CislunarEngineId,
    ignited: boolean,
    throttleCmd: number
  ): {
    readonly thrustN: number;
    readonly massFlowKgPerSec: number;
    readonly ispSec: number;
    readonly gimbalMaxRad: number;
  } {
    const prevEngine = this.activeEngine;
    this.activeEngine = engineId;
    if (engineId !== prevEngine) {
      this.burnDurationSec = 0;
    }

    const throttle = ignited ? clamp(finiteOrZero(throttleCmd), 0, 1) : 0;
    this.throttleCmd = throttle;

    if (!ignited || throttle <= 0 || engineId === "NONE") {
      this.engineIgnited = false;
      this.engineThrustN = 0;
      this.engineMassFlowKgPerSec = 0;
      this.engineIspSec = 0;
      return { thrustN: 0, massFlowKgPerSec: 0, ispSec: 0, gimbalMaxRad: 0 };
    }

    if (engineId === "J2_TLI") {
      if (this.stackConfig !== "SIVB_STACK" || this.s4bPropKg <= 0) {
        this.engineIgnited = false;
        this.engineThrustN = 0;
        this.engineMassFlowKgPerSec = 0;
        this.engineIspSec = 0;
        return {
          thrustN: 0,
          massFlowKgPerSec: 0,
          ispSec: 0,
          gimbalMaxRad: SIVB_TLI_SPEC.gimbalMaxRad,
        };
      }
      const thrustN = SIVB_TLI_SPEC.thrustVacN * throttle;
      const massFlowKgPerSec = thrustN / (SIVB_TLI_SPEC.ispVacSec * STANDARD_G0);
      this.engineIgnited = true;
      this.engineThrustN = thrustN;
      this.engineMassFlowKgPerSec = massFlowKgPerSec;
      this.engineIspSec = SIVB_TLI_SPEC.ispVacSec;
      return {
        thrustN,
        massFlowKgPerSec,
        ispSec: SIVB_TLI_SPEC.ispVacSec,
        gimbalMaxRad: SIVB_TLI_SPEC.gimbalMaxRad,
      };
    }

    // SPS main engine
    if (this.stackConfig === "SIVB_STACK" || this.spsPropKg <= 0) {
      this.engineIgnited = false;
      this.engineThrustN = 0;
      this.engineMassFlowKgPerSec = 0;
      this.engineIspSec = 0;
      return { thrustN: 0, massFlowKgPerSec: 0, ispSec: 0, gimbalMaxRad: CSM_SPEC.spsGimbalMaxRad };
    }
    const thrustN = CSM_SPEC.spsThrustVacN * throttle;
    const massFlowKgPerSec = thrustN / (CSM_SPEC.spsIspVacSec * STANDARD_G0);
    this.engineIgnited = true;
    this.engineThrustN = thrustN;
    this.engineMassFlowKgPerSec = massFlowKgPerSec;
    this.engineIspSec = CSM_SPEC.spsIspVacSec;
    return {
      thrustN,
      massFlowKgPerSec,
      ispSec: CSM_SPEC.spsIspVacSec,
      gimbalMaxRad: CSM_SPEC.spsGimbalMaxRad,
    };
  }

  private stepSingleRigidSubstep(h: number, cmd: CislunarActuatorCommand): Vec3 {
    // 1. Handle SLA deployment, S-IVB separation, and LM docking transitions
    this.handleStackTransitions(cmd);
    this.recomputeMass();

    // 2. Optional telemetry pass-throughs
    if (cmd.vgoMps !== undefined) {
      this.vgoMps = Math.max(0, finiteOrZero(cmd.vgoMps));
    }
    if (cmd.ptcRollActive !== undefined) {
      this.ptcRollActive = cmd.ptcRollActive;
    }

    // 3. Evaluate main propulsion (J-2 or SPS)
    const throttle = cmd.throttleCmd ?? (cmd.ignited ? 1 : 0);
    const prop = this.evaluateMainPropulsion(cmd.engineId, cmd.ignited, throttle);

    // 4. Evaluate TVC gimbal force & torque about current CG
    const gp =
      prop.thrustN > 0
        ? clamp(finiteOrZero(cmd.gimbalPitchRad), -prop.gimbalMaxRad, prop.gimbalMaxRad)
        : 0;
    const gy =
      prop.thrustN > 0
        ? clamp(finiteOrZero(cmd.gimbalYawRad), -prop.gimbalMaxRad, prop.gimbalMaxRad)
        : 0;
    this.gimbalPitchRad = gp;
    this.gimbalYawRad = gy;

    const fxThrust = -prop.thrustN * Math.sin(gp) * Math.cos(gy);
    const fyThrust = prop.thrustN * Math.sin(gy);
    const fzThrust = prop.thrustN * Math.cos(gp) * Math.cos(gy);
    const mainForceBody: Vec3 = [fxThrust, fyThrust, fzThrust];

    // Gimbal pivot sits at [0, 0, 0] in body frame -> r_arm = -cgBodyM
    const rArm = vecScale(this.mass.cgBodyM, -1);
    const tvcTorqueBody = vecCross(rArm, mainForceBody);

    // 5. Evaluate 16-jet Service Module RCS
    const rcs = evaluateSmRcs(
      this.rcsJets,
      this.stackConfig,
      cmd.rcsTorqueCmdBodyNm,
      cmd.rcsTranslationCmdBodyN,
      this.smRcsPropKg,
      h
    );
    this.rcsJets = rcs.jets;

    const totalForceBody = vecAdd(mainForceBody, rcs.appliedForceBodyN);
    const totalTorqueBody = vecAdd(tvcTorqueBody, rcs.appliedTorqueBodyNm);

    // 6. Full 6-DOF RK4 rigid-body step with exact moving-Moon gravity at each RK4 stage
    const inertia = buildInertiaMatrix(this.mass.inertiaDiagKgM2, this.mass.inertiaProductsKgM2);
    const invInertia = invertMat3(inertia);
    const invMass = 1 / Math.max(this.mass.totalMassKg, 1);
    const specificForceBody = vecScale(totalForceBody, invMass);

    const t0 = this.missionTimeSec;
    const stageOffsets = [0, 0.5 * h, 0.5 * h, h] as const;
    let stageIdx = 0;

    // Gentle jet damping during powered flight (strictly zero during unpowered coast)
    const armLen = Math.max(1.0, this.mass.cgBodyM[2]);
    const jetDamp = prop.massFlowKgPerSec * armLen * armLen;

    const evaluate = (y: Rigid6DofState): Rigid6DofDerivative => {
      const tStage = t0 + stageOffsets[Math.min(stageIdx, 3)];
      stageIdx++;

      const qUnit = quatNormalize(y.quat);
      const gEci = computeCislunarGravityEci(y.pos, tStage, this.perturbations, this.moonPlane);
      const forceEci = quatRotateVec(qUnit, totalForceBody);
      const totalAccel = vecAddScaled(gEci, forceEci, invMass);

      const netTorque: Vec3 =
        jetDamp > 0
          ? [
              totalTorqueBody[0] - jetDamp * y.omegaBody[0],
              totalTorqueBody[1] - jetDamp * y.omegaBody[1],
              totalTorqueBody[2],
            ]
          : totalTorqueBody;

      const omegaDot = eulerAngularAccel(inertia, invInertia, y.omegaBody, netTorque);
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
        pos: this.posEci,
        vel: this.velEci,
        quat: this.attitude,
        omegaBody: this.omegaBody,
      },
      h,
      evaluate
    );

    this.posEci = rk4.state.pos;
    this.velEci = rk4.state.vel;
    this.attitude = rk4.state.quat;
    this.omegaBody = rk4.state.omegaBody;
    this.accelEci = rk4.avgAccel;

    // 7. Consume exact main-engine & SM RCS propellants
    if (prop.massFlowKgPerSec > 0) {
      const dm = prop.massFlowKgPerSec * h;
      if (this.activeEngine === "J2_TLI") {
        this.s4bPropKg = Math.max(0, this.s4bPropKg - dm);
      } else if (this.activeEngine === "SPS") {
        this.spsPropKg = Math.max(0, this.spsPropKg - dm);
      }
      this.burnDurationSec += h;
    }
    if (rcs.massFlowKgPerSec > 0) {
      this.smRcsPropKg = Math.max(0, this.smRcsPropKg - rcs.massFlowKgPerSec * h);
    }
    this.recomputeMass();

    // 8. Propagate ballistic companions under 3-body gravity
    this.stepCompanions3Body(h, t0);

    // 9. Advance IMU PIPA pulses & CDU gimbal angles
    const imuStep = stepImu(
      this.imu,
      rk4.avgSpecificForceBody,
      this.attitude,
      this.omegaBody,
      h,
      CISLUNAR_REFSMMAT_TRANSPOSE
    );
    this.imu = imuStep.imu;

    // 10. Advance mission & GET clocks
    this.missionTimeSec += h;
    this.getSec += h;

    return imuStep.pipaDeltaPulses;
  }

  private stepCompanions3Body(h: number, tStart: number): void {
    if (this.companions.length === 0) return;

    const stageOffsets = [0, 0.5 * h, 0.5 * h, h] as const;
    for (const c of this.companions) {
      let stageIdx = 0;
      const evalAccel = (pos: Vec3): Vec3 => {
        const tStage = tStart + stageOffsets[Math.min(stageIdx, 3)];
        stageIdx++;
        return computeCislunarGravityEci(pos, tStage, this.perturbations, this.moonPlane);
      };
      const next = rk4StepBallisticBody(
        { pos: c.posEci, vel: c.velEci, attitude: c.attitude, omegaBody: c.omegaBody },
        h,
        evalAccel
      );
      c.posEci = next.pos;
      c.velEci = next.vel;
      c.attitude = next.attitude;
    }
  }
}
