/**
 * Integrated 6-DOF Apollo 11 Lunar Module (LM-5 Eagle) rigid-body physics engine.
 *
 * Architecture:
 * - Pure float64 TypeScript with zero React/DOM dependencies.
 * - 4th-order Runge-Kutta (RK4) integration of coupled translational, rotational
 *   (full 3x3 inertia tensor + Euler equations), and 2-axis propellant slosh states.
 * - Adaptive 400 Hz substepping (`<= 0.0025 s`) near terrain / during 4-leg touchdown.
 * - Driven strictly by actuator commands (`dpsThrottleCmd`, `dpsIgnited`, gimbal commands,
 *   Block II AGC RCS channels `0o5`/`0o6`, Landing Radar power & antenna position) and
 *   returns closed-loop sensor outputs (PIPA pulses, CDU gimbal angles, 4-beam radar returns)
 *   plus a complete `VehicleState6Dof` telemetry snapshot.
 */

import {
  DEG_TO_RAD,
  MOON_RADIUS,
  ZERO_VEC3,
  type DpsState,
  type ImuState,
  type LandingLegState,
  type LandingRadarState,
  type MassProperties,
  type PerturbationConfig,
  type Quat,
  type RcsJetState,
  type SimScenarioPreset,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import { computeLunarGravityEnu, getLocalUpUnitEnu } from "./gravity";
import {
  createInitialLandingLegs,
  createInitialTouchdownTracker,
  evaluateLandingGearForces,
  updateTouchdownTracker,
  type TouchdownTracker,
} from "./landingGear";
import {
  buildInertiaAndInverse,
  buildPropellantTankState,
  computeLmMassProperties,
  computeSloshDerivative,
  computeSloshTorqueBody,
  LM5_DPS_FUEL_INITIAL_KG,
  LM5_DPS_OF_RATIO,
  LM5_DPS_OXIDIZER_INITIAL_KG,
  LM5_DPS_PROP_INITIAL_KG,
  LM5_RCS_PROP_INITIAL_KG,
  type SloshState,
} from "./massProperties";
import {
  computeDpsForceAndTorque,
  computeRcsForceAndTorque,
  createInitialDpsState,
  createInitialRcsJets,
  stepDpsEngine,
  stepRcsJets,
} from "./propulsion";
import {
  createInitialImuState,
  DeterministicNoiseRng,
  evaluateLandingRadar,
  stepImu,
} from "./sensors";
import { getAltitudeAboveTerrain, getSurfaceEnuZ, sampleTerrainElevation } from "./terrain";
import {
  clamp,
  eulerAngularAccel,
  quatFromBasisEnu,
  quatNormalize,
  quatRotateVec,
  quatToEulerZYX,
  quatDerivative,
  vecAdd,
  vecAddScaled,
  vecDistance,
  vecDot,
  vecNorm,
  vecScale,
} from "./vecMath";

/** Apollo 11 Ground Elapsed Time at Powered Descent Initiation (102:33:05 GET, s). */
export const APOLLO11_PDI_GET_SEC = 102 * 3600 + 33 * 60 + 5; // 369,185 s

/** Default high-fidelity perturbation configuration (all physical effects enabled). */
export const DEFAULT_PERTURBATIONS: PerturbationConfig = {
  j2Gravity: true,
  coriolisAndCentrifugal: true,
  sloshDamping: true,
  cgShiftWithBurn: true,
  radarNoise: true,
  rrSlewAlarm1202: true,
  boulderFieldAtLanding: true,
};

/** Actuator commands supplied to `LmPhysicsEngine.step()` each tick. */
export interface LmActuatorCommand {
  dpsArmed: boolean;
  dpsIgnited: boolean;
  /** Commanded DPS throttle fraction in `[0, 1]`. */
  dpsThrottleCmd: number;
  /** Commanded DPS slow trim gimbal pitch about body `+Y` (rad). */
  gimbalPitchCmdRad: number;
  /** Commanded DPS slow trim gimbal roll about body `+X` (rad). */
  gimbalRollCmdRad: number;
  /** Block II AGC output channel `0o5` (8 vertical RCS jets, bits 0..7). */
  rcsChannel5: number;
  /** Block II AGC output channel `0o6` (8 horizontal RCS jets, bits 0..7). */
  rcsChannel6: number;
  /** Landing Radar power enable discrete. */
  radarPowered: boolean;
  /** Landing Radar two-position antenna (`1` = braking, `2` = approach/landing). */
  radarAntennaPos: 1 | 2;
  /** Optional active guidance target position in ENU (m) for range telemetry. */
  targetPosEnuM?: Vec3;
}

/** Default quiescent actuator command (engines off, radar powered in Pos 2). */
export const IDLE_ACTUATOR_COMMAND: LmActuatorCommand = {
  dpsArmed: true,
  dpsIgnited: false,
  dpsThrottleCmd: 0,
  gimbalPitchCmdRad: 0,
  gimbalRollCmdRad: 0,
  rcsChannel5: 0,
  rcsChannel6: 0,
  radarPowered: true,
  radarAntennaPos: 2,
};

/** Complete initial physical state specification for presets or custom test scenarios. */
export interface LmInitialCondition {
  missionTimeSec: number;
  getSec: number;
  positionEnuM: Vec3;
  velocityEnuMps: Vec3;
  attitude: Quat;
  angularVelocityBodyRadPerSec: Vec3;
  dpsFuelKg: number;
  dpsOxidizerKg: number;
  rcsPropellantKg: number;
  dpsIgnited: boolean;
  dpsThrottle: number;
  radarAntennaPos: 1 | 2;
}

/** Sensor & telemetry output returned from `LmPhysicsEngine.step()`. */
export interface PhysicsStepResult {
  state: VehicleState6Dof;
  /** Signed integer PIPA pulses emitted during this step `[px, py, pz]`. */
  pipaDeltaPulses: Vec3;
  /** Instantaneous CDU gimbal angles `[outerX, innerY, middleZ]` (rad). */
  cduAnglesRad: Vec3;
  /** Current 4-beam Landing Radar measurement state. */
  radar: LandingRadarState;
}

interface RigidDynamicState {
  posEnu: Vec3;
  velEnu: Vec3;
  quat: Quat;
  omegaBody: Vec3;
  sloshAngle: readonly [number, number];
  sloshRate: readonly [number, number];
}

interface RigidDerivative {
  posDot: Vec3;
  velDot: Vec3;
  quatDot: Quat;
  omegaDot: Vec3;
  sloshAngleDot: readonly [number, number];
  sloshRateDot: readonly [number, number];
  specificForceBody: Vec3;
  totalAccelEnu: Vec3;
}

/** Split total DPS propellant mass into Aerozine-50 fuel and N2O4 oxidizer at O/F = 1.60. */
function splitDpsPropellant(totalDpsKg: number): { fuelKg: number; oxidizerKg: number } {
  const clamped = clamp(totalDpsKg, 0, LM5_DPS_PROP_INITIAL_KG);
  const fuelKg = clamped / (1 + LM5_DPS_OF_RATIO);
  const oxidizerKg = clamped - fuelKg;
  return { fuelKg, oxidizerKg };
}

/**
 * Construct an exact curved-lunar-sphere approach state at ground arc distance `arcEastM`
 * uprange East of Tranquility Base `(0, 0)`, radial altitude `altitudeAboveTerrainM`,
 * tangential Westward speed `westSpeedMps`, radial speed `radialVelMps`, and retrograde
 * pitch angle `pitchBackFromUpDeg` (0 deg = upright facing West, 90 deg = horizontal braking
 * with DPS `+Z` pointing East and windows `+X` pointing Up).
 */
function buildCurvedApproachCondition(params: {
  missionTimeSec: number;
  arcEastM: number;
  altitudeAboveTerrainM: number;
  westSpeedMps: number;
  radialVelMps: number;
  pitchBackFromUpDeg: number;
  dpsPropTotalKg: number;
  rcsPropKg: number;
  dpsIgnited: boolean;
  dpsThrottle: number;
  radarAntennaPos: 1 | 2;
}): LmInitialCondition {
  const theta = params.arcEastM / MOON_RADIUS;
  const sinT = Math.sin(theta);
  const cosT = Math.cos(theta);

  // Local radial Up, along-track West, and Port/South unit vectors at arc angle theta
  const upEnu: Vec3 = [sinT, 0, cosT];
  const westEnu: Vec3 = [-cosT, 0, sinT];
  const southEnu: Vec3 = [0, -1, 0];

  const subEast = MOON_RADIUS * sinT;
  const hSub = sampleTerrainElevation(subEast, 0, true);
  const r = MOON_RADIUS + hSub + params.altitudeAboveTerrainM;

  const positionEnuM: Vec3 = [r * sinT, 0, r * cosT - MOON_RADIUS];
  const velocityEnuMps: Vec3 = [
    params.westSpeedMps * westEnu[0] + params.radialVelMps * upEnu[0],
    params.westSpeedMps * westEnu[1] + params.radialVelMps * upEnu[1],
    params.westSpeedMps * westEnu[2] + params.radialVelMps * upEnu[2],
  ];

  // Rotate body triad from (X=West, Y=South, Z=Up) by pitchBackFromUpDeg backward toward East
  const alpha = params.pitchBackFromUpDeg * DEG_TO_RAD;
  const ca = Math.cos(alpha);
  const sa = Math.sin(alpha);
  const bodyXEnu: Vec3 = [
    ca * westEnu[0] + sa * upEnu[0],
    ca * westEnu[1] + sa * upEnu[1],
    ca * westEnu[2] + sa * upEnu[2],
  ];
  const bodyYEnu: Vec3 = southEnu;
  const bodyZEnu: Vec3 = [
    ca * upEnu[0] - sa * westEnu[0],
    ca * upEnu[1] - sa * westEnu[1],
    ca * upEnu[2] - sa * westEnu[2],
  ];
  const attitude = quatFromBasisEnu(bodyXEnu, bodyYEnu, bodyZEnu);

  const { fuelKg, oxidizerKg } = splitDpsPropellant(params.dpsPropTotalKg);

  return {
    missionTimeSec: params.missionTimeSec,
    getSec: APOLLO11_PDI_GET_SEC + params.missionTimeSec,
    positionEnuM,
    velocityEnuMps,
    attitude,
    angularVelocityBodyRadPerSec: ZERO_VEC3,
    dpsFuelKg: fuelKg,
    dpsOxidizerKg: oxidizerKg,
    rcsPropellantKg: params.rcsPropKg,
    dpsIgnited: params.dpsIgnited,
    dpsThrottle: params.dpsThrottle,
    radarAntennaPos: params.radarAntennaPos,
  };
}

/**
 * Create authentic Apollo 11 initial 6-DOF vehicle conditions for each mission scenario preset.
 */
export function createPresetInitialState(preset: SimScenarioPreset): LmInitialCondition {
  switch (preset) {
    case "PDI_FULL":
      // 50,000 ft (~15,240 m) perilune, 480 km uprange East, 1,695 m/s orbital perilune speed,
      // 15,095 kg wet LM-5 Eagle
      return {
        ...buildCurvedApproachCondition({
          missionTimeSec: 0,
          arcEastM: 480_000,
          altitudeAboveTerrainM: 15_240,
          westSpeedMps: 1_695,
          radialVelMps: 0,
          pitchBackFromUpDeg: 88,
          dpsPropTotalKg: LM5_DPS_PROP_INITIAL_KG,
          rcsPropKg: LM5_RCS_PROP_INITIAL_KG,
          dpsIgnited: false,
          dpsThrottle: 0,
          radarAntennaPos: 1,
        }),
        dpsFuelKg: LM5_DPS_FUEL_INITIAL_KG,
        dpsOxidizerKg: LM5_DPS_OXIDIZER_INITIAL_KG,
      };

    case "ALARM_1202":
      // ~5 min 17 s into P63 braking (~10 km altitude, just prior to historic 1202 alarm)
      return buildCurvedApproachCondition({
        missionTimeSec: 317,
        arcEastM: 165_000,
        altitudeAboveTerrainM: 10_200,
        westSpeedMps: 920,
        radialVelMps: -28,
        pitchBackFromUpDeg: 76,
        dpsPropTotalKg: 4_200,
        rcsPropKg: 268,
        dpsIgnited: true,
        dpsThrottle: 1.0,
        radarAntennaPos: 1,
      });

    case "HIGH_GATE_P64":
      // P64 Approach phase pitchover: ~2,300 m altitude, ~7,500 m uprange
      return buildCurvedApproachCondition({
        missionTimeSec: 505,
        arcEastM: 7_500,
        altitudeAboveTerrainM: 2_300,
        westSpeedMps: 155,
        radialVelMps: -45,
        pitchBackFromUpDeg: 38,
        dpsPropTotalKg: 1_850,
        rcsPropKg: 252,
        dpsIgnited: true,
        dpsThrottle: 0.56,
        radarAntennaPos: 2,
      });

    case "LOW_GATE_P66":
      // P66 Terminal descent: ~150 m altitude, ~350 m uprange approaching West Crater
      return buildCurvedApproachCondition({
        missionTimeSec: 645,
        arcEastM: 350,
        altitudeAboveTerrainM: 150,
        westSpeedMps: 22,
        radialVelMps: -5.5,
        pitchBackFromUpDeg: 8,
        dpsPropTotalKg: 780,
        rcsPropKg: 240,
        dpsIgnited: true,
        dpsThrottle: 0.34,
        radarAntennaPos: 2,
      });

    case "FINAL_HOVER":
      // Final hover & touchdown over Statio Tranquillitatis: ~40 m altitude, ~40 m uprange
      return buildCurvedApproachCondition({
        missionTimeSec: 705,
        arcEastM: 40,
        altitudeAboveTerrainM: 40,
        westSpeedMps: 4.5,
        radialVelMps: -1.2,
        pitchBackFromUpDeg: 2,
        dpsPropTotalKg: 480,
        rcsPropKg: 232,
        dpsIgnited: true,
        dpsThrottle: 0.27,
        radarAntennaPos: 2,
      });
  }
}

/** Add two 4-component quaternions `a + s * b` (unnormalized intermediate RK4 helper). */
function quatAddScaled(a: Quat, b: Quat, s: number): Quat {
  return [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s, a[3] + b[3] * s];
}

/**
 * High-fidelity float64 6-DOF Apollo 11 Lunar Module physics engine.
 */
export class LmPhysicsEngine {
  private missionTimeSec = 0;
  private getSec = APOLLO11_PDI_GET_SEC;

  private posEnu: Vec3 = ZERO_VEC3;
  private velEnu: Vec3 = ZERO_VEC3;
  private accelEnu: Vec3 = ZERO_VEC3;
  private attitude: Quat = [1, 0, 0, 0];
  private omegaBody: Vec3 = ZERO_VEC3;

  private dpsFuelKg = LM5_DPS_FUEL_INITIAL_KG;
  private dpsOxidizerKg = LM5_DPS_OXIDIZER_INITIAL_KG;
  private rcsPropellantKg = LM5_RCS_PROP_INITIAL_KG;
  private slosh: SloshState = { angleRad: [0, 0], rateRadPerSec: [0, 0] };

  private mass: MassProperties;
  private dps: DpsState;
  private rcsJets: RcsJetState[];
  private legs: LandingLegState[];
  private imu: ImuState;
  private radar: LandingRadarState;
  private touchdown: TouchdownTracker;
  private perturbations: PerturbationConfig;
  private targetPosEnuM: Vec3;
  private rng: DeterministicNoiseRng;

  constructor(
    presetOrInit: SimScenarioPreset | LmInitialCondition = "PDI_FULL",
    perturbations: Partial<PerturbationConfig> = {},
    rngSeed = 0x19690720
  ) {
    this.perturbations = { ...DEFAULT_PERTURBATIONS, ...perturbations };
    this.rng = new DeterministicNoiseRng(rngSeed);
    this.targetPosEnuM = [0, 0, getSurfaceEnuZ(0, 0, this.perturbations.boulderFieldAtLanding)];
    this.mass = computeLmMassProperties(
      this.dpsFuelKg,
      this.dpsOxidizerKg,
      this.rcsPropellantKg,
      this.perturbations.cgShiftWithBurn
    );
    this.dps = createInitialDpsState(false, 0);
    this.rcsJets = createInitialRcsJets();
    this.touchdown = createInitialTouchdownTracker();
    this.legs = createInitialLandingLegs(15_240);
    this.imu = createInitialImuState(this.attitude, this.omegaBody);
    this.radar = evaluateLandingRadar(
      this.posEnu,
      this.velEnu,
      this.attitude,
      this.mass.cgBodyM,
      true,
      2,
      this.perturbations.radarNoise,
      this.perturbations.boulderFieldAtLanding,
      this.rng
    );

    if (typeof presetOrInit === "string") {
      this.loadPreset(presetOrInit);
    } else {
      this.resetFromInitialCondition(presetOrInit);
    }
  }

  /** Update perturbation configuration switches live without resetting vehicle state. */
  setPerturbations(patch: Partial<PerturbationConfig>): void {
    this.perturbations = { ...this.perturbations, ...patch };
    this.mass = computeLmMassProperties(
      this.dpsFuelKg,
      this.dpsOxidizerKg,
      this.rcsPropellantKg,
      this.perturbations.cgShiftWithBurn
    );
  }

  /** Get active perturbation configuration. */
  getPerturbations(): PerturbationConfig {
    return { ...this.perturbations };
  }

  /** Reset simulation to one of the 5 authentic Apollo 11 scenario presets. */
  loadPreset(preset: SimScenarioPreset): VehicleState6Dof {
    return this.resetFromInitialCondition(createPresetInitialState(preset));
  }

  /** Reset simulation to an explicit 6-DOF initial condition. */
  resetFromInitialCondition(init: LmInitialCondition): VehicleState6Dof {
    this.missionTimeSec = init.missionTimeSec;
    this.getSec = init.getSec;
    this.posEnu = [...init.positionEnuM] as Vec3;
    this.velEnu = [...init.velocityEnuMps] as Vec3;
    this.accelEnu = ZERO_VEC3;
    this.attitude = quatNormalize(init.attitude);
    this.omegaBody = [...init.angularVelocityBodyRadPerSec] as Vec3;

    this.dpsFuelKg = Math.max(0, init.dpsFuelKg);
    this.dpsOxidizerKg = Math.max(0, init.dpsOxidizerKg);
    this.rcsPropellantKg = Math.max(0, init.rcsPropellantKg);
    this.slosh = { angleRad: [0, 0], rateRadPerSec: [0, 0] };

    this.mass = computeLmMassProperties(
      this.dpsFuelKg,
      this.dpsOxidizerKg,
      this.rcsPropellantKg,
      this.perturbations.cgShiftWithBurn
    );
    this.dps = createInitialDpsState(init.dpsIgnited, init.dpsThrottle);
    this.rcsJets = createInitialRcsJets();
    this.touchdown = createInitialTouchdownTracker();
    this.targetPosEnuM = [0, 0, getSurfaceEnuZ(0, 0, this.perturbations.boulderFieldAtLanding)];

    const gearEval = evaluateLandingGearForces(
      this.posEnu,
      this.velEnu,
      this.attitude,
      this.omegaBody,
      this.mass.cgBodyM,
      this.perturbations.boulderFieldAtLanding,
      this.touchdown,
      false
    );
    this.legs = gearEval.legs;
    this.imu = createInitialImuState(this.attitude, this.omegaBody);
    this.radar = evaluateLandingRadar(
      this.posEnu,
      this.velEnu,
      this.attitude,
      this.mass.cgBodyM,
      true,
      init.radarAntennaPos,
      this.perturbations.radarNoise,
      this.perturbations.boulderFieldAtLanding,
      this.rng
    );

    return this.getSnapshot();
  }

  /** Mark mission outcome as aborted (e.g. P70/P71 abort triggered). */
  markAborted(): void {
    this.touchdown.status = "ABORTED";
  }

  /**
   * Advance the 6-DOF vehicle dynamics, propulsion, slosh, landing gear, IMU, and 4-beam
   * Landing Radar by `dtSec` using 4th-order Runge-Kutta integration with adaptive contact
   * substepping near the lunar surface.
   */
  step(dtSec: number, cmd: LmActuatorCommand = IDLE_ACTUATOR_COMMAND): PhysicsStepResult {
    if (cmd.targetPosEnuM) {
      this.targetPosEnuM = cmd.targetPosEnuM;
    }

    if (dtSec <= 0) {
      const state = this.getSnapshot();
      return {
        state,
        pipaDeltaPulses: ZERO_VEC3,
        cduAnglesRad: this.imu.gimbalAnglesRad,
        radar: this.radar,
      };
    }

    const altNow = getAltitudeAboveTerrain(this.posEnu, this.perturbations.boulderFieldAtLanding);
    const nearGround =
      altNow <= 12 ||
      this.touchdown.contactLight ||
      this.touchdown.hasFootpadTouched ||
      altNow + this.velEnu[2] * dtSec <= 8;

    const maxSubstep = nearGround ? 0.0025 : 0.05;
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

    // Evaluate 4-beam Landing Radar once at end of step (authentic ~20-50 Hz sensor cadence)
    this.radar = evaluateLandingRadar(
      this.posEnu,
      this.velEnu,
      this.attitude,
      this.mass.cgBodyM,
      cmd.radarPowered,
      cmd.radarAntennaPos,
      this.perturbations.radarNoise,
      this.perturbations.boulderFieldAtLanding,
      this.rng
    );

    const state = this.getSnapshot();
    return {
      state,
      pipaDeltaPulses: [pipaDx, pipaDy, pipaDz],
      cduAnglesRad: this.imu.gimbalAnglesRad,
      radar: this.radar,
    };
  }

  /** Execute one RK4 substep of duration `h` (s) and return PIPA pulse deltas. */
  private stepSingleSubstep(h: number, cmd: LmActuatorCommand): Vec3 {
    const dpsPropBefore = this.dpsFuelKg + this.dpsOxidizerKg;

    // 1. Advance DPS engine actuator lag & slow trim gimbal
    this.dps = stepDpsEngine(
      this.dps,
      cmd.dpsArmed,
      cmd.dpsIgnited,
      cmd.dpsThrottleCmd,
      cmd.gimbalPitchCmdRad,
      cmd.gimbalRollCmdRad,
      dpsPropBefore,
      h
    );

    // 2. Advance 16 RCS jets from Block II AGC channels 0o5 and 0o6
    const rcsStep = stepRcsJets(
      this.rcsJets,
      cmd.rcsChannel5,
      cmd.rcsChannel6,
      this.rcsPropellantKg,
      h
    );
    this.rcsJets = rcsStep.jets;

    // 3. Recompute composite mass, CG, full 3x3 inertia & inverse inertia
    this.mass = computeLmMassProperties(
      this.dpsFuelKg,
      this.dpsOxidizerKg,
      this.rcsPropellantKg,
      this.perturbations.cgShiftWithBurn
    );
    const { inertia, invInertia } = buildInertiaAndInverse(this.mass);

    // Precompute body-frame DPS & RCS forces/torques constant across this substep
    const dpsFT = computeDpsForceAndTorque(this.dps, this.mass.cgBodyM);
    const rcsFT = computeRcsForceAndTorque(this.rcsJets, this.mass.cgBodyM);
    const propForceBody = vecAdd(dpsFT.forceBodyN, rcsFT.forceBodyN);
    const propTorqueBody = vecAdd(dpsFT.torqueBodyNm, rcsFT.torqueBodyNm);
    const invMass = 1 / Math.max(this.mass.totalMassKg, 1);

    const evaluate = (y: RigidDynamicState): RigidDerivative => {
      const qUnit = quatNormalize(y.quat);

      // Gravity + optional J2 + optional Coriolis/centrifugal
      const gEnu = computeLunarGravityEnu(y.posEnu, y.velEnu, this.perturbations);

      // Landing gear contact (non-mutating during intermediate RK4 stages)
      const gear = evaluateLandingGearForces(
        y.posEnu,
        y.velEnu,
        qUnit,
        y.omegaBody,
        this.mass.cgBodyM,
        this.perturbations.boulderFieldAtLanding,
        this.touchdown,
        false
      );

      // Non-gravitational specific force in LM body frame (sensed by PIPA & exciting slosh)
      const nonGravForceBody = vecAdd(propForceBody, gear.forceBodyN);
      const specificForceBody = vecScale(nonGravForceBody, invMass);

      // Total linear acceleration in ENU
      const propForceEnu = quatRotateVec(qUnit, propForceBody);
      const totalNonGravEnu = vecAdd(propForceEnu, gear.forceEnuN);
      const totalAccelEnu = vecAddScaled(gEnu, totalNonGravEnu, invMass);

      // Slosh torque & total rotational torque in LM body frame
      const sloshState: SloshState = { angleRad: y.sloshAngle, rateRadPerSec: y.sloshRate };
      const sloshTorque = computeSloshTorqueBody(
        sloshState,
        dpsPropBefore,
        specificForceBody,
        this.perturbations.sloshDamping
      );
      const totalTorqueBody = vecAdd(vecAdd(propTorqueBody, gear.torqueBodyNm), sloshTorque);

      // Euler's rotational equations with full 3x3 inertia tensor
      const omegaDot = eulerAngularAccel(inertia, invInertia, y.omegaBody, totalTorqueBody);
      const quatDot = quatDerivative(qUnit, y.omegaBody);

      // 2-axis propellant slosh pendulum ODE
      const sloshDeriv = computeSloshDerivative(
        sloshState,
        dpsPropBefore,
        this.mass.cgBodyM,
        specificForceBody,
        omegaDot,
        this.perturbations.sloshDamping
      );

      return {
        posDot: y.velEnu,
        velDot: totalAccelEnu,
        quatDot,
        omegaDot,
        sloshAngleDot: sloshDeriv.angleDotRadPerSec,
        sloshRateDot: sloshDeriv.rateDotRadPerSec2,
        specificForceBody,
        totalAccelEnu,
      };
    };

    const y0: RigidDynamicState = {
      posEnu: this.posEnu,
      velEnu: this.velEnu,
      quat: this.attitude,
      omegaBody: this.omegaBody,
      sloshAngle: this.slosh.angleRad,
      sloshRate: this.slosh.rateRadPerSec,
    };

    const advance = (
      base: RigidDynamicState,
      d: RigidDerivative,
      dt: number
    ): RigidDynamicState => ({
      posEnu: vecAddScaled(base.posEnu, d.posDot, dt),
      velEnu: vecAddScaled(base.velEnu, d.velDot, dt),
      quat: quatNormalize(quatAddScaled(base.quat, d.quatDot, dt)),
      omegaBody: vecAddScaled(base.omegaBody, d.omegaDot, dt),
      sloshAngle: [
        base.sloshAngle[0] + d.sloshAngleDot[0] * dt,
        base.sloshAngle[1] + d.sloshAngleDot[1] * dt,
      ],
      sloshRate: [
        base.sloshRate[0] + d.sloshRateDot[0] * dt,
        base.sloshRate[1] + d.sloshRateDot[1] * dt,
      ],
    });

    // 4th-order Runge-Kutta stages
    const k1 = evaluate(y0);
    const k2 = evaluate(advance(y0, k1, 0.5 * h));
    const k3 = evaluate(advance(y0, k2, 0.5 * h));
    const k4 = evaluate(advance(y0, k3, h));

    const w6 = h / 6;
    this.posEnu = [
      y0.posEnu[0] + w6 * (k1.posDot[0] + 2 * k2.posDot[0] + 2 * k3.posDot[0] + k4.posDot[0]),
      y0.posEnu[1] + w6 * (k1.posDot[1] + 2 * k2.posDot[1] + 2 * k3.posDot[1] + k4.posDot[1]),
      y0.posEnu[2] + w6 * (k1.posDot[2] + 2 * k2.posDot[2] + 2 * k3.posDot[2] + k4.posDot[2]),
    ];
    this.velEnu = [
      y0.velEnu[0] + w6 * (k1.velDot[0] + 2 * k2.velDot[0] + 2 * k3.velDot[0] + k4.velDot[0]),
      y0.velEnu[1] + w6 * (k1.velDot[1] + 2 * k2.velDot[1] + 2 * k3.velDot[1] + k4.velDot[1]),
      y0.velEnu[2] + w6 * (k1.velDot[2] + 2 * k2.velDot[2] + 2 * k3.velDot[2] + k4.velDot[2]),
    ];
    this.attitude = quatNormalize([
      y0.quat[0] + w6 * (k1.quatDot[0] + 2 * k2.quatDot[0] + 2 * k3.quatDot[0] + k4.quatDot[0]),
      y0.quat[1] + w6 * (k1.quatDot[1] + 2 * k2.quatDot[1] + 2 * k3.quatDot[1] + k4.quatDot[1]),
      y0.quat[2] + w6 * (k1.quatDot[2] + 2 * k2.quatDot[2] + 2 * k3.quatDot[2] + k4.quatDot[2]),
      y0.quat[3] + w6 * (k1.quatDot[3] + 2 * k2.quatDot[3] + 2 * k3.quatDot[3] + k4.quatDot[3]),
    ]);
    this.omegaBody = [
      y0.omegaBody[0] +
        w6 * (k1.omegaDot[0] + 2 * k2.omegaDot[0] + 2 * k3.omegaDot[0] + k4.omegaDot[0]),
      y0.omegaBody[1] +
        w6 * (k1.omegaDot[1] + 2 * k2.omegaDot[1] + 2 * k3.omegaDot[1] + k4.omegaDot[1]),
      y0.omegaBody[2] +
        w6 * (k1.omegaDot[2] + 2 * k2.omegaDot[2] + 2 * k3.omegaDot[2] + k4.omegaDot[2]),
    ];
    this.slosh = {
      angleRad: [
        clamp(
          y0.sloshAngle[0] +
            w6 *
              (k1.sloshAngleDot[0] +
                2 * k2.sloshAngleDot[0] +
                2 * k3.sloshAngleDot[0] +
                k4.sloshAngleDot[0]),
          -0.45,
          0.45
        ),
        clamp(
          y0.sloshAngle[1] +
            w6 *
              (k1.sloshAngleDot[1] +
                2 * k2.sloshAngleDot[1] +
                2 * k3.sloshAngleDot[1] +
                k4.sloshAngleDot[1]),
          -0.45,
          0.45
        ),
      ],
      rateRadPerSec: [
        clamp(
          y0.sloshRate[0] +
            w6 *
              (k1.sloshRateDot[0] +
                2 * k2.sloshRateDot[0] +
                2 * k3.sloshRateDot[0] +
                k4.sloshRateDot[0]),
          -4,
          4
        ),
        clamp(
          y0.sloshRate[1] +
            w6 *
              (k1.sloshRateDot[1] +
                2 * k2.sloshRateDot[1] +
                2 * k3.sloshRateDot[1] +
                k4.sloshRateDot[1]),
          -4,
          4
        ),
      ],
    };

    // RK4-averaged acceleration & specific force over this substep
    this.accelEnu = [
      (k1.totalAccelEnu[0] +
        2 * k2.totalAccelEnu[0] +
        2 * k3.totalAccelEnu[0] +
        k4.totalAccelEnu[0]) /
        6,
      (k1.totalAccelEnu[1] +
        2 * k2.totalAccelEnu[1] +
        2 * k3.totalAccelEnu[1] +
        k4.totalAccelEnu[1]) /
        6,
      (k1.totalAccelEnu[2] +
        2 * k2.totalAccelEnu[2] +
        2 * k3.totalAccelEnu[2] +
        k4.totalAccelEnu[2]) /
        6,
    ];
    const avgSpecForceBody: Vec3 = [
      (k1.specificForceBody[0] +
        2 * k2.specificForceBody[0] +
        2 * k3.specificForceBody[0] +
        k4.specificForceBody[0]) /
        6,
      (k1.specificForceBody[1] +
        2 * k2.specificForceBody[1] +
        2 * k3.specificForceBody[1] +
        k4.specificForceBody[1]) /
        6,
      (k1.specificForceBody[2] +
        2 * k2.specificForceBody[2] +
        2 * k3.specificForceBody[2] +
        k4.specificForceBody[2]) /
        6,
    ];

    // 4. Consume DPS & RCS propellants
    if (this.dps.massFlowKgPerSec > 0 && dpsPropBefore > 0) {
      const burned = Math.min(dpsPropBefore, this.dps.massFlowKgPerSec * h);
      const fuelFrac = this.dpsFuelKg / dpsPropBefore;
      const oxFrac = 1 - fuelFrac;
      this.dpsFuelKg = Math.max(0, this.dpsFuelKg - burned * fuelFrac);
      this.dpsOxidizerKg = Math.max(0, this.dpsOxidizerKg - burned * oxFrac);
    }
    if (rcsStep.totalMassFlowKgPerSec > 0 && this.rcsPropellantKg > 0) {
      this.rcsPropellantKg = Math.max(0, this.rcsPropellantKg - rcsStep.totalMassFlowKgPerSec * h);
    }

    // Recompute mass properties post-burn so snapshot reflects updated tanks
    this.mass = computeLmMassProperties(
      this.dpsFuelKg,
      this.dpsOxidizerKg,
      this.rcsPropellantKg,
      this.perturbations.cgShiftWithBurn
    );

    // 5. Commit honeycomb plastic crush and update touchdown state machine
    const finalGear = evaluateLandingGearForces(
      this.posEnu,
      this.velEnu,
      this.attitude,
      this.omegaBody,
      this.mass.cgBodyM,
      this.perturbations.boulderFieldAtLanding,
      this.touchdown,
      true
    );
    this.legs = finalGear.legs;
    updateTouchdownTracker(
      this.touchdown,
      finalGear,
      this.posEnu,
      this.velEnu,
      this.attitude,
      this.omegaBody,
      h
    );

    // 6. Advance IMU PIPA accumulators & CDU gimbal angles
    const imuStep = stepImu(this.imu, avgSpecForceBody, this.attitude, this.omegaBody, h);
    this.imu = imuStep.imu;

    // 7. Advance mission clocks
    this.missionTimeSec += h;
    this.getSec += h;

    return imuStep.pipaDeltaPulses;
  }

  /** Produce an immutable `VehicleState6Dof` telemetry snapshot of the current vehicle state. */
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

    const localUp = getLocalUpUnitEnu(this.posEnu);
    const radialVelMps = vecDot(this.velEnu, localUp);
    const horizVec: Vec3 = [
      this.velEnu[0] - radialVelMps * localUp[0],
      this.velEnu[1] - radialVelMps * localUp[1],
      this.velEnu[2] - radialVelMps * localUp[2],
    ];
    const horizontalSpeedMps = vecNorm(horizVec);

    const slantRangeToTargetM = vecDistance(this.posEnu, this.targetPosEnuM);
    const downrangeToTargetM = this.posEnu[0] - this.targetPosEnuM[0];
    const crossrangeToTargetM = this.posEnu[1] - this.targetPosEnuM[1];

    const propellant = buildPropellantTankState(
      this.dpsFuelKg,
      this.dpsOxidizerKg,
      this.rcsPropellantKg,
      this.slosh,
      this.mass.totalMassKg,
      this.dps.massFlowKgPerSec,
      this.dps.ispSec
    );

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
      verticalSpeedMps: radialVelMps,
      horizontalSpeedMps,
      slantRangeToTargetM,
      downrangeToTargetM,
      crossrangeToTargetM,
      mass: this.mass,
      propellant,
      dps: this.dps,
      rcsJets: this.rcsJets,
      legs: this.legs,
      imu: this.imu,
      radar: this.radar,
      contactLight: this.touchdown.contactLight,
      touchdownStatus: this.touchdown.status,
      touchdownVerticalSpeedMps: this.touchdown.touchdownVerticalSpeedMps,
      touchdownHorizontalSpeedMps: this.touchdown.touchdownHorizontalSpeedMps,
      touchdownTiltDeg: this.touchdown.touchdownTiltDeg,
    };
  }
}
