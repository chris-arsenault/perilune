/**
 * LM-5 Eagle in lunar orbit: 6-DOF flight on inertial axes under Earth and Moon gravity, with the
 * same engine, jets, propellant slosh and IMU as powered descent. Only actuator commands move it.
 */

import {
  ZERO_VEC3,
  type DpsState,
  type ImuState,
  type MassProperties,
  type Mat3,
  type PerturbationConfig,
  type Quat,
  type RcsJetState,
  type Vec3,
} from "../contracts";
import { computeCislunarGravityEci } from "./cislunarPhysics";
import { rk4StepRigid6Dof, type Rigid6DofDerivative, type Rigid6DofState } from "./integrator";
import { SLOSH_AUX_ADAPTER, type LmActuatorCommand, type LmCarriedState } from "./lmPhysics";
import {
  buildInertiaAndInverse,
  computeLmMassProperties,
  computeSloshDerivative,
  computeSloshTorqueBody,
  type SloshDerivative,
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
import { createInitialImuState, stepImu } from "./sensors";
import {
  eulerAngularAccel,
  quatDerivative,
  quatNormalize,
  quatRotateVec,
  vecAdd,
  vecScale,
} from "./vecMath";

const MAX_SUBSTEP_SEC = 0.05;

export interface LmOrbitInitialCondition {
  readonly missionTimeSec: number;
  readonly positionEciM: Vec3;
  readonly velocityEciMps: Vec3;
  readonly attitude: Quat;
  readonly dpsFuelKg: number;
  readonly dpsOxidizerKg: number;
  readonly rcsPropellantKg: number;
  /** Platform alignment, inertial axes to platform axes. */
  readonly platform: Mat3;
}

export interface LmOrbitState {
  readonly missionTimeSec: number;
  readonly positionEciM: Vec3;
  readonly velocityEciMps: Vec3;
  readonly attitude: Quat;
  readonly angularVelocityBodyRadPerSec: Vec3;
  readonly dpsFuelKg: number;
  readonly dpsOxidizerKg: number;
  readonly rcsPropellantKg: number;
  readonly mass: MassProperties;
  readonly slosh: SloshState;
  readonly dps: DpsState;
  readonly rcsJets: RcsJetState[];
  readonly imu: ImuState;
}

export class LmOrbitPhysicsEngine {
  #state: LmOrbitState;
  readonly #platform: Mat3;
  readonly #minImpulseCreditSec = new Float64Array(16);

  constructor(init: LmOrbitInitialCondition, perturbations: PerturbationConfig) {
    const { platform, ...rest } = init;
    this.#platform = platform;
    this.#state = {
      ...rest,
      angularVelocityBodyRadPerSec: ZERO_VEC3,
      mass: computeLmMassProperties(
        init.dpsFuelKg,
        init.dpsOxidizerKg,
        init.rcsPropellantKg,
        perturbations.cgShiftWithBurn
      ),
      slosh: { angleRad: [0, 0], rateRadPerSec: [0, 0] },
      dps: createInitialDpsState(),
      rcsJets: createInitialRcsJets(),
      imu: createInitialImuState(init.attitude, ZERO_VEC3, platform),
    };
  }

  public get state(): LmOrbitState {
    return this.#state;
  }

  /** The machinery's state, for flight to continue on other axes. */
  public get carried(): LmCarriedState {
    const { slosh, dps, rcsJets, imu } = this.#state;
    return { slosh, dps, rcsJets, imu, rcsMinImpulseCreditSec: this.#minImpulseCreditSec };
  }

  /** Fly `dtSec` under these commands and return the accelerometer pulses it gave. */
  public step(dtSec: number, cmd: LmActuatorCommand, perturbations: PerturbationConfig): Vec3 {
    const substeps = Math.max(1, Math.ceil(dtSec / MAX_SUBSTEP_SEC - 1e-9));
    let pulses = ZERO_VEC3;
    for (let i = 0; i < substeps; i++) {
      pulses = vecAdd(pulses, this.#substep(dtSec / substeps, cmd, perturbations));
    }
    return pulses;
  }

  /** Coast with engine and jets off, holding attitude. */
  public coast(dtSec: number, perturbations: PerturbationConfig): void {
    const s = this.#state;
    const { state } = rk4StepRigid6Dof(
      {
        pos: s.positionEciM,
        vel: s.velocityEciMps,
        quat: s.attitude,
        omegaBody: ZERO_VEC3,
      },
      dtSec,
      (y, tOffsetSec) => {
        const accel = computeCislunarGravityEci(
          y.pos,
          s.missionTimeSec + tOffsetSec,
          perturbations
        );
        return {
          posDot: y.vel,
          velDot: accel,
          quatDot: [0, 0, 0, 0],
          omegaDot: ZERO_VEC3,
          specificForceBody: ZERO_VEC3,
          totalAccel: accel,
        };
      }
    );
    this.#state = {
      ...s,
      missionTimeSec: s.missionTimeSec + dtSec,
      positionEciM: state.pos,
      velocityEciMps: state.vel,
      angularVelocityBodyRadPerSec: ZERO_VEC3,
      slosh: { angleRad: [0, 0], rateRadPerSec: [0, 0] },
      rcsJets: createInitialRcsJets(),
    };
  }

  #substep(h: number, cmd: LmActuatorCommand, perturbations: PerturbationConfig): Vec3 {
    const s = this.#state;
    const dpsPropKg = s.dpsFuelKg + s.dpsOxidizerKg;
    const dps = stepDpsEngine(
      s.dps,
      cmd.dpsArmed,
      cmd.dpsIgnited,
      cmd.dpsThrottleCmd,
      cmd.gimbalPitchCmdRad,
      cmd.gimbalRollCmdRad,
      dpsPropKg,
      h
    );
    const rcs = stepRcsJets(
      s.rcsJets,
      cmd.rcsChannel5,
      cmd.rcsChannel6,
      s.rcsPropellantKg,
      h,
      this.#minImpulseCreditSec
    );
    const { mass } = s;
    const { inertia, invInertia } = buildInertiaAndInverse(mass);
    const engine = computeDpsForceAndTorque(dps, mass.cgBodyM);
    const jets = computeRcsForceAndTorque(rcs.jets, mass.cgBodyM);
    const specificForceBody = vecScale(
      vecAdd(engine.forceBodyN, jets.forceBodyN),
      1 / Math.max(mass.totalMassKg, 1)
    );
    const torqueBody = vecAdd(engine.torqueBodyNm, jets.torqueBodyNm);

    const evaluate = (
      y: Rigid6DofState & { readonly aux: SloshState },
      tOffsetSec: number
    ): Rigid6DofDerivative & { readonly auxDot: SloshDerivative } => {
      const q = quatNormalize(y.quat);
      const gravity = computeCislunarGravityEci(
        y.pos,
        s.missionTimeSec + tOffsetSec,
        perturbations
      );
      const totalAccel = vecAdd(gravity, quatRotateVec(q, specificForceBody));
      const sloshTorque = computeSloshTorqueBody(
        y.aux,
        dpsPropKg,
        mass.cgBodyM,
        specificForceBody,
        perturbations.sloshDamping
      );
      const omegaDot = eulerAngularAccel(
        inertia,
        invInertia,
        y.omegaBody,
        vecAdd(torqueBody, sloshTorque)
      );
      return {
        posDot: y.vel,
        velDot: totalAccel,
        quatDot: quatDerivative(q, y.omegaBody),
        omegaDot,
        specificForceBody,
        totalAccel,
        auxDot: computeSloshDerivative(
          y.aux,
          dpsPropKg,
          mass.cgBodyM,
          specificForceBody,
          omegaDot,
          perturbations.sloshDamping
        ),
      };
    };
    const rk4 = rk4StepRigid6Dof(
      {
        pos: s.positionEciM,
        vel: s.velocityEciMps,
        quat: s.attitude,
        omegaBody: s.angularVelocityBodyRadPerSec,
        aux: s.slosh,
      },
      h,
      evaluate,
      SLOSH_AUX_ADAPTER
    );

    const burnedKg = Math.min(dpsPropKg, dps.massFlowKgPerSec * h);
    const left = dpsPropKg > 0 ? 1 - burnedKg / dpsPropKg : 0;
    const dpsFuelKg = s.dpsFuelKg * left;
    const dpsOxidizerKg = s.dpsOxidizerKg * left;
    const rcsPropellantKg = Math.max(0, s.rcsPropellantKg - rcs.totalMassFlowKgPerSec * h);
    const { imu, pipaDeltaPulses } = stepImu(
      s.imu,
      rk4.avgSpecificForceBody,
      rk4.state.quat,
      rk4.state.omegaBody,
      h,
      this.#platform
    );
    this.#state = {
      missionTimeSec: s.missionTimeSec + h,
      positionEciM: rk4.state.pos,
      velocityEciMps: rk4.state.vel,
      attitude: rk4.state.quat,
      angularVelocityBodyRadPerSec: rk4.state.omegaBody,
      dpsFuelKg,
      dpsOxidizerKg,
      rcsPropellantKg,
      mass: computeLmMassProperties(
        dpsFuelKg,
        dpsOxidizerKg,
        rcsPropellantKg,
        perturbations.cgShiftWithBurn
      ),
      slosh: rk4.aux,
      dps,
      rcsJets: rcs.jets,
      imu,
    };
    return pipaDeltaPulses;
  }
}
