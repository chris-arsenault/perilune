/**
 * LM-5 Eagle from the end of the surface stay to docking: 6-DOF flight on inertial axes under
 * Earth and Moon gravity. Only the ascent engine's valves and the RCS jets move it.
 */

import {
  ZERO_VEC3,
  type ImuState,
  type MassProperties,
  type Mat3,
  type PerturbationConfig,
  type Quat,
  type RcsJetState,
  type Vec3,
} from "../contracts";
import {
  computeApsForceAndTorque,
  computeLmAscentMassProperties,
  createInitialApsState,
  stepApsEngine,
  type ApsEngineState,
} from "./ascentPhysics";
import { computeCislunarGravityEci } from "./cislunarPhysics";
import { getMoonStateEci, tranquilityEnuToMoonInertial } from "./ephemeris";
import { computeLunarGravityEnu } from "./gravity";
import { rk4StepRigid6Dof, type Rigid6DofDerivative, type Rigid6DofState } from "./integrator";
import { buildInertiaAndInverse } from "./massProperties";
import { computeRcsForceAndTorque, createInitialRcsJets, stepRcsJets } from "./propulsion";
import { createInitialImuState, stepImu } from "./sensors";
import {
  eulerAngularAccel,
  quatDerivative,
  quatInvRotateVec,
  quatNormalize,
  quatRotateVec,
  vecAdd,
  vecDot,
  vecScale,
  vecSub,
} from "./vecMath";

const THRUSTING_SUBSTEP_SEC = 0.05;
const COASTING_SUBSTEP_SEC = 0.25;

/** Where Eagle stands on the Moon, on landing-site axes. */
export interface SitePose {
  readonly positionEnuM: Vec3;
  readonly attitudeEnu: Quat;
}

export interface AscentStageInitialCondition {
  readonly missionTimeSec: number;
  /** Standing at this place, or flying with this inertial state. */
  readonly start:
    | SitePose
    | { readonly positionEciM: Vec3; readonly velocityEciMps: Vec3; readonly attitude: Quat };
  readonly staged: boolean;
  readonly descentStageKg: number;
  readonly apsPropellantKg: number;
  readonly rcsPropellantKg: number;
  /** Platform alignment, inertial axes to platform axes. */
  readonly platform: Mat3;
  /** The IMU as descent left it, so that no accelerometer count is lost. */
  readonly imu?: ImuState;
}

export interface AscentStageCommand {
  /** The ascent engine's valves are open. */
  readonly apsOpen: boolean;
  readonly rcsChannel5: number;
  readonly rcsChannel6: number;
}

export interface AscentStageState {
  readonly missionTimeSec: number;
  readonly positionEciM: Vec3;
  readonly velocityEciMps: Vec3;
  readonly attitude: Quat;
  readonly angularVelocityBodyRadPerSec: Vec3;
  readonly specificForceBodyMps2: Vec3;
  /** Set until liftoff. */
  readonly site: SitePose | null;
  readonly staged: boolean;
  readonly aps: ApsEngineState;
  readonly apsPropellantKg: number;
  readonly rcsPropellantKg: number;
  readonly apsBurnSec: number;
  readonly mass: MassProperties;
  readonly rcsJets: RcsJetState[];
  readonly imu: ImuState;
}

const standing = (
  { positionEnuM, attitudeEnu }: SitePose,
  tSec: number
): Pick<AscentStageState, "positionEciM" | "velocityEciMps" | "attitude"> => {
  const at = tranquilityEnuToMoonInertial(positionEnuM, ZERO_VEC3, attitudeEnu, tSec);
  const moon = getMoonStateEci(tSec);
  return {
    positionEciM: vecAdd(moon.positionEciM, at.positionMciM),
    velocityEciMps: vecAdd(moon.velocityEciMps, at.velocityMciMps),
    attitude: at.attitudeMci,
  };
};

/** One free-fall step (one RK4 interval, good for tens of seconds in lunar orbit). */
export function fallEci(
  positionEciM: Vec3,
  velocityEciMps: Vec3,
  missionTimeSec: number,
  dtSec: number,
  perturbations: Pick<PerturbationConfig, "j2Gravity">
): { readonly positionEciM: Vec3; readonly velocityEciMps: Vec3 } {
  const { state } = rk4StepRigid6Dof(
    { pos: positionEciM, vel: velocityEciMps, quat: [1, 0, 0, 0], omegaBody: ZERO_VEC3 },
    dtSec,
    (y, tOffsetSec) => {
      const accel = computeCislunarGravityEci(y.pos, missionTimeSec + tOffsetSec, perturbations);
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
  return { positionEciM: state.pos, velocityEciMps: state.vel };
}

export class AscentStageEngine {
  #state: AscentStageState;
  #descentStageKg: number;
  readonly #platform: Mat3;
  readonly #minImpulseCreditSec = new Float64Array(16);

  constructor(
    init: AscentStageInitialCondition,
    private perturbations: PerturbationConfig
  ) {
    const { start, platform, missionTimeSec } = init;
    this.#platform = platform;
    this.#descentStageKg = init.descentStageKg;
    const site = "positionEnuM" in start ? start : null;
    const flight = "positionEnuM" in start ? standing(start, missionTimeSec) : start;
    this.#state = {
      missionTimeSec,
      ...flight,
      angularVelocityBodyRadPerSec: ZERO_VEC3,
      specificForceBodyMps2: ZERO_VEC3,
      site,
      staged: init.staged,
      aps: createInitialApsState(),
      apsPropellantKg: init.apsPropellantKg,
      rcsPropellantKg: init.rcsPropellantKg,
      apsBurnSec: 0,
      mass: this.#massOf(init.apsPropellantKg, init.rcsPropellantKg, init.staged),
      rcsJets: createInitialRcsJets(),
      imu: init.imu ?? createInitialImuState(flight.attitude, ZERO_VEC3, platform),
    };
  }

  public get state(): AscentStageState {
    return this.#state;
  }

  public setPerturbations(perturbations: PerturbationConfig): void {
    this.perturbations = perturbations;
  }

  /** The bolts are cut: the descent stage stays behind. */
  public stage(): void {
    const s = this.#state;
    if (s.staged) return;
    const mass = this.#massOf(s.apsPropellantKg, s.rcsPropellantKg, true);
    // The centre of mass followed here is now the ascent stage's own, higher up
    const shift = vecSub(mass.cgBodyM, s.mass.cgBodyM);
    this.#state = {
      ...s,
      staged: true,
      mass,
      positionEciM: vecAdd(s.positionEciM, quatRotateVec(s.attitude, shift)),
      site: s.site && {
        ...s.site,
        positionEnuM: vecAdd(s.site.positionEnuM, quatRotateVec(s.site.attitudeEnu, shift)),
      },
    };
  }

  /** Change of motion from a blow too short to integrate, as when the docking probe strikes. */
  public strike(velocityEciMps: Vec3, angularVelocityBodyRadPerSec: Vec3): void {
    this.#state = { ...this.#state, velocityEciMps, angularVelocityBodyRadPerSec };
  }

  /** Latched to another craft, which now does the flying. */
  public carry(positionEciM: Vec3, velocityEciMps: Vec3, attitude: Quat): void {
    this.#state = {
      ...this.#state,
      positionEciM,
      velocityEciMps,
      attitude,
      angularVelocityBodyRadPerSec: ZERO_VEC3,
    };
  }

  /** Fly `dtSec` under these commands and return the accelerometer pulses it gave. */
  public step(dtSec: number, cmd: AscentStageCommand): Vec3 {
    let pulses = ZERO_VEC3;
    let left = dtSec;
    while (left > 1e-9) {
      const s = this.#state;
      const quiet =
        !cmd.apsOpen && s.aps.thrustN === 0 && cmd.rcsChannel5 === 0 && cmd.rcsChannel6 === 0;
      const h = Math.min(left, quiet ? COASTING_SUBSTEP_SEC : THRUSTING_SUBSTEP_SEC);
      pulses = vecAdd(pulses, this.#substep(h, cmd));
      left -= h;
    }
    return pulses;
  }

  /** Let time pass with nothing running: standing still, or falling with the attitude held. */
  public coast(dtSec: number): void {
    const s = this.#state;
    const missionTimeSec = s.missionTimeSec + dtSec;
    const motion = s.site
      ? standing(s.site, missionTimeSec)
      : {
          ...fallEci(s.positionEciM, s.velocityEciMps, s.missionTimeSec, dtSec, this.perturbations),
          attitude: s.attitude,
        };
    const { imu } = stepImu(s.imu, ZERO_VEC3, motion.attitude, ZERO_VEC3, dtSec, this.#platform);
    this.#state = {
      ...s,
      ...motion,
      missionTimeSec,
      angularVelocityBodyRadPerSec: ZERO_VEC3,
      specificForceBodyMps2: ZERO_VEC3,
      rcsJets: createInitialRcsJets(),
      imu,
    };
  }

  #massOf(apsKg: number, rcsKg: number, staged: boolean): MassProperties {
    return computeLmAscentMassProperties(
      apsKg,
      rcsKg,
      staged,
      this.perturbations.cgShiftWithBurn,
      staged ? 0 : this.#descentStageKg
    );
  }

  #substep(h: number, cmd: AscentStageCommand): Vec3 {
    const s = this.#state;
    // The engine's valves are fed through the staging circuit: nothing lights before staging.
    const aps = stepApsEngine(s.aps, true, cmd.apsOpen && s.staged, s.apsPropellantKg, h);
    const rcs = stepRcsJets(
      s.rcsJets,
      cmd.rcsChannel5,
      cmd.rcsChannel6,
      s.rcsPropellantKg,
      h,
      this.#minImpulseCreditSec
    );
    const engine = computeApsForceAndTorque(aps, s.mass.cgBodyM);
    const jets = computeRcsForceAndTorque(rcs.jets, s.mass.cgBodyM);
    const force = vecScale(
      vecAdd(engine.forceBodyN, jets.forceBodyN),
      1 / Math.max(s.mass.totalMassKg, 1)
    );
    const apsPropellantKg = Math.max(0, s.apsPropellantKg - aps.massFlowKgPerSec * h);
    const rcsPropellantKg = Math.max(0, s.rcsPropellantKg - rcs.totalMassFlowKgPerSec * h);
    const missionTimeSec = s.missionTimeSec + h;
    const spent = {
      ...s,
      missionTimeSec,
      aps,
      apsPropellantKg,
      rcsPropellantKg,
      apsBurnSec: s.apsBurnSec + (aps.ignited ? h : 0),
      mass: this.#massOf(apsPropellantKg, rcsPropellantKg, s.staged),
      rcsJets: rcs.jets,
    };

    if (s.site) {
      // The ground carries Eagle until thrust exceeds its weight there
      const weight = quatInvRotateVec(
        s.site.attitudeEnu,
        vecScale(computeLunarGravityEnu(s.site.positionEnuM, ZERO_VEC3, this.perturbations), -1)
      );
      if (vecDot(force, weight) < vecDot(weight, weight)) {
        const motion = standing(s.site, missionTimeSec);
        const { imu, pipaDeltaPulses } = stepImu(
          s.imu,
          weight,
          motion.attitude,
          ZERO_VEC3,
          h,
          this.#platform
        );
        this.#state = { ...spent, ...motion, specificForceBodyMps2: weight, imu };
        return pipaDeltaPulses;
      }
    }

    const { inertia, invInertia } = buildInertiaAndInverse(s.mass);
    const torque = vecAdd(engine.torqueBodyNm, jets.torqueBodyNm);
    const evaluate = (y: Rigid6DofState, tOffsetSec: number): Rigid6DofDerivative => {
      const q = quatNormalize(y.quat);
      const gravity = computeCislunarGravityEci(
        y.pos,
        s.missionTimeSec + tOffsetSec,
        this.perturbations
      );
      const totalAccel = vecAdd(gravity, quatRotateVec(q, force));
      return {
        posDot: y.vel,
        velDot: totalAccel,
        quatDot: quatDerivative(q, y.omegaBody),
        omegaDot: eulerAngularAccel(inertia, invInertia, y.omegaBody, torque),
        specificForceBody: force,
        totalAccel,
      };
    };
    const { state } = rk4StepRigid6Dof(
      {
        pos: s.positionEciM,
        vel: s.velocityEciMps,
        quat: s.attitude,
        omegaBody: s.angularVelocityBodyRadPerSec,
      },
      h,
      evaluate
    );
    const { imu, pipaDeltaPulses } = stepImu(
      s.imu,
      force,
      state.quat,
      state.omegaBody,
      h,
      this.#platform
    );
    this.#state = {
      ...spent,
      positionEciM: state.pos,
      velocityEciMps: state.vel,
      attitude: state.quat,
      angularVelocityBodyRadPerSec: state.omegaBody,
      specificForceBodyMps2: force,
      site: null,
      imu,
    };
    return pipaDeltaPulses;
  }
}
