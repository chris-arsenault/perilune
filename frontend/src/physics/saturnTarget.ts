/**
 * The S-IVB with Eagle still in its adapter, once Columbia has left: the body to dock with. Its
 * own attitude control holds it steady on its thrusters. That control is part of this model, and
 * the LVDC takes no part in it.
 */

import { LM_STACK_MASS_KG, type Quat, type Vec3 } from "../contracts";
import type { CislunarStackConfig, MassProperties } from "../contracts";
import { STACK_CSM_ORIGIN_Z_M, STACK_LM_ORIGIN_Z_M, STACK_S4B_ORIGIN_Z_M } from "./docking";
import { bodyMass, velocityAt, without, type BodyMass, type RigidBody } from "./rigidBody";
import {
  clamp,
  quatConj,
  quatInvRotateVec,
  quatMul,
  quatRotateVec,
  vecAdd,
  vecSub,
} from "./vecMath";

/** Natural frequency (rad/s) and damping ratio of the hold, and its thrusters' limits (N*m). */
const HOLD_RAD_S = 0.05;
const HOLD_DAMPING = 0.8;
const HOLD_LIMIT_NM: Vec3 = [10_000, 10_000, 12_000];

/** Eagle as stowed, on the axes of the stack. */
const STOWED_LM: BodyMass = (() => {
  const [radiusM, lengthM] = [2.15, 6.4];
  const across = LM_STACK_MASS_KG * (0.25 * radiusM ** 2 + lengthM ** 2 / 12);
  const along = 0.5 * LM_STACK_MASS_KG * radiusM ** 2;
  return {
    massKg: LM_STACK_MASS_KG,
    cgBodyM: [0, 0, 22.8],
    inertia: [across, 0, 0, 0, across, 0, 0, 0, along],
  };
})();

export class SaturnTarget {
  public body: RigidBody;
  readonly #mass: BodyMass;
  readonly #hold: Quat;

  private constructor(mass: BodyMass, body: RigidBody) {
    this.#mass = mass;
    this.#hold = body.attitude;
    this.body = body;
  }

  /**
   * The target where its S-IVB is, moving as `motion` says. `massOf` gives the mass of the whole
   * stack and of Columbia alone.
   */
  public static at(
    s4bOriginM: Vec3,
    attitude: Quat,
    massOf: (config: CislunarStackConfig) => MassProperties,
    motion: (cgM: Vec3) => Pick<RigidBody, "velMps" | "omegaBody">
  ): SaturnTarget {
    const csm = bodyMass(massOf("CSM_FREE_TDE"));
    const mass = without(bodyMass(massOf("SIVB_STACK")), {
      ...csm,
      cgBodyM: vecAdd(csm.cgBodyM, [0, 0, STACK_CSM_ORIGIN_Z_M]),
    });
    const posM = vecAdd(
      s4bOriginM,
      quatRotateVec(attitude, vecSub(mass.cgBodyM, [0, 0, STACK_S4B_ORIGIN_Z_M]))
    );
    const { massKg, inertia } = mass;
    return new SaturnTarget(mass, { massKg, inertia, posM, attitude, ...motion(posM) });
  }

  /** Center of mass on Eagle's axes, which are the stack's while it is stowed. */
  public get cgFromLmM(): Vec3 {
    return vecSub(this.#mass.cgBodyM, [0, 0, STACK_LM_ORIGIN_Z_M]);
  }

  public get lmOriginM(): Vec3 {
    return this.pointAt(STACK_LM_ORIGIN_Z_M);
  }

  public get s4bOriginM(): Vec3 {
    return this.pointAt(STACK_S4B_ORIGIN_Z_M);
  }

  /** The S-IVB's own motion once Eagle has gone. */
  public withoutLm(): RigidBody {
    const left = without(this.#mass, STOWED_LM);
    const posM = this.pointAt(left.cgBodyM[2], left.cgBodyM);
    const velMps = velocityAt(this.body, posM);
    return { ...this.body, massKg: left.massKg, inertia: left.inertia, posM, velMps };
  }

  /** What the thrusters do about the attitude and rates, on the target's axes. */
  public holdTorque(): Vec3 {
    const { attitude, omegaBody, inertia } = this.body;
    const [w, ...axis] = quatMul(quatConj(attitude), this.#hold);
    const side = w < 0 ? -2 : 2;
    return axis.map((e, i) => {
      const accel = HOLD_RAD_S ** 2 * side * e - 2 * HOLD_DAMPING * HOLD_RAD_S * omegaBody[i];
      return clamp(inertia[4 * i] * accel, -HOLD_LIMIT_NM[i], HOLD_LIMIT_NM[i]);
    }) as unknown as Vec3;
  }

  private pointAt(z: number, [x, y]: Vec3 = [0, 0, 0]): Vec3 {
    const { posM, attitude } = this.body;
    return vecAdd(posM, quatRotateVec(attitude, vecSub([x, y, z], this.#mass.cgBodyM)));
  }
}

/** A vector on the axes of `from`, on the axes of `to`. */
export const reframe = (v: Vec3, from: RigidBody, to: RigidBody): Vec3 =>
  quatInvRotateVec(to.attitude, quatRotateVec(from.attitude, v));
