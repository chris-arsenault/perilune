/**
 * Pure float64 4th-order Runge-Kutta (RK4) integrators for 6-DOF rigid spacecraft
 * (with optional coupled auxiliary states such as propellant slosh) and free-tumble
 * ballistic companion bodies.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import type { Quat, Vec3 } from "../contracts";
import { quatAddScaled, quatDerivative, quatNormalize, vecAddScaled } from "./vecMath";

/** Translational and rotational state of a 6-DOF rigid body. */
export interface Rigid6DofState {
  readonly pos: Vec3;
  readonly vel: Vec3;
  readonly quat: Quat;
  readonly omegaBody: Vec3;
}

/** Time derivative and diagnostic accelerations evaluated at an RK4 stage. */
export interface Rigid6DofDerivative {
  readonly posDot: Vec3;
  readonly velDot: Vec3;
  readonly quatDot: Quat;
  readonly omegaDot: Vec3;
  readonly specificForceBody: Vec3;
  readonly totalAccel: Vec3;
}

/** Integrated 6-DOF state and RK4-averaged acceleration diagnostics over a step. */
export interface Rigid6DofStepResult {
  readonly state: Rigid6DofState;
  readonly avgAccel: Vec3;
  readonly avgSpecificForceBody: Vec3;
}

/** Adapter for advancing and combining an optional coupled auxiliary state (e.g. propellant slosh). */
export interface AuxStateAdapter<TAux, TAuxDeriv> {
  readonly advance: (base: TAux, deriv: TAuxDeriv, dt: number) => TAux;
  readonly combine: (
    y0: TAux,
    k1: TAuxDeriv,
    k2: TAuxDeriv,
    k3: TAuxDeriv,
    k4: TAuxDeriv,
    h: number
  ) => TAux;
}

/** State of a free-tumble ballistic body (spent stages, jettisoned hardware, coasting spacecraft). */
export interface BallisticBodyState {
  readonly pos: Vec3;
  readonly vel: Vec3;
  readonly attitude: Quat;
  readonly omegaBody: Vec3;
}

/** Combine 4 RK4 vector derivatives: `y0 + (h / 6) * (k1 + 2*k2 + 2*k3 + k4)`. */
export function rk4CombineVec3(y0: Vec3, k1: Vec3, k2: Vec3, k3: Vec3, k4: Vec3, h: number): Vec3 {
  const w6 = h / 6;
  return [
    y0[0] + w6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]),
    y0[1] + w6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]),
    y0[2] + w6 * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2]),
  ];
}

/** Combine 4 RK4 quaternion derivatives and re-normalize onto the unit 3-sphere. */
export function rk4CombineQuat(q0: Quat, k1: Quat, k2: Quat, k3: Quat, k4: Quat, h: number): Quat {
  const w6 = h / 6;
  return quatNormalize([
    q0[0] + w6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]),
    q0[1] + w6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]),
    q0[2] + w6 * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2]),
    q0[3] + w6 * (k1[3] + 2 * k2[3] + 2 * k3[3] + k4[3]),
  ]);
}

/** Compute the classical RK4 weighted average `(k1 + 2*k2 + 2*k3 + k4) / 6` of 4 vectors. */
export function rk4AverageVec3(k1: Vec3, k2: Vec3, k3: Vec3, k4: Vec3): Vec3 {
  return [
    (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]) / 6,
    (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]) / 6,
    (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2]) / 6,
  ];
}

/** Advance a pure 6-DOF rigid body state by step `h` (s) using classical RK4. */
export function rk4StepRigid6Dof(
  y0: Rigid6DofState,
  h: number,
  evaluate: (state: Rigid6DofState, tOffsetSec: number) => Rigid6DofDerivative
): Rigid6DofStepResult;

/** Advance a 6-DOF rigid body state coupled with an auxiliary state (e.g. slosh) by step `h` (s). */
export function rk4StepRigid6Dof<TAux, TAuxDeriv>(
  y0: Rigid6DofState & { readonly aux: TAux },
  h: number,
  evaluate: (
    state: Rigid6DofState & { readonly aux: TAux },
    tOffsetSec: number
  ) => Rigid6DofDerivative & { readonly auxDot: TAuxDeriv },
  auxAdapter: AuxStateAdapter<TAux, TAuxDeriv>
): Rigid6DofStepResult & { readonly aux: TAux };

export function rk4StepRigid6Dof<TAux = undefined, TAuxDeriv = undefined>(
  y0: Rigid6DofState & { readonly aux?: TAux },
  h: number,
  evaluate: (
    state: Rigid6DofState & { readonly aux: TAux },
    tOffsetSec: number
  ) => Rigid6DofDerivative & { readonly auxDot?: TAuxDeriv },
  auxAdapter?: AuxStateAdapter<TAux, TAuxDeriv>
): Rigid6DofStepResult & { readonly aux?: TAux } {
  const halfH = 0.5 * h;
  const start = y0 as Rigid6DofState & { readonly aux: TAux };

  const advance = (
    d: Rigid6DofDerivative & { readonly auxDot?: TAuxDeriv },
    dt: number
  ): Rigid6DofState & { readonly aux: TAux } => {
    const pos = vecAddScaled(y0.pos, d.posDot, dt);
    const vel = vecAddScaled(y0.vel, d.velDot, dt);
    const quat = quatNormalize(quatAddScaled(y0.quat, d.quatDot, dt));
    const omegaBody = vecAddScaled(y0.omegaBody, d.omegaDot, dt);
    if (auxAdapter) {
      return {
        pos,
        vel,
        quat,
        omegaBody,
        aux: auxAdapter.advance(start.aux, d.auxDot as TAuxDeriv, dt),
      };
    }
    return { pos, vel, quat, omegaBody, aux: undefined as TAux };
  };

  const k1 = evaluate(start, 0);
  const k2 = evaluate(advance(k1, halfH), halfH);
  const k3 = evaluate(advance(k2, halfH), halfH);
  const k4 = evaluate(advance(k3, h), h);

  const state: Rigid6DofState = {
    pos: rk4CombineVec3(y0.pos, k1.posDot, k2.posDot, k3.posDot, k4.posDot, h),
    vel: rk4CombineVec3(y0.vel, k1.velDot, k2.velDot, k3.velDot, k4.velDot, h),
    quat: rk4CombineQuat(y0.quat, k1.quatDot, k2.quatDot, k3.quatDot, k4.quatDot, h),
    omegaBody: rk4CombineVec3(y0.omegaBody, k1.omegaDot, k2.omegaDot, k3.omegaDot, k4.omegaDot, h),
  };

  const avgAccel = rk4AverageVec3(k1.totalAccel, k2.totalAccel, k3.totalAccel, k4.totalAccel);
  const avgSpecificForceBody = rk4AverageVec3(
    k1.specificForceBody,
    k2.specificForceBody,
    k3.specificForceBody,
    k4.specificForceBody
  );

  if (auxAdapter) {
    return {
      state,
      avgAccel,
      avgSpecificForceBody,
      aux: auxAdapter.combine(
        start.aux,
        k1.auxDot as TAuxDeriv,
        k2.auxDot as TAuxDeriv,
        k3.auxDot as TAuxDeriv,
        k4.auxDot as TAuxDeriv,
        h
      ),
    };
  }

  return { state, avgAccel, avgSpecificForceBody };
}

/**
 * Advance a ballistic body with constant body-frame tumble rate `omegaBody` by step `h` (s)
 * using classical RK4 for both translational trajectory and unit quaternion kinematics.
 */
export function rk4StepBallisticBody(
  state: BallisticBodyState,
  h: number,
  evalAccel: (pos: Vec3, vel: Vec3) => Vec3
): BallisticBodyState {
  const halfH = 0.5 * h;

  const a1 = evalAccel(state.pos, state.vel);
  const p2 = vecAddScaled(state.pos, state.vel, halfH);
  const v2 = vecAddScaled(state.vel, a1, halfH);
  const a2 = evalAccel(p2, v2);

  const p3 = vecAddScaled(state.pos, v2, halfH);
  const v3 = vecAddScaled(state.vel, a2, halfH);
  const a3 = evalAccel(p3, v3);

  const p4 = vecAddScaled(state.pos, v3, h);
  const v4 = vecAddScaled(state.vel, a3, h);
  const a4 = evalAccel(p4, v4);

  const pos = rk4CombineVec3(state.pos, state.vel, v2, v3, v4, h);
  const vel = rk4CombineVec3(state.vel, a1, a2, a3, a4, h);

  const q1 = quatDerivative(state.attitude, state.omegaBody);
  const q2 = quatDerivative(
    quatNormalize(quatAddScaled(state.attitude, q1, halfH)),
    state.omegaBody
  );
  const q3 = quatDerivative(
    quatNormalize(quatAddScaled(state.attitude, q2, halfH)),
    state.omegaBody
  );
  const q4 = quatDerivative(quatNormalize(quatAddScaled(state.attitude, q3, h)), state.omegaBody);
  const attitude = rk4CombineQuat(state.attitude, q1, q2, q3, q4, h);

  return { pos, vel, attitude, omegaBody: state.omegaBody };
}
