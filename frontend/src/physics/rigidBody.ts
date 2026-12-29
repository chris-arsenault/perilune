/** Rigid bodies that part, strike and join, with their linear and angular momentum accounted for. */

import type { MassProperties, Mat3, Quat, Vec3 } from "../contracts";
import {
  buildInertiaMatrix,
  invertMat3,
  mat3Mul,
  mat3MulVec,
  mat3Transpose,
  quatConj,
  quatInvRotateVec,
  quatMul,
  quatRotateVec,
  quatToMat3,
  vecAdd,
  vecAddScaled,
  vecCross,
  vecDot,
  vecScale,
  vecSub,
} from "./vecMath";

/** Mass and inertia about the center of mass, on the body's own axes. */
export interface BodyMass {
  readonly massKg: number;
  readonly cgBodyM: Vec3;
  readonly inertia: Mat3;
}

/** A moving body: position and velocity are those of its center of mass, on inertial axes. */
export interface RigidBody {
  readonly massKg: number;
  readonly inertia: Mat3;
  readonly posM: Vec3;
  readonly velMps: Vec3;
  readonly attitude: Quat;
  readonly omegaBody: Vec3;
}

const plus = (a: Mat3, b: Mat3, scale = 1): Mat3 =>
  a.map((x, i) => x + scale * b[i]) as unknown as Mat3;

/** Inertia of a point mass at `r`. */
function pointInertia(massKg: number, [x, y, z]: Vec3): Mat3 {
  return [
    y * y + z * z,
    -x * y,
    -x * z,
    -x * y,
    x * x + z * z,
    -y * z,
    -x * z,
    -y * z,
    x * x + y * y,
  ].map((v) => v * massKg) as unknown as Mat3;
}

export function bodyMass(mass: MassProperties): BodyMass {
  return {
    massKg: mass.totalMassKg,
    cgBodyM: mass.cgBodyM,
    inertia: buildInertiaMatrix(mass.inertiaDiagKgM2, mass.inertiaProductsKgM2),
  };
}

/** What is left of `whole` without `part`, both given on the same axes and from the same origin. */
export function without(whole: BodyMass, part: BodyMass): BodyMass {
  const massKg = whole.massKg - part.massKg;
  const cgBodyM = vecScale(
    vecAddScaled(vecScale(whole.cgBodyM, whole.massKg), part.cgBodyM, -part.massKg),
    1 / massKg
  );
  const partAbout = plus(
    part.inertia,
    pointInertia(part.massKg, vecSub(part.cgBodyM, whole.cgBodyM))
  );
  const rest = plus(whole.inertia, partAbout, -1);
  const inertia = plus(rest, pointInertia(massKg, vecSub(cgBodyM, whole.cgBodyM)), -1);
  return { massKg, cgBodyM, inertia };
}

/** Velocity of the material of `body` at a point. */
export function velocityAt(body: RigidBody, pointM: Vec3): Vec3 {
  const arm = quatInvRotateVec(body.attitude, vecSub(pointM, body.posM));
  return vecAdd(body.velMps, quatRotateVec(body.attitude, vecCross(body.omegaBody, arm)));
}

/** Spin angular momentum about the body's own center of mass, on inertial axes. */
function spin(body: RigidBody): Vec3 {
  return quatRotateVec(body.attitude, mat3MulVec(body.inertia, body.omegaBody));
}

/** Linear momentum, and angular momentum about `aboutM`, of some bodies together. */
export function momentumOf(
  bodies: readonly RigidBody[],
  aboutM: Vec3
): { readonly linear: Vec3; readonly angular: Vec3 } {
  let linear: Vec3 = [0, 0, 0];
  let angular: Vec3 = [0, 0, 0];
  for (const b of bodies) {
    const p = vecScale(b.velMps, b.massKg);
    linear = vecAdd(linear, p);
    angular = vecAdd(angular, vecAdd(spin(b), vecCross(vecSub(b.posM, aboutM), p)));
  }
  return { linear, angular };
}

function push(body: RigidBody, impulse: Vec3, pointM: Vec3): RigidBody {
  const torque = quatInvRotateVec(body.attitude, vecCross(vecSub(pointM, body.posM), impulse));
  return {
    ...body,
    velMps: vecAddScaled(body.velMps, impulse, 1 / body.massKg),
    omegaBody: vecAdd(body.omegaBody, mat3MulVec(invertMat3(body.inertia), torque)),
  };
}

/** Speed along `axis` that a unit impulse there gives the body's material at that point. */
function yieldTo(body: RigidBody, axis: Vec3, pointM: Vec3): number {
  const still = { ...body, velMps: [0, 0, 0], omegaBody: [0, 0, 0] } as const;
  return vecDot(velocityAt(push(still, axis, pointM), pointM), axis);
}

/**
 * Equal and opposite impulses at one point: `first` gains `speedMps` along `axis` there, as seen
 * from `second`.
 */
export function pushApart(
  first: RigidBody,
  second: RigidBody,
  pointM: Vec3,
  axis: Vec3,
  speedMps: number
): readonly [first: RigidBody, second: RigidBody] {
  const impulse = speedMps / (yieldTo(first, axis, pointM) + yieldTo(second, axis, pointM));
  return [
    push(first, vecScale(axis, impulse), pointM),
    push(second, vecScale(axis, -impulse), pointM),
  ];
}

/** One body made of two, on the axes of the first. */
export function join(first: RigidBody, second: RigidBody): RigidBody {
  const massKg = first.massKg + second.massKg;
  const posM = vecScale(
    vecAdd(vecScale(first.posM, first.massKg), vecScale(second.posM, second.massKg)),
    1 / massKg
  );
  const { attitude } = first;
  const { linear, angular } = momentumOf([first, second], posM);
  const turn = quatToMat3(quatMul(quatConj(attitude), second.attitude));
  const secondInertia = mat3Mul(mat3Mul(turn, second.inertia), mat3Transpose(turn));
  const arm = (b: RigidBody): Mat3 =>
    pointInertia(b.massKg, quatInvRotateVec(attitude, vecSub(b.posM, posM)));
  const inertia = plus(plus(first.inertia, arm(first)), plus(secondInertia, arm(second)));
  return {
    massKg,
    inertia,
    posM,
    velMps: vecScale(linear, 1 / massKg),
    attitude,
    omegaBody: mat3MulVec(invertMat3(inertia), quatInvRotateVec(attitude, angular)),
  };
}

/** `body` moving as part of `whole`. */
export function carriedBy(whole: RigidBody, body: RigidBody): RigidBody {
  return {
    ...body,
    velMps: velocityAt(whole, body.posM),
    omegaBody: quatInvRotateVec(body.attitude, quatRotateVec(whole.attitude, whole.omegaBody)),
  };
}
