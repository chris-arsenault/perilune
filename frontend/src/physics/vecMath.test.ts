import { describe, expect, it } from "vitest";
import { DEG_TO_RAD, IDENTITY_QUAT, ZERO_VEC3, type Mat3, type Vec3 } from "../contracts";
import {
  rk4CombineQuat,
  rk4CombineVec3,
  rk4StepBallisticBody,
  rk4StepRigid6Dof,
} from "./integrator";
import {
  buildInertiaMatrix,
  eulerAngularAccel,
  eulerZYXToQuat,
  invertMat3,
  mat3Mul,
  mat3MulVec,
  quatAddScaled,
  quatConj,
  quatDerivative,
  quatFromAxisAngle,
  quatFromVectors,
  quatInvRotateVec,
  quatMul,
  quatNormalize,
  quatRotateVec,
  quatToEulerZYX,
  vecCross,
  vecDot,
  vecNorm,
} from "./vecMath";

describe("vecMath — float64 vector, Hamilton quaternion & 3x3 matrix ops", () => {
  it("enforces right-handed cross product (X × Y = Z)", () => {
    const z = vecCross([1, 0, 0], [0, 1, 0]);
    expect(z).toEqual([0, 0, 1]);
    expect(vecCross([0, 1, 0], [0, 0, 1])).toEqual([1, 0, 0]);
    expect(vecCross([0, 0, 1], [1, 0, 0])).toEqual([0, 1, 0]);
  });

  it("round-trips quaternion rotation and inverse rotation accurately", () => {
    const q = eulerZYXToQuat(0.35, -0.42, 1.15);
    const v: Vec3 = [12.5, -4.2, 8.7];
    const vEnu = quatRotateVec(q, v);
    const vBack = quatInvRotateVec(q, vEnu);

    expect(vecNorm(vEnu)).toBeCloseTo(vecNorm(v), 12);
    expect(vBack[0]).toBeCloseTo(v[0], 12);
    expect(vBack[1]).toBeCloseTo(v[1], 12);
    expect(vBack[2]).toBeCloseTo(v[2], 12);

    // q * conj(q) = identity
    const id = quatMul(q, quatConj(q));
    expect(id[0]).toBeCloseTo(1, 14);
    expect(id[1]).toBeCloseTo(0, 14);
    expect(id[2]).toBeCloseTo(0, 14);
    expect(id[3]).toBeCloseTo(0, 14);
  });

  it("round-trips intrinsic Z-Y-X Euler angles and handles gimbal lock", () => {
    const cases: readonly [number, number, number][] = [
      [0, 0, 0],
      [25 * DEG_TO_RAD, -35 * DEG_TO_RAD, 140 * DEG_TO_RAD],
      [-70 * DEG_TO_RAD, 60 * DEG_TO_RAD, -120 * DEG_TO_RAD],
      [0, 0, Math.PI * 0.99],
    ];

    for (const [roll, pitch, yaw] of cases) {
      const q = eulerZYXToQuat(roll, pitch, yaw);
      const [r2, p2, y2] = quatToEulerZYX(q);
      expect(r2).toBeCloseTo(roll, 11);
      expect(p2).toBeCloseTo(pitch, 11);
      expect(y2).toBeCloseTo(yaw, 11);
    }

    // Gimbal lock at pitch = +90 deg should produce valid finite angles reconstructing same q
    const qLock = eulerZYXToQuat(0, Math.PI / 2, 0.4);
    const [rl, pl, yl] = quatToEulerZYX(qLock);
    expect(Number.isFinite(rl)).toBe(true);
    expect(pl).toBeCloseTo(Math.PI / 2, 11);
    const qRebuilt = eulerZYXToQuat(rl, pl, yl);
    const dot =
      qLock[0] * qRebuilt[0] +
      qLock[1] * qRebuilt[1] +
      qLock[2] * qRebuilt[2] +
      qLock[3] * qRebuilt[3];
    expect(Math.abs(dot)).toBeCloseTo(1, 11);
  });

  it("rotates vectors accurately via quatFromVectors including antiparallel case", () => {
    const q1 = quatFromVectors([1, 0, 0], [0, 1, 0]);
    const r1 = quatRotateVec(q1, [1, 0, 0]);
    expect(r1[0]).toBeCloseTo(0, 12);
    expect(r1[1]).toBeCloseTo(1, 12);
    expect(r1[2]).toBeCloseTo(0, 12);

    // Antiparallel 180 deg flip
    const qFlip = quatFromVectors([0, 0, 1], [0, 0, -1]);
    const rFlip = quatRotateVec(qFlip, [0, 0, 1]);
    expect(rFlip[0]).toBeCloseTo(0, 12);
    expect(rFlip[1]).toBeCloseTo(0, 12);
    expect(rFlip[2]).toBeCloseTo(-1, 12);
  });

  it("integrates quatDerivative consistently with constant body angular rate", () => {
    // Rotate about +Z at 1 rad/s for pi/2 s -> 90 deg rotation
    let q = quatFromAxisAngle([0, 0, 1], 0);
    const omega: Vec3 = [0, 0, 1];
    const steps = 1000;
    const dt = (Math.PI * 0.5) / steps;

    for (let i = 0; i < steps; i++) {
      const k1 = quatDerivative(q, omega);
      const q2 = quatNormalize([
        q[0] + 0.5 * dt * k1[0],
        q[1] + 0.5 * dt * k1[1],
        q[2] + 0.5 * dt * k1[2],
        q[3] + 0.5 * dt * k1[3],
      ]);
      const k2 = quatDerivative(q2, omega);
      const q3 = quatNormalize([
        q[0] + 0.5 * dt * k2[0],
        q[1] + 0.5 * dt * k2[1],
        q[2] + 0.5 * dt * k2[2],
        q[3] + 0.5 * dt * k2[3],
      ]);
      const k3 = quatDerivative(q3, omega);
      const q4 = quatNormalize([
        q[0] + dt * k3[0],
        q[1] + dt * k3[1],
        q[2] + dt * k3[2],
        q[3] + dt * k3[3],
      ]);
      const k4 = quatDerivative(q4, omega);
      q = quatNormalize([
        q[0] + (dt / 6) * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]),
        q[1] + (dt / 6) * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]),
        q[2] + (dt / 6) * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2]),
        q[3] + (dt / 6) * (k1[3] + 2 * k2[3] + 2 * k3[3] + k4[3]),
      ]);
    }

    const rotatedX = quatRotateVec(q, [1, 0, 0]);
    expect(rotatedX[0]).toBeCloseTo(0, 10);
    expect(rotatedX[1]).toBeCloseTo(1, 10);
    expect(rotatedX[2]).toBeCloseTo(0, 10);
  });

  it("inverts full symmetric 3x3 inertia matrices with off-diagonal products accurately", () => {
    const inertia = buildInertiaMatrix([32_500, 34_100, 26_800], [-420, 810, -350]);
    const invInertia = invertMat3(inertia);
    const prod = mat3Mul(inertia, invInertia);
    const identity: Mat3 = [1, 0, 0, 0, 1, 0, 0, 0, 1];

    for (let i = 0; i < 9; i++) {
      expect(prod[i]).toBeCloseTo(identity[i], 13);
    }

    // Verify Euler's equation satisfies I * omega_dot + omega x (I * omega) = torque
    const omega: Vec3 = [0.15, -0.22, 0.08];
    const torque: Vec3 = [120, -250, 90];
    const omegaDot = eulerAngularAccel(inertia, invInertia, omega, torque);

    const lhs1 = mat3MulVec(inertia, omegaDot);
    const lhs2 = vecCross(omega, mat3MulVec(inertia, omega));
    expect(lhs1[0] + lhs2[0]).toBeCloseTo(torque[0], 10);
    expect(lhs1[1] + lhs2[1]).toBeCloseTo(torque[1], 10);
    expect(lhs1[2] + lhs2[2]).toBeCloseTo(torque[2], 10);

    // Rotational kinetic energy rate dT/dt = omega · torque under zero torque is zero
    const zeroTorqueDot = eulerAngularAccel(inertia, invInertia, omega, [0, 0, 0]);
    const dTdt = vecDot(omega, mat3MulVec(inertia, zeroTorqueDot));
    expect(dTdt).toBeCloseTo(0, 10);
  });

  it("exposes quatAddScaled and shared RK4 integrators for rigid 6-DOF and ballistic bodies", () => {
    expect(quatAddScaled([1, 2, 3, 4], [0.5, -1, 2, 0.25], 2)).toEqual([2, 0, 7, 4.5]);
    expect(rk4CombineVec3([1, 0, 0], [1, 0, 0], [1, 0, 0], [1, 0, 0], [1, 0, 0], 0.5)).toEqual([
      1.5, 0, 0,
    ]);

    const qStep = rk4CombineQuat(
      IDENTITY_QUAT,
      [0, 0, 0, 0.5],
      [0, 0, 0, 0.5],
      [0, 0, 0, 0.5],
      [0, 0, 0, 0.5],
      0.01
    );
    expect(Math.hypot(qStep[0], qStep[1], qStep[2], qStep[3])).toBeCloseTo(1, 14);

    // Constant acceleration ballistic propagation matches exact kinematics x = 0.5*a*t^2
    let ball = {
      pos: ZERO_VEC3,
      vel: ZERO_VEC3,
      attitude: IDENTITY_QUAT,
      omegaBody: [0, 0, 1] as Vec3,
    };
    const steps = 100;
    const h = 0.01;
    for (let i = 0; i < steps; i++) {
      ball = rk4StepBallisticBody(ball, h, () => [0, 0, -2]);
    }
    expect(ball.pos[2]).toBeCloseTo(-1.0, 12);
    expect(ball.vel[2]).toBeCloseTo(-2.0, 12);
    const rotX = quatRotateVec(ball.attitude, [1, 0, 0]);
    expect(rotX[0]).toBeCloseTo(Math.cos(1), 10);
    expect(rotX[1]).toBeCloseTo(Math.sin(1), 10);

    // Pure 6-DOF RK4 step under constant acceleration & torque
    const rigid = rk4StepRigid6Dof(
      { pos: ZERO_VEC3, vel: ZERO_VEC3, quat: IDENTITY_QUAT, omegaBody: ZERO_VEC3 },
      0.5,
      (y) => ({
        posDot: y.vel,
        velDot: [0, 0, 4],
        quatDot: quatDerivative(y.quat, y.omegaBody),
        omegaDot: [0, 2, 0],
        specificForceBody: [0, 0, 4],
        totalAccel: [0, 0, 4],
      })
    );
    expect(rigid.state.pos[2]).toBeCloseTo(0.5, 12);
    expect(rigid.state.vel[2]).toBeCloseTo(2.0, 12);
    expect(rigid.state.omegaBody[1]).toBeCloseTo(1.0, 12);
    expect(rigid.avgAccel).toEqual([0, 0, 4]);
    expect(rigid.avgSpecificForceBody).toEqual([0, 0, 4]);
  });
});
