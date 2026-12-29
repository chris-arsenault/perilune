/** Where the docking probe and drogue are, and what happens when they meet. */

import {
  DOCKED_EYE_TO_TARGET_M,
  RAD_TO_DEG,
  type DockingContact,
  type DockingSight,
  type Quat,
  type Vec3,
} from "../contracts";
import {
  quatConj,
  quatInvRotateVec,
  quatMul,
  quatRotateVec,
  vecAdd,
  vecAddScaled,
  vecCross,
  vecDot,
  vecNorm,
  vecScale,
  vecSub,
} from "./vecMath";

/** Columbia's docking collar, on the axes of the CSM (origin at the SPS gimbal plane) (m). */
export const CSM_COLLAR_BODY_M: Vec3 = [0, 0, 9.68];
/** Eagle's drogue, on the axes of the LM (m). */
export const LM_DROGUE_BODY_M: Vec3 = [-0.18, 0, 3.22];
/** Attitude of a docked Eagle on Columbia's axes: nose to nose, turned about the pitch axis. */
export const LM_DOCKED_TO_CSM: Quat = [0, 0, 1, 0];

/** Origins of the CSM, Eagle and the S-IVB in the assembled stack, from the J-2 gimbal plane (m). */
export const STACK_CSM_ORIGIN_Z_M = 27.0;
export const STACK_LM_ORIGIN_Z_M = 22.0;
export const STACK_S4B_ORIGIN_Z_M = 15.9;

/** Limits within which the Apollo probe captured. */
export const PROBE_LIMITS = {
  minClosingMps: 0.03,
  maxClosingMps: 0.305,
  maxLateralM: 0.305,
  maxLateralMps: 0.152,
  maxMisalignmentDeg: 10,
} as const;

/** Speed kept when the probe strikes out of limits and bounces. */
export const PROBE_RESTITUTION = 0.4;
/** Speed at which the springs part the docked spacecraft from the S-IVB (m/s). */
export const EXTRACTION_SPRING_MPS = 0.25;

/** A craft near docking: where its axes' origin is, and how it moves. */
export interface DockingBody {
  readonly originM: Vec3;
  readonly velocityMps: Vec3;
  readonly attitude: Quat;
  /** Body rates (rad/s) and the point they turn about, on body axes. */
  readonly omegaBody: Vec3;
  readonly cgBodyM: Vec3;
}

/** The probe against the drogue, on the drogue's axes: `z` out of the hatch. */
export interface DockingGeometry {
  readonly gapM: number;
  readonly lateralM: Vec3;
  readonly closingMps: number;
  readonly lateralMps: number;
  /** Turn that would line Columbia up with Eagle, on Columbia's axes (rad). */
  readonly attitudeErrorRad: Vec3;
}

function pointMotion(
  body: DockingBody,
  pointBody: Vec3
): readonly [position: Vec3, velocity: Vec3] {
  const turning = vecCross(body.omegaBody, vecSub(pointBody, body.cgBodyM));
  return [
    vecAdd(body.originM, quatRotateVec(body.attitude, pointBody)),
    vecAdd(body.velocityMps, quatRotateVec(body.attitude, turning)),
  ];
}

export function dockingGeometry(csm: DockingBody, lm: DockingBody): DockingGeometry {
  const [probe, probeVel] = pointMotion(csm, CSM_COLLAR_BODY_M);
  const [drogue, drogueVel] = pointMotion(lm, LM_DROGUE_BODY_M);
  const offset = quatInvRotateVec(lm.attitude, vecSub(probe, drogue));
  const velocity = quatInvRotateVec(lm.attitude, vecSub(probeVel, drogueVel));

  const lined = quatMul(lm.attitude, quatConj(LM_DOCKED_TO_CSM));
  const [w, x, y, z] = quatMul(quatConj(csm.attitude), lined);
  const side = w < 0 ? -1 : 1;
  const half = Math.hypot(x, y, z);
  const scale = half < 1e-9 ? 2 * side : (2 * side * Math.atan2(half, Math.abs(w))) / half;
  return {
    gapM: offset[2],
    lateralM: [offset[0], offset[1], 0],
    closingMps: -velocity[2],
    lateralMps: Math.hypot(velocity[0], velocity[1]),
    attitudeErrorRad: [x * scale, y * scale, z * scale],
  };
}

/** What the probe does at the moment it reaches the drogue. */
export function meetDrogue(g: DockingGeometry, missionTimeSec: number): DockingContact {
  const lateralM = vecNorm(g.lateralM);
  const misalignmentDeg = vecNorm(g.attitudeErrorRad) * RAD_TO_DEG;
  const captured =
    g.closingMps >= PROBE_LIMITS.minClosingMps &&
    g.closingMps <= PROBE_LIMITS.maxClosingMps &&
    lateralM <= PROBE_LIMITS.maxLateralM &&
    g.lateralMps <= PROBE_LIMITS.maxLateralMps &&
    misalignmentDeg <= PROBE_LIMITS.maxMisalignmentDeg;
  const { closingMps, lateralMps } = g;
  return { missionTimeSec, closingMps, lateralM, lateralMps, misalignmentDeg, captured };
}

/** Where the crewman's eye is in the docking window, and the target on Eagle's roof (m). */
const EYE_BODY_M: Vec3 = [0, 0, 8.38];
const TARGET_BODY_M: Vec3 = [-0.18, 0, 2.22];
/** Half-angle of the view through the window (rad). */
const WINDOW_HALF_ANGLE_RAD = 0.52;

/** The sight picture, or `null` when the target is not in the window. */
export function lookThroughDockingSight(csm: DockingBody, lm: DockingBody): DockingSight | null {
  const [eye, eyeVel] = pointMotion(csm, EYE_BODY_M);
  const [target, targetVel] = pointMotion(lm, TARGET_BODY_M);
  const toTarget = vecSub(target, eye);
  const distance = vecNorm(toTarget);
  const [x, y, z] = quatInvRotateVec(csm.attitude, toTarget);
  if (z <= 0 || Math.atan2(Math.hypot(x, y), z) > WINDOW_HALF_ANGLE_RAD) return null;
  return {
    rangeM: distance - DOCKED_EYE_TO_TARGET_M,
    rangeRateMps: vecDot(vecSub(targetVel, eyeVel), vecScale(toTarget, 1 / distance)),
    lineOfSightRad: [Math.atan2(x, z), Math.atan2(y, z)],
    attitudeErrorRad: dockingGeometry(csm, lm).attitudeErrorRad,
  };
}

/** Velocities of two bodies parted at `speedMps` along `axis`, the first one backwards. */
export function springApart(
  velocityMps: Vec3,
  axis: Vec3,
  speedMps: number,
  firstKg: number,
  secondKg: number
): readonly [first: Vec3, second: Vec3] {
  const total = firstKg + secondKg;
  return [
    vecAddScaled(velocityMps, axis, (-speedMps * secondKg) / total),
    vecAddScaled(velocityMps, axis, (speedMps * firstKg) / total),
  ];
}
