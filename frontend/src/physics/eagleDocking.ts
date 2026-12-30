/** Docking seen from Eagle: the sight in the overhead window, and how the craft sit once latched. */

import {
  DOCKED_EYE_TO_TARGET_M,
  type DockingSight,
  type MassProperties,
  type Quat,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import { CSM_COLLAR_BODY_M, LM_DOCKED_TO_CSM, LM_DROGUE_BODY_M, type DockingBody } from "./docking";
import {
  quatConj,
  quatInvRotateVec,
  quatMul,
  quatRotateVec,
  vecAdd,
  vecCross,
  vecDot,
  vecNorm,
  vecScale,
  vecSub,
} from "./vecMath";

/** The commander's eye under the overhead window, on Eagle's axes (m). */
const EYE_BODY_M: Vec3 = [0.25, 0.56, 1.7];
/** Half-angle of the view through the window (rad). */
const WINDOW_HALF_ANGLE_RAD = 0.6;

/** A point on Eagle's axes, on Columbia's axes when the two are docked. */
const onColumbia = (pointBody: Vec3): Vec3 =>
  vecAdd(CSM_COLLAR_BODY_M, quatRotateVec(LM_DOCKED_TO_CSM, vecSub(pointBody, LM_DROGUE_BODY_M)));

/** The target in Columbia's window stands straight above the eye when the craft are docked. */
const TARGET_BODY_M = onColumbia(vecAdd(EYE_BODY_M, [0, 0, DOCKED_EYE_TO_TARGET_M]));

/** The sight picture on Eagle's axes, or `null` when the target is not in the window. */
export function lookThroughOverheadWindow(lm: DockingBody, csm: DockingBody): DockingSight | null {
  const motion = (body: DockingBody, point: Vec3): readonly [Vec3, Vec3] => [
    vecAdd(body.originM, quatRotateVec(body.attitude, point)),
    vecAdd(
      body.velocityMps,
      quatRotateVec(body.attitude, vecCross(body.omegaBody, vecSub(point, body.cgBodyM)))
    ),
  ];
  const [eye, eyeVel] = motion(lm, EYE_BODY_M);
  const [target, targetVel] = motion(csm, TARGET_BODY_M);
  const toTarget = vecSub(target, eye);
  const distance = vecNorm(toTarget);
  const [x, y, z] = quatInvRotateVec(lm.attitude, toTarget);
  if (z <= 0 || Math.atan2(Math.hypot(x, y), z) > WINDOW_HALF_ANGLE_RAD) return null;

  const [w, ...turn] = quatMul(quatConj(lm.attitude), quatMul(csm.attitude, LM_DOCKED_TO_CSM));
  const half = Math.hypot(...turn);
  const side = w < 0 ? -1 : 1;
  const scale = half < 1e-9 ? 2 * side : (2 * side * Math.atan2(half, Math.abs(w))) / half;
  return {
    rangeM: distance - DOCKED_EYE_TO_TARGET_M,
    rangeRateMps: vecDot(vecSub(targetVel, eyeVel), vecScale(toTarget, 1 / distance)),
    lineOfSightRad: [Math.atan2(x, z), Math.atan2(y, z)],
    attitudeErrorRad: [turn[0] * scale, turn[1] * scale, turn[2] * scale],
  };
}

/** Speed at which Columbia backs away from Eagle (m/s). */
export const SEPARATION_MPS = 0.12;

interface Adrift {
  readonly positionEciM: Vec3;
  readonly velocityEciMps: Vec3;
  readonly attitude: Quat;
}

/**
 * Undocking: each keeps its place, attitude and velocity in the stack, but Columbia backs away. As on
 * Apollo 11 that is her part, so that Eagle's orbit stays the one DOI was planned from.
 */
export function undock(
  stack: Pick<
    VehicleState6Dof,
    "positionEnuM" | "velocityEnuMps" | "attitude" | "angularVelocityBodyRadPerSec" | "mass"
  >,
  csm: MassProperties,
  lm: MassProperties
): readonly [columbia: Adrift, eagle: Adrift] {
  const { attitude } = stack;
  /** A centre of mass `at` on the stack's axes, pushed at `pushMps` along the probe. */
  const part = (at: Vec3, pushMps: number) => {
    const arm = vecSub(at, stack.mass.cgBodyM);
    const [x, y, z] = vecCross(stack.angularVelocityBodyRadPerSec, arm);
    return {
      positionEciM: vecAdd(stack.positionEnuM, quatRotateVec(attitude, arm)),
      velocityEciMps: vecAdd(stack.velocityEnuMps, quatRotateVec(attitude, [x, y, z + pushMps])),
    };
  };
  return [
    { ...part(csm.cgBodyM, -SEPARATION_MPS), attitude },
    {
      ...part(onColumbia(lm.cgBodyM), 0),
      attitude: quatMul(attitude, LM_DOCKED_TO_CSM),
    },
  ];
}

/** Where Eagle's centre of mass sits from Columbia's, on her axes, once latched, and the turn. */
export function dockedPose(
  csmCgBodyM: Vec3,
  lmCgBodyM: Vec3
): { readonly offsetM: Vec3; readonly turn: Quat } {
  return { offsetM: vecSub(onColumbia(lmCgBodyM), csmCgBodyM), turn: LM_DOCKED_TO_CSM };
}
