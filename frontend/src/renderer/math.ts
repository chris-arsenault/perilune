/**
 * Apollo/Perilune renderer math facade.
 *
 * Re-exports pure camera-relative float64 -> float32 linear algebra from
 * `../vector-engine` as the single canonical owner, adding only the
 * Apollo LM-specific structural origin helper.
 */

import type { Quat, Vec3 } from "../contracts";
import { quatRotateVec3, type Vec3Mut } from "../vector-engine";

export {
  bodyPointToCamRel,
  bodyPointToWorldEnu,
  clamp,
  mat4CameraRelativeTranslation,
  mat4Identity,
  mat4LookAtCameraRelative,
  mat4ModelBodyToCamRel,
  mat4Multiply,
  mat4Perspective,
  mat4TransformPoint4,
  projectCamRelToNdc,
  quatFromAxisAngle,
  quatMultiply,
  quatNormalize,
  quatRotateVec3,
  vec3Add,
  vec3Cross,
  vec3Dot,
  vec3Length,
  vec3LengthSq,
  vec3Lerp,
  vec3Normalize,
  vec3Scale,
  vec3Sub,
  worldToCameraRelative,
  worldToCameraRelativeF32,
  type Mat4,
  type Vec3Mut,
} from "../vector-engine";

/**
 * Compute the LM structural body origin in Local ENU from the physics
 * center-of-mass position (`vehicle.positionEnuM`) and instantaneous CG offset
 * (`vehicle.mass.cgBodyM`), matching `physics/landingGear.ts` so footpads sit
 * flush on the lunar surface as propellant burns and CG migrates.
 */
export function lmStructuralOriginEnu(cgPosEnuM: Vec3, attitude: Quat, cgBodyM: Vec3): Vec3Mut {
  const cgEnuOffset = quatRotateVec3(attitude, cgBodyM);
  return [
    cgPosEnuM[0] - cgEnuOffset[0],
    cgPosEnuM[1] - cgEnuOffset[1],
    cgPosEnuM[2] - cgEnuOffset[2],
  ];
}
