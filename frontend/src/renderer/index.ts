/**
 * Public exports for the Perilune WebGL2 super-HD vector wireframe renderer.
 */

export { CameraController } from "./camera";
export { buildDynamicOverlays, createDefaultOverlayFlags } from "./dynamicOverlay";
export {
  LM_GEOMETRY_CONSTANTS,
  applyDpsGimbalRotation,
  buildLmOccluderMesh,
  buildLmWireframe,
  computeGimbaledExhaustDirBody,
  computeGimbaledNozzleExitBodyM,
  createDefaultLmGeometryState,
  type LmGeometryState,
} from "./geometry/lmGeometry";
export {
  APOLLO11_REGIONAL_CRATERS,
  APOLLO11_REGIONAL_MASSIFS,
  DEFAULT_TERRAIN_META,
  appendCurvedLunarCorridorGrid,
  appendLunarHorizonLimb,
  buildRegionalLunarPatch,
  buildTerrainPatchGeometry,
  computeRegionalLunarPatchKey,
  evaluateLocalReliefM,
  evaluatePlanetaryElevationM,
  evaluatePlanetaryReliefM,
  evaluateTerrainElevationM,
  extractMarchingSquaresContours,
  lunarCurvatureDropM,
  regionalPatchKeysEqual,
  type ContourSegment,
  type RegionalAltitudeBand,
  type RegionalCraterFeature,
  type RegionalLunarPatch,
  type RegionalLunarPatchKey,
  type RegionalMassifFeature,
  type TerrainPatchGeometry,
} from "./geometry/terrainGeometry";
export {
  LINE_INSTANCE_STRIDE_BYTES,
  LINE_INSTANCE_STRIDE_FLOATS,
  LineSegmentBatch,
  SolidMeshBuilder,
  type SolidMeshData,
} from "./lineBuffer";
export {
  bodyPointToCamRel,
  bodyPointToWorldEnu,
  mat4CameraRelativeTranslation,
  mat4Identity,
  mat4LookAtCameraRelative,
  mat4ModelBodyToCamRel,
  mat4Multiply,
  mat4Perspective,
  projectCamRelToNdc,
  quatFromAxisAngle,
  quatMultiply,
  quatNormalize,
  quatRotateVec3,
  worldToCameraRelative,
  worldToCameraRelativeF32,
  type Mat4,
} from "./math";
export { PALETTE, hexToRgba, withAlpha, type Rgba } from "./palette";
export { generateStarfieldData } from "./starfield";
export { createVectorRenderer } from "./vectorRenderer";
