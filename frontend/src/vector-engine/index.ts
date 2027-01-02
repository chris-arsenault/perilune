/**
 * Public entry point for `perilune/vector` — standalone WebGL2 super-HD 2D/3D
 * analytical capsule-SDF vector line, per-vertex colored fill, and RGBA16F
 * Dual-Kawase optical bloom + AgX filmic tone-mapping engine.
 */

export {
  BloomPipeline,
  DEFAULT_2D_HDR_COMPOSITE_OPTIONS,
  DEFAULT_3D_HDR_COMPOSITE_OPTIONS,
  createHdrCompositeOptions,
  type BloomPyramidLevelDim,
  type HdrFilmicCompositeOptions,
} from "./bloomPipeline";
export {
  FILL_VERTEX_STRIDE_BYTES,
  FILL_VERTEX_STRIDE_FLOATS,
  FillBatch,
  LINE_INSTANCE_STRIDE_BYTES,
  LINE_INSTANCE_STRIDE_FLOATS,
  LineSegmentBatch,
  SILHOUETTE_INSTANCE_STRIDE_BYTES,
  SILHOUETTE_INSTANCE_STRIDE_FLOATS,
  SolidMeshBuilder,
  computeSolidMeshNormals,
  extractSilhouetteEdges,
  type SolidMeshData,
} from "./lineBuffer";
export {
  GpuFillBuffer,
  GpuLineBuffer,
  VectorFillPipeline,
  VectorLinePipeline,
  createShaderProgram,
  type FillDrawOptions,
  type LineDrawOptions,
  type VectorBlendMode,
} from "./linePipeline";
export {
  bodyPointToCamRel,
  bodyPointToWorldEnu,
  clamp,
  createOrtho2DViewport,
  mat4CameraRelativeTranslation,
  mat4Identity,
  mat4LookAtCameraRelative,
  mat4ModelBodyToCamRel,
  mat4Multiply,
  mat4Ortho,
  mat4OrthoViewport,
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
  type Ortho2DViewport,
  type Ortho2DViewportOptions,
} from "./math";
export {
  addSolidBox,
  addSolidFrustum,
  pushWireBox,
  pushWireFrustumZ,
  type WireFrustumZOptions,
} from "./primitives";
export {
  ANAMORPHIC_STREAK_FS,
  BLOOM_BLUR_FS,
  BLOOM_COMPOSITE_FS,
  FLAT_FILL_FS,
  FLAT_FILL_VS,
  FULLSCREEN_QUAD_VS,
  HDR_FILMIC_COMPOSITE_FS,
  KAWASE_DOWN_FS,
  KAWASE_UP_FS,
  LINE_FS,
  LINE_VS,
} from "./shaders";
export {
  hexToRgba,
  withAlpha,
  type Mat4,
  type Quat,
  type Rgb,
  type Rgba,
  type Vec2,
  type Vec2Mut,
  type Vec3,
  type Vec3Mut,
} from "./types";
export { VectorCanvas, createVectorCanvas, type VectorCanvasOptions } from "./vectorCanvas";
