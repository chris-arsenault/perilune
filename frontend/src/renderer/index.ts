/**
 * Public exports for the Perilune WebGL2 super-HD vector wireframe renderer.
 */

export {
  CAMERA_STAGE_PROFILES,
  CameraController,
  computeFramedDistanceM,
  getCameraStageProfile,
  type CameraDesiredPose,
  type CameraStageProfile,
  type ModeOrbitParams,
} from "./camera";
export {
  STAGE_OVERLAY_BUILDERS,
  buildDynamicOverlays,
  createDefaultOverlayFlags,
  isCislunarStageSnapshot,
  isLaunchStageSnapshot,
  pushCgTriad,
  pushFlightVectors,
  pushPredictedTrajectory,
  pushTrajectoryRibbon,
  type FlightVectorScaleConfig,
  type PredictedTrajectoryDashStrategy,
  type StageOverlayBuilder,
  type TrajectoryRibbonStyle,
} from "./dynamicOverlay";
export {
  buildCelestialSphereOccluder,
  buildEarthGlobeGeometry,
  buildMoonGlobeGeometry,
  computeAngularPreservingBodyProxy,
  pushCelestialLimbRing,
  type CelestialBodyGeometry,
} from "./geometry/celestialBodyGeometry";
export {
  CSM_GEOMETRY_CONSTANTS,
  buildCsmStaticGeometry,
  buildS4bJ2BellDynamicGeometry,
  buildS4bSlaGeometry,
  buildSpsBellDynamicGeometry,
  pushCislunarPlumes,
  type CsmAssemblyGeometry,
  type CsmStaticGeometryOptions,
  type S4bSlaGeometryOptions,
} from "./geometry/csmGeometry";
export {
  addSolidBox,
  addSolidFrustum,
  applyGimbalRotation,
  pushWireBox,
  pushWireFrustumZ,
  sphericalCurvatureDropM,
  type WireFrustumZOptions,
} from "./geometry/primitives";
export {
  EARTH_GRID_RADIUS_M,
  EARTH_OCCLUDER_RADIUS_M,
  KSC_GROUND_LEVEL_Z_M,
  appendEarthAtmosphericHorizonAndBands,
  buildEarthOrbitalShell,
  buildKscPadGeometry,
  computeEarthOrbitalShellKey,
  earthCurvatureDropM,
  earthOrbitalShellKeysEqual,
  evaluateEarthAltitudeM,
  evaluateEarthLocalUpEnu,
  type EarthOrbitalShell,
  type EarthOrbitalShellKey,
  type KscPadGeometry,
} from "./geometry/kscPadGeometry";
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
  SATURN_V_RENDER_CONSTANTS,
  SATURN_V_SUB_ASSEMBLIES,
  applySaturnVGimbalRotation,
  buildDetachedSubAssemblyGeometry,
  buildSaturnVOccluderMesh,
  buildSaturnVSubAssemblyOccluder,
  buildSaturnVSubAssemblyWireframe,
  buildSaturnVWireframe,
  classifyCompanionSubAssembly,
  createDefaultSaturnVGeometryState,
  getAttachedSaturnVSubAssemblies,
  getSubAssemblyCenterZM,
  pushSaturnVPlumes,
  saturnVAttachmentKey,
  saturnVStateFromLaunchTelemetry,
  type SaturnVGeometryState,
  type SaturnVSubAssemblyId,
} from "./geometry/saturnVGeometry";
export {
  appendCurvedLunarCorridorGrid,
  appendLunarHorizonLimb,
  buildRegionalLunarPatch,
  buildTerrainPatchGeometry,
  computeRegionalLunarPatchKey,
  evaluateLocalReliefM,
  evaluatePlanetaryElevationM,
  evaluateTerrainElevationM,
  extractMarchingSquaresContours,
  lunarCurvatureDropM,
  regionalPatchKeysEqual,
  type ContourSegment,
  type RegionalAltitudeBand,
  type RegionalLunarPatch,
  type RegionalLunarPatchKey,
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
export { PALETTE, XRAY_RGB, hexToRgba, withAlpha, type Rgb, type Rgba } from "./palette";
export { generateStarfieldData } from "./starfield";
export { createVectorRenderer } from "./vectorRenderer";
