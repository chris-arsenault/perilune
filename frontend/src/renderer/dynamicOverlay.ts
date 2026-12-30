/**
 * Dynamic per-frame telemetry & vector overlay builder (pure TypeScript).
 *
 * All world-space vertices subtract `cameraPosEnuM` in float64 BEFORE writing
 * to the `LineSegmentBatch` float32 buffer, guaranteeing zero jitter across
 * planetary and cislunar scales.
 *
 * Shared vector/trajectory primitives (`pushCgTriad`, `pushFlightVectors`,
 * `pushTrajectoryRibbon`, `pushPredictedTrajectory`) are reused across every
 * mission stage through the `STAGE_OVERLAY_BUILDERS` dispatch table keyed by
 * `MissionStageId`.
 */

import {
  DEG_TO_RAD,
  EARTH_MU,
  EARTH_RADIUS,
  MOON_MU,
  MOON_RADIUS,
  type CameraMode,
  type MissionStageId,
  type ObservatorySnapshot,
  type RenderOverlayFlags,
  type TerrainPatchMeta,
  type Vec3,
} from "../contracts";
import {
  CM_REENTRY_GEOMETRY_CONSTANTS,
  pushReentryRcsPlumes,
  pushReentrySpsPlume,
} from "./geometry/cmReentryGeometry";
import {
  CSM_GEOMETRY_CONSTANTS,
  isCsmCompanion,
  isLmCompanion,
  pushCislunarPlumes,
  resolveCislunarLmStateInto,
  type MutableCislunarLmSeparationInfo,
} from "./geometry/csmGeometry";
import {
  appendEarthAtmosphericHorizonAndBands,
  evaluateEarthLocalUpEnu,
  KSC_GROUND_LEVEL_Z_M,
} from "./geometry/kscPadGeometry";
import {
  LM_GEOMETRY_CONSTANTS,
  computeGimbaledExhaustDirBody,
  computeGimbaledNozzleExitBodyM,
  pushApsPlume,
  pushLmRcsPlumes,
} from "./geometry/lmGeometry";
import { applyGimbalRotation } from "./geometry/primitives";
import {
  SATURN_V_RENDER_CONSTANTS,
  applySaturnVGimbalRotation,
  pushSaturnVPlumes,
} from "./geometry/saturnVGeometry";
import { appendLunarHorizonLimb, evaluateTerrainElevationM } from "./geometry/terrainGeometry";
import { TRANQUILITY_SUN_DIR_ENU } from "./lightingMath";
import { LineSegmentBatch } from "./lineBuffer";
import {
  bodyPointToCamRel,
  clamp,
  lmStructuralOriginEnu,
  quatRotateVec3,
  vec3Add,
  vec3Cross,
  vec3Length,
  vec3Normalize,
  vec3Scale,
  vec3Sub,
  worldToCameraRelative,
  type Vec3Mut,
} from "./math";
import { PALETTE, withAlpha, type Rgba } from "./palette";

/** Scaling configuration for `pushFlightVectors` tailored to vehicle physical dimensions. */
export interface FlightVectorScaleConfig {
  readonly cgRadiusM: number;
  readonly cgWidthPx: number;
  readonly cgGlowWeight: number;
  readonly cgRingRadiusScale: number;
  readonly cgRingSegments: number;
  readonly cgRingWidthPx: number;
  readonly minSpeedMps: number;
  readonly velBaseLenM: number;
  readonly velLogScaleM: number;
  readonly velMinLenM: number;
  readonly velMaxLenM: number;
  readonly velWidthPx: number;
  readonly velGlowWeight: number;
  readonly minAccelMps2: number;
  readonly accBaseLenM: number;
  readonly accScaleSec2: number;
  readonly accMinLenM: number;
  readonly accMaxLenM: number;
  readonly accWidthPx: number;
  readonly accGlowWeight: number;
  readonly gravityLenM: number;
  readonly gravityWidthPx: number;
}

/** Styling configuration for `pushTrajectoryRibbon`. */
export interface TrajectoryRibbonStyle {
  readonly baseWidthPx: number;
  readonly widthGainPx: number;
  readonly glowThresholdT: number;
  readonly glowWeight: number;
  readonly liveWidthPx: number;
  readonly liveGlowWeight: number;
}

/** Dash-length scaling strategy for `pushPredictedTrajectory`. */
export interface PredictedTrajectoryDashStrategy {
  readonly metric: "chord" | "arcLength";
  readonly dashFraction: number;
  readonly minDashM: number;
  readonly maxDashM: number;
  readonly gapRatio: number;
  readonly widthPx: number;
  readonly glowWeight: number;
}

/** Per-stage overlay builder signature keyed by `MissionStageId`. */
export type StageOverlayBuilder = (
  batch: LineSegmentBatch,
  plumeBatch: LineSegmentBatch,
  snapshot: ObservatorySnapshot,
  cameraPosEnuM: Vec3,
  cameraMode: CameraMode,
  overlays: RenderOverlayFlags,
  terrainMeta: TerrainPatchMeta,
  nowMs: number,
  proceduralSurfaceFx?: boolean
) => void;

const LUNAR_VECTOR_CONFIG: FlightVectorScaleConfig = {
  cgRadiusM: 0.42,
  cgWidthPx: 1.6,
  cgGlowWeight: 0.4,
  cgRingRadiusScale: 0.72,
  cgRingSegments: 12,
  cgRingWidthPx: 1.2,
  minSpeedMps: 0.15,
  velBaseLenM: 2.8,
  velLogScaleM: 2.4,
  velMinLenM: 3.0,
  velMaxLenM: 22.0,
  velWidthPx: 2.1,
  velGlowWeight: 0.5,
  minAccelMps2: 0.08,
  accBaseLenM: 3.2,
  accScaleSec2: 2.1,
  accMinLenM: 3.5,
  accMaxLenM: 16.0,
  accWidthPx: 2.0,
  accGlowWeight: 0.55,
  gravityLenM: 6.5,
  gravityWidthPx: 1.55,
};

const LAUNCH_VECTOR_CONFIG: FlightVectorScaleConfig = {
  cgRadiusM: 3.2,
  cgWidthPx: 1.7,
  cgGlowWeight: 0.45,
  cgRingRadiusScale: 0.75,
  cgRingSegments: 14,
  cgRingWidthPx: 1.3,
  minSpeedMps: 0.5,
  velBaseLenM: 18,
  velLogScaleM: 11,
  velMinLenM: 18,
  velMaxLenM: 120,
  velWidthPx: 2.2,
  velGlowWeight: 0.55,
  minAccelMps2: 0.2,
  accBaseLenM: 22,
  accScaleSec2: 1.8,
  accMinLenM: 22,
  accMaxLenM: 95,
  accWidthPx: 2.1,
  accGlowWeight: 0.55,
  gravityLenM: 38,
  gravityWidthPx: 1.6,
};

const LUNAR_RIBBON_STYLE: TrajectoryRibbonStyle = {
  baseWidthPx: 1.1,
  widthGainPx: 0.65,
  glowThresholdT: 0.8,
  glowWeight: 0.2,
  liveWidthPx: 1.75,
  liveGlowWeight: 0.25,
};

const LAUNCH_RIBBON_STYLE: TrajectoryRibbonStyle = {
  baseWidthPx: 1.2,
  widthGainPx: 0.7,
  glowThresholdT: 0.78,
  glowWeight: 0.25,
  liveWidthPx: 1.85,
  liveGlowWeight: 0.3,
};

const LUNAR_PREDICTED_DASH: PredictedTrajectoryDashStrategy = {
  metric: "chord",
  dashFraction: 0.018,
  minDashM: 2.5,
  maxDashM: 450,
  gapRatio: 0.65,
  widthPx: 1.55,
  glowWeight: 0.48,
};

const LAUNCH_PREDICTED_DASH: PredictedTrajectoryDashStrategy = {
  metric: "arcLength",
  dashFraction: 0.018,
  minDashM: 12,
  maxDashM: 12_000,
  gapRatio: 0.6,
  widthPx: 1.65,
  glowWeight: 0.52,
};

const CISLUNAR_VECTOR_CONFIG: FlightVectorScaleConfig = {
  cgRadiusM: 0.85,
  cgWidthPx: 1.65,
  cgGlowWeight: 0.45,
  cgRingRadiusScale: 0.75,
  cgRingSegments: 14,
  cgRingWidthPx: 1.25,
  minSpeedMps: 0.2,
  velBaseLenM: 5.5,
  velLogScaleM: 3.4,
  velMinLenM: 5.5,
  velMaxLenM: 38.0,
  velWidthPx: 2.1,
  velGlowWeight: 0.52,
  minAccelMps2: 0.05,
  accBaseLenM: 6.0,
  accScaleSec2: 1.6,
  accMinLenM: 6.0,
  accMaxLenM: 28.0,
  accWidthPx: 2.0,
  accGlowWeight: 0.55,
  gravityLenM: 14.0,
  gravityWidthPx: 1.55,
};

const CISLUNAR_RIBBON_STYLE: TrajectoryRibbonStyle = {
  baseWidthPx: 1.25,
  widthGainPx: 0.75,
  glowThresholdT: 0.74,
  glowWeight: 0.3,
  liveWidthPx: 1.9,
  liveGlowWeight: 0.36,
};

const CISLUNAR_PREDICTED_DASH: PredictedTrajectoryDashStrategy = {
  metric: "arcLength",
  dashFraction: 0.016,
  minDashM: 15,
  maxDashM: 12_000_000,
  gapRatio: 0.58,
  widthPx: 1.65,
  glowWeight: 0.55,
};

const ASCENT_ORBIT_PREDICTED_DASH: PredictedTrajectoryDashStrategy = {
  metric: "arcLength",
  dashFraction: 0.016,
  minDashM: 12,
  maxDashM: 180_000,
  gapRatio: 0.58,
  widthPx: 1.6,
  glowWeight: 0.52,
};

const GLOBAL_UP_ENU: Vec3 = [0, 0, 1];
const CISLUNAR_OVERLAY_LM_SCRATCH: MutableCislunarLmSeparationInfo = {
  isUndockedOrDoi: false,
  primaryIsLm: false,
  focusOnLm: false,
  lmGearDeployFrac: 0,
  syntheticSepM: 0,
};

// Pre-allocated scratch buffers for zero-allocation Dynamic Surface Interaction FX
const _fxP0: Vec3Mut = [0, 0, 0];
const _fxP1: Vec3Mut = [0, 0, 0];
const _fxP2: Vec3Mut = [0, 0, 0];
const _fxCenter: Vec3Mut = [0, 0, 0];
const _fxCol0: [number, number, number, number] = [1, 1, 1, 1];
const _fxCol1: [number, number, number, number] = [1, 1, 1, 1];
const _fxAxisX: Vec3 = [1, 0, 0];
const _fxAxisY: Vec3 = [0, 1, 0];

/**
 * Emit Lunar Regolith Dust Spray & Analytical 13.8° East Sun Ground-Shadow
 * Reticle below 35 m AGL during Powered Descent and Lunar Ascent Liftoff
 * (zero per-frame heap allocations).
 */
export function pushLunarSurfaceInteractionFx(
  batch: LineSegmentBatch,
  plumeBatch: LineSegmentBatch,
  vehiclePosEnuM: Vec3,
  cameraPosEnuM: Vec3,
  terrainMeta: TerrainPatchMeta,
  engineThrottle: number,
  nowMs: number,
  exhaustDirEnu?: Vec3
): void {
  if (
    !Number.isFinite(vehiclePosEnuM[0]) ||
    !Number.isFinite(vehiclePosEnuM[1]) ||
    !Number.isFinite(vehiclePosEnuM[2])
  ) {
    return;
  }

  const groundZ = evaluateTerrainElevationM(vehiclePosEnuM[0], vehiclePosEnuM[1], terrainMeta);
  const aglM = vehiclePosEnuM[2] - groundZ;
  if (!Number.isFinite(aglM) || aglM < -1.5 || aglM >= 35) {
    return;
  }

  const timeSec = nowMs * 0.001;
  const heightFade = clamp(1 - Math.max(0, aglM) / 35, 0, 1);

  // 1. Analytical ground-shadow reticle directly under LM along the 13.8 deg East Sun ray
  const sunZ = Math.max(TRANQUILITY_SUN_DIR_ENU[2], 0.12);
  const tSun = clamp(Math.max(0, aglM) / sunZ, 0, 120);
  const shadWorldX = vehiclePosEnuM[0] - TRANQUILITY_SUN_DIR_ENU[0] * tSun;
  const shadWorldY = vehiclePosEnuM[1] - TRANQUILITY_SUN_DIR_ENU[1] * tSun;
  const shadWorldZ = evaluateTerrainElevationM(shadWorldX, shadWorldY, terrainMeta) + 0.09;

  _fxCenter[0] = shadWorldX - cameraPosEnuM[0];
  _fxCenter[1] = shadWorldY - cameraPosEnuM[1];
  _fxCenter[2] = shadWorldZ - cameraPosEnuM[2];

  const shadowAlpha = (0.24 + 0.42 * heightFade) * clamp(1 - tSun / 135, 0.25, 1);
  _fxCol0[0] = 0.24;
  _fxCol0[1] = 0.44;
  _fxCol0[2] = 0.68;
  _fxCol0[3] = shadowAlpha;

  const rxShadow = (3.4 + 0.06 * Math.max(0, aglM)) * 1.48;
  const ryShadow = 3.1 + 0.05 * Math.max(0, aglM);
  const segs = 20;
  for (let i = 0; i < segs; i++) {
    const a0 = (i / segs) * Math.PI * 2;
    const a1 = ((i + 1) / segs) * Math.PI * 2;
    _fxP0[0] = _fxCenter[0] + Math.cos(a0) * rxShadow;
    _fxP0[1] = _fxCenter[1] + Math.sin(a0) * ryShadow;
    _fxP0[2] = _fxCenter[2];
    _fxP1[0] = _fxCenter[0] + Math.cos(a1) * rxShadow;
    _fxP1[1] = _fxCenter[1] + Math.sin(a1) * ryShadow;
    _fxP1[2] = _fxCenter[2];
    batch.pushSegment(_fxP0, _fxP1, _fxCol0, 1.35, 0.16);
  }
  // Crosshair ticks marking the solar shadow center
  _fxP0[0] = _fxCenter[0] - 1.4;
  _fxP0[1] = _fxCenter[1];
  _fxP0[2] = _fxCenter[2];
  _fxP1[0] = _fxCenter[0] + 1.4;
  _fxP1[1] = _fxCenter[1];
  _fxP1[2] = _fxCenter[2];
  batch.pushSegment(_fxP0, _fxP1, _fxCol0, 1.15, 0.12);
  _fxP0[0] = _fxCenter[0];
  _fxP0[1] = _fxCenter[1] - 1.2;
  _fxP1[0] = _fxCenter[0];
  _fxP1[1] = _fxCenter[1] + 1.2;
  batch.pushSegment(_fxP0, _fxP1, _fxCol0, 1.15, 0.12);

  // 2. Radial blowing regolith dust-streak vector ribbons ("picking up some dust")
  const throttle = clamp(Number.isFinite(engineThrottle) ? engineThrottle : 0, 0, 1);
  if (throttle <= 0.05) {
    return;
  }

  const dustIntensity = clamp(heightFade * (0.35 + 0.65 * throttle), 0, 1);
  // Estimate engine impingement point on the lunar surface
  let impWorldX = vehiclePosEnuM[0];
  let impWorldY = vehiclePosEnuM[1];
  if (exhaustDirEnu && exhaustDirEnu[2] < -0.25 && aglM > 0.2) {
    const tImp = clamp(aglM / -exhaustDirEnu[2], 0, 45);
    impWorldX += exhaustDirEnu[0] * tImp;
    impWorldY += exhaustDirEnu[1] * tImp;
  }
  const impWorldZ = evaluateTerrainElevationM(impWorldX, impWorldY, terrainMeta) + 0.14;

  const impRelX = impWorldX - cameraPosEnuM[0];
  const impRelY = impWorldY - cameraPosEnuM[1];
  const impRelZ = impWorldZ - cameraPosEnuM[2];

  // Two animated expanding ground-wash impingement rings
  for (let rIdx = 0; rIdx < 2; rIdx++) {
    const phase = (timeSec * 0.85 + rIdx * 0.5) % 1;
    const ringR = 2.0 + phase * (10.5 + 14.0 * dustIntensity);
    const ringAlpha = (1 - phase) * dustIntensity * 0.58;
    _fxCenter[0] = impRelX;
    _fxCenter[1] = impRelY;
    _fxCenter[2] = impRelZ + phase * 0.45;
    _fxCol1[0] = 0.86;
    _fxCol1[1] = 0.72;
    _fxCol1[2] = 0.48;
    _fxCol1[3] = ringAlpha;
    plumeBatch.pushCircle(
      _fxCenter,
      _fxAxisX,
      _fxAxisY,
      ringR,
      24,
      _fxCol1,
      1.35,
      0.35 * dustIntensity
    );
  }

  // 16 radial blowing regolith dust-streak vector ribbons skimming outward across the surface
  const streakCount = 16;
  const maxSprayR = 11.0 + 22.0 * dustIntensity;
  for (let i = 0; i < streakCount; i++) {
    const baseAngle = (i / streakCount) * Math.PI * 2;
    const jitter = 0.14 * Math.sin(i * 4.71 + timeSec * 1.9);
    const ang = baseAngle + jitter;
    const ca = Math.cos(ang);
    const sa = Math.sin(ang);

    const cycle = (timeSec * (1.25 + (i % 3) * 0.28) + i * 0.618034) % 1;
    const rStart = 1.8 + cycle * (maxSprayR * 0.68);
    const streakLen = (3.4 + 6.8 * dustIntensity) * (0.65 + 0.55 * (1 - cycle));
    const rMid = rStart + streakLen * 0.5;
    const rEnd = rStart + streakLen;

    const liftMid = 0.14 + (rMid / maxSprayR) * (1.1 + 1.4 * dustIntensity);
    const liftEnd = 0.22 + (rEnd / maxSprayR) * (2.2 + 2.4 * dustIntensity);

    _fxP0[0] = impRelX + ca * rStart;
    _fxP0[1] = impRelY + sa * rStart;
    _fxP0[2] = impRelZ + 0.08;

    _fxP1[0] = impRelX + ca * rMid;
    _fxP1[1] = impRelY + sa * rMid;
    _fxP1[2] = impRelZ + liftMid;

    _fxP2[0] = impRelX + ca * rEnd;
    _fxP2[1] = impRelY + sa * rEnd;
    _fxP2[2] = impRelZ + liftEnd;

    const fade = Math.sin(cycle * Math.PI) * dustIntensity;
    _fxCol0[0] = 0.92;
    _fxCol0[1] = 0.74;
    _fxCol0[2] = 0.46;
    _fxCol0[3] = clamp(fade * 0.76, 0.06, 0.82);

    _fxCol1[0] = 0.52;
    _fxCol1[1] = 0.64;
    _fxCol1[2] = 0.78;
    _fxCol1[3] = clamp(fade * 0.48, 0.04, 0.58);

    plumeBatch.pushSegment(_fxP0, _fxP1, _fxCol0, 1.55, 0.34 * fade);
    batch.pushSegment(_fxP1, _fxP2, _fxCol1, 1.15, 0.12 * fade);
  }
}

/**
 * Emit KSC LC-39A 3-layer flame-trench fire blowback & rising deluge steam billows
 * while Saturn V is below 120 m AGL with Stage 1 F-1 engines firing (zero allocations):
 *   1. White-hot vertical F-1 blast column plunging through the 13.72 m ML exhaust opening
 *      and open 6.71 m pedestal gap onto the inverted-V flame deflector apex
 *   2. Bilateral 45-deg deflector impingement fire fan splitting exhaust North & South
 *   3. Supersonic incandescent fire blowback tongues roaring along the 17.68 m trench walls
 *      and erupting upward out of BOTH North (+Y) & South (-Y) trench portals
 *   4. Expanding white/amber deluge steam billows + ML blast-pit rim blowback sparks
 */
export function pushKscFlameTrenchBillows(
  batch: LineSegmentBatch,
  plumeBatch: LineSegmentBatch,
  vehicleAltAglM: number,
  f1ThrustN: number,
  cameraPosEnuM: Vec3,
  nowMs: number
): void {
  if (
    !Number.isFinite(vehicleAltAglM) ||
    !Number.isFinite(f1ThrustN) ||
    vehicleAltAglM < -5 ||
    vehicleAltAglM >= 120 ||
    f1ThrustN <= 1_000
  ) {
    return;
  }

  const timeSec = nowMs * 0.001;
  const altFade = clamp(1 - Math.max(0, vehicleAltAglM) / 120, 0, 1);
  const thrustFrac = clamp(f1ThrustN / 33_850_000, 0.2, 1.0);
  const intensity = altFade * thrustFrac;
  if (intensity <= 0.02) {
    return;
  }

  const trenchFloorZ = KSC_GROUND_LEVEL_Z_M + 1.2; // -25.93 m (just above -27.13 m trench floor)
  const deflectorApexZ = KSC_GROUND_LEVEL_Z_M + 11.6; // -15.53 m
  const trenchRelX = -cameraPosEnuM[0];
  const trenchRelY = -cameraPosEnuM[1];
  const trenchRelZ = trenchFloorZ - cameraPosEnuM[2];
  const apexRelZ = deflectorApexZ - cameraPosEnuM[2];
  const deckRelZ = -cameraPosEnuM[2];

  // 0. Vertical white-hot F-1 blast column plunging through ML pit & 6.71 m pedestal gap onto apex
  const colIntensity = clamp(intensity * (1 - Math.max(0, vehicleAltAglM) / 65), 0, 1);
  if (colIntensity > 0.04) {
    for (let s = 0; s < 6; s++) {
      const ang = (s / 6) * Math.PI * 2 + timeSec * 4.2;
      const rTop = 1.4 + 2.6 * ((s % 2) + 0.4);
      const rBot = rTop * 1.45;
      _fxP0[0] = trenchRelX + Math.cos(ang) * rTop;
      _fxP0[1] = trenchRelY + Math.sin(ang) * rTop;
      _fxP0[2] = deckRelZ + Math.min(vehicleAltAglM, 4.0);

      _fxP1[0] = trenchRelX + Math.cos(ang + 0.15) * rBot;
      _fxP1[1] = trenchRelY + Math.sin(ang + 0.15) * rBot;
      _fxP1[2] = apexRelZ + 0.4;

      _fxCol0[0] = 1.0;
      _fxCol0[1] = 0.92;
      _fxCol0[2] = 0.72;
      _fxCol0[3] = clamp(colIntensity * 0.92, 0.1, 0.96);

      plumeBatch.pushSegment(_fxP0, _fxP1, _fxCol0, 2.5, 0.92 * colIntensity);
    }
    // Blast-pit rim incandescent blowback curls around ML deck opening & hold-down shields
    for (let k = 0; k < 8; k++) {
      const a = (k / 8) * Math.PI * 2 + timeSec * 1.8;
      const phase = (timeSec * 3.4 + k * 0.19) % 1;
      const r0 = 5.8;
      const r1 = 7.4 + phase * 6.5 * colIntensity;
      _fxP0[0] = trenchRelX + Math.cos(a) * r0;
      _fxP0[1] = trenchRelY + Math.sin(a) * r0;
      _fxP0[2] = deckRelZ - 0.8;
      _fxP1[0] = trenchRelX + Math.cos(a) * r1;
      _fxP1[1] = trenchRelY + Math.sin(a) * r1;
      _fxP1[2] = deckRelZ + 1.4 + phase * 4.2 * colIntensity;

      const f = Math.sin(phase * Math.PI) * colIntensity;
      _fxCol0[0] = 1.0;
      _fxCol0[1] = 0.72;
      _fxCol0[2] = 0.32;
      _fxCol0[3] = clamp(f * 0.75, 0.05, 0.82);
      plumeBatch.pushSegment(_fxP0, _fxP1, _fxCol0, 1.85, 0.65 * f);
    }
  }

  // Burst out BOTH North (+Y) and South (-Y) portals of the 17.68 m LC-39A Flame Trench
  for (let dirSign = -1; dirSign <= 1; dirSign += 2) {
    // 1. Bilateral 45-deg wedge deflector impingement streaks + supersonic trench fire blowback
    for (let lane = -3; lane <= 3; lane++) {
      const cycle = (timeSec * 2.35 + (lane + 3) * 0.17 + (dirSign > 0 ? 0.37 : 0)) % 1;
      const lateralX = lane * 2.15 + Math.sin(timeSec * 8.2 + lane * 2.1) * 0.75;

      // Impingement sweep sliding down the 45-deg wedge face (Y = 0 -> +/-12 m, Z = apex -> floor)
      if (colIntensity > 0.04) {
        _fxP0[0] = trenchRelX + lateralX * 0.85;
        _fxP0[1] = trenchRelY + dirSign * 0.8;
        _fxP0[2] = apexRelZ + 0.25;
        _fxP1[0] = trenchRelX + lateralX;
        _fxP1[1] = trenchRelY + dirSign * 12.2;
        _fxP1[2] = trenchRelZ + 0.8;

        _fxCol0[0] = 1.0;
        _fxCol0[1] = 0.84;
        _fxCol0[2] = 0.48;
        _fxCol0[3] = clamp(colIntensity * 0.85, 0.08, 0.92);
        plumeBatch.pushSegment(_fxP0, _fxP1, _fxCol0, 2.35, 0.86 * colIntensity);
      }

      // Supersonic fire tongues roaring down the 137 m trench and curling skyward at the portal exits
      const y0 = dirSign * (11 + cycle * 32);
      const y1 = dirSign * (44 + cycle * 66);
      const y2 = dirSign * (86 + cycle * 114);
      const z0 = trenchRelZ + 1.4;
      const z1 = trenchRelZ + 3.8 + cycle * 6.5;
      const z2 = trenchRelZ + 11.5 + cycle * (28.0 + 14.0 * intensity) * intensity;

      const fade = Math.sin(cycle * Math.PI) * intensity;
      _fxP0[0] = trenchRelX + lateralX;
      _fxP0[1] = trenchRelY + y0;
      _fxP0[2] = z0;

      _fxP1[0] = trenchRelX + lateralX * 1.42;
      _fxP1[1] = trenchRelY + y1;
      _fxP1[2] = z1;

      _fxP2[0] = trenchRelX + lateralX * 2.65;
      _fxP2[1] = trenchRelY + y2;
      _fxP2[2] = z2;

      _fxCol0[0] = 1.0;
      _fxCol0[1] = 0.62;
      _fxCol0[2] = 0.2;
      _fxCol0[3] = clamp(fade * 0.92, 0.08, 0.95);

      _fxCol1[0] = 0.84;
      _fxCol1[1] = 0.9;
      _fxCol1[2] = 0.98;
      _fxCol1[3] = clamp(fade * 0.62, 0.05, 0.72);

      plumeBatch.pushSegment(_fxP0, _fxP1, _fxCol0, 2.55, 0.88 * fade);
      batch.pushSegment(_fxP1, _fxP2, _fxCol1, 1.85, 0.34 * fade);
    }

    // 2. Rolling deluge steam & exhaust blowback vortex rings surging out of North & South portals
    for (let ringIdx = 0; ringIdx < 5; ringIdx++) {
      const phase = (timeSec * 0.78 + ringIdx * 0.2 + (dirSign > 0 ? 0.11 : 0)) % 1;
      const yDist = dirSign * (48 + phase * 155);
      const zRise = trenchRelZ + 4.0 + phase * phase * (34.0 + 18.0 * intensity);
      const radius = (7.2 + phase * 26.0) * (0.78 + 0.25 * intensity);
      const alpha = (1 - phase) * Math.min(1, phase * 4.5) * intensity * 0.56;

      _fxCenter[0] = trenchRelX + Math.sin(timeSec * 2.6 + ringIdx * 1.7) * 4.2;
      _fxCenter[1] = trenchRelY + yDist;
      _fxCenter[2] = zRise;

      _fxCol1[0] = 0.86 + 0.14 * (1 - phase);
      _fxCol1[1] = 0.84 + 0.06 * (1 - phase);
      _fxCol1[2] = 0.94 - 0.42 * (1 - phase);
      _fxCol1[3] = alpha;

      batch.pushCircle(_fxCenter, _fxAxisX, _fxAxisY, radius, 16, _fxCol1, 1.55, 0.28 * alpha);
    }
  }
}

/**
 * Emit concentric expanding Pacific Ocean splashdown vector wake rings &
 * waterline spray ticks around CM-107 Columbia when splashed down or below 12 m
 * altitude in `EARTH_RECOVERY_ENU` (zero allocations).
 */
export function pushPacificSplashdownRipples(
  batch: LineSegmentBatch,
  plumeBatch: LineSegmentBatch,
  vehiclePosEnuM: Vec3,
  cameraPosEnuM: Vec3,
  splashedDown: boolean,
  altitudeM: number,
  nowMs: number
): void {
  if (
    !Number.isFinite(vehiclePosEnuM[0]) ||
    !Number.isFinite(vehiclePosEnuM[1]) ||
    !Number.isFinite(altitudeM)
  ) {
    return;
  }
  const active = splashedDown ? 1.0 : altitudeM < 12 ? clamp(1 - altitudeM / 12, 0, 1) : 0;
  if (active <= 0.01) {
    return;
  }

  const timeSec = nowMs * 0.001;
  _fxCenter[0] = vehiclePosEnuM[0] - cameraPosEnuM[0];
  _fxCenter[1] = vehiclePosEnuM[1] - cameraPosEnuM[1];
  _fxCenter[2] = 0.14 - cameraPosEnuM[2];

  // 5 concentric expanding ocean splashdown wake rings
  const ringCount = 5;
  for (let i = 0; i < ringCount; i++) {
    const phase = (timeSec * 0.42 + i / ringCount) % 1;
    const radius = 2.4 + phase * 44.0;
    const fade = (1 - phase) * Math.min(1, phase * 5.0) * active;
    _fxCol0[0] = 0.34;
    _fxCol0[1] = 0.86;
    _fxCol0[2] = 1.0;
    _fxCol0[3] = clamp(fade * 0.82, 0.05, 0.88);
    batch.pushCircle(
      _fxCenter,
      _fxAxisX,
      _fxAxisY,
      radius,
      32,
      _fxCol0,
      1.65 - phase * 0.65,
      0.42 * fade
    );
  }

  // Waterline splash foam radial ticks directly around CM-107 hull
  const tickCount = 12;
  for (let i = 0; i < tickCount; i++) {
    const ang = (i / tickCount) * Math.PI * 2 + timeSec * 0.25;
    const ca = Math.cos(ang);
    const sa = Math.sin(ang);
    const wave = 0.5 + 0.5 * Math.sin(timeSec * 4.2 + i * 1.9);
    const r0 = 2.15;
    const r1 = 3.1 + wave * 1.45;

    _fxP0[0] = _fxCenter[0] + ca * r0;
    _fxP0[1] = _fxCenter[1] + sa * r0;
    _fxP0[2] = _fxCenter[2];
    _fxP1[0] = _fxCenter[0] + ca * r1;
    _fxP1[1] = _fxCenter[1] + sa * r1;
    _fxP1[2] = _fxCenter[2] + 0.28 * wave * active;

    _fxCol1[0] = 0.72;
    _fxCol1[1] = 0.95;
    _fxCol1[2] = 1.0;
    _fxCol1[3] = clamp(active * (0.45 + 0.4 * wave), 0.08, 0.85);
    plumeBatch.pushSegment(_fxP0, _fxP1, _fxCol1, 1.35, 0.45 * active);
  }
}

/** True when `snapshot` represents the Apollo 11 Saturn V Launch stage (`LAUNCH_TLI`). */
export function isLaunchStageSnapshot(snapshot: ObservatorySnapshot | null | undefined): boolean {
  if (!snapshot) {
    return false;
  }
  if (snapshot.stage?.id) {
    return snapshot.stage.id === "LAUNCH_TLI";
  }
  return snapshot.launch !== undefined;
}

/** True when `snapshot` represents the Apollo 11 Cislunar / TLI / LOI stage (`CISLUNAR_LOI`). */
export function isCislunarStageSnapshot(snapshot: ObservatorySnapshot | null | undefined): boolean {
  if (!snapshot) {
    return false;
  }
  if (snapshot.stage?.id) {
    return snapshot.stage.id === "CISLUNAR_LOI";
  }
  return snapshot.cislunar !== undefined;
}

/** True when `snapshot` represents Apollo 11 Stage 4: Lunar Ascent & Rendezvous (`LUNAR_ASCENT_RENDEZVOUS`). */
export function isAscentStageSnapshot(snapshot: ObservatorySnapshot | null | undefined): boolean {
  if (!snapshot) {
    return false;
  }
  if (snapshot.stage?.id) {
    return snapshot.stage.id === "LUNAR_ASCENT_RENDEZVOUS";
  }
  return snapshot.ascent !== undefined;
}

const MOON_ORBIT_MU = EARTH_MU + MOON_MU;

/** Where the Moon will be `aheadSec` from now on its orbit around the Earth. */
function moonAhead(posM: Vec3, velMps: Vec3, aheadSec: number): Vec3 {
  const steps = 48;
  const h = aheadSec / steps;
  let p = posM;
  let v = velMps;
  const pull = (r: Vec3): number => -MOON_ORBIT_MU / vec3Length(r) ** 3;
  for (let i = 0; i < steps; i++) {
    const k0 = 0.5 * h * pull(p);
    v = [v[0] + k0 * p[0], v[1] + k0 * p[1], v[2] + k0 * p[2]];
    p = [p[0] + h * v[0], p[1] + h * v[1], p[2] + h * v[2]];
    const k1 = 0.5 * h * pull(p);
    v = [v[0] + k1 * p[0], v[1] + k1 * p[1], v[2] + k1 * p[2]];
  }
  return p;
}

/** True when `snapshot` represents Apollo 11 Stage 5: TEI, Reentry & Splashdown (`TEI_REENTRY_SPLASHDOWN`). */
export function isReentryStageSnapshot(snapshot: ObservatorySnapshot | null | undefined): boolean {
  if (!snapshot) {
    return false;
  }
  if (snapshot.stage?.id) {
    return snapshot.stage.id === "TEI_REENTRY_SPLASHDOWN";
  }
  return snapshot.reentry !== undefined;
}

/** Default overlay toggle state (all signature Chimera overlays enabled). */
export function createDefaultOverlayFlags(): RenderOverlayFlags {
  return {
    terrainContours: true,
    craterLabels: true,
    radarBeams: true,
    velocityVectors: true,
    thrustAndRcsPlumes: true,
    trajectoryRibbon: true,
    predictedPath: true,
    lpdReticle: true,
    contactProbes: true,
    starfield: true,
    bloomGlow: true,
  };
}

/**
 * Push a 3-axis CG marker triad and equatorial collar ring in camera-relative coordinates.
 */
export function pushCgTriad(
  batch: LineSegmentBatch,
  cgRel: Vec3,
  radiusM: number,
  widthPx = 1.6,
  glowWeight = 0.4,
  ringRadiusScale = 0.72,
  ringSegments = 12,
  ringWidthPx = 1.2
): void {
  batch.pushSegment(
    [cgRel[0] - radiusM, cgRel[1], cgRel[2]],
    [cgRel[0] + radiusM, cgRel[1], cgRel[2]],
    PALETTE.vecCgMarker,
    widthPx,
    glowWeight
  );
  batch.pushSegment(
    [cgRel[0], cgRel[1] - radiusM, cgRel[2]],
    [cgRel[0], cgRel[1] + radiusM, cgRel[2]],
    PALETTE.vecCgMarker,
    widthPx,
    glowWeight
  );
  batch.pushSegment(
    [cgRel[0], cgRel[1], cgRel[2] - radiusM],
    [cgRel[0], cgRel[1], cgRel[2] + radiusM],
    PALETTE.vecCgMarker,
    widthPx,
    glowWeight
  );
  batch.pushCircle(
    cgRel,
    [1, 0, 0],
    [0, 1, 0],
    radiusM * ringRadiusScale,
    ringSegments,
    PALETTE.vecCgMarker,
    ringWidthPx,
    0.35
  );
}

/**
 * Push live CG triad, velocity vector (cyan), commanded guidance acceleration
 * vector (violet), and local-vertical gravity vector (slate) in camera-relative ENU.
 */
export function pushFlightVectors(
  batch: LineSegmentBatch,
  cgRel: Vec3,
  velocityEnuMps: Vec3,
  commandedAccelEnuMps2: Vec3,
  localUpEnu: Vec3,
  cfg: FlightVectorScaleConfig
): void {
  pushCgTriad(
    batch,
    cgRel,
    cfg.cgRadiusM,
    cfg.cgWidthPx,
    cfg.cgGlowWeight,
    cfg.cgRingRadiusScale,
    cfg.cgRingSegments,
    cfg.cgRingWidthPx
  );

  // Velocity vector (cyan #38e8ff) with smooth log scaling
  const speed = vec3Length(velocityEnuMps);
  if (speed > cfg.minSpeedMps) {
    const velDir = vec3Scale(velocityEnuMps, 1 / speed);
    const visLen = clamp(
      cfg.velBaseLenM + cfg.velLogScaleM * Math.log1p(speed),
      cfg.velMinLenM,
      cfg.velMaxLenM
    );
    batch.pushArrow(
      cgRel,
      vec3Add(cgRel, vec3Scale(velDir, visLen)),
      PALETTE.vecVelocity,
      cfg.velWidthPx,
      cfg.velGlowWeight
    );
  }

  // Commanded guidance acceleration / thrust vector (violet #a78bfa)
  const cmdAccelMag = vec3Length(commandedAccelEnuMps2);
  if (cmdAccelMag > cfg.minAccelMps2) {
    const accDir = vec3Scale(commandedAccelEnuMps2, 1 / cmdAccelMag);
    const visLen = clamp(
      cfg.accBaseLenM + cmdAccelMag * cfg.accScaleSec2,
      cfg.accMinLenM,
      cfg.accMaxLenM
    );
    batch.pushArrow(
      cgRel,
      vec3Add(cgRel, vec3Scale(accDir, visLen)),
      PALETTE.vecCommandedThrust,
      cfg.accWidthPx,
      cfg.accGlowWeight
    );
  }

  // Local radial gravity vector pointing cleanly opposite `localUpEnu`
  batch.pushArrow(
    cgRel,
    vec3Add(cgRel, vec3Scale(localUpEnu, -cfg.gravityLenM)),
    PALETTE.vecGravity,
    cfg.gravityWidthPx,
    0
  );
}

/**
 * Push a color-graded historical trajectory ribbon connecting recorded breadcrumbs
 * seamlessly to the live vehicle position in camera-relative ENU.
 */
export function pushTrajectoryRibbon(
  batch: LineSegmentBatch,
  historyEnuM: readonly Vec3[],
  livePosEnuM: Vec3,
  cameraPosEnuM: Vec3,
  style: TrajectoryRibbonStyle = LUNAR_RIBBON_STYLE
): void {
  const count = historyEnuM.length;
  if (count < 2) {
    return;
  }
  let prevRel = worldToCameraRelative(historyEnuM[0], cameraPosEnuM);
  for (let i = 1; i < count; i++) {
    const curRel = worldToCameraRelative(historyEnuM[i], cameraPosEnuM);
    const t = i / (count - 1);
    const col: Rgba = [
      PALETTE.trajHistoryStart[0] * (1 - t) + PALETTE.trajHistoryEnd[0] * t,
      PALETTE.trajHistoryStart[1] * (1 - t) + PALETTE.trajHistoryEnd[1] * t,
      PALETTE.trajHistoryStart[2] * (1 - t) + PALETTE.trajHistoryEnd[2] * t,
      PALETTE.trajHistoryStart[3] * (1 - t) + PALETTE.trajHistoryEnd[3] * t,
    ];
    batch.pushSegment(
      prevRel,
      curRel,
      col,
      style.baseWidthPx + style.widthGainPx * t,
      t > style.glowThresholdT ? style.glowWeight : 0
    );
    prevRel = curRel;
  }
  const liveRel = worldToCameraRelative(livePosEnuM, cameraPosEnuM);
  batch.pushSegment(
    prevRel,
    liveRel,
    PALETTE.trajHistoryEnd,
    style.liveWidthPx,
    style.liveGlowWeight
  );
}

/**
 * Push a dashed forward predicted trajectory polyline in camera-relative ENU,
 * computing dash length from either endpoint chord span or cumulative arc length.
 */
export function pushPredictedTrajectory(
  batch: LineSegmentBatch,
  predictedEnuM: readonly Vec3[],
  cameraPosEnuM: Vec3,
  strategy: PredictedTrajectoryDashStrategy
): void {
  if (predictedEnuM.length < 2) {
    return;
  }
  const predRel: Vec3[] = predictedEnuM.map((p) => worldToCameraRelative(p, cameraPosEnuM));
  let span = 0;
  if (strategy.metric === "arcLength") {
    for (let i = 1; i < predRel.length; i++) {
      span += vec3Length(vec3Sub(predRel[i], predRel[i - 1]));
    }
  } else {
    span = vec3Length(vec3Sub(predRel[predRel.length - 1], predRel[0]));
  }
  const dashLen = clamp(span * strategy.dashFraction, strategy.minDashM, strategy.maxDashM);
  batch.pushDashedPolyline(
    predRel,
    PALETTE.trajPredicted,
    strategy.widthPx,
    strategy.glowWeight,
    dashLen,
    dashLen * strategy.gapRatio
  );
}

/**
 * Launch-stage dynamic overlays in `EARTH_KSC_ENU` camera-relative coordinates.
 */
function buildLaunchDynamicOverlays(
  batch: LineSegmentBatch,
  plumeBatch: LineSegmentBatch,
  snapshot: ObservatorySnapshot,
  cameraPosEnuM: Vec3,
  cameraMode: CameraMode,
  overlays: RenderOverlayFlags,
  _terrainMeta: TerrainPatchMeta,
  nowMs: number,
  proceduralSurfaceFx = true
): void {
  const { vehicle, klumpp, launch } = snapshot;
  const vPos = vehicle.positionEnuM;
  const att = vehicle.attitude;
  const structPos = lmStructuralOriginEnu(vPos, att, vehicle.mass.cgBodyM);

  // 1. Curved Earth horizon limb glow + 12/50/100/185.2 km atmospheric & orbit arcs
  if (overlays.terrainContours) {
    appendEarthAtmosphericHorizonAndBands(batch, vPos, cameraPosEnuM);
  }

  // 2. Saturn V engine plumes (ambient-pressure expanding) + Max-Q Mach shock cone
  if (overlays.thrustAndRcsPlumes) {
    pushSaturnVPlumes(plumeBatch, snapshot, cameraPosEnuM, nowMs);
  }

  // 2b. KSC Pad 39A North-South flame-trench exhaust tongues & rising steam billows (< 120 m AGL)
  if (proceduralSurfaceFx && launch && launch.activeStage === 1 && launch.engineThrustN > 1_000) {
    pushKscFlameTrenchBillows(
      batch,
      plumeBatch,
      structPos[2],
      launch.engineThrustN,
      cameraPosEnuM,
      nowMs
    );
  }

  // 3. Physics & guidance vectors anchored at live Saturn V CG (scaled for 110.6 m stack)
  if (overlays.velocityVectors && cameraMode !== "COCKPIT_LPD") {
    const cgRel = worldToCameraRelative(vPos, cameraPosEnuM);
    const localUp = evaluateEarthLocalUpEnu(vPos);
    pushFlightVectors(
      batch,
      cgRel,
      vehicle.velocityEnuMps,
      klumpp.commandedAccelEnuMps2,
      localUp,
      LAUNCH_VECTOR_CONFIG
    );

    // Live Saturn V gimbaled thrust axis through CG
    if (launch && launch.enginesActive > 0 && launch.engineThrustN > 1_000) {
      const thrustDirBody = vec3Normalize(
        applySaturnVGimbalRotation([0, 0, 1], launch.gimbalPitchRad, launch.gimbalYawRad)
      );
      const thrustAxisEnu = vec3Normalize(quatRotateVec3(att, thrustDirBody));
      batch.pushDashedPolyline(
        [cgRel, vec3Add(cgRel, vec3Scale(thrustAxisEnu, 68))],
        launch.activeStage === 1 ? PALETTE.f1PlumeInner : PALETTE.j2PlumeInner,
        1.45,
        0.48,
        4.0,
        2.8
      );
    }
  }

  // 4. Historical ascent flight path ribbon
  if (overlays.trajectoryRibbon) {
    pushTrajectoryRibbon(
      batch,
      snapshot.trajectoryHistoryEnuM,
      vPos,
      cameraPosEnuM,
      LAUNCH_RIBBON_STYLE
    );
  }

  // 5. Forward predicted orbital / ascent arc
  if (overlays.predictedPath) {
    pushPredictedTrajectory(
      batch,
      snapshot.predictedTrajectoryEnuM,
      cameraPosEnuM,
      LAUNCH_PREDICTED_DASH
    );
  }

  // 6. Command Module window COAS / pitch reticle in `COCKPIT_LPD` mode
  if (overlays.lpdReticle && cameraMode === "COCKPIT_LPD") {
    const eyeBody = SATURN_V_RENDER_CONSTANTS.cmWindowEyeBodyM;
    const lookAxisBody = vec3Normalize([0.82, 0.14, 0.56]);
    const rightBody = vec3Normalize(vec3Cross(lookAxisBody, [0, 0, 1]));
    const upBody = vec3Cross(rightBody, lookAxisBody);
    const reticleDist = 0.72;

    const centerBody = vec3Add(eyeBody, vec3Scale(lookAxisBody, reticleDist));
    const centerRel = bodyPointToCamRel(centerBody, structPos, att, cameraPosEnuM);
    const uEnu = vec3Normalize(quatRotateVec3(att, rightBody));
    const vEnu = vec3Normalize(quatRotateVec3(att, upBody));

    batch.pushCircle(centerRel, uEnu, vEnu, 0.045, 16, PALETTE.lpdScale, 1.3, 0.45);
    batch.pushSegment(
      vec3Add(centerRel, vec3Scale(uEnu, -0.09)),
      vec3Add(centerRel, vec3Scale(uEnu, -0.025)),
      PALETTE.lpdScale,
      1.35,
      0.45
    );
    batch.pushSegment(
      vec3Add(centerRel, vec3Scale(uEnu, 0.025)),
      vec3Add(centerRel, vec3Scale(uEnu, 0.09)),
      PALETTE.lpdScale,
      1.35,
      0.45
    );
    batch.pushSegment(
      vec3Add(centerRel, vec3Scale(vEnu, -0.09)),
      vec3Add(centerRel, vec3Scale(vEnu, -0.025)),
      PALETTE.lpdScale,
      1.35,
      0.45
    );
    batch.pushSegment(
      vec3Add(centerRel, vec3Scale(vEnu, 0.025)),
      vec3Add(centerRel, vec3Scale(vEnu, 0.09)),
      PALETTE.lpdScale,
      1.35,
      0.45
    );
  }
}

/**
 * Powered Descent dynamic overlays in `MOON_TRANQUILITY_ENU` camera-relative coordinates.
 */
function buildLunarDescentDynamicOverlays(
  batch: LineSegmentBatch,
  plumeBatch: LineSegmentBatch,
  snapshot: ObservatorySnapshot,
  cameraPosEnuM: Vec3,
  cameraMode: CameraMode,
  overlays: RenderOverlayFlags,
  terrainMeta: TerrainPatchMeta,
  nowMs: number,
  proceduralSurfaceFx = true
): void {
  const { vehicle, klumpp } = snapshot;
  const vPos = vehicle.positionEnuM;
  const att = vehicle.attitude;
  const structPos = lmStructuralOriginEnu(vPos, att, vehicle.mass.cgBodyM);
  const timeSec = nowMs * 0.001;

  // 1. Curved lunar horizon limb glow
  if (overlays.terrainContours) {
    appendLunarHorizonLimb(batch, cameraPosEnuM);
  }

  // 2. DPS exhaust plume & 16 RCS jet plumes (additive HDR bloom)
  if (overlays.thrustAndRcsPlumes) {
    const plumeIntensity = clamp(vehicle.dps.exhaustPlumeFactor, 0, 1);
    if (vehicle.dps.ignited && plumeIntensity > 0.01) {
      const nozzleExitBody = computeGimbaledNozzleExitBodyM(
        vehicle.dps.gimbalPitchRad,
        vehicle.dps.gimbalRollRad
      );
      const exhaustDirBody = computeGimbaledExhaustDirBody(
        vehicle.dps.gimbalPitchRad,
        vehicle.dps.gimbalRollRad
      );
      const nozzleExitRel = bodyPointToCamRel(nozzleExitBody, structPos, att, cameraPosEnuM);
      const exhaustDirEnu = vec3Normalize(quatRotateVec3(att, exhaustDirBody));

      const ref: Vec3 = Math.abs(exhaustDirEnu[2]) < 0.85 ? [0, 0, 1] : [1, 0, 0];
      const u = vec3Normalize(vec3Cross(exhaustDirEnu, ref));
      const v = vec3Cross(exhaustDirEnu, u);

      const pulse = 1 + 0.04 * Math.sin(timeSec * 38) + 0.025 * Math.cos(timeSec * 61);
      const maxLen = (3.6 + 11.5 * plumeIntensity) * pulse;
      const exitR = LM_GEOMETRY_CONSTANTS.nozzleExitRadiusM * 0.94;

      const ringFracs = [0.06, 0.22, 0.44, 0.7, 1.0];
      const prevRingOuter: Vec3Mut[] = [];
      const ribs = 10;

      for (let rIdx = 0; rIdx < ringFracs.length; rIdx++) {
        const f = ringFracs[rIdx];
        const dist = f * maxLen;
        const center = vec3Add(nozzleExitRel, vec3Scale(exhaustDirEnu, dist));

        const outerR = exitR * (1 + 1.45 * Math.pow(f, 0.85));
        const alphaOuter = clamp((1 - f * 0.72) * (0.4 + 0.6 * plumeIntensity), 0.1, 0.95);
        const outerCol =
          rIdx <= 1
            ? withAlpha(PALETTE.dpsPlumeInner, alphaOuter)
            : withAlpha(PALETTE.dpsPlumeOuter, alphaOuter);
        const glowOuter = (1 - f * 0.45) * (0.55 + 0.45 * plumeIntensity);

        plumeBatch.pushCircle(center, u, v, outerR, 18, outerCol, 1.8 - f * 0.5, glowOuter);

        if (f <= 0.72) {
          const machWave = 0.7 + 0.3 * Math.abs(Math.sin(f * Math.PI * 2.5 - timeSec * 12));
          const coreR = exitR * (0.58 - 0.38 * f) * machWave;
          const coreCol = withAlpha(PALETTE.dpsPlumeCore, clamp(1 - f * 0.85, 0.2, 0.98));
          plumeBatch.pushCircle(center, u, v, Math.max(0.08, coreR), 14, coreCol, 1.9, 1.0);
        }

        const curRing: Vec3Mut[] = [];
        for (let k = 0; k < ribs; k++) {
          const ang = (k / ribs) * Math.PI * 2 + timeSec * 0.35;
          const c = Math.cos(ang) * outerR;
          const s = Math.sin(ang) * outerR;
          curRing.push([
            center[0] + u[0] * c + v[0] * s,
            center[1] + u[1] * c + v[1] * s,
            center[2] + u[2] * c + v[2] * s,
          ]);
        }
        if (rIdx === 0) {
          for (let k = 0; k < ribs; k++) {
            const ang = (k / ribs) * Math.PI * 2 + timeSec * 0.35;
            const c = Math.cos(ang) * exitR;
            const s = Math.sin(ang) * exitR;
            const rootPt: Vec3 = [
              nozzleExitRel[0] + u[0] * c + v[0] * s,
              nozzleExitRel[1] + u[1] * c + v[1] * s,
              nozzleExitRel[2] + u[2] * c + v[2] * s,
            ];
            plumeBatch.pushSegment(rootPt, curRing[k], outerCol, 1.45, glowOuter);
          }
        } else {
          for (let k = 0; k < ribs; k++) {
            plumeBatch.pushSegment(prevRingOuter[k], curRing[k], outerCol, 1.2, glowOuter * 0.85);
          }
        }
        prevRingOuter.length = 0;
        for (const pt of curRing) {
          prevRingOuter.push(pt);
        }
      }

      const coreTip = vec3Add(nozzleExitRel, vec3Scale(exhaustDirEnu, maxLen * 0.72));
      plumeBatch.pushSegment(nozzleExitRel, coreTip, PALETTE.dpsPlumeCore, 2.5, 1.0);
    }

    // 16 RCS Jet firing plumes
    pushLmRcsPlumes(plumeBatch, vehicle.rcsJets, structPos, att, cameraPosEnuM, nowMs);
  }

  // 3. 4-Beam Landing Radar (emerald range + electric teal Doppler + lock rings)
  if (overlays.radarBeams && vehicle.radar.powered) {
    const lrOriginRel = bodyPointToCamRel(
      LM_GEOMETRY_CONSTANTS.landingRadarMountBodyM,
      structPos,
      att,
      cameraPosEnuM
    );
    const pulseWave = 0.85 + 0.15 * Math.sin(timeSec * 5.2);

    for (const beam of vehicle.radar.beams) {
      const isRange = beam.kind === "range";
      const beamCol = isRange ? PALETTE.radarRange : PALETTE.radarDoppler;
      const beamGlow = isRange ? 0.72 : 0.56;

      if (beam.locked && beam.hitPointEnu) {
        const hitRel = worldToCameraRelative(beam.hitPointEnu, cameraPosEnuM);
        batch.pushSegment(lrOriginRel, hitRel, beamCol, isRange ? 1.85 : 1.45, beamGlow);

        const slant = beam.slantRangeM ?? vec3Length(vec3Sub(hitRel, lrOriginRel));
        const ringR = clamp(slant * 0.014, 1.2, 18.0);
        const surfPt: Vec3 = [hitRel[0], hitRel[1], hitRel[2] + 0.12];
        batch.pushCircle(surfPt, [1, 0, 0], [0, 1, 0], ringR, 18, beamCol, 1.55, beamGlow);
        batch.pushCircle(
          surfPt,
          [1, 0, 0],
          [0, 1, 0],
          ringR * (0.45 + 0.25 * pulseWave),
          14,
          withAlpha(beamCol, 0.7),
          1.15,
          beamGlow * 0.8
        );
        batch.pushHorizontalCrosshair(surfPt, ringR * 0.28, ringR * 1.35, beamCol, 1.2, beamGlow);
      } else {
        const dir = vec3Normalize(beam.directionEnu, [0, 0, -1]);
        const endRel = vec3Add(lrOriginRel, vec3Scale(dir, 35));
        batch.pushDashedPolyline([lrOriginRel, endRel], PALETTE.radarSearch, 1.05, 0.15, 2.2, 2.2);
      }
    }
  }

  // 4. Physics & guidance vectors anchored at live CG
  if (overlays.velocityVectors && cameraMode !== "COCKPIT_LPD") {
    const cgRel = bodyPointToCamRel(vehicle.mass.cgBodyM, structPos, att, cameraPosEnuM);
    pushFlightVectors(
      batch,
      cgRel,
      vehicle.velocityEnuMps,
      klumpp.commandedAccelEnuMps2,
      GLOBAL_UP_ENU,
      LUNAR_VECTOR_CONFIG
    );

    // Live DPS gimbaled thrust axis line through CG
    if (vehicle.dps.ignited && vehicle.dps.throttleActual > 0.02) {
      const exhaustBody = computeGimbaledExhaustDirBody(
        vehicle.dps.gimbalPitchRad,
        vehicle.dps.gimbalRollRad
      );
      const thrustAxisEnu = vec3Normalize(
        quatRotateVec3(att, [-exhaustBody[0], -exhaustBody[1], -exhaustBody[2]])
      );
      batch.pushDashedPolyline(
        [cgRel, vec3Add(cgRel, vec3Scale(thrustAxisEnu, 9.5))],
        PALETTE.dpsPlumeInner,
        1.35,
        0.45,
        0.65,
        0.45
      );
    }
  }

  // 5. Historical trajectory ribbon
  if (overlays.trajectoryRibbon) {
    pushTrajectoryRibbon(
      batch,
      snapshot.trajectoryHistoryEnuM,
      vPos,
      cameraPosEnuM,
      LUNAR_RIBBON_STYLE
    );
  }

  // 6. Forward predicted Klumpp trajectory & LPD target crosshair
  if (overlays.predictedPath) {
    pushPredictedTrajectory(
      batch,
      snapshot.predictedTrajectoryEnuM,
      cameraPosEnuM,
      LUNAR_PREDICTED_DASH
    );

    const lpdRel = worldToCameraRelative(klumpp.lpdTargetEnuM, cameraPosEnuM);
    const lpdSurf: Vec3 = [lpdRel[0], lpdRel[1], lpdRel[2] + 0.16];
    const targetPulse = 1 + 0.12 * Math.sin(timeSec * 4.5);
    batch.pushCircle(
      lpdSurf,
      [1, 0, 0],
      [0, 1, 0],
      6.5 * targetPulse,
      24,
      PALETTE.targetLpd,
      1.6,
      0.65
    );
    batch.pushCircle(
      lpdSurf,
      [1, 0, 0],
      [0, 1, 0],
      14,
      28,
      withAlpha(PALETTE.targetLpd, 0.65),
      1.1,
      0.35
    );
    batch.pushHorizontalCrosshair(lpdSurf, 2.5, 19, PALETTE.targetLpd, 1.4, 0.55);
  }

  // 7. Contact probe / touchdown ground-contact rings
  if (overlays.contactProbes) {
    for (const leg of vehicle.legs) {
      if (!leg.probeContact && !leg.footpadContact) {
        continue;
      }
      const comp = clamp(leg.strutCompressionM, 0, 0.85);
      const compressedPadBody: Vec3 = [
        leg.footpadBodyM[0],
        leg.footpadBodyM[1],
        leg.footpadBodyM[2] + comp,
      ];
      const padRel = bodyPointToCamRel(compressedPadBody, structPos, att, cameraPosEnuM);
      const groundOffset = clamp(leg.groundClearanceM, 0, 1.8);
      const ringCenter: Vec3 = [padRel[0], padRel[1], padRel[2] - groundOffset + 0.06];
      const ripple = 0.85 + 0.3 * ((timeSec * 1.4 + leg.id * 0.25) % 1);
      const col = PALETTE.lmProbeContact;
      batch.pushCircle(ringCenter, [1, 0, 0], [0, 1, 0], 0.9 * ripple, 18, col, 1.8, 0.9);
      batch.pushCircle(
        ringCenter,
        [1, 0, 0],
        [0, 1, 0],
        1.65 * ripple,
        20,
        withAlpha(col, 0.55),
        1.25,
        0.65
      );
    }
  }

  // 8. Commander window LPD reticle scale & sightline
  if (overlays.lpdReticle) {
    const eyeBody = LM_GEOMETRY_CONSTANTS.commanderEyeBodyM;
    const eyeRel = bodyPointToCamRel(eyeBody, structPos, att, cameraPosEnuM);

    const lpdTargetRel = worldToCameraRelative(klumpp.lpdTargetEnuM, cameraPosEnuM);
    const sightDist = vec3Length(vec3Sub(lpdTargetRel, eyeRel));
    if (sightDist > 3 && sightDist < 25_000) {
      const dashLen = clamp(sightDist * 0.025, 1.5, 90);
      batch.pushDashedPolyline(
        [eyeRel, lpdTargetRel],
        PALETTE.lpdSightline,
        1.0,
        0.25,
        dashLen,
        dashLen * 0.9
      );
    }

    if (cameraMode === "COCKPIT_LPD") {
      const scaleDistM = 0.66;
      const activeDeg = clamp(klumpp.lpdAngleDeg, 0, 45);
      const degMarks = [0, 5, 10, 15, 20, 25, 30, 35, 40, 45];

      let prevSpine: Vec3Mut | null = null;
      for (const deg of degMarks) {
        const rad = deg * DEG_TO_RAD;
        const dx = Math.cos(rad) * scaleDistM;
        const dz = -Math.sin(rad) * scaleDistM;
        const centerBody: Vec3 = [eyeBody[0] + dx, eyeBody[1], eyeBody[2] + dz];
        const centerRel = bodyPointToCamRel(centerBody, structPos, att, cameraPosEnuM);

        if (prevSpine) {
          batch.pushSegment(prevSpine, centerRel, withAlpha(PALETTE.lpdScale, 0.5), 1.0, 0.25);
        }
        prevSpine = centerRel;

        const isMajor = deg % 10 === 0;
        const halfW = isMajor ? 0.038 : 0.02;
        const tickL = bodyPointToCamRel(
          [centerBody[0], centerBody[1] + halfW, centerBody[2]],
          structPos,
          att,
          cameraPosEnuM
        );
        const tickR = bodyPointToCamRel(
          [centerBody[0], centerBody[1] - halfW, centerBody[2]],
          structPos,
          att,
          cameraPosEnuM
        );
        batch.pushSegment(tickL, tickR, PALETTE.lpdScale, isMajor ? 1.55 : 1.15, 0.45);
      }

      const aRad = activeDeg * DEG_TO_RAD;
      const aCenterBody: Vec3 = [
        eyeBody[0] + Math.cos(aRad) * scaleDistM,
        eyeBody[1],
        eyeBody[2] - Math.sin(aRad) * scaleDistM,
      ];
      const dSize = 0.026;
      const diamondBody: Vec3[] = [
        [aCenterBody[0], aCenterBody[1] + dSize, aCenterBody[2]],
        [aCenterBody[0], aCenterBody[1], aCenterBody[2] + dSize],
        [aCenterBody[0], aCenterBody[1] - dSize, aCenterBody[2]],
        [aCenterBody[0], aCenterBody[1], aCenterBody[2] - dSize],
      ];
      const diamondRel = diamondBody.map((pt) =>
        bodyPointToCamRel(pt, structPos, att, cameraPosEnuM)
      );
      batch.pushPolyline(diamondRel, PALETTE.lpdActiveMark, 1.9, 0.85, true);
    }
  }

  // 9. Overhead CSM-107 Columbia tactical diamond reticle + subtle orbital vector cue
  //    Shown in FREE_ORBIT / RADAR_BEAM / wide views so overhead Columbia (~100 km) is
  //    immediately readable without cluttering close-up CHASE_ORBIT or COCKPIT_LPD!
  if (
    cameraMode !== "COCKPIT_LPD" &&
    snapshot.companionBodies &&
    snapshot.companionBodies.length > 0
  ) {
    const camDistFromLm = vec3Length(vec3Sub(vPos, cameraPosEnuM));
    const showTacticalReticle =
      cameraMode === "FREE_ORBIT" || cameraMode === "RADAR_BEAM" || camDistFromLm >= 120;
    if (showTacticalReticle) {
      const farPlaneM = Math.max(600_000, MOON_RADIUS * 0.35, camDistFromLm * 25);
      const maxDrawDistM = farPlaneM * 0.78;
      const pulse = 1 + 0.1 * Math.sin(timeSec * 3.8);

      for (let i = 0; i < snapshot.companionBodies.length; i++) {
        const comp = snapshot.companionBodies[i];
        if (comp.docked) {
          continue;
        }
        if (!isCsmCompanion(comp)) {
          continue;
        }
        const rawRel = worldToCameraRelative(comp.positionM, cameraPosEnuM);
        if (
          !Number.isFinite(rawRel[0]) ||
          !Number.isFinite(rawRel[1]) ||
          !Number.isFinite(rawRel[2])
        ) {
          continue;
        }
        const rawDist = vec3Length(rawRel);
        if (rawDist <= 150) {
          continue;
        }
        const scale = rawDist > maxDrawDistM ? maxDrawDistM / rawDist : 1;
        const px = rawRel[0] * scale;
        const py = rawRel[1] * scale;
        const pz = rawRel[2] * scale;
        const drawDist = rawDist * scale;
        const pRel: Vec3 = [px, py, pz];

        // Crisp 3D wireframe octahedron diamond reticle scaled to view distance
        const dSize = clamp(drawDist * 0.014, 14, 6_000) * pulse;
        const top: Vec3 = [px, py, pz + dSize];
        const bot: Vec3 = [px, py, pz - dSize];
        const ring: Vec3[] = [
          [px + dSize, py, pz],
          [px, py + dSize, pz],
          [px - dSize, py, pz],
          [px, py - dSize, pz],
        ];
        batch.pushPolyline(ring, PALETTE.csmDockingCyan, 1.65, 0.72, true);
        for (let k = 0; k < 4; k++) {
          batch.pushSegment(top, ring[k], PALETTE.csmDockingCyan, 1.5, 0.72);
          batch.pushSegment(bot, ring[k], PALETTE.csmDockingCyan, 1.5, 0.72);
        }

        // Subtle orbital velocity vector cue pointing along CSM-107's lunar orbital track
        const vSpeed = vec3Length(comp.velocityMps);
        if (Number.isFinite(vSpeed) && vSpeed > 1) {
          const vDir = vec3Scale(comp.velocityMps, 1 / vSpeed);
          const cueTip = vec3Add(pRel, vec3Scale(vDir, dSize * 3.0));
          batch.pushArrow(pRel, cueTip, withAlpha(PALETTE.csmHighGainGold, 0.72), 1.35, 0.45, 0.22);
        }
      }
    }
  }

  // 9. Lunar regolith dust spray ("picking up some dust") + 13.8 deg solar ground-shadow reticle
  if (proceduralSurfaceFx) {
    const dpsThrottle = vehicle.dps.ignited ? vehicle.dps.throttleActual : 0;
    const exhaustDirBody = computeGimbaledExhaustDirBody(
      vehicle.dps.gimbalPitchRad,
      vehicle.dps.gimbalRollRad
    );
    const exhaustDirEnu = vec3Normalize(quatRotateVec3(att, exhaustDirBody));
    pushLunarSurfaceInteractionFx(
      batch,
      plumeBatch,
      vPos,
      cameraPosEnuM,
      terrainMeta,
      dpsThrottle,
      nowMs,
      exhaustDirEnu
    );
  }
}

/** Apollo 11 lunar Laplace sphere-of-influence radius (m). */
const LUNAR_SOI_RING_RADIUS_M = 66_183_000;

/**
 * Push a crisp KSP-style camera-facing tactical target reticle around a distant
 * real-scale celestial body in `MAP` (`FREE_ORBIT`) view when its true apparent
 * screen diameter falls below `28 px`, smoothly fading to `0` alpha across
 * `pxDiam 14 -> 28` so close-up views show pure unobstructed real-scale globes.
 */
export function pushKspMapBodyMarker(
  batch: LineSegmentBatch,
  bodyPosCamRel: Vec3,
  trueRadiusM: number,
  camDistToBodyM: number,
  fovRad: number,
  viewportHeightPx: number,
  color: Rgba
): void {
  if (
    !Number.isFinite(camDistToBodyM) ||
    camDistToBodyM <= trueRadiusM * 1.05 ||
    !Number.isFinite(fovRad) ||
    fovRad <= 1e-4 ||
    !Number.isFinite(viewportHeightPx) ||
    viewportHeightPx <= 1
  ) {
    return;
  }

  const tanHalfFov = Math.tan(fovRad * 0.5);
  if (tanHalfFov <= 1e-5) {
    return;
  }

  const pxDiam = ((2 * trueRadiusM) / camDistToBodyM / (2 * tanHalfFov)) * viewportHeightPx;
  if (pxDiam >= 28) {
    return;
  }

  const fade = clamp((28 - pxDiam) / 14, 0, 1);
  if (fade <= 1e-3) {
    return;
  }

  // Camera-facing orthonormal basis (camera sits at [0, 0, 0])
  const invD = 1 / camDistToBodyM;
  const toCamX = -bodyPosCamRel[0] * invD;
  const toCamY = -bodyPosCamRel[1] * invD;
  const toCamZ = -bodyPosCamRel[2] * invD;
  const toCam: Vec3 = [toCamX, toCamY, toCamZ];
  const ref: Vec3 = Math.abs(toCamZ) < 0.9 ? [0, 0, 1] : [1, 0, 0];
  const u = vec3Normalize(vec3Cross(ref, toCam));
  const v = vec3Cross(toCam, u);

  // Bias slightly toward camera along the exact camera-to-body ray (zero screen shift!)
  // so the reticle is never depth-occluded by the solid globe surface.
  const frontBiasM = Math.min(camDistToBodyM * 0.02, trueRadiusM * 1.25);
  const drawDistM = camDistToBodyM - frontBiasM;
  const worldPerPx = (2 * drawDistM * tanHalfFov) / viewportHeightPx;
  const circleR = 22 * worldPerPx;
  const tickInner = 17.5 * worldPerPx;
  const tickOuter = 27.5 * worldPerPx;

  const cx = bodyPosCamRel[0] + toCamX * frontBiasM;
  const cy = bodyPosCamRel[1] + toCamY * frontBiasM;
  const cz = bodyPosCamRel[2] + toCamZ * frontBiasM;
  const center: Vec3 = [cx, cy, cz];

  const circleCol = withAlpha(color, color[3] * 0.68 * fade);
  const tickCol = withAlpha(color, color[3] * 0.88 * fade);
  batch.pushCircle(center, u, v, circleR, 32, circleCol, 1.15, 0.34 * fade);

  for (const [du, dv] of [
    [1, 0],
    [-1, 0],
    [0, 1],
    [0, -1],
  ] as const) {
    const p0: Vec3 = [
      cx + (u[0] * du + v[0] * dv) * tickInner,
      cy + (u[1] * du + v[1] * dv) * tickInner,
      cz + (u[2] * du + v[2] * dv) * tickInner,
    ];
    const p1: Vec3 = [
      cx + (u[0] * du + v[0] * dv) * tickOuter,
      cy + (u[1] * du + v[1] * dv) * tickOuter,
      cz + (u[2] * du + v[2] * dv) * tickOuter,
    ];
    batch.pushSegment(p0, p1, tickCol, 1.3, 0.42 * fade);
  }
}

/**
 * Push a crisp 360-degree real-scale closed Keplerian/circular parking or lunar
 * orbit around `bodyCenterCamRel`, guaranteed strictly outside `bodyRadiusM`.
 */
function pushClosedRealScaleOrbit(
  batch: LineSegmentBatch,
  bodyCenterCamRel: Vec3,
  relPosM: Vec3,
  relVelMps: Vec3,
  mu: number,
  bodyRadiusM: number,
  color: Rgba
): void {
  const rMag = vec3Length(relPosM);
  if (!Number.isFinite(rMag) || rMag <= bodyRadiusM * 1.001) {
    return;
  }

  const h = vec3Cross(relPosM, relVelMps);
  const hMag = vec3Length(h);
  const rHat = vec3Normalize(relPosM, [1, 0, 0]);
  const hHat = hMag > 1e5 ? vec3Scale(h, 1 / hMag) : ([0, 0, 1] as Vec3);

  const segs = 96;
  const pts: Vec3[] = [];

  if (hMag > 1e5 && mu > 0) {
    // Specific eccentricity vector: e = (v x h) / mu - r / |r|
    const vCrossH = vec3Cross(relVelMps, h);
    const eVec: Vec3 = [
      vCrossH[0] / mu - rHat[0],
      vCrossH[1] / mu - rHat[1],
      vCrossH[2] / mu - rHat[2],
    ];
    const ecc = vec3Length(eVec);
    const semiLatus = (hMag * hMag) / mu;
    const rPeri = semiLatus / (1 + ecc);
    const rApo = ecc < 0.99 ? semiLatus / (1 - ecc) : Number.POSITIVE_INFINITY;

    if (
      Number.isFinite(ecc) &&
      ecc < 0.72 &&
      Number.isFinite(rPeri) &&
      rPeri > bodyRadiusM * 1.002 &&
      rApo < bodyRadiusM * 25
    ) {
      const pHat = ecc > 1e-4 ? vec3Scale(eVec, 1 / ecc) : rHat;
      const qHat = vec3Normalize(vec3Cross(hHat, pHat), [0, 1, 0]);
      for (let i = 0; i <= segs; i++) {
        const theta = (i / segs) * Math.PI * 2;
        const c = Math.cos(theta);
        const s = Math.sin(theta);
        const rad = semiLatus / (1 + ecc * c);
        pts.push([
          bodyCenterCamRel[0] + pHat[0] * (rad * c) + qHat[0] * (rad * s),
          bodyCenterCamRel[1] + pHat[1] * (rad * c) + qHat[1] * (rad * s),
          bodyCenterCamRel[2] + pHat[2] * (rad * c) + qHat[2] * (rad * s),
        ]);
      }
      batch.pushPolyline(pts, color, 1.55, 0.55, false);
      return;
    }
  }

  // Clean circular real-scale fallback strictly at the spacecraft's actual radius
  const e2 = vec3Normalize(vec3Cross(hHat, rHat), [0, 1, 0]);
  for (let i = 0; i <= segs; i++) {
    const theta = (i / segs) * Math.PI * 2;
    const c = Math.cos(theta) * rMag;
    const s = Math.sin(theta) * rMag;
    pts.push([
      bodyCenterCamRel[0] + rHat[0] * c + e2[0] * s,
      bodyCenterCamRel[1] + rHat[1] * c + e2[1] * s,
      bodyCenterCamRel[2] + rHat[2] * c + e2[2] * s,
    ]);
  }
  batch.pushPolyline(pts, color, 1.55, 0.55, false);
}

/**
 * Push a crisp glowing tactical spacecraft beacon (3D wireframe octahedron diamond
 * + 3-axis crosshair) at `cgRel` so Apollo 11 remains unmistakably legible across
 * real-scale Map / System views (`2,000 km .. 3,500,000 km`).
 */
function pushSpacecraftTacticalBeacon(
  batch: LineSegmentBatch,
  cgRel: Vec3,
  camDistM: number,
  nowMs: number
): void {
  const pulse = 1 + 0.1 * Math.sin(nowMs * 0.001 * 3.8);
  const dSize = clamp(camDistM * 0.016, 40, 24_000_000) * pulse;
  // Bias beacon slightly toward camera along the exact camera-to-vehicle ray (zero screen shift!)
  // so its 3D diamond back vertices stay cleanly in front of planetary limb surfaces in orbital views.
  const biasFrac = camDistM > 1 ? Math.min(0.02, (dSize * 1.15) / camDistM) : 0;
  const scale = 1 - biasFrac;
  const cx = cgRel[0] * scale;
  const cy = cgRel[1] * scale;
  const cz = cgRel[2] * scale;
  const r = dSize * scale;

  const top: Vec3 = [cx, cy, cz + r];
  const bot: Vec3 = [cx, cy, cz - r];
  const ring: Vec3[] = [
    [cx + r, cy, cz],
    [cx, cy + r, cz],
    [cx - r, cy, cz],
    [cx, cy - r, cz],
  ];
  batch.pushPolyline(ring, PALETTE.csmDockingCyan, 1.85, 0.92, true);
  for (let k = 0; k < 4; k++) {
    batch.pushSegment(top, ring[k], PALETTE.csmDockingCyan, 1.7, 0.88);
    batch.pushSegment(bot, ring[k], PALETTE.csmDockingCyan, 1.7, 0.88);
  }

  // Crisp glowing crosshair arms extending outward from the beacon diamond
  const inner = r * 1.18;
  const outer = r * 1.85;
  batch.pushSegment([cx + inner, cy, cz], [cx + outer, cy, cz], PALETTE.lpdActiveMark, 1.5, 0.78);
  batch.pushSegment([cx - inner, cy, cz], [cx - outer, cy, cz], PALETTE.lpdActiveMark, 1.5, 0.78);
  batch.pushSegment([cx, cy + inner, cz], [cx, cy + outer, cz], PALETTE.lpdActiveMark, 1.5, 0.78);
  batch.pushSegment([cx, cy - inner, cz], [cx, cy - outer, cz], PALETTE.lpdActiveMark, 1.5, 0.78);
  batch.pushSegment([cx, cy, cz + inner], [cx, cy, cz + outer], PALETTE.lpdActiveMark, 1.4, 0.72);
  batch.pushSegment([cx, cy, cz - inner], [cx, cy, cz - outer], PALETTE.lpdActiveMark, 1.4, 0.72);
}

/**
 * Push a subtle dashed Lunar Sphere-of-Influence (66,183 km) ring around `moonRel`
 * in the orbital plane for wide 2-body Earth–Moon overview clarity.
 */
function pushLunarSoiRing(batch: LineSegmentBatch, moonRel: Vec3): void {
  const segs = 64;
  const pts: Vec3[] = [];
  for (let i = 0; i <= segs; i++) {
    const theta = (i / segs) * Math.PI * 2;
    pts.push([
      moonRel[0] + Math.cos(theta) * LUNAR_SOI_RING_RADIUS_M,
      moonRel[1] + Math.sin(theta) * LUNAR_SOI_RING_RADIUS_M,
      moonRel[2],
    ]);
  }
  batch.pushDashedPolyline(
    pts,
    withAlpha(PALETTE.moonGlobeLimb, 0.44),
    1.15,
    0.32,
    8_500_000,
    6_500_000
  );
}

/**
 * Cislunar (`CISLUNAR_LOI`) dynamic overlays in **Float64 vehicle-relative
 * coordinates** (`ptEci - vehicle.positionEnuM - cameraPosVehRelM`) for zero
 * float32 jitter across the 384,400 km Earth–Moon corridor:
 * - J-2 TLI cryogenic, AJ10-137 SPS gold-amber/rose, and 16-jet SM RCS plumes
 * - Vehicle CG triad, dominant-body velocity, thrust, and gravity vectors (close-up views)
 * - Tactical glowing spacecraft beacon diamond + Lunar SOI ring in wide 2-body overview
 * - Float64-shifted cislunar history ribbon & 64–96 pt dashed 3-body predicted arc
 * - Glowing emerald Perilune diamond marker when `lunarPeriluneAltM !== null`
 * - Docking alignment sightline + corridor range rings during `TDE_DOCKING`
 * - Command Module rendezvous COAS reticle in `COCKPIT_LPD` mode
 */
function buildCislunarDynamicOverlays(
  batch: LineSegmentBatch,
  plumeBatch: LineSegmentBatch,
  snapshot: ObservatorySnapshot,
  cameraPosRelM: Vec3,
  cameraMode: CameraMode,
  overlays: RenderOverlayFlags,
  _terrainMeta: TerrainPatchMeta,
  nowMs: number
): void {
  const { vehicle, klumpp, cislunar } = snapshot;
  const originEci = vehicle.positionEnuM;
  const att = vehicle.attitude;
  const timeSec = nowMs * 0.001;

  // Vehicle CG is at [0, 0, 0] in vehicle-relative coordinates -> camera-relative CG is -cameraPosRelM
  const cgRel: Vec3 = [-cameraPosRelM[0], -cameraPosRelM[1], -cameraPosRelM[2]];
  const camDistFromVehM = vec3Length(cameraPosRelM);
  const cgRotated = quatRotateVec3(att, vehicle.mass.cgBodyM);
  const structOriginVehRel: Vec3 = [-cgRotated[0], -cgRotated[1], -cgRotated[2]];

  // Effective ECI origin offset so (ptEci - originEci) - cameraPosRelM == ptEci - combinedOriginEci
  const combinedOriginEci: Vec3 = [
    originEci[0] + cameraPosRelM[0],
    originEci[1] + cameraPosRelM[1],
    originEci[2] + cameraPosRelM[2],
  ];

  // 1. Cislunar propulsion plumes (J-2 TLI, AJ10-137 SPS, 16-jet SM RCS)
  if (overlays.thrustAndRcsPlumes) {
    pushCislunarPlumes(plumeBatch, snapshot, cameraPosRelM, nowMs);
  }

  // 1b. KSP MAP (`FREE_ORBIT`) tactical spacecraft beacon, Lunar SOI ring & closed parking/lunar orbits
  //     Strictly omitted in Flight / Chase views (`cameraMode !== "FREE_ORBIT"`)!
  if (cameraMode === "FREE_ORBIT") {
    pushSpacecraftTacticalBeacon(batch, cgRel, camDistFromVehM, nowMs);
    if (overlays.terrainContours && cislunar) {
      const m = cislunar.moonPositionEciM;
      pushLunarSoiRing(batch, [
        m[0] - combinedOriginEci[0],
        m[1] - combinedOriginEci[1],
        m[2] - combinedOriginEci[2],
      ]);
    }
    if (overlays.predictedPath || overlays.trajectoryRibbon) {
      if (snapshot.phase === "EARTH_ORBIT") {
        const earthCenterRel: Vec3 = [
          -combinedOriginEci[0],
          -combinedOriginEci[1],
          -combinedOriginEci[2],
        ];
        pushClosedRealScaleOrbit(
          batch,
          earthCenterRel,
          originEci,
          vehicle.velocityEnuMps,
          EARTH_MU,
          EARTH_RADIUS,
          PALETTE.earthParkingOrbit
        );
      } else if (
        cislunar &&
        (snapshot.phase === "LUNAR_ORBIT" ||
          snapshot.phase === "LM_UNDOCKING" ||
          snapshot.phase === "DOI_BURN")
      ) {
        const m = cislunar.moonPositionEciM;
        const moonCenterRel: Vec3 = [
          m[0] - combinedOriginEci[0],
          m[1] - combinedOriginEci[1],
          m[2] - combinedOriginEci[2],
        ];
        const relPosMoon = vec3Sub(originEci, m);
        const relVelMoon = vec3Sub(vehicle.velocityEnuMps, cislunar.moonVelocityEciMps);
        pushClosedRealScaleOrbit(
          batch,
          moonCenterRel,
          relPosMoon,
          relVelMoon,
          MOON_MU,
          MOON_RADIUS,
          PALETTE.earthParkingOrbit
        );
      }
    }
  }

  // 2. CG triad & dominant-body flight vectors (local Flight / Chase views only)
  if (overlays.velocityVectors && cameraMode !== "COCKPIT_LPD" && cameraMode !== "FREE_ORBIT") {
    const isMoonDom = cislunar?.dominantBody === "MOON";
    const relVel: Vec3 =
      isMoonDom && cislunar
        ? vec3Sub(vehicle.velocityEnuMps, cislunar.moonVelocityEciMps)
        : vehicle.velocityEnuMps;
    const localUp: Vec3 =
      isMoonDom && cislunar
        ? vec3Normalize(vec3Sub(originEci, cislunar.moonPositionEciM), [0, 0, 1])
        : vec3Normalize(originEci, [0, 0, 1]);

    pushFlightVectors(
      batch,
      cgRel,
      relVel,
      klumpp.commandedAccelEnuMps2,
      localUp,
      CISLUNAR_VECTOR_CONFIG
    );

    // Live gimbaled main-engine thrust vector axis line through CG
    if (cislunar && cislunar.engineIgnited && cislunar.engineThrustN > 100) {
      const thrustDirBody = vec3Normalize(
        applyGimbalRotation([0, 0, 1], cislunar.gimbalPitchRad, cislunar.gimbalYawRad)
      );
      const thrustAxisEci = vec3Normalize(quatRotateVec3(att, thrustDirBody));
      const thrustLen = cislunar.activeEngine === "J2_TLI" ? 36 : 24;
      const thrustCol =
        cislunar.activeEngine === "J2_TLI" ? PALETTE.j2PlumeInner : PALETTE.spsPlumeInner;
      batch.pushDashedPolyline(
        [cgRel, vec3Add(cgRel, vec3Scale(thrustAxisEci, thrustLen))],
        thrustCol,
        1.5,
        0.55,
        2.4,
        1.8
      );
    }
  }

  // 3. Cislunar trajectory history ribbon (Float64-shifted to vehicle-relative coords)
  if (overlays.trajectoryRibbon && snapshot.trajectoryHistoryEnuM.length >= 2) {
    const count = snapshot.trajectoryHistoryEnuM.length;
    let prevRel: Vec3 = [
      snapshot.trajectoryHistoryEnuM[0][0] - originEci[0] - cameraPosRelM[0],
      snapshot.trajectoryHistoryEnuM[0][1] - originEci[1] - cameraPosRelM[1],
      snapshot.trajectoryHistoryEnuM[0][2] - originEci[2] - cameraPosRelM[2],
    ];
    for (let i = 1; i < count; i++) {
      const pt = snapshot.trajectoryHistoryEnuM[i];
      const curRel: Vec3 = [
        pt[0] - originEci[0] - cameraPosRelM[0],
        pt[1] - originEci[1] - cameraPosRelM[1],
        pt[2] - originEci[2] - cameraPosRelM[2],
      ];
      const t = i / (count - 1);
      const col: Rgba = [
        PALETTE.trajHistoryStart[0] * (1 - t) + PALETTE.trajHistoryEnd[0] * t,
        PALETTE.trajHistoryStart[1] * (1 - t) + PALETTE.trajHistoryEnd[1] * t,
        PALETTE.trajHistoryStart[2] * (1 - t) + PALETTE.trajHistoryEnd[2] * t,
        PALETTE.trajHistoryStart[3] * (1 - t) + PALETTE.trajHistoryEnd[3] * t,
      ];
      batch.pushSegment(
        prevRel,
        curRel,
        col,
        CISLUNAR_RIBBON_STYLE.baseWidthPx + CISLUNAR_RIBBON_STYLE.widthGainPx * t,
        t > CISLUNAR_RIBBON_STYLE.glowThresholdT ? CISLUNAR_RIBBON_STYLE.glowWeight : 0
      );
      prevRel = curRel;
    }
    batch.pushSegment(
      prevRel,
      cgRel,
      PALETTE.trajHistoryEnd,
      CISLUNAR_RIBBON_STYLE.liveWidthPx,
      CISLUNAR_RIBBON_STYLE.liveGlowWeight
    );
  }

  // 4. Predicted 3-body orbital transfer / capture arc (arcLength dashes) + Perilune diamond
  if (overlays.predictedPath && snapshot.predictedTrajectoryEnuM.length >= 2) {
    pushPredictedTrajectory(
      batch,
      snapshot.predictedTrajectoryEnuM,
      combinedOriginEci,
      CISLUNAR_PREDICTED_DASH
    );

    // Glowing emerald Perilune diamond marker at closest lunar approach along predicted curve
    // (where the Moon will be then, not where it is now)
    if (cislunar && cislunar.lunarPeriluneAltM !== null) {
      const dtPerilune = cislunar.timeToPeriluneSec ?? 0;
      const moonArrivalPos = moonAhead(
        cislunar.moonPositionEciM,
        cislunar.moonVelocityEciMps,
        dtPerilune
      );
      let bestIdx = -1;
      let bestDistSq = Number.POSITIVE_INFINITY;
      const pts = snapshot.predictedTrajectoryEnuM;
      for (let i = 0; i < pts.length; i++) {
        const dx = pts[i][0] - moonArrivalPos[0];
        const dy = pts[i][1] - moonArrivalPos[1];
        const dz = pts[i][2] - moonArrivalPos[2];
        const d2 = dx * dx + dy * dy + dz * dz;
        if (d2 < bestDistSq) {
          bestDistSq = d2;
          bestIdx = i;
        }
      }
      if (bestIdx >= 0) {
        const pEci = pts[bestIdx];
        const pRel: Vec3 = [
          pEci[0] - originEci[0] - cameraPosRelM[0],
          pEci[1] - originEci[1] - cameraPosRelM[1],
          pEci[2] - originEci[2] - cameraPosRelM[2],
        ];
        const distFromCam = vec3Length(pRel);
        const pulse = 1 + 0.14 * Math.sin(timeSec * 4.2);
        // Scale diamond proportionally to view distance so it stays crisp from 10 km to 400,000 km
        const dSize = clamp(distFromCam * 0.018, 25, 4_500_000) * pulse;
        const px = pRel[0];
        const py = pRel[1];
        const pz = pRel[2];

        // 3D wireframe octahedron diamond marker
        const top: Vec3 = [px, py, pz + dSize];
        const bot: Vec3 = [px, py, pz - dSize];
        const ring: Vec3[] = [
          [px + dSize, py, pz],
          [px, py + dSize, pz],
          [px - dSize, py, pz],
          [px, py - dSize, pz],
        ];
        batch.pushPolyline(ring, PALETTE.periluneMarker, 1.85, 0.92, true);
        for (let k = 0; k < 4; k++) {
          batch.pushSegment(top, ring[k], PALETTE.periluneMarker, 1.7, 0.9);
          batch.pushSegment(bot, ring[k], PALETTE.periluneMarker, 1.7, 0.9);
        }
        batch.pushCircle(
          pRel,
          [1, 0, 0],
          [0, 1, 0],
          dSize * 1.45,
          20,
          withAlpha(PALETTE.periluneMarker, 0.65),
          1.2,
          0.65
        );
      }
    }
  }

  // 5. Docking alignment sightline during TD&E & COAS reticle in COCKPIT_LPD
  if (overlays.lpdReticle) {
    const lmInfo = resolveCislunarLmStateInto(snapshot, CISLUNAR_OVERLAY_LM_SCRATCH);
    const isTdeDocking =
      !lmInfo.isUndockedOrDoi &&
      (snapshot.phase === "TDE_DOCKING" ||
        (cislunar !== undefined && !cislunar.lmDocked && cislunar.stackConfig === "CSM_FREE_TDE"));

    if (isTdeDocking && snapshot.companionBodies && snapshot.companionBodies.length > 0) {
      const comps = snapshot.companionBodies;
      let targetComp = comps[0];
      let foundExact = false;
      for (let i = 0; i < comps.length; i++) {
        const c = comps[i];
        if (c.id === "lm-eagle-stowed") {
          targetComp = c;
          foundExact = true;
          break;
        }
        if (!foundExact && isLmCompanion(c)) {
          targetComp = c;
        }
      }
      if (targetComp) {
        const probeBody: Vec3 = [0, 0, CSM_GEOMETRY_CONSTANTS.cmDockingProbeTipZM];
        const probeRel = bodyPointToCamRel(probeBody, structOriginVehRel, att, cameraPosRelM);
        const targetRel: Vec3 = [
          targetComp.positionM[0] - originEci[0] - cameraPosRelM[0],
          targetComp.positionM[1] - originEci[1] - cameraPosRelM[1],
          targetComp.positionM[2] - originEci[2] - cameraPosRelM[2],
        ];
        const delta = vec3Sub(targetRel, probeRel);
        const rangeM = vec3Length(delta);
        if (rangeM > 0.2 && rangeM < 5_000) {
          const dashLen = clamp(rangeM * 0.05, 0.35, 6.0);
          batch.pushDashedPolyline(
            [probeRel, targetRel],
            PALETTE.dockingSightline,
            1.45,
            0.62,
            dashLen,
            dashLen * 0.65
          );
          // 3 alignment corridor rings along docking sightline
          const dir = vec3Scale(delta, 1 / rangeM);
          const ref: Vec3 = Math.abs(dir[2]) < 0.85 ? [0, 0, 1] : [1, 0, 0];
          const u = vec3Normalize(vec3Cross(dir, ref));
          const v = vec3Cross(dir, u);
          for (const f of [0.25, 0.55, 0.85]) {
            const cPt = vec3Add(probeRel, vec3Scale(dir, rangeM * f));
            const ringR = 0.55 + 0.55 * f;
            batch.pushCircle(
              cPt,
              u,
              v,
              ringR,
              16,
              withAlpha(PALETTE.dockingSightline, 0.62),
              1.1,
              0.42
            );
          }
        }
      }
    }

    // Crew Optical Alignment Sight (COAS) reticle in COCKPIT_LPD
    if (cameraMode === "COCKPIT_LPD") {
      let centerRel: Vec3;
      let uEci: Vec3;
      let vEci: Vec3;
      if (lmInfo.primaryIsLm) {
        const eyeBody = LM_GEOMETRY_CONSTANTS.commanderEyeBodyM;
        const reticleCenterBody: Vec3 = [eyeBody[0] + 0.72, eyeBody[1], eyeBody[2]];
        centerRel = bodyPointToCamRel(reticleCenterBody, structOriginVehRel, att, cameraPosRelM);
        uEci = vec3Normalize(quatRotateVec3(att, [0, 1, 0]));
        vEci = vec3Normalize(quatRotateVec3(att, [0, 0, 1]));
      } else {
        const zShift =
          cislunar?.stackConfig === "SIVB_STACK" ? CSM_GEOMETRY_CONSTANTS.sivbStackCsmZOffsetM : 0;
        const eyeBody: Vec3 = [
          CSM_GEOMETRY_CONSTANTS.cmRendezvousEyeBodyM[0],
          CSM_GEOMETRY_CONSTANTS.cmRendezvousEyeBodyM[1],
          CSM_GEOMETRY_CONSTANTS.cmRendezvousEyeBodyM[2] + zShift,
        ];
        const reticleCenterBody: Vec3 = [eyeBody[0], eyeBody[1], eyeBody[2] + 0.72];
        centerRel = bodyPointToCamRel(reticleCenterBody, structOriginVehRel, att, cameraPosRelM);
        uEci = vec3Normalize(quatRotateVec3(att, [0, 1, 0]));
        vEci = vec3Normalize(quatRotateVec3(att, [1, 0, 0]));
      }

      batch.pushCircle(centerRel, uEci, vEci, 0.048, 16, PALETTE.lpdScale, 1.35, 0.55);
      batch.pushCircle(centerRel, uEci, vEci, 0.016, 12, PALETTE.lpdActiveMark, 1.4, 0.75);
      for (const [du, dv] of [
        [1, 0],
        [-1, 0],
        [0, 1],
        [0, -1],
      ] as const) {
        const inner = vec3Add(
          centerRel,
          vec3Add(vec3Scale(uEci, du * 0.024), vec3Scale(vEci, dv * 0.024))
        );
        const outer = vec3Add(
          centerRel,
          vec3Add(vec3Scale(uEci, du * 0.095), vec3Scale(vEci, dv * 0.095))
        );
        batch.pushSegment(inner, outer, PALETTE.lpdScale, 1.3, 0.5);
      }
    }
  }
}

/**
 * Stage 4: Lunar Ascent & Rendezvous (`LUNAR_ASCENT_RENDEZVOUS`) dynamic overlays,
 * seamlessly supporting BOTH `MOON_TRANQUILITY_ENU` (surface stay + P12 ascent)
 * and Float64 vehicle-relative `MOON_INERTIAL` (CSI / CDH / TPI / TPF / Lunar Docking):
 * - RS-18 APS hypergolic vacuum exhaust plume + live 16-jet LM RCS thruster plumes
 * - Vehicle CG triad, velocity, commanded thrust & local lunar gravity vectors
 * - Ascent trajectory ribbon & predicted orbital arc in both ENU and MCI
 * - Rendezvous Radar RF tracking beam from Eagle's RR dish to CSM-107 Columbia +
 *   tactical diamond target reticle at orbital range
 * - Docking alignment sightline + concentric corridor rings between Eagle's `+Z`
 *   overhead drogue and Columbia's `+Z` CM nose probe during `LUNAR_DOCKING`,
 *   transitioning to emerald hard-dock capture lock rings in `DOCKED_LUNAR_ORBIT`
 * - Overhead rendezvous window COAS reticle in `COCKPIT_LPD` mode
 */
function buildLunarAscentDynamicOverlays(
  batch: LineSegmentBatch,
  plumeBatch: LineSegmentBatch,
  snapshot: ObservatorySnapshot,
  cameraPosM: Vec3,
  cameraMode: CameraMode,
  overlays: RenderOverlayFlags,
  terrainMeta: TerrainPatchMeta,
  nowMs: number,
  proceduralSurfaceFx = true
): void {
  const { vehicle, klumpp, ascent } = snapshot;
  const vPos = vehicle.positionEnuM;
  const att = vehicle.attitude;
  const timeSec = nowMs * 0.001;
  const isInertial = snapshot.stage.frame.id === "MOON_INERTIAL";
  const isStaged = ascent ? ascent.staged : isInertial || snapshot.phase !== "SURFACE_STAY";
  const isDocked = Boolean(ascent?.docked) || snapshot.phase === "DOCKED_LUNAR_ORBIT";
  const isDockingPhase = snapshot.phase === "LUNAR_DOCKING" || isDocked;

  // Frame-unified camera-relative reference points (exact Float64 subtraction!)
  let cgRel: Vec3;
  let structOrigin: Vec3;
  let combinedOrigin: Vec3;
  let localUp: Vec3;

  if (isInertial) {
    // Vehicle CG sits at [0, 0, 0] in vehicle-relative MCI camera coordinates
    cgRel = [-cameraPosM[0], -cameraPosM[1], -cameraPosM[2]];
    const cgRot = quatRotateVec3(att, vehicle.mass.cgBodyM);
    structOrigin = [-cgRot[0], -cgRot[1], -cgRot[2]];
    combinedOrigin = [vPos[0] + cameraPosM[0], vPos[1] + cameraPosM[1], vPos[2] + cameraPosM[2]];
    localUp = vec3Normalize(vPos, GLOBAL_UP_ENU);
  } else {
    cgRel = worldToCameraRelative(vPos, cameraPosM);
    structOrigin = lmStructuralOriginEnu(vPos, att, vehicle.mass.cgBodyM);
    combinedOrigin = cameraPosM;
    localUp = GLOBAL_UP_ENU;
  }

  // 1. Curved lunar horizon limb glow during Tranquility Base ENU ascent
  //    (In MOON_INERTIAL, LunarAscentScene emits the exact angular-proxy Moon limb ring.)
  if (!isInertial && overlays.terrainContours) {
    appendLunarHorizonLimb(batch, cameraPosM);
  }

  // 1b. Tranquility Base contact shadow & APS liftoff regolith dust spray (< 35 m AGL in ENU)
  if (!isInertial && proceduralSurfaceFx) {
    const apsFiringFx = Boolean(ascent?.apsIgnited) || (isStaged && vehicle.dps.ignited);
    const apsThrottle = apsFiringFx
      ? ascent
        ? clamp(ascent.apsThrustN > 0 ? ascent.apsThrustN / 15_570 : 1, 0.35, 1)
        : clamp(vehicle.dps.throttleActual, 0.35, 1)
      : 0;
    const exhaustDirEnu = vec3Normalize(quatRotateVec3(att, [0, 0, -1]));
    pushLunarSurfaceInteractionFx(
      batch,
      plumeBatch,
      vPos,
      cameraPosM,
      terrainMeta,
      apsThrottle,
      nowMs,
      exhaustDirEnu
    );
  }

  // 2. RS-18 APS hypergolic vacuum exhaust plume + live 16-jet LM RCS thruster plumes
  if (overlays.thrustAndRcsPlumes) {
    const apsFiring = Boolean(ascent?.apsIgnited) || (isStaged && vehicle.dps.ignited);
    if (apsFiring) {
      const apsLevel = ascent
        ? clamp(ascent.apsThrustN > 0 ? ascent.apsThrustN / 15_570 : 1, 0.35, 1)
        : clamp(vehicle.dps.exhaustPlumeFactor, 0.35, 1);
      pushApsPlume(plumeBatch, structOrigin, att, cameraPosM, apsLevel, nowMs);
    }
    pushLmRcsPlumes(plumeBatch, vehicle.rcsJets, structOrigin, att, cameraPosM, nowMs);
  }

  // 3. Vehicle CG triad & velocity / commanded thrust / local gravity vectors
  if (overlays.velocityVectors && cameraMode !== "COCKPIT_LPD") {
    pushFlightVectors(
      batch,
      cgRel,
      vehicle.velocityEnuMps,
      klumpp.commandedAccelEnuMps2,
      localUp,
      LUNAR_VECTOR_CONFIG
    );

    if (ascent?.apsIgnited) {
      const thrustAxis = vec3Normalize(quatRotateVec3(att, [0, 0, 1]));
      batch.pushDashedPolyline(
        [cgRel, vec3Add(cgRel, vec3Scale(thrustAxis, 8.5))],
        PALETTE.dpsPlumeInner,
        1.35,
        0.48,
        0.6,
        0.42
      );
    }
  }

  // 4. Historical ascent / rendezvous trajectory ribbon
  if (overlays.trajectoryRibbon && snapshot.trajectoryHistoryEnuM.length >= 2) {
    if (isInertial) {
      const count = snapshot.trajectoryHistoryEnuM.length;
      const p0 = snapshot.trajectoryHistoryEnuM[0];
      let prevRel: Vec3 = [
        p0[0] - combinedOrigin[0],
        p0[1] - combinedOrigin[1],
        p0[2] - combinedOrigin[2],
      ];
      for (let i = 1; i < count; i++) {
        const pt = snapshot.trajectoryHistoryEnuM[i];
        const curRel: Vec3 = [
          pt[0] - combinedOrigin[0],
          pt[1] - combinedOrigin[1],
          pt[2] - combinedOrigin[2],
        ];
        const t = i / (count - 1);
        const col: Rgba = [
          PALETTE.trajHistoryStart[0] * (1 - t) + PALETTE.trajHistoryEnd[0] * t,
          PALETTE.trajHistoryStart[1] * (1 - t) + PALETTE.trajHistoryEnd[1] * t,
          PALETTE.trajHistoryStart[2] * (1 - t) + PALETTE.trajHistoryEnd[2] * t,
          PALETTE.trajHistoryStart[3] * (1 - t) + PALETTE.trajHistoryEnd[3] * t,
        ];
        batch.pushSegment(
          prevRel,
          curRel,
          col,
          LUNAR_RIBBON_STYLE.baseWidthPx + LUNAR_RIBBON_STYLE.widthGainPx * t,
          t > LUNAR_RIBBON_STYLE.glowThresholdT ? LUNAR_RIBBON_STYLE.glowWeight : 0
        );
        prevRel = curRel;
      }
      batch.pushSegment(
        prevRel,
        cgRel,
        PALETTE.trajHistoryEnd,
        LUNAR_RIBBON_STYLE.liveWidthPx,
        LUNAR_RIBBON_STYLE.liveGlowWeight
      );
    } else {
      pushTrajectoryRibbon(
        batch,
        snapshot.trajectoryHistoryEnuM,
        vPos,
        cameraPosM,
        LUNAR_RIBBON_STYLE
      );
    }
  }

  // 5. Predicted ascent / orbital rendezvous arc
  if (overlays.predictedPath && snapshot.predictedTrajectoryEnuM.length >= 2) {
    pushPredictedTrajectory(
      batch,
      snapshot.predictedTrajectoryEnuM,
      combinedOrigin,
      isInertial ? ASCENT_ORBIT_PREDICTED_DASH : LAUNCH_PREDICTED_DASH
    );
  }

  // Locate live CSM-107 Columbia companion body (if present)
  let csmComp = undefined;
  const comps = snapshot.companionBodies;
  if (comps && comps.length > 0) {
    for (let i = 0; i < comps.length; i++) {
      if (isCsmCompanion(comps[i])) {
        csmComp = comps[i];
        break;
      }
    }
  }

  // Compute Columbia camera-relative center (clamped safely inside far plane if at extreme ENU range)
  let csmRel: Vec3 | null = null;
  let csmDrawDist = 0;
  if (csmComp) {
    const rawRel: Vec3 = [
      csmComp.positionM[0] - combinedOrigin[0],
      csmComp.positionM[1] - combinedOrigin[1],
      csmComp.positionM[2] - combinedOrigin[2],
    ];
    if (Number.isFinite(rawRel[0]) && Number.isFinite(rawRel[1]) && Number.isFinite(rawRel[2])) {
      const rawDist = vec3Length(rawRel);
      const camDist = isInertial ? vec3Length(cameraPosM) : vec3Length(vec3Sub(vPos, cameraPosM));
      const farPlaneM = Math.max(25_000_000, camDist * 35);
      const maxDrawDistM = farPlaneM * 0.78;
      if (rawDist > maxDrawDistM && rawDist > 1) {
        const s = maxDrawDistM / rawDist;
        csmRel = [rawRel[0] * s, rawRel[1] * s, rawRel[2] * s];
        csmDrawDist = maxDrawDistM;
      } else {
        csmRel = rawRel;
        csmDrawDist = rawDist;
      }
    }
  }

  // 6. Rendezvous Radar RF tracking beam + tactical diamond target reticle on CSM-107 Columbia
  const radarLocked = Boolean(ascent?.radarLocked);
  if (overlays.radarBeams && radarLocked && csmComp && csmRel && !isDocked) {
    const rrOriginRel = bodyPointToCamRel(
      LM_GEOMETRY_CONSTANTS.rendezvousRadarHubBodyM,
      structOrigin,
      att,
      cameraPosM
    );
    const beamDelta = vec3Sub(csmRel, rrOriginRel);
    const beamLen = vec3Length(beamDelta);

    if (!isDockingPhase && beamLen > 12) {
      const beamDir = vec3Scale(beamDelta, 1 / beamLen);
      const dashLen = clamp(beamLen * 0.015, 1.5, 4_500);
      batch.pushDashedPolyline(
        [rrOriginRel, csmRel],
        PALETTE.radarRange,
        1.45,
        0.65,
        dashLen,
        dashLen * 0.65
      );

      // Animated RF interrogation pulse rings travelling outward from Eagle's RR dish
      const ref: Vec3 = Math.abs(beamDir[2]) < 0.85 ? [0, 0, 1] : [1, 0, 0];
      const u = vec3Normalize(vec3Cross(beamDir, ref));
      const v = vec3Cross(beamDir, u);
      const pulseSpan = Math.min(beamLen * 0.35, 18);
      for (let k = 0; k < 3; k++) {
        const frac = (timeSec * 0.65 + k / 3) % 1;
        const dist = 0.8 + frac * pulseSpan;
        const ringCenter = vec3Add(rrOriginRel, vec3Scale(beamDir, dist));
        const ringR = 0.32 + frac * clamp(pulseSpan * 0.09, 0.4, 1.8);
        const alpha = (1 - frac) * 0.72;
        batch.pushCircle(
          ringCenter,
          u,
          v,
          ringR,
          14,
          withAlpha(PALETTE.radarDoppler, alpha),
          1.15,
          0.55 * (1 - frac)
        );
      }

      // Tactical 3D octahedron diamond target reticle around Columbia at orbital range
      if (csmDrawDist > 35) {
        const pulse = 1 + 0.1 * Math.sin(timeSec * 4.0);
        const dSize = clamp(csmDrawDist * 0.014, 4.5, 4_800) * pulse;
        const px = csmRel[0];
        const py = csmRel[1];
        const pz = csmRel[2];
        const top: Vec3 = [px, py, pz + dSize];
        const bot: Vec3 = [px, py, pz - dSize];
        const ring: Vec3[] = [
          [px + dSize, py, pz],
          [px, py + dSize, pz],
          [px - dSize, py, pz],
          [px, py - dSize, pz],
        ];
        batch.pushPolyline(ring, PALETTE.csmDockingCyan, 1.65, 0.75, true);
        for (let k = 0; k < 4; k++) {
          batch.pushSegment(top, ring[k], PALETTE.csmDockingCyan, 1.5, 0.72);
          batch.pushSegment(bot, ring[k], PALETTE.csmDockingCyan, 1.5, 0.72);
        }

        // Subtle orbital velocity cue pointing along Columbia's track
        const vSpeed = vec3Length(csmComp.velocityMps);
        if (Number.isFinite(vSpeed) && vSpeed > 1) {
          const vDir = vec3Scale(csmComp.velocityMps, 1 / vSpeed);
          const cueTip = vec3Add(csmRel, vec3Scale(vDir, dSize * 2.8));
          batch.pushArrow(
            csmRel,
            cueTip,
            withAlpha(PALETTE.csmHighGainGold, 0.75),
            1.35,
            0.48,
            0.22
          );
        }
      }
    }
  }

  // 7. Docking alignment sightline + concentric corridor rings (`LUNAR_DOCKING` / `DOCKED_LUNAR_ORBIT`)
  if (isDockingPhase && (overlays.lpdReticle || overlays.radarBeams)) {
    const drogueRel = bodyPointToCamRel(
      LM_GEOMETRY_CONSTANTS.dockingTunnelTopBodyM,
      structOrigin,
      att,
      cameraPosM
    );

    if (isDocked || csmComp?.docked) {
      // Glowing emerald hard-dock capture lock collar rings at Eagle's +Z docking interface
      const dockU = vec3Normalize(quatRotateVec3(att, [1, 0, 0]));
      const dockV = vec3Normalize(quatRotateVec3(att, [0, 1, 0]));
      const lockPulse = 1 + 0.08 * Math.sin(timeSec * 3.6);
      batch.pushCircle(
        drogueRel,
        dockU,
        dockV,
        0.62 * lockPulse,
        20,
        PALETTE.lmProbeContact,
        1.8,
        0.9
      );
      batch.pushCircle(
        drogueRel,
        dockU,
        dockV,
        0.96,
        24,
        withAlpha(PALETTE.lmProbeContact, 0.58),
        1.2,
        0.6
      );
    } else if (csmComp && csmRel) {
      // Columbia's +Z CM nose docking probe tip in CG-centered (`zOffsetM: -5.0`) local frame
      const probeLocalCsm: Vec3 = [0, 0, CSM_GEOMETRY_CONSTANTS.cmDockingProbeTipZM - 5.0];
      const probeOffset = quatRotateVec3(csmComp.attitude, probeLocalCsm);
      const probeRel: Vec3 = [
        csmRel[0] + probeOffset[0],
        csmRel[1] + probeOffset[1],
        csmRel[2] + probeOffset[2],
      ];
      const delta = vec3Sub(probeRel, drogueRel);
      const rangeM = vec3Length(delta);

      if (rangeM > 0.2 && rangeM < 4_000) {
        const dashLen = clamp(rangeM * 0.045, 0.25, 4.5);
        batch.pushDashedPolyline(
          [drogueRel, probeRel],
          PALETTE.dockingSightline,
          1.55,
          0.7,
          dashLen,
          dashLen * 0.6
        );

        // Concentric alignment corridor rings along the Eagle drogue -> Columbia probe axis
        const dir = vec3Scale(delta, 1 / rangeM);
        const ref: Vec3 = Math.abs(dir[2]) < 0.85 ? [0, 0, 1] : [1, 0, 0];
        const u = vec3Normalize(vec3Cross(dir, ref));
        const v = vec3Cross(dir, u);
        for (const f of [0.2, 0.45, 0.7, 0.9]) {
          const cPt = vec3Add(drogueRel, vec3Scale(dir, rangeM * f));
          const ringR = 0.52 + 0.75 * f;
          batch.pushCircle(
            cPt,
            u,
            v,
            ringR,
            18,
            withAlpha(PALETTE.dockingSightline, 0.65),
            1.15,
            0.48
          );
        }

        // Capture bullseye ring at Columbia's CM nose probe tip
        batch.pushCircle(probeRel, u, v, 0.42, 16, PALETTE.lmProbeContact, 1.5, 0.78);
      }
    }
  }

  // 8. Overhead Rendezvous Window COAS reticle in `COCKPIT_LPD` mode
  if (overlays.lpdReticle && cameraMode === "COCKPIT_LPD") {
    const isSurfaceStay = !isStaged && !isInertial;
    if (isSurfaceStay) {
      // Forward Commander window crosshair looking across Tranquility Base
      const eyeBody = LM_GEOMETRY_CONSTANTS.commanderEyeBodyM;
      const centerBody: Vec3 = [eyeBody[0] + 0.68, eyeBody[1], eyeBody[2] - 0.1];
      const centerRel = bodyPointToCamRel(centerBody, structOrigin, att, cameraPosM);
      const uAxis = vec3Normalize(quatRotateVec3(att, [0, 1, 0]));
      const vAxis = vec3Normalize(quatRotateVec3(att, [0, 0, 1]));
      batch.pushCircle(centerRel, uAxis, vAxis, 0.045, 16, PALETTE.lpdScale, 1.3, 0.45);
      batch.pushSegment(
        vec3Add(centerRel, vec3Scale(uAxis, -0.085)),
        vec3Add(centerRel, vec3Scale(uAxis, 0.085)),
        PALETTE.lpdScale,
        1.15,
        0.4
      );
      batch.pushSegment(
        vec3Add(centerRel, vec3Scale(vAxis, -0.085)),
        vec3Add(centerRel, vec3Scale(vAxis, 0.085)),
        PALETTE.lpdScale,
        1.15,
        0.4
      );
    } else {
      // Overhead rendezvous window COAS looking +Z toward Columbia / docking drogue
      const eyeBody = LM_GEOMETRY_CONSTANTS.rendezvousWindowEyeBodyM;
      const centerBody: Vec3 = [eyeBody[0], eyeBody[1], eyeBody[2] + 0.68];
      const centerRel = bodyPointToCamRel(centerBody, structOrigin, att, cameraPosM);
      const uAxis = vec3Normalize(quatRotateVec3(att, [0, 1, 0]));
      const vAxis = vec3Normalize(quatRotateVec3(att, [-1, 0, 0]));
      batch.pushCircle(centerRel, uAxis, vAxis, 0.05, 16, PALETTE.lpdScale, 1.35, 0.55);
      batch.pushCircle(centerRel, uAxis, vAxis, 0.018, 12, PALETTE.lpdActiveMark, 1.4, 0.78);
      for (const [du, dv] of [
        [1, 0],
        [-1, 0],
        [0, 1],
        [0, -1],
      ] as const) {
        const inner = vec3Add(
          centerRel,
          vec3Add(vec3Scale(uAxis, du * 0.025), vec3Scale(vAxis, dv * 0.025))
        );
        const outer = vec3Add(
          centerRel,
          vec3Add(vec3Scale(uAxis, du * 0.095), vec3Scale(vAxis, dv * 0.095))
        );
        batch.pushSegment(inner, outer, PALETTE.lpdScale, 1.3, 0.5);
      }
    }
  }
}

/**
 * Stage 5: TEI, Reentry & Splashdown (`TEI_REENTRY_SPLASHDOWN`) dynamic overlays
 * supporting BOTH coordinate frames:
 * - `EARTH_INERTIAL` (`LM_JETTISON`, `TEI_BURN`, `TRANSEARTH_COAST`, `MCC_RETURN_BURN`,
 *   `SM_JETTISON`): Float64 vehicle-relative origin shifting, live AJ10-137 SPS vacuum
 *   plume + 16-jet SM RCS / 12-jet CM RCS plumes, transearth trajectory ribbon, and
 *   predicted 3-body return arc!
 * - `EARTH_RECOVERY_ENU` (`ENTRY_INTERFACE`, `ENTRY_PLASMA`, `DROGUE_DEPLOY`,
 *   `MAIN_CHUTES`, `SPLASHDOWN`): 12-jet CM-RCS plumes, atmospheric entry trajectory
 *   ribbon, predicted glide arc, live CMC lift/bank-angle vector indicator, velocity &
 *   local gravity vectors, and USS Hornet (`CV-12`) recovery beacon vector!
 */
function buildReentryDynamicOverlays(
  batch: LineSegmentBatch,
  plumeBatch: LineSegmentBatch,
  snapshot: ObservatorySnapshot,
  cameraPosM: Vec3,
  cameraMode: CameraMode,
  overlays: RenderOverlayFlags,
  _terrainMeta: TerrainPatchMeta,
  nowMs: number,
  proceduralSurfaceFx = true
): void {
  const { vehicle, klumpp, reentry, cislunar } = snapshot;
  const vPos = vehicle.positionEnuM;
  const att = vehicle.attitude;
  const isRecoveryEnu =
    snapshot.stage?.frame?.id === "EARTH_RECOVERY_ENU" ||
    (snapshot.stage?.frame?.id !== "EARTH_INERTIAL" &&
      (snapshot.phase === "ENTRY_INTERFACE" ||
        snapshot.phase === "ENTRY_PLASMA" ||
        snapshot.phase === "DROGUE_DEPLOY" ||
        snapshot.phase === "MAIN_CHUTES" ||
        snapshot.phase === "SPLASHDOWN"));
  const isCmSolo = isRecoveryEnu || reentry?.smJettisoned === true;
  const rawCg = vehicle.mass.cgBodyM;
  const safeCg: Vec3 =
    isCmSolo && Math.hypot(rawCg[0], rawCg[1], rawCg[2]) > 2.0 ? [0, 0, 0] : rawCg;

  // =========================================================================
  // FRAME A: `EARTH_INERTIAL` (TEI -> TRANSEARTH COAST -> MCC -> SM_JETTISON)
  // =========================================================================
  if (!isRecoveryEnu) {
    const cgRel: Vec3 = [-cameraPosM[0], -cameraPosM[1], -cameraPosM[2]];
    const camDistFromVehM = vec3Length(cameraPosM);
    const cgRot = quatRotateVec3(att, safeCg);
    const structOriginVehRel: Vec3 = [-cgRot[0], -cgRot[1], -cgRot[2]];
    const combinedOriginEci: Vec3 = [
      vPos[0] + cameraPosM[0],
      vPos[1] + cameraPosM[1],
      vPos[2] + cameraPosM[2],
    ];

    // 1. Live AJ10-137 SPS vacuum plume + 16-jet SM RCS / 12-jet CM RCS plumes
    if (overlays.thrustAndRcsPlumes) {
      if (reentry?.spsIgnited && !reentry.smJettisoned) {
        const spsFrac = reentry.spsThrustN > 0 ? clamp(reentry.spsThrustN / 91_190, 0.3, 1) : 1;
        pushReentrySpsPlume(plumeBatch, structOriginVehRel, att, cameraPosM, spsFrac, nowMs);
      }
      pushReentryRcsPlumes(
        plumeBatch,
        vehicle.rcsJets,
        structOriginVehRel,
        att,
        cameraPosM,
        isCmSolo,
        nowMs
      );
    }

    // 1b. KSP MAP (`FREE_ORBIT`) tactical spacecraft beacon, Lunar SOI ring & closed lunar orbit
    //     Strictly omitted in Flight / Chase views (`cameraMode !== "FREE_ORBIT"`)!
    if (cameraMode === "FREE_ORBIT") {
      pushSpacecraftTacticalBeacon(batch, cgRel, camDistFromVehM, nowMs);
      if (overlays.terrainContours && cislunar) {
        const m = cislunar.moonPositionEciM;
        pushLunarSoiRing(batch, [
          m[0] - combinedOriginEci[0],
          m[1] - combinedOriginEci[1],
          m[2] - combinedOriginEci[2],
        ]);
      }
      if (
        (overlays.predictedPath || overlays.trajectoryRibbon) &&
        cislunar &&
        snapshot.phase === "LM_JETTISON"
      ) {
        const m = cislunar.moonPositionEciM;
        const moonCenterRel: Vec3 = [
          m[0] - combinedOriginEci[0],
          m[1] - combinedOriginEci[1],
          m[2] - combinedOriginEci[2],
        ];
        const relPosMoon = vec3Sub(vPos, m);
        const relVelMoon = vec3Sub(vehicle.velocityEnuMps, cislunar.moonVelocityEciMps);
        pushClosedRealScaleOrbit(
          batch,
          moonCenterRel,
          relPosMoon,
          relVelMoon,
          MOON_MU,
          MOON_RADIUS,
          PALETTE.earthParkingOrbit
        );
      }
    }

    // 2. CG triad, velocity, commanded acceleration, dominant-body gravity & SPS axis (Flight / Chase only)
    if (overlays.velocityVectors && cameraMode !== "COCKPIT_LPD" && cameraMode !== "FREE_ORBIT") {
      const isMoonNear =
        cislunar !== undefined && vec3Length(vec3Sub(vPos, cislunar.moonPositionEciM)) < 66_000_000;
      const relVel: Vec3 =
        isMoonNear && cislunar
          ? vec3Sub(vehicle.velocityEnuMps, cislunar.moonVelocityEciMps)
          : vehicle.velocityEnuMps;
      const localUp: Vec3 =
        isMoonNear && cislunar
          ? vec3Normalize(vec3Sub(vPos, cislunar.moonPositionEciM), GLOBAL_UP_ENU)
          : vec3Normalize(vPos, GLOBAL_UP_ENU);

      pushFlightVectors(
        batch,
        cgRel,
        relVel,
        klumpp.commandedAccelEnuMps2,
        localUp,
        isCmSolo ? LUNAR_VECTOR_CONFIG : CISLUNAR_VECTOR_CONFIG
      );

      if (reentry?.spsIgnited && !reentry.smJettisoned) {
        const thrustAxis = vec3Normalize(quatRotateVec3(att, [0, 0, 1]));
        batch.pushDashedPolyline(
          [cgRel, vec3Add(cgRel, vec3Scale(thrustAxis, 24))],
          PALETTE.spsPlumeInner,
          1.5,
          0.55,
          2.2,
          1.6
        );
      }
    }

    // 3. Transearth trajectory history ribbon (Float64 vehicle-relative)
    if (overlays.trajectoryRibbon && snapshot.trajectoryHistoryEnuM.length >= 2) {
      const count = snapshot.trajectoryHistoryEnuM.length;
      const p0 = snapshot.trajectoryHistoryEnuM[0];
      let prevRel: Vec3 = [
        p0[0] - combinedOriginEci[0],
        p0[1] - combinedOriginEci[1],
        p0[2] - combinedOriginEci[2],
      ];
      for (let i = 1; i < count; i++) {
        const pt = snapshot.trajectoryHistoryEnuM[i];
        const curRel: Vec3 = [
          pt[0] - combinedOriginEci[0],
          pt[1] - combinedOriginEci[1],
          pt[2] - combinedOriginEci[2],
        ];
        const t = i / (count - 1);
        const col: Rgba = [
          PALETTE.trajHistoryStart[0] * (1 - t) + PALETTE.trajHistoryEnd[0] * t,
          PALETTE.trajHistoryStart[1] * (1 - t) + PALETTE.trajHistoryEnd[1] * t,
          PALETTE.trajHistoryStart[2] * (1 - t) + PALETTE.trajHistoryEnd[2] * t,
          PALETTE.trajHistoryStart[3] * (1 - t) + PALETTE.trajHistoryEnd[3] * t,
        ];
        batch.pushSegment(
          prevRel,
          curRel,
          col,
          CISLUNAR_RIBBON_STYLE.baseWidthPx + CISLUNAR_RIBBON_STYLE.widthGainPx * t,
          t > CISLUNAR_RIBBON_STYLE.glowThresholdT ? CISLUNAR_RIBBON_STYLE.glowWeight : 0
        );
        prevRel = curRel;
      }
      batch.pushSegment(
        prevRel,
        cgRel,
        PALETTE.trajHistoryEnd,
        CISLUNAR_RIBBON_STYLE.liveWidthPx,
        CISLUNAR_RIBBON_STYLE.liveGlowWeight
      );
    }

    // 4. Predicted 3-body return arc (Float64 vehicle-relative)
    if (overlays.predictedPath && snapshot.predictedTrajectoryEnuM.length >= 2) {
      pushPredictedTrajectory(
        batch,
        snapshot.predictedTrajectoryEnuM,
        combinedOriginEci,
        CISLUNAR_PREDICTED_DASH
      );
    }

    // 5. Command Module window COAS reticle in `COCKPIT_LPD`
    if (overlays.lpdReticle && cameraMode === "COCKPIT_LPD") {
      const eyeBody = isCmSolo
        ? CM_REENTRY_GEOMETRY_CONSTANTS.cmSoloWindowEyeBodyM
        : CSM_GEOMETRY_CONSTANTS.cmRendezvousEyeBodyM;
      const centerBody: Vec3 = [eyeBody[0], eyeBody[1], eyeBody[2] + 0.72];
      const centerRel = bodyPointToCamRel(centerBody, structOriginVehRel, att, cameraPosM);
      const uEci = vec3Normalize(quatRotateVec3(att, [0, 1, 0]));
      const vEci = vec3Normalize(quatRotateVec3(att, [1, 0, 0]));
      batch.pushCircle(centerRel, uEci, vEci, 0.048, 16, PALETTE.lpdScale, 1.35, 0.55);
      batch.pushCircle(centerRel, uEci, vEci, 0.016, 12, PALETTE.lpdActiveMark, 1.4, 0.75);
    }
    return;
  }

  // =========================================================================
  // FRAME B: `EARTH_RECOVERY_ENU` (ENTRY_INTERFACE -> PLASMA -> CHUTES -> SPLASHDOWN)
  // =========================================================================
  const structPos = lmStructuralOriginEnu(vPos, att, safeCg);
  const cgRel = worldToCameraRelative(vPos, cameraPosM);
  const localUp = evaluateEarthLocalUpEnu(vPos);

  // 1. 12-Jet CM-RCS Entry Attitude Control Plumes
  if (overlays.thrustAndRcsPlumes) {
    pushReentryRcsPlumes(plumeBatch, vehicle.rcsJets, structPos, att, cameraPosM, true, nowMs);
  }

  // 1b. Pacific Ocean splashdown expanding vector ripples & waterline spray (< 12 m or splashedDown)
  if (proceduralSurfaceFx && reentry) {
    pushPacificSplashdownRipples(
      batch,
      plumeBatch,
      vPos,
      cameraPosM,
      reentry.splashedDown,
      Math.min(reentry.earthAltitudeM, Math.max(0, vPos[2])),
      nowMs
    );
  }

  // 2. Velocity Vector, Gravity Vector, Live CMC Lift/Bank Indicator & USS Hornet Bearing
  if (overlays.velocityVectors && cameraMode !== "COCKPIT_LPD") {
    pushFlightVectors(
      batch,
      cgRel,
      vehicle.velocityEnuMps,
      klumpp.commandedAccelEnuMps2,
      localUp,
      LUNAR_VECTOR_CONFIG
    );

    // Live CMC Bank-Angle & Aerodynamic Lift Vector Indicator during lifting entry!
    const speed = vec3Length(vehicle.velocityEnuMps);
    if (reentry && !reentry.splashedDown && reentry.liftToDrag > 0.01 && speed > 20) {
      const vHat = vec3Scale(vehicle.velocityEnuMps, 1 / speed);
      const uDotV = localUp[0] * vHat[0] + localUp[1] * vHat[1] + localUp[2] * vHat[2];
      const lUpRaw: Vec3 = [
        localUp[0] - vHat[0] * uDotV,
        localUp[1] - vHat[1] * uDotV,
        localUp[2] - vHat[2] * uDotV,
      ];
      const lUp = vec3Normalize(lUpRaw, localUp);
      const lRight = vec3Normalize(vec3Cross(vHat, lUp), [0, -1, 0]);

      const bankRad = reentry.bankAngleDeg * DEG_TO_RAD;
      const cmdBankRad = reentry.commandedBankAngleDeg * DEG_TO_RAD;
      const liftDir = vec3Normalize(
        vec3Add(vec3Scale(lUp, Math.cos(bankRad)), vec3Scale(lRight, Math.sin(bankRad))),
        lUp
      );
      const cmdLiftDir = vec3Normalize(
        vec3Add(vec3Scale(lUp, Math.cos(cmdBankRad)), vec3Scale(lRight, Math.sin(cmdBankRad))),
        lUp
      );
      const liftLen = clamp(4.5 + reentry.gLoad * 1.3, 4.8, 12.5);

      // Actual aerodynamic lift vector (gold-amber)
      batch.pushArrow(
        cgRel,
        vec3Add(cgRel, vec3Scale(liftDir, liftLen)),
        PALETTE.vecReentryLift,
        2.15,
        0.72
      );
      // Roll-plane bank reference ring perpendicular to velocity vector
      batch.pushCircle(
        cgRel,
        lUp,
        lRight,
        3.6,
        24,
        withAlpha(PALETTE.vecReentryLift, 0.35),
        1.0,
        0.22
      );
      // CMC commanded bank direction cue (dashed cyan)
      batch.pushDashedPolyline(
        [cgRel, vec3Add(cgRel, vec3Scale(cmdLiftDir, liftLen * 0.92))],
        PALETTE.csmDockingCyan,
        1.35,
        0.48,
        0.75,
        0.55
      );
    }
  }

  // 3. USS Hornet (CV-12) Pacific Recovery Zone Vector Cue
  if ((overlays.radarBeams || overlays.predictedPath) && cameraMode !== "COCKPIT_LPD") {
    const hornetWorld = CM_REENTRY_GEOMETRY_CONSTANTS.hornetPositionEnuM;
    const hornetRel = worldToCameraRelative(hornetWorld, cameraPosM);
    const toHornet = vec3Sub(hornetRel, cgRel);
    const hornetRange = vec3Length(toHornet);
    if (hornetRange > 15 && hornetRange < 350_000) {
      const cueDir = vec3Scale(toHornet, 1 / hornetRange);
      const cueLen = Math.min(hornetRange, clamp(hornetRange * 0.25, 10, 40));
      batch.pushArrow(
        cgRel,
        vec3Add(cgRel, vec3Scale(cueDir, cueLen)),
        PALETTE.hornetBeacon,
        1.45,
        0.55,
        0.2
      );
      if (hornetRange < 25_000) {
        const dashLen = clamp(hornetRange * 0.03, 4.0, 250);
        batch.pushDashedPolyline(
          [cgRel, hornetRel],
          withAlpha(PALETTE.hornetBeacon, 0.45),
          1.1,
          0.32,
          dashLen,
          dashLen * 0.85
        );
      }
    }
  }

  // 4. Atmospheric entry trajectory history ribbon
  if (overlays.trajectoryRibbon) {
    pushTrajectoryRibbon(
      batch,
      snapshot.trajectoryHistoryEnuM,
      vPos,
      cameraPosM,
      LUNAR_RIBBON_STYLE
    );
  }

  // 5. Forward predicted atmospheric glide arc
  if (overlays.predictedPath) {
    pushPredictedTrajectory(
      batch,
      snapshot.predictedTrajectoryEnuM,
      cameraPosM,
      LAUNCH_PREDICTED_DASH
    );
  }

  // 6. CM Window Entry Horizon / Bank Reticle in `COCKPIT_LPD` mode
  if (overlays.lpdReticle && cameraMode === "COCKPIT_LPD") {
    const eyeBody = CM_REENTRY_GEOMETRY_CONSTANTS.cmSoloWindowEyeBodyM;
    const lookAxis = vec3Normalize(CM_REENTRY_GEOMETRY_CONSTANTS.cmSoloWindowLookAxisBody);
    const rightBody = vec3Normalize(vec3Cross(lookAxis, [0, 0, 1]), [0, 1, 0]);
    const upBody = vec3Cross(rightBody, lookAxis);
    const centerBody = vec3Add(eyeBody, vec3Scale(lookAxis, 0.68));
    const centerRel = bodyPointToCamRel(centerBody, structPos, att, cameraPosM);
    const uEnu = vec3Normalize(quatRotateVec3(att, rightBody));
    const vEnu = vec3Normalize(quatRotateVec3(att, upBody));

    batch.pushCircle(centerRel, uEnu, vEnu, 0.045, 16, PALETTE.lpdScale, 1.3, 0.5);
    batch.pushSegment(
      vec3Add(centerRel, vec3Scale(uEnu, -0.095)),
      vec3Add(centerRel, vec3Scale(uEnu, 0.095)),
      PALETTE.lpdScale,
      1.25,
      0.45
    );
    batch.pushSegment(
      vec3Add(centerRel, vec3Scale(vEnu, -0.065)),
      vec3Add(centerRel, vec3Scale(vEnu, 0.065)),
      PALETTE.lpdScale,
      1.2,
      0.4
    );
  }
}

/** Stage-keyed dynamic overlay builder registry covering every `MissionStageId`. */
export const STAGE_OVERLAY_BUILDERS: Readonly<Record<MissionStageId, StageOverlayBuilder>> = {
  LAUNCH_TLI: buildLaunchDynamicOverlays,
  POWERED_DESCENT: buildLunarDescentDynamicOverlays,
  CISLUNAR_LOI: buildCislunarDynamicOverlays,
  LUNAR_ASCENT_RENDEZVOUS: buildLunarAscentDynamicOverlays,
  TEI_REENTRY_SPLASHDOWN: buildReentryDynamicOverlays,
};

/**
 * Populate `batch` (standard crisp/occluded world overlays) and `plumeBatch`
 * (additive HDR-emissive propulsion plumes) in camera-relative coordinates.
 */
export function buildDynamicOverlays(
  batch: LineSegmentBatch,
  plumeBatch: LineSegmentBatch,
  snapshot: ObservatorySnapshot,
  cameraPosEnuM: Vec3,
  cameraMode: CameraMode,
  overlays: RenderOverlayFlags,
  terrainMeta: TerrainPatchMeta,
  nowMs: number,
  proceduralSurfaceFx = true
): void {
  const stageId: MissionStageId = snapshot.stage?.id
    ? snapshot.stage.id
    : isReentryStageSnapshot(snapshot)
      ? "TEI_REENTRY_SPLASHDOWN"
      : isAscentStageSnapshot(snapshot)
        ? "LUNAR_ASCENT_RENDEZVOUS"
        : isCislunarStageSnapshot(snapshot)
          ? "CISLUNAR_LOI"
          : isLaunchStageSnapshot(snapshot)
            ? "LAUNCH_TLI"
            : "POWERED_DESCENT";
  const builder = STAGE_OVERLAY_BUILDERS[stageId] ?? buildLunarDescentDynamicOverlays;
  builder(
    batch,
    plumeBatch,
    snapshot,
    cameraPosEnuM,
    cameraMode,
    overlays,
    terrainMeta,
    nowMs,
    proceduralSurfaceFx
  );
}
