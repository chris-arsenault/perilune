/**
 * Internal `SceneDriver` seam, per-frame lighting state, and zero-allocation
 * pooled draw-list containers decoupling stage-specific GPU resources &
 * geometry from the unified 4-pass Chimera WebGL2 renderer.
 */

import {
  DEFAULT_GRAPHICS_SETTINGS,
  type CameraState,
  type GraphicsSettings,
  type MissionStageId,
  type ObservatorySnapshot,
  type RenderOverlayFlags,
  type TerrainPatchMeta,
  type Vec3,
} from "../../contracts";
import type { GpuLineBuffer, GpuSolidMesh, LinePipeline } from "../linePipeline";
import { MAX_SHADER_CRATERS } from "../lightingMath";
import { mat4Identity, type Mat4, type Vec3Mut } from "../math";
import { RIM_RGB, SILHOUETTE_RGBA, XRAY_RGB, type Rgb, type Rgba } from "../palette";

/** Semantic surface material classification driving Pass 1 lit dark technical shading. */
export const SURFACE_MATERIAL_KIND = {
  VOID_FLAT: 0,
  VEHICLE_HULL: 1,
  LUNAR_TERRAIN: 2,
  EARTH_GLOBE: 3,
  MOON_GLOBE: 4,
  OCEAN: 5,
  KSC_PAD: 6,
  HEATSHIELD: 7,
} as const;

export type SurfaceMaterialKind =
  (typeof SURFACE_MATERIAL_KIND)[keyof typeof SURFACE_MATERIAL_KIND];

/** Analytical celestial atmosphere scattering mode. */
export const ATMOSPHERE_KIND = {
  EARTH_RAYLEIGH_MIE: 0,
  MOON_EARTHSHINE_LIMB: 1,
} as const;

export type AtmosphereKind = (typeof ATMOSPHERE_KIND)[keyof typeof ATMOSPHERE_KIND];

/** Analytical ray-marched volumetric plume / reentry plasma mode. */
export const VOLUMETRIC_KIND = {
  ROCKET_PLUME_ATMO: 0,
  ROCKET_PLUME_VACUUM: 1,
  REENTRY_BOW_SHOCK: 2,
} as const;

export type VolumetricKind = (typeof VOLUMETRIC_KIND)[keyof typeof VOLUMETRIC_KIND];

/** Pre-allocated per-frame scene lighting & dynamic spill-light parameters (zero allocations). */
export interface SceneLightingState {
  /** Normalized world-space direction pointing TO the Sun. */
  readonly sunDirWorld: [number, number, number];
  /** Analytical ray-traced Sun-Earth/Moon eclipse visibility factor in `[0, 1]`. */
  sunVisibility: number;
  /** Camera-relative world position of the active engine plume / reentry plasma light source. */
  readonly plumeLightPosCamRel: [number, number, number];
  /** RGB color of the active engine plume / reentry plasma spill light. */
  readonly plumeLightColor: [number, number, number];
  /** Spill light intensity (`0` when no plume/plasma active). */
  plumeLightIntensity: number;
  /** Spill light attenuation radius in meters. */
  plumeLightRadiusM: number;
  /** Subtle planetary/lunar albedo bounce fill RGB. */
  readonly ambientBounceColor: [number, number, number];
  /** Ambient bounce fill intensity. */
  ambientBounceIntensity: number;
  /** Optional stage surface accent tint RGB. */
  readonly surfaceAccentColor: [number, number, number];
  /** Reentry AVCOAT heat-shield thermal glow factor in `[0, 1]`. */
  reentryHeatFactor: number;
  /** Monotonic frame time in seconds for animated shader FX. */
  timeSec: number;
  /** Packed Tranquility Base crater descriptors `[x, y, radiusM, depthM]` x 8 for heightfield shadows. */
  readonly craterData: Float32Array;
  /** Number of active packed lunar craters in `craterData` (`0..8`). */
  craterCount: number;
  /** Pacific splashdown center `[xEnuM, yEnuM, rippleFactor]` for procedural ocean splashdown rings. */
  readonly splashdownCenter: [number, number, number];
}

/** Shared GPU context passed to `SceneDriver` lifecycle & frame-preparation hooks. */
export interface SceneContext {
  readonly gl: WebGL2RenderingContext;
  readonly linePipeline: LinePipeline;
}

/** GPU wireframe + solid occluder pair for a detached companion body (spent stage, CSM, LM). */
export interface CompanionGpuEntry {
  readonly lineGpu: GpuLineBuffer;
  readonly occluderGpu: GpuSolidMesh;
}

/** Reusable companion draw item with pre-allocated `Float32Array(16)` MVP & model matrices. */
export interface CompanionDrawItem {
  gpu: CompanionGpuEntry | null;
  readonly mvp: Float32Array;
  readonly modelMat: Float32Array;
}

/** Pooled solid lit-surface / depth-occluder draw slot (Pass 1, Pass 3 silhouettes, Pass 4 depth). */
export interface OccluderDrawSlot {
  mesh: GpuSolidMesh | null;
  mvp: Mat4;
  modelMat: Mat4;
  surfaceKind: SurfaceMaterialKind;
  rimColor: Rgb;
  rimIntensity: number;
  drawSilhouette: boolean;
  silhouetteColor: Rgba;
  silhouetteWidthPx: number;
  readonly terrainOriginEnu: Vec3Mut;
}

/** Pooled Pass 1b analytical ray-marched celestial atmosphere draw slot. */
export interface AtmosphereDrawSlot {
  /** Camera-relative planet sphere center (m). */
  readonly centerCamRel: Vec3Mut;
  /** Solid inner planet surface radius (m). */
  innerRadiusM: number;
  /** Outer atmosphere shell radius (m). */
  outerRadiusM: number;
  /** Normalized world-space direction pointing TO the Sun. */
  readonly sunDirWorld: Vec3Mut;
  /** `0 = EARTH_RAYLEIGH_MIE`, `1 = MOON_EARTHSHINE_LIMB`. */
  kind: AtmosphereKind;
  /** Overall atmospheric limb radiance multiplier. */
  intensity: number;
  /** Optional optical density / depth bias offset (m). */
  depthBiasM: number;
}

/** Pooled Pass 3c / Pass 4b analytical ray-marched volumetric plume / plasma draw slot. */
export interface VolumetricDrawSlot {
  /** Transform from local unit cube `[-1, 1]^3` -> camera-relative world space. */
  readonly modelMat: Float32Array;
  /** Exact analytical inverse transforming camera-relative world space -> local cube space. */
  readonly invModelMat: Float32Array;
  /** Pre-multiplied `viewProjMat * modelMat`. */
  readonly mvp: Float32Array;
  /** `0 = ROCKET_PLUME_ATMO`, `1 = ROCKET_PLUME_VACUUM`, `2 = REENTRY_BOW_SHOCK`. */
  kind: VolumetricKind;
  /** Normalized plume throttle / reentry heat-flux plasma intensity. */
  intensity: number;
  /** Ambient atmospheric density fraction in `[0, 1]` (`1` sea level -> `0` vacuum). */
  atmoDensity: number;
  /** Incandescent inner core RGB color. */
  readonly coreColor: [number, number, number];
  /** Outer shear / ionization halo RGB color. */
  readonly outerColor: [number, number, number];
  /** Normalized nozzle exit radius relative to bounding box half-width in `[0.08, 0.92]`. */
  nozzleRadiusFrac: number;
  /** Monotonic animation time (s). */
  timeSec: number;
}

/** Pooled Pass 2 X-Ray back-edge line draw slot. */
export interface XrayLineDrawSlot {
  buffer: GpuLineBuffer | null;
  mvp: Mat4;
  widthScale: number;
  distanceTaper: number;
  alphaScale: number;
  colorOverride: Rgb;
  colorOverrideMix: number;
}

/** Pooled Pass 3 front or additive line draw slot. */
export interface LineDrawSlot {
  buffer: GpuLineBuffer | null;
  mvp: Mat4;
  distanceTaper: number;
}

/** Pooled Pass 4 half-res HDR bloom extraction draw slot. */
export interface BloomLineDrawSlot {
  buffer: GpuLineBuffer | null;
  mvp: Mat4;
}

const IDENTITY_MAT4: Mat4 = new Float32Array([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
const ZERO_VEC3: Vec3 = [0, 0, 0];

/**
 * Pre-allocated, pool-backed draw lists populated by `SceneDriver.prepareFrame`
 * and consumed by the unified 4-pass renderer with ZERO per-frame heap
 * allocations once warmed up.
 */
export class SceneDrawLists {
  // KSP Dual-Layer Scaled-Space Backdrop pass (real-scale distant celestial bodies behind local craft)
  readonly backdropOccluders: OccluderDrawSlot[] = [];
  backdropOccluderCount = 0;

  readonly backdropAtmospheres: AtmosphereDrawSlot[] = [];
  backdropAtmosphereCount = 0;

  readonly backdropXrayLines: XrayLineDrawSlot[] = [];
  backdropXrayLineCount = 0;

  readonly backdropFrontLines: LineDrawSlot[] = [];
  backdropFrontLineCount = 0;

  readonly backdropProjMat = new Float32Array(16);
  readonly backdropViewProjMat = new Float32Array(16);
  backdropFarPlaneM = 800_000_000;
  hasBackdrop = false;

  /** Pre-allocated current frame camera view matrix & viewport geometry for backdrop/HUD scaling. */
  readonly viewMat = new Float32Array([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
  viewportAspect = 16 / 9;
  viewportHeightPx = 720;

  readonly occluders: OccluderDrawSlot[] = [];
  occluderCount = 0;

  readonly atmospheres: AtmosphereDrawSlot[] = [];
  atmosphereCount = 0;

  readonly volumetrics: VolumetricDrawSlot[] = [];
  volumetricCount = 0;

  readonly xrayLines: XrayLineDrawSlot[] = [];
  xrayLineCount = 0;

  readonly frontLines: LineDrawSlot[] = [];
  frontLineCount = 0;

  readonly additiveLines: LineDrawSlot[] = [];
  additiveLineCount = 0;

  readonly bloomLines: BloomLineDrawSlot[] = [];
  bloomLineCount = 0;

  readonly companions: CompanionDrawItem[] = [];
  companionCount = 0;

  /** Pre-allocated lighting & dynamic spill-light context for Pass 1 lit surfaces. */
  readonly lighting: SceneLightingState = {
    sunDirWorld: [0.6, 0.3, 0.74],
    sunVisibility: 1.0,
    plumeLightPosCamRel: [0, 0, 0],
    plumeLightColor: [1.0, 0.65, 0.28],
    plumeLightIntensity: 0,
    plumeLightRadiusM: 40,
    ambientBounceColor: [0.22, 0.36, 0.56],
    ambientBounceIntensity: 0.2,
    surfaceAccentColor: [0.35, 0.65, 0.95],
    reentryHeatFactor: 0,
    timeSec: 0,
    craterData: new Float32Array(MAX_SHADER_CRATERS * 4),
    craterCount: 0,
    splashdownCenter: [0, 0, 0],
  };

  /** Active graphics settings snapshot for the current frame. */
  graphics: Readonly<GraphicsSettings> = DEFAULT_GRAPHICS_SETTINGS;

  /** Half-res HDR bloom composite intensity for the active frame. */
  bloomIntensity = 0.9;

  /** Subtle horizontal anamorphic optical streak energy in `[0, 1]` (extreme-energy burns/plasma only). */
  anamorphicIntensity = 0;

  /** Subtle low-altitude Earth atmospheric aerial perspective haze in `[0, 1]` (`0` in vacuum). */
  aerialHazeIntensity = 0;

  /** Reset all active counts and lighting defaults while retaining pooled slot objects & matrices. */
  reset(): void {
    this.backdropOccluderCount = 0;
    this.backdropAtmosphereCount = 0;
    this.backdropXrayLineCount = 0;
    this.backdropFrontLineCount = 0;
    this.backdropFarPlaneM = 800_000_000;
    this.hasBackdrop = false;
    mat4Identity(this.viewMat);
    this.viewportAspect = 16 / 9;
    this.viewportHeightPx = 720;

    this.occluderCount = 0;
    this.atmosphereCount = 0;
    this.volumetricCount = 0;
    this.xrayLineCount = 0;
    this.frontLineCount = 0;
    this.additiveLineCount = 0;
    this.bloomLineCount = 0;
    this.companionCount = 0;
    this.bloomIntensity = 0.9;
    this.anamorphicIntensity = 0;
    this.aerialHazeIntensity = 0;

    const l = this.lighting;
    l.sunDirWorld[0] = 0.6;
    l.sunDirWorld[1] = 0.3;
    l.sunDirWorld[2] = 0.74;
    l.sunVisibility = 1.0;
    l.plumeLightPosCamRel[0] = 0;
    l.plumeLightPosCamRel[1] = 0;
    l.plumeLightPosCamRel[2] = 0;
    l.plumeLightColor[0] = 1.0;
    l.plumeLightColor[1] = 0.65;
    l.plumeLightColor[2] = 0.28;
    l.plumeLightIntensity = 0;
    l.plumeLightRadiusM = 40;
    l.ambientBounceColor[0] = 0.22;
    l.ambientBounceColor[1] = 0.36;
    l.ambientBounceColor[2] = 0.56;
    l.ambientBounceIntensity = 0.2;
    l.surfaceAccentColor[0] = 0.35;
    l.surfaceAccentColor[1] = 0.65;
    l.surfaceAccentColor[2] = 0.95;
    l.reentryHeatFactor = 0;
    l.timeSec = 0;
    l.craterCount = 0;
    l.splashdownCenter[0] = 0;
    l.splashdownCenter[1] = 0;
    l.splashdownCenter[2] = 0;
  }

  /** Zero-allocation helper to copy the active frame's camera view matrix & viewport geometry. */
  setCameraFrame(viewMat: Mat4, aspect: number, viewportHeightPx: number): void {
    for (let i = 0; i < 16; i++) {
      this.viewMat[i] = viewMat[i];
    }
    this.viewportAspect = Number.isFinite(aspect) && aspect > 0 ? aspect : 16 / 9;
    this.viewportHeightPx =
      Number.isFinite(viewportHeightPx) && viewportHeightPx > 1 ? viewportHeightPx : 720;
  }

  /** Zero-allocation helper to configure Sun direction & analytical eclipse visibility. */
  setSunLighting(sunDir: Vec3, sunVisibility = 1.0): void {
    const l = this.lighting;
    l.sunDirWorld[0] = sunDir[0];
    l.sunDirWorld[1] = sunDir[1];
    l.sunDirWorld[2] = sunDir[2];
    l.sunVisibility = sunVisibility;
  }

  /** Zero-allocation helper to copy pre-packed lunar crater uniforms for heightfield shadows. */
  setCraterData(packedData: Float32Array, count: number): void {
    const l = this.lighting;
    const clampedCount = Math.max(0, Math.min(MAX_SHADER_CRATERS, count));
    l.craterCount = clampedCount;
    const len = clampedCount * 4;
    for (let i = 0; i < len; i++) {
      l.craterData[i] = packedData[i];
    }
  }

  /** Zero-allocation helper to configure Pacific Ocean splashdown ripple center & active intensity. */
  setSplashdownCenter(xEnuM: number, yEnuM: number, activeFactor: number): void {
    const l = this.lighting;
    l.splashdownCenter[0] = xEnuM;
    l.splashdownCenter[1] = yEnuM;
    l.splashdownCenter[2] = activeFactor;
  }

  /** Zero-allocation helper to configure dynamic plume / reentry plasma spill lighting. */
  setPlumeLight(
    posCamRelX: number,
    posCamRelY: number,
    posCamRelZ: number,
    r: number,
    g: number,
    b: number,
    intensity: number,
    radiusM: number
  ): void {
    const l = this.lighting;
    l.plumeLightPosCamRel[0] = posCamRelX;
    l.plumeLightPosCamRel[1] = posCamRelY;
    l.plumeLightPosCamRel[2] = posCamRelZ;
    l.plumeLightColor[0] = r;
    l.plumeLightColor[1] = g;
    l.plumeLightColor[2] = b;
    l.plumeLightIntensity = intensity;
    l.plumeLightRadiusM = radiusM;
  }

  /** Zero-allocation helper to configure subtle planetary/lunar bounce fill. */
  setAmbientBounce(r: number, g: number, b: number, intensity: number): void {
    const l = this.lighting;
    l.ambientBounceColor[0] = r;
    l.ambientBounceColor[1] = g;
    l.ambientBounceColor[2] = b;
    l.ambientBounceIntensity = intensity;
  }

  /**
   * Release references to GPU buffer/mesh wrappers held in pooled slots (called on
   * scene switches, context loss, or renderer disposal) while keeping slot pools warm.
   */
  clearRefs(): void {
    this.reset();
    for (let i = 0; i < this.backdropOccluders.length; i++) {
      this.backdropOccluders[i].mesh = null;
      this.backdropOccluders[i].mvp = IDENTITY_MAT4;
      this.backdropOccluders[i].modelMat = IDENTITY_MAT4;
      this.backdropOccluders[i].surfaceKind = SURFACE_MATERIAL_KIND.VOID_FLAT;
      this.backdropOccluders[i].drawSilhouette = false;
      this.backdropOccluders[i].terrainOriginEnu[0] = 0;
      this.backdropOccluders[i].terrainOriginEnu[1] = 0;
      this.backdropOccluders[i].terrainOriginEnu[2] = 0;
    }
    for (let i = 0; i < this.backdropXrayLines.length; i++) {
      this.backdropXrayLines[i].buffer = null;
      this.backdropXrayLines[i].mvp = IDENTITY_MAT4;
    }
    for (let i = 0; i < this.backdropFrontLines.length; i++) {
      this.backdropFrontLines[i].buffer = null;
      this.backdropFrontLines[i].mvp = IDENTITY_MAT4;
    }
    for (let i = 0; i < this.occluders.length; i++) {
      this.occluders[i].mesh = null;
      this.occluders[i].mvp = IDENTITY_MAT4;
      this.occluders[i].modelMat = IDENTITY_MAT4;
      this.occluders[i].surfaceKind = SURFACE_MATERIAL_KIND.VOID_FLAT;
      this.occluders[i].drawSilhouette = false;
      this.occluders[i].terrainOriginEnu[0] = 0;
      this.occluders[i].terrainOriginEnu[1] = 0;
      this.occluders[i].terrainOriginEnu[2] = 0;
    }
    for (let i = 0; i < this.xrayLines.length; i++) {
      this.xrayLines[i].buffer = null;
      this.xrayLines[i].mvp = IDENTITY_MAT4;
    }
    for (let i = 0; i < this.frontLines.length; i++) {
      this.frontLines[i].buffer = null;
      this.frontLines[i].mvp = IDENTITY_MAT4;
    }
    for (let i = 0; i < this.additiveLines.length; i++) {
      this.additiveLines[i].buffer = null;
      this.additiveLines[i].mvp = IDENTITY_MAT4;
    }
    for (let i = 0; i < this.bloomLines.length; i++) {
      this.bloomLines[i].buffer = null;
      this.bloomLines[i].mvp = IDENTITY_MAT4;
    }
    for (let i = 0; i < this.companions.length; i++) {
      this.companions[i].gpu = null;
    }
  }

  pushBackdropOccluder(
    mesh: GpuSolidMesh,
    mvp: Mat4,
    modelMat: Mat4 = IDENTITY_MAT4,
    surfaceKind: SurfaceMaterialKind = SURFACE_MATERIAL_KIND.VOID_FLAT,
    rimColor: Rgb = RIM_RGB.earth,
    rimIntensity = 0,
    drawSilhouette = false,
    silhouetteColor: Rgba = SILHOUETTE_RGBA.earth,
    silhouetteWidthPx = 1.25,
    terrainOriginEnu: Vec3 = ZERO_VEC3
  ): void {
    const idx = this.backdropOccluderCount++;
    if (idx < this.backdropOccluders.length) {
      const slot = this.backdropOccluders[idx];
      slot.mesh = mesh;
      slot.mvp = mvp;
      slot.modelMat = modelMat;
      slot.surfaceKind = surfaceKind;
      slot.rimColor = rimColor;
      slot.rimIntensity = rimIntensity;
      slot.drawSilhouette = drawSilhouette;
      slot.silhouetteColor = silhouetteColor;
      slot.silhouetteWidthPx = silhouetteWidthPx;
      slot.terrainOriginEnu[0] = terrainOriginEnu[0];
      slot.terrainOriginEnu[1] = terrainOriginEnu[1];
      slot.terrainOriginEnu[2] = terrainOriginEnu[2];
    } else {
      this.backdropOccluders.push({
        mesh,
        mvp,
        modelMat,
        surfaceKind,
        rimColor,
        rimIntensity,
        drawSilhouette,
        silhouetteColor,
        silhouetteWidthPx,
        terrainOriginEnu: [terrainOriginEnu[0], terrainOriginEnu[1], terrainOriginEnu[2]],
      });
    }
  }

  /** Push a zero-allocation Scaled-Space Backdrop ray-marched atmosphere slot. */
  pushBackdropAtmosphere(
    centerCamRel: Vec3,
    innerRadiusM: number,
    outerRadiusM: number,
    sunDirWorld: Vec3,
    kind: AtmosphereKind,
    intensity = 1.0,
    depthBiasM = 0
  ): void {
    const idx = this.backdropAtmosphereCount++;
    if (idx < this.backdropAtmospheres.length) {
      const slot = this.backdropAtmospheres[idx];
      slot.centerCamRel[0] = centerCamRel[0];
      slot.centerCamRel[1] = centerCamRel[1];
      slot.centerCamRel[2] = centerCamRel[2];
      slot.innerRadiusM = innerRadiusM;
      slot.outerRadiusM = outerRadiusM;
      slot.sunDirWorld[0] = sunDirWorld[0];
      slot.sunDirWorld[1] = sunDirWorld[1];
      slot.sunDirWorld[2] = sunDirWorld[2];
      slot.kind = kind;
      slot.intensity = intensity;
      slot.depthBiasM = depthBiasM;
    } else {
      this.backdropAtmospheres.push({
        centerCamRel: [centerCamRel[0], centerCamRel[1], centerCamRel[2]],
        innerRadiusM,
        outerRadiusM,
        sunDirWorld: [sunDirWorld[0], sunDirWorld[1], sunDirWorld[2]],
        kind,
        intensity,
        depthBiasM,
      });
    }
  }

  /** Push a zero-allocation Scaled-Space Backdrop X-Ray back-edge line slot. */
  pushBackdropXrayLine(
    buffer: GpuLineBuffer,
    mvp: Mat4,
    widthScale: number,
    distanceTaper: number,
    alphaScale: number,
    colorOverride: Rgb,
    colorOverrideMix: number
  ): void {
    const idx = this.backdropXrayLineCount++;
    if (idx < this.backdropXrayLines.length) {
      const slot = this.backdropXrayLines[idx];
      slot.buffer = buffer;
      slot.mvp = mvp;
      slot.widthScale = widthScale;
      slot.distanceTaper = distanceTaper;
      slot.alphaScale = alphaScale;
      slot.colorOverride = colorOverride;
      slot.colorOverrideMix = colorOverrideMix;
    } else {
      this.backdropXrayLines.push({
        buffer,
        mvp,
        widthScale,
        distanceTaper,
        alphaScale,
        colorOverride,
        colorOverrideMix,
      });
    }
  }

  /** Push a zero-allocation Scaled-Space Backdrop front crisp line slot. */
  pushBackdropFrontLine(buffer: GpuLineBuffer, mvp: Mat4, distanceTaper: number): void {
    const idx = this.backdropFrontLineCount++;
    if (idx < this.backdropFrontLines.length) {
      const slot = this.backdropFrontLines[idx];
      slot.buffer = buffer;
      slot.mvp = mvp;
      slot.distanceTaper = distanceTaper;
    } else {
      this.backdropFrontLines.push({ buffer, mvp, distanceTaper });
    }
  }

  pushOccluder(
    mesh: GpuSolidMesh,
    mvp: Mat4,
    modelMat: Mat4 = IDENTITY_MAT4,
    surfaceKind: SurfaceMaterialKind = SURFACE_MATERIAL_KIND.VOID_FLAT,
    rimColor: Rgb = RIM_RGB.vehicle,
    rimIntensity = 0,
    drawSilhouette = false,
    silhouetteColor: Rgba = SILHOUETTE_RGBA.vehicle,
    silhouetteWidthPx = 1.25,
    terrainOriginEnu: Vec3 = ZERO_VEC3
  ): void {
    const idx = this.occluderCount++;
    if (idx < this.occluders.length) {
      const slot = this.occluders[idx];
      slot.mesh = mesh;
      slot.mvp = mvp;
      slot.modelMat = modelMat;
      slot.surfaceKind = surfaceKind;
      slot.rimColor = rimColor;
      slot.rimIntensity = rimIntensity;
      slot.drawSilhouette = drawSilhouette;
      slot.silhouetteColor = silhouetteColor;
      slot.silhouetteWidthPx = silhouetteWidthPx;
      slot.terrainOriginEnu[0] = terrainOriginEnu[0];
      slot.terrainOriginEnu[1] = terrainOriginEnu[1];
      slot.terrainOriginEnu[2] = terrainOriginEnu[2];
    } else {
      this.occluders.push({
        mesh,
        mvp,
        modelMat,
        surfaceKind,
        rimColor,
        rimIntensity,
        drawSilhouette,
        silhouetteColor,
        silhouetteWidthPx,
        terrainOriginEnu: [terrainOriginEnu[0], terrainOriginEnu[1], terrainOriginEnu[2]],
      });
    }
  }

  /** Push a zero-allocation analytical ray-marched celestial atmosphere slot. */
  pushAtmosphere(
    centerCamRel: Vec3,
    innerRadiusM: number,
    outerRadiusM: number,
    sunDirWorld: Vec3,
    kind: AtmosphereKind,
    intensity = 1.0,
    depthBiasM = 0
  ): void {
    const idx = this.atmosphereCount++;
    if (idx < this.atmospheres.length) {
      const slot = this.atmospheres[idx];
      slot.centerCamRel[0] = centerCamRel[0];
      slot.centerCamRel[1] = centerCamRel[1];
      slot.centerCamRel[2] = centerCamRel[2];
      slot.innerRadiusM = innerRadiusM;
      slot.outerRadiusM = outerRadiusM;
      slot.sunDirWorld[0] = sunDirWorld[0];
      slot.sunDirWorld[1] = sunDirWorld[1];
      slot.sunDirWorld[2] = sunDirWorld[2];
      slot.kind = kind;
      slot.intensity = intensity;
      slot.depthBiasM = depthBiasM;
    } else {
      this.atmospheres.push({
        centerCamRel: [centerCamRel[0], centerCamRel[1], centerCamRel[2]],
        innerRadiusM,
        outerRadiusM,
        sunDirWorld: [sunDirWorld[0], sunDirWorld[1], sunDirWorld[2]],
        kind,
        intensity,
        depthBiasM,
      });
    }
  }

  /**
   * Acquire a pre-allocated pooled `VolumetricDrawSlot` (with pre-allocated
   * `modelMat`, `invModelMat`, `mvp`, and RGB scratch arrays) for zero-allocation
   * volumetric plume or reentry bow-shock rendering.
   */
  acquireVolumetricSlot(): VolumetricDrawSlot {
    const idx = this.volumetricCount++;
    if (idx < this.volumetrics.length) {
      const reused = this.volumetrics[idx];
      reused.intensity = 0;
      return reused;
    }
    const created: VolumetricDrawSlot = {
      modelMat: new Float32Array(16),
      invModelMat: new Float32Array(16),
      mvp: new Float32Array(16),
      kind: VOLUMETRIC_KIND.ROCKET_PLUME_VACUUM,
      intensity: 0,
      atmoDensity: 0,
      coreColor: [1, 0.95, 0.84],
      outerColor: [1, 0.55, 0.2],
      nozzleRadiusFrac: 0.35,
      timeSec: 0,
    };
    this.volumetrics.push(created);
    return created;
  }

  pushXrayLine(
    buffer: GpuLineBuffer,
    mvp: Mat4,
    widthScale: number,
    distanceTaper: number,
    alphaScale: number,
    colorOverride: Rgb,
    colorOverrideMix: number
  ): void {
    const idx = this.xrayLineCount++;
    if (idx < this.xrayLines.length) {
      const slot = this.xrayLines[idx];
      slot.buffer = buffer;
      slot.mvp = mvp;
      slot.widthScale = widthScale;
      slot.distanceTaper = distanceTaper;
      slot.alphaScale = alphaScale;
      slot.colorOverride = colorOverride;
      slot.colorOverrideMix = colorOverrideMix;
    } else {
      this.xrayLines.push({
        buffer,
        mvp,
        widthScale,
        distanceTaper,
        alphaScale,
        colorOverride,
        colorOverrideMix,
      });
    }
  }

  pushFrontLine(buffer: GpuLineBuffer, mvp: Mat4, distanceTaper: number): void {
    const idx = this.frontLineCount++;
    if (idx < this.frontLines.length) {
      const slot = this.frontLines[idx];
      slot.buffer = buffer;
      slot.mvp = mvp;
      slot.distanceTaper = distanceTaper;
    } else {
      this.frontLines.push({ buffer, mvp, distanceTaper });
    }
  }

  pushAdditiveLine(buffer: GpuLineBuffer, mvp: Mat4, distanceTaper: number): void {
    const idx = this.additiveLineCount++;
    if (idx < this.additiveLines.length) {
      const slot = this.additiveLines[idx];
      slot.buffer = buffer;
      slot.mvp = mvp;
      slot.distanceTaper = distanceTaper;
    } else {
      this.additiveLines.push({ buffer, mvp, distanceTaper });
    }
  }

  pushBloomLine(buffer: GpuLineBuffer, mvp: Mat4): void {
    const idx = this.bloomLineCount++;
    if (idx < this.bloomLines.length) {
      const slot = this.bloomLines[idx];
      slot.buffer = buffer;
      slot.mvp = mvp;
    } else {
      this.bloomLines.push({ buffer, mvp });
    }
  }

  /**
   * Acquire a pooled `CompanionDrawItem` with pre-allocated `Float32Array(16)` MVP
   * & model matrices so companion transforms never allocate per frame.
   */
  acquireCompanionSlot(gpu: CompanionGpuEntry): CompanionDrawItem {
    const idx = this.companionCount++;
    if (idx < this.companions.length) {
      const slot = this.companions[idx];
      slot.gpu = gpu;
      return slot;
    }
    const created: CompanionDrawItem = {
      gpu,
      mvp: new Float32Array(16),
      modelMat: new Float32Array(16),
    };
    this.companions.push(created);
    return created;
  }

  /** Pre-warm slots to guarantee zero allocations even on the very first frame. */
  prewarm(capacities?: {
    occluders?: number;
    atmospheres?: number;
    volumetrics?: number;
    xrayLines?: number;
    frontLines?: number;
    additiveLines?: number;
    bloomLines?: number;
    companions?: number;
  }): void {
    const occN = capacities?.occluders ?? 8;
    const atmoN = capacities?.atmospheres ?? 4;
    const volN = capacities?.volumetrics ?? 8;
    const xrayN = capacities?.xrayLines ?? 8;
    const frontN = capacities?.frontLines ?? 12;
    const addN = capacities?.additiveLines ?? 4;
    const bloomN = capacities?.bloomLines ?? 12;
    const compN = capacities?.companions ?? 6;
    const bOccN = 4;
    const bAtmoN = 4;
    const bXrayN = 4;
    const bFrontN = 6;

    while (this.backdropOccluders.length < bOccN) {
      this.backdropOccluders.push({
        mesh: null,
        mvp: IDENTITY_MAT4,
        modelMat: IDENTITY_MAT4,
        surfaceKind: SURFACE_MATERIAL_KIND.VOID_FLAT,
        rimColor: RIM_RGB.earth,
        rimIntensity: 0,
        drawSilhouette: false,
        silhouetteColor: SILHOUETTE_RGBA.earth,
        silhouetteWidthPx: 1.25,
        terrainOriginEnu: [0, 0, 0],
      });
    }
    while (this.backdropAtmospheres.length < bAtmoN) {
      this.backdropAtmospheres.push({
        centerCamRel: [0, 0, 0],
        innerRadiusM: 1,
        outerRadiusM: 1.08,
        sunDirWorld: [0.6, 0.3, 0.74],
        kind: ATMOSPHERE_KIND.EARTH_RAYLEIGH_MIE,
        intensity: 0,
        depthBiasM: 0,
      });
    }
    while (this.backdropXrayLines.length < bXrayN) {
      this.backdropXrayLines.push({
        buffer: null,
        mvp: IDENTITY_MAT4,
        widthScale: 1,
        distanceTaper: 0,
        alphaScale: 1,
        colorOverride: XRAY_RGB.earth,
        colorOverrideMix: 0,
      });
    }
    while (this.backdropFrontLines.length < bFrontN) {
      this.backdropFrontLines.push({ buffer: null, mvp: IDENTITY_MAT4, distanceTaper: 0 });
    }

    while (this.occluders.length < occN) {
      this.occluders.push({
        mesh: null,
        mvp: IDENTITY_MAT4,
        modelMat: IDENTITY_MAT4,
        surfaceKind: SURFACE_MATERIAL_KIND.VOID_FLAT,
        rimColor: RIM_RGB.vehicle,
        rimIntensity: 0,
        drawSilhouette: false,
        silhouetteColor: SILHOUETTE_RGBA.vehicle,
        silhouetteWidthPx: 1.25,
        terrainOriginEnu: [0, 0, 0],
      });
    }
    while (this.atmospheres.length < atmoN) {
      this.atmospheres.push({
        centerCamRel: [0, 0, 0],
        innerRadiusM: 1,
        outerRadiusM: 1.08,
        sunDirWorld: [0.6, 0.3, 0.74],
        kind: ATMOSPHERE_KIND.EARTH_RAYLEIGH_MIE,
        intensity: 0,
        depthBiasM: 0,
      });
    }
    while (this.volumetrics.length < volN) {
      this.volumetrics.push({
        modelMat: new Float32Array(16),
        invModelMat: new Float32Array(16),
        mvp: new Float32Array(16),
        kind: VOLUMETRIC_KIND.ROCKET_PLUME_VACUUM,
        intensity: 0,
        atmoDensity: 0,
        coreColor: [1, 0.95, 0.84],
        outerColor: [1, 0.55, 0.2],
        nozzleRadiusFrac: 0.35,
        timeSec: 0,
      });
    }
    while (this.xrayLines.length < xrayN) {
      this.xrayLines.push({
        buffer: null,
        mvp: IDENTITY_MAT4,
        widthScale: 1,
        distanceTaper: 0,
        alphaScale: 1,
        colorOverride: XRAY_RGB.lm,
        colorOverrideMix: 0,
      });
    }
    while (this.frontLines.length < frontN) {
      this.frontLines.push({ buffer: null, mvp: IDENTITY_MAT4, distanceTaper: 0 });
    }
    while (this.additiveLines.length < addN) {
      this.additiveLines.push({ buffer: null, mvp: IDENTITY_MAT4, distanceTaper: 0 });
    }
    while (this.bloomLines.length < bloomN) {
      this.bloomLines.push({ buffer: null, mvp: IDENTITY_MAT4 });
    }
    while (this.companions.length < compN) {
      this.companions.push({
        gpu: null,
        mvp: new Float32Array(16),
        modelMat: new Float32Array(16),
      });
    }
  }
}

/**
 * Pluggable per-mission-stage scene driver responsible for lazy GPU resource
 * creation/disposal, geometry uploads, and populating `SceneDrawLists`.
 */
export interface SceneDriver {
  readonly stageId: MissionStageId;
  /** Lazily allocate or restore GPU buffers owned by this scene. */
  initGpu(ctx: SceneContext): void;
  /** Drop references to lost GPU handles without calling `gl.delete*`. */
  onContextLost(): void;
  /** Optional hook for stages that render planetary terrain patches. */
  setTerrainMeta?(meta: TerrainPatchMeta | null): void;
  /** Upload dynamic per-frame geometry and populate `drawLists` with zero heap allocations. */
  prepareFrame(
    ctx: SceneContext,
    snapshot: ObservatorySnapshot | null,
    camera: CameraState,
    overlays: RenderOverlayFlags,
    viewProjMat: Mat4,
    nowMs: number,
    drawLists: SceneDrawLists,
    graphics?: Readonly<GraphicsSettings>
  ): void;
  /** Release all GPU buffers owned by this scene. */
  dispose(): void;
}
