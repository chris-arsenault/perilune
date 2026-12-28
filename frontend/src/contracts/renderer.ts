/**
 * WebGL2 super-HD wireframe renderer & camera interface contracts.
 *
 * Pure TypeScript definitions with zero DOM/WebGL type leakage so both UI and
 * headless tests can import and mock `VectorRendererHandle` cleanly.
 */

import type { Vec3 } from "./math";
import type { TerrainPatchMeta } from "./physics";
import type { ObservatorySnapshot } from "./telemetry";

/** Available observatory camera perspectives. */
export type CameraMode =
  "CHASE_ORBIT" | "COCKPIT_LPD" | "SURFACE_TRACK" | "RADAR_BEAM" | "FREE_ORBIT";

/** KSP-style Map / System View focus target for real-scale orbital overview. */
export type MapFocusTarget = "SYSTEM" | "EARTH" | "SHIP" | "MOON";

/** Toggleable wireframe, vector, and instrumentation visual overlays. */
export interface RenderOverlayFlags {
  /** Topographic elevation contour lines over the Tranquility Base terrain mesh. */
  terrainContours: boolean;
  /** Named crater markers (West Crater, Little West, Double Crater, etc.). */
  craterLabels: boolean;
  /** 4-beam Landing Radar geometry cones and terrain lock spots. */
  radarBeams: boolean;
  /** Velocity, gravity, and commanded acceleration 3D vector arrows. */
  velocityVectors: boolean;
  /** DPS exhaust plume cone and 16-jet RCS firing plumes. */
  thrustAndRcsPlumes: boolean;
  /** Past flight trajectory ribbon in ENU space. */
  trajectoryRibbon: boolean;
  /** Forward predicted Klumpp trajectory arc to landing point. */
  predictedPath: boolean;
  /** Commander triangular window Landing Point Designator (LPD) reticle. */
  lpdReticle: boolean;
  /** 1.7 m lunar contact probes and touchdown ground-contact rings. */
  contactProbes: boolean;
  /** Deep-space inertial starfield backdrop. */
  starfield: boolean;
  /** Multi-pass additive bloom glow on hot vector lines and plumes. */
  bloomGlow: boolean;
}

/** User-toggleable rendering engine upgrades (all enabled by default). */
export interface GraphicsSettings {
  /** Lit dark technical surfaces: vertex normals, Fresnel silhouette rims, grazing-sun relief & technical hatching. */
  litSurfaces: boolean;
  /** Dynamic local spill lighting on hulls from engine plumes, reentry plasma & lunar/earth albedo. */
  dynamicLighting: boolean;
  /** Analytical ray-marched Earth Rayleigh/Mie atmosphere, terminator sunset glow & Moon Earthshine limb. */
  rayMarchedAtmosphere: boolean;
  /** Analytical ray-traced Sun-Earth/Moon umbra & penumbra eclipses + grazing-sun lunar crater shadows. */
  rayTracedShadows: boolean;
  /** Ray-marched volumetric engine Mach-diamond plumes, vacuum bell glow & hypersonic reentry plasma bow shock. */
  volumetricPlumes: boolean;
  /** Dynamic view-dependent GPU silhouette & crease contours on curved hulls, nozzles, chutes & globes. */
  silhouetteContours: boolean;
  /** Shader-driven infinite-resolution procedural terrain/ocean iso-contours & surface interaction FX (dust, wake, ripples). */
  proceduralSurfaceFx: boolean;
  /** Full-scene RGBA16F HDR target with AgX/ACES filmic tone mapping & 4-level Dual-Kawase optical bloom + subtle flare. */
  hdrFilmicBloom: boolean;
}

/** Default upgraded Chimera graphics preset with all 8 engine upgrades enabled. */
export const DEFAULT_GRAPHICS_SETTINGS: Readonly<GraphicsSettings> = {
  litSurfaces: true,
  dynamicLighting: true,
  rayMarchedAtmosphere: true,
  rayTracedShadows: true,
  volumetricPlumes: true,
  silhouetteContours: true,
  proceduralSurfaceFx: true,
  hdrFilmicBloom: true,
};

/** Classic matte-void wireframe preset with all 8 rendering upgrades disabled for clean A/B comparison. */
export const CLASSIC_GRAPHICS_SETTINGS: Readonly<GraphicsSettings> = {
  litSurfaces: false,
  dynamicLighting: false,
  rayMarchedAtmosphere: false,
  rayTracedShadows: false,
  volumetricPlumes: false,
  silhouetteContours: false,
  proceduralSurfaceFx: false,
  hdrFilmicBloom: false,
};

/** Create a fresh mutable `GraphicsSettings` object with all 8 upgrades enabled. */
export function createDefaultGraphicsSettings(): GraphicsSettings {
  return { ...DEFAULT_GRAPHICS_SETTINGS };
}

/** Snapshot of the active 3D camera geometry in Local ENU coordinates. */
export interface CameraState {
  mode: CameraMode;
  /** Orbit azimuth angle around focus point (rad). */
  azimuthRad: number;
  /** Orbit elevation angle above horizontal plane (rad). */
  elevationRad: number;
  /** Distance from camera eye to look-at target (m). */
  distanceM: number;
  /** Vertical field of view (deg). */
  fovDeg: number;
  /** World-space look-at target in Local ENU frame (m). */
  targetEnuM: Vec3;
  /** Computed world-space camera eye position in Local ENU frame (m). */
  positionEnuM: Vec3;
}

/** Unobstructed viewport framing ratios passed from HUD layout to camera framing. */
export interface ViewportSafeArea {
  /** Unobstructed clear horizontal fraction `(width - leftDock - rightDock) / width` in `(0, 1]`. */
  readonly clearWidthRatio: number;
  /** Unobstructed clear vertical fraction `(height - topBar - bottomBar) / height` in `(0, 1]`. */
  readonly clearHeightRatio: number;
}

/** Imperative handle wrapping the WebGL2 super-HD wireframe renderer instance. */
export interface VectorRendererHandle {
  /** Resize backing framebuffer to match CSS size and devicePixelRatio. */
  resize(width: number, height: number, dpr: number): void;
  /** Inform camera framing of the unobstructed viewport fraction between open HUD docks. */
  setViewportSafeArea?(area: ViewportSafeArea): void;
  /** Push the latest simulation telemetry snapshot into renderer buffers. */
  updateSnapshot(snapshot: ObservatorySnapshot): void;
  /** Provide terrain crater and landing-site metadata for static mesh generation. */
  setTerrainMeta(meta: TerrainPatchMeta): void;
  /** Switch camera preset mode. */
  setCameraMode(mode: CameraMode): void;
  /** Set KSP-style Map / System View focus target (`SYSTEM` | `EARTH` | `SHIP` | `MOON`). */
  setMapFocus?(focus: MapFocusTarget): void;
  /** Read current Map / System View focus target. */
  getMapFocus?(): MapFocusTarget;
  /** Orbit camera interactively by azimuth/elevation deltas (rad). */
  orbitCamera(deltaAzimuthRad: number, deltaElevationRad: number): void;
  /** Zoom camera distance multiplicatively (`< 1` zooms in, `> 1` zooms out). */
  zoomCamera(factor: number): void;
  /** Toggle one or more vector overlay layers. */
  setOverlays(flags: Partial<RenderOverlayFlags>): void;
  /** Toggle one or more rendering engine upgrades (lit surfaces, lighting, shadows, silhouettes, bloom). */
  setGraphicsSettings(settings: Partial<GraphicsSettings>): void;
  /** Read current active rendering engine upgrade settings. */
  getGraphicsSettings(): GraphicsSettings;
  /** Read current camera state for HUD projection overlays. */
  getCameraState(): CameraState;
  /** Render a single frame at high-resolution timestamp `nowMs`. */
  render(nowMs: number): void;
  /** Release all GPU buffers, textures, shaders, and event listeners. */
  dispose(): void;
}
