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
  /** Orbit camera interactively by azimuth/elevation deltas (rad). */
  orbitCamera(deltaAzimuthRad: number, deltaElevationRad: number): void;
  /** Zoom camera distance multiplicatively (`< 1` zooms in, `> 1` zooms out). */
  zoomCamera(factor: number): void;
  /** Toggle one or more vector overlay layers. */
  setOverlays(flags: Partial<RenderOverlayFlags>): void;
  /** Read current camera state for HUD projection overlays. */
  getCameraState(): CameraState;
  /** Render a single frame at high-resolution timestamp `nowMs`. */
  render(nowMs: number): void;
  /** Release all GPU buffers, textures, shaders, and event listeners. */
  dispose(): void;
}
