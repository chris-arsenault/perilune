/**
 * Internal `SceneDriver` seam and zero-allocation pooled draw-list containers
 * decoupling stage-specific GPU resources & geometry from the unified 4-pass
 * Chimera WebGL2 renderer.
 */

import type {
  CameraState,
  MissionStageId,
  ObservatorySnapshot,
  RenderOverlayFlags,
  TerrainPatchMeta,
} from "../../contracts";
import type { GpuLineBuffer, GpuSolidMesh, LinePipeline } from "../linePipeline";
import type { Mat4 } from "../math";
import { XRAY_RGB, type Rgb } from "../palette";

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

/** Reusable companion draw item with a pre-allocated `Float32Array(16)` MVP matrix. */
export interface CompanionDrawItem {
  gpu: CompanionGpuEntry | null;
  readonly mvp: Float32Array;
}

/** Pooled solid depth-occluder draw slot (Pass 1 & Pass 4 depth pre-pass). */
export interface OccluderDrawSlot {
  mesh: GpuSolidMesh | null;
  mvp: Mat4;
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

/**
 * Pre-allocated, pool-backed draw lists populated by `SceneDriver.prepareFrame`
 * and consumed by the unified 4-pass renderer with ZERO per-frame heap
 * allocations once warmed up.
 */
export class SceneDrawLists {
  readonly occluders: OccluderDrawSlot[] = [];
  occluderCount = 0;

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

  /** Half-res HDR bloom composite intensity for the active frame. */
  bloomIntensity = 0.9;

  /** Reset all active counts to zero while retaining pre-allocated slot objects & matrices. */
  reset(): void {
    this.occluderCount = 0;
    this.xrayLineCount = 0;
    this.frontLineCount = 0;
    this.additiveLineCount = 0;
    this.bloomLineCount = 0;
    this.companionCount = 0;
    this.bloomIntensity = 0.9;
  }

  /**
   * Release references to GPU buffer/mesh wrappers held in pooled slots (called on
   * scene switches, context loss, or renderer disposal) while keeping slot pools warm.
   */
  clearRefs(): void {
    this.reset();
    for (let i = 0; i < this.occluders.length; i++) {
      this.occluders[i].mesh = null;
      this.occluders[i].mvp = IDENTITY_MAT4;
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

  pushOccluder(mesh: GpuSolidMesh, mvp: Mat4): void {
    const idx = this.occluderCount++;
    if (idx < this.occluders.length) {
      const slot = this.occluders[idx];
      slot.mesh = mesh;
      slot.mvp = mvp;
    } else {
      this.occluders.push({ mesh, mvp });
    }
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
   * Acquire a pooled `CompanionDrawItem` with a pre-allocated `Float32Array(16)` MVP
   * matrix so companion transforms never allocate per frame.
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
    };
    this.companions.push(created);
    return created;
  }

  /** Pre-warm slots to guarantee zero allocations even on the very first frame. */
  prewarm(capacities?: {
    occluders?: number;
    xrayLines?: number;
    frontLines?: number;
    additiveLines?: number;
    bloomLines?: number;
    companions?: number;
  }): void {
    const occN = capacities?.occluders ?? 8;
    const xrayN = capacities?.xrayLines ?? 8;
    const frontN = capacities?.frontLines ?? 12;
    const addN = capacities?.additiveLines ?? 4;
    const bloomN = capacities?.bloomLines ?? 12;
    const compN = capacities?.companions ?? 6;

    while (this.occluders.length < occN) {
      this.occluders.push({ mesh: null, mvp: IDENTITY_MAT4 });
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
      this.companions.push({ gpu: null, mvp: new Float32Array(16) });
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
    drawLists: SceneDrawLists
  ): void;
  /** Release all GPU buffers owned by this scene. */
  dispose(): void;
}
