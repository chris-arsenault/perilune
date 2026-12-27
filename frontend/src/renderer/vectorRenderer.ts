/**
 * Perilune WebGL2 Super-HD Vector Wireframe Renderer ("Chimera" style).
 *
 * Implements `VectorRendererHandle` from `../contracts` with zero React
 * dependencies:
 *   - Camera-relative float64 -> float32 matrix and buffer transforms
 *   - Instanced screen-space analytical SDF antialiased thick lines
 *   - 3-Pass Chimera hidden-line + X-Ray back-edge occlusion
 *   - Half-resolution separable Gaussian additive HDR bloom
 *   - Graceful WebGL2 context loss/restoration and complete GPU cleanup
 */

import {
  DEG_TO_RAD,
  IDENTITY_QUAT,
  TRANQUILITY_TERRAIN_META,
  type CameraMode,
  type CameraState,
  type ObservatorySnapshot,
  type Quat,
  type RenderOverlayFlags,
  type TerrainPatchMeta,
  type Vec3,
  type VectorRendererHandle,
} from "../contracts";
import { BloomPipeline } from "./bloomPipeline";
import { CameraController } from "./camera";
import {
  buildDynamicOverlays,
  createDefaultOverlayFlags,
  isLaunchStageSnapshot,
} from "./dynamicOverlay";
import {
  buildEarthOrbitalShell,
  buildKscPadGeometry,
  computeEarthOrbitalShellKey,
  earthOrbitalShellKeysEqual,
  type EarthOrbitalShell,
  type KscPadGeometry,
} from "./geometry/kscPadGeometry";
import {
  buildLmOccluderMesh,
  buildLmWireframe,
  createDefaultLmGeometryState,
  type LmGeometryState,
} from "./geometry/lmGeometry";
import {
  buildDetachedSubAssemblyGeometry,
  buildSaturnVOccluderMesh,
  buildSaturnVWireframe,
  classifyCompanionSubAssembly,
  createDefaultSaturnVGeometryState,
  saturnVAttachmentKey,
  saturnVStateFromLaunchTelemetry,
  type SaturnVSubAssemblyId,
} from "./geometry/saturnVGeometry";
import {
  buildRegionalLunarPatch,
  buildTerrainPatchGeometry,
  computeRegionalLunarPatchKey,
  createEmptyTerrainPatchGeometry,
  regionalPatchKeysEqual,
  type RegionalLunarPatch,
  type TerrainPatchGeometry,
} from "./geometry/terrainGeometry";
import { LineSegmentBatch, SolidMeshBuilder } from "./lineBuffer";
import { GpuLineBuffer, GpuSolidMesh, LinePipeline } from "./linePipeline";
import {
  lmStructuralOriginEnu,
  mat4CameraRelativeTranslation,
  mat4LookAtCameraRelative,
  mat4ModelBodyToCamRel,
  mat4Multiply,
  mat4Perspective,
  worldToCameraRelative,
} from "./math";
import { PALETTE } from "./palette";

interface DetachedCompanionGpu {
  lineGpu: GpuLineBuffer;
  occluderGpu: GpuSolidMesh;
}

interface CompanionDrawItem {
  gpu: DetachedCompanionGpu;
  mvp: Float32Array;
}

interface GpuResources {
  linePipeline: LinePipeline;
  bloomPipeline: BloomPipeline;
  lmLineGpu: GpuLineBuffer;
  lmOccluderGpu: GpuSolidMesh;
  worldOverlayGpu: GpuLineBuffer;
  plumeGpu: GpuLineBuffer;
  terrainContourGpu: GpuLineBuffer;
  terrainCraterGpu: GpuLineBuffer;
  terrainOccluderGpu: GpuSolidMesh;
  regionalWireGpu: GpuLineBuffer;
  regionalCraterGpu: GpuLineBuffer;
  regionalOccluderGpu: GpuSolidMesh;
  // Saturn V Launch & KSC LC-39A GPU buffers (populated lazily in LAUNCH_TLI)
  saturnVLineGpu: GpuLineBuffer;
  saturnVOccluderGpu: GpuSolidMesh;
  kscPadLineGpu: GpuLineBuffer;
  kscCoastLineGpu: GpuLineBuffer;
  kscPadOccluderGpu: GpuSolidMesh;
  earthGridGpu: GpuLineBuffer;
  earthOccluderGpu: GpuSolidMesh;
  detachedSubAssemblies: Map<SaturnVSubAssemblyId, DetachedCompanionGpu>;
}

/**
 * Create a WebGL2 super-HD vector wireframe renderer bound to `canvas`.
 *
 * If WebGL2 is unavailable (e.g. headless fallback), returns a safe no-op
 * handle that still tracks camera state and overlays without throwing.
 */
export function createVectorRenderer(canvas: HTMLCanvasElement): VectorRendererHandle {
  const camera = new CameraController();
  let overlays: RenderOverlayFlags = createDefaultOverlayFlags();
  let snapshot: ObservatorySnapshot | null = null;
  let terrainMeta: TerrainPatchMeta = TRANQUILITY_TERRAIN_META;
  // Defer terrain contour generation until `setTerrainMeta` (or first frame) so
  // mount never blocks the UI thread building throwaway fallback geometry.
  let terrainGeo: TerrainPatchGeometry = createEmptyTerrainPatchGeometry();
  let hasExplicitTerrain = false;
  let regionalPatch: RegionalLunarPatch | null = null;
  let kscPadGeo: KscPadGeometry | null = null;
  let earthShell: EarthOrbitalShell | null = null;
  let uploadedSvOccKey = "";

  // Reusable CPU line batches (zero per-frame allocations once warmed up)
  const lmBatch = new LineSegmentBatch(2048);
  const saturnVBatch = new LineSegmentBatch(4096);
  const worldOverlayBatch = new LineSegmentBatch(4096);
  const plumeBatch = new LineSegmentBatch(2048);
  const lmOccluderCpu = buildLmOccluderMesh();

  // Reusable float32 matrices
  const viewMat = new Float32Array(16);
  const projMat = new Float32Array(16);
  const viewProjMat = new Float32Array(16);
  const lmModelMat = new Float32Array(16);
  const lmMvpMat = new Float32Array(16);
  const terrainModelMat = new Float32Array(16);
  const terrainMvpMat = new Float32Array(16);
  const regionalModelMat = new Float32Array(16);
  const regionalMvpMat = new Float32Array(16);
  const kscModelMat = new Float32Array(16);
  const kscMvpMat = new Float32Array(16);
  const earthModelMat = new Float32Array(16);
  const earthMvpMat = new Float32Array(16);
  const compModelMat = new Float32Array(16);

  let cssWidth = Math.max(1, Math.floor(canvas.clientWidth || canvas.width || 1));
  let cssHeight = Math.max(1, Math.floor(canvas.clientHeight || canvas.height || 1));
  let dpr = 1;
  let fbWidth = Math.max(1, Math.round(cssWidth * dpr));
  let fbHeight = Math.max(1, Math.round(cssHeight * dpr));
  if (canvas.width !== fbWidth || canvas.height !== fbHeight) {
    canvas.width = fbWidth;
    canvas.height = fbHeight;
  }

  let lastRenderMs: number | null = null;
  let disposed = false;
  let contextLost = false;
  let terrainDirty = true;
  let regionalDirty = true;
  let kscPadDirty = true;
  let earthShellDirty = true;

  const gl = canvas.getContext("webgl2", {
    antialias: true,
    alpha: false,
    depth: true,
    stencil: false,
    powerPreference: "high-performance",
    preserveDrawingBuffer: false,
  });

  let gpu: GpuResources | null = null;

  const initGpu = (ctx: WebGL2RenderingContext): GpuResources => {
    const linePipeline = new LinePipeline(ctx);
    const bloomPipeline = new BloomPipeline(ctx);
    bloomPipeline.resize(fbWidth, fbHeight);

    const lmLineGpu = linePipeline.createLineBuffer();
    const lmOccluderGpu = linePipeline.createSolidMesh(lmOccluderCpu);
    const worldOverlayGpu = linePipeline.createLineBuffer();
    const plumeGpu = linePipeline.createLineBuffer();

    const terrainContourGpu = linePipeline.createLineBuffer();
    const terrainCraterGpu = linePipeline.createLineBuffer();
    terrainContourGpu.upload(terrainGeo.contourBatch, ctx.STATIC_DRAW);
    terrainCraterGpu.upload(terrainGeo.craterLabelBatch, ctx.STATIC_DRAW);
    const terrainOccluderGpu = linePipeline.createSolidMesh(terrainGeo.occluderMesh);
    terrainDirty = false;

    const regionalWireGpu = linePipeline.createLineBuffer();
    const regionalCraterGpu = linePipeline.createLineBuffer();
    const regionalOccluderGpu = linePipeline.createSolidMesh(
      regionalPatch ? regionalPatch.occluderMesh : new SolidMeshBuilder().build()
    );
    if (regionalPatch) {
      regionalWireGpu.upload(regionalPatch.wireframeBatch, ctx.DYNAMIC_DRAW);
      regionalCraterGpu.upload(regionalPatch.craterRimBatch, ctx.DYNAMIC_DRAW);
      regionalDirty = false;
    } else {
      regionalDirty = true;
    }

    const emptySolid = new SolidMeshBuilder().build();
    const saturnVLineGpu = linePipeline.createLineBuffer();
    const saturnVOccluderGpu = linePipeline.createSolidMesh(emptySolid);
    const kscPadLineGpu = linePipeline.createLineBuffer();
    const kscCoastLineGpu = linePipeline.createLineBuffer();
    const kscPadOccluderGpu = linePipeline.createSolidMesh(emptySolid);
    const earthGridGpu = linePipeline.createLineBuffer();
    const earthOccluderGpu = linePipeline.createSolidMesh(emptySolid);
    const detachedSubAssemblies = new Map<SaturnVSubAssemblyId, DetachedCompanionGpu>();
    uploadedSvOccKey = "";
    kscPadDirty = true;
    earthShellDirty = true;

    return {
      linePipeline,
      bloomPipeline,
      lmLineGpu,
      lmOccluderGpu,
      worldOverlayGpu,
      plumeGpu,
      terrainContourGpu,
      terrainCraterGpu,
      terrainOccluderGpu,
      regionalWireGpu,
      regionalCraterGpu,
      regionalOccluderGpu,
      saturnVLineGpu,
      saturnVOccluderGpu,
      kscPadLineGpu,
      kscCoastLineGpu,
      kscPadOccluderGpu,
      earthGridGpu,
      earthOccluderGpu,
      detachedSubAssemblies,
    };
  };

  const disposeGpu = (): void => {
    if (!gpu) {
      return;
    }
    gpu.lmLineGpu.dispose();
    gpu.lmOccluderGpu.dispose();
    gpu.worldOverlayGpu.dispose();
    gpu.plumeGpu.dispose();
    gpu.terrainContourGpu.dispose();
    gpu.terrainCraterGpu.dispose();
    gpu.terrainOccluderGpu.dispose();
    gpu.regionalWireGpu.dispose();
    gpu.regionalCraterGpu.dispose();
    gpu.regionalOccluderGpu.dispose();
    gpu.saturnVLineGpu.dispose();
    gpu.saturnVOccluderGpu.dispose();
    gpu.kscPadLineGpu.dispose();
    gpu.kscCoastLineGpu.dispose();
    gpu.kscPadOccluderGpu.dispose();
    gpu.earthGridGpu.dispose();
    gpu.earthOccluderGpu.dispose();
    for (const comp of gpu.detachedSubAssemblies.values()) {
      comp.lineGpu.dispose();
      comp.occluderGpu.dispose();
    }
    gpu.detachedSubAssemblies.clear();
    gpu.bloomPipeline.dispose();
    gpu.linePipeline.dispose();
    gpu = null;
  };

  const syncTerrainToGpu = (): void => {
    if (!gl || !gpu || !terrainDirty || contextLost) {
      return;
    }
    gpu.terrainContourGpu.upload(terrainGeo.contourBatch, gl.STATIC_DRAW);
    gpu.terrainCraterGpu.upload(terrainGeo.craterLabelBatch, gl.STATIC_DRAW);
    gpu.terrainOccluderGpu.upload(terrainGeo.occluderMesh, gl.STATIC_DRAW);
    terrainDirty = false;
  };

  const syncRegionalToGpu = (refPosEnu: Vec3): void => {
    if (!gl || !gpu || contextLost) {
      return;
    }
    const nextKey = computeRegionalLunarPatchKey(refPosEnu, regionalPatch?.key ?? null);
    if (!regionalPatch || !regionalPatchKeysEqual(regionalPatch.key, nextKey)) {
      regionalPatch = buildRegionalLunarPatch(refPosEnu, terrainMeta, nextKey);
      regionalDirty = true;
    }
    if (regionalDirty && regionalPatch) {
      gpu.regionalWireGpu.upload(regionalPatch.wireframeBatch, gl.DYNAMIC_DRAW);
      gpu.regionalCraterGpu.upload(regionalPatch.craterRimBatch, gl.DYNAMIC_DRAW);
      gpu.regionalOccluderGpu.upload(regionalPatch.occluderMesh, gl.DYNAMIC_DRAW);
      regionalDirty = false;
    }
  };

  const syncLaunchEnvironmentToGpu = (refPosEnu: Vec3): void => {
    if (!gl || !gpu || contextLost) {
      return;
    }
    if (!kscPadGeo) {
      kscPadGeo = buildKscPadGeometry();
      kscPadDirty = true;
    }
    if (kscPadDirty) {
      gpu.kscPadLineGpu.upload(kscPadGeo.padBatch, gl.STATIC_DRAW);
      gpu.kscCoastLineGpu.upload(kscPadGeo.coastAndCorridorBatch, gl.STATIC_DRAW);
      gpu.kscPadOccluderGpu.upload(kscPadGeo.occluderMesh, gl.STATIC_DRAW);
      kscPadDirty = false;
    }
    const nextEarthKey = computeEarthOrbitalShellKey(refPosEnu, earthShell?.key ?? null);
    if (!earthShell || !earthOrbitalShellKeysEqual(earthShell.key, nextEarthKey)) {
      earthShell = buildEarthOrbitalShell(refPosEnu, nextEarthKey);
      earthShellDirty = true;
    }
    if (earthShellDirty && earthShell) {
      gpu.earthGridGpu.upload(earthShell.gridBatch, gl.DYNAMIC_DRAW);
      gpu.earthOccluderGpu.upload(earthShell.occluderMesh, gl.DYNAMIC_DRAW);
      earthShellDirty = false;
    }
  };

  const getOrCreateDetachedCompanionGpu = (
    part: SaturnVSubAssemblyId
  ): DetachedCompanionGpu | null => {
    if (!gl || !gpu || contextLost) {
      return null;
    }
    const existing = gpu.detachedSubAssemblies.get(part);
    if (existing) {
      return existing;
    }
    const built = buildDetachedSubAssemblyGeometry(part);
    const lineGpu = gpu.linePipeline.createLineBuffer();
    lineGpu.upload(built.wireframe, gl.STATIC_DRAW);
    const occluderGpu = gpu.linePipeline.createSolidMesh(built.occluder);
    const entry: DetachedCompanionGpu = { lineGpu, occluderGpu };
    gpu.detachedSubAssemblies.set(part, entry);
    return entry;
  };

  if (gl) {
    gpu = initGpu(gl);
  }

  const handleContextLost = (event: Event): void => {
    event.preventDefault();
    contextLost = true;
    gpu = null;
  };

  const handleContextRestored = (): void => {
    if (disposed || !gl) {
      return;
    }
    contextLost = false;
    terrainDirty = true;
    regionalDirty = true;
    kscPadDirty = true;
    earthShellDirty = true;
    gpu = initGpu(gl);
  };

  canvas.addEventListener("webglcontextlost", handleContextLost);
  canvas.addEventListener("webglcontextrestored", handleContextRestored);

  const resize = (width: number, height: number, nextDpr: number): void => {
    const safeW = Number.isFinite(width) && width > 0 ? width : cssWidth;
    const safeH = Number.isFinite(height) && height > 0 ? height : cssHeight;
    cssWidth = Math.max(1, Math.floor(safeW));
    cssHeight = Math.max(1, Math.floor(safeH));
    dpr = Math.max(1, Math.min(3, Number.isFinite(nextDpr) ? nextDpr : 1));
    fbWidth = Math.max(1, Math.round(cssWidth * dpr));
    fbHeight = Math.max(1, Math.round(cssHeight * dpr));

    if (canvas.width !== fbWidth || canvas.height !== fbHeight) {
      canvas.width = fbWidth;
      canvas.height = fbHeight;
    }
    if (gpu && !contextLost) {
      gpu.bloomPipeline.resize(fbWidth, fbHeight);
    }
  };

  const updateSnapshot = (nextSnapshot: ObservatorySnapshot): void => {
    snapshot = nextSnapshot;
  };

  const setTerrainMeta = (meta: TerrainPatchMeta): void => {
    if (hasExplicitTerrain && meta === terrainMeta) {
      return;
    }
    terrainMeta = meta;
    hasExplicitTerrain = true;
    camera.setTerrainMeta(meta);
    terrainGeo = buildTerrainPatchGeometry(meta);
    terrainDirty = true;
    regionalPatch = null;
    regionalDirty = true;
  };

  const setCameraMode = (mode: CameraMode): void => {
    camera.setMode(mode);
  };

  const orbitCamera = (deltaAzimuthRad: number, deltaElevationRad: number): void => {
    camera.orbit(deltaAzimuthRad, deltaElevationRad);
  };

  const zoomCamera = (factor: number): void => {
    camera.zoom(factor);
  };

  const setOverlays = (flags: Partial<RenderOverlayFlags>): void => {
    overlays = { ...overlays, ...flags };
  };

  const getCameraState = (): CameraState => camera.getCameraState();

  const renderLaunchFrame = (
    ctx: WebGL2RenderingContext,
    res: GpuResources,
    snap: ObservatorySnapshot,
    cam: CameraState,
    nowMs: number
  ): void => {
    const refPosEnu = snap.vehicle.positionEnuM;
    syncLaunchEnvironmentToGpu(refPosEnu);

    const vehicleAtt: Quat = snap.vehicle.attitude;
    // Shift Saturn V structural origin by CG offset so rotation pivots cleanly about live CG!
    const svOriginEnu: Vec3 = lmStructuralOriginEnu(
      snap.vehicle.positionEnuM,
      vehicleAtt,
      snap.vehicle.mass.cgBodyM
    );
    mat4ModelBodyToCamRel(svOriginEnu, vehicleAtt, cam.positionEnuM, lmModelMat);
    mat4Multiply(viewProjMat, lmModelMat, lmMvpMat);

    if (kscPadGeo) {
      mat4CameraRelativeTranslation(kscPadGeo.originEnuM, cam.positionEnuM, kscModelMat);
      mat4Multiply(viewProjMat, kscModelMat, kscMvpMat);
    }
    if (earthShell) {
      mat4CameraRelativeTranslation(earthShell.originEnuM, cam.positionEnuM, earthModelMat);
      mat4Multiply(viewProjMat, earthModelMat, earthMvpMat);
    }

    // Rebuild per-frame articulated Saturn V wireframe & update solid occluder on stage events
    const svState = snap.launch
      ? saturnVStateFromLaunchTelemetry(snap.launch)
      : createDefaultSaturnVGeometryState();
    saturnVBatch.reset();
    buildSaturnVWireframe(saturnVBatch, svState);
    res.saturnVLineGpu.upload(saturnVBatch, ctx.DYNAMIC_DRAW);

    const nextOccKey = saturnVAttachmentKey(svState);
    if (nextOccKey !== uploadedSvOccKey) {
      res.saturnVOccluderGpu.upload(buildSaturnVOccluderMesh(svState), ctx.DYNAMIC_DRAW);
      uploadedSvOccKey = nextOccKey;
    }

    // Prepare receding detached spent-stage companion bodies (S-IC, Interstage, S-II, LES)
    const companionDrawList: CompanionDrawItem[] = [];
    if (snap.companionBodies && snap.companionBodies.length > 0) {
      for (const comp of snap.companionBodies) {
        if (comp.docked) {
          continue;
        }
        const part = classifyCompanionSubAssembly(comp);
        if (!part) {
          continue;
        }
        const compGpu = getOrCreateDetachedCompanionGpu(part);
        if (!compGpu) {
          continue;
        }
        mat4ModelBodyToCamRel(comp.positionM, comp.attitude, cam.positionEnuM, compModelMat);
        const compMvp = mat4Multiply(viewProjMat, compModelMat);
        companionDrawList.push({ gpu: compGpu, mvp: compMvp });
      }
    }

    // Rebuild dynamic launch overlays (Earth limb, atmo arcs, plumes, Max-Q cone, vectors, ribbon)
    worldOverlayBatch.reset();
    plumeBatch.reset();
    buildDynamicOverlays(
      worldOverlayBatch,
      plumeBatch,
      snap,
      cam.positionEnuM,
      cam.mode,
      overlays,
      terrainMeta,
      nowMs
    );
    res.worldOverlayGpu.upload(worldOverlayBatch, ctx.DYNAMIC_DRAW);
    res.plumeGpu.upload(plumeBatch, ctx.DYNAMIC_DRAW);

    const isCockpit = cam.mode === "COCKPIT_LPD";
    const { linePipeline, bloomPipeline } = res;

    // =========================================================================
    // MAIN FRAMEBUFFER RENDER (LAUNCH_TLI)
    // =========================================================================
    ctx.bindFramebuffer(ctx.FRAMEBUFFER, null);
    ctx.viewport(0, 0, fbWidth, fbHeight);
    ctx.colorMask(true, true, true, true);
    ctx.depthMask(true);
    ctx.clearColor(PALETTE.voidBg[0], PALETTE.voidBg[1], PALETTE.voidBg[2], 1.0);
    ctx.clearDepth(1.0);
    ctx.clear(ctx.COLOR_BUFFER_BIT | ctx.DEPTH_BUFFER_BIT);

    // Deep-space starfield backdrop (drawn BEFORE Pass 1 so curved Earth occludes stars!)
    if (overlays.starfield) {
      ctx.disable(ctx.DEPTH_TEST);
      ctx.depthMask(false);
      ctx.enable(ctx.BLEND);
      ctx.blendFunc(ctx.SRC_ALPHA, ctx.ONE);
      linePipeline.drawStarfield(viewProjMat, dpr);
    }

    // PASS 1: Solid Matte-Void Depth Occluders (Curved Earth + KSC LC-39A + Saturn V + Spent Stages)
    ctx.enable(ctx.DEPTH_TEST);
    ctx.depthFunc(ctx.LEQUAL);
    ctx.depthMask(true);
    ctx.disable(ctx.BLEND);
    ctx.disable(ctx.CULL_FACE);
    ctx.enable(ctx.POLYGON_OFFSET_FILL);
    ctx.polygonOffset(1.4, 2.0);

    if (earthShell) {
      linePipeline.drawSolidOccluder(res.earthOccluderGpu, earthMvpMat, PALETTE.voidBg);
    }
    if (kscPadGeo) {
      linePipeline.drawSolidOccluder(res.kscPadOccluderGpu, kscMvpMat, PALETTE.voidBg);
    }
    if (!isCockpit) {
      linePipeline.drawSolidOccluder(res.saturnVOccluderGpu, lmMvpMat, PALETTE.voidBg);
    }
    for (const item of companionDrawList) {
      linePipeline.drawSolidOccluder(item.gpu.occluderGpu, item.mvp, PALETTE.voidBg);
    }
    ctx.disable(ctx.POLYGON_OFFSET_FILL);

    // PASS 2: Chimera X-Ray Back-Edges (DEPTH_TEST = GREATER, subtle muted slate)
    ctx.enable(ctx.DEPTH_TEST);
    ctx.depthFunc(ctx.GREATER);
    ctx.depthMask(false);
    ctx.enable(ctx.BLEND);
    ctx.blendFunc(ctx.SRC_ALPHA, ctx.ONE_MINUS_SRC_ALPHA);

    if (kscPadGeo) {
      linePipeline.drawLines(res.kscPadLineGpu, {
        mvp: kscMvpMat,
        widthPxRes: fbWidth,
        heightPxRes: fbHeight,
        dpr,
        widthScale: 0.78,
        distanceTaper: 0.00008,
        alphaScale: 0.1,
        colorOverride: [PALETTE.terrainXray[0], PALETTE.terrainXray[1], PALETTE.terrainXray[2]],
        colorOverrideMix: 0.82,
      });
    }
    if (!isCockpit) {
      linePipeline.drawLines(res.saturnVLineGpu, {
        mvp: lmMvpMat,
        widthPxRes: fbWidth,
        heightPxRes: fbHeight,
        dpr,
        widthScale: 0.84,
        distanceTaper: 0.00004,
        alphaScale: 0.14,
        colorOverride: [PALETTE.svXray[0], PALETTE.svXray[1], PALETTE.svXray[2]],
        colorOverrideMix: 0.78,
      });
    }
    for (const item of companionDrawList) {
      linePipeline.drawLines(item.gpu.lineGpu, {
        mvp: item.mvp,
        widthPxRes: fbWidth,
        heightPxRes: fbHeight,
        dpr,
        widthScale: 0.8,
        distanceTaper: 0.00004,
        alphaScale: 0.12,
        colorOverride: [PALETTE.svXray[0], PALETTE.svXray[1], PALETTE.svXray[2]],
        colorOverrideMix: 0.78,
      });
    }

    // PASS 3: Front Primary Crisp Edges (DEPTH_TEST = LEQUAL, high contrast)
    ctx.depthFunc(ctx.LEQUAL);
    ctx.depthMask(false);
    ctx.blendFunc(ctx.SRC_ALPHA, ctx.ONE_MINUS_SRC_ALPHA);

    if (overlays.terrainContours) {
      if (earthShell) {
        linePipeline.drawLines(res.earthGridGpu, {
          mvp: earthMvpMat,
          widthPxRes: fbWidth,
          heightPxRes: fbHeight,
          dpr,
          distanceTaper: 0.000002,
        });
      }
      if (kscPadGeo) {
        linePipeline.drawLines(res.kscCoastLineGpu, {
          mvp: kscMvpMat,
          widthPxRes: fbWidth,
          heightPxRes: fbHeight,
          dpr,
          distanceTaper: 0.000003,
        });
      }
    }

    if (kscPadGeo) {
      linePipeline.drawLines(res.kscPadLineGpu, {
        mvp: kscMvpMat,
        widthPxRes: fbWidth,
        heightPxRes: fbHeight,
        dpr,
        distanceTaper: 0.00004,
      });
    }

    linePipeline.drawLines(res.worldOverlayGpu, {
      mvp: viewProjMat,
      widthPxRes: fbWidth,
      heightPxRes: fbHeight,
      dpr,
      distanceTaper: 0.000006,
    });

    linePipeline.drawLines(res.saturnVLineGpu, {
      mvp: lmMvpMat,
      widthPxRes: fbWidth,
      heightPxRes: fbHeight,
      dpr,
      distanceTaper: 0.00003,
    });

    for (const item of companionDrawList) {
      linePipeline.drawLines(item.gpu.lineGpu, {
        mvp: item.mvp,
        widthPxRes: fbWidth,
        heightPxRes: fbHeight,
        dpr,
        distanceTaper: 0.00003,
      });
    }

    // Additive pass for ambient-pressure expanding F-1/J-2 plumes + Max-Q Mach shock cones
    if (res.plumeGpu.segmentCount > 0) {
      ctx.blendFunc(ctx.SRC_ALPHA, ctx.ONE);
      linePipeline.drawLines(res.plumeGpu, {
        mvp: viewProjMat,
        widthPxRes: fbWidth,
        heightPxRes: fbHeight,
        dpr,
        distanceTaper: 0.000015,
      });
    }

    // PASS 4: Multi-Pass Half-Resolution Additive HDR Bloom
    if (overlays.bloomGlow && bloomPipeline.beginExtraction()) {
      const bw = bloomPipeline.bloomWidth;
      const bh = bloomPipeline.bloomHeight;
      const bloomDpr = Math.max(1, dpr * 0.5);

      ctx.enable(ctx.DEPTH_TEST);
      ctx.depthFunc(ctx.LEQUAL);
      ctx.depthMask(true);
      ctx.colorMask(false, false, false, false);
      ctx.disable(ctx.BLEND);
      ctx.enable(ctx.POLYGON_OFFSET_FILL);
      ctx.polygonOffset(1.4, 2.0);
      if (earthShell) {
        linePipeline.drawSolidOccluder(res.earthOccluderGpu, earthMvpMat, PALETTE.voidBg);
      }
      if (kscPadGeo) {
        linePipeline.drawSolidOccluder(res.kscPadOccluderGpu, kscMvpMat, PALETTE.voidBg);
      }
      if (!isCockpit) {
        linePipeline.drawSolidOccluder(res.saturnVOccluderGpu, lmMvpMat, PALETTE.voidBg);
      }
      for (const item of companionDrawList) {
        linePipeline.drawSolidOccluder(item.gpu.occluderGpu, item.mvp, PALETTE.voidBg);
      }
      ctx.disable(ctx.POLYGON_OFFSET_FILL);

      ctx.colorMask(true, true, true, true);
      ctx.depthMask(false);
      ctx.enable(ctx.BLEND);
      ctx.blendFunc(ctx.ONE, ctx.ONE);

      if (overlays.terrainContours && kscPadGeo) {
        linePipeline.drawLines(res.kscCoastLineGpu, {
          mvp: kscMvpMat,
          widthPxRes: bw,
          heightPxRes: bh,
          dpr: bloomDpr,
          bloomOnly: true,
        });
      }
      if (kscPadGeo) {
        linePipeline.drawLines(res.kscPadLineGpu, {
          mvp: kscMvpMat,
          widthPxRes: bw,
          heightPxRes: bh,
          dpr: bloomDpr,
          bloomOnly: true,
        });
      }
      linePipeline.drawLines(res.worldOverlayGpu, {
        mvp: viewProjMat,
        widthPxRes: bw,
        heightPxRes: bh,
        dpr: bloomDpr,
        bloomOnly: true,
      });
      linePipeline.drawLines(res.saturnVLineGpu, {
        mvp: lmMvpMat,
        widthPxRes: bw,
        heightPxRes: bh,
        dpr: bloomDpr,
        bloomOnly: true,
      });
      for (const item of companionDrawList) {
        linePipeline.drawLines(item.gpu.lineGpu, {
          mvp: item.mvp,
          widthPxRes: bw,
          heightPxRes: bh,
          dpr: bloomDpr,
          bloomOnly: true,
        });
      }
      if (res.plumeGpu.segmentCount > 0) {
        linePipeline.drawLines(res.plumeGpu, {
          mvp: viewProjMat,
          widthPxRes: bw,
          heightPxRes: bh,
          dpr: bloomDpr,
          bloomOnly: true,
        });
      }

      bloomPipeline.blurAndComposite(fbWidth, fbHeight, 0.95);
    }

    ctx.depthMask(true);
    ctx.disable(ctx.BLEND);
  };

  const render = (nowMs: number): void => {
    if (disposed) {
      return;
    }

    const dtSec =
      lastRenderMs === null
        ? 1 / 60
        : Math.min(0.1, Math.max(0.001, (nowMs - lastRenderMs) * 0.001));
    lastRenderMs = nowMs;

    camera.update(snapshot, dtSec);

    if (!gl || !gpu || contextLost || gl.isContextLost()) {
      return;
    }

    const cam = camera.getCameraState();
    const upEnu = camera.getViewUpEnu();
    const [near, far] = camera.computeNearFar();

    // Build exact camera-relative view & projection matrices (eye at [0, 0, 0])
    const targetRel = worldToCameraRelative(cam.targetEnuM, cam.positionEnuM);
    mat4LookAtCameraRelative(targetRel, upEnu, viewMat);
    mat4Perspective(cam.fovDeg * DEG_TO_RAD, fbWidth / fbHeight, near, far, projMat);
    mat4Multiply(projMat, viewMat, viewProjMat);

    // Dispatch cleanly to Saturn V Launch stage renderer without touching Powered Descent
    if (snapshot && isLaunchStageSnapshot(snapshot)) {
      renderLaunchFrame(gl, gpu, snapshot, cam, nowMs);
      return;
    }

    const refPosEnu: Vec3 = snapshot ? snapshot.vehicle.positionEnuM : [0, 0, 12];
    syncTerrainToGpu();
    syncRegionalToGpu(refPosEnu);

    // Camera-relative model matrices computed in float64 before float32 narrowing
    const vehicleAtt: Quat = snapshot ? snapshot.vehicle.attitude : IDENTITY_QUAT;
    const lmOriginEnu: Vec3 = snapshot
      ? lmStructuralOriginEnu(
          snapshot.vehicle.positionEnuM,
          vehicleAtt,
          snapshot.vehicle.mass.cgBodyM
        )
      : [0, 0, 12];
    mat4ModelBodyToCamRel(lmOriginEnu, vehicleAtt, cam.positionEnuM, lmModelMat);
    mat4Multiply(viewProjMat, lmModelMat, lmMvpMat);

    mat4CameraRelativeTranslation(terrainGeo.originEnuM, cam.positionEnuM, terrainModelMat);
    mat4Multiply(viewProjMat, terrainModelMat, terrainMvpMat);

    if (regionalPatch) {
      mat4CameraRelativeTranslation(regionalPatch.originEnuM, cam.positionEnuM, regionalModelMat);
      mat4Multiply(viewProjMat, regionalModelMat, regionalMvpMat);
    }

    // Rebuild per-frame articulated LM wireframe & camera-relative overlays
    const lmState: LmGeometryState = snapshot
      ? {
          dps: snapshot.vehicle.dps,
          propellant: snapshot.vehicle.propellant,
          legs: snapshot.vehicle.legs,
          rcsJets: snapshot.vehicle.rcsJets,
          radarAntennaPosition: snapshot.vehicle.radar.antennaPosition,
          showContactProbes: overlays.contactProbes,
        }
      : {
          ...createDefaultLmGeometryState(),
          showContactProbes: overlays.contactProbes,
        };

    lmBatch.reset();
    buildLmWireframe(lmBatch, lmState);
    gpu.lmLineGpu.upload(lmBatch, gl.DYNAMIC_DRAW);

    worldOverlayBatch.reset();
    plumeBatch.reset();
    if (snapshot) {
      buildDynamicOverlays(
        worldOverlayBatch,
        plumeBatch,
        snapshot,
        cam.positionEnuM,
        cam.mode,
        overlays,
        terrainMeta,
        nowMs
      );
    }
    gpu.worldOverlayGpu.upload(worldOverlayBatch, gl.DYNAMIC_DRAW);
    gpu.plumeGpu.upload(plumeBatch, gl.DYNAMIC_DRAW);

    const isCockpit = cam.mode === "COCKPIT_LPD";
    const { linePipeline, bloomPipeline } = gpu;

    // =========================================================================
    // MAIN FRAMEBUFFER RENDER
    // =========================================================================
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.viewport(0, 0, fbWidth, fbHeight);
    gl.colorMask(true, true, true, true);
    gl.depthMask(true);
    gl.clearColor(PALETTE.voidBg[0], PALETTE.voidBg[1], PALETTE.voidBg[2], 1.0);
    gl.clearDepth(1.0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

    // -------------------------------------------------------------------------
    // DEEP-SPACE STARFIELD BACKDROP (drawn BEFORE Pass 1 with DEPTH_TEST off so
    // opaque matte-void terrain & LM occluders mask stars cleanly at all ranges)
    // -------------------------------------------------------------------------
    if (overlays.starfield) {
      gl.disable(gl.DEPTH_TEST);
      gl.depthMask(false);
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE);
      linePipeline.drawStarfield(viewProjMat, dpr);
    }

    // -------------------------------------------------------------------------
    // PASS 1: Solid Matte-Void Depth Occluders (Regional Moon + Tranquility + LM)
    // Keep both regional & local lunar occluders active even when contour lines
    // are toggled off so the Moon never turns transparent and stars never leak.
    // -------------------------------------------------------------------------
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);
    gl.depthMask(true);
    gl.disable(gl.BLEND);
    gl.disable(gl.CULL_FACE);
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(1.4, 2.0);

    if (regionalPatch) {
      linePipeline.drawSolidOccluder(gpu.regionalOccluderGpu, regionalMvpMat, PALETTE.voidBg);
    }
    linePipeline.drawSolidOccluder(gpu.terrainOccluderGpu, terrainMvpMat, PALETTE.voidBg);
    // Skip LM solid cabin occluder in COCKPIT_LPD so Commander sees cleanly out the window
    if (!isCockpit) {
      linePipeline.drawSolidOccluder(gpu.lmOccluderGpu, lmMvpMat, PALETTE.voidBg);
    }
    gl.disable(gl.POLYGON_OFFSET_FILL);

    // -------------------------------------------------------------------------
    // PASS 2: Chimera X-Ray Back-Edges (DEPTH_TEST = GREATER, muted slate)
    // -------------------------------------------------------------------------
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.GREATER);
    gl.depthMask(false);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);

    if (overlays.terrainContours) {
      linePipeline.drawLines(gpu.terrainContourGpu, {
        mvp: terrainMvpMat,
        widthPxRes: fbWidth,
        heightPxRes: fbHeight,
        dpr,
        widthScale: 0.78,
        distanceTaper: 0.00025,
        alphaScale: 0.1,
        colorOverride: [PALETTE.terrainXray[0], PALETTE.terrainXray[1], PALETTE.terrainXray[2]],
        colorOverrideMix: 0.85,
      });
    }

    if (!isCockpit) {
      linePipeline.drawLines(gpu.lmLineGpu, {
        mvp: lmMvpMat,
        widthPxRes: fbWidth,
        heightPxRes: fbHeight,
        dpr,
        widthScale: 0.84,
        distanceTaper: 0.0001,
        alphaScale: 0.15,
        colorOverride: [PALETTE.lmXray[0], PALETTE.lmXray[1], PALETTE.lmXray[2]],
        colorOverrideMix: 0.78,
      });
    }

    // -------------------------------------------------------------------------
    // PASS 3: Front Primary Crisp Edges (DEPTH_TEST = LEQUAL, high contrast)
    // -------------------------------------------------------------------------
    gl.depthFunc(gl.LEQUAL);
    gl.depthMask(false);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);

    if (overlays.terrainContours) {
      if (regionalPatch) {
        linePipeline.drawLines(gpu.regionalWireGpu, {
          mvp: regionalMvpMat,
          widthPxRes: fbWidth,
          heightPxRes: fbHeight,
          dpr,
          distanceTaper: 0.000018,
        });
        linePipeline.drawLines(gpu.regionalCraterGpu, {
          mvp: regionalMvpMat,
          widthPxRes: fbWidth,
          heightPxRes: fbHeight,
          dpr,
          distanceTaper: 0.000015,
        });
      }
      linePipeline.drawLines(gpu.terrainContourGpu, {
        mvp: terrainMvpMat,
        widthPxRes: fbWidth,
        heightPxRes: fbHeight,
        dpr,
        distanceTaper: 0.00022,
      });
    }

    if (overlays.craterLabels) {
      linePipeline.drawLines(gpu.terrainCraterGpu, {
        mvp: terrainMvpMat,
        widthPxRes: fbWidth,
        heightPxRes: fbHeight,
        dpr,
        distanceTaper: 0.00018,
      });
    }

    linePipeline.drawLines(gpu.worldOverlayGpu, {
      mvp: viewProjMat,
      widthPxRes: fbWidth,
      heightPxRes: fbHeight,
      dpr,
      distanceTaper: 0.00008,
    });

    linePipeline.drawLines(gpu.lmLineGpu, {
      mvp: lmMvpMat,
      widthPxRes: fbWidth,
      heightPxRes: fbHeight,
      dpr,
      distanceTaper: 0.00008,
    });

    // Additive pass for hot DPS exhaust & 16 RCS jet plumes
    if (gpu.plumeGpu.segmentCount > 0) {
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE);
      linePipeline.drawLines(gpu.plumeGpu, {
        mvp: viewProjMat,
        widthPxRes: fbWidth,
        heightPxRes: fbHeight,
        dpr,
        distanceTaper: 0.00005,
      });
    }

    // -------------------------------------------------------------------------
    // PASS 4: Multi-Pass Half-Resolution Additive HDR Bloom
    // -------------------------------------------------------------------------
    if (overlays.bloomGlow && bloomPipeline.beginExtraction()) {
      const bw = bloomPipeline.bloomWidth;
      const bh = bloomPipeline.bloomHeight;
      const bloomDpr = Math.max(1, dpr * 0.5);

      // Depth-only occluder pre-pass inside half-res bloom target
      // Keep both regional & local lunar occluders active even when contour lines are off.
      gl.enable(gl.DEPTH_TEST);
      gl.depthFunc(gl.LEQUAL);
      gl.depthMask(true);
      gl.colorMask(false, false, false, false);
      gl.disable(gl.BLEND);
      gl.enable(gl.POLYGON_OFFSET_FILL);
      gl.polygonOffset(1.4, 2.0);
      if (regionalPatch) {
        linePipeline.drawSolidOccluder(gpu.regionalOccluderGpu, regionalMvpMat, PALETTE.voidBg);
      }
      linePipeline.drawSolidOccluder(gpu.terrainOccluderGpu, terrainMvpMat, PALETTE.voidBg);
      if (!isCockpit) {
        linePipeline.drawSolidOccluder(gpu.lmOccluderGpu, lmMvpMat, PALETTE.voidBg);
      }
      gl.disable(gl.POLYGON_OFFSET_FILL);

      // Emissive extraction (`bloomOnly = true`, additive into fboA)
      gl.colorMask(true, true, true, true);
      gl.depthMask(false);
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.ONE, gl.ONE);

      if (overlays.terrainContours) {
        if (regionalPatch) {
          linePipeline.drawLines(gpu.regionalCraterGpu, {
            mvp: regionalMvpMat,
            widthPxRes: bw,
            heightPxRes: bh,
            dpr: bloomDpr,
            bloomOnly: true,
          });
        }
        linePipeline.drawLines(gpu.terrainContourGpu, {
          mvp: terrainMvpMat,
          widthPxRes: bw,
          heightPxRes: bh,
          dpr: bloomDpr,
          bloomOnly: true,
        });
      }
      if (overlays.craterLabels) {
        linePipeline.drawLines(gpu.terrainCraterGpu, {
          mvp: terrainMvpMat,
          widthPxRes: bw,
          heightPxRes: bh,
          dpr: bloomDpr,
          bloomOnly: true,
        });
      }
      linePipeline.drawLines(gpu.worldOverlayGpu, {
        mvp: viewProjMat,
        widthPxRes: bw,
        heightPxRes: bh,
        dpr: bloomDpr,
        bloomOnly: true,
      });
      linePipeline.drawLines(gpu.lmLineGpu, {
        mvp: lmMvpMat,
        widthPxRes: bw,
        heightPxRes: bh,
        dpr: bloomDpr,
        bloomOnly: true,
      });
      if (gpu.plumeGpu.segmentCount > 0) {
        linePipeline.drawLines(gpu.plumeGpu, {
          mvp: viewProjMat,
          widthPxRes: bw,
          heightPxRes: bh,
          dpr: bloomDpr,
          bloomOnly: true,
        });
      }

      // Separable Gaussian blur + additive composite onto default framebuffer
      bloomPipeline.blurAndComposite(fbWidth, fbHeight, 0.9);
    }

    gl.depthMask(true);
    gl.disable(gl.BLEND);
  };

  const dispose = (): void => {
    if (disposed) {
      return;
    }
    disposed = true;
    canvas.removeEventListener("webglcontextlost", handleContextLost);
    canvas.removeEventListener("webglcontextrestored", handleContextRestored);
    disposeGpu();
  };

  return {
    resize,
    updateSnapshot,
    setTerrainMeta,
    setCameraMode,
    orbitCamera,
    zoomCamera,
    setOverlays,
    getCameraState,
    render,
    dispose,
  };
}
