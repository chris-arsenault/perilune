/**
 * Perilune WebGL2 Super-HD Vector Wireframe Renderer ("Chimera" style).
 *
 * Implements `VectorRendererHandle` from `../contracts` with zero React
 * dependencies as a single, stage-agnostic 4-pass WebGL2 pipeline delegating
 * per-stage geometry and GPU buffers to the active `SceneDriver`:
 *   - Clear & deep-space inertial starfield backdrop
 *   - Pass 1: Solid matte-void hidden-line depth occluders
 *   - Pass 2: Chimera X-Ray back-edge lines (`DEPTH_TEST = GREATER`)
 *   - Pass 3: Front primary crisp wireframe lines + additive plumes
 *   - Pass 4: Half-resolution separable Gaussian additive HDR bloom
 *   - Graceful WebGL2 context loss/restoration and complete GPU cleanup
 */

import {
  DEG_TO_RAD,
  TRANQUILITY_TERRAIN_META,
  createDefaultGraphicsSettings,
  type CameraMode,
  type CameraState,
  type GraphicsSettings,
  type MapFocusTarget,
  type ObservatorySnapshot,
  type RenderOverlayFlags,
  type TerrainPatchMeta,
  type VectorRendererHandle,
  type ViewportSafeArea,
} from "../contracts";
import { AtmospherePipeline } from "./atmospherePipeline";
import { BloomPipeline, type HdrFilmicCompositeOptions } from "../vector-engine";
import { CameraController } from "./camera";
import { createDefaultOverlayFlags } from "./dynamicOverlay";
import {
  LinePipeline,
  type LineDrawOptions,
  type SilhouetteDrawOptions,
  type SolidSurfaceDrawOptions,
} from "./linePipeline";
import { mat4LookAtCameraRelative, mat4Multiply, mat4Perspective, type Vec3Mut } from "./math";
import { PALETTE, RIM_RGB, SILHOUETTE_RGBA } from "./palette";
import {
  SURFACE_MATERIAL_KIND,
  SceneDrawLists,
  createSceneDriver,
  resolveSceneDriverStageId,
  type SceneContext,
  type SceneDriver,
} from "./scenes";
import { VolumetricPipeline } from "./volumetricPipeline";

interface SharedGpuResources {
  readonly linePipeline: LinePipeline;
  readonly atmospherePipeline: AtmospherePipeline;
  readonly volumetricPipeline: VolumetricPipeline;
  readonly bloomPipeline: BloomPipeline;
  readonly sceneCtx: SceneContext;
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
  let graphics: GraphicsSettings = createDefaultGraphicsSettings();
  let snapshot: ObservatorySnapshot | null = null;
  let terrainMeta: TerrainPatchMeta = TRANQUILITY_TERRAIN_META;
  let hasExplicitTerrain = false;

  // Pre-allocated camera matrices, target displacement, draw lists & draw options
  // (zero per-frame heap allocations in the 4-pass render loop).
  const viewMat = new Float32Array(16);
  const projMat = new Float32Array(16);
  const viewProjMat = new Float32Array(16);
  const targetRel: Vec3Mut = [0, 0, 0];
  const drawLists = new SceneDrawLists();
  drawLists.prewarm();
  const drawOpts: LineDrawOptions = {
    mvp: viewProjMat,
    widthPxRes: 1,
    heightPxRes: 1,
    dpr: 1,
  };
  const surfaceDrawOpts: SolidSurfaceDrawOptions = {
    mvp: viewProjMat,
    modelMat: viewProjMat,
    baseColor: PALETTE.voidBg,
    surfaceKind: SURFACE_MATERIAL_KIND.VOID_FLAT,
    rimColor: RIM_RGB.vehicle,
    rimIntensity: 0,
    lighting: drawLists.lighting,
    graphics,
    terrainOriginEnu: [0, 0, 0],
  };
  const silhouetteDrawOpts: SilhouetteDrawOptions = {
    mvp: viewProjMat,
    modelMat: viewProjMat,
    widthPxRes: 1,
    heightPxRes: 1,
    dpr: 1,
    color: SILHOUETTE_RGBA.vehicle,
    widthPx: 1.25,
    distanceTaper: 0.00004,
  };
  const hdrCompositeOpts: HdrFilmicCompositeOptions = {
    bloomEnabled: true,
    bloomIntensity: 0.9,
    anamorphicIntensity: 0,
    aerialHazeIntensity: 0,
    aerialColorR: 0.045,
    aerialColorG: 0.145,
    aerialColorB: 0.31,
  };

  let cssWidth = Math.max(1, Math.floor(canvas.clientWidth || canvas.width || 1));
  let cssHeight = Math.max(1, Math.floor(canvas.clientHeight || canvas.height || 1));
  camera.setViewportGeometry(cssWidth / cssHeight);
  let dpr = 1;
  let fbWidth = Math.max(1, Math.round(cssWidth * dpr));
  let fbHeight = Math.max(1, Math.round(cssHeight * dpr));
  if (canvas.width !== fbWidth || canvas.height !== fbHeight) {
    canvas.width = fbWidth;
    canvas.height = fbHeight;
  }

  let lastRenderMs: number | null = null;
  let currentFarPlaneM = 1_000_000;
  let disposed = false;
  let contextLost = false;

  const gl = canvas.getContext("webgl2", {
    antialias: true,
    alpha: false,
    depth: true,
    stencil: false,
    powerPreference: "high-performance",
    preserveDrawingBuffer: false,
  });

  let sharedGpu: SharedGpuResources | null = null;
  let activeScene: SceneDriver | null = null;

  const initSharedGpu = (ctx: WebGL2RenderingContext): SharedGpuResources => {
    const linePipeline = new LinePipeline(ctx);
    const atmospherePipeline = new AtmospherePipeline(ctx);
    const volumetricPipeline = new VolumetricPipeline(ctx);
    const bloomPipeline = new BloomPipeline(ctx);
    atmospherePipeline.resize(fbWidth, fbHeight);
    volumetricPipeline.resize(fbWidth, fbHeight);
    bloomPipeline.resize(fbWidth, fbHeight);
    return {
      linePipeline,
      atmospherePipeline,
      volumetricPipeline,
      bloomPipeline,
      sceneCtx: { gl: ctx, linePipeline },
    };
  };

  const disposeAllGpu = (): void => {
    drawLists.clearRefs();
    if (activeScene) {
      activeScene.dispose();
      activeScene = null;
    }
    if (sharedGpu) {
      sharedGpu.bloomPipeline.dispose();
      sharedGpu.volumetricPipeline.dispose();
      sharedGpu.atmospherePipeline.dispose();
      sharedGpu.linePipeline.dispose();
      sharedGpu = null;
    }
  };

  if (gl) {
    sharedGpu = initSharedGpu(gl);
  }

  const handleContextLost = (event: Event): void => {
    event.preventDefault();
    contextLost = true;
    drawLists.clearRefs();
    activeScene?.onContextLost();
    sharedGpu = null;
  };

  const handleContextRestored = (): void => {
    if (disposed || !gl) {
      return;
    }
    contextLost = false;
    sharedGpu = initSharedGpu(gl);
    if (activeScene) {
      if (hasExplicitTerrain) {
        activeScene.setTerrainMeta?.(terrainMeta);
      }
      activeScene.initGpu(sharedGpu.sceneCtx);
    }
  };

  canvas.addEventListener("webglcontextlost", handleContextLost);
  canvas.addEventListener("webglcontextrestored", handleContextRestored);

  const ensureActiveScene = (res: SharedGpuResources): SceneDriver => {
    const nextStageId = resolveSceneDriverStageId(snapshot);
    if (activeScene && activeScene.stageId === nextStageId) {
      return activeScene;
    }
    if (activeScene) {
      activeScene.dispose();
      drawLists.clearRefs();
    }
    const nextScene = createSceneDriver(nextStageId);
    // Always seed Tranquility Base terrain when entering POWERED_DESCENT or LUNAR_ASCENT_RENDEZVOUS
    // (including seamless continuous-mission handoffs where `setTerrainMeta` was not called at boot).
    if (
      hasExplicitTerrain ||
      nextStageId === "POWERED_DESCENT" ||
      nextStageId === "LUNAR_ASCENT_RENDEZVOUS"
    ) {
      nextScene.setTerrainMeta?.(terrainMeta);
    }
    nextScene.initGpu(res.sceneCtx);
    activeScene = nextScene;
    return nextScene;
  };

  const executeFourPassPipeline = (ctx: WebGL2RenderingContext, res: SharedGpuResources): void => {
    const { linePipeline, atmospherePipeline, volumetricPipeline, bloomPipeline } = res;

    // =========================================================================
    // MAIN / HDR SCENE FRAMEBUFFER CLEAR & DEEP-SPACE STARFIELD BACKDROP
    // =========================================================================
    const useHdr = graphics.hdrFilmicBloom && bloomPipeline.beginSceneHdr();
    if (!useHdr) {
      ctx.bindFramebuffer(ctx.FRAMEBUFFER, null);
      ctx.viewport(0, 0, fbWidth, fbHeight);
    }
    ctx.colorMask(true, true, true, true);
    ctx.depthMask(true);
    ctx.clearColor(PALETTE.voidBg[0], PALETTE.voidBg[1], PALETTE.voidBg[2], 1.0);
    ctx.clearDepth(1.0);
    ctx.clear(ctx.COLOR_BUFFER_BIT | ctx.DEPTH_BUFFER_BIT);

    // Drawn BEFORE Pass 1 with DEPTH_TEST off so solid planetary/vehicle occluders mask stars cleanly
    if (overlays.starfield) {
      ctx.disable(ctx.DEPTH_TEST);
      ctx.depthMask(false);
      ctx.enable(ctx.BLEND);
      ctx.blendFunc(ctx.SRC_ALPHA, ctx.ONE);
      linePipeline.drawStarfield(viewProjMat, dpr);
    }

    // =========================================================================
    // KSP DUAL-LAYER SCALED-SPACE BACKDROP PASS (real-scale Earth & Moon behind
    // local spacecraft, followed by depth-buffer clear for crisp local 0.25m..250km)
    // =========================================================================
    if (drawLists.hasBackdrop) {
      // Backdrop Pass 1: Lit Dark Technical Surfaces / Depth Occluders
      ctx.enable(ctx.DEPTH_TEST);
      ctx.depthFunc(ctx.LEQUAL);
      ctx.depthMask(true);
      ctx.disable(ctx.BLEND);
      ctx.disable(ctx.CULL_FACE);
      ctx.enable(ctx.POLYGON_OFFSET_FILL);
      ctx.polygonOffset(1.4, 2.0);

      surfaceDrawOpts.baseColor = PALETTE.voidBg;
      surfaceDrawOpts.lighting = drawLists.lighting;
      surfaceDrawOpts.graphics = graphics;

      for (let i = 0; i < drawLists.backdropOccluderCount; i++) {
        const slot = drawLists.backdropOccluders[i];
        if (slot.mesh) {
          surfaceDrawOpts.mvp = slot.mvp;
          surfaceDrawOpts.modelMat = slot.modelMat;
          surfaceDrawOpts.surfaceKind = slot.surfaceKind;
          surfaceDrawOpts.rimColor = slot.rimColor;
          surfaceDrawOpts.rimIntensity = slot.rimIntensity;
          surfaceDrawOpts.terrainOriginEnu = slot.terrainOriginEnu;
          linePipeline.drawSolidSurface(slot.mesh, surfaceDrawOpts);
        }
      }
      ctx.disable(ctx.POLYGON_OFFSET_FILL);

      // Backdrop Pass 1b: Analytical Ray-Marched Earth & Moon Atmospheres
      if (graphics.rayMarchedAtmosphere && drawLists.backdropAtmosphereCount > 0) {
        ctx.enable(ctx.DEPTH_TEST);
        ctx.depthFunc(ctx.LEQUAL);
        ctx.depthMask(false);
        ctx.enable(ctx.BLEND);
        ctx.blendFunc(ctx.SRC_ALPHA, ctx.ONE);
        for (let i = 0; i < drawLists.backdropAtmosphereCount; i++) {
          atmospherePipeline.draw(
            drawLists.backdropAtmospheres[i],
            drawLists.backdropViewProjMat,
            viewMat,
            drawLists.backdropProjMat,
            drawLists.backdropFarPlaneM
          );
        }
        ctx.disable(ctx.CULL_FACE);
      }

      // Backdrop Pass 2: X-Ray Back-Edges (DEPTH_TEST = GREATER)
      ctx.enable(ctx.DEPTH_TEST);
      ctx.depthFunc(ctx.GREATER);
      ctx.depthMask(false);
      ctx.enable(ctx.BLEND);
      ctx.blendFunc(ctx.SRC_ALPHA, ctx.ONE_MINUS_SRC_ALPHA);

      drawOpts.widthPxRes = fbWidth;
      drawOpts.heightPxRes = fbHeight;
      drawOpts.dpr = dpr;
      drawOpts.bloomOnly = false;

      for (let i = 0; i < drawLists.backdropXrayLineCount; i++) {
        const slot = drawLists.backdropXrayLines[i];
        if (!slot.buffer) {
          continue;
        }
        drawOpts.mvp = slot.mvp;
        drawOpts.widthScale = slot.widthScale;
        drawOpts.distanceTaper = slot.distanceTaper;
        drawOpts.alphaScale = slot.alphaScale;
        drawOpts.colorOverride = slot.colorOverride;
        drawOpts.colorOverrideMix = slot.colorOverrideMix;
        linePipeline.drawLines(slot.buffer, drawOpts);
      }

      // Backdrop Pass 3: Front Primary Crisp Edges (DEPTH_TEST = LEQUAL)
      ctx.depthFunc(ctx.LEQUAL);
      ctx.depthMask(false);
      ctx.blendFunc(ctx.SRC_ALPHA, ctx.ONE_MINUS_SRC_ALPHA);

      drawOpts.widthScale = 1.0;
      drawOpts.alphaScale = 1.0;
      drawOpts.colorOverride = undefined;
      drawOpts.colorOverrideMix = 0.0;
      drawOpts.bloomOnly = false;

      for (let i = 0; i < drawLists.backdropFrontLineCount; i++) {
        const slot = drawLists.backdropFrontLines[i];
        if (!slot.buffer) {
          continue;
        }
        drawOpts.mvp = slot.mvp;
        drawOpts.distanceTaper = slot.distanceTaper;
        linePipeline.drawLines(slot.buffer, drawOpts);
      }

      // Backdrop Pass 3a: View-Dependent GPU Silhouette Contours
      if (graphics.silhouetteContours) {
        silhouetteDrawOpts.widthPxRes = fbWidth;
        silhouetteDrawOpts.heightPxRes = fbHeight;
        silhouetteDrawOpts.dpr = dpr;
        for (let i = 0; i < drawLists.backdropOccluderCount; i++) {
          const slot = drawLists.backdropOccluders[i];
          if (!slot.drawSilhouette || !slot.mesh || slot.mesh.silhouetteEdgeCount === 0) {
            continue;
          }
          silhouetteDrawOpts.mvp = slot.mvp;
          silhouetteDrawOpts.modelMat = slot.modelMat;
          silhouetteDrawOpts.color = slot.silhouetteColor;
          silhouetteDrawOpts.widthPx = slot.silhouetteWidthPx;
          silhouetteDrawOpts.distanceTaper = 0;
          linePipeline.drawSilhouettes(slot.mesh, silhouetteDrawOpts);
        }
      }

      // Clear ONLY depth buffer so local spacecraft Passes 1-3 render cleanly ON TOP
      // with full 24-bit precision across local near = 0.25 m .. far = 250 km!
      ctx.depthMask(true);
      ctx.clearDepth(1.0);
      ctx.clear(ctx.DEPTH_BUFFER_BIT);
    }

    // =========================================================================
    // PASS 1: Lit Dark Technical Surfaces / Matte-Void Depth Occluders
    // =========================================================================
    ctx.enable(ctx.DEPTH_TEST);
    ctx.depthFunc(ctx.LEQUAL);
    ctx.depthMask(true);
    ctx.disable(ctx.BLEND);
    ctx.disable(ctx.CULL_FACE);
    ctx.enable(ctx.POLYGON_OFFSET_FILL);
    ctx.polygonOffset(1.4, 2.0);

    surfaceDrawOpts.baseColor = PALETTE.voidBg;
    surfaceDrawOpts.lighting = drawLists.lighting;
    surfaceDrawOpts.graphics = graphics;

    for (let i = 0; i < drawLists.occluderCount; i++) {
      const slot = drawLists.occluders[i];
      if (slot.mesh) {
        surfaceDrawOpts.mvp = slot.mvp;
        surfaceDrawOpts.modelMat = slot.modelMat;
        surfaceDrawOpts.surfaceKind = slot.surfaceKind;
        surfaceDrawOpts.rimColor = slot.rimColor;
        surfaceDrawOpts.rimIntensity = slot.rimIntensity;
        surfaceDrawOpts.terrainOriginEnu = slot.terrainOriginEnu;
        linePipeline.drawSolidSurface(slot.mesh, surfaceDrawOpts);
      }
    }
    ctx.disable(ctx.POLYGON_OFFSET_FILL);

    // =========================================================================
    // PASS 1b: Analytical Ray-Marched Celestial Atmospheres (DEPTH = LEQUAL)
    // =========================================================================
    if (graphics.rayMarchedAtmosphere && drawLists.atmosphereCount > 0) {
      ctx.enable(ctx.DEPTH_TEST);
      ctx.depthFunc(ctx.LEQUAL);
      ctx.depthMask(false);
      ctx.enable(ctx.BLEND);
      ctx.blendFunc(ctx.SRC_ALPHA, ctx.ONE);
      for (let i = 0; i < drawLists.atmosphereCount; i++) {
        atmospherePipeline.draw(
          drawLists.atmospheres[i],
          viewProjMat,
          viewMat,
          projMat,
          currentFarPlaneM
        );
      }
      ctx.disable(ctx.CULL_FACE);
    }

    // =========================================================================
    // PASS 2: Chimera X-Ray Back-Edges (DEPTH_TEST = GREATER, muted slate)
    // =========================================================================
    ctx.enable(ctx.DEPTH_TEST);
    ctx.depthFunc(ctx.GREATER);
    ctx.depthMask(false);
    ctx.enable(ctx.BLEND);
    ctx.blendFunc(ctx.SRC_ALPHA, ctx.ONE_MINUS_SRC_ALPHA);

    drawOpts.widthPxRes = fbWidth;
    drawOpts.heightPxRes = fbHeight;
    drawOpts.dpr = dpr;
    drawOpts.bloomOnly = false;

    for (let i = 0; i < drawLists.xrayLineCount; i++) {
      const slot = drawLists.xrayLines[i];
      if (!slot.buffer) {
        continue;
      }
      drawOpts.mvp = slot.mvp;
      drawOpts.widthScale = slot.widthScale;
      drawOpts.distanceTaper = slot.distanceTaper;
      drawOpts.alphaScale = slot.alphaScale;
      drawOpts.colorOverride = slot.colorOverride;
      drawOpts.colorOverrideMix = slot.colorOverrideMix;
      linePipeline.drawLines(slot.buffer, drawOpts);
    }

    // =========================================================================
    // PASS 3: Front Primary Crisp Edges (DEPTH_TEST = LEQUAL) + Additive Plumes
    // =========================================================================
    ctx.depthFunc(ctx.LEQUAL);
    ctx.depthMask(false);
    ctx.blendFunc(ctx.SRC_ALPHA, ctx.ONE_MINUS_SRC_ALPHA);

    drawOpts.widthScale = 1.0;
    drawOpts.alphaScale = 1.0;
    drawOpts.colorOverride = undefined;
    drawOpts.colorOverrideMix = 0.0;
    drawOpts.bloomOnly = false;

    for (let i = 0; i < drawLists.frontLineCount; i++) {
      const slot = drawLists.frontLines[i];
      if (!slot.buffer) {
        continue;
      }
      drawOpts.mvp = slot.mvp;
      drawOpts.distanceTaper = slot.distanceTaper;
      linePipeline.drawLines(slot.buffer, drawOpts);
    }

    // PASS 3a: Dynamic View-Dependent GPU Silhouette Contours
    if (graphics.silhouetteContours) {
      silhouetteDrawOpts.widthPxRes = fbWidth;
      silhouetteDrawOpts.heightPxRes = fbHeight;
      silhouetteDrawOpts.dpr = dpr;
      for (let i = 0; i < drawLists.occluderCount; i++) {
        const slot = drawLists.occluders[i];
        if (!slot.drawSilhouette || !slot.mesh || slot.mesh.silhouetteEdgeCount === 0) {
          continue;
        }
        silhouetteDrawOpts.mvp = slot.mvp;
        silhouetteDrawOpts.modelMat = slot.modelMat;
        silhouetteDrawOpts.color = slot.silhouetteColor;
        silhouetteDrawOpts.widthPx = slot.silhouetteWidthPx;
        silhouetteDrawOpts.distanceTaper =
          slot.surfaceKind === SURFACE_MATERIAL_KIND.EARTH_GLOBE ||
          slot.surfaceKind === SURFACE_MATERIAL_KIND.MOON_GLOBE
            ? 0
            : 0.00004;
        linePipeline.drawSilhouettes(slot.mesh, silhouetteDrawOpts);
      }
    }

    if (drawLists.additiveLineCount > 0) {
      ctx.blendFunc(ctx.SRC_ALPHA, ctx.ONE);
      for (let i = 0; i < drawLists.additiveLineCount; i++) {
        const slot = drawLists.additiveLines[i];
        if (!slot.buffer) {
          continue;
        }
        drawOpts.mvp = slot.mvp;
        drawOpts.distanceTaper = slot.distanceTaper;
        linePipeline.drawLines(slot.buffer, drawOpts);
      }
    }

    // PASS 3c: Analytical Ray-Marched Volumetric Plumes & Hypersonic Reentry Plasma
    if (graphics.volumetricPlumes && drawLists.volumetricCount > 0) {
      ctx.enable(ctx.DEPTH_TEST);
      ctx.depthFunc(ctx.LEQUAL);
      ctx.depthMask(false);
      ctx.enable(ctx.BLEND);
      ctx.blendFunc(ctx.SRC_ALPHA, ctx.ONE);
      for (let i = 0; i < drawLists.volumetricCount; i++) {
        volumetricPipeline.draw(drawLists.volumetrics[i], false);
      }
      ctx.disable(ctx.CULL_FACE);
    }

    // =========================================================================
    // PASS 4: Multi-Pass HDR Optical Bloom & AgX Filmic Tone-Map Composite
    // =========================================================================
    let bloomExtracted = false;
    if (overlays.bloomGlow && bloomPipeline.beginExtraction()) {
      bloomExtracted = true;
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
      for (let i = 0; i < drawLists.occluderCount; i++) {
        const slot = drawLists.occluders[i];
        if (slot.mesh) {
          linePipeline.drawSolidOccluder(slot.mesh, slot.mvp, PALETTE.voidBg);
        }
      }
      ctx.disable(ctx.POLYGON_OFFSET_FILL);

      ctx.colorMask(true, true, true, true);
      ctx.depthMask(false);
      ctx.enable(ctx.BLEND);
      ctx.blendFunc(ctx.ONE, ctx.ONE);

      drawOpts.widthPxRes = bw;
      drawOpts.heightPxRes = bh;
      drawOpts.dpr = bloomDpr;
      drawOpts.widthScale = 1.0;
      drawOpts.distanceTaper = 0.00018;
      drawOpts.alphaScale = 1.0;
      drawOpts.colorOverride = undefined;
      drawOpts.colorOverrideMix = 0.0;
      drawOpts.bloomOnly = true;

      for (let i = 0; i < drawLists.bloomLineCount; i++) {
        const slot = drawLists.bloomLines[i];
        if (!slot.buffer) {
          continue;
        }
        drawOpts.mvp = slot.mvp;
        linePipeline.drawLines(slot.buffer, drawOpts);
      }

      // PASS 4b: Volumetric Plume & Reentry Plasma Bloom Extraction
      if (graphics.volumetricPlumes && drawLists.volumetricCount > 0) {
        ctx.enable(ctx.DEPTH_TEST);
        ctx.depthFunc(ctx.LEQUAL);
        ctx.depthMask(false);
        ctx.enable(ctx.BLEND);
        ctx.blendFunc(ctx.ONE, ctx.ONE);
        for (let i = 0; i < drawLists.volumetricCount; i++) {
          volumetricPipeline.draw(drawLists.volumetrics[i], true);
        }
        ctx.disable(ctx.CULL_FACE);
      }
    }

    if (useHdr) {
      hdrCompositeOpts.bloomEnabled = bloomExtracted;
      hdrCompositeOpts.bloomIntensity = bloomExtracted ? drawLists.bloomIntensity : 0;
      hdrCompositeOpts.anamorphicIntensity = bloomExtracted ? drawLists.anamorphicIntensity : 0;
      hdrCompositeOpts.aerialHazeIntensity = drawLists.aerialHazeIntensity;
      bloomPipeline.composeHdrFilmic(fbWidth, fbHeight, hdrCompositeOpts);
    } else if (bloomExtracted) {
      bloomPipeline.blurAndComposite(fbWidth, fbHeight, drawLists.bloomIntensity);
    }

    ctx.depthMask(true);
    ctx.disable(ctx.BLEND);
  };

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
    camera.setViewportGeometry(cssWidth / cssHeight);
    if (sharedGpu && !contextLost) {
      sharedGpu.atmospherePipeline.resize(fbWidth, fbHeight);
      sharedGpu.volumetricPipeline.resize(fbWidth, fbHeight);
      sharedGpu.bloomPipeline.resize(fbWidth, fbHeight);
    }
  };

  const setViewportSafeArea = (area: ViewportSafeArea): void => {
    camera.setViewportSafeArea(area);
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
    activeScene?.setTerrainMeta?.(meta);
  };

  const setCameraMode = (mode: CameraMode): void => {
    camera.setMode(mode);
  };

  const setMapFocus = (focus: MapFocusTarget): void => {
    camera.setMapFocus(focus);
  };

  const getMapFocus = (): MapFocusTarget => camera.getMapFocus();

  const orbitCamera = (deltaAzimuthRad: number, deltaElevationRad: number): void => {
    camera.orbit(deltaAzimuthRad, deltaElevationRad);
  };

  const zoomCamera = (factor: number): void => {
    camera.zoom(factor);
  };

  const setOverlays = (flags: Partial<RenderOverlayFlags>): void => {
    overlays = { ...overlays, ...flags };
  };

  const setGraphicsSettings = (settings: Partial<GraphicsSettings>): void => {
    graphics = { ...graphics, ...settings };
  };

  const getGraphicsSettings = (): GraphicsSettings => ({ ...graphics });

  const getCameraState = (): CameraState => camera.getCameraState();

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

    if (!gl || !sharedGpu || contextLost || gl.isContextLost()) {
      return;
    }

    const cam = camera.getCameraState();
    const upEnu = camera.getViewUpEnu();
    const [near, far] = camera.computeNearFar();
    currentFarPlaneM = far;

    // Build exact camera-relative view & projection matrices (eye at [0, 0, 0])
    targetRel[0] = cam.targetEnuM[0] - cam.positionEnuM[0];
    targetRel[1] = cam.targetEnuM[1] - cam.positionEnuM[1];
    targetRel[2] = cam.targetEnuM[2] - cam.positionEnuM[2];
    mat4LookAtCameraRelative(targetRel, upEnu, viewMat);
    mat4Perspective(cam.fovDeg * DEG_TO_RAD, fbWidth / fbHeight, near, far, projMat);
    mat4Multiply(projMat, viewMat, viewProjMat);

    const scene = ensureActiveScene(sharedGpu);
    drawLists.reset();
    drawLists.graphics = graphics;
    drawLists.lighting.timeSec = nowMs * 0.001;
    drawLists.setCameraFrame(viewMat, fbWidth / fbHeight, cssHeight);
    scene.prepareFrame(
      sharedGpu.sceneCtx,
      snapshot,
      cam,
      overlays,
      viewProjMat,
      nowMs,
      drawLists,
      graphics
    );
    executeFourPassPipeline(gl, sharedGpu);
  };

  const dispose = (): void => {
    if (disposed) {
      return;
    }
    disposed = true;
    canvas.removeEventListener("webglcontextlost", handleContextLost);
    canvas.removeEventListener("webglcontextrestored", handleContextRestored);
    disposeAllGpu();
  };

  return {
    resize,
    setViewportSafeArea,
    updateSnapshot,
    setTerrainMeta,
    setCameraMode,
    setMapFocus,
    getMapFocus,
    orbitCamera,
    zoomCamera,
    setOverlays,
    setGraphicsSettings,
    getGraphicsSettings,
    getCameraState,
    render,
    dispose,
  };
}
