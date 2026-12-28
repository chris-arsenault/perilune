/**
 * Lunar Powered Descent (`POWERED_DESCENT`) `SceneDriver` managing LM-5 Eagle,
 * Tranquility Base topographic contours, sculpted regional Mare Tranquillitatis
 * terrain, 4-beam Landing Radar, DPS/RCS plumes, and dynamic overlays.
 */

import {
  IDENTITY_QUAT,
  TRANQUILITY_TERRAIN_META,
  type CameraState,
  type GraphicsSettings,
  type MissionStageId,
  type ObservatorySnapshot,
  type Quat,
  type RenderOverlayFlags,
  type TerrainPatchMeta,
  type Vec3,
} from "../../contracts";
import { getCameraStageProfile } from "../camera";
import { buildDynamicOverlays } from "../dynamicOverlay";
import {
  buildCsmStaticGeometry,
  buildSpsBellDynamicGeometry,
  isCsmCompanion,
} from "../geometry/csmGeometry";
import {
  buildLmOccluderMesh,
  buildLmWireframe,
  createDefaultLmGeometryState,
  type LmGeometryState,
} from "../geometry/lmGeometry";
import {
  buildRegionalLunarPatch,
  buildTerrainPatchGeometry,
  computeRegionalLunarPatchKey,
  createEmptyTerrainPatchGeometry,
  regionalPatchKeysEqual,
  type RegionalLunarPatch,
  type TerrainPatchGeometry,
} from "../geometry/terrainGeometry";
import {
  MAX_SHADER_CRATERS,
  TRANQUILITY_SUN_DIR_ENU,
  packCraterUniformData,
  transformDirMat4Into,
  transformPointMat4Into,
} from "../lightingMath";
import { LineSegmentBatch, SolidMeshBuilder, type SolidMeshData } from "../lineBuffer";
import type { GpuLineBuffer, GpuSolidMesh } from "../linePipeline";
import {
  clamp,
  lmStructuralOriginEnu,
  mat4CameraRelativeTranslation,
  mat4ModelBodyToCamRel,
  mat4Multiply,
  type Mat4,
  type Vec3Mut,
} from "../math";
import { RIM_RGB, SILHOUETTE_RGBA, XRAY_RGB } from "../palette";
import { buildOrientedPlumeBoxTransform } from "../volumetricPipeline";
import {
  SURFACE_MATERIAL_KIND,
  VOLUMETRIC_KIND,
  type CompanionGpuEntry,
  type SceneContext,
  type SceneDrawLists,
  type SceneDriver,
} from "./types";

interface LunarDescentGpu {
  readonly lmLineGpu: GpuLineBuffer;
  readonly lmOccluderGpu: GpuSolidMesh;
  readonly worldOverlayGpu: GpuLineBuffer;
  readonly plumeGpu: GpuLineBuffer;
  readonly terrainContourGpu: GpuLineBuffer;
  readonly terrainCraterGpu: GpuLineBuffer;
  readonly terrainOccluderGpu: GpuSolidMesh;
  readonly regionalWireGpu: GpuLineBuffer;
  readonly regionalCraterGpu: GpuLineBuffer;
  readonly regionalOccluderGpu: GpuSolidMesh;
  csmCompanion: CompanionGpuEntry | null;
}

const DEFAULT_FALLBACK_POS_ENU: Vec3 = [0, 0, 12];

let cachedLmOccluderCpu: SolidMeshData | null = null;
function getLmOccluderCpu(): SolidMeshData {
  if (!cachedLmOccluderCpu) {
    cachedLmOccluderCpu = buildLmOccluderMesh();
  }
  return cachedLmOccluderCpu;
}

/**
 * SceneDriver for Apollo 11 Powered Descent (`POWERED_DESCENT`).
 */
export class LunarDescentScene implements SceneDriver {
  readonly stageId: MissionStageId = "POWERED_DESCENT";

  private gpu: LunarDescentGpu | null = null;
  private terrainMeta: TerrainPatchMeta = TRANQUILITY_TERRAIN_META;
  private hasExplicitTerrain = false;
  // Defer heavy contour generation until `setTerrainMeta` so mount stays instant.
  private terrainGeo: TerrainPatchGeometry = createEmptyTerrainPatchGeometry();
  private regionalPatch: RegionalLunarPatch | null = null;
  private terrainDirty = true;
  private regionalDirty = true;

  // Reusable CPU line batches (zero per-frame allocations once warmed up)
  private readonly lmBatch = new LineSegmentBatch(2048);
  private readonly worldOverlayBatch = new LineSegmentBatch(4096);
  private readonly plumeBatch = new LineSegmentBatch(2048);

  // Reusable mutable LM geometry state container (zero per-frame allocations)
  private readonly defaultLmState: LmGeometryState = createDefaultLmGeometryState();
  private readonly lmState: {
    dps: LmGeometryState["dps"];
    propellant: LmGeometryState["propellant"];
    legs: LmGeometryState["legs"];
    rcsJets: LmGeometryState["rcsJets"];
    radarAntennaPosition: LmGeometryState["radarAntennaPosition"];
    showContactProbes: boolean;
    gearDeployFrac: number;
  } = {
    dps: this.defaultLmState.dps,
    propellant: this.defaultLmState.propellant,
    legs: this.defaultLmState.legs,
    rcsJets: this.defaultLmState.rcsJets,
    radarAntennaPosition: this.defaultLmState.radarAntennaPosition,
    showContactProbes: true,
    gearDeployFrac: 1,
  };

  // Pre-allocated float32 matrices & float64 scratch vector (zero per-frame allocations)
  private readonly lmModelMat = new Float32Array(16);
  private readonly lmMvpMat = new Float32Array(16);
  private readonly terrainModelMat = new Float32Array(16);
  private readonly terrainMvpMat = new Float32Array(16);
  private readonly regionalModelMat = new Float32Array(16);
  private readonly regionalMvpMat = new Float32Array(16);
  private readonly compDrawPosEnu: Vec3Mut = [0, 0, 0];
  private readonly plumeLightPosScratch: Vec3Mut = [0, 0, 0];
  private readonly plumeStartScratch: Vec3Mut = [0, 0, 0];
  private readonly plumeDirScratch: Vec3Mut = [0, 0, -1];
  private readonly packedCraterData = new Float32Array(MAX_SHADER_CRATERS * 4);
  private packedCraterCount = 0;

  constructor() {
    this.packedCraterCount = packCraterUniformData(this.terrainMeta, this.packedCraterData);
  }

  initGpu(ctx: SceneContext): void {
    if (this.gpu) {
      this.dispose();
    }
    const { gl, linePipeline } = ctx;
    const lmLineGpu = linePipeline.createLineBuffer();
    const lmOccluderGpu = linePipeline.createSolidMesh(getLmOccluderCpu());
    const worldOverlayGpu = linePipeline.createLineBuffer();
    const plumeGpu = linePipeline.createLineBuffer();

    const terrainContourGpu = linePipeline.createLineBuffer();
    const terrainCraterGpu = linePipeline.createLineBuffer();
    terrainContourGpu.upload(this.terrainGeo.contourBatch, gl.STATIC_DRAW);
    terrainCraterGpu.upload(this.terrainGeo.craterLabelBatch, gl.STATIC_DRAW);
    const terrainOccluderGpu = linePipeline.createSolidMesh(this.terrainGeo.occluderMesh, false);
    this.terrainDirty = false;

    const regionalWireGpu = linePipeline.createLineBuffer();
    const regionalCraterGpu = linePipeline.createLineBuffer();
    const regionalOccluderGpu = linePipeline.createSolidMesh(
      this.regionalPatch ? this.regionalPatch.occluderMesh : new SolidMeshBuilder().build(),
      false
    );
    if (this.regionalPatch) {
      regionalWireGpu.upload(this.regionalPatch.wireframeBatch, gl.DYNAMIC_DRAW);
      regionalCraterGpu.upload(this.regionalPatch.craterRimBatch, gl.DYNAMIC_DRAW);
      this.regionalDirty = false;
    } else {
      this.regionalDirty = true;
    }

    this.gpu = {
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
      csmCompanion: null,
    };
  }

  private getOrCreateCsmCompanionGpu(ctx: SceneContext, res: LunarDescentGpu): CompanionGpuEntry {
    if (res.csmCompanion) {
      return res.csmCompanion;
    }
    // Center CSM-107 Columbia about its mid-body CG (`zOffsetM = -5.0 m`) with cold SPS bell
    const built = buildCsmStaticGeometry({ zOffsetM: -5.0, highGainDeployed: true });
    buildSpsBellDynamicGeometry(built.wireframe, 0, 0, false, -5.0);
    const lineGpu = ctx.linePipeline.createLineBuffer();
    lineGpu.upload(built.wireframe, ctx.gl.STATIC_DRAW);
    const occluderGpu = ctx.linePipeline.createSolidMesh(built.occluder);
    res.csmCompanion = { lineGpu, occluderGpu };
    return res.csmCompanion;
  }

  onContextLost(): void {
    this.gpu = null;
    this.terrainDirty = true;
    this.regionalDirty = true;
  }

  setTerrainMeta(meta: TerrainPatchMeta | null): void {
    if (!meta) {
      return;
    }
    if (this.hasExplicitTerrain && meta === this.terrainMeta) {
      return;
    }
    this.terrainMeta = meta;
    this.hasExplicitTerrain = true;
    this.packedCraterCount = packCraterUniformData(meta, this.packedCraterData);
    this.terrainGeo = buildTerrainPatchGeometry(meta);
    this.terrainDirty = true;
    this.regionalPatch = null;
    this.regionalDirty = true;
  }

  private syncTerrainToGpu(gl: WebGL2RenderingContext, res: LunarDescentGpu): void {
    if (!this.terrainDirty) {
      return;
    }
    res.terrainContourGpu.upload(this.terrainGeo.contourBatch, gl.STATIC_DRAW);
    res.terrainCraterGpu.upload(this.terrainGeo.craterLabelBatch, gl.STATIC_DRAW);
    res.terrainOccluderGpu.upload(this.terrainGeo.occluderMesh, gl.STATIC_DRAW);
    this.terrainDirty = false;
  }

  private syncRegionalToGpu(
    gl: WebGL2RenderingContext,
    res: LunarDescentGpu,
    refPosEnu: Vec3
  ): void {
    const nextKey = computeRegionalLunarPatchKey(refPosEnu, this.regionalPatch?.key ?? null);
    if (!this.regionalPatch || !regionalPatchKeysEqual(this.regionalPatch.key, nextKey)) {
      this.regionalPatch = buildRegionalLunarPatch(refPosEnu, this.terrainMeta, nextKey);
      this.regionalDirty = true;
    }
    if (this.regionalDirty && this.regionalPatch) {
      res.regionalWireGpu.upload(this.regionalPatch.wireframeBatch, gl.DYNAMIC_DRAW);
      res.regionalCraterGpu.upload(this.regionalPatch.craterRimBatch, gl.DYNAMIC_DRAW);
      res.regionalOccluderGpu.upload(this.regionalPatch.occluderMesh, gl.DYNAMIC_DRAW);
      this.regionalDirty = false;
    }
  }

  prepareFrame(
    ctx: SceneContext,
    snapshot: ObservatorySnapshot | null,
    camera: CameraState,
    overlays: RenderOverlayFlags,
    viewProjMat: Mat4,
    nowMs: number,
    drawLists: SceneDrawLists,
    graphics?: Readonly<GraphicsSettings>
  ): void {
    const res = this.gpu;
    if (!res) {
      return;
    }
    const { gl } = ctx;
    const activeGraphics = graphics ?? drawLists.graphics;

    const refPosEnu: Vec3 = snapshot ? snapshot.vehicle.positionEnuM : DEFAULT_FALLBACK_POS_ENU;
    this.syncTerrainToGpu(gl, res);
    this.syncRegionalToGpu(gl, res, refPosEnu);

    // Camera-relative model matrices computed in float64 before float32 narrowing
    const vehicleAtt: Quat = snapshot ? snapshot.vehicle.attitude : IDENTITY_QUAT;
    const lmOriginEnu: Vec3 = snapshot
      ? lmStructuralOriginEnu(
          snapshot.vehicle.positionEnuM,
          vehicleAtt,
          snapshot.vehicle.mass.cgBodyM
        )
      : DEFAULT_FALLBACK_POS_ENU;
    mat4ModelBodyToCamRel(lmOriginEnu, vehicleAtt, camera.positionEnuM, this.lmModelMat);
    mat4Multiply(viewProjMat, this.lmModelMat, this.lmMvpMat);

    mat4CameraRelativeTranslation(
      this.terrainGeo.originEnuM,
      camera.positionEnuM,
      this.terrainModelMat
    );
    mat4Multiply(viewProjMat, this.terrainModelMat, this.terrainMvpMat);

    if (this.regionalPatch) {
      mat4CameraRelativeTranslation(
        this.regionalPatch.originEnuM,
        camera.positionEnuM,
        this.regionalModelMat
      );
      mat4Multiply(viewProjMat, this.regionalModelMat, this.regionalMvpMat);
    }

    // Update reusable LM state & rebuild per-frame articulated wireframe
    const gearDeployFrac = clamp(snapshot?.mission?.propellants.lmGearDeployFrac ?? 1, 0, 1);
    if (snapshot) {
      this.lmState.dps = snapshot.vehicle.dps;
      this.lmState.propellant = snapshot.vehicle.propellant;
      this.lmState.legs = snapshot.vehicle.legs;
      this.lmState.rcsJets = snapshot.vehicle.rcsJets;
      this.lmState.radarAntennaPosition = snapshot.vehicle.radar.antennaPosition;
      this.lmState.showContactProbes = overlays.contactProbes;
      this.lmState.gearDeployFrac = gearDeployFrac;
    } else {
      this.lmState.dps = this.defaultLmState.dps;
      this.lmState.propellant = this.defaultLmState.propellant;
      this.lmState.legs = this.defaultLmState.legs;
      this.lmState.rcsJets = this.defaultLmState.rcsJets;
      this.lmState.radarAntennaPosition = this.defaultLmState.radarAntennaPosition;
      this.lmState.showContactProbes = overlays.contactProbes;
      this.lmState.gearDeployFrac = 1;
    }

    this.lmBatch.reset();
    buildLmWireframe(this.lmBatch, this.lmState);
    res.lmLineGpu.upload(this.lmBatch, gl.DYNAMIC_DRAW);

    // Prepare overhead orbiting CSM-107 Columbia companion body (if present, e.g. ~100 km overhead)
    const companions = snapshot?.companionBodies;
    if (companions && companions.length > 0) {
      const [, farPlaneM] = getCameraStageProfile("POWERED_DESCENT").computeNearFar(
        camera.mode,
        camera.distanceM
      );
      const maxDrawDistM = farPlaneM * 0.78;
      for (let i = 0; i < companions.length; i++) {
        const comp = companions[i];
        if (comp.docked) {
          continue;
        }
        if (!isCsmCompanion(comp)) {
          continue;
        }
        const dx = comp.positionM[0] - camera.positionEnuM[0];
        const dy = comp.positionM[1] - camera.positionEnuM[1];
        const dz = comp.positionM[2] - camera.positionEnuM[2];
        if (!Number.isFinite(dx) || !Number.isFinite(dy) || !Number.isFinite(dz)) {
          continue;
        }
        const distM = Math.hypot(dx, dy, dz);
        if (distM > maxDrawDistM && distM > 1) {
          const s = maxDrawDistM / distM;
          this.compDrawPosEnu[0] = camera.positionEnuM[0] + dx * s;
          this.compDrawPosEnu[1] = camera.positionEnuM[1] + dy * s;
          this.compDrawPosEnu[2] = camera.positionEnuM[2] + dz * s;
        } else {
          this.compDrawPosEnu[0] = comp.positionM[0];
          this.compDrawPosEnu[1] = comp.positionM[1];
          this.compDrawPosEnu[2] = comp.positionM[2];
        }
        const csmGpu = this.getOrCreateCsmCompanionGpu(ctx, res);
        const slot = drawLists.acquireCompanionSlot(csmGpu);
        mat4ModelBodyToCamRel(
          this.compDrawPosEnu,
          comp.attitude,
          camera.positionEnuM,
          slot.modelMat
        );
        mat4Multiply(viewProjMat, slot.modelMat, slot.mvp);
      }
    }

    this.worldOverlayBatch.reset();
    this.plumeBatch.reset();
    if (snapshot) {
      buildDynamicOverlays(
        this.worldOverlayBatch,
        this.plumeBatch,
        snapshot,
        camera.positionEnuM,
        camera.mode,
        overlays,
        this.terrainMeta,
        nowMs,
        activeGraphics.proceduralSurfaceFx
      );
    }
    res.worldOverlayGpu.upload(this.worldOverlayBatch, gl.DYNAMIC_DRAW);
    res.plumeGpu.upload(this.plumeBatch, gl.DYNAMIC_DRAW);

    const isCockpit = camera.mode === "COCKPIT_LPD";
    drawLists.bloomIntensity = 0.9;

    // Lighting context: historical Apollo 11 13.8 deg East grazing Sun + crater heightfield shadows + DPS spill
    drawLists.setSunLighting(TRANQUILITY_SUN_DIR_ENU, 1.0);
    drawLists.setAmbientBounce(0.32, 0.42, 0.56, 0.16);
    drawLists.setCraterData(this.packedCraterData, this.packedCraterCount);
    const timeSec = nowMs * 0.001;
    drawLists.lighting.timeSec = timeSec;

    if (
      overlays.thrustAndRcsPlumes &&
      snapshot &&
      snapshot.vehicle.dps.ignited &&
      snapshot.vehicle.dps.throttleActual > 0.02
    ) {
      transformPointMat4Into(this.lmModelMat, 0, 0, -2.6, this.plumeLightPosScratch);
      drawLists.setPlumeLight(
        this.plumeLightPosScratch[0],
        this.plumeLightPosScratch[1],
        this.plumeLightPosScratch[2],
        1.0,
        0.68,
        0.26,
        0.45 + 0.95 * snapshot.vehicle.dps.throttleActual,
        42
      );

      // Ray-marched volumetric TRW LMDE DPS vacuum bell plume
      if (activeGraphics.volumetricPlumes) {
        const plumeFactor = clamp(snapshot.vehicle.dps.exhaustPlumeFactor, 0.1, 1);
        const cx = Math.cos(snapshot.vehicle.dps.gimbalRollRad);
        const sx = Math.sin(snapshot.vehicle.dps.gimbalRollRad);
        const cy = Math.cos(snapshot.vehicle.dps.gimbalPitchRad);
        const sy = Math.sin(snapshot.vehicle.dps.gimbalPitchRad);
        transformPointMat4Into(this.lmModelMat, 0, 0, -2.0, this.plumeStartScratch);
        transformDirMat4Into(this.lmModelMat, -cx * sy, sx, -cx * cy, this.plumeDirScratch);

        const plumeLen = 5.2 + 12.5 * plumeFactor;
        const halfR = 2.1 + 1.9 * plumeFactor;
        const slot = drawLists.acquireVolumetricSlot();
        if (
          buildOrientedPlumeBoxTransform(
            this.plumeStartScratch[0],
            this.plumeStartScratch[1],
            this.plumeStartScratch[2],
            this.plumeDirScratch[0],
            this.plumeDirScratch[1],
            this.plumeDirScratch[2],
            plumeLen,
            halfR,
            viewProjMat,
            slot.modelMat,
            slot.invModelMat,
            slot.mvp
          )
        ) {
          slot.kind = VOLUMETRIC_KIND.ROCKET_PLUME_VACUUM;
          slot.intensity = 0.45 + 0.65 * plumeFactor;
          slot.atmoDensity = 0;
          slot.coreColor[0] = 1.0;
          slot.coreColor[1] = 0.95;
          slot.coreColor[2] = 0.84;
          slot.outerColor[0] = 1.0;
          slot.outerColor[1] = 0.58;
          slot.outerColor[2] = 0.22;
          slot.nozzleRadiusFrac = clamp(0.74 / halfR, 0.14, 0.65);
          slot.timeSec = timeSec;
        }
      }
    }

    // PASS 1 (+ Pass 4 depth pre-pass): Lit Dark Technical Surfaces & Depth Occluders
    if (this.regionalPatch) {
      drawLists.pushOccluder(
        res.regionalOccluderGpu,
        this.regionalMvpMat,
        this.regionalModelMat,
        SURFACE_MATERIAL_KIND.LUNAR_TERRAIN,
        RIM_RGB.lunarTerrain,
        0.28,
        false,
        SILHOUETTE_RGBA.vehicle,
        1.25,
        this.regionalPatch.originEnuM
      );
    }
    drawLists.pushOccluder(
      res.terrainOccluderGpu,
      this.terrainMvpMat,
      this.terrainModelMat,
      SURFACE_MATERIAL_KIND.LUNAR_TERRAIN,
      RIM_RGB.lunarTerrain,
      0.25,
      false,
      SILHOUETTE_RGBA.vehicle,
      1.25,
      this.terrainGeo.originEnuM
    );
    if (!isCockpit) {
      drawLists.pushOccluder(
        res.lmOccluderGpu,
        this.lmMvpMat,
        this.lmModelMat,
        SURFACE_MATERIAL_KIND.VEHICLE_HULL,
        RIM_RGB.lm,
        0.56,
        true,
        SILHOUETTE_RGBA.vehicle,
        1.4
      );
    }
    for (let i = 0; i < drawLists.companionCount; i++) {
      const item = drawLists.companions[i];
      if (item.gpu) {
        drawLists.pushOccluder(
          item.gpu.occluderGpu,
          item.mvp,
          item.modelMat,
          SURFACE_MATERIAL_KIND.VEHICLE_HULL,
          RIM_RGB.vehicle,
          0.45,
          true,
          SILHOUETTE_RGBA.vehicle,
          1.25
        );
      }
    }

    // PASS 2: Chimera X-Ray Back-Edges
    if (overlays.terrainContours) {
      drawLists.pushXrayLine(
        res.terrainContourGpu,
        this.terrainMvpMat,
        0.78,
        0.00025,
        0.1,
        XRAY_RGB.terrain,
        0.85
      );
    }
    if (!isCockpit) {
      drawLists.pushXrayLine(res.lmLineGpu, this.lmMvpMat, 0.84, 0.0001, 0.15, XRAY_RGB.lm, 0.78);
    }
    for (let i = 0; i < drawLists.companionCount; i++) {
      const item = drawLists.companions[i];
      if (item.gpu) {
        drawLists.pushXrayLine(item.gpu.lineGpu, item.mvp, 0.84, 0.00004, 0.14, XRAY_RGB.csm, 0.78);
      }
    }

    // PASS 3: Front Primary Crisp Edges
    if (overlays.terrainContours) {
      if (this.regionalPatch) {
        drawLists.pushFrontLine(res.regionalWireGpu, this.regionalMvpMat, 0.000018);
        drawLists.pushFrontLine(res.regionalCraterGpu, this.regionalMvpMat, 0.000015);
      }
      drawLists.pushFrontLine(res.terrainContourGpu, this.terrainMvpMat, 0.00022);
    }
    if (overlays.craterLabels) {
      drawLists.pushFrontLine(res.terrainCraterGpu, this.terrainMvpMat, 0.00018);
    }
    drawLists.pushFrontLine(res.worldOverlayGpu, viewProjMat, 0.00008);
    drawLists.pushFrontLine(res.lmLineGpu, this.lmMvpMat, 0.00008);
    for (let i = 0; i < drawLists.companionCount; i++) {
      const item = drawLists.companions[i];
      if (item.gpu) {
        drawLists.pushFrontLine(item.gpu.lineGpu, item.mvp, 0.00002);
      }
    }

    // PASS 3b: Additive Plumes
    if (res.plumeGpu.segmentCount > 0) {
      drawLists.pushAdditiveLine(res.plumeGpu, viewProjMat, 0.00005);
    }

    // PASS 4: Half-Res HDR Bloom Emissive Extraction
    if (overlays.terrainContours) {
      if (this.regionalPatch) {
        drawLists.pushBloomLine(res.regionalCraterGpu, this.regionalMvpMat);
      }
      drawLists.pushBloomLine(res.terrainContourGpu, this.terrainMvpMat);
    }
    if (overlays.craterLabels) {
      drawLists.pushBloomLine(res.terrainCraterGpu, this.terrainMvpMat);
    }
    drawLists.pushBloomLine(res.worldOverlayGpu, viewProjMat);
    drawLists.pushBloomLine(res.lmLineGpu, this.lmMvpMat);
    for (let i = 0; i < drawLists.companionCount; i++) {
      const item = drawLists.companions[i];
      if (item.gpu) {
        drawLists.pushBloomLine(item.gpu.lineGpu, item.mvp);
      }
    }
    if (res.plumeGpu.segmentCount > 0) {
      drawLists.pushBloomLine(res.plumeGpu, viewProjMat);
    }
  }

  dispose(): void {
    if (!this.gpu) {
      return;
    }
    this.gpu.lmLineGpu.dispose();
    this.gpu.lmOccluderGpu.dispose();
    this.gpu.worldOverlayGpu.dispose();
    this.gpu.plumeGpu.dispose();
    this.gpu.terrainContourGpu.dispose();
    this.gpu.terrainCraterGpu.dispose();
    this.gpu.terrainOccluderGpu.dispose();
    this.gpu.regionalWireGpu.dispose();
    this.gpu.regionalCraterGpu.dispose();
    this.gpu.regionalOccluderGpu.dispose();
    if (this.gpu.csmCompanion) {
      this.gpu.csmCompanion.lineGpu.dispose();
      this.gpu.csmCompanion.occluderGpu.dispose();
    }
    this.gpu = null;
  }
}
