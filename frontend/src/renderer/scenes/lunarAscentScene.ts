/**
 * Apollo 11 Stage 4: Lunar Ascent & Rendezvous (`LUNAR_ASCENT_RENDEZVOUS`) `SceneDriver`.
 *
 * Seamlessly renders BOTH coordinate frames across the full Stage 4 flight profile
 * with ZERO per-frame heap allocations in `prepareFrame`:
 *   1. `MOON_TRANQUILITY_ENU` (`SURFACE_STAY`, `ASCENT_BURN`):
 *      - While `ascent.staged === false` (`SURFACE_STAY`): renders the complete LM-5 Eagle
 *        (Ascent + Descent Stage with deployed landing legs) resting on Tranquility Base
 *        topographic contours and sculpted Mare Tranquillitatis regional terrain.
 *      - Once `ascent.staged === true` (`ASCENT_BURN`): renders ONLY the LM-5 Eagle Ascent
 *        Stage (with protruding fixed RS-18 APS bell + fiery vacuum exhaust plume + live
 *        16-jet RCS plumes) lifting off above the static left-behind Descent Stage resting
 *        permanently on Tranquility Base, plus overhead `CSM-107 Columbia` when present.
 *   2. `MOON_INERTIAL` (`ASCENT_ORBIT`, `CSI_BURN`, `CDH_BURN`, `TPI_BURN`, `TPF_BRAKING`,
 *      `LUNAR_DOCKING`, `DOCKED_LUNAR_ORBIT`):
 *      - Float64 vehicle-centered origin shifting (`vehicle CG = [0, 0, 0]`) for zero
 *        Float32 jitter at ~1,850 km selenocentric radius.
 *      - Full 3D angular-size-preserving Moon sphere wireframe + solid matte-void occluder
 *        + glowing horizon silhouette rim (so stars never leak through the lunar limb!).
 *      - Live CG-centered (`zOffsetM: -5.0`) `CSM-107 Columbia` companion at its exact
 *        vehicle-relative position and attitude, mating flush nose-to-drogue with Eagle's
 *        `+Z` overhead docking hatch during `DOCKED_LUNAR_ORBIT`.
 */

import {
  IDENTITY_QUAT,
  MOON_OMEGA,
  MOON_RADIUS,
  TRANQUILITY_TERRAIN_META,
  type CameraState,
  type CompanionBodyState,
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
  buildMoonGlobeGeometry,
  computeAngularPreservingBodyProxy,
  pushCelestialLimbRing,
  type CelestialBodyGeometry,
} from "../geometry/celestialBodyGeometry";
import {
  CSM_GEOMETRY_CONSTANTS,
  buildCsmStaticGeometry,
  buildSpsBellDynamicGeometry,
  isCsmCompanion,
  type CsmAssemblyGeometry,
} from "../geometry/csmGeometry";
import {
  LM_GEOMETRY_CONSTANTS,
  buildLmAscentOccluder,
  buildLmAscentWireframe,
  buildLmDescentStageOnlyGeometry,
  buildLmOccluderMesh,
  buildLmWireframe,
  createDefaultLmGeometryState,
  type LmGeometryState,
  type LmStageAssemblyGeometry,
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
  APOLLO11_SUN_DIR_ECI,
  MAX_SHADER_CRATERS,
  TRANQUILITY_SUN_DIR_ENU,
  computePlanetaryEclipseFactor,
  packCraterUniformData,
  transformDirMat4Into,
  transformPointMat4Into,
} from "../lightingMath";
import { LineSegmentBatch, SolidMeshBuilder, type SolidMeshData } from "../lineBuffer";
import type { GpuLineBuffer, GpuSolidMesh } from "../linePipeline";
import {
  clamp,
  mat4CameraRelativeTranslation,
  mat4Identity,
  mat4ModelBodyToCamRel,
  mat4Multiply,
  type Mat4,
  type Vec3Mut,
} from "../math";
import { PALETTE, RIM_RGB, SILHOUETTE_RGBA, XRAY_RGB } from "../palette";
import { buildOrientedPlumeBoxTransform } from "../volumetricPipeline";
import {
  ATMOSPHERE_KIND,
  SURFACE_MATERIAL_KIND,
  VOLUMETRIC_KIND,
  type CompanionGpuEntry,
  type SceneContext,
  type SceneDrawLists,
  type SceneDriver,
} from "./types";

interface LunarAscentGpu {
  readonly fullLmLineGpu: GpuLineBuffer;
  readonly fullLmOccluderGpu: GpuSolidMesh;
  readonly ascentLmLineGpu: GpuLineBuffer;
  readonly ascentLmOccluderGpu: GpuSolidMesh;
  readonly descentOnlyLineGpu: GpuLineBuffer;
  readonly descentOnlyOccluderGpu: GpuSolidMesh;
  readonly csmCompanionLineGpu: GpuLineBuffer;
  readonly csmCompanionOccluderGpu: GpuSolidMesh;
  readonly moonLineGpu: GpuLineBuffer;
  readonly moonOccluderGpu: GpuSolidMesh;
  readonly terrainContourGpu: GpuLineBuffer;
  readonly terrainCraterGpu: GpuLineBuffer;
  readonly terrainOccluderGpu: GpuSolidMesh;
  readonly regionalWireGpu: GpuLineBuffer;
  readonly regionalCraterGpu: GpuLineBuffer;
  readonly regionalOccluderGpu: GpuSolidMesh;
  readonly worldOverlayGpu: GpuLineBuffer;
  readonly plumeGpu: GpuLineBuffer;
  readonly descentOnlyCompanion: CompanionGpuEntry;
  readonly csmCompanion: CompanionGpuEntry;
}

const DEFAULT_FALLBACK_POS_ENU: Vec3 = [0, 0, 5];
const DEFAULT_MCI_POS: Vec3 = [MOON_RADIUS + 110_000, 0, 0];
const MOON_ORIGIN_MCI: Vec3 = [0, 0, 0];

/** CG-centered CSM-107 axial offset (`zOffsetM: -5.0 m`). */
const CSM_CG_Z_OFFSET_M = -5.0;

/**
 * Axial distance in Eagle's structural body frame from LM origin `[0, 0, 0]` to
 * CG-centered CSM-107 Columbia's origin when hard-docked nose-to-drogue:
 * Eagle overhead drogue (`z = 3.22 m`) + CSM collar (`9.68 - 5.0 = 4.68 m`) = `7.90 m`.
 */
const DOCKED_CSM_ORIGIN_Z_IN_LM_M =
  LM_GEOMETRY_CONSTANTS.dockingTunnelTopBodyM[2] +
  (CSM_GEOMETRY_CONSTANTS.cmDockingCollarZM + CSM_CG_Z_OFFSET_M);

// Cached immutable CPU geometries shared across scene instances (zero rebuild cost)
let cachedFullLmOccluder: SolidMeshData | null = null;
let cachedAscentLmOccluder: SolidMeshData | null = null;
let cachedDescentOnlyGeo: LmStageAssemblyGeometry | null = null;
let cachedCsmCompanionGeo: CsmAssemblyGeometry | null = null;
let cachedMoonGlobeGeo: CelestialBodyGeometry | null = null;

function getFullLmOccluderCpu(): SolidMeshData {
  if (!cachedFullLmOccluder) {
    cachedFullLmOccluder = buildLmOccluderMesh();
  }
  return cachedFullLmOccluder;
}

function getAscentLmOccluderCpu(): SolidMeshData {
  if (!cachedAscentLmOccluder) {
    cachedAscentLmOccluder = buildLmAscentOccluder();
  }
  return cachedAscentLmOccluder;
}

function getDescentOnlyGeoCpu(): LmStageAssemblyGeometry {
  if (!cachedDescentOnlyGeo) {
    cachedDescentOnlyGeo = buildLmDescentStageOnlyGeometry();
  }
  return cachedDescentOnlyGeo;
}

function getCsmCompanionGeoCpu(): CsmAssemblyGeometry {
  if (!cachedCsmCompanionGeo) {
    const built = buildCsmStaticGeometry({ zOffsetM: CSM_CG_Z_OFFSET_M, highGainDeployed: true });
    buildSpsBellDynamicGeometry(built.wireframe, 0, 0, false, CSM_CG_Z_OFFSET_M);
    cachedCsmCompanionGeo = built;
  }
  return cachedCsmCompanionGeo;
}

function getMoonGlobeGeoCpu(): CelestialBodyGeometry {
  if (!cachedMoonGlobeGeo) {
    cachedMoonGlobeGeo = buildMoonGlobeGeometry();
  }
  return cachedMoonGlobeGeo;
}

/** Write `out = R_z(yawRad) * S(scale)` with translation `(tx, ty, tz)` (zero allocations). */
function writeScaledRotZTranslationMat4(
  tx: number,
  ty: number,
  tz: number,
  scale: number,
  yawRad: number,
  out: Mat4
): void {
  const c = Math.cos(yawRad) * scale;
  const s = Math.sin(yawRad) * scale;

  out[0] = c;
  out[1] = s;
  out[2] = 0;
  out[3] = 0;

  out[4] = -s;
  out[5] = c;
  out[6] = 0;
  out[7] = 0;

  out[8] = 0;
  out[9] = 0;
  out[10] = scale;
  out[11] = 0;

  out[12] = Math.fround(tx);
  out[13] = Math.fround(ty);
  out[14] = Math.fround(tz);
  out[15] = 1;
}

/**
 * Write `out = basePos - quatRotate(q, cgBody)` in-place (zero per-frame heap allocations).
 */
function writeStructuralOrigin(
  baseX: number,
  baseY: number,
  baseZ: number,
  q: Quat,
  cgBody: Vec3,
  out: Vec3Mut
): void {
  const len = Math.hypot(q[0], q[1], q[2], q[3]);
  const inv = len > 1e-12 ? 1 / len : 0;
  const w = inv > 0 ? q[0] * inv : 1;
  const qx = q[1] * inv;
  const qy = q[2] * inv;
  const qz = q[3] * inv;
  const vx = cgBody[0];
  const vy = cgBody[1];
  const vz = cgBody[2];
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  out[0] = baseX - (vx + w * tx + (qy * tz - qz * ty));
  out[1] = baseY - (vy + w * ty + (qz * tx - qx * tz));
  out[2] = baseZ - (vz + w * tz + (qx * ty - qy * tx));
}

/** Zero-allocation classifier for the left-behind LM-5 Descent Stage companion body. */
function isDescentStageCompanion(comp: CompanionBodyState): boolean {
  return comp.id === "lm-descent-stage" || comp.vehicleModel === "LM_EAGLE_DESCENT";
}

/**
 * SceneDriver for Apollo 11 Stage 4: Lunar Ascent & Rendezvous (`LUNAR_ASCENT_RENDEZVOUS`).
 */
export class LunarAscentScene implements SceneDriver {
  readonly stageId: MissionStageId = "LUNAR_ASCENT_RENDEZVOUS";

  private gpu: LunarAscentGpu | null = null;
  private terrainMeta: TerrainPatchMeta = TRANQUILITY_TERRAIN_META;
  private hasExplicitTerrain = false;
  private terrainGeo: TerrainPatchGeometry = createEmptyTerrainPatchGeometry();
  private regionalPatch: RegionalLunarPatch | null = null;
  private terrainDirty = true;
  private regionalDirty = true;

  // Reusable CPU line batches (zero per-frame allocations once warmed up)
  private readonly fullLmBatch = new LineSegmentBatch(2048);
  private readonly ascentLmBatch = new LineSegmentBatch(1536);
  private readonly worldOverlayBatch = new LineSegmentBatch(4096);
  private readonly plumeBatch = new LineSegmentBatch(2048);

  // Reusable mutable LM geometry states (zero per-frame allocations)
  private readonly defaultLmState: LmGeometryState = createDefaultLmGeometryState();
  private readonly fullLmState: {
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
  private readonly ascentLmState: {
    apsIgnited: boolean;
    apsHeatFactor: number;
    apsPropellantPct: number;
  } = {
    apsIgnited: false,
    apsHeatFactor: 0,
    apsPropellantPct: 100,
  };
  private uploadedAscentHot = false;
  private uploadedAscentHeat = -1;
  private uploadedAscentPropPct = -1;

  // Pre-allocated Float32 matrices (zero per-frame allocations)
  private readonly vehicleModelMat = new Float32Array(16);
  private readonly vehicleMvpMat = new Float32Array(16);
  private readonly csmDockedLocalMat = new Float32Array(16);
  private readonly terrainModelMat = new Float32Array(16);
  private readonly terrainMvpMat = new Float32Array(16);
  private readonly regionalModelMat = new Float32Array(16);
  private readonly regionalMvpMat = new Float32Array(16);
  private readonly moonModelMat = new Float32Array(16);
  private readonly moonMvpMat = new Float32Array(16);

  // Pre-allocated Float64 scratch vectors (zero per-frame allocations)
  private readonly structOriginScratch: Vec3Mut = [0, 0, 0];
  private readonly compDrawPosScratch: Vec3Mut = [0, 0, 0];
  private readonly moonCamRel: Vec3Mut = [0, 0, 0];
  private readonly moonProxyCenter: Vec3Mut = [0, 0, 0];
  private readonly plumeLightPosScratch: Vec3Mut = [0, 0, 0];
  private readonly plumeStartScratch: Vec3Mut = [0, 0, 0];
  private readonly plumeDirScratch: Vec3Mut = [0, 0, -1];
  private readonly packedCraterData = new Float32Array(MAX_SHADER_CRATERS * 4);
  private packedCraterCount = 0;

  constructor() {
    this.packedCraterCount = packCraterUniformData(this.terrainMeta, this.packedCraterData);
    // Constant local transform placing CG-centered CSM-107 Columbia nose-to-drogue
    // atop Eagle's +Z overhead docking hatch (180 deg flip about +Y: x'=-x, y'=y, z'=-z)
    mat4Identity(this.csmDockedLocalMat);
    this.csmDockedLocalMat[0] = -1;
    this.csmDockedLocalMat[5] = 1;
    this.csmDockedLocalMat[10] = -1;
    this.csmDockedLocalMat[12] = LM_GEOMETRY_CONSTANTS.dockingTunnelTopBodyM[0];
    this.csmDockedLocalMat[13] = LM_GEOMETRY_CONSTANTS.dockingTunnelTopBodyM[1];
    this.csmDockedLocalMat[14] = DOCKED_CSM_ORIGIN_Z_IN_LM_M;
  }

  initGpu(ctx: SceneContext): void {
    if (this.gpu) {
      this.dispose();
    }
    const { gl, linePipeline } = ctx;

    // 1. Full LM-5 Eagle (SURFACE_STAY before pyrotechnic separation)
    const fullLmLineGpu = linePipeline.createLineBuffer();
    const fullLmOccluderGpu = linePipeline.createSolidMesh(getFullLmOccluderCpu());

    // 2. Ascent-Stage-Only LM-5 Eagle (ASCENT_BURN through DOCKED_LUNAR_ORBIT)
    this.ascentLmBatch.reset();
    this.ascentLmState.apsIgnited = false;
    this.ascentLmState.apsHeatFactor = 0;
    this.ascentLmState.apsPropellantPct = 100;
    buildLmAscentWireframe(this.ascentLmBatch, this.ascentLmState);
    const ascentLmLineGpu = linePipeline.createLineBuffer();
    ascentLmLineGpu.upload(this.ascentLmBatch, gl.DYNAMIC_DRAW);
    this.uploadedAscentHot = false;
    this.uploadedAscentHeat = 0;
    this.uploadedAscentPropPct = 100;
    const ascentLmOccluderGpu = linePipeline.createSolidMesh(getAscentLmOccluderCpu());

    // 3. Static left-behind LM-5 Descent Stage resting on Tranquility Base
    const descentOnly = getDescentOnlyGeoCpu();
    const descentOnlyLineGpu = linePipeline.createLineBuffer();
    descentOnlyLineGpu.upload(descentOnly.wireframe, gl.STATIC_DRAW);
    const descentOnlyOccluderGpu = linePipeline.createSolidMesh(descentOnly.occluder);

    // 4. Static CG-centered CSM-107 Columbia companion (`zOffsetM: -5.0`)
    const csmComp = getCsmCompanionGeoCpu();
    const csmCompanionLineGpu = linePipeline.createLineBuffer();
    csmCompanionLineGpu.upload(csmComp.wireframe, gl.STATIC_DRAW);
    const csmCompanionOccluderGpu = linePipeline.createSolidMesh(csmComp.occluder);

    // 5. Full 3D Moon sphere wireframe + solid occluder for `MOON_INERTIAL`
    const moonGeo = getMoonGlobeGeoCpu();
    const moonLineGpu = linePipeline.createLineBuffer();
    moonLineGpu.upload(moonGeo.wireframe, gl.STATIC_DRAW);
    const moonOccluderGpu = linePipeline.createSolidMesh(moonGeo.occluder);

    // 6. Tranquility Base local topographic contours & regional Mare Tranquillitatis mesh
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

    // 7. Dynamic overlay & additive plume buffers
    const worldOverlayGpu = linePipeline.createLineBuffer();
    const plumeGpu = linePipeline.createLineBuffer();

    this.gpu = {
      fullLmLineGpu,
      fullLmOccluderGpu,
      ascentLmLineGpu,
      ascentLmOccluderGpu,
      descentOnlyLineGpu,
      descentOnlyOccluderGpu,
      csmCompanionLineGpu,
      csmCompanionOccluderGpu,
      moonLineGpu,
      moonOccluderGpu,
      terrainContourGpu,
      terrainCraterGpu,
      terrainOccluderGpu,
      regionalWireGpu,
      regionalCraterGpu,
      regionalOccluderGpu,
      worldOverlayGpu,
      plumeGpu,
      descentOnlyCompanion: {
        lineGpu: descentOnlyLineGpu,
        occluderGpu: descentOnlyOccluderGpu,
      },
      csmCompanion: {
        lineGpu: csmCompanionLineGpu,
        occluderGpu: csmCompanionOccluderGpu,
      },
    };
  }

  onContextLost(): void {
    this.gpu = null;
    this.terrainDirty = true;
    this.regionalDirty = true;
    this.uploadedAscentHeat = -1;
    this.uploadedAscentPropPct = -1;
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

  private syncTerrainToGpu(gl: WebGL2RenderingContext, res: LunarAscentGpu): void {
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
    res: LunarAscentGpu,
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

    const ascent = snapshot?.ascent;
    const isInertial = snapshot?.stage.frame.id === "MOON_INERTIAL";
    const isStaged = ascent
      ? ascent.staged
      : isInertial || (snapshot !== null && snapshot.phase !== "SURFACE_STAY");
    const isDocked = Boolean(ascent?.docked) || snapshot?.phase === "DOCKED_LUNAR_ORBIT";
    const vehicleAtt: Quat = snapshot ? snapshot.vehicle.attitude : IDENTITY_QUAT;
    const [nearPlaneM, farPlaneM] = getCameraStageProfile("LUNAR_ASCENT_RENDEZVOUS").computeNearFar(
      camera.mode,
      camera.distanceM
    );

    // -------------------------------------------------------------------------
    // 1. PRIMARY VEHICLE + ENVIRONMENT TRANSFORMS (ENU TERRAIN vs MCI MOON SPHERE)
    // -------------------------------------------------------------------------
    let moonProxyR = 0;
    if (!isInertial) {
      const refPosEnu: Vec3 = snapshot ? snapshot.vehicle.positionEnuM : DEFAULT_FALLBACK_POS_ENU;
      this.syncTerrainToGpu(gl, res);
      this.syncRegionalToGpu(gl, res, refPosEnu);

      if (snapshot) {
        writeStructuralOrigin(
          refPosEnu[0],
          refPosEnu[1],
          refPosEnu[2],
          vehicleAtt,
          snapshot.vehicle.mass.cgBodyM,
          this.structOriginScratch
        );
      } else {
        this.structOriginScratch[0] = DEFAULT_FALLBACK_POS_ENU[0];
        this.structOriginScratch[1] = DEFAULT_FALLBACK_POS_ENU[1];
        this.structOriginScratch[2] = DEFAULT_FALLBACK_POS_ENU[2];
      }
      mat4ModelBodyToCamRel(
        this.structOriginScratch,
        vehicleAtt,
        camera.positionEnuM,
        this.vehicleModelMat
      );
      mat4Multiply(viewProjMat, this.vehicleModelMat, this.vehicleMvpMat);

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
    } else {
      // MOON_INERTIAL: Vehicle CG sits at [0, 0, 0] in vehicle-relative coordinates
      const originMci: Vec3 = snapshot ? snapshot.vehicle.positionEnuM : DEFAULT_MCI_POS;
      const camPosRel = camera.positionEnuM;

      if (snapshot) {
        writeStructuralOrigin(
          0,
          0,
          0,
          vehicleAtt,
          snapshot.vehicle.mass.cgBodyM,
          this.structOriginScratch
        );
      } else {
        this.structOriginScratch[0] = 0;
        this.structOriginScratch[1] = 0;
        this.structOriginScratch[2] = 0;
      }
      mat4ModelBodyToCamRel(this.structOriginScratch, vehicleAtt, camPosRel, this.vehicleModelMat);
      mat4Multiply(viewProjMat, this.vehicleModelMat, this.vehicleMvpMat);

      // Full 3D Moon sphere centered at MCI [0, 0, 0] -> camera-relative = -originMci - camPosRel
      this.moonCamRel[0] = -originMci[0] - camPosRel[0];
      this.moonCamRel[1] = -originMci[1] - camPosRel[1];
      this.moonCamRel[2] = -originMci[2] - camPosRel[2];

      const baseClearanceM =
        camera.mode === "COCKPIT_LPD"
          ? 80
          : camera.distanceM > 50_000
            ? camera.distanceM * 1.8
            : Math.max(120, camera.distanceM * 4.5);

      // Keep undocked CSM-107 Columbia & near-field rendezvous/RR overlays (<= 4 km, e.g. TPF_BRAKING)
      // strictly in front of the proxy Moon occluder while staying below 85% of true surface altitude
      let effectiveClearanceM = baseClearanceM;
      if (!isDocked && snapshot?.companionBodies) {
        const comps = snapshot.companionBodies;
        for (let i = 0; i < comps.length; i++) {
          const comp = comps[i];
          if (comp.docked || !isCsmCompanion(comp)) {
            continue;
          }
          const cdx = comp.positionM[0] - originMci[0];
          const cdy = comp.positionM[1] - originMci[1];
          const cdz = comp.positionM[2] - originMci[2];
          const csmRangeM = Math.hypot(cdx, cdy, cdz);
          if (Number.isFinite(csmRangeM) && csmRangeM > 0 && csmRangeM <= 4_000) {
            const trueSurfaceAltM = Math.max(
              0,
              Math.hypot(this.moonCamRel[0], this.moonCamRel[1], this.moonCamRel[2]) - MOON_RADIUS
            );
            const desiredClearanceM = Math.min(6_000, Math.max(baseClearanceM, csmRangeM * 1.35));
            effectiveClearanceM = Math.min(
              desiredClearanceM,
              Math.max(baseClearanceM, trueSurfaceAltM * 0.85)
            );
          }
          break;
        }
      }

      moonProxyR = computeAngularPreservingBodyProxy(
        this.moonCamRel,
        MOON_RADIUS,
        farPlaneM,
        this.moonProxyCenter,
        nearPlaneM,
        effectiveClearanceM
      );
      const simTimeSec = snapshot ? snapshot.simTimeSec : nowMs * 0.001;
      const moonYawRad = simTimeSec * MOON_OMEGA;
      writeScaledRotZTranslationMat4(
        this.moonProxyCenter[0],
        this.moonProxyCenter[1],
        this.moonProxyCenter[2],
        moonProxyR,
        moonYawRad,
        this.moonModelMat
      );
      mat4Multiply(viewProjMat, this.moonModelMat, this.moonMvpMat);
    }

    // -------------------------------------------------------------------------
    // 2. PRIMARY VEHICLE WIREFRAME (COMPLETE LM-5 vs ASCENT-STAGE-ONLY)
    // -------------------------------------------------------------------------
    let activeVehicleLineGpu: GpuLineBuffer;
    let activeVehicleOccluderGpu: GpuSolidMesh;

    if (!isStaged) {
      // SURFACE_STAY: render complete LM-5 Eagle (Ascent + Descent Stage with deployed legs)
      if (snapshot) {
        this.fullLmState.dps = snapshot.vehicle.dps;
        this.fullLmState.propellant = snapshot.vehicle.propellant;
        this.fullLmState.legs =
          snapshot.vehicle.legs.length === 4 ? snapshot.vehicle.legs : this.defaultLmState.legs;
        this.fullLmState.rcsJets = snapshot.vehicle.rcsJets;
        this.fullLmState.radarAntennaPosition = snapshot.vehicle.radar.antennaPosition;
        this.fullLmState.showContactProbes = overlays.contactProbes;
        this.fullLmState.gearDeployFrac = 1;
      } else {
        this.fullLmState.dps = this.defaultLmState.dps;
        this.fullLmState.propellant = this.defaultLmState.propellant;
        this.fullLmState.legs = this.defaultLmState.legs;
        this.fullLmState.rcsJets = this.defaultLmState.rcsJets;
        this.fullLmState.radarAntennaPosition = this.defaultLmState.radarAntennaPosition;
        this.fullLmState.showContactProbes = overlays.contactProbes;
        this.fullLmState.gearDeployFrac = 1;
      }
      this.fullLmBatch.reset();
      buildLmWireframe(this.fullLmBatch, this.fullLmState);
      res.fullLmLineGpu.upload(this.fullLmBatch, gl.DYNAMIC_DRAW);
      activeVehicleLineGpu = res.fullLmLineGpu;
      activeVehicleOccluderGpu = res.fullLmOccluderGpu;
    } else {
      // ASCENT_BURN through DOCKED_LUNAR_ORBIT: render ONLY LM-5 Eagle Ascent Stage + RS-18 APS bell
      const apsHot = Boolean(ascent?.apsIgnited) || Boolean(snapshot?.vehicle.dps.ignited);
      const apsHeat = apsHot ? 1.0 : 0.0;
      const apsPropPct = clamp(
        ascent?.apsPropellantPct ?? snapshot?.vehicle.propellant.dpsPropellantPct ?? 100,
        0,
        100
      );
      if (
        apsHot !== this.uploadedAscentHot ||
        Math.abs(apsHeat - this.uploadedAscentHeat) > 1e-3 ||
        Math.abs(apsPropPct - this.uploadedAscentPropPct) > 0.5
      ) {
        this.ascentLmState.apsIgnited = apsHot;
        this.ascentLmState.apsHeatFactor = apsHeat;
        this.ascentLmState.apsPropellantPct = apsPropPct;
        this.ascentLmBatch.reset();
        buildLmAscentWireframe(this.ascentLmBatch, this.ascentLmState);
        res.ascentLmLineGpu.upload(this.ascentLmBatch, gl.DYNAMIC_DRAW);
        this.uploadedAscentHot = apsHot;
        this.uploadedAscentHeat = apsHeat;
        this.uploadedAscentPropPct = apsPropPct;
      }
      activeVehicleLineGpu = res.ascentLmLineGpu;
      activeVehicleOccluderGpu = res.ascentLmOccluderGpu;
    }

    // -------------------------------------------------------------------------
    // 3. COMPANION BODIES (LEFT-BEHIND DESCENT STAGE + LIVE CSM-107 COLUMBIA)
    // -------------------------------------------------------------------------
    let drewDescentStage = false;
    let drewCsm = false;
    const maxDrawDistM = farPlaneM * 0.78;
    const originMci: Vec3 = snapshot ? snapshot.vehicle.positionEnuM : DEFAULT_MCI_POS;
    const companions = snapshot?.companionBodies;

    if (companions && companions.length > 0) {
      for (let i = 0; i < companions.length; i++) {
        const comp = companions[i];

        if (isDescentStageCompanion(comp)) {
          // Left-behind Descent Stage on Tranquility Base (only visible in ENU once staged)
          if (!isStaged || isInertial || drewDescentStage) {
            continue;
          }
          const dx = comp.positionM[0] - camera.positionEnuM[0];
          const dy = comp.positionM[1] - camera.positionEnuM[1];
          const dz = comp.positionM[2] - camera.positionEnuM[2];
          if (!Number.isFinite(dx) || !Number.isFinite(dy) || !Number.isFinite(dz)) {
            continue;
          }
          const distM = Math.hypot(dx, dy, dz);
          if (distM > maxDrawDistM) {
            continue;
          }
          const slot = drawLists.acquireCompanionSlot(res.descentOnlyCompanion);
          mat4ModelBodyToCamRel(comp.positionM, comp.attitude, camera.positionEnuM, slot.modelMat);
          mat4Multiply(viewProjMat, slot.modelMat, slot.mvp);
          drewDescentStage = true;
          continue;
        }

        if (isCsmCompanion(comp)) {
          if (drewCsm) {
            continue;
          }
          if (comp.docked || isDocked) {
            // Hard-docked nose-to-drogue atop Eagle's +Z overhead docking hatch!
            const slot = drawLists.acquireCompanionSlot(res.csmCompanion);
            mat4Multiply(this.vehicleModelMat, this.csmDockedLocalMat, slot.modelMat);
            mat4Multiply(viewProjMat, slot.modelMat, slot.mvp);
            drewCsm = true;
            continue;
          }

          if (isInertial) {
            // Exact Float64 subtraction in MCI before narrowing to Float32!
            const dx = comp.positionM[0] - originMci[0];
            const dy = comp.positionM[1] - originMci[1];
            const dz = comp.positionM[2] - originMci[2];
            if (!Number.isFinite(dx) || !Number.isFinite(dy) || !Number.isFinite(dz)) {
              continue;
            }
            const distFromCam = Math.hypot(
              dx - camera.positionEnuM[0],
              dy - camera.positionEnuM[1],
              dz - camera.positionEnuM[2]
            );
            if (distFromCam > maxDrawDistM && distFromCam > 1) {
              const s = maxDrawDistM / distFromCam;
              this.compDrawPosScratch[0] =
                camera.positionEnuM[0] + (dx - camera.positionEnuM[0]) * s;
              this.compDrawPosScratch[1] =
                camera.positionEnuM[1] + (dy - camera.positionEnuM[1]) * s;
              this.compDrawPosScratch[2] =
                camera.positionEnuM[2] + (dz - camera.positionEnuM[2]) * s;
            } else {
              this.compDrawPosScratch[0] = dx;
              this.compDrawPosScratch[1] = dy;
              this.compDrawPosScratch[2] = dz;
            }
          } else {
            // Overhead CSM-107 Columbia in Tranquility Base ENU
            const dx = comp.positionM[0] - camera.positionEnuM[0];
            const dy = comp.positionM[1] - camera.positionEnuM[1];
            const dz = comp.positionM[2] - camera.positionEnuM[2];
            if (!Number.isFinite(dx) || !Number.isFinite(dy) || !Number.isFinite(dz)) {
              continue;
            }
            const distM = Math.hypot(dx, dy, dz);
            if (distM > maxDrawDistM && distM > 1) {
              const s = maxDrawDistM / distM;
              this.compDrawPosScratch[0] = camera.positionEnuM[0] + dx * s;
              this.compDrawPosScratch[1] = camera.positionEnuM[1] + dy * s;
              this.compDrawPosScratch[2] = camera.positionEnuM[2] + dz * s;
            } else {
              this.compDrawPosScratch[0] = comp.positionM[0];
              this.compDrawPosScratch[1] = comp.positionM[1];
              this.compDrawPosScratch[2] = comp.positionM[2];
            }
          }

          const slot = drawLists.acquireCompanionSlot(res.csmCompanion);
          mat4ModelBodyToCamRel(
            this.compDrawPosScratch,
            comp.attitude,
            camera.positionEnuM,
            slot.modelMat
          );
          mat4Multiply(viewProjMat, slot.modelMat, slot.mvp);
          drewCsm = true;
        }
      }
    }

    // Fallback: render left-behind Descent Stage from `ascent.descentStagePosEnuM` if not in companionBodies
    if (isStaged && !isInertial && !drewDescentStage && ascent?.descentStagePosEnuM) {
      const dsPos = ascent.descentStagePosEnuM;
      const dx = dsPos[0] - camera.positionEnuM[0];
      const dy = dsPos[1] - camera.positionEnuM[1];
      const dz = dsPos[2] - camera.positionEnuM[2];
      if (
        Number.isFinite(dx) &&
        Number.isFinite(dy) &&
        Number.isFinite(dz) &&
        Math.hypot(dx, dy, dz) <= maxDrawDistM
      ) {
        const slot = drawLists.acquireCompanionSlot(res.descentOnlyCompanion);
        mat4ModelBodyToCamRel(dsPos, IDENTITY_QUAT, camera.positionEnuM, slot.modelMat);
        mat4Multiply(viewProjMat, slot.modelMat, slot.mvp);
      }
    }

    // Fallback: render mated CSM-107 Columbia when docked even if companionBodies omitted it
    if (isInertial && isDocked && !drewCsm) {
      const slot = drawLists.acquireCompanionSlot(res.csmCompanion);
      mat4Multiply(this.vehicleModelMat, this.csmDockedLocalMat, slot.modelMat);
      mat4Multiply(viewProjMat, slot.modelMat, slot.mvp);
    }

    // -------------------------------------------------------------------------
    // 4. DYNAMIC OVERLAYS (MOON LIMB RING, RR BEAM, DOCKING CORRIDOR, PLUMES)
    // -------------------------------------------------------------------------
    this.worldOverlayBatch.reset();
    this.plumeBatch.reset();

    if (isInertial && overlays.terrainContours && moonProxyR > 0) {
      pushCelestialLimbRing(
        this.worldOverlayBatch,
        this.moonProxyCenter,
        moonProxyR,
        PALETTE.moonGlobeLimb,
        1.55,
        0.58
      );
    }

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
    drawLists.bloomIntensity = 0.92;

    // Lighting context: Tranquility grazing Sun (ENU) or lunar-orbital inertial Sun + Moon eclipse (MCI)
    const timeSec = nowMs * 0.001;
    if (!isInertial) {
      drawLists.setSunLighting(TRANQUILITY_SUN_DIR_ENU, 1.0);
      drawLists.setAmbientBounce(0.32, 0.42, 0.56, 0.16);
      drawLists.setCraterData(this.packedCraterData, this.packedCraterCount);
    } else {
      const moonSunVis = computePlanetaryEclipseFactor(
        originMci,
        MOON_ORIGIN_MCI,
        MOON_RADIUS,
        APOLLO11_SUN_DIR_ECI
      );
      drawLists.setSunLighting(APOLLO11_SUN_DIR_ECI, moonSunVis);
      drawLists.setAmbientBounce(0.24, 0.36, 0.54, 0.15);

      if (activeGraphics.rayMarchedAtmosphere && moonProxyR > 0) {
        drawLists.pushAtmosphere(
          this.moonProxyCenter,
          moonProxyR,
          moonProxyR * 1.045,
          APOLLO11_SUN_DIR_ECI,
          ATMOSPHERE_KIND.MOON_EARTHSHINE_LIMB,
          0.8,
          0
        );
      }
    }
    drawLists.lighting.timeSec = timeSec;

    // Dynamic RS-18 APS plume spill light & volumetric vacuum bell plume
    const apsPlumeActive =
      overlays.thrustAndRcsPlumes &&
      isStaged &&
      (Boolean(ascent?.apsIgnited) || Boolean(snapshot?.vehicle.dps.ignited));
    if (apsPlumeActive) {
      transformPointMat4Into(this.vehicleModelMat, 0, 0, -1.6, this.plumeLightPosScratch);
      drawLists.setPlumeLight(
        this.plumeLightPosScratch[0],
        this.plumeLightPosScratch[1],
        this.plumeLightPosScratch[2],
        1.0,
        0.62,
        0.24,
        1.15,
        35
      );
      if (activeGraphics.volumetricPlumes) {
        transformPointMat4Into(
          this.vehicleModelMat,
          LM_GEOMETRY_CONSTANTS.apsNozzleExitBodyM[0],
          LM_GEOMETRY_CONSTANTS.apsNozzleExitBodyM[1],
          LM_GEOMETRY_CONSTANTS.apsNozzleExitBodyM[2],
          this.plumeStartScratch
        );
        transformDirMat4Into(this.vehicleModelMat, 0, 0, -1, this.plumeDirScratch);
        const slot = drawLists.acquireVolumetricSlot();
        if (
          buildOrientedPlumeBoxTransform(
            this.plumeStartScratch[0],
            this.plumeStartScratch[1],
            this.plumeStartScratch[2],
            this.plumeDirScratch[0],
            this.plumeDirScratch[1],
            this.plumeDirScratch[2],
            9.5,
            2.3,
            viewProjMat,
            slot.modelMat,
            slot.invModelMat,
            slot.mvp
          )
        ) {
          slot.kind = VOLUMETRIC_KIND.ROCKET_PLUME_VACUUM;
          slot.intensity = 0.96;
          slot.atmoDensity = 0;
          slot.coreColor[0] = 1.0;
          slot.coreColor[1] = 0.94;
          slot.coreColor[2] = 0.84;
          slot.outerColor[0] = 1.0;
          slot.outerColor[1] = 0.46;
          slot.outerColor[2] = 0.34;
          slot.nozzleRadiusFrac = 0.18;
          slot.timeSec = timeSec;
        }
      }
    }

    // =========================================================================
    // PASS 1 (+ Pass 4 depth pre-pass): Lit Dark Technical Surfaces & Occluders
    // =========================================================================
    if (!isInertial) {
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
    } else {
      drawLists.pushOccluder(
        res.moonOccluderGpu,
        this.moonMvpMat,
        this.moonModelMat,
        SURFACE_MATERIAL_KIND.MOON_GLOBE,
        RIM_RGB.moon,
        0.52,
        true,
        SILHOUETTE_RGBA.moon,
        1.25
      );
    }
    if (!isCockpit) {
      drawLists.pushOccluder(
        activeVehicleOccluderGpu,
        this.vehicleMvpMat,
        this.vehicleModelMat,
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
          item.gpu === res.csmCompanion ? RIM_RGB.vehicle : RIM_RGB.lm,
          0.48,
          true,
          SILHOUETTE_RGBA.vehicle,
          1.25
        );
      }
    }

    // =========================================================================
    // PASS 2: Chimera X-Ray Back-Edges
    // =========================================================================
    if (!isInertial) {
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
    } else if (overlays.terrainContours) {
      drawLists.pushXrayLine(res.moonLineGpu, this.moonMvpMat, 0.72, 0, 0.11, XRAY_RGB.moon, 0.85);
    }
    if (!isCockpit) {
      drawLists.pushXrayLine(
        activeVehicleLineGpu,
        this.vehicleMvpMat,
        0.84,
        isInertial ? 0.00004 : 0.0001,
        0.15,
        XRAY_RGB.lm,
        0.78
      );
    }
    for (let i = 0; i < drawLists.companionCount; i++) {
      const item = drawLists.companions[i];
      if (item.gpu) {
        const xrayCol = item.gpu === res.csmCompanion ? XRAY_RGB.csm : XRAY_RGB.lm;
        drawLists.pushXrayLine(item.gpu.lineGpu, item.mvp, 0.84, 0.00004, 0.14, xrayCol, 0.78);
      }
    }

    // =========================================================================
    // PASS 3: Front Primary Crisp Edges + Additive Plumes
    // =========================================================================
    if (!isInertial) {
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
    } else if (overlays.terrainContours) {
      drawLists.pushFrontLine(res.moonLineGpu, this.moonMvpMat, 0);
    }

    drawLists.pushFrontLine(res.worldOverlayGpu, viewProjMat, isInertial ? 0 : 0.00008);
    drawLists.pushFrontLine(
      activeVehicleLineGpu,
      this.vehicleMvpMat,
      isInertial ? 0.00003 : 0.00008
    );
    for (let i = 0; i < drawLists.companionCount; i++) {
      const item = drawLists.companions[i];
      if (item.gpu) {
        drawLists.pushFrontLine(item.gpu.lineGpu, item.mvp, 0.00003);
      }
    }

    if (res.plumeGpu.segmentCount > 0) {
      drawLists.pushAdditiveLine(res.plumeGpu, viewProjMat, isInertial ? 0.00002 : 0.00005);
    }

    // =========================================================================
    // PASS 4: Half-Res HDR Bloom Emissive Extraction
    // =========================================================================
    if (!isInertial) {
      if (overlays.terrainContours) {
        if (this.regionalPatch) {
          drawLists.pushBloomLine(res.regionalCraterGpu, this.regionalMvpMat);
        }
        drawLists.pushBloomLine(res.terrainContourGpu, this.terrainMvpMat);
      }
      if (overlays.craterLabels) {
        drawLists.pushBloomLine(res.terrainCraterGpu, this.terrainMvpMat);
      }
    } else if (overlays.terrainContours) {
      drawLists.pushBloomLine(res.moonLineGpu, this.moonMvpMat);
    }

    drawLists.pushBloomLine(res.worldOverlayGpu, viewProjMat);
    drawLists.pushBloomLine(activeVehicleLineGpu, this.vehicleMvpMat);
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
    this.gpu.fullLmLineGpu.dispose();
    this.gpu.fullLmOccluderGpu.dispose();
    this.gpu.ascentLmLineGpu.dispose();
    this.gpu.ascentLmOccluderGpu.dispose();
    this.gpu.descentOnlyLineGpu.dispose();
    this.gpu.descentOnlyOccluderGpu.dispose();
    this.gpu.csmCompanionLineGpu.dispose();
    this.gpu.csmCompanionOccluderGpu.dispose();
    this.gpu.moonLineGpu.dispose();
    this.gpu.moonOccluderGpu.dispose();
    this.gpu.terrainContourGpu.dispose();
    this.gpu.terrainCraterGpu.dispose();
    this.gpu.terrainOccluderGpu.dispose();
    this.gpu.regionalWireGpu.dispose();
    this.gpu.regionalCraterGpu.dispose();
    this.gpu.regionalOccluderGpu.dispose();
    this.gpu.worldOverlayGpu.dispose();
    this.gpu.plumeGpu.dispose();
    this.gpu = null;
    this.uploadedAscentHeat = -1;
    this.uploadedAscentPropPct = -1;
  }
}
