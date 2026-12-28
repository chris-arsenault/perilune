/**
 * Apollo 11 Stage 5: TEI, Reentry & Splashdown (`TEI_REENTRY_SPLASHDOWN`) `SceneDriver`.
 *
 * Seamlessly renders BOTH reference frames across the complete return-to-Earth
 * flight profile with ZERO per-frame heap allocations in `prepareFrame`:
 *   1. `EARTH_INERTIAL` (`LM_JETTISON`, `TEI_BURN`, `TRANSEARTH_COAST`, `MCC_RETURN_BURN`,
 *      `SM_JETTISON`):
 *      - Float64 vehicle-centered origin shifting (`originEci = vehicle.positionEnuM`) for
 *        zero Float32 wireframe jitter across the 384,400 km transearth corridor.
 *      - Before `reentry.smJettisoned === true`: full **CSM-107 Columbia** with live glowing
 *        AJ10-137 SPS vacuum bell (`reentry.spsIgnited`) + 16-jet SM RCS plumes + drifting
 *        `lm-ascent-jettisoned` (`LM_EAGLE_ASCENT`) companion!
 *      - Once `reentry.smJettisoned === true`: primary vehicle switches cleanly to CG-centered
 *        **CM-107 Command Module Solo**, with jettisoned **Service Module Only** (`sm-jettisoned`)
 *        drifting away in `companionBodies`!
 *      - Dual 3D angular-size-preserving **Earth & Moon globes** with solid matte-void occluders
 *        and view-aligned atmospheric/horizon limb halos so deep-space stars never leak!
 *   2. `EARTH_RECOVERY_ENU` (`ENTRY_INTERFACE`, `ENTRY_PLASMA`, `DROGUE_DEPLOY`,
 *      `MAIN_CHUTES`, `SPLASHDOWN`):
 *      - Primary vehicle: **CM-107 Command Module Solo** with live heated AVCOAT aft shield.
 *      - **Hypersonic Plasma Bow Shock & Ionized Wake** (`reentry.plasmaIntensity > 0.01`)
 *        rendered via additive HDR bloom (`plumeBatch`).
 *      - **Earth Landing System (ELS) Parachutes**: 2 conical ribbon drogues & 3 huge 25.4 m
 *        Ringsail main parachutes smoothly inflating and cutting away cleanly on splashdown!
 *      - **Curved Earth Atmospheric Horizon + Pacific Ocean Recovery Grid + USS Hornet (CV-12)**
 *        carrier silhouette + watertight Earth sphere-cap occluder!
 */

import {
  DEG_TO_RAD,
  EARTH_MOON_DISTANCE_M,
  EARTH_RADIUS,
  IDENTITY_QUAT,
  MOON_RADIUS,
  TRANQUILITY_TERRAIN_META,
  type CameraState,
  type CompanionBodyState,
  type GraphicsSettings,
  type MissionStageId,
  type ObservatorySnapshot,
  type Quat,
  type RenderOverlayFlags,
  type Vec3,
} from "../../contracts";
import { buildDynamicOverlays, pushKspMapBodyMarker } from "../dynamicOverlay";
import {
  buildEarthGlobeGeometry,
  buildMoonGlobeGeometry,
  pushCelestialLimbRing,
  type CelestialBodyGeometry,
} from "../geometry/celestialBodyGeometry";
import {
  appendPacificAtmosphericHorizon,
  buildCmSoloGeometry,
  buildSmOnlyGeometry,
  getCachedPacificRecoveryGeometry,
  pushElsParachutes,
  pushEntryPlasmaBowShock,
  type PacificRecoveryGeometry,
} from "../geometry/cmReentryGeometry";
import {
  CSM_GEOMETRY_CONSTANTS,
  buildCsmStaticGeometry,
  buildSpsBellDynamicGeometry,
  type CsmAssemblyGeometry,
} from "../geometry/csmGeometry";
import { buildLmAscentStageGeometry, type LmStageAssemblyGeometry } from "../geometry/lmGeometry";
import {
  APOLLO11_SUN_DIR_ECI,
  PACIFIC_DAWN_SUN_DIR_ENU,
  computeCislunarSunVisibility,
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
  mat4Perspective,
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

interface CmReentryGpu {
  readonly csmLineGpu: GpuLineBuffer;
  readonly csmOccluderGpu: GpuSolidMesh;
  readonly spsBellLineGpu: GpuLineBuffer;
  readonly cmSoloLineGpu: GpuLineBuffer;
  readonly cmSoloOccluderGpu: GpuSolidMesh;
  readonly smOnlyLineGpu: GpuLineBuffer;
  readonly smOnlyOccluderGpu: GpuSolidMesh;
  readonly lmAscentLineGpu: GpuLineBuffer;
  readonly lmAscentOccluderGpu: GpuSolidMesh;
  readonly earthLineGpu: GpuLineBuffer;
  readonly earthOccluderGpu: GpuSolidMesh;
  readonly moonLineGpu: GpuLineBuffer;
  readonly moonOccluderGpu: GpuSolidMesh;
  readonly pacificLineGpu: GpuLineBuffer;
  readonly pacificOccluderGpu: GpuSolidMesh;
  readonly backdropOverlayGpu: GpuLineBuffer;
  readonly worldOverlayGpu: GpuLineBuffer;
  readonly plumeGpu: GpuLineBuffer;
  readonly smOnlyCompanion: CompanionGpuEntry;
  readonly lmAscentCompanion: CompanionGpuEntry;
}

const DEFAULT_ECI_POS: Vec3 = [EARTH_MOON_DISTANCE_M - MOON_RADIUS - 110_000, 0, 0];
const DEFAULT_MOON_POS_ECI: Vec3 = [EARTH_MOON_DISTANCE_M, 0, 0];
const DEFAULT_RECOVERY_POS_ENU: Vec3 = [0, 0, 500];
const DEFAULT_CSM_CG_BODY: Vec3 = [0, 0, 5.0];
const DEFAULT_CM_CG_BODY: Vec3 = [-0.18, 0, -0.35];
const ZERO_CG_BODY: Vec3 = [0, 0, 0];

/** Earth sidereal angular rotation rate (rad / s). */
const EARTH_ROT_RATE_RAD_S = (2 * Math.PI) / 86_164.09;

// Cached static CPU geometries shared across scene instances (zero rebuild cost)
let cachedCsmGeo: CsmAssemblyGeometry | null = null;
let cachedCmSoloOccluder: SolidMeshData | null = null;
let cachedSmOnlyGeo: CsmAssemblyGeometry | null = null;
let cachedLmAscentGeo: LmStageAssemblyGeometry | null = null;
let cachedEarthGlobeGeo: CelestialBodyGeometry | null = null;
let cachedMoonGlobeGeo: CelestialBodyGeometry | null = null;

function getCsmGeoCpu(): CsmAssemblyGeometry {
  if (!cachedCsmGeo) {
    cachedCsmGeo = buildCsmStaticGeometry({ highGainDeployed: true });
  }
  return cachedCsmGeo;
}

function getCmSoloOccluderCpu(): SolidMeshData {
  if (!cachedCmSoloOccluder) {
    const dummyBatch = new LineSegmentBatch(64);
    const occ = new SolidMeshBuilder();
    buildCmSoloGeometry(dummyBatch, occ, 0);
    cachedCmSoloOccluder = occ.build();
  }
  return cachedCmSoloOccluder;
}

function getSmOnlyGeoCpu(): CsmAssemblyGeometry {
  if (!cachedSmOnlyGeo) {
    const batch = new LineSegmentBatch(1536);
    const occ = new SolidMeshBuilder();
    buildSmOnlyGeometry(batch, occ);
    cachedSmOnlyGeo = { wireframe: batch, occluder: occ.build() };
  }
  return cachedSmOnlyGeo;
}

function getLmAscentGeoCpu(): LmStageAssemblyGeometry {
  if (!cachedLmAscentGeo) {
    cachedLmAscentGeo = buildLmAscentStageGeometry({
      apsIgnited: false,
      apsHeatFactor: 0,
      apsPropellantPct: 0,
    });
  }
  return cachedLmAscentGeo;
}

function getEarthGlobeGeoCpu(): CelestialBodyGeometry {
  if (!cachedEarthGlobeGeo) {
    cachedEarthGlobeGeo = buildEarthGlobeGeometry();
  }
  return cachedEarthGlobeGeo;
}

function getMoonGlobeGeoCpu(): CelestialBodyGeometry {
  if (!cachedMoonGlobeGeo) {
    cachedMoonGlobeGeo = buildMoonGlobeGeometry();
  }
  return cachedMoonGlobeGeo;
}

/** Determine whether `snapshot` is operating in `EARTH_RECOVERY_ENU` (atmospheric entry/chutes/splashdown). */
function isRecoveryEnuSnapshot(snapshot: ObservatorySnapshot | null): boolean {
  if (!snapshot) {
    return false;
  }
  if (snapshot.stage?.frame?.id === "EARTH_RECOVERY_ENU") {
    return true;
  }
  if (snapshot.stage?.frame?.id === "EARTH_INERTIAL") {
    return false;
  }
  const phase = snapshot.phase;
  return (
    phase === "ENTRY_INTERFACE" ||
    phase === "ENTRY_PLASMA" ||
    phase === "DROGUE_DEPLOY" ||
    phase === "MAIN_CHUTES" ||
    phase === "SPLASHDOWN"
  );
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

/** Write `out = basePos - quatRotate(q, cgBody)` in-place (zero allocations). */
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

/**
 * SceneDriver for Apollo 11 Stage 5: TEI, Reentry & Splashdown (`TEI_REENTRY_SPLASHDOWN`).
 */
export class CmReentryScene implements SceneDriver {
  readonly stageId: MissionStageId = "TEI_REENTRY_SPLASHDOWN";

  private gpu: CmReentryGpu | null = null;
  private pacificGeo: PacificRecoveryGeometry | null = null;

  // Reusable per-frame CPU line batches (zero allocations once warmed up)
  private readonly spsBellBatch = new LineSegmentBatch(256);
  private readonly cmSoloBatch = new LineSegmentBatch(1024);
  private readonly backdropOverlayBatch = new LineSegmentBatch(256);
  private readonly worldOverlayBatch = new LineSegmentBatch(4096);
  private readonly plumeBatch = new LineSegmentBatch(4096);

  private uploadedCmHeatIntensity = -1;
  private uploadedSpsIgnited = false;
  private uploadedSpsInit = false;

  // Pre-allocated Float32 matrices (zero per-frame allocations)
  private readonly vehicleModelMat = new Float32Array(16);
  private readonly vehicleMvpMat = new Float32Array(16);
  private readonly lmDockedLocalMat = new Float32Array(16);
  private readonly earthModelMat = new Float32Array(16);
  private readonly earthMvpMat = new Float32Array(16);
  private readonly moonModelMat = new Float32Array(16);
  private readonly moonMvpMat = new Float32Array(16);
  private readonly pacificModelMat = new Float32Array(16);
  private readonly pacificMvpMat = new Float32Array(16);

  // Pre-allocated Float64 scratch vectors (zero per-frame allocations)
  private readonly structOriginScratch: Vec3Mut = [0, 0, 0];
  private readonly compVehRel: Vec3Mut = [0, 0, 0];
  private readonly earthCamRel: Vec3Mut = [0, 0, 0];
  private readonly moonCamRel: Vec3Mut = [0, 0, 0];
  private readonly cmPosCamRel: Vec3Mut = [0, 0, 0];
  private readonly velDirScratch: Vec3Mut = [0, 0, -1];
  private readonly chuteUpScratch: Vec3Mut = [0, 0, 1];
  private readonly plumeLightPosScratch: Vec3Mut = [0, 0, 0];
  private readonly plumeStartScratch: Vec3Mut = [0, 0, 0];
  private readonly plumeDirScratch: Vec3Mut = [0, 0, -1];
  private readonly earthRecoveryCenterScratch: Vec3Mut = [0, 0, 0];

  constructor() {
    // Constant local transform placing docked LM-5 Ascent Stage nose-to-nose flush
    // at CSM-107's forward docking collar (`[-0.18, 0, 12.90]`, 180 deg flip about +Y)
    mat4Identity(this.lmDockedLocalMat);
    this.lmDockedLocalMat[0] = -1;
    this.lmDockedLocalMat[5] = 1;
    this.lmDockedLocalMat[10] = -1;
    this.lmDockedLocalMat[12] = CSM_GEOMETRY_CONSTANTS.lmDockedOriginBodyM[0];
    this.lmDockedLocalMat[13] = CSM_GEOMETRY_CONSTANTS.lmDockedOriginBodyM[1];
    this.lmDockedLocalMat[14] = CSM_GEOMETRY_CONSTANTS.lmDockedOriginBodyM[2];
  }

  initGpu(ctx: SceneContext): void {
    if (this.gpu) {
      this.dispose();
    }
    const { gl, linePipeline } = ctx;

    // 1. Full CSM-107 Columbia (LM_JETTISON -> TEI_BURN -> TRANSEARTH_COAST -> MCC_RETURN_BURN)
    const csmGeo = getCsmGeoCpu();
    const csmLineGpu = linePipeline.createLineBuffer();
    csmLineGpu.upload(csmGeo.wireframe, gl.STATIC_DRAW);
    const csmOccluderGpu = linePipeline.createSolidMesh(csmGeo.occluder);

    // 2. Dynamic AJ10-137 SPS nozzle bell
    this.spsBellBatch.reset();
    buildSpsBellDynamicGeometry(this.spsBellBatch, 0, 0, false, 0);
    const spsBellLineGpu = linePipeline.createLineBuffer();
    spsBellLineGpu.upload(this.spsBellBatch, gl.DYNAMIC_DRAW);
    this.uploadedSpsIgnited = false;
    this.uploadedSpsInit = true;

    // 3. CG-centered CM-107 Command Module Solo (SM_JETTISON -> ENTRY -> CHUTES -> SPLASHDOWN)
    this.cmSoloBatch.reset();
    buildCmSoloGeometry(this.cmSoloBatch, null, 0);
    const cmSoloLineGpu = linePipeline.createLineBuffer();
    cmSoloLineGpu.upload(this.cmSoloBatch, gl.DYNAMIC_DRAW);
    this.uploadedCmHeatIntensity = 0;
    const cmSoloOccluderGpu = linePipeline.createSolidMesh(getCmSoloOccluderCpu());

    // 4. Jettisoned Service Module Only companion (`sm-jettisoned`)
    const smOnlyGeo = getSmOnlyGeoCpu();
    const smOnlyLineGpu = linePipeline.createLineBuffer();
    smOnlyLineGpu.upload(smOnlyGeo.wireframe, gl.STATIC_DRAW);
    const smOnlyOccluderGpu = linePipeline.createSolidMesh(smOnlyGeo.occluder);

    // 5. Jettisoned LM-5 Ascent Stage companion (`lm-ascent-jettisoned`)
    const lmAscentGeo = getLmAscentGeoCpu();
    const lmAscentLineGpu = linePipeline.createLineBuffer();
    lmAscentLineGpu.upload(lmAscentGeo.wireframe, gl.STATIC_DRAW);
    const lmAscentOccluderGpu = linePipeline.createSolidMesh(lmAscentGeo.occluder);

    // 6. Dual-body Earth & Moon globes for `EARTH_INERTIAL`
    const earthGeo = getEarthGlobeGeoCpu();
    const earthLineGpu = linePipeline.createLineBuffer();
    earthLineGpu.upload(earthGeo.wireframe, gl.STATIC_DRAW);
    const earthOccluderGpu = linePipeline.createSolidMesh(earthGeo.occluder);

    const moonGeo = getMoonGlobeGeoCpu();
    const moonLineGpu = linePipeline.createLineBuffer();
    moonLineGpu.upload(moonGeo.wireframe, gl.STATIC_DRAW);
    const moonOccluderGpu = linePipeline.createSolidMesh(moonGeo.occluder);

    // 7. Static Pacific Ocean Recovery Zone + Curved Earth Occluder + USS Hornet (CV-12)
    this.pacificGeo = getCachedPacificRecoveryGeometry();
    const pacificLineGpu = linePipeline.createLineBuffer();
    pacificLineGpu.upload(this.pacificGeo.wireframe, gl.STATIC_DRAW);
    const pacificOccluderGpu = linePipeline.createSolidMesh(this.pacificGeo.occluder, false);

    // 8. Dynamic overlay & additive plume/plasma buffers
    const backdropOverlayGpu = linePipeline.createLineBuffer();
    const worldOverlayGpu = linePipeline.createLineBuffer();
    const plumeGpu = linePipeline.createLineBuffer();

    this.gpu = {
      csmLineGpu,
      csmOccluderGpu,
      spsBellLineGpu,
      cmSoloLineGpu,
      cmSoloOccluderGpu,
      smOnlyLineGpu,
      smOnlyOccluderGpu,
      lmAscentLineGpu,
      lmAscentOccluderGpu,
      earthLineGpu,
      earthOccluderGpu,
      moonLineGpu,
      moonOccluderGpu,
      pacificLineGpu,
      pacificOccluderGpu,
      backdropOverlayGpu,
      worldOverlayGpu,
      plumeGpu,
      smOnlyCompanion: {
        lineGpu: smOnlyLineGpu,
        occluderGpu: smOnlyOccluderGpu,
      },
      lmAscentCompanion: {
        lineGpu: lmAscentLineGpu,
        occluderGpu: lmAscentOccluderGpu,
      },
    };
  }

  onContextLost(): void {
    this.gpu = null;
    this.uploadedCmHeatIntensity = -1;
    this.uploadedSpsInit = false;
  }

  private resolveCompanionGpu(res: CmReentryGpu, comp: CompanionBodyState): CompanionGpuEntry {
    if (comp.vehicleModel === "LM_EAGLE_ASCENT" || comp.id === "lm-ascent-jettisoned") {
      return res.lmAscentCompanion;
    }
    return res.smOnlyCompanion;
  }

  private syncCmSoloHeatWireframe(
    gl: WebGL2RenderingContext,
    res: CmReentryGpu,
    heatIntensity: number
  ): void {
    const safeHeat = clamp(Number.isFinite(heatIntensity) ? heatIntensity : 0, 0, 1);
    if (
      this.uploadedCmHeatIntensity >= 0 &&
      Math.abs(safeHeat - this.uploadedCmHeatIntensity) <= 0.015
    ) {
      return;
    }
    this.cmSoloBatch.reset();
    buildCmSoloGeometry(this.cmSoloBatch, null, safeHeat);
    res.cmSoloLineGpu.upload(this.cmSoloBatch, gl.DYNAMIC_DRAW);
    this.uploadedCmHeatIntensity = safeHeat;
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
    const activeGraphics = graphics ?? drawLists.graphics;
    if (isRecoveryEnuSnapshot(snapshot)) {
      this.prepareRecoveryEnuFrame(
        ctx,
        res,
        snapshot,
        camera,
        overlays,
        viewProjMat,
        nowMs,
        drawLists,
        activeGraphics
      );
    } else {
      this.prepareEarthInertialFrame(
        ctx,
        res,
        snapshot,
        camera,
        overlays,
        viewProjMat,
        nowMs,
        drawLists,
        activeGraphics
      );
    }
  }

  // =========================================================================
  // FRAME A: `EARTH_INERTIAL` (LM_JETTISON -> TEI -> COAST -> MCC -> SM_JETTISON)
  // =========================================================================
  private prepareEarthInertialFrame(
    ctx: SceneContext,
    res: CmReentryGpu,
    snapshot: ObservatorySnapshot | null,
    camera: CameraState,
    overlays: RenderOverlayFlags,
    viewProjMat: Mat4,
    nowMs: number,
    drawLists: SceneDrawLists,
    activeGraphics: Readonly<GraphicsSettings>
  ): void {
    const { gl } = ctx;
    const reentry = snapshot?.reentry;
    const cislunar = snapshot?.cislunar;
    const isCmSolo = reentry?.smJettisoned === true;
    const originEci: Vec3 = snapshot ? snapshot.vehicle.positionEnuM : DEFAULT_ECI_POS;
    const vehicleAtt: Quat = snapshot ? snapshot.vehicle.attitude : IDENTITY_QUAT;
    const rawCgBody: Vec3 = snapshot
      ? snapshot.vehicle.mass.cgBodyM
      : isCmSolo
        ? DEFAULT_CM_CG_BODY
        : DEFAULT_CSM_CG_BODY;
    // Guard CM Solo against inheriting a large CSM-frame cgBodyM (+5..7 m) right after SM jettison
    const cgBody: Vec3 =
      isCmSolo && Math.hypot(rawCgBody[0], rawCgBody[1], rawCgBody[2]) > 2.0
        ? ZERO_CG_BODY
        : rawCgBody;
    const camPosRel = camera.positionEnuM;

    // 1. Primary Spacecraft Vehicle-Centered Transform (ZERO Float32 Jitter at 384,400 km!)
    writeStructuralOrigin(0, 0, 0, vehicleAtt, cgBody, this.structOriginScratch);
    mat4ModelBodyToCamRel(this.structOriginScratch, vehicleAtt, camPosRel, this.vehicleModelMat);
    mat4Multiply(viewProjMat, this.vehicleModelMat, this.vehicleMvpMat);

    if (isCmSolo) {
      this.syncCmSoloHeatWireframe(gl, res, 0);
    } else {
      const spsIgnited = Boolean(reentry?.spsIgnited);
      if (!this.uploadedSpsInit || spsIgnited !== this.uploadedSpsIgnited) {
        this.spsBellBatch.reset();
        buildSpsBellDynamicGeometry(this.spsBellBatch, 0, 0, spsIgnited, 0);
        res.spsBellLineGpu.upload(this.spsBellBatch, gl.DYNAMIC_DRAW);
        this.uploadedSpsIgnited = spsIgnited;
        this.uploadedSpsInit = true;
      }
    }

    // 2. Docked & Detached Companions (`lm-ascent-jettisoned`, `sm-jettisoned`) via Float64 subtraction
    let drewLmAscent = false;
    const companions = snapshot?.companionBodies;
    if (companions && companions.length > 0) {
      for (let i = 0; i < companions.length; i++) {
        const comp = companions[i];
        const isLmComp =
          comp.vehicleModel === "LM_EAGLE_ASCENT" || comp.id === "lm-ascent-jettisoned";
        if (comp.docked) {
          if (!isCmSolo && isLmComp && !drewLmAscent) {
            const slot = drawLists.acquireCompanionSlot(res.lmAscentCompanion);
            mat4Multiply(this.vehicleModelMat, this.lmDockedLocalMat, slot.modelMat);
            mat4Multiply(viewProjMat, slot.modelMat, slot.mvp);
            drewLmAscent = true;
          }
          continue;
        }
        if (
          !Number.isFinite(comp.positionM[0]) ||
          !Number.isFinite(comp.positionM[1]) ||
          !Number.isFinite(comp.positionM[2])
        ) {
          continue;
        }
        if (isLmComp) {
          if (drewLmAscent) {
            continue;
          }
          drewLmAscent = true;
        }
        this.compVehRel[0] = comp.positionM[0] - originEci[0];
        this.compVehRel[1] = comp.positionM[1] - originEci[1];
        this.compVehRel[2] = comp.positionM[2] - originEci[2];

        const compGpu = this.resolveCompanionGpu(res, comp);
        const slot = drawLists.acquireCompanionSlot(compGpu);
        mat4ModelBodyToCamRel(this.compVehRel, comp.attitude, camPosRel, slot.modelMat);
        mat4Multiply(viewProjMat, slot.modelMat, slot.mvp);
      }
    }
    // Keep LM-5 Ascent Stage visually mated nose-to-nose during pre-jettison LM_JETTISON
    // even when no explicit docked companion entry is attached to the snapshot!
    if (!isCmSolo && !drewLmAscent && reentry?.lmJettisoned === false) {
      const slot = drawLists.acquireCompanionSlot(res.lmAscentCompanion);
      mat4Multiply(this.vehicleModelMat, this.lmDockedLocalMat, slot.modelMat);
      mat4Multiply(viewProjMat, slot.modelMat, slot.mvp);
    }

    // 3. 100% Real-Scale Earth & Moon (KSP Dual-Layer Scaled-Space Backdrop vs Unified Map)
    this.earthCamRel[0] = -originEci[0] - camPosRel[0];
    this.earthCamRel[1] = -originEci[1] - camPosRel[1];
    this.earthCamRel[2] = -originEci[2] - camPosRel[2];

    const moonPosEci: Vec3 = cislunar ? cislunar.moonPositionEciM : DEFAULT_MOON_POS_ECI;
    this.moonCamRel[0] = moonPosEci[0] - originEci[0] - camPosRel[0];
    this.moonCamRel[1] = moonPosEci[1] - originEci[1] - camPosRel[1];
    this.moonCamRel[2] = moonPosEci[2] - originEci[2] - camPosRel[2];

    const earthDistTrue = Math.hypot(this.earthCamRel[0], this.earthCamRel[1], this.earthCamRel[2]);
    const moonDistTrue = Math.hypot(this.moonCamRel[0], this.moonCamRel[1], this.moonCamRel[2]);

    const simTimeSec = snapshot ? snapshot.simTimeSec : nowMs * 0.001;
    const earthYawRad = 1.45 + simTimeSec * EARTH_ROT_RATE_RAD_S;
    writeScaledRotZTranslationMat4(
      this.earthCamRel[0],
      this.earthCamRel[1],
      this.earthCamRel[2],
      EARTH_RADIUS,
      earthYawRad,
      this.earthModelMat
    );

    const moonYawRad = Math.atan2(-moonPosEci[1], -moonPosEci[0]);
    writeScaledRotZTranslationMat4(
      this.moonCamRel[0],
      this.moonCamRel[1],
      this.moonCamRel[2],
      MOON_RADIUS,
      moonYawRad,
      this.moonModelMat
    );

    const useBackdrop = camera.mode !== "FREE_ORBIT";
    let celestialVp: Mat4 = viewProjMat;
    if (useBackdrop) {
      const minSurfaceClearanceM = Math.max(
        5_000,
        Math.min(earthDistTrue - EARTH_RADIUS, moonDistTrue - MOON_RADIUS)
      );
      const backdropNear = clamp(minSurfaceClearanceM * 0.08, 2_000, 100_000);
      const backdropFar = Math.max(800_000_000, Math.max(earthDistTrue, moonDistTrue) * 1.5);
      mat4Perspective(
        camera.fovDeg * DEG_TO_RAD,
        drawLists.viewportAspect,
        backdropNear,
        backdropFar,
        drawLists.backdropProjMat
      );
      mat4Multiply(drawLists.backdropProjMat, drawLists.viewMat, drawLists.backdropViewProjMat);
      drawLists.backdropFarPlaneM = backdropFar;
      drawLists.hasBackdrop = true;
      celestialVp = drawLists.backdropViewProjMat;
    }

    mat4Multiply(celestialVp, this.earthModelMat, this.earthMvpMat);
    mat4Multiply(celestialVp, this.moonModelMat, this.moonMvpMat);

    // 4. Dynamic Overlays (Limb Rings, Map Reticles, Transearth Ribbon, Predicted Arc, SPS/RCS Plumes)
    this.backdropOverlayBatch.reset();
    this.worldOverlayBatch.reset();
    this.plumeBatch.reset();

    const limbBatch = useBackdrop ? this.backdropOverlayBatch : this.worldOverlayBatch;
    if (overlays.terrainContours) {
      pushCelestialLimbRing(
        limbBatch,
        this.earthCamRel,
        EARTH_RADIUS,
        PALETTE.earthGlobeLimb,
        1.75,
        0.78
      );
      pushCelestialLimbRing(
        limbBatch,
        this.moonCamRel,
        MOON_RADIUS,
        PALETTE.moonGlobeLimb,
        1.55,
        0.58
      );
    }

    if (!useBackdrop) {
      const fovRad = camera.fovDeg * DEG_TO_RAD;
      pushKspMapBodyMarker(
        this.worldOverlayBatch,
        this.earthCamRel,
        EARTH_RADIUS,
        earthDistTrue,
        fovRad,
        drawLists.viewportHeightPx,
        PALETTE.earthGlobeLimb
      );
      pushKspMapBodyMarker(
        this.worldOverlayBatch,
        this.moonCamRel,
        MOON_RADIUS,
        moonDistTrue,
        fovRad,
        drawLists.viewportHeightPx,
        PALETTE.moonGlobeEquator
      );
    }

    if (snapshot) {
      buildDynamicOverlays(
        this.worldOverlayBatch,
        this.plumeBatch,
        snapshot,
        camPosRel,
        camera.mode,
        overlays,
        TRANQUILITY_TERRAIN_META,
        nowMs,
        activeGraphics.proceduralSurfaceFx
      );
    }
    if (useBackdrop) {
      res.backdropOverlayGpu.upload(this.backdropOverlayBatch, gl.DYNAMIC_DRAW);
    }
    res.worldOverlayGpu.upload(this.worldOverlayBatch, gl.DYNAMIC_DRAW);
    res.plumeGpu.upload(this.plumeBatch, gl.DYNAMIC_DRAW);

    const isCockpit = camera.mode === "COCKPIT_LPD";
    drawLists.bloomIntensity = 0.94;

    // Lighting context: historical July 1969 inertial Sun + Earth/Moon umbra & penumbra + SPS plume spill
    const sunVis = computeCislunarSunVisibility(originEci, moonPosEci, APOLLO11_SUN_DIR_ECI);
    drawLists.setSunLighting(APOLLO11_SUN_DIR_ECI, sunVis);
    drawLists.setAmbientBounce(0.2, 0.34, 0.56, 0.16);
    const timeSec = nowMs * 0.001;
    drawLists.lighting.timeSec = timeSec;

    // Analytical ray-marched real-scale Earth Rayleigh/Mie atmosphere (~140.2 km, strictly below 185.2 km LEO)
    // & Moon Earthshine limb (~13.9 km, strictly below 15.2 km DOI perilune)
    if (activeGraphics.rayMarchedAtmosphere) {
      if (useBackdrop) {
        drawLists.pushBackdropAtmosphere(
          this.earthCamRel,
          EARTH_RADIUS,
          EARTH_RADIUS * 1.022,
          APOLLO11_SUN_DIR_ECI,
          ATMOSPHERE_KIND.EARTH_RAYLEIGH_MIE,
          1.05,
          0
        );
        drawLists.pushBackdropAtmosphere(
          this.moonCamRel,
          MOON_RADIUS,
          MOON_RADIUS * 1.008,
          APOLLO11_SUN_DIR_ECI,
          ATMOSPHERE_KIND.MOON_EARTHSHINE_LIMB,
          0.8,
          0
        );
      } else {
        drawLists.pushAtmosphere(
          this.earthCamRel,
          EARTH_RADIUS,
          EARTH_RADIUS * 1.022,
          APOLLO11_SUN_DIR_ECI,
          ATMOSPHERE_KIND.EARTH_RAYLEIGH_MIE,
          1.05,
          0
        );
        drawLists.pushAtmosphere(
          this.moonCamRel,
          MOON_RADIUS,
          MOON_RADIUS * 1.008,
          APOLLO11_SUN_DIR_ECI,
          ATMOSPHERE_KIND.MOON_EARTHSHINE_LIMB,
          0.8,
          0
        );
      }
    }

    if (overlays.thrustAndRcsPlumes && !isCmSolo && Boolean(reentry?.spsIgnited)) {
      transformPointMat4Into(this.vehicleModelMat, 0, 0, -2.2, this.plumeLightPosScratch);
      drawLists.setPlumeLight(
        this.plumeLightPosScratch[0],
        this.plumeLightPosScratch[1],
        this.plumeLightPosScratch[2],
        1.0,
        0.56,
        0.32,
        0.95,
        30
      );
      if (activeGraphics.volumetricPlumes) {
        transformPointMat4Into(this.vehicleModelMat, 0, 0, -2.38, this.plumeStartScratch);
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
            22,
            4.8,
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
          slot.outerColor[0] = 0.92;
          slot.outerColor[1] = 0.36;
          slot.outerColor[2] = 0.44;
          slot.nozzleRadiusFrac = 0.26;
          slot.timeSec = timeSec;
        }
      }
    }

    // PASS 1: Lit Dark Technical Surfaces & Depth Occluders
    if (useBackdrop) {
      drawLists.pushBackdropOccluder(
        res.earthOccluderGpu,
        this.earthMvpMat,
        this.earthModelMat,
        SURFACE_MATERIAL_KIND.EARTH_GLOBE,
        RIM_RGB.earth,
        0.68,
        true,
        SILHOUETTE_RGBA.earth,
        1.35
      );
      drawLists.pushBackdropOccluder(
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
    } else {
      drawLists.pushOccluder(
        res.earthOccluderGpu,
        this.earthMvpMat,
        this.earthModelMat,
        SURFACE_MATERIAL_KIND.EARTH_GLOBE,
        RIM_RGB.earth,
        0.68,
        true,
        SILHOUETTE_RGBA.earth,
        1.35
      );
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
        isCmSolo ? res.cmSoloOccluderGpu : res.csmOccluderGpu,
        this.vehicleMvpMat,
        this.vehicleModelMat,
        SURFACE_MATERIAL_KIND.VEHICLE_HULL,
        RIM_RGB.vehicle,
        0.55,
        true,
        SILHOUETTE_RGBA.vehicle,
        1.35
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
      if (useBackdrop) {
        drawLists.pushBackdropXrayLine(
          res.earthLineGpu,
          this.earthMvpMat,
          0.72,
          0,
          0.12,
          XRAY_RGB.earth,
          0.85
        );
        drawLists.pushBackdropXrayLine(
          res.moonLineGpu,
          this.moonMvpMat,
          0.72,
          0,
          0.11,
          XRAY_RGB.moon,
          0.85
        );
      } else {
        drawLists.pushXrayLine(
          res.earthLineGpu,
          this.earthMvpMat,
          0.72,
          0,
          0.12,
          XRAY_RGB.earth,
          0.85
        );
        drawLists.pushXrayLine(
          res.moonLineGpu,
          this.moonMvpMat,
          0.72,
          0,
          0.11,
          XRAY_RGB.moon,
          0.85
        );
      }
    }
    if (!isCockpit) {
      if (isCmSolo) {
        drawLists.pushXrayLine(
          res.cmSoloLineGpu,
          this.vehicleMvpMat,
          0.84,
          0.00004,
          0.14,
          XRAY_RGB.csm,
          0.78
        );
      } else {
        drawLists.pushXrayLine(
          res.csmLineGpu,
          this.vehicleMvpMat,
          0.84,
          0.00004,
          0.14,
          XRAY_RGB.csm,
          0.78
        );
        drawLists.pushXrayLine(
          res.spsBellLineGpu,
          this.vehicleMvpMat,
          0.8,
          0.00004,
          0.12,
          XRAY_RGB.csm,
          0.78
        );
      }
    }
    for (let i = 0; i < drawLists.companionCount; i++) {
      const item = drawLists.companions[i];
      if (item.gpu) {
        drawLists.pushXrayLine(item.gpu.lineGpu, item.mvp, 0.8, 0.00004, 0.12, XRAY_RGB.csm, 0.78);
      }
    }

    // PASS 3: Front Primary Crisp Edges + Additive Plumes
    if (overlays.terrainContours) {
      if (useBackdrop) {
        drawLists.pushBackdropFrontLine(res.earthLineGpu, this.earthMvpMat, 0);
        drawLists.pushBackdropFrontLine(res.moonLineGpu, this.moonMvpMat, 0);
        if (res.backdropOverlayGpu.segmentCount > 0) {
          drawLists.pushBackdropFrontLine(res.backdropOverlayGpu, drawLists.backdropViewProjMat, 0);
        }
      } else {
        drawLists.pushFrontLine(res.earthLineGpu, this.earthMvpMat, 0);
        drawLists.pushFrontLine(res.moonLineGpu, this.moonMvpMat, 0);
      }
    }
    drawLists.pushFrontLine(res.worldOverlayGpu, viewProjMat, 0);
    if (isCmSolo) {
      drawLists.pushFrontLine(res.cmSoloLineGpu, this.vehicleMvpMat, 0.00003);
    } else {
      drawLists.pushFrontLine(res.csmLineGpu, this.vehicleMvpMat, 0.00003);
      drawLists.pushFrontLine(res.spsBellLineGpu, this.vehicleMvpMat, 0.00003);
    }
    for (let i = 0; i < drawLists.companionCount; i++) {
      const item = drawLists.companions[i];
      if (item.gpu) {
        drawLists.pushFrontLine(item.gpu.lineGpu, item.mvp, 0.00003);
      }
    }
    if (res.plumeGpu.segmentCount > 0) {
      drawLists.pushAdditiveLine(res.plumeGpu, viewProjMat, 0.000015);
    }

    // PASS 4: Half-Res HDR Bloom Emissive Extraction
    if (overlays.terrainContours && !useBackdrop) {
      drawLists.pushBloomLine(res.earthLineGpu, this.earthMvpMat);
      drawLists.pushBloomLine(res.moonLineGpu, this.moonMvpMat);
    }
    drawLists.pushBloomLine(res.worldOverlayGpu, viewProjMat);
    if (isCmSolo) {
      drawLists.pushBloomLine(res.cmSoloLineGpu, this.vehicleMvpMat);
    } else {
      drawLists.pushBloomLine(res.csmLineGpu, this.vehicleMvpMat);
      drawLists.pushBloomLine(res.spsBellLineGpu, this.vehicleMvpMat);
    }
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

  // =========================================================================
  // FRAME B: `EARTH_RECOVERY_ENU` (ENTRY_INTERFACE -> PLASMA -> CHUTES -> SPLASHDOWN)
  // =========================================================================
  private prepareRecoveryEnuFrame(
    ctx: SceneContext,
    res: CmReentryGpu,
    snapshot: ObservatorySnapshot | null,
    camera: CameraState,
    overlays: RenderOverlayFlags,
    viewProjMat: Mat4,
    nowMs: number,
    drawLists: SceneDrawLists,
    activeGraphics: Readonly<GraphicsSettings>
  ): void {
    const { gl } = ctx;
    const reentry = snapshot?.reentry;
    const vPos: Vec3 = snapshot ? snapshot.vehicle.positionEnuM : DEFAULT_RECOVERY_POS_ENU;
    const vehicleAtt: Quat = snapshot ? snapshot.vehicle.attitude : IDENTITY_QUAT;
    const rawCgBody: Vec3 = snapshot ? snapshot.vehicle.mass.cgBodyM : DEFAULT_CM_CG_BODY;
    const cgBody: Vec3 =
      Math.hypot(rawCgBody[0], rawCgBody[1], rawCgBody[2]) <= 2.0 ? rawCgBody : ZERO_CG_BODY;
    const camPosEnu = camera.positionEnuM;

    // 1. CM-107 Solo Structural Transform & Heated AVCOAT Shield Wireframe
    writeStructuralOrigin(vPos[0], vPos[1], vPos[2], vehicleAtt, cgBody, this.structOriginScratch);
    mat4ModelBodyToCamRel(this.structOriginScratch, vehicleAtt, camPosEnu, this.vehicleModelMat);
    mat4Multiply(viewProjMat, this.vehicleModelMat, this.vehicleMvpMat);

    const plasmaIntensity = clamp(reentry?.plasmaIntensity ?? 0, 0, 1);
    const heatShieldTempK = reentry?.heatShieldTempK ?? 300;
    const tempHeat = clamp((heatShieldTempK - 450) / 2_100, 0, 1);
    this.syncCmSoloHeatWireframe(gl, res, Math.max(plasmaIntensity, tempHeat));

    // 2. Pacific Ocean Recovery Environment + Curved Earth Solid Occluder + USS Hornet (CV-12)
    if (this.pacificGeo) {
      mat4CameraRelativeTranslation(this.pacificGeo.originEnuM, camPosEnu, this.pacificModelMat);
      mat4Multiply(viewProjMat, this.pacificModelMat, this.pacificMvpMat);
    }

    // 3. Dynamic Overlays, Curved Atmospheric Limb, ELS Parachutes & Hypersonic Plasma Bow Shock
    this.worldOverlayBatch.reset();
    this.plumeBatch.reset();

    if (overlays.terrainContours) {
      appendPacificAtmosphericHorizon(this.worldOverlayBatch, vPos, camPosEnu);
    }

    // Camera-relative CM-107 structural center for plasma bow shock & ELS parachutes
    this.cmPosCamRel[0] = this.structOriginScratch[0] - camPosEnu[0];
    this.cmPosCamRel[1] = this.structOriginScratch[1] - camPosEnu[1];
    this.cmPosCamRel[2] = this.structOriginScratch[2] - camPosEnu[2];

    if (snapshot && reentry) {
      // Hypersonic Plasma Bow Shock & Ionized Wake (into additive HDR bloom plumeBatch!)
      if (reentry.plasmaIntensity > 0.01) {
        const vel = snapshot.vehicle.velocityEnuMps;
        const speed = Math.hypot(vel[0], vel[1], vel[2]);
        if (speed > 1.0) {
          this.velDirScratch[0] = vel[0] / speed;
          this.velDirScratch[1] = vel[1] / speed;
          this.velDirScratch[2] = vel[2] / speed;
        } else {
          this.velDirScratch[0] = 0;
          this.velDirScratch[1] = 0;
          this.velDirScratch[2] = -1;
        }
        pushEntryPlasmaBowShock(
          this.plumeBatch,
          this.cmPosCamRel,
          vehicleAtt,
          this.velDirScratch,
          reentry.plasmaIntensity,
          reentry.heatShieldTempK,
          nowMs
        );
      }

      // Earth Landing System (ELS) 2 Drogues + 3 25.4 m Ringsail Main Parachutes
      if (
        !reentry.splashedDown &&
        (reentry.drogueDeployFrac > 0.01 || reentry.mainChutesDeployFrac > 0.01)
      ) {
        // Compute local zenith unit vector
        const rx = vPos[0];
        const ry = vPos[1];
        const rz = vPos[2] + EARTH_RADIUS;
        const rLen = Math.hypot(rx, ry, rz);
        const ux = rLen > 1 ? rx / rLen : 0;
        const uy = rLen > 1 ? ry / rLen : 0;
        const uz = rLen > 1 ? rz / rLen : 1;

        const vel = snapshot.vehicle.velocityEnuMps;
        const speed = Math.hypot(vel[0], vel[1], vel[2]);
        // Trail cleanly along -velocity when fast (drogues), blending smoothly to +localUp under mains!
        const upBlend = clamp(
          reentry.mainChutesDeployFrac * 0.85 + (1 - clamp(speed / 120, 0, 1)) * 0.75,
          0.15,
          1
        );
        if (speed > 2.0) {
          const invS = 1 / speed;
          const vx = -vel[0] * invS;
          const vy = -vel[1] * invS;
          const vz = -vel[2] * invS;
          this.chuteUpScratch[0] = vx * (1 - upBlend) + ux * upBlend;
          this.chuteUpScratch[1] = vy * (1 - upBlend) + uy * upBlend;
          this.chuteUpScratch[2] = vz * (1 - upBlend) + uz * upBlend;
        } else {
          this.chuteUpScratch[0] = ux;
          this.chuteUpScratch[1] = uy;
          this.chuteUpScratch[2] = uz;
        }
        pushElsParachutes(
          this.worldOverlayBatch,
          this.cmPosCamRel,
          vehicleAtt,
          this.chuteUpScratch,
          reentry.drogueDeployFrac,
          reentry.mainChutesDeployFrac,
          reentry.splashedDown,
          nowMs
        );
      }

      buildDynamicOverlays(
        this.worldOverlayBatch,
        this.plumeBatch,
        snapshot,
        camPosEnu,
        camera.mode,
        overlays,
        TRANQUILITY_TERRAIN_META,
        nowMs,
        activeGraphics.proceduralSurfaceFx
      );
    }

    res.worldOverlayGpu.upload(this.worldOverlayBatch, gl.DYNAMIC_DRAW);
    res.plumeGpu.upload(this.plumeBatch, gl.DYNAMIC_DRAW);

    const isCockpit = camera.mode === "COCKPIT_LPD";
    drawLists.bloomIntensity = 0.94 + 0.28 * plasmaIntensity;

    // Lighting context: Pacific dawn Sun + incandescent hypersonic plasma bow-shock spill light
    const heatFactor = Math.max(plasmaIntensity, tempHeat);
    const timeSec = nowMs * 0.001;
    drawLists.setSunLighting(PACIFIC_DAWN_SUN_DIR_ENU, 1.0);
    drawLists.setAmbientBounce(0.18, 0.42, 0.62, 0.24);
    drawLists.lighting.reentryHeatFactor = heatFactor;
    drawLists.lighting.timeSec = timeSec;

    // Pacific splashdown shader ripple center
    const altM = reentry ? Math.min(reentry.earthAltitudeM, Math.max(0, vPos[2])) : vPos[2];
    const splashFactor = reentry
      ? reentry.splashedDown
        ? 1.0
        : altM < 12
          ? clamp(1 - altM / 12, 0, 1)
          : 0
      : 0;
    drawLists.setSplashdownCenter(vPos[0], vPos[1], splashFactor);

    // Subtle Pacific atmospheric aerial perspective below 40 km altitude (0 in upper entry/vacuum)
    const recoveryAerialNorm = clamp(1 - Math.max(0, altM) / 40_000, 0, 1);
    drawLists.aerialHazeIntensity = recoveryAerialNorm * recoveryAerialNorm * 0.82;

    // Subtle upper-atmosphere horizon band in Recovery ENU
    if (activeGraphics.rayMarchedAtmosphere) {
      const upperAtmoFactor = 0.22 + 0.72 * clamp((altM - 2_000) / 45_000, 0, 1);
      this.earthRecoveryCenterScratch[0] = -camPosEnu[0];
      this.earthRecoveryCenterScratch[1] = -camPosEnu[1];
      this.earthRecoveryCenterScratch[2] = -EARTH_RADIUS - camPosEnu[2];
      drawLists.pushAtmosphere(
        this.earthRecoveryCenterScratch,
        EARTH_RADIUS,
        EARTH_RADIUS + 145_000,
        PACIFIC_DAWN_SUN_DIR_ENU,
        ATMOSPHERE_KIND.EARTH_RAYLEIGH_MIE,
        upperAtmoFactor,
        0
      );
    }

    // Ray-marched detached paraboloid hypersonic bow-shock plasma sheath & wake
    const heatFluxFactor = reentry ? clamp((reentry.heatFluxWcm2 - 1.5) / 260, 0, 1) : 0;
    const bowIntensity =
      reentry && !reentry.splashedDown ? Math.max(plasmaIntensity, heatFluxFactor) : 0;
    // Smooth 0..1 anamorphic horizontal optical streak strictly during peak CM-107 reentry plasma
    drawLists.anamorphicIntensity =
      bowIntensity > 0.15 ? clamp((bowIntensity - 0.15) / 0.85, 0, 1) * 0.92 : 0;
    if (activeGraphics.volumetricPlumes && bowIntensity > 0.01 && snapshot) {
      const vel = snapshot.vehicle.velocityEnuMps;
      const speed = Math.hypot(vel[0], vel[1], vel[2]);
      let wakeDirX: number;
      let wakeDirY: number;
      let wakeDirZ: number;
      if (speed > 1.0) {
        wakeDirX = -vel[0] / speed;
        wakeDirY = -vel[1] / speed;
        wakeDirZ = -vel[2] / speed;
      } else {
        // Fallback: align downstream wake with CM +Z apex
        transformDirMat4Into(this.vehicleModelMat, 0, 0, 1, this.plumeDirScratch);
        wakeDirX = this.plumeDirScratch[0];
        wakeDirY = this.plumeDirScratch[1];
        wakeDirZ = this.plumeDirScratch[2];
      }

      // Place zLocal = -0.76 (0.12 * boxLen downstream from zLocal = -1) at exact 2.25 m
      // detached standoff upstream of CM center (matching pushEntryPlasmaBowShock ahead of -1.48 m shield)
      const boxLen = 9.8 + 4.2 * bowIntensity;
      const boxHalfR = 4.2 + 1.4 * bowIntensity;
      const startOffsetM = 2.25 + 0.12 * boxLen;
      const startX = this.cmPosCamRel[0] - wakeDirX * startOffsetM;
      const startY = this.cmPosCamRel[1] - wakeDirY * startOffsetM;
      const startZ = this.cmPosCamRel[2] - wakeDirZ * startOffsetM;

      const slot = drawLists.acquireVolumetricSlot();
      if (
        buildOrientedPlumeBoxTransform(
          startX,
          startY,
          startZ,
          wakeDirX,
          wakeDirY,
          wakeDirZ,
          boxLen,
          boxHalfR,
          viewProjMat,
          slot.modelMat,
          slot.invModelMat,
          slot.mvp
        )
      ) {
        slot.kind = VOLUMETRIC_KIND.REENTRY_BOW_SHOCK;
        slot.intensity = clamp(0.3 + 1.05 * bowIntensity, 0, 1.35);
        slot.atmoDensity = clamp(1 - altM / 120_000, 0, 1);
        slot.coreColor[0] = 1.0;
        slot.coreColor[1] = 0.965;
        slot.coreColor[2] = 0.878;
        slot.outerColor[0] = 0.722;
        slot.outerColor[1] = 0.361;
        slot.outerColor[2] = 1.0;
        slot.nozzleRadiusFrac = 0.42;
        slot.timeSec = timeSec;
      }
    }

    if (plasmaIntensity > 0.01 || tempHeat > 0.12) {
      transformPointMat4Into(this.vehicleModelMat, 0, 0, -2.4, this.plumeLightPosScratch);
      drawLists.setPlumeLight(
        this.plumeLightPosScratch[0],
        this.plumeLightPosScratch[1],
        this.plumeLightPosScratch[2],
        1.0,
        0.42,
        0.16,
        0.4 + 1.35 * Math.max(plasmaIntensity, tempHeat * 0.6),
        32
      );
    }

    // PASS 1: Lit Dark Technical Surfaces & Depth Occluders (Pacific Ocean + USS Hornet + CM-107 Solo)
    if (this.pacificGeo) {
      drawLists.pushOccluder(
        res.pacificOccluderGpu,
        this.pacificMvpMat,
        this.pacificModelMat,
        SURFACE_MATERIAL_KIND.OCEAN,
        RIM_RGB.ocean,
        0.36,
        false
      );
    }
    if (!isCockpit) {
      const hotPlasma = plasmaIntensity > 0.08;
      drawLists.pushOccluder(
        res.cmSoloOccluderGpu,
        this.vehicleMvpMat,
        this.vehicleModelMat,
        SURFACE_MATERIAL_KIND.HEATSHIELD,
        hotPlasma ? RIM_RGB.reentryHot : RIM_RGB.vehicle,
        0.55 + 0.35 * plasmaIntensity,
        true,
        hotPlasma ? SILHOUETTE_RGBA.reentryHot : SILHOUETTE_RGBA.vehicle,
        1.45
      );
    }

    // PASS 2: Chimera X-Ray Back-Edges
    if (!isCockpit) {
      drawLists.pushXrayLine(
        res.cmSoloLineGpu,
        this.vehicleMvpMat,
        0.84,
        0.00004,
        0.14,
        XRAY_RGB.csm,
        0.78
      );
    }

    // PASS 3: Front Primary Crisp Edges + Additive Plasma / CM-RCS Plumes
    if (overlays.terrainContours && this.pacificGeo) {
      drawLists.pushFrontLine(res.pacificLineGpu, this.pacificMvpMat, 0.000004);
    }
    drawLists.pushFrontLine(res.worldOverlayGpu, viewProjMat, 0.000006);
    if (!isCockpit) {
      drawLists.pushFrontLine(res.cmSoloLineGpu, this.vehicleMvpMat, 0.00003);
    }
    if (res.plumeGpu.segmentCount > 0) {
      drawLists.pushAdditiveLine(res.plumeGpu, viewProjMat, 0.000015);
    }

    // PASS 4: Half-Res HDR Bloom Emissive Extraction
    if (overlays.terrainContours && this.pacificGeo) {
      drawLists.pushBloomLine(res.pacificLineGpu, this.pacificMvpMat);
    }
    drawLists.pushBloomLine(res.worldOverlayGpu, viewProjMat);
    if (!isCockpit) {
      drawLists.pushBloomLine(res.cmSoloLineGpu, this.vehicleMvpMat);
    }
    if (res.plumeGpu.segmentCount > 0) {
      drawLists.pushBloomLine(res.plumeGpu, viewProjMat);
    }
  }

  dispose(): void {
    if (!this.gpu) {
      return;
    }
    this.gpu.csmLineGpu.dispose();
    this.gpu.csmOccluderGpu.dispose();
    this.gpu.spsBellLineGpu.dispose();
    this.gpu.cmSoloLineGpu.dispose();
    this.gpu.cmSoloOccluderGpu.dispose();
    this.gpu.smOnlyLineGpu.dispose();
    this.gpu.smOnlyOccluderGpu.dispose();
    this.gpu.lmAscentLineGpu.dispose();
    this.gpu.lmAscentOccluderGpu.dispose();
    this.gpu.earthLineGpu.dispose();
    this.gpu.earthOccluderGpu.dispose();
    this.gpu.moonLineGpu.dispose();
    this.gpu.moonOccluderGpu.dispose();
    this.gpu.pacificLineGpu.dispose();
    this.gpu.pacificOccluderGpu.dispose();
    this.gpu.backdropOverlayGpu.dispose();
    this.gpu.worldOverlayGpu.dispose();
    this.gpu.plumeGpu.dispose();
    this.gpu = null;
    this.uploadedCmHeatIntensity = -1;
    this.uploadedSpsInit = false;
  }
}
