/**
 * Apollo 11 Cislunar (`CISLUNAR_LOI`) `SceneDriver` managing:
 * - Float64 vehicle-centered origin shifting (`originEci = vehicle.positionEnuM`)
 *   for ZERO Float32 wireframe jitter at 384,400 km!
 * - Active primary spacecraft stacks across all 3 structural configurations:
 *     * `SIVB_STACK`: CSM-107 Columbia + closed SLA + S-IVB-506 + live gimbaled J-2 bell
 *     * `CSM_FREE_TDE`: solo CSM-107 Columbia + live gimbaled AJ10-137 SPS bell
 *     * `CSM_LM_DOCKED`: CSM-107 Columbia nose-to-nose with LM-5 Eagle (reusing `lmGeometry.ts`)
 * - Detached live `companionBodies` (`s4b-spent` with 4-petal open hinged SLA, `lm-eagle-stowed`)
 *   using pooled `CompanionDrawItem` slots & pre-allocated `Float32Array(16)` MVPs
 * - Dual-body Earth & Moon wireframe graticules + solid matte-void occluders +
 *   glowing horizon silhouette rims with angular-size-preserving distance clamping
 * - ZERO per-frame heap allocations in `prepareFrame`!
 */

import {
  EARTH_MOON_DISTANCE_M,
  EARTH_RADIUS,
  IDENTITY_QUAT,
  MOON_RADIUS,
  TRANQUILITY_TERRAIN_META,
  type CameraState,
  type CislunarStackConfig,
  type CompanionBodyState,
  type MissionStageId,
  type ObservatorySnapshot,
  type Quat,
  type RenderOverlayFlags,
  type Vec3,
} from "../../contracts";
import { getCameraStageProfile } from "../camera";
import { buildDynamicOverlays } from "../dynamicOverlay";
import {
  buildEarthGlobeGeometry,
  buildMoonGlobeGeometry,
  computeAngularPreservingBodyProxy,
  pushCelestialLimbRing,
} from "../geometry/celestialBodyGeometry";
import {
  CSM_GEOMETRY_CONSTANTS,
  buildCsmStaticGeometry,
  buildS4bJ2BellDynamicGeometry,
  buildS4bSlaGeometry,
  buildSpsBellDynamicGeometry,
} from "../geometry/csmGeometry";
import {
  buildLmOccluderMesh,
  buildLmWireframe,
  createDefaultLmGeometryState,
} from "../geometry/lmGeometry";
import { LineSegmentBatch } from "../lineBuffer";
import type { GpuLineBuffer, GpuSolidMesh } from "../linePipeline";
import {
  mat4Identity,
  mat4ModelBodyToCamRel,
  mat4Multiply,
  type Mat4,
  type Vec3Mut,
} from "../math";
import { PALETTE, XRAY_RGB } from "../palette";
import type { CompanionGpuEntry, SceneContext, SceneDrawLists, SceneDriver } from "./types";

interface CislunarGpuResources {
  readonly csmFreeLineGpu: GpuLineBuffer;
  readonly csmStowedLineGpu: GpuLineBuffer;
  readonly csmOccluderGpu: GpuSolidMesh;
  readonly spsBellLineGpu: GpuLineBuffer;
  readonly s4bClosedLineGpu: GpuLineBuffer;
  readonly s4bClosedOccluderGpu: GpuSolidMesh;
  readonly s4bOpenLineGpu: GpuLineBuffer;
  readonly s4bOpenOccluderGpu: GpuSolidMesh;
  readonly s4bJ2BellLineGpu: GpuLineBuffer;
  readonly lmLineGpu: GpuLineBuffer;
  readonly lmOccluderGpu: GpuSolidMesh;
  readonly earthLineGpu: GpuLineBuffer;
  readonly earthOccluderGpu: GpuSolidMesh;
  readonly moonLineGpu: GpuLineBuffer;
  readonly moonOccluderGpu: GpuSolidMesh;
  readonly worldOverlayGpu: GpuLineBuffer;
  readonly plumeGpu: GpuLineBuffer;
  readonly s4bOpenCompanion: CompanionGpuEntry;
  readonly lmCompanion: CompanionGpuEntry;
}

const DEFAULT_CISLUNAR_POS_ECI: Vec3 = [EARTH_RADIUS + 185_200, 0, 0];
const DEFAULT_MOON_POS_ECI: Vec3 = [EARTH_MOON_DISTANCE_M, 0, 0];
const DEFAULT_CG_BODY: Vec3 = [0, 0, 4.0];

/** Earth sidereal angular rotation rate (rad / s). */
const EARTH_ROT_RATE_RAD_S = (2 * Math.PI) / 86_164.09;

/** Write `out = R_z(yawRad) * S(scale)` with translation `tx, ty, tz` (zero allocations). */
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
 * Rotate vector `v` by unit quaternion `q = [w, x, y, z]` and negate into `out`
 * in-place (zero per-frame heap allocations).
 */
function writeNegatedQuatRotatedVec3(q: Quat, v: Vec3, out: Vec3Mut): void {
  const len = Math.hypot(q[0], q[1], q[2], q[3]);
  const inv = len > 1e-12 ? 1 / len : 0;
  const w = inv > 0 ? q[0] * inv : 1;
  const qx = q[1] * inv;
  const qy = q[2] * inv;
  const qz = q[3] * inv;
  const vx = v[0];
  const vy = v[1];
  const vz = v[2];
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  out[0] = -(vx + w * tx + (qy * tz - qz * ty));
  out[1] = -(vy + w * ty + (qz * tx - qx * tz));
  out[2] = -(vz + w * tz + (qx * ty - qy * tx));
}

/**
 * SceneDriver for Apollo 11 Trans-Lunar Injection, TD&E Docking, Translunar
 * Coast & Lunar Orbit Insertion (`CISLUNAR_LOI`).
 */
export class CislunarScene implements SceneDriver {
  readonly stageId: MissionStageId = "CISLUNAR_LOI";

  private gpu: CislunarGpuResources | null = null;

  // Reusable per-frame CPU line batches (zero allocations once warmed up)
  private readonly spsBellBatch = new LineSegmentBatch(256);
  private readonly j2BellBatch = new LineSegmentBatch(256);
  private readonly worldOverlayBatch = new LineSegmentBatch(4096);
  private readonly plumeBatch = new LineSegmentBatch(2048);

  // Pre-allocated Float32 matrices (zero per-frame allocations)
  private readonly vehicleModelMat = new Float32Array(16);
  private readonly vehicleMvpMat = new Float32Array(16);
  private readonly csmZShiftLocalMat = new Float32Array(16);
  private readonly csmSubModelMat = new Float32Array(16);
  private readonly csmSubMvpMat = new Float32Array(16);
  private readonly lmDockedLocalMat = new Float32Array(16);
  private readonly lmDockedModelMat = new Float32Array(16);
  private readonly lmDockedMvpMat = new Float32Array(16);
  private readonly earthModelMat = new Float32Array(16);
  private readonly earthMvpMat = new Float32Array(16);
  private readonly moonModelMat = new Float32Array(16);
  private readonly moonMvpMat = new Float32Array(16);
  private readonly compModelMat = new Float32Array(16);

  // Pre-allocated Float64 scratch vectors (zero per-frame allocations)
  private readonly structOriginVehRel: Vec3Mut = [0, 0, 0];
  private readonly compVehRel: Vec3Mut = [0, 0, 0];
  private readonly earthCamRel: Vec3Mut = [0, 0, 0];
  private readonly moonCamRel: Vec3Mut = [0, 0, 0];
  private readonly earthProxyCenter: Vec3Mut = [0, 0, 0];
  private readonly moonProxyCenter: Vec3Mut = [0, 0, 0];

  constructor() {
    // Constant local shift placing CSM-107 atop S-IVB + SLA in `SIVB_STACK` (+27.0 m along +Z)
    mat4Identity(this.csmZShiftLocalMat);
    this.csmZShiftLocalMat[14] = CSM_GEOMETRY_CONSTANTS.sivbStackCsmZOffsetM;

    // Constant local transform flipping LM-5 Eagle 180 deg about +Y (`x'=-x, y'=y, z'=-z`)
    // and translating to `[-0.18, 0, 12.90]` so LM top docking hatch `[-0.18, 0, 3.22]`
    // mates FLUSH nose-to-nose at `[0, 0, 9.68]` (CSM forward docking collar)!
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

    // 1. CSM-107 Columbia static assemblies (deployed HGA for free/docked, stowed HGA for SIVB_STACK)
    const csmFree = buildCsmStaticGeometry({ highGainDeployed: true });
    const csmStowed = buildCsmStaticGeometry({ highGainDeployed: false });
    const csmFreeLineGpu = linePipeline.createLineBuffer();
    csmFreeLineGpu.upload(csmFree.wireframe, gl.STATIC_DRAW);
    const csmStowedLineGpu = linePipeline.createLineBuffer();
    csmStowedLineGpu.upload(csmStowed.wireframe, gl.STATIC_DRAW);
    const csmOccluderGpu = linePipeline.createSolidMesh(csmFree.occluder);

    // 2. Dynamic gimbaled SPS & J-2 engine bell buffers
    const spsBellLineGpu = linePipeline.createLineBuffer();
    const s4bJ2BellLineGpu = linePipeline.createLineBuffer();

    // 3. S-IVB + IU + SLA static assemblies:
    //    - Closed shroud (`SIVB_STACK`, J-2 bell driven dynamically)
    //    - Open 4-petal hinged SLA centered at `s4bCenterZM` (`s4b-spent` companion with cold J-2)
    const s4bClosed = buildS4bSlaGeometry({
      slaPanelsDeployed: false,
      zShiftM: 0,
      includeStaticJ2Bell: false,
    });
    const s4bClosedLineGpu = linePipeline.createLineBuffer();
    s4bClosedLineGpu.upload(s4bClosed.wireframe, gl.STATIC_DRAW);
    const s4bClosedOccluderGpu = linePipeline.createSolidMesh(s4bClosed.occluder);

    const s4bOpen = buildS4bSlaGeometry({
      slaPanelsDeployed: true,
      zShiftM: -CSM_GEOMETRY_CONSTANTS.s4bCenterZM,
      includeStaticJ2Bell: true,
    });
    const s4bOpenLineGpu = linePipeline.createLineBuffer();
    s4bOpenLineGpu.upload(s4bOpen.wireframe, gl.STATIC_DRAW);
    const s4bOpenOccluderGpu = linePipeline.createSolidMesh(s4bOpen.occluder);

    // 4. LM-5 Eagle static geometry (reusing `lmGeometry.ts` for docked CSM+LM & stowed companion)
    const lmBatch = new LineSegmentBatch(2048);
    const lmState = createDefaultLmGeometryState();
    buildLmWireframe(lmBatch, { ...lmState, showContactProbes: false });
    const lmLineGpu = linePipeline.createLineBuffer();
    lmLineGpu.upload(lmBatch, gl.STATIC_DRAW);
    const lmOccluderGpu = linePipeline.createSolidMesh(buildLmOccluderMesh());

    // 5. Dual-body Earth & Moon unit-sphere wireframe graticules + solid occluders
    const earthGeo = buildEarthGlobeGeometry();
    const earthLineGpu = linePipeline.createLineBuffer();
    earthLineGpu.upload(earthGeo.wireframe, gl.STATIC_DRAW);
    const earthOccluderGpu = linePipeline.createSolidMesh(earthGeo.occluder);

    const moonGeo = buildMoonGlobeGeometry();
    const moonLineGpu = linePipeline.createLineBuffer();
    moonLineGpu.upload(moonGeo.wireframe, gl.STATIC_DRAW);
    const moonOccluderGpu = linePipeline.createSolidMesh(moonGeo.occluder);

    // 6. Dynamic overlay & plume buffers
    const worldOverlayGpu = linePipeline.createLineBuffer();
    const plumeGpu = linePipeline.createLineBuffer();

    this.gpu = {
      csmFreeLineGpu,
      csmStowedLineGpu,
      csmOccluderGpu,
      spsBellLineGpu,
      s4bClosedLineGpu,
      s4bClosedOccluderGpu,
      s4bOpenLineGpu,
      s4bOpenOccluderGpu,
      s4bJ2BellLineGpu,
      lmLineGpu,
      lmOccluderGpu,
      earthLineGpu,
      earthOccluderGpu,
      moonLineGpu,
      moonOccluderGpu,
      worldOverlayGpu,
      plumeGpu,
      s4bOpenCompanion: {
        lineGpu: s4bOpenLineGpu,
        occluderGpu: s4bOpenOccluderGpu,
      },
      lmCompanion: {
        lineGpu: lmLineGpu,
        occluderGpu: lmOccluderGpu,
      },
    };
  }

  onContextLost(): void {
    this.gpu = null;
  }

  private resolveCompanionGpu(
    res: CislunarGpuResources,
    comp: CompanionBodyState
  ): CompanionGpuEntry {
    if (
      comp.id === "lm-eagle-stowed" ||
      comp.vehicleModel === "LM_EAGLE_DESCENT" ||
      comp.vehicleModel === "LM_EAGLE_ASCENT"
    ) {
      return res.lmCompanion;
    }
    return res.s4bOpenCompanion;
  }

  prepareFrame(
    ctx: SceneContext,
    snapshot: ObservatorySnapshot | null,
    camera: CameraState,
    overlays: RenderOverlayFlags,
    viewProjMat: Mat4,
    nowMs: number,
    drawLists: SceneDrawLists
  ): void {
    const res = this.gpu;
    if (!res) {
      return;
    }
    const { gl } = ctx;

    const cislunar = snapshot?.cislunar;
    const stackConfig: CislunarStackConfig = cislunar?.stackConfig ?? "SIVB_STACK";
    const originEci: Vec3 = snapshot ? snapshot.vehicle.positionEnuM : DEFAULT_CISLUNAR_POS_ECI;
    const vehicleAtt: Quat = snapshot ? snapshot.vehicle.attitude : IDENTITY_QUAT;
    const cgBody: Vec3 = snapshot ? snapshot.vehicle.mass.cgBodyM : DEFAULT_CG_BODY;
    const camPosRel = camera.positionEnuM;

    // -------------------------------------------------------------------------
    // 1. ACTIVE SPACECRAFT VEHICLE-CENTERED TRANSFORM (ZERO FLOAT32 JITTER!)
    // -------------------------------------------------------------------------
    writeNegatedQuatRotatedVec3(vehicleAtt, cgBody, this.structOriginVehRel);
    mat4ModelBodyToCamRel(this.structOriginVehRel, vehicleAtt, camPosRel, this.vehicleModelMat);
    mat4Multiply(viewProjMat, this.vehicleModelMat, this.vehicleMvpMat);

    if (stackConfig === "SIVB_STACK") {
      // S-IVB + closed SLA at `vehicleMvpMat`, CSM-107 shifted +27.0 m along local +Z
      mat4Multiply(this.vehicleModelMat, this.csmZShiftLocalMat, this.csmSubModelMat);
      mat4Multiply(viewProjMat, this.csmSubModelMat, this.csmSubMvpMat);

      this.j2BellBatch.reset();
      buildS4bJ2BellDynamicGeometry(
        this.j2BellBatch,
        cislunar?.gimbalPitchRad ?? 0,
        cislunar?.gimbalYawRad ?? 0,
        Boolean(cislunar && cislunar.activeEngine === "J2_TLI" && cislunar.engineIgnited),
        0
      );
      res.s4bJ2BellLineGpu.upload(this.j2BellBatch, gl.DYNAMIC_DRAW);
    } else {
      // CSM-107 at `vehicleMvpMat` + live gimbaled AJ10-137 SPS bell
      this.spsBellBatch.reset();
      buildSpsBellDynamicGeometry(
        this.spsBellBatch,
        cislunar?.gimbalPitchRad ?? 0,
        cislunar?.gimbalYawRad ?? 0,
        Boolean(cislunar && cislunar.activeEngine === "SPS" && cislunar.engineIgnited),
        0
      );
      res.spsBellLineGpu.upload(this.spsBellBatch, gl.DYNAMIC_DRAW);

      if (stackConfig === "CSM_LM_DOCKED") {
        // Nose-to-nose LM-5 Eagle mated flush at CSM forward docking collar
        mat4Multiply(this.vehicleModelMat, this.lmDockedLocalMat, this.lmDockedModelMat);
        mat4Multiply(viewProjMat, this.lmDockedModelMat, this.lmDockedMvpMat);
      }
    }

    // -------------------------------------------------------------------------
    // 2. COMPANION BODIES (`s4b-spent` open SLA, `lm-eagle-stowed`) IN FLOAT64
    // -------------------------------------------------------------------------
    const companions = snapshot?.companionBodies;
    if (companions && companions.length > 0) {
      for (let i = 0; i < companions.length; i++) {
        const comp = companions[i];
        if (comp.docked) {
          continue;
        }
        // Exact Float64 subtraction BEFORE converting to Float32 model matrix!
        this.compVehRel[0] = comp.positionM[0] - originEci[0];
        this.compVehRel[1] = comp.positionM[1] - originEci[1];
        this.compVehRel[2] = comp.positionM[2] - originEci[2];

        const compGpu = this.resolveCompanionGpu(res, comp);
        const slot = drawLists.acquireCompanionSlot(compGpu);
        mat4ModelBodyToCamRel(this.compVehRel, comp.attitude, camPosRel, this.compModelMat);
        mat4Multiply(viewProjMat, this.compModelMat, slot.mvp);
      }
    }

    // -------------------------------------------------------------------------
    // 3. DUAL-BODY EARTH & MOON GLOBES (FLOAT64 SHIFT + DEPTH-SAFE ANGULAR PROXY)
    // -------------------------------------------------------------------------
    const [nearPlaneM, farPlaneM] = getCameraStageProfile("CISLUNAR_LOI").computeNearFar(
      camera.mode,
      camera.distanceM
    );

    // Earth center is ECI [0, 0, 0] -> camera-relative = -originEci - camPosRel (Float64!)
    this.earthCamRel[0] = -originEci[0] - camPosRel[0];
    this.earthCamRel[1] = -originEci[1] - camPosRel[1];
    this.earthCamRel[2] = -originEci[2] - camPosRel[2];

    // Moon center is ECI `moonPositionEciM` -> camera-relative = moonPos - originEci - camPosRel
    const moonPosEci: Vec3 = cislunar ? cislunar.moonPositionEciM : DEFAULT_MOON_POS_ECI;
    this.moonCamRel[0] = moonPosEci[0] - originEci[0] - camPosRel[0];
    this.moonCamRel[1] = moonPosEci[1] - originEci[1] - camPosRel[1];
    this.moonCamRel[2] = moonPosEci[2] - originEci[2] - camPosRel[2];

    const earthDistTrue = Math.hypot(this.earthCamRel[0], this.earthCamRel[1], this.earthCamRel[2]);
    const moonDistTrue = Math.hypot(this.moonCamRel[0], this.moonCamRel[1], this.moonCamRel[2]);
    // Keep nearby planetary surfaces well behind spacecraft & companions, while wide zooms
    // (> 200 km) let both bodies sit at their true unscaled 3D positions along the trajectory!
    const baseClearanceM =
      camera.mode === "COCKPIT_LPD"
        ? 100
        : camera.distanceM > 50_000
          ? camera.distanceM * 2.0
          : Math.max(120, camera.distanceM * 5);

    let earthProxyR: number;
    let moonProxyR: number;
    if (moonDistTrue < earthDistTrue) {
      // Nearer Moon first; keep farther Earth behind Moon's visible silhouette limb!
      moonProxyR = computeAngularPreservingBodyProxy(
        this.moonCamRel,
        MOON_RADIUS,
        farPlaneM,
        this.moonProxyCenter,
        nearPlaneM,
        baseClearanceM
      );
      const moonProxyDist = Math.hypot(
        this.moonProxyCenter[0],
        this.moonProxyCenter[1],
        this.moonProxyCenter[2]
      );
      const moonRatio = moonProxyDist > 1 ? Math.min(0.9999, moonProxyR / moonProxyDist) : 0;
      const moonLimbDepthM = moonProxyDist * (1 - moonRatio * moonRatio);
      earthProxyR = computeAngularPreservingBodyProxy(
        this.earthCamRel,
        EARTH_RADIUS,
        farPlaneM,
        this.earthProxyCenter,
        nearPlaneM,
        Math.max(baseClearanceM, moonLimbDepthM * 1.06)
      );
    } else {
      // Nearer Earth first; keep farther Moon behind Earth's visible silhouette limb!
      earthProxyR = computeAngularPreservingBodyProxy(
        this.earthCamRel,
        EARTH_RADIUS,
        farPlaneM,
        this.earthProxyCenter,
        nearPlaneM,
        baseClearanceM
      );
      const earthProxyDist = Math.hypot(
        this.earthProxyCenter[0],
        this.earthProxyCenter[1],
        this.earthProxyCenter[2]
      );
      const earthRatio = earthProxyDist > 1 ? Math.min(0.9999, earthProxyR / earthProxyDist) : 0;
      const earthLimbDepthM = earthProxyDist * (1 - earthRatio * earthRatio);
      moonProxyR = computeAngularPreservingBodyProxy(
        this.moonCamRel,
        MOON_RADIUS,
        farPlaneM,
        this.moonProxyCenter,
        nearPlaneM,
        Math.max(baseClearanceM, earthLimbDepthM * 1.06)
      );
    }

    const simTimeSec = snapshot ? snapshot.simTimeSec : nowMs * 0.001;
    const earthYawRad = 1.45 + simTimeSec * EARTH_ROT_RATE_RAD_S;
    writeScaledRotZTranslationMat4(
      this.earthProxyCenter[0],
      this.earthProxyCenter[1],
      this.earthProxyCenter[2],
      earthProxyR,
      earthYawRad,
      this.earthModelMat
    );
    mat4Multiply(viewProjMat, this.earthModelMat, this.earthMvpMat);

    // Tidally lock Moon prime meridian (lon = 0, Mare Tranquillitatis near side) facing Earth!
    const moonYawRad = Math.atan2(-moonPosEci[1], -moonPosEci[0]);
    writeScaledRotZTranslationMat4(
      this.moonProxyCenter[0],
      this.moonProxyCenter[1],
      this.moonProxyCenter[2],
      moonProxyR,
      moonYawRad,
      this.moonModelMat
    );
    mat4Multiply(viewProjMat, this.moonModelMat, this.moonMvpMat);

    // -------------------------------------------------------------------------
    // 4. DYNAMIC OVERLAYS (LIMB RIMS, VECTORS, 3-BODY ARC, PERILUNE, PLUMES)
    // -------------------------------------------------------------------------
    this.worldOverlayBatch.reset();
    this.plumeBatch.reset();

    // Glowing view-aligned Earth atmospheric rim & Moon horizon rim
    if (overlays.terrainContours) {
      pushCelestialLimbRing(
        this.worldOverlayBatch,
        this.earthProxyCenter,
        earthProxyR,
        PALETTE.earthGlobeLimb,
        1.75,
        0.78
      );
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
        camPosRel,
        camera.mode,
        overlays,
        TRANQUILITY_TERRAIN_META,
        nowMs
      );
    }
    res.worldOverlayGpu.upload(this.worldOverlayBatch, gl.DYNAMIC_DRAW);
    res.plumeGpu.upload(this.plumeBatch, gl.DYNAMIC_DRAW);

    const isCockpit = camera.mode === "COCKPIT_LPD";
    drawLists.bloomIntensity = 0.94;

    // =========================================================================
    // PASS 1 (+ Pass 4 depth pre-pass): Solid Matte-Void Depth Occluders
    // =========================================================================
    drawLists.pushOccluder(res.earthOccluderGpu, this.earthMvpMat);
    drawLists.pushOccluder(res.moonOccluderGpu, this.moonMvpMat);

    if (!isCockpit) {
      if (stackConfig === "SIVB_STACK") {
        drawLists.pushOccluder(res.s4bClosedOccluderGpu, this.vehicleMvpMat);
        drawLists.pushOccluder(res.csmOccluderGpu, this.csmSubMvpMat);
      } else {
        drawLists.pushOccluder(res.csmOccluderGpu, this.vehicleMvpMat);
        if (stackConfig === "CSM_LM_DOCKED") {
          drawLists.pushOccluder(res.lmOccluderGpu, this.lmDockedMvpMat);
        }
      }
    }
    for (let i = 0; i < drawLists.companionCount; i++) {
      const item = drawLists.companions[i];
      if (item.gpu) {
        drawLists.pushOccluder(item.gpu.occluderGpu, item.mvp);
      }
    }

    // =========================================================================
    // PASS 2: Chimera X-Ray Back-Edges
    // =========================================================================
    if (overlays.terrainContours) {
      drawLists.pushXrayLine(
        res.earthLineGpu,
        this.earthMvpMat,
        0.72,
        0,
        0.12,
        XRAY_RGB.earth,
        0.85
      );
      drawLists.pushXrayLine(res.moonLineGpu, this.moonMvpMat, 0.72, 0, 0.11, XRAY_RGB.moon, 0.85);
    }
    if (!isCockpit) {
      if (stackConfig === "SIVB_STACK") {
        drawLists.pushXrayLine(
          res.s4bClosedLineGpu,
          this.vehicleMvpMat,
          0.82,
          0.00004,
          0.14,
          XRAY_RGB.saturnV,
          0.78
        );
        drawLists.pushXrayLine(
          res.csmStowedLineGpu,
          this.csmSubMvpMat,
          0.84,
          0.00004,
          0.14,
          XRAY_RGB.csm,
          0.78
        );
      } else {
        drawLists.pushXrayLine(
          res.csmFreeLineGpu,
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
        if (stackConfig === "CSM_LM_DOCKED") {
          drawLists.pushXrayLine(
            res.lmLineGpu,
            this.lmDockedMvpMat,
            0.82,
            0.00004,
            0.14,
            XRAY_RGB.lm,
            0.78
          );
        }
      }
    }
    for (let i = 0; i < drawLists.companionCount; i++) {
      const item = drawLists.companions[i];
      if (item.gpu) {
        drawLists.pushXrayLine(
          item.gpu.lineGpu,
          item.mvp,
          0.8,
          0.00004,
          0.12,
          XRAY_RGB.saturnV,
          0.78
        );
      }
    }

    // =========================================================================
    // PASS 3: Front Primary Crisp Edges + Additive Plumes
    // =========================================================================
    if (overlays.terrainContours) {
      drawLists.pushFrontLine(res.earthLineGpu, this.earthMvpMat, 0);
      drawLists.pushFrontLine(res.moonLineGpu, this.moonMvpMat, 0);
    }
    drawLists.pushFrontLine(res.worldOverlayGpu, viewProjMat, 0);

    if (stackConfig === "SIVB_STACK") {
      drawLists.pushFrontLine(res.s4bClosedLineGpu, this.vehicleMvpMat, 0.00003);
      drawLists.pushFrontLine(res.s4bJ2BellLineGpu, this.vehicleMvpMat, 0.00003);
      drawLists.pushFrontLine(res.csmStowedLineGpu, this.csmSubMvpMat, 0.00003);
    } else {
      drawLists.pushFrontLine(res.csmFreeLineGpu, this.vehicleMvpMat, 0.00003);
      drawLists.pushFrontLine(res.spsBellLineGpu, this.vehicleMvpMat, 0.00003);
      if (stackConfig === "CSM_LM_DOCKED") {
        drawLists.pushFrontLine(res.lmLineGpu, this.lmDockedMvpMat, 0.00003);
      }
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

    // =========================================================================
    // PASS 4: Half-Res HDR Bloom Emissive Extraction
    // =========================================================================
    if (overlays.terrainContours) {
      drawLists.pushBloomLine(res.earthLineGpu, this.earthMvpMat);
      drawLists.pushBloomLine(res.moonLineGpu, this.moonMvpMat);
    }
    drawLists.pushBloomLine(res.worldOverlayGpu, viewProjMat);

    if (stackConfig === "SIVB_STACK") {
      drawLists.pushBloomLine(res.s4bClosedLineGpu, this.vehicleMvpMat);
      drawLists.pushBloomLine(res.s4bJ2BellLineGpu, this.vehicleMvpMat);
      drawLists.pushBloomLine(res.csmStowedLineGpu, this.csmSubMvpMat);
    } else {
      drawLists.pushBloomLine(res.csmFreeLineGpu, this.vehicleMvpMat);
      drawLists.pushBloomLine(res.spsBellLineGpu, this.vehicleMvpMat);
      if (stackConfig === "CSM_LM_DOCKED") {
        drawLists.pushBloomLine(res.lmLineGpu, this.lmDockedMvpMat);
      }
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

  dispose(): void {
    if (!this.gpu) {
      return;
    }
    this.gpu.csmFreeLineGpu.dispose();
    this.gpu.csmStowedLineGpu.dispose();
    this.gpu.csmOccluderGpu.dispose();
    this.gpu.spsBellLineGpu.dispose();
    this.gpu.s4bClosedLineGpu.dispose();
    this.gpu.s4bClosedOccluderGpu.dispose();
    this.gpu.s4bOpenLineGpu.dispose();
    this.gpu.s4bOpenOccluderGpu.dispose();
    this.gpu.s4bJ2BellLineGpu.dispose();
    this.gpu.lmLineGpu.dispose();
    this.gpu.lmOccluderGpu.dispose();
    this.gpu.earthLineGpu.dispose();
    this.gpu.earthOccluderGpu.dispose();
    this.gpu.moonLineGpu.dispose();
    this.gpu.moonOccluderGpu.dispose();
    this.gpu.worldOverlayGpu.dispose();
    this.gpu.plumeGpu.dispose();
    this.gpu = null;
  }
}
