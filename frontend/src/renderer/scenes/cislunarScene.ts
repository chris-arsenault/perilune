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
  DEG_TO_RAD,
  EARTH_MOON_DISTANCE_M,
  EARTH_RADIUS,
  IDENTITY_QUAT,
  MOON_RADIUS,
  TRANQUILITY_TERRAIN_META,
  type CameraState,
  type CislunarStackConfig,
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
} from "../geometry/celestialBodyGeometry";
import {
  CSM_GEOMETRY_CONSTANTS,
  buildCsmStaticGeometry,
  buildS4bJ2BellDynamicGeometry,
  buildS4bSlaGeometry,
  buildSivbStowedLmWireframe,
  buildSpsBellDynamicGeometry,
  isCsmCompanion,
  isLmCompanion,
  resolveCislunarLmStateInto,
  type MutableCislunarLmSeparationInfo,
} from "../geometry/csmGeometry";
import {
  buildLmOccluderMesh,
  buildLmWireframe,
  createDefaultLmGeometryState,
  type LmGeometryState,
} from "../geometry/lmGeometry";
import {
  APOLLO11_SUN_DIR_ECI,
  computeCislunarSunVisibility,
  transformDirMat4Into,
  transformPointMat4Into,
} from "../lightingMath";
import { LineSegmentBatch } from "../lineBuffer";
import type { GpuLineBuffer, GpuSolidMesh } from "../linePipeline";
import {
  clamp,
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

interface CislunarGpuResources {
  readonly csmFreeLineGpu: GpuLineBuffer;
  readonly csmStowedLineGpu: GpuLineBuffer;
  readonly csmCompanionLineGpu: GpuLineBuffer;
  readonly csmCompanionOccluderGpu: GpuSolidMesh;
  readonly csmOccluderGpu: GpuSolidMesh;
  readonly spsBellLineGpu: GpuLineBuffer;
  readonly s4bClosedLineGpu: GpuLineBuffer;
  readonly s4bClosedOccluderGpu: GpuSolidMesh;
  readonly s4bOpenLineGpu: GpuLineBuffer;
  readonly s4bOpenOccluderGpu: GpuSolidMesh;
  readonly s4bJ2BellLineGpu: GpuLineBuffer;
  readonly stowedSlaLmLineGpu: GpuLineBuffer;
  readonly lmLineGpu: GpuLineBuffer;
  readonly lmOccluderGpu: GpuSolidMesh;
  readonly earthLineGpu: GpuLineBuffer;
  readonly earthOccluderGpu: GpuSolidMesh;
  readonly moonLineGpu: GpuLineBuffer;
  readonly moonOccluderGpu: GpuSolidMesh;
  readonly backdropOverlayGpu: GpuLineBuffer;
  readonly worldOverlayGpu: GpuLineBuffer;
  readonly plumeGpu: GpuLineBuffer;
  readonly s4bOpenCompanion: CompanionGpuEntry;
  readonly lmCompanion: CompanionGpuEntry;
  readonly csmCompanion: CompanionGpuEntry;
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
  private readonly lmBatch = new LineSegmentBatch(2048);
  private readonly stowedSlaLmBatch = new LineSegmentBatch(2048);
  private readonly backdropOverlayBatch = new LineSegmentBatch(256);
  private readonly worldOverlayBatch = new LineSegmentBatch(4096);
  private readonly plumeBatch = new LineSegmentBatch(2048);

  // Reusable LM geometry & separation state (zero per-frame allocations)
  private readonly defaultLmState: LmGeometryState = createDefaultLmGeometryState();
  private readonly lmState: {
    dps: LmGeometryState["dps"];
    propellant: LmGeometryState["propellant"];
    legs: LmGeometryState["legs"];
    radarAntennaPosition: LmGeometryState["radarAntennaPosition"];
    showContactProbes: boolean;
    gearDeployFrac: number;
  } = {
    dps: this.defaultLmState.dps,
    propellant: this.defaultLmState.propellant,
    legs: this.defaultLmState.legs,
    radarAntennaPosition: this.defaultLmState.radarAntennaPosition,
    showContactProbes: false,
    gearDeployFrac: 0,
  };
  private readonly lmSepInfo: MutableCislunarLmSeparationInfo = {
    isUndockedOrDoi: false,
    primaryIsLm: false,
    focusOnLm: false,
    lmGearDeployFrac: 0,
    syntheticSepM: 0,
  };
  private readonly syntheticDoiDps = {
    ignited: true,
    throttleActual: 0.75,
    gimbalPitchRad: 0,
    gimbalRollRad: 0,
    chamberTempK: 1850,
    exhaustPlumeFactor: 0.75,
  };
  private uploadedLmGearFrac = -1;
  private uploadedLmShowProbes = false;
  private uploadedLmDpsHot = false;
  private uploadedLmGimbalPitch = 0;
  private uploadedLmGimbalRoll = 0;
  private uploadedStowedSlaGearFrac = -1;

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

  // Pre-allocated Float64 scratch vectors (zero per-frame allocations)
  private readonly structOriginVehRel: Vec3Mut = [0, 0, 0];
  private readonly compVehRel: Vec3Mut = [0, 0, 0];
  private readonly earthCamRel: Vec3Mut = [0, 0, 0];
  private readonly moonCamRel: Vec3Mut = [0, 0, 0];
  private readonly plumeLightPosScratch: Vec3Mut = [0, 0, 0];
  private readonly plumeStartScratch: Vec3Mut = [0, 0, 0];
  private readonly plumeDirScratch: Vec3Mut = [0, 0, -1];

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

    // 1. CSM-107 Columbia static assemblies (deployed HGA for free/docked, stowed HGA for SIVB_STACK,
    //    and CG-centered CSM + cold SPS bell for companion rendering during LM_UNDOCKING / DOI_BURN)
    const csmFree = buildCsmStaticGeometry({ highGainDeployed: true });
    const csmStowed = buildCsmStaticGeometry({ highGainDeployed: false });
    const csmCompBuilt = buildCsmStaticGeometry({ zOffsetM: -5.0, highGainDeployed: true });
    buildSpsBellDynamicGeometry(csmCompBuilt.wireframe, 0, 0, false, -5.0);
    const csmFreeLineGpu = linePipeline.createLineBuffer();
    csmFreeLineGpu.upload(csmFree.wireframe, gl.STATIC_DRAW);
    const csmStowedLineGpu = linePipeline.createLineBuffer();
    csmStowedLineGpu.upload(csmStowed.wireframe, gl.STATIC_DRAW);
    const csmCompanionLineGpu = linePipeline.createLineBuffer();
    csmCompanionLineGpu.upload(csmCompBuilt.wireframe, gl.STATIC_DRAW);
    const csmCompanionOccluderGpu = linePipeline.createSolidMesh(csmCompBuilt.occluder);
    const csmOccluderGpu = linePipeline.createSolidMesh(csmFree.occluder);

    // 2. Dynamic gimbaled SPS & J-2 engine bell buffers
    const spsBellLineGpu = linePipeline.createLineBuffer();
    const s4bJ2BellLineGpu = linePipeline.createLineBuffer();

    // 3. S-IVB + IU + SLA static assemblies:
    //    - Closed shroud (`SIVB_STACK`, J-2 bell driven dynamically) + stowed folded-gear LM-5 inside SLA
    //    - Open 4-petal hinged SLA centered at `s4bCenterZM` (`s4b-spent` companion with cold J-2)
    const s4bClosed = buildS4bSlaGeometry({
      slaPanelsDeployed: false,
      zShiftM: 0,
      includeStaticJ2Bell: false,
    });
    const s4bClosedLineGpu = linePipeline.createLineBuffer();
    s4bClosedLineGpu.upload(s4bClosed.wireframe, gl.STATIC_DRAW);
    const s4bClosedOccluderGpu = linePipeline.createSolidMesh(s4bClosed.occluder);

    this.stowedSlaLmBatch.reset();
    buildSivbStowedLmWireframe(this.stowedSlaLmBatch, 0, 0);
    const stowedSlaLmLineGpu = linePipeline.createLineBuffer();
    stowedSlaLmLineGpu.upload(this.stowedSlaLmBatch, gl.DYNAMIC_DRAW);
    this.uploadedStowedSlaGearFrac = 0;

    const s4bOpen = buildS4bSlaGeometry({
      slaPanelsDeployed: true,
      zShiftM: -CSM_GEOMETRY_CONSTANTS.s4bCenterZM,
      includeStaticJ2Bell: true,
    });
    const s4bOpenLineGpu = linePipeline.createLineBuffer();
    s4bOpenLineGpu.upload(s4bOpen.wireframe, gl.STATIC_DRAW);
    const s4bOpenOccluderGpu = linePipeline.createSolidMesh(s4bOpen.occluder);

    // 4. LM-5 Eagle dynamic geometry (starts folded/stowed gearDeployFrac = 0 for SLA/TD&E/Coast/LOI,
    //    smoothly articulating 0 -> 1 during LM_UNDOCKING and DOI_BURN!)
    this.lmBatch.reset();
    this.lmState.dps = this.defaultLmState.dps;
    this.lmState.propellant = this.defaultLmState.propellant;
    this.lmState.legs = this.defaultLmState.legs;
    this.lmState.showContactProbes = false;
    this.lmState.gearDeployFrac = 0;
    buildLmWireframe(this.lmBatch, this.lmState);
    const lmLineGpu = linePipeline.createLineBuffer();
    lmLineGpu.upload(this.lmBatch, gl.DYNAMIC_DRAW);
    this.uploadedLmGearFrac = 0;
    this.uploadedLmShowProbes = false;
    this.uploadedLmDpsHot = false;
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
    const backdropOverlayGpu = linePipeline.createLineBuffer();
    const worldOverlayGpu = linePipeline.createLineBuffer();
    const plumeGpu = linePipeline.createLineBuffer();

    this.gpu = {
      csmFreeLineGpu,
      csmStowedLineGpu,
      csmCompanionLineGpu,
      csmCompanionOccluderGpu,
      csmOccluderGpu,
      spsBellLineGpu,
      s4bClosedLineGpu,
      s4bClosedOccluderGpu,
      s4bOpenLineGpu,
      s4bOpenOccluderGpu,
      s4bJ2BellLineGpu,
      stowedSlaLmLineGpu,
      lmLineGpu,
      lmOccluderGpu,
      earthLineGpu,
      earthOccluderGpu,
      moonLineGpu,
      moonOccluderGpu,
      backdropOverlayGpu,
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
      csmCompanion: {
        lineGpu: csmCompanionLineGpu,
        occluderGpu: csmCompanionOccluderGpu,
      },
    };
  }

  onContextLost(): void {
    this.gpu = null;
    this.uploadedLmGearFrac = -1;
    this.uploadedStowedSlaGearFrac = -1;
  }

  private resolveCompanionGpu(
    res: CislunarGpuResources,
    comp: CompanionBodyState
  ): CompanionGpuEntry {
    if (isCsmCompanion(comp)) {
      return res.csmCompanion;
    }
    if (isLmCompanion(comp)) {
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
    drawLists: SceneDrawLists,
    graphics?: Readonly<GraphicsSettings>
  ): void {
    const res = this.gpu;
    if (!res) {
      return;
    }
    const { gl } = ctx;
    const activeGraphics = graphics ?? drawLists.graphics;

    const cislunar = snapshot?.cislunar;
    const stackConfig: CislunarStackConfig = cislunar?.stackConfig ?? "SIVB_STACK";
    const originEci: Vec3 = snapshot ? snapshot.vehicle.positionEnuM : DEFAULT_CISLUNAR_POS_ECI;
    const vehicleAtt: Quat = snapshot ? snapshot.vehicle.attitude : IDENTITY_QUAT;
    const cgBody: Vec3 = snapshot ? snapshot.vehicle.mass.cgBodyM : DEFAULT_CG_BODY;
    const camPosRel = camera.positionEnuM;
    const lmSep = resolveCislunarLmStateInto(snapshot, this.lmSepInfo);

    // Synchronize live LM-5 Eagle wireframe (folded legs during TLI/TD&E/Coast/LOI,
    // unfolding 0 -> 1 during LM_UNDOCKING / DOI_BURN, live glowing & gimbaled DPS bell during DOI)
    const showLmProbes = overlays.contactProbes && lmSep.lmGearDeployFrac > 0.05;
    const lmDpsHot =
      snapshot !== null &&
      (snapshot.phase === "DOI_BURN" || lmSep.primaryIsLm) &&
      (snapshot.vehicle.dps.ignited ||
        Boolean(snapshot.phase === "DOI_BURN" && cislunar?.engineIgnited));
    const useLiveVehicleDps = snapshot !== null && snapshot.vehicle.dps.ignited;
    const liveGimbalPitch = lmDpsHot
      ? useLiveVehicleDps
        ? snapshot.vehicle.dps.gimbalPitchRad
        : (cislunar?.gimbalPitchRad ?? 0)
      : 0;
    const liveGimbalRoll = lmDpsHot
      ? useLiveVehicleDps
        ? snapshot.vehicle.dps.gimbalRollRad
        : (cislunar?.gimbalYawRad ?? 0)
      : 0;
    const gimbalChanged =
      lmDpsHot &&
      (Math.abs(liveGimbalPitch - this.uploadedLmGimbalPitch) > 1e-4 ||
        Math.abs(liveGimbalRoll - this.uploadedLmGimbalRoll) > 1e-4);

    if (
      Math.abs(lmSep.lmGearDeployFrac - this.uploadedLmGearFrac) > 1e-4 ||
      showLmProbes !== this.uploadedLmShowProbes ||
      lmDpsHot !== this.uploadedLmDpsHot ||
      gimbalChanged
    ) {
      if (lmDpsHot && !useLiveVehicleDps) {
        this.syntheticDoiDps.gimbalPitchRad = liveGimbalPitch;
        this.syntheticDoiDps.gimbalRollRad = liveGimbalRoll;
        this.lmState.dps = this.syntheticDoiDps;
      } else {
        this.lmState.dps = useLiveVehicleDps ? snapshot.vehicle.dps : this.defaultLmState.dps;
      }
      this.lmState.propellant = snapshot
        ? snapshot.vehicle.propellant
        : this.defaultLmState.propellant;
      this.lmState.legs =
        snapshot && snapshot.vehicle.legs.length === 4
          ? snapshot.vehicle.legs
          : this.defaultLmState.legs;
      this.lmState.showContactProbes = showLmProbes;
      this.lmState.gearDeployFrac = lmSep.lmGearDeployFrac;
      this.lmBatch.reset();
      buildLmWireframe(this.lmBatch, this.lmState);
      res.lmLineGpu.upload(this.lmBatch, gl.DYNAMIC_DRAW);
      this.uploadedLmGearFrac = lmSep.lmGearDeployFrac;
      this.uploadedLmShowProbes = showLmProbes;
      this.uploadedLmDpsHot = lmDpsHot;
      this.uploadedLmGimbalPitch = liveGimbalPitch;
      this.uploadedLmGimbalRoll = liveGimbalRoll;
    }

    // -------------------------------------------------------------------------
    // 1. ACTIVE SPACECRAFT VEHICLE-CENTERED TRANSFORM (ZERO FLOAT32 JITTER!)
    // -------------------------------------------------------------------------
    writeNegatedQuatRotatedVec3(vehicleAtt, cgBody, this.structOriginVehRel);
    mat4ModelBodyToCamRel(this.structOriginVehRel, vehicleAtt, camPosRel, this.vehicleModelMat);
    mat4Multiply(viewProjMat, this.vehicleModelMat, this.vehicleMvpMat);

    const drawDockedOrSyntheticLm =
      !lmSep.primaryIsLm &&
      (lmSep.isUndockedOrDoi
        ? lmSep.syntheticSepM > 0
        : stackConfig === "CSM_LM_DOCKED" && cislunar?.lmDocked !== false);

    if (lmSep.primaryIsLm) {
      // Primary spacecraft is LM-5 Eagle (e.g. during LM_UNDOCKING / DOI_BURN with CSM companion)
    } else if (stackConfig === "SIVB_STACK") {
      // S-IVB + closed SLA at `vehicleMvpMat`, CSM-107 shifted +27.0 m along local +Z
      mat4Multiply(this.vehicleModelMat, this.csmZShiftLocalMat, this.csmSubModelMat);
      mat4Multiply(viewProjMat, this.csmSubModelMat, this.csmSubMvpMat);

      if (Math.abs(lmSep.lmGearDeployFrac - this.uploadedStowedSlaGearFrac) > 1e-4) {
        this.stowedSlaLmBatch.reset();
        buildSivbStowedLmWireframe(this.stowedSlaLmBatch, lmSep.lmGearDeployFrac, 0);
        res.stowedSlaLmLineGpu.upload(this.stowedSlaLmBatch, gl.DYNAMIC_DRAW);
        this.uploadedStowedSlaGearFrac = lmSep.lmGearDeployFrac;
      }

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
      const spsIgnited =
        Boolean(cislunar && cislunar.activeEngine === "SPS" && cislunar.engineIgnited) &&
        snapshot?.phase !== "DOI_BURN";
      buildSpsBellDynamicGeometry(
        this.spsBellBatch,
        spsIgnited ? (cislunar?.gimbalPitchRad ?? 0) : 0,
        spsIgnited ? (cislunar?.gimbalYawRad ?? 0) : 0,
        spsIgnited,
        0
      );
      res.spsBellLineGpu.upload(this.spsBellBatch, gl.DYNAMIC_DRAW);

      if (drawDockedOrSyntheticLm) {
        // Nose-to-nose LM-5 Eagle mated flush at CSM collar (or separating along +Z during undocking/DOI)
        this.lmDockedLocalMat[14] =
          CSM_GEOMETRY_CONSTANTS.lmDockedOriginBodyM[2] + lmSep.syntheticSepM;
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
        mat4ModelBodyToCamRel(this.compVehRel, comp.attitude, camPosRel, slot.modelMat);
        mat4Multiply(viewProjMat, slot.modelMat, slot.mvp);
      }
    }

    // -------------------------------------------------------------------------
    // 3. 100% REAL-SCALE EARTH & MOON (KSP DUAL-LAYER BACKDROP vs UNIFIED MAP)
    // -------------------------------------------------------------------------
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

    // Tidally lock Moon prime meridian (lon = 0, Mare Tranquillitatis near side) facing Earth!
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

    // -------------------------------------------------------------------------
    // 4. DYNAMIC OVERLAYS (LIMB RIMS, MAP RETICLES, VECTORS, 3-BODY ARC, PLUMES)
    // -------------------------------------------------------------------------
    this.backdropOverlayBatch.reset();
    this.worldOverlayBatch.reset();
    this.plumeBatch.reset();

    // Glowing view-aligned real-scale Earth atmospheric rim & Moon horizon rim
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

    // KSP-style Map View tactical body reticles (fades smoothly to 0 as you zoom in!)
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

    // Lighting context: historical July 1969 inertial Sun + exact Earth/Moon umbra & penumbra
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

    // Dynamic engine plume spill light + ray-marched vacuum plumes (J-2 TLI / SPS LOI / LM DPS DOI)
    if (overlays.thrustAndRcsPlumes) {
      const j2Active =
        stackConfig === "SIVB_STACK" &&
        !lmSep.primaryIsLm &&
        Boolean(cislunar && cislunar.activeEngine === "J2_TLI" && cislunar.engineIgnited);
      const spsActive =
        !lmSep.primaryIsLm &&
        stackConfig !== "SIVB_STACK" &&
        Boolean(cislunar && cislunar.activeEngine === "SPS" && cislunar.engineIgnited) &&
        snapshot?.phase !== "DOI_BURN";

      if (j2Active) {
        transformPointMat4Into(this.vehicleModelMat, 0, 0, -2.5, this.plumeLightPosScratch);
        drawLists.setPlumeLight(
          this.plumeLightPosScratch[0],
          this.plumeLightPosScratch[1],
          this.plumeLightPosScratch[2],
          0.42,
          0.84,
          1.0,
          1.05,
          48
        );
        if (activeGraphics.volumetricPlumes) {
          const gp = cislunar?.gimbalPitchRad ?? 0;
          const gy = cislunar?.gimbalYawRad ?? 0;
          const cx = Math.cos(gy);
          const sx = Math.sin(gy);
          const cy = Math.cos(gp);
          const sy = Math.sin(gp);
          transformPointMat4Into(this.vehicleModelMat, 0, 0, -3.0, this.plumeStartScratch);
          transformDirMat4Into(this.vehicleModelMat, -cx * sy, sx, -cx * cy, this.plumeDirScratch);
          const slot = drawLists.acquireVolumetricSlot();
          if (
            buildOrientedPlumeBoxTransform(
              this.plumeStartScratch[0],
              this.plumeStartScratch[1],
              this.plumeStartScratch[2],
              this.plumeDirScratch[0],
              this.plumeDirScratch[1],
              this.plumeDirScratch[2],
              26,
              5.6,
              viewProjMat,
              slot.modelMat,
              slot.invModelMat,
              slot.mvp
            )
          ) {
            slot.kind = VOLUMETRIC_KIND.ROCKET_PLUME_VACUUM;
            slot.intensity = 1.05;
            slot.atmoDensity = 0;
            slot.coreColor[0] = 0.88;
            slot.coreColor[1] = 0.98;
            slot.coreColor[2] = 1.0;
            slot.outerColor[0] = 0.44;
            slot.outerColor[1] = 0.44;
            slot.outerColor[2] = 1.0;
            slot.nozzleRadiusFrac = 0.2;
            slot.timeSec = timeSec;
          }
        }
      } else if (spsActive) {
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
          const gp = cislunar?.gimbalPitchRad ?? 0;
          const gy = cislunar?.gimbalYawRad ?? 0;
          const cx = Math.cos(gy);
          const sx = Math.sin(gy);
          const cy = Math.cos(gp);
          const sy = Math.sin(gp);
          transformPointMat4Into(this.vehicleModelMat, 0, 0, -2.38, this.plumeStartScratch);
          transformDirMat4Into(this.vehicleModelMat, -cx * sy, sx, -cx * cy, this.plumeDirScratch);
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
            slot.intensity = 0.95;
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
      } else if (lmDpsHot) {
        const lmMat = lmSep.primaryIsLm ? this.vehicleModelMat : this.lmDockedModelMat;
        transformPointMat4Into(lmMat, 0, 0, -2.4, this.plumeLightPosScratch);
        drawLists.setPlumeLight(
          this.plumeLightPosScratch[0],
          this.plumeLightPosScratch[1],
          this.plumeLightPosScratch[2],
          1.0,
          0.66,
          0.26,
          0.95,
          26
        );
        if (activeGraphics.volumetricPlumes) {
          const cx = Math.cos(liveGimbalRoll);
          const sx = Math.sin(liveGimbalRoll);
          const cy = Math.cos(liveGimbalPitch);
          const sy = Math.sin(liveGimbalPitch);
          transformPointMat4Into(lmMat, 0, 0, -2.0, this.plumeStartScratch);
          transformDirMat4Into(lmMat, -cx * sy, sx, -cx * cy, this.plumeDirScratch);
          const slot = drawLists.acquireVolumetricSlot();
          if (
            buildOrientedPlumeBoxTransform(
              this.plumeStartScratch[0],
              this.plumeStartScratch[1],
              this.plumeStartScratch[2],
              this.plumeDirScratch[0],
              this.plumeDirScratch[1],
              this.plumeDirScratch[2],
              14,
              3.4,
              viewProjMat,
              slot.modelMat,
              slot.invModelMat,
              slot.mvp
            )
          ) {
            slot.kind = VOLUMETRIC_KIND.ROCKET_PLUME_VACUUM;
            slot.intensity = 0.9;
            slot.atmoDensity = 0;
            slot.coreColor[0] = 1.0;
            slot.coreColor[1] = 0.94;
            slot.coreColor[2] = 0.82;
            slot.outerColor[0] = 1.0;
            slot.outerColor[1] = 0.58;
            slot.outerColor[2] = 0.22;
            slot.nozzleRadiusFrac = 0.22;
            slot.timeSec = timeSec;
          }
        }
      }
    }

    // =========================================================================
    // PASS 1 (+ Pass 4 depth pre-pass): Lit Dark Technical Surfaces & Occluders
    // =========================================================================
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
      if (lmSep.primaryIsLm) {
        drawLists.pushOccluder(
          res.lmOccluderGpu,
          this.vehicleMvpMat,
          this.vehicleModelMat,
          SURFACE_MATERIAL_KIND.VEHICLE_HULL,
          RIM_RGB.lm,
          0.56,
          true,
          SILHOUETTE_RGBA.vehicle,
          1.35
        );
      } else if (stackConfig === "SIVB_STACK") {
        drawLists.pushOccluder(
          res.s4bClosedOccluderGpu,
          this.vehicleMvpMat,
          this.vehicleModelMat,
          SURFACE_MATERIAL_KIND.VEHICLE_HULL,
          RIM_RGB.vehicle,
          0.52,
          true,
          SILHOUETTE_RGBA.vehicle,
          1.35
        );
        drawLists.pushOccluder(
          res.csmOccluderGpu,
          this.csmSubMvpMat,
          this.csmSubModelMat,
          SURFACE_MATERIAL_KIND.VEHICLE_HULL,
          RIM_RGB.vehicle,
          0.55,
          true,
          SILHOUETTE_RGBA.vehicle,
          1.35
        );
      } else {
        drawLists.pushOccluder(
          res.csmOccluderGpu,
          this.vehicleMvpMat,
          this.vehicleModelMat,
          SURFACE_MATERIAL_KIND.VEHICLE_HULL,
          RIM_RGB.vehicle,
          0.55,
          true,
          SILHOUETTE_RGBA.vehicle,
          1.35
        );
        if (drawDockedOrSyntheticLm) {
          drawLists.pushOccluder(
            res.lmOccluderGpu,
            this.lmDockedMvpMat,
            this.lmDockedModelMat,
            SURFACE_MATERIAL_KIND.VEHICLE_HULL,
            RIM_RGB.lm,
            0.54,
            true,
            SILHOUETTE_RGBA.vehicle,
            1.3
          );
        }
      }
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

    // =========================================================================
    // PASS 2: Chimera X-Ray Back-Edges
    // =========================================================================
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
      if (lmSep.primaryIsLm) {
        drawLists.pushXrayLine(
          res.lmLineGpu,
          this.vehicleMvpMat,
          0.82,
          0.00004,
          0.14,
          XRAY_RGB.lm,
          0.78
        );
      } else if (stackConfig === "SIVB_STACK") {
        drawLists.pushXrayLine(
          res.s4bClosedLineGpu,
          this.vehicleMvpMat,
          0.82,
          0.00004,
          0.14,
          XRAY_RGB.saturnV,
          0.78
        );
        // Folded-gear LM-5 Eagle visible inside the closed S-IVB SLA shroud via Chimera X-ray
        if (res.stowedSlaLmLineGpu.segmentCount > 0) {
          drawLists.pushXrayLine(
            res.stowedSlaLmLineGpu,
            this.vehicleMvpMat,
            0.86,
            0.00004,
            0.46,
            XRAY_RGB.stowedLm,
            0.12
          );
        }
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
        if (drawDockedOrSyntheticLm) {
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

    if (lmSep.primaryIsLm) {
      drawLists.pushFrontLine(res.lmLineGpu, this.vehicleMvpMat, 0.00003);
    } else if (stackConfig === "SIVB_STACK") {
      drawLists.pushFrontLine(res.s4bClosedLineGpu, this.vehicleMvpMat, 0.00003);
      drawLists.pushFrontLine(res.s4bJ2BellLineGpu, this.vehicleMvpMat, 0.00003);
      drawLists.pushFrontLine(res.csmStowedLineGpu, this.csmSubMvpMat, 0.00003);
    } else {
      drawLists.pushFrontLine(res.csmFreeLineGpu, this.vehicleMvpMat, 0.00003);
      drawLists.pushFrontLine(res.spsBellLineGpu, this.vehicleMvpMat, 0.00003);
      if (drawDockedOrSyntheticLm) {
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
    if (overlays.terrainContours && !useBackdrop) {
      drawLists.pushBloomLine(res.earthLineGpu, this.earthMvpMat);
      drawLists.pushBloomLine(res.moonLineGpu, this.moonMvpMat);
    }
    drawLists.pushBloomLine(res.worldOverlayGpu, viewProjMat);

    if (lmSep.primaryIsLm) {
      drawLists.pushBloomLine(res.lmLineGpu, this.vehicleMvpMat);
    } else if (stackConfig === "SIVB_STACK") {
      drawLists.pushBloomLine(res.s4bClosedLineGpu, this.vehicleMvpMat);
      drawLists.pushBloomLine(res.s4bJ2BellLineGpu, this.vehicleMvpMat);
      drawLists.pushBloomLine(res.csmStowedLineGpu, this.csmSubMvpMat);
    } else {
      drawLists.pushBloomLine(res.csmFreeLineGpu, this.vehicleMvpMat);
      drawLists.pushBloomLine(res.spsBellLineGpu, this.vehicleMvpMat);
      if (drawDockedOrSyntheticLm) {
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
    this.gpu.csmCompanionLineGpu.dispose();
    this.gpu.csmCompanionOccluderGpu.dispose();
    this.gpu.csmOccluderGpu.dispose();
    this.gpu.spsBellLineGpu.dispose();
    this.gpu.s4bClosedLineGpu.dispose();
    this.gpu.s4bClosedOccluderGpu.dispose();
    this.gpu.s4bOpenLineGpu.dispose();
    this.gpu.s4bOpenOccluderGpu.dispose();
    this.gpu.s4bJ2BellLineGpu.dispose();
    this.gpu.stowedSlaLmLineGpu.dispose();
    this.gpu.lmLineGpu.dispose();
    this.gpu.lmOccluderGpu.dispose();
    this.gpu.earthLineGpu.dispose();
    this.gpu.earthOccluderGpu.dispose();
    this.gpu.moonLineGpu.dispose();
    this.gpu.moonOccluderGpu.dispose();
    this.gpu.backdropOverlayGpu.dispose();
    this.gpu.worldOverlayGpu.dispose();
    this.gpu.plumeGpu.dispose();
    this.gpu = null;
    this.uploadedLmGearFrac = -1;
    this.uploadedStowedSlaGearFrac = -1;
  }
}
