/**
 * Saturn V Launch (`LAUNCH_TLI`) `SceneDriver` managing the 110.6 m SA-506
 * launch vehicle, KSC Launch Complex 39A + 120 m LUT, curved Earth orbital
 * sphere-cap occluder & lat/lon grid, receding detached spent stages
 * (`CompanionDrawItem[]`), and ambient-pressure F-1/J-2 plumes + Max-Q cones.
 */

import {
  EARTH_RADIUS,
  IDENTITY_QUAT,
  TRANQUILITY_TERRAIN_META,
  type CameraState,
  type GraphicsSettings,
  type MissionStageId,
  type ObservatorySnapshot,
  type Quat,
  type RenderOverlayFlags,
  type Vec3,
} from "../../contracts";
import { buildDynamicOverlays } from "../dynamicOverlay";
import {
  KSC_GROUND_LEVEL_Z_M,
  buildEarthOrbitalShell,
  buildKscPadGeometry,
  computeEarthOrbitalShellKey,
  earthOrbitalShellKeysEqual,
  evaluateEarthAltitudeM,
  type EarthOrbitalShell,
  type KscPadGeometry,
} from "../geometry/kscPadGeometry";
import {
  buildKscArticulatedClamps,
  computeKscArticulatedPadState,
} from "../geometry/kscClampsGeometry";
import { appendKscAnimatedVehicles } from "../geometry/kscVehiclesGeometry";
import {
  SATURN_V_RENDER_CONSTANTS,
  buildDetachedSubAssemblyGeometry,
  buildSaturnVOccluderMesh,
  buildSaturnVStowedLmWireframe,
  buildSaturnVWireframe,
  classifyCompanionSubAssembly,
  createDefaultSaturnVGeometryState,
  saturnVAttachmentKey,
  type SaturnVGeometryState,
  type SaturnVSubAssemblyId,
} from "../geometry/saturnVGeometry";
import {
  KSC_LAUNCH_SUN_DIR_ENU,
  transformDirMat4Into,
  transformPointMat4Into,
} from "../lightingMath";
import { LineSegmentBatch, SolidMeshBuilder } from "../lineBuffer";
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
  ATMOSPHERE_KIND,
  SURFACE_MATERIAL_KIND,
  VOLUMETRIC_KIND,
  type CompanionGpuEntry,
  type SceneContext,
  type SceneDrawLists,
  type SceneDriver,
} from "./types";

interface SaturnLaunchGpu {
  readonly saturnVLineGpu: GpuLineBuffer;
  readonly stowedLmLineGpu: GpuLineBuffer;
  readonly saturnVOccluderGpu: GpuSolidMesh;
  readonly worldOverlayGpu: GpuLineBuffer;
  readonly plumeGpu: GpuLineBuffer;
  readonly kscPadLineGpu: GpuLineBuffer;
  readonly kscClampsLineGpu: GpuLineBuffer;
  readonly kscCoastLineGpu: GpuLineBuffer;
  readonly kscPadOccluderGpu: GpuSolidMesh;
  readonly earthGridGpu: GpuLineBuffer;
  readonly earthOccluderGpu: GpuSolidMesh;
  readonly detachedSubAssemblies: Map<SaturnVSubAssemblyId, CompanionGpuEntry>;
}

const DEFAULT_LAUNCH_POS_ENU: Vec3 = [0, 0, 32.3];

/**
 * SceneDriver for Apollo 11 Saturn V Launch to Earth Parking Orbit (`LAUNCH_TLI`).
 */
export class SaturnLaunchScene implements SceneDriver {
  readonly stageId: MissionStageId = "LAUNCH_TLI";

  private gpu: SaturnLaunchGpu | null = null;
  private kscPadGeo: KscPadGeometry | null = null;
  private earthShell: EarthOrbitalShell | null = null;
  private kscPadDirty = true;
  private earthShellDirty = true;
  private uploadedSvOccKey = "";
  private uploadedStowedLmGearFrac = -1;

  // Reusable CPU line batches (zero per-frame allocations once warmed up)
  private readonly saturnVBatch = new LineSegmentBatch(4096);
  private readonly stowedLmBatch = new LineSegmentBatch(2048);
  private readonly kscClampsBatch = new LineSegmentBatch(2048);
  private readonly worldOverlayBatch = new LineSegmentBatch(4096);
  private readonly plumeBatch = new LineSegmentBatch(2048);

  // Reusable mutable Saturn V state (zero per-frame allocations)
  private readonly defaultSvState: SaturnVGeometryState = createDefaultSaturnVGeometryState();
  private readonly svState: {
    activeStage: SaturnVGeometryState["activeStage"];
    enginesActive: number;
    centerEngineCutoff: boolean;
    interstageAttached: boolean;
    lesAttached: boolean;
    gimbalPitchRad: number;
    gimbalYawRad: number;
    engineThrustN: number;
    lmGearDeployFrac: number;
    includeStowedLm: boolean;
  } = {
    ...this.defaultSvState,
    lmGearDeployFrac: 0,
    includeStowedLm: false,
  };

  // Pre-allocated float32 matrices & scratch vectors
  private readonly vehicleModelMat = new Float32Array(16);
  private readonly vehicleMvpMat = new Float32Array(16);
  private readonly kscModelMat = new Float32Array(16);
  private readonly kscMvpMat = new Float32Array(16);
  private readonly earthModelMat = new Float32Array(16);
  private readonly earthMvpMat = new Float32Array(16);
  private readonly plumeLightPosScratch: Vec3Mut = [0, 0, 0];
  private readonly earthCenterCamRelScratch: Vec3Mut = [0, 0, 0];
  private readonly plumeStartScratch: Vec3Mut = [0, 0, 0];
  private readonly plumeDirScratch: Vec3Mut = [0, 0, -1];

  initGpu(ctx: SceneContext): void {
    if (this.gpu) {
      this.dispose();
    }
    const { linePipeline } = ctx;
    const emptySolid = new SolidMeshBuilder().build();

    this.gpu = {
      saturnVLineGpu: linePipeline.createLineBuffer(),
      stowedLmLineGpu: linePipeline.createLineBuffer(),
      saturnVOccluderGpu: linePipeline.createSolidMesh(emptySolid, true),
      worldOverlayGpu: linePipeline.createLineBuffer(),
      plumeGpu: linePipeline.createLineBuffer(),
      kscPadLineGpu: linePipeline.createLineBuffer(),
      kscClampsLineGpu: linePipeline.createLineBuffer(),
      kscCoastLineGpu: linePipeline.createLineBuffer(),
      kscPadOccluderGpu: linePipeline.createSolidMesh(emptySolid, false),
      earthGridGpu: linePipeline.createLineBuffer(),
      earthOccluderGpu: linePipeline.createSolidMesh(emptySolid, false),
      detachedSubAssemblies: new Map<SaturnVSubAssemblyId, CompanionGpuEntry>(),
    };

    this.uploadedSvOccKey = "";
    this.uploadedStowedLmGearFrac = -1;
    this.kscPadDirty = true;
    this.earthShellDirty = true;
  }

  onContextLost(): void {
    this.gpu = null;
    this.uploadedSvOccKey = "";
    this.uploadedStowedLmGearFrac = -1;
    this.kscPadDirty = true;
    this.earthShellDirty = true;
  }

  private syncEnvironmentToGpu(
    gl: WebGL2RenderingContext,
    res: SaturnLaunchGpu,
    refPosEnu: Vec3
  ): void {
    if (!this.kscPadGeo) {
      this.kscPadGeo = buildKscPadGeometry();
      this.kscPadDirty = true;
    }
    if (this.kscPadDirty) {
      res.kscPadLineGpu.upload(this.kscPadGeo.padBatch, gl.STATIC_DRAW);
      res.kscCoastLineGpu.upload(this.kscPadGeo.coastAndCorridorBatch, gl.STATIC_DRAW);
      res.kscPadOccluderGpu.upload(this.kscPadGeo.occluderMesh, gl.STATIC_DRAW);
      this.kscPadDirty = false;
    }

    const nextEarthKey = computeEarthOrbitalShellKey(refPosEnu, this.earthShell?.key ?? null);
    if (!this.earthShell || !earthOrbitalShellKeysEqual(this.earthShell.key, nextEarthKey)) {
      this.earthShell = buildEarthOrbitalShell(refPosEnu, nextEarthKey);
      this.earthShellDirty = true;
    }
    if (this.earthShellDirty && this.earthShell) {
      res.earthGridGpu.upload(this.earthShell.gridBatch, gl.DYNAMIC_DRAW);
      res.earthOccluderGpu.upload(this.earthShell.occluderMesh, gl.DYNAMIC_DRAW);
      this.earthShellDirty = false;
    }
  }

  private getOrCreateDetachedCompanionGpu(
    ctx: SceneContext,
    res: SaturnLaunchGpu,
    part: SaturnVSubAssemblyId
  ): CompanionGpuEntry {
    const existing = res.detachedSubAssemblies.get(part);
    if (existing) {
      return existing;
    }
    const built = buildDetachedSubAssemblyGeometry(part);
    const lineGpu = ctx.linePipeline.createLineBuffer();
    lineGpu.upload(built.wireframe, ctx.gl.STATIC_DRAW);
    const occluderGpu = ctx.linePipeline.createSolidMesh(built.occluder);
    const entry: CompanionGpuEntry = { lineGpu, occluderGpu };
    res.detachedSubAssemblies.set(part, entry);
    return entry;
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

    const refPosEnu = snapshot ? snapshot.vehicle.positionEnuM : DEFAULT_LAUNCH_POS_ENU;
    this.syncEnvironmentToGpu(gl, res, refPosEnu);

    const vehicleAtt: Quat = snapshot ? snapshot.vehicle.attitude : IDENTITY_QUAT;
    // Shift Saturn V structural origin by CG offset so rotation pivots cleanly about live CG
    const svOriginEnu: Vec3 = snapshot
      ? lmStructuralOriginEnu(
          snapshot.vehicle.positionEnuM,
          vehicleAtt,
          snapshot.vehicle.mass.cgBodyM
        )
      : DEFAULT_LAUNCH_POS_ENU;
    mat4ModelBodyToCamRel(svOriginEnu, vehicleAtt, camera.positionEnuM, this.vehicleModelMat);
    mat4Multiply(viewProjMat, this.vehicleModelMat, this.vehicleMvpMat);

    if (this.kscPadGeo) {
      mat4CameraRelativeTranslation(
        this.kscPadGeo.originEnuM,
        camera.positionEnuM,
        this.kscModelMat
      );
      mat4Multiply(viewProjMat, this.kscModelMat, this.kscMvpMat);
    }
    if (this.earthShell) {
      mat4CameraRelativeTranslation(
        this.earthShell.originEnuM,
        camera.positionEnuM,
        this.earthModelMat
      );
      mat4Multiply(viewProjMat, this.earthModelMat, this.earthMvpMat);
    }

    // Update reusable Saturn V state & rebuild per-frame articulated wireframe
    const launch = snapshot?.launch;
    if (launch) {
      this.svState.activeStage = launch.activeStage;
      this.svState.enginesActive = launch.enginesActive;
      this.svState.centerEngineCutoff = launch.centerEngineCutoff;
      this.svState.interstageAttached = launch.interstageAttached;
      this.svState.lesAttached = launch.lesAttached;
      this.svState.gimbalPitchRad = launch.gimbalPitchRad;
      this.svState.gimbalYawRad = launch.gimbalYawRad;
      this.svState.engineThrustN = launch.engineThrustN;
    } else {
      this.svState.activeStage = this.defaultSvState.activeStage;
      this.svState.enginesActive = this.defaultSvState.enginesActive;
      this.svState.centerEngineCutoff = this.defaultSvState.centerEngineCutoff;
      this.svState.interstageAttached = this.defaultSvState.interstageAttached;
      this.svState.lesAttached = this.defaultSvState.lesAttached;
      this.svState.gimbalPitchRad = this.defaultSvState.gimbalPitchRad;
      this.svState.gimbalYawRad = this.defaultSvState.gimbalYawRad;
      this.svState.engineThrustN = this.defaultSvState.engineThrustN;
    }

    this.svState.lmGearDeployFrac = clamp(
      snapshot?.mission?.propellants.lmGearDeployFrac ?? 0,
      0,
      1
    );
    this.svState.includeStowedLm = false;

    this.saturnVBatch.reset();
    buildSaturnVWireframe(this.saturnVBatch, this.svState);
    res.saturnVLineGpu.upload(this.saturnVBatch, gl.DYNAMIC_DRAW);

    // Upload stowed folded-gear LM-5 Eagle inside Saturn V SLA (cached while gearDeployFrac is constant)
    if (Math.abs(this.svState.lmGearDeployFrac - this.uploadedStowedLmGearFrac) > 1e-4) {
      this.stowedLmBatch.reset();
      buildSaturnVStowedLmWireframe(this.stowedLmBatch, this.svState.lmGearDeployFrac, 0);
      res.stowedLmLineGpu.upload(this.stowedLmBatch, gl.DYNAMIC_DRAW);
      this.uploadedStowedLmGearFrac = this.svState.lmGearDeployFrac;
    }

    const nextOccKey = saturnVAttachmentKey(this.svState);
    if (nextOccKey !== this.uploadedSvOccKey) {
      res.saturnVOccluderGpu.upload(buildSaturnVOccluderMesh(this.svState), gl.DYNAMIC_DRAW);
      this.uploadedSvOccKey = nextOccKey;
    }

    // Prepare receding detached spent-stage companion bodies (zero per-frame Float32Array allocations!)
    const companions = snapshot?.companionBodies;
    if (companions && companions.length > 0) {
      for (let i = 0; i < companions.length; i++) {
        const comp = companions[i];
        if (comp.docked) {
          continue;
        }
        const part = classifyCompanionSubAssembly(comp);
        if (!part) {
          continue;
        }
        const compGpu = this.getOrCreateDetachedCompanionGpu(ctx, res, part);
        const slot = drawLists.acquireCompanionSlot(compGpu);
        mat4ModelBodyToCamRel(comp.positionM, comp.attitude, camera.positionEnuM, slot.modelMat);
        mat4Multiply(viewProjMat, slot.modelMat, slot.mvp);
      }
    }

    // Rebuild dynamic articulated LC-39A clamps, TSMs, 9x LUT swing arms & animated KSC site
    // vehicles while near Kennedy Space Center (< 2,500 m from pad)
    const padDistM = Math.hypot(refPosEnu[0], refPosEnu[1], refPosEnu[2]);
    if (this.kscPadGeo && padDistM < 2_500) {
      this.kscClampsBatch.reset();
      const clampState = computeKscArticulatedPadState(snapshot, nowMs);
      buildKscArticulatedClamps(this.kscClampsBatch, clampState);
      appendKscAnimatedVehicles(this.kscClampsBatch, nowMs, refPosEnu, KSC_GROUND_LEVEL_Z_M);
      res.kscClampsLineGpu.upload(this.kscClampsBatch, gl.DYNAMIC_DRAW);
    } else if (res.kscClampsLineGpu.segmentCount > 0) {
      this.kscClampsBatch.reset();
      res.kscClampsLineGpu.upload(this.kscClampsBatch, gl.DYNAMIC_DRAW);
    }

    // Rebuild dynamic launch overlays (Earth limb, atmo arcs, plumes, Max-Q cone, vectors, ribbon)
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
        TRANQUILITY_TERRAIN_META,
        nowMs,
        activeGraphics.proceduralSurfaceFx
      );
    }
    res.worldOverlayGpu.upload(this.worldOverlayBatch, gl.DYNAMIC_DRAW);
    res.plumeGpu.upload(this.plumeBatch, gl.DYNAMIC_DRAW);

    const isCockpit = camera.mode === "COCKPIT_LPD";
    drawLists.bloomIntensity = 0.95;

    // Lighting context: KSC morning Sun (13:32 UTC) + dynamic F-1 / J-2 plume spill light
    drawLists.setSunLighting(KSC_LAUNCH_SUN_DIR_ENU, 1.0);
    const vehicleAltM = evaluateEarthAltitudeM(refPosEnu);
    const altFade = clamp(1 - Math.max(0, vehicleAltM) / 45_000, 0, 1);
    drawLists.setAmbientBounce(0.24, 0.38, 0.56, 0.14 + 0.22 * altFade);
    const timeSec = nowMs * 0.001;
    drawLists.lighting.timeSec = timeSec;

    // Subtle atmospheric aerial perspective below 60 km altitude (0 in upper atmosphere/vacuum)
    const aerialNorm = clamp(1 - Math.max(0, vehicleAltM) / 60_000, 0, 1);
    drawLists.aerialHazeIntensity = aerialNorm * aerialNorm * 0.85;

    // Smooth 0..1 anamorphic streak energy driven by F-1 liftoff, J-2 staging, and Max-Q aero peak
    let engineAnamorphic = 0;
    if (overlays.thrustAndRcsPlumes && this.svState.engineThrustN > 1_000) {
      if (this.svState.activeStage === 1) {
        engineAnamorphic = clamp(this.svState.engineThrustN / 33_850_000, 0.25, 1.0) * 0.88;
      } else if (this.svState.activeStage === 2) {
        engineAnamorphic = clamp(this.svState.engineThrustN / 5_100_000, 0.25, 1.0) * 0.52;
      } else {
        engineAnamorphic = clamp(this.svState.engineThrustN / 1_030_000, 0.25, 1.0) * 0.36;
      }
    }
    const qPa = launch?.aero.dynamicPressurePa ?? 0;
    const maxQAnamorphic = clamp((qPa - 14_000) / 22_000, 0, 1) * 0.45;
    drawLists.anamorphicIntensity = clamp(Math.max(engineAnamorphic, maxQAnamorphic), 0, 1);

    // Analytical curved Earth horizon atmosphere (ramps in smoothly as Saturn V climbs above 5 km)
    if (activeGraphics.rayMarchedAtmosphere) {
      const atmoRamp = clamp((vehicleAltM - 3_500) / 28_000, 0, 1);
      if (atmoRamp > 0.01) {
        this.earthCenterCamRelScratch[0] = -camera.positionEnuM[0];
        this.earthCenterCamRelScratch[1] = -camera.positionEnuM[1];
        this.earthCenterCamRelScratch[2] = -EARTH_RADIUS - camera.positionEnuM[2];
        drawLists.pushAtmosphere(
          this.earthCenterCamRelScratch,
          EARTH_RADIUS,
          EARTH_RADIUS + 145_000,
          KSC_LAUNCH_SUN_DIR_ENU,
          ATMOSPHERE_KIND.EARTH_RAYLEIGH_MIE,
          0.9 * atmoRamp,
          0
        );
      }
    }

    if (overlays.thrustAndRcsPlumes && this.svState.engineThrustN > 1_000) {
      const isSic = this.svState.activeStage === 1;
      const plumeZBody = isSic ? -5.0 : this.svState.activeStage === 2 ? 37.5 : 63.5;
      transformPointMat4Into(this.vehicleModelMat, 0, 0, plumeZBody, this.plumeLightPosScratch);
      if (isSic) {
        drawLists.setPlumeLight(
          this.plumeLightPosScratch[0],
          this.plumeLightPosScratch[1],
          this.plumeLightPosScratch[2],
          1.0,
          0.62,
          0.22,
          1.35,
          90
        );
      } else {
        drawLists.setPlumeLight(
          this.plumeLightPosScratch[0],
          this.plumeLightPosScratch[1],
          this.plumeLightPosScratch[2],
          0.42,
          0.84,
          1.0,
          0.95,
          55
        );
      }

      // Ray-marched volumetric Saturn V F-1 Mach-diamond plumes & J-2 vacuum bells
      if (activeGraphics.volumetricPlumes && this.svState.enginesActive > 0) {
        const cx = Math.cos(this.svState.gimbalYawRad);
        const sx = Math.sin(this.svState.gimbalYawRad);
        const cy = Math.cos(this.svState.gimbalPitchRad);
        const sy = Math.sin(this.svState.gimbalPitchRad);
        transformDirMat4Into(this.vehicleModelMat, -cx * sy, sx, -cx * cy, this.plumeDirScratch);

        if (isSic) {
          const atmoDensity = clamp((launch?.atmosphere.densityKgM3 ?? 1.225) / 1.225, 0, 1);
          const thrustFrac = clamp(this.svState.engineThrustN / 33_850_000, 0.35, 1.15);
          const baseAltAglM = Math.max(0, svOriginEnu[2]);
          const freePlumeLen = (54 + 34 * (1 - atmoDensity)) * clamp(thrustFrac, 0.6, 1.1);
          // Clamp downward F-1 plume at the flame-trench floor/deflector while over Pad 39A
          // so volumetric fire never punches below the -27.13 m trench floor
          const plumeLen =
            padDistM < 250
              ? Math.min(freePlumeLen, baseAltAglM + Math.abs(KSC_GROUND_LEVEL_Z_M) - 1.5)
              : freePlumeLen;
          const halfR = 3.9 + 5.8 * (1 - atmoDensity);
          const nozzleFrac = clamp(SATURN_V_RENDER_CONSTANTS.f1ExitRadiusM / halfR, 0.14, 0.72);
          const outR = SATURN_V_RENDER_CONSTANTS.f1OutboardRadiusM * 0.70710678;

          // 4 outboard F-1 plumes + center F-1 when not cut off
          for (let eIdx = 0; eIdx < 5; eIdx++) {
            if (eIdx === 0 && this.svState.centerEngineCutoff) {
              continue;
            }
            const ox = eIdx === 0 ? 0 : eIdx === 1 || eIdx === 4 ? outR : -outR;
            const oy = eIdx === 0 ? 0 : eIdx === 1 || eIdx === 2 ? outR : -outR;
            transformPointMat4Into(
              this.vehicleModelMat,
              ox,
              oy,
              SATURN_V_RENDER_CONSTANTS.f1ExitZM,
              this.plumeStartScratch
            );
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
              slot.kind = VOLUMETRIC_KIND.ROCKET_PLUME_ATMO;
              slot.intensity = 0.88 * thrustFrac;
              slot.atmoDensity = atmoDensity;
              slot.coreColor[0] = 1.0;
              slot.coreColor[1] = 0.96;
              slot.coreColor[2] = 0.84;
              slot.outerColor[0] = 1.0;
              slot.outerColor[1] = 0.48;
              slot.outerColor[2] = 0.14;
              slot.nozzleRadiusFrac = nozzleFrac;
              slot.timeSec = timeSec + eIdx * 0.17;
            }
          }

          // Volumetric bilateral North & South flame-trench fire blowback jets erupting out
          // of both LC-39A trench portals while Saturn V is below 95 m AGL
          if (baseAltAglM < 95 && activeGraphics.proceduralSurfaceFx) {
            const trenchFade = clamp(1 - baseAltAglM / 95, 0, 1) * clamp(thrustFrac, 0.25, 1.0);
            const trenchBlowZ = KSC_GROUND_LEVEL_Z_M + 4.4 - camera.positionEnuM[2];
            const trenchBlowX = -camera.positionEnuM[0];
            for (const dirSign of [-1, 1] as const) {
              const slot = drawLists.acquireVolumetricSlot();
              const startY = dirSign * 9.0 - camera.positionEnuM[1];
              if (
                buildOrientedPlumeBoxTransform(
                  trenchBlowX,
                  startY,
                  trenchBlowZ,
                  0,
                  dirSign * 0.988,
                  0.155,
                  92 + 48 * trenchFade,
                  8.4 + 4.6 * trenchFade,
                  viewProjMat,
                  slot.modelMat,
                  slot.invModelMat,
                  slot.mvp
                )
              ) {
                slot.kind = VOLUMETRIC_KIND.ROCKET_PLUME_ATMO;
                slot.intensity = 0.92 * trenchFade;
                slot.atmoDensity = 1.0;
                slot.coreColor[0] = 1.0;
                slot.coreColor[1] = 0.88;
                slot.coreColor[2] = 0.56;
                slot.outerColor[0] = 1.0;
                slot.outerColor[1] = 0.42;
                slot.outerColor[2] = 0.12;
                slot.nozzleRadiusFrac = 0.38;
                slot.timeSec = timeSec * 1.15 + (dirSign > 0 ? 0.5 : 0);
              }
            }
          }
        } else {
          // S-II (5x J-2 cluster) or S-IVB (1x J-2) vacuum ionization bell plume
          const isS2 = this.svState.activeStage === 2;
          const exitZ = isS2
            ? SATURN_V_RENDER_CONSTANTS.s2J2ExitZM
            : SATURN_V_RENDER_CONSTANTS.s4bJ2ExitZM;
          const plumeLen = isS2 ? 42 : 28;
          const halfR = isS2 ? 9.5 : 5.8;
          const baseNozzleR = isS2 ? 3.2 : SATURN_V_RENDER_CONSTANTS.j2ExitRadiusM;
          transformPointMat4Into(this.vehicleModelMat, 0, 0, exitZ, this.plumeStartScratch);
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
            slot.intensity = isS2 ? 1.05 : 0.95;
            slot.atmoDensity = 0;
            slot.coreColor[0] = 0.88;
            slot.coreColor[1] = 0.98;
            slot.coreColor[2] = 1.0;
            slot.outerColor[0] = 0.42;
            slot.outerColor[1] = 0.46;
            slot.outerColor[2] = 1.0;
            slot.nozzleRadiusFrac = clamp(baseNozzleR / halfR, 0.12, 0.72);
            slot.timeSec = timeSec;
          }
        }
      }
    }

    // PASS 1 (+ Pass 4 depth pre-pass): Lit Dark Technical Surfaces & Depth Occluders
    if (this.earthShell) {
      drawLists.pushOccluder(
        res.earthOccluderGpu,
        this.earthMvpMat,
        this.earthModelMat,
        SURFACE_MATERIAL_KIND.EARTH_GLOBE,
        RIM_RGB.earth,
        0.55,
        false
      );
    }
    if (this.kscPadGeo) {
      drawLists.pushOccluder(
        res.kscPadOccluderGpu,
        this.kscMvpMat,
        this.kscModelMat,
        SURFACE_MATERIAL_KIND.KSC_PAD,
        RIM_RGB.kscPad,
        0.24,
        false
      );
    }
    if (!isCockpit) {
      drawLists.pushOccluder(
        res.saturnVOccluderGpu,
        this.vehicleMvpMat,
        this.vehicleModelMat,
        SURFACE_MATERIAL_KIND.VEHICLE_HULL,
        RIM_RGB.vehicle,
        0.52,
        true,
        SILHOUETTE_RGBA.vehicle,
        1.45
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
          0.42,
          true,
          SILHOUETTE_RGBA.vehicle,
          1.25
        );
      }
    }

    // PASS 2: Chimera X-Ray Back-Edges
    if (this.kscPadGeo) {
      drawLists.pushXrayLine(
        res.kscPadLineGpu,
        this.kscMvpMat,
        0.78,
        0.00008,
        0.1,
        XRAY_RGB.terrain,
        0.82
      );
      if (res.kscClampsLineGpu.segmentCount > 0) {
        drawLists.pushXrayLine(
          res.kscClampsLineGpu,
          this.kscMvpMat,
          0.78,
          0.00008,
          0.12,
          XRAY_RGB.terrain,
          0.76
        );
      }
    }
    if (!isCockpit) {
      drawLists.pushXrayLine(
        res.saturnVLineGpu,
        this.vehicleMvpMat,
        0.84,
        0.00004,
        0.14,
        XRAY_RGB.saturnV,
        0.78
      );
      // Stowed folded-gear LM-5 Eagle visible through the Chimera X-ray SLA fairing from T+0
      if (res.stowedLmLineGpu.segmentCount > 0) {
        drawLists.pushXrayLine(
          res.stowedLmLineGpu,
          this.vehicleMvpMat,
          0.86,
          0.00004,
          0.46,
          XRAY_RGB.stowedLm,
          0.12
        );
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

    // PASS 3: Front Primary Crisp Edges
    if (overlays.terrainContours) {
      if (this.earthShell) {
        drawLists.pushFrontLine(res.earthGridGpu, this.earthMvpMat, 0.000002);
      }
      if (this.kscPadGeo) {
        drawLists.pushFrontLine(res.kscCoastLineGpu, this.kscMvpMat, 0.000003);
      }
    }
    if (this.kscPadGeo) {
      drawLists.pushFrontLine(res.kscPadLineGpu, this.kscMvpMat, 0.00004);
      if (res.kscClampsLineGpu.segmentCount > 0) {
        drawLists.pushFrontLine(res.kscClampsLineGpu, this.kscMvpMat, 0.000035);
      }
    }
    drawLists.pushFrontLine(res.worldOverlayGpu, viewProjMat, 0.000006);
    drawLists.pushFrontLine(res.saturnVLineGpu, this.vehicleMvpMat, 0.00003);
    for (let i = 0; i < drawLists.companionCount; i++) {
      const item = drawLists.companions[i];
      if (item.gpu) {
        drawLists.pushFrontLine(item.gpu.lineGpu, item.mvp, 0.00003);
      }
    }

    // PASS 3b: Additive Plumes + Max-Q Mach Shock Cones
    if (res.plumeGpu.segmentCount > 0) {
      drawLists.pushAdditiveLine(res.plumeGpu, viewProjMat, 0.000015);
    }

    // PASS 4: Half-Res HDR Bloom Emissive Extraction
    if (overlays.terrainContours && this.kscPadGeo) {
      drawLists.pushBloomLine(res.kscCoastLineGpu, this.kscMvpMat);
    }
    if (this.kscPadGeo) {
      drawLists.pushBloomLine(res.kscPadLineGpu, this.kscMvpMat);
      if (res.kscClampsLineGpu.segmentCount > 0) {
        drawLists.pushBloomLine(res.kscClampsLineGpu, this.kscMvpMat);
      }
    }
    drawLists.pushBloomLine(res.worldOverlayGpu, viewProjMat);
    drawLists.pushBloomLine(res.saturnVLineGpu, this.vehicleMvpMat);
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
    this.gpu.saturnVLineGpu.dispose();
    this.gpu.stowedLmLineGpu.dispose();
    this.gpu.saturnVOccluderGpu.dispose();
    this.gpu.worldOverlayGpu.dispose();
    this.gpu.plumeGpu.dispose();
    this.gpu.kscPadLineGpu.dispose();
    this.gpu.kscClampsLineGpu.dispose();
    this.gpu.kscCoastLineGpu.dispose();
    this.gpu.kscPadOccluderGpu.dispose();
    this.gpu.earthGridGpu.dispose();
    this.gpu.earthOccluderGpu.dispose();
    for (const comp of this.gpu.detachedSubAssemblies.values()) {
      comp.lineGpu.dispose();
      comp.occluderGpu.dispose();
    }
    this.gpu.detachedSubAssemblies.clear();
    this.gpu = null;
    this.uploadedSvOccKey = "";
    this.uploadedStowedLmGearFrac = -1;
  }
}
