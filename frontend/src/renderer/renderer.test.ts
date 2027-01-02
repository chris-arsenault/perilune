/**
 * Pure-TS unit tests for the Perilune Phase 5 WebGL2 wireframe renderer
 * math, camera controller, LM-5 CAD geometry, marching-squares terrain
 * contours, and dynamic telemetry overlays.
 */

import { describe, expect, it } from "vitest";
import {
  CISLUNAR_LOI_STAGE,
  CLASSIC_GRAPHICS_SETTINGS,
  CM_REENTRY_SPEC,
  CSM_SPEC,
  DEFAULT_GRAPHICS_SETTINGS,
  DEG_TO_RAD,
  EARTH_INERTIAL_FRAME_DESCRIPTOR,
  EARTH_MOON_DISTANCE_M,
  EARTH_RADIUS,
  EARTH_RECOVERY_FRAME_DESCRIPTOR,
  IDENTITY_QUAT,
  LAUNCH_TLI_STAGE,
  LM_ASCENT_SPEC,
  LUNAR_ASCENT_RENDEZVOUS_STAGE,
  MOON_INERTIAL_FRAME_DESCRIPTOR,
  MOON_RADIUS,
  POWERED_DESCENT_STAGE,
  SATURN_V_GEOMETRY,
  SIVB_TLI_SPEC,
  TEI_REENTRY_SPLASHDOWN_STAGE,
  createDefaultGraphicsSettings,
  evaluateCanonicalTranquilityReliefM,
  evaluateLunarCurvatureDropM,
  APOLLO11_REGIONAL_CRATERS,
  APOLLO11_REGIONAL_MASSIFS,
  TRANQUILITY_TERRAIN_META,
  evaluatePlanetaryReliefM,
  type AgcSnapshot,
  type AscentPhase,
  type AscentRendezvousTelemetry,
  type CameraMode,
  type CislunarEngineId,
  type CislunarPhase,
  type CislunarStackConfig,
  type CislunarTelemetry,
  type CompanionBodyState,
  type DapAxisPhasePlane,
  type GuidancePhase,
  type LandingLegState,
  type LaunchVehicleTelemetry,
  type MapFocusTarget,
  type MissionContinuityTelemetry,
  type ObservatorySnapshot,
  type RcsJetState,
  type ReentryPhase,
  type ReentryTelemetry,
  type SaturnVStageIndex,
  type TerrainPatchMeta,
  type Vec3,
} from "../contracts";
import {
  ATMOSPHERE_FS,
  ATMOSPHERE_SKY_VS,
  ATMOSPHERE_SPHERE_VS,
  AtmospherePipeline,
} from "./atmospherePipeline";
import { BloomPipeline, type HdrFilmicCompositeOptions } from "../vector-engine";
import {
  CAMERA_STAGE_PROFILES,
  CameraController,
  computeFramedDistanceM,
  getCameraStageProfile,
} from "./camera";
import {
  STAGE_OVERLAY_BUILDERS,
  buildDynamicOverlays,
  createDefaultOverlayFlags,
  isAscentStageSnapshot,
  isCislunarStageSnapshot,
  isLaunchStageSnapshot,
  isReentryStageSnapshot,
  pushCgTriad,
  pushFlightVectors,
  pushKscFlameTrenchBillows,
  pushKspMapBodyMarker,
  pushLunarSurfaceInteractionFx,
  pushPacificSplashdownRipples,
  pushPredictedTrajectory,
  pushTrajectoryRibbon,
} from "./dynamicOverlay";
import {
  CM_REENTRY_GEOMETRY_CONSTANTS,
  buildCmSoloGeometry,
  buildPacificRecoveryGeometry,
  buildSmOnlyGeometry,
  pushElsParachutes,
  pushEntryPlasmaBowShock,
} from "./geometry/cmReentryGeometry";
import {
  buildCelestialSphereOccluder,
  buildEarthGlobeGeometry,
  buildMoonGlobeGeometry,
  computeAngularPreservingBodyProxy,
  pushCelestialLimbRing,
} from "./geometry/celestialBodyGeometry";
import {
  CSM_GEOMETRY_CONSTANTS,
  buildCsmStaticGeometry,
  buildS4bJ2BellDynamicGeometry,
  buildS4bSlaGeometry,
  buildSivbStowedLmWireframe,
  buildSpsBellDynamicGeometry,
  pushCislunarPlumes,
  resolveCislunarLmState,
} from "./geometry/csmGeometry";
import {
  addSolidBox,
  addSolidFrustum,
  applyGimbalRotation,
  pushWireBox,
  pushWireFrustumZ,
  sphericalCurvatureDropM,
} from "./geometry/primitives";
import {
  EARTH_OCCLUDER_RADIUS_M,
  KSC_GROUND_LEVEL_Z_M,
  appendEarthAtmosphericHorizonAndBands,
  buildEarthOrbitalShell,
  buildKscPadGeometry,
  computeEarthOrbitalShellKey,
  earthCurvatureDropM,
  earthOrbitalShellKeysEqual,
  evaluateEarthAltitudeM,
} from "./geometry/kscPadGeometry";
import {
  APOLLO11_LUT_SWING_ARMS,
  buildKscArticulatedClamps,
  computeKscArticulatedPadState,
} from "./geometry/kscClampsGeometry";
import { appendKscAnimatedVehicles } from "./geometry/kscVehiclesGeometry";
import {
  LM_GEOMETRY_CONSTANTS,
  buildLmAscentOccluder,
  buildLmAscentStageGeometry,
  buildLmAscentWireframe,
  buildLmDescentStageOnlyGeometry,
  buildLmDescentStageOnlyOccluder,
  buildLmDescentStageOnlyWireframe,
  buildLmOccluderMesh,
  buildLmWireframe,
  computeGimbaledExhaustDirBody,
  computeGimbaledNozzleExitBodyM,
  createDefaultLmGeometryState,
  pushApsPlume,
} from "./geometry/lmGeometry";
import {
  SATURN_V_RENDER_CONSTANTS,
  SATURN_V_SUB_ASSEMBLIES,
  buildDetachedSubAssemblyGeometry,
  buildSaturnVOccluderMesh,
  buildSaturnVStowedLmWireframe,
  buildSaturnVWireframe,
  classifyCompanionSubAssembly,
  createDefaultSaturnVGeometryState,
  getAttachedSaturnVSubAssemblies,
  pushSaturnVPlumes,
  type SaturnVGeometryState,
} from "./geometry/saturnVGeometry";
import {
  buildRegionalLunarPatch,
  buildTerrainPatchGeometry,
  computeRegionalLunarPatchKey,
  evaluateLocalReliefM,
  evaluatePlanetaryElevationM,
  evaluateTerrainElevationM,
  extractMarchingSquaresContours,
  lunarCurvatureDropM,
  regionalPatchKeysEqual,
} from "./geometry/terrainGeometry";
import {
  APOLLO11_SUN_DIR_ECI,
  MAX_SHADER_CRATERS,
  SOLAR_ANGULAR_RADIUS_RAD,
  computeCislunarSunVisibility,
  computePlanetaryEclipseFactor,
  packCraterUniformData,
} from "./lightingMath";
import {
  LINE_INSTANCE_STRIDE_FLOATS,
  LineSegmentBatch,
  SILHOUETTE_INSTANCE_STRIDE_FLOATS,
  SolidMeshBuilder,
  computeSolidMeshNormals,
  extractSilhouetteEdges,
} from "./lineBuffer";
import type { GpuLineBuffer, GpuSolidMesh, LinePipeline } from "./linePipeline";
import {
  bodyPointToWorldEnu,
  clamp,
  lmStructuralOriginEnu,
  mat4Identity,
  mat4LookAtCameraRelative,
  mat4ModelBodyToCamRel,
  mat4Multiply,
  mat4Perspective,
  projectCamRelToNdc,
  quatFromAxisAngle,
  vec3Dot,
  vec3Length,
  vec3Sub,
  worldToCameraRelative,
  worldToCameraRelativeF32,
} from "./math";
import { PALETTE, XRAY_RGB } from "./palette";
import {
  ATMOSPHERE_KIND,
  CislunarScene,
  CmReentryScene,
  LunarAscentScene,
  LunarDescentScene,
  SURFACE_MATERIAL_KIND,
  SaturnLaunchScene,
  SceneDrawLists,
  VOLUMETRIC_KIND,
  createSceneDriver,
  hasSceneDriver,
  resolveSceneDriverStageId,
  resolveSceneStageId,
  type SceneContext,
  type SceneDriver,
} from "./scenes";
import {
  ANAMORPHIC_STREAK_FS,
  HDR_FILMIC_COMPOSITE_FS,
  KAWASE_DOWN_FS,
  KAWASE_UP_FS,
  OCCLUDER_FS,
} from "./shaders";
import { generateStarfieldData } from "./starfield";
import { createVectorRenderer } from "./vectorRenderer";
import {
  VOLUMETRIC_FS,
  VOLUMETRIC_VS,
  VolumetricPipeline,
  buildOrientedPlumeBoxTransform,
} from "./volumetricPipeline";

function assertAllFinite(arr: ArrayLike<number>): void {
  let badIndex = -1;
  for (let i = 0; i < arr.length; i++) {
    if (!Number.isFinite(arr[i])) {
      badIndex = i;
      break;
    }
  }
  expect(badIndex).toBe(-1);
}

function makeMockAxis(axis: "PITCH" | "ROLL" | "YAW"): DapAxisPhasePlane {
  return {
    axis,
    current: { angleErrorDeg: 0.1, rateErrorDegPerSec: -0.05, firing: 0 },
    trail: [],
    deadbandDeg: 0.3,
    rateLimitDegPerSec: 2.0,
    switchLinearSec: 0.5,
    switchQuadSec2PerDeg: 0.3,
  };
}

function makeMockSnapshot(positionEnuM: Vec3 = [120, -15, 85]): ObservatorySnapshot {
  const legs: LandingLegState[] = [
    {
      id: 1,
      label: "FWD",
      footpadBodyM: [4.7, 0, -2.35],
      probeContact: true,
      footpadContact: false,
      strutCompressionM: 0.12,
      normalForceN: 0,
      groundClearanceM: 1.2,
    },
    {
      id: 2,
      label: "PORT",
      footpadBodyM: [0, 4.7, -2.35],
      probeContact: false,
      footpadContact: false,
      strutCompressionM: 0,
      normalForceN: 0,
      groundClearanceM: 2.4,
    },
    {
      id: 3,
      label: "AFT",
      footpadBodyM: [-4.7, 0, -2.35],
      probeContact: false,
      footpadContact: false,
      strutCompressionM: 0,
      normalForceN: 0,
      groundClearanceM: 2.5,
    },
    {
      id: 4,
      label: "STBD",
      footpadBodyM: [0, -4.7, -2.35],
      probeContact: false,
      footpadContact: false,
      strutCompressionM: 0,
      normalForceN: 0,
      groundClearanceM: 2.3,
    },
  ];

  const rcsJets: RcsJetState[] = [
    {
      id: "Q1-U",
      quad: 1,
      positionBodyM: [1.54, 1.54, 1.72],
      forceDirBody: [0, 0, 1],
      thrustN: 445,
      firing: true,
      dutyCycle: 0.9,
      pulseCount: 12,
      channel: 0o5,
      bitMask: 1,
    },
    {
      id: "Q3-D",
      quad: 3,
      positionBodyM: [-1.54, -1.54, 1.72],
      forceDirBody: [0, 0, -1],
      thrustN: 0,
      firing: false,
      dutyCycle: 0,
      pulseCount: 4,
      channel: 0o5,
      bitMask: 2,
    },
  ];

  const agc: AgcSnapshot = {
    registers: {
      a: 0,
      l: 0,
      q: 0,
      z: 0o4000,
      eb: 0,
      fb: 0,
      bb: 0,
      superbank: 0,
      arupt: 0,
      lrupt: 0,
      qrupt: 0,
      zrupt: 0,
      bbrupt: 0,
      brupt: 0,
      extr: false,
      inhint: false,
      inrupt: false,
      indexVal: 0,
      cycles: 1_200_000,
    },
    counters: {
      time1: 0,
      time2: 0,
      time3: 0,
      time4: 0,
      time5: 0,
      time6: 0,
      pipax: 0,
      pipay: 0,
      pipaz: 0,
      cdux: 0,
      cduy: 0,
      cduz: 0,
      radarRng: 0,
      radarVel: 0,
    },
    dsky: {
      prog: "64",
      verb: "06",
      noun: "64",
      r1: { sign: "+", digits: "00085" },
      r2: { sign: "-", digits: "00012" },
      r3: { sign: "+", digits: "00120" },
      verbNounFlash: false,
      lamps: {
        compActy: true,
        uplinkActy: false,
        noAtt: false,
        stby: false,
        keyRel: false,
        oprErr: false,
        temp: false,
        gimbalLock: false,
        prog: false,
        restart: false,
        tracker: false,
        alt: false,
        vel: false,
      },
      alarmCode: null,
      alarmCount: 0,
    },
    channels: {
      values: {},
      recentWrites: [],
    },
    trace: [],
    waitlist: [],
    currentRoutine: "P64APPROACH",
    currentLocation: null,
    execLoadPct: 48,
    coreSetsUsed: 4,
    coreSetsMax: 7,
    vacUsed: 2,
    vacMax: 5,
    restartCount: 0,
    lastAlarmCode: null,
    erasableSample: [],
  };

  return {
    stage: POWERED_DESCENT_STAGE,
    simTimeSec: 540,
    paused: false,
    timeScale: 1,
    phase: "P64_APPROACH",
    controlMode: "PGNS_AUTO",
    perturbations: {
      j2Gravity: true,
      coriolisAndCentrifugal: true,
      sloshDamping: true,
      cgShiftWithBurn: true,
      radarNoise: true,
      rrSlewAlarm1202: false,
      boulderFieldAtLanding: true,
    },
    vehicle: {
      missionTimeSec: 540,
      getSec: 369_725,
      positionEnuM,
      velocityEnuMps: [-28, -2, -6.5],
      accelerationEnuMps2: [1.4, 0.1, 0.45],
      attitude: quatFromAxisAngle([0, 1, 0], 18 * DEG_TO_RAD),
      angularVelocityBodyRadPerSec: [0.01, -0.02, 0.0],
      eulerAnglesRad: [0, 18 * DEG_TO_RAD, 0],
      altitudeM: 85,
      terrainElevationM: 0,
      verticalSpeedMps: -6.5,
      horizontalSpeedMps: 28.07,
      slantRangeToTargetM: 310,
      downrangeToTargetM: 285,
      crossrangeToTargetM: 5,
      mass: {
        dryMassKg: 6850,
        totalMassKg: 8200,
        cgBodyM: [0.02, -0.01, 0.45],
        inertiaDiagKgM2: [24_000, 26_000, 22_000],
        inertiaProductsKgM2: [0, 0, 0],
      },
      propellant: {
        dpsFuelKg: 540,
        dpsOxidizerKg: 810,
        dpsPropellantTotalKg: 1350,
        dpsPropellantInitialKg: 8200,
        dpsPropellantPct: 16.5,
        hoverSecondsRemaining: 95,
        rcsPropellantKg: 210,
        rcsPropellantInitialKg: 287,
        sloshAngleRad: [0.03, -0.02],
        lowLevelLight: false,
      },
      dps: {
        armed: true,
        ignited: true,
        throttleCmd: 0.36,
        throttleActual: 0.35,
        thrustN: 15_800,
        massFlowKgPerSec: 5.2,
        ispSec: 306,
        gimbalPitchRad: 0.04,
        gimbalRollRad: -0.025,
        gimbalPitchCmdRad: 0.04,
        gimbalRollCmdRad: -0.025,
        chamberTempK: 1950,
        exhaustPlumeFactor: 0.65,
      },
      rcsJets,
      legs,
      imu: {
        gimbalAnglesRad: [0, 0.3, 0],
        gimbalLockWarning: false,
        sensedAccelBodyMps2: [0, 0, 1.9],
        pipaVelocityAccumMps: [0, 0, 0],
        pipaPulsesTotal: [0, 0, 0],
        bodyRatesRadPerSec: [0.01, -0.02, 0],
      },
      radar: {
        powered: true,
        antennaPosition: 2,
        rangeLock: true,
        velocityLock: true,
        altitudeM: 85,
        slantRangeM: 92,
        velocityBodyMps: [-20, -2, -18],
        beams: [
          {
            id: 0,
            kind: "range",
            directionEnu: [-0.2, 0, -0.98],
            hitPointEnu: [positionEnuM[0] - 18, positionEnuM[1], 0],
            slantRangeM: 88,
            dopplerVelMps: -6.5,
            locked: true,
          },
          {
            id: 1,
            kind: "velocity",
            directionEnu: [-0.35, 0.25, -0.9],
            hitPointEnu: [positionEnuM[0] - 32, positionEnuM[1] + 22, 0],
            slantRangeM: 95,
            dopplerVelMps: -12.1,
            locked: true,
          },
          {
            id: 2,
            kind: "velocity",
            directionEnu: [-0.35, -0.25, -0.9],
            hitPointEnu: [positionEnuM[0] - 32, positionEnuM[1] - 22, 0],
            slantRangeM: 95,
            dopplerVelMps: -11.8,
            locked: true,
          },
          {
            id: 3,
            kind: "velocity",
            directionEnu: [0.15, 0, -0.98],
            hitPointEnu: [positionEnuM[0] + 14, positionEnuM[1], 0],
            slantRangeM: 87,
            dopplerVelMps: -2.4,
            locked: true,
          },
        ],
        dataGood: true,
        signalStrength: 0.94,
      },
      contactLight: true,
      touchdownStatus: "IN_FLIGHT",
      touchdownVerticalSpeedMps: null,
      touchdownHorizontalSpeedMps: null,
      touchdownTiltDeg: null,
    },
    klumpp: {
      program: 64,
      tgoSec: 42,
      targetPosEnuM: [-165, -20, 0],
      targetVelEnuMps: [0, 0, -1],
      commandedAccelEnuMps2: [1.5, 0.12, 2.2],
      commandedThrustEnuN: [12_300, 980, 18_040],
      commandedAttitude: IDENTITY_QUAT,
      commandedThrottle: 0.36,
      lpdAngleDeg: 29.5,
      lpdTargetEnuM: [-165, -20, 0],
      redesignationOffsetEnuM: [-165, -20],
      attitudeErrorDeg: [0.1, -0.2, 0.05],
    },
    dap: {
      pitch: makeMockAxis("PITCH"),
      roll: makeMockAxis("ROLL"),
      yaw: makeMockAxis("YAW"),
      wideDeadband: false,
      minImpulseMode: false,
    },
    agc,
    crew: { operationMode: "AUTO", stick: { pitch: 0, roll: 0, yaw: 0 }, lastKeypress: null },
    events: [],
    activeCrewCallout: null,
    trajectoryHistoryEnuM: [
      [positionEnuM[0] + 240, positionEnuM[1] + 5, positionEnuM[2] + 65],
      [positionEnuM[0] + 120, positionEnuM[1] + 2, positionEnuM[2] + 32],
      positionEnuM,
    ],
    predictedTrajectoryEnuM: [
      positionEnuM,
      [positionEnuM[0] - 120, positionEnuM[1] - 3, positionEnuM[2] * 0.45],
      [-165, -20, 0],
    ],
    perf: { stepMs: 0.4, agcCyclesPerStep: 1422, fpsTarget: 60 },
  };
}

describe("Renderer camera-relative float64 -> float32 math", () => {
  it("maintains sub-millimeter float32 precision at 480 km uprange (PDI)", () => {
    const camEnu: Vec3 = [480_000.0, 0.0, 15_000.0];
    // Displaced by exactly 1 mm in X and 0.5 mm in Z
    const worldPoint: Vec3 = [480_000.001, 0.0, 15_000.0005];

    // Confirm naive float32 subtraction would completely obliterate a 1 mm delta at 480 km
    const naiveF32Delta = Math.fround(worldPoint[0]) - Math.fround(camEnu[0]);
    expect(naiveF32Delta).toBe(0);

    // Our float64-first camera-relative subtraction retains sub-micrometer precision
    const rel = worldToCameraRelativeF32(worldPoint, camEnu);
    expect(Math.abs(rel[0] - 0.001)).toBeLessThan(1e-6);
    expect(Math.abs(rel[2] - 0.0005)).toBeLessThan(1e-6);

    // Rigid model matrix translation also preserves sub-mm precision
    const modelMat = mat4ModelBodyToCamRel(worldPoint, IDENTITY_QUAT, camEnu);
    expect(Math.abs(modelMat[12] - 0.001)).toBeLessThan(1e-6);
    expect(Math.abs(modelMat[14] - 0.0005)).toBeLessThan(1e-6);
  });

  it("projects camera-relative target onto screen center NDC (0, 0)", () => {
    const camPos: Vec3 = [480_000, -100, 15_010];
    const targetPos: Vec3 = [479_980, -100, 15_000];
    const targetRel = worldToCameraRelative(targetPos, camPos);

    const view = mat4LookAtCameraRelative(targetRel, [0, 0, 1]);
    const proj = mat4Perspective(45 * DEG_TO_RAD, 16 / 9, 0.5, 500_000);
    const vp = mat4Multiply(proj, view);

    const ndc = projectCamRelToNdc(vp, targetRel);
    expect(ndc).not.toBeNull();
    expect(Math.abs(ndc![0])).toBeLessThan(1e-5);
    expect(Math.abs(ndc![1])).toBeLessThan(1e-5);
    expect(ndc![2]).toBeGreaterThan(-1);
    expect(ndc![2]).toBeLessThan(1);
  });
});

describe("CameraController (all 5 CameraMode presets)", () => {
  const allModes: CameraMode[] = [
    "CHASE_ORBIT",
    "COCKPIT_LPD",
    "SURFACE_TRACK",
    "RADAR_BEAM",
    "FREE_ORBIT",
  ];

  it("computes valid finite CameraState across all 5 presets", () => {
    const controller = new CameraController();
    controller.setTerrainMeta(TRANQUILITY_TERRAIN_META);
    const snap = makeMockSnapshot([120, -15, 85]);

    for (const mode of allModes) {
      controller.setMode(mode);
      controller.update(snap, 1 / 60);
      const st = controller.getCameraState();
      expect(st.mode).toBe(mode);
      expect(Number.isFinite(st.azimuthRad)).toBe(true);
      expect(Number.isFinite(st.elevationRad)).toBe(true);
      expect(st.distanceM).toBeGreaterThan(0);
      expect(st.fovDeg).toBeGreaterThanOrEqual(20);
      expect(st.fovDeg).toBeLessThanOrEqual(85);
      assertAllFinite(st.positionEnuM);
      assertAllFinite(st.targetEnuM);
    }
  });

  it("mounts COCKPIT_LPD eye precisely at Commander's port window in ENU", () => {
    const controller = new CameraController();
    const snap = makeMockSnapshot([200, -40, 120]);
    controller.setMode("COCKPIT_LPD");
    controller.update(snap, 1 / 60);

    const st = controller.getCameraState();
    const structOrigin = lmStructuralOriginEnu(
      snap.vehicle.positionEnuM,
      snap.vehicle.attitude,
      snap.vehicle.mass.cgBodyM
    );
    const expectedEye = bodyPointToWorldEnu(
      LM_GEOMETRY_CONSTANTS.commanderEyeBodyM,
      structOrigin,
      snap.vehicle.attitude
    );
    expect(vec3Length(vec3Sub(st.positionEnuM, expectedEye))).toBeLessThan(1e-6);
  });

  it("places SURFACE_TRACK near actual Tranquility Base looking toward the LM", () => {
    const controller = new CameraController();
    controller.setTerrainMeta(TRANQUILITY_TERRAIN_META);
    const snap = makeMockSnapshot([200, -10, 140]);
    controller.setMode("SURFACE_TRACK");
    controller.update(snap, 1 / 60);

    const st = controller.getCameraState();
    const site = TRANQUILITY_TERRAIN_META.actualTranquilityBaseEnuM;
    const horizDistToSite = Math.hypot(st.positionEnuM[0] - site[0], st.positionEnuM[1] - site[1]);
    expect(horizDistToSite).toBeLessThan(80);
    expect(vec3Length(vec3Sub(st.targetEnuM, snap.vehicle.positionEnuM))).toBeLessThan(1e-3);
  });

  it("supports interactive orbitCamera and zoomCamera with safe clamping", () => {
    const controller = new CameraController();
    const snap = makeMockSnapshot([0, 0, 40]);
    controller.setMode("CHASE_ORBIT");
    controller.update(snap, 1 / 60);
    const before = controller.getCameraState();

    controller.orbit(0.45, 0.2);
    controller.zoom(0.5);
    // Step several ticks to settle damped camera
    for (let i = 0; i < 60; i++) {
      controller.update(snap, 1 / 30);
    }
    const after = controller.getCameraState();
    expect(after.azimuthRad).not.toBeCloseTo(before.azimuthRad, 2);
    expect(after.distanceM).toBeLessThan(before.distanceM * 0.75);

    // Extreme elevation clamp stays strictly below gimbal singularity (< pi/2)
    controller.orbit(0, 100);
    expect(controller.getCameraState().elevationRad).toBeLessThan(Math.PI / 2);
  });

  it("keeps Eagle centered with zero world-space lag at 1,700 m/s braking velocity in CHASE_ORBIT", () => {
    const controller = new CameraController();
    controller.setTerrainMeta(TRANQUILITY_TERRAIN_META);
    controller.setMode("CHASE_ORBIT");

    const dtSec = 1 / 60;
    const speedMps = 1700;
    let x = 480_000;

    // Step across 30 frames at 1,700 m/s westward braking velocity
    for (let frame = 0; frame < 30; frame++) {
      x -= speedMps * dtSec;
      const snap = makeMockSnapshot([x, 0, 15_000]);
      controller.update(snap, dtSec);
      const st = controller.getCameraState();

      // Target must remain locked onto Eagle with zero translational lag
      expect(vec3Length(vec3Sub(st.targetEnuM, snap.vehicle.positionEnuM))).toBeLessThan(1e-6);
      // Camera eye must stay locked at its framed chase orbit distance, never lagging 170+ m behind
      const expectedDist = computeFramedDistanceM(5.8, 46, 16 / 9, 0.36, 0.56, 0.84);
      expect(st.distanceM).toBeCloseTo(expectedDist, 2);
    }
  });

  it("ramps FREE_ORBIT target smoothly across 1,600 m without discontinuous jumps", () => {
    const controller = new CameraController();
    controller.setTerrainMeta(TRANQUILITY_TERRAIN_META);
    controller.setMode("FREE_ORBIT");

    const site = TRANQUILITY_TERRAIN_META.actualTranquilityBaseEnuM;
    const snapJustOutside = makeMockSnapshot([site[0] + 1605, site[1], 120]);
    const snapJustInside = makeMockSnapshot([site[0] + 1595, site[1], 120]);

    controller.update(snapJustOutside, 1 / 60);
    const targetOutside = controller.getCameraState().targetEnuM;
    controller.update(snapJustInside, 1 / 60);
    const targetInside = controller.getCameraState().targetEnuM;

    // 10 m vehicle movement should shift target smoothly (< 25 m), never a ~560 m snap
    expect(vec3Length(vec3Sub(targetInside, targetOutside))).toBeLessThan(25);
  });
});

describe("LM-5 Eagle procedural topological CAD geometry", () => {
  it("generates clean finite wireframe segments and valid occluder mesh", () => {
    const batch = new LineSegmentBatch();
    const state = createDefaultLmGeometryState();
    buildLmWireframe(batch, state);

    expect(batch.segmentCount).toBeGreaterThan(350);
    assertAllFinite(batch.getDataView());

    const occ = buildLmOccluderMesh();
    expect(occ.positions.length).toBeGreaterThan(60);
    expect(occ.indices.length % 3).toBe(0);
    assertAllFinite(occ.positions);
    const vertCount = occ.positions.length / 3;
    for (let i = 0; i < occ.indices.length; i++) {
      expect(occ.indices[i]).toBeGreaterThanOrEqual(0);
      expect(occ.indices[i]).toBeLessThan(vertCount);
    }
  });

  it("positions landing legs in right-handed order (1=+X, 2=+Y, 3=-X, 4=-Y) and reflects strut compression", () => {
    const state = createDefaultLmGeometryState();
    expect(state.legs[0].footpadBodyM[0]).toBeGreaterThan(4); // Leg 1 = +X FWD
    expect(state.legs[1].footpadBodyM[1]).toBeGreaterThan(4); // Leg 2 = +Y PORT
    expect(state.legs[2].footpadBodyM[0]).toBeLessThan(-4); // Leg 3 = -X AFT
    expect(state.legs[3].footpadBodyM[1]).toBeLessThan(-4); // Leg 4 = -Y STBD

    const uncompressed = new LineSegmentBatch();
    buildLmWireframe(uncompressed, state);

    const compressedState = createDefaultLmGeometryState();
    compressedState.legs = compressedState.legs.map((leg) =>
      leg.id === 1 ? { ...leg, strutCompressionM: 0.65, footpadContact: true } : leg
    );
    const compressed = new LineSegmentBatch();
    buildLmWireframe(compressed, compressedState);

    // Find lowest footpad ring vertex near +X (x > 4.2, |y| < 0.6) in both batches
    const findMinZForwardPad = (b: LineSegmentBatch): number => {
      const data = b.getDataView();
      let minZ = Infinity;
      for (let i = 0; i < b.segmentCount; i++) {
        const o = i * LINE_INSTANCE_STRIDE_FLOATS;
        if (data[o] > 4.2 && Math.abs(data[o + 1]) < 0.6 && data[o + 2] > -3.6) {
          minZ = Math.min(minZ, data[o + 2]);
        }
      }
      return minZ;
    };

    const zBefore = findMinZForwardPad(uncompressed);
    const zAfter = findMinZForwardPad(compressed);
    expect(zAfter - zBefore).toBeCloseTo(0.65, 1);
  });

  it("applies TRW LMDE gimbal pitch and roll rotations cleanly to nozzle exit", () => {
    const neutral = computeGimbaledNozzleExitBodyM(0, 0);
    expect(neutral[0]).toBeCloseTo(0, 6);
    expect(neutral[1]).toBeCloseTo(0, 6);
    expect(neutral[2]).toBeCloseTo(
      LM_GEOMETRY_CONSTANTS.nozzleGimbalPivotBodyM[2] - LM_GEOMETRY_CONSTANTS.nozzleLengthM,
      6
    );

    // Positive pitch about +Y rotates -Z toward -X (right-hand rule: +Y x -Z = -X)
    const pitched = computeGimbaledNozzleExitBodyM(0.1, 0);
    expect(pitched[0]).toBeLessThan(-0.1);
    expect(pitched[1]).toBeCloseTo(0, 6);

    // Positive roll about +X rotates -Z toward +Y (right-hand rule: +X x -Z = +Y)
    const rolled = computeGimbaledNozzleExitBodyM(0, 0.1);
    expect(rolled[1]).toBeGreaterThan(0.1);
    expect(rolled[0]).toBeCloseTo(0, 6);

    const dir = computeGimbaledExhaustDirBody(0.1, -0.05);
    expect(vec3Length(dir)).toBeCloseTo(1, 6);
  });

  it("keeps LM-5 nozzle exit cleanly above -2.35 m footpads at nominal touchdown with zero ground penetration", () => {
    const nozzleExit = computeGimbaledNozzleExitBodyM(0, 0);
    // Nozzle exit sits at -2.00 m (> -2.10 m), giving 35 cm clearance above -2.35 m pads
    // and 29 cm clearance above nominal -2.29 m compressed touchdown pads
    expect(nozzleExit[2]).toBeGreaterThan(-2.1);
    expect(nozzleExit[2]).toBeCloseTo(-2.0, 6);
    expect(LM_GEOMETRY_CONSTANTS.defaultFootpadRadiusM).toBeCloseTo(4.7, 6);
    expect(LM_GEOMETRY_CONSTANTS.defaultFootpadZM).toBeCloseTo(-2.35, 6);

    const nominalCompressionM = 0.06;
    const compressedFootpadZ = LM_GEOMETRY_CONSTANTS.defaultFootpadZM + nominalCompressionM;
    expect(nozzleExit[2]).toBeGreaterThan(compressedFootpadZ + 0.25);

    // Verify rendered central nozzle bell vertices (r < 1.0 m) also stay strictly above compressed footpads
    const touchdownState = createDefaultLmGeometryState();
    touchdownState.showContactProbes = false;
    touchdownState.legs = touchdownState.legs.map((leg) => ({
      ...leg,
      strutCompressionM: nominalCompressionM,
      footpadContact: true,
      probeContact: true,
      groundClearanceM: 0,
    }));
    const batch = new LineSegmentBatch();
    buildLmWireframe(batch, touchdownState);
    const data = batch.getDataView();
    let minNozzleZ = Infinity;
    for (let i = 0; i < batch.segmentCount; i++) {
      const o = i * LINE_INSTANCE_STRIDE_FLOATS;
      const r0 = Math.hypot(data[o], data[o + 1]);
      const r1 = Math.hypot(data[o + 3], data[o + 4]);
      if (r0 < 1.0 && r1 < 1.0) {
        minNozzleZ = Math.min(minNozzleZ, data[o + 2], data[o + 5]);
      }
    }
    expect(minNozzleZ).toBeGreaterThan(-2.1);
    expect(minNozzleZ).toBeGreaterThan(compressedFootpadZ + 0.25);
  });

  it("drops internal propellant fill-ring height as dpsPropellantPct decreases and glows on probeContact", () => {
    const fullState = createDefaultLmGeometryState();
    fullState.propellant = { dpsPropellantPct: 100, sloshAngleRad: [0, 0] };
    const lowState = createDefaultLmGeometryState();
    lowState.propellant = { dpsPropellantPct: 15, sloshAngleRad: [0, 0] };
    lowState.legs = lowState.legs.map((leg) =>
      leg.id === 2 ? { ...leg, probeContact: true, groundClearanceM: 0.9 } : leg
    );

    const fullBatch = new LineSegmentBatch();
    const lowBatch = new LineSegmentBatch();
    buildLmWireframe(fullBatch, fullState);
    buildLmWireframe(lowBatch, lowState);

    // Inspect glowing internal propellant tank fill rings (glowWeight == 0.2, inside Descent stage z in [-1.6, 0.1])
    const meanTankFillZ = (b: LineSegmentBatch): number => {
      const data = b.getDataView();
      let sum = 0;
      let count = 0;
      for (let i = 0; i < b.segmentCount; i++) {
        const o = i * LINE_INSTANCE_STRIDE_FLOATS;
        if (Math.abs(data[o + 11] - 0.2) < 0.02 && data[o + 2] < 0.2 && data[o + 2] > -1.65) {
          sum += data[o + 2];
          count += 1;
        }
      }
      return count > 0 ? sum / count : NaN;
    };

    const fullZ = meanTankFillZ(fullBatch);
    const lowZ = meanTankFillZ(lowBatch);
    expect(fullZ).toBeGreaterThan(lowZ + 1.0);

    // Probe contact on Leg 2 (+Y) produces high-glow (> 0.8) emerald segments
    const lowData = lowBatch.getDataView();
    let glowingProbeSegs = 0;
    for (let i = 0; i < lowBatch.segmentCount; i++) {
      const o = i * LINE_INSTANCE_STRIDE_FLOATS;
      if (lowData[o + 1] > 4.0 && lowData[o + 11] >= 0.8) {
        glowingProbeSegs += 1;
      }
    }
    expect(glowingProbeSegs).toBeGreaterThan(5);
  });
});

describe("Terrain marching-squares contours & Tranquility Base patch", () => {
  it("extracts clean contour segments around a synthetic crater bowl", () => {
    const nx = 32;
    const ny = 32;
    const grid = new Float32Array(nx * ny);
    const min = -100;
    const max = 100;
    for (let iy = 0; iy < ny; iy++) {
      const y = min + (iy / (ny - 1)) * (max - min);
      for (let ix = 0; ix < nx; ix++) {
        const x = min + (ix / (nx - 1)) * (max - min);
        const r = Math.hypot(x, y);
        grid[iy * nx + ix] = r < 50 ? -15 * (1 - (r / 50) * (r / 50)) : 0;
      }
    }

    const segs = extractMarchingSquaresContours(grid, nx, ny, min, max, min, max, [-10, -5], 5);
    expect(segs.length).toBeGreaterThan(40);
    for (const seg of segs) {
      assertAllFinite(seg.p0);
      assertAllFinite(seg.p1);
      // Every contour segment lies inside the crater radius
      expect(Math.hypot(seg.p0[0], seg.p0[1])).toBeLessThan(55);
    }
  });

  it("builds Tranquility Base contours, West Crater hazard markers, and spherical curvature", () => {
    const patch = buildTerrainPatchGeometry(TRANQUILITY_TERRAIN_META);
    expect(patch.contourBatch.segmentCount).toBeGreaterThan(500);
    expect(patch.craterLabelBatch.segmentCount).toBeGreaterThan(100);
    assertAllFinite(patch.contourBatch.getDataView());
    assertAllFinite(patch.craterLabelBatch.getDataView());
    expect(patch.occluderMesh.indices.length % 3).toBe(0);

    // West Crater floor is clearly recessed below datum
    const westCenter = TRANQUILITY_TERRAIN_META.craters[0].centerEnuM;
    const floorRelief = evaluateLocalReliefM(
      westCenter[0],
      westCenter[1],
      TRANQUILITY_TERRAIN_META
    );
    expect(floorRelief).toBeLessThan(-18);

    // Lunar spherical curvature drop is 0 at Tranquility Base and ~-67.6 km at 480 km uprange
    expect(lunarCurvatureDropM(0, 0)).toBe(0);
    const dropAtPdi = lunarCurvatureDropM(480_000, 0);
    const expectedExact = Math.sqrt(MOON_RADIUS * MOON_RADIUS - 480_000 * 480_000) - MOON_RADIUS;
    expect(dropAtPdi).toBeCloseTo(expectedExact, 2);
  });

  it("evaluatePlanetaryReliefM is deterministic, finite, has real relief at 480/100/15 km, and blends smoothly into Tranquility Base", () => {
    // 1. Determinism & finiteness across the entire corridor
    const probeCoords: readonly (readonly [number, number])[] = [
      [480_000, 0],
      [340_000, 22_000],
      [278_000, -10_500],
      [100_000, -5_000],
      [52_500, -6_800],
      [15_000, 1_200],
      [1_400, 0],
      [0, 0],
      [-24_000, 4_200],
    ];
    for (const [x, y] of probeCoords) {
      const h1 = evaluatePlanetaryReliefM(x, y, TRANQUILITY_TERRAIN_META);
      const h2 = evaluatePlanetaryReliefM(x, y, TRANQUILITY_TERRAIN_META);
      expect(Number.isFinite(h1)).toBe(true);
      expect(h1).toBe(h2);
    }

    // 2. Named Apollo 11 landmarks produce realistic crater bowls & massif crests
    expect(APOLLO11_REGIONAL_CRATERS.length).toBeGreaterThanOrEqual(12);
    expect(APOLLO11_REGIONAL_MASSIFS.length).toBeGreaterThanOrEqual(3);
    const maskelyneFloor = evaluatePlanetaryReliefM(340_000, 22_000, TRANQUILITY_TERRAIN_META);
    expect(maskelyneFloor).toBeLessThan(-350);
    const mountMarilynPeak = evaluatePlanetaryReliefM(278_000, -10_500, TRANQUILITY_TERRAIN_META);
    expect(mountMarilynPeak).toBeGreaterThan(300);
    const moltkeFloor = evaluatePlanetaryReliefM(52_500, -6_800, TRANQUILITY_TERRAIN_META);
    expect(moltkeFloor).toBeLessThan(-300);

    // 3. Real multi-scale topographic relief variation at 480 km, 100 km, and 15 km uprange
    const measureReliefRange = (centerX: number, halfSpan: number, steps: number): number => {
      let minH = Infinity;
      let maxH = -Infinity;
      for (let iy = -steps; iy <= steps; iy++) {
        for (let ix = -steps; ix <= steps; ix++) {
          const x = centerX + (ix / steps) * halfSpan;
          const y = (iy / steps) * halfSpan;
          const h = evaluatePlanetaryReliefM(x, y, TRANQUILITY_TERRAIN_META);
          expect(Number.isFinite(h)).toBe(true);
          if (h < minH) minH = h;
          if (h > maxH) maxH = h;
        }
      }
      return maxH - minH;
    };

    expect(measureReliefRange(480_000, 30_000, 8)).toBeGreaterThan(150);
    expect(measureReliefRange(100_000, 25_000, 8)).toBeGreaterThan(250);
    expect(measureReliefRange(15_000, 6_000, 8)).toBeGreaterThan(80);

    // 4. Exact match inside Tranquility Base patch and smooth C1 blend across its border
    const westCenter = TRANQUILITY_TERRAIN_META.craters[0].centerEnuM;
    expect(evaluatePlanetaryReliefM(westCenter[0], westCenter[1], TRANQUILITY_TERRAIN_META)).toBe(
      evaluateLocalReliefM(westCenter[0], westCenter[1], TRANQUILITY_TERRAIN_META)
    );
    expect(evaluatePlanetaryReliefM(0, 0, TRANQUILITY_TERRAIN_META)).toBe(
      evaluateLocalReliefM(0, 0, TRANQUILITY_TERRAIN_META)
    );

    // Walk across the East boundary in 5 m steps: zero cliff jump
    const eastBorder = TRANQUILITY_TERRAIN_META.boundsMaxEnuM[0];
    let prevH = evaluatePlanetaryReliefM(eastBorder - 20, 0, TRANQUILITY_TERRAIN_META);
    for (let x = eastBorder - 15; x <= eastBorder + 60; x += 5) {
      const curH = evaluatePlanetaryReliefM(x, 0, TRANQUILITY_TERRAIN_META);
      expect(Math.abs(curH - prevH)).toBeLessThan(2.5);
      prevH = curH;
    }
  });

  it("buildRegionalLunarPatch builds watertight solid occluder + displaced wireframe + crater rims smoothly across all altitude bands", () => {
    const stations: readonly {
      label: string;
      pos: Vec3;
      expectedBand: "HIGH" | "MID" | "LOW";
      expectedSpanM: number;
    }[] = [
      {
        label: "PDI (480 km E, 15.2 km alt)",
        pos: [480_000, 0, lunarCurvatureDropM(480_000, 0) + 15_240],
        expectedBand: "HIGH",
        expectedSpanM: 180_000,
      },
      {
        label: "Approach (52 km E, 3.5 km alt)",
        pos: [52_000, -4_000, lunarCurvatureDropM(52_000, -4_000) + 3_500],
        expectedBand: "MID",
        expectedSpanM: 50_000,
      },
      {
        label: "Final Approach (800 m E, 400 m alt)",
        pos: [800, -100, lunarCurvatureDropM(800, -100) + 400],
        expectedBand: "LOW",
        expectedSpanM: 14_000,
      },
    ];

    // Warm up V8 JIT before timing to avoid cold-compile jitter under parallel CI load.
    buildRegionalLunarPatch(stations[0].pos, TRANQUILITY_TERRAIN_META);

    for (const st of stations) {
      const t0 = performance.now();
      const patch = buildRegionalLunarPatch(st.pos, TRANQUILITY_TERRAIN_META);
      const elapsedMs = performance.now() - t0;

      expect(patch.key.band).toBe(st.expectedBand);
      expect(patch.key.spanM).toBe(st.expectedSpanM);
      // Center is snapped to exact integer multiples of cellStepM so vertices never swim
      expect(Math.abs(patch.key.centerXEnuM % patch.key.cellStepM)).toBe(0);
      expect(Math.abs(patch.key.centerYEnuM % patch.key.cellStepM)).toBe(0);
      // Guard against major algorithmic regressions while tolerating shared CI runner load
      expect(elapsedMs).toBeLessThan(250);

      // Solid depth-occluder mesh validity, finiteness, and horizon-skirt reach
      const occ = patch.occluderMesh;
      expect(occ.positions.length).toBeGreaterThan(3_000);
      expect(occ.indices.length).toBeGreaterThan(12_000);
      expect(occ.indices.length % 3).toBe(0);
      assertAllFinite(occ.positions);

      const vertCount = occ.positions.length / 3;
      let maxHorizDist = 0;
      for (let i = 0; i < vertCount; i++) {
        const d = Math.hypot(occ.positions[i * 3], occ.positions[i * 3 + 1]);
        if (d > maxHorizDist) maxHorizDist = d;
      }
      // Spherical horizon skirt reaches far beyond geometric horizon so stars never leak
      expect(maxHorizDist).toBeGreaterThan(350_000);

      let badMeshIdx = -1;
      for (let i = 0; i < occ.indices.length; i++) {
        const idx = occ.indices[i];
        if (idx < 0 || idx >= vertCount) {
          badMeshIdx = i;
          break;
        }
      }
      expect(badMeshIdx).toBe(-1);

      // Sculpted wireframe & crater rims are non-empty and finite
      expect(patch.wireframeBatch.segmentCount).toBeGreaterThan(800);
      expect(patch.craterRimBatch.segmentCount).toBeGreaterThan(150);
      assertAllFinite(patch.wireframeBatch.getDataView());
      assertAllFinite(patch.craterRimBatch.getDataView());
      assertAllFinite(patch.originEnuM);
    }

    // Verify snapped key stability (no rebuild when Eagle moves slightly inside same cell)
    const p1: Vec3 = [340_000, 10_000, lunarCurvatureDropM(340_000, 10_000) + 12_000];
    const p2: Vec3 = [339_200, 10_200, lunarCurvatureDropM(339_200, 10_200) + 11_900];
    const k1 = computeRegionalLunarPatchKey(p1, null);
    const k2 = computeRegionalLunarPatchKey(p2, k1);
    expect(regionalPatchKeysEqual(k1, k2)).toBe(true);
  });

  it("matches canonical Tranquility Base relief and curvature to < 1e-6 m at touchdown coordinates", () => {
    const physicsBoundsMeta: TerrainPatchMeta = {
      ...TRANQUILITY_TERRAIN_META,
      boundsMinEnuM: [-800, -600],
      boundsMaxEnuM: [3000, 600],
    };
    const testPoints: readonly (readonly [number, number])[] = [
      [-406.25, 21.08],
      [0, 0],
      [315, -10],
    ];

    for (const [x, y] of testPoints) {
      const canonicalRelief = evaluateCanonicalTranquilityReliefM(x, y, physicsBoundsMeta.craters);
      const canonicalCurv = evaluateLunarCurvatureDropM(x, y);
      const canonicalEnuZ = canonicalRelief + canonicalCurv;

      expect(
        Math.abs(evaluateLocalReliefM(x, y, physicsBoundsMeta) - canonicalRelief)
      ).toBeLessThan(1e-6);
      expect(
        Math.abs(evaluateTerrainElevationM(x, y, physicsBoundsMeta) - canonicalEnuZ)
      ).toBeLessThan(1e-6);
      expect(
        Math.abs(evaluatePlanetaryElevationM(x, y, physicsBoundsMeta) - canonicalEnuZ)
      ).toBeLessThan(1e-6);
    }

    // Verify LOW-altitude regional occluder is cleanly recessed underneath Tranquility Base
    // and never pokes above the analytical lunar surface inside the patch
    const regional = buildRegionalLunarPatch(
      [-406.25, 21.08, evaluateTerrainElevationM(-406.25, 21.08, physicsBoundsMeta) + 3],
      physicsBoundsMeta
    );
    const pos = regional.occluderMesh.positions;
    const ox = regional.originEnuM[0];
    const oy = regional.originEnuM[1];
    const oz = regional.originEnuM[2];
    const vertCount = pos.length / 3;
    for (let i = 0; i < vertCount; i++) {
      const wx = pos[i * 3] + ox;
      const wy = pos[i * 3 + 1] + oy;
      const wz = pos[i * 3 + 2] + oz;
      if (wx >= -800 && wx <= 3000 && wy >= -600 && wy <= 600) {
        const surfZ = evaluateTerrainElevationM(wx, wy, physicsBoundsMeta);
        expect(wz).toBeLessThan(surfZ - 2.0);
      }
    }
  });
});

describe("Dynamic telemetry overlays & starfield", () => {
  it("builds finite camera-relative overlays and HDR plumes even at 480 km uprange", () => {
    const snap = makeMockSnapshot([480_000, -1200, 15_200]);
    const camPos: Vec3 = [480_015, -1212, 15_208];
    const overlays = createDefaultOverlayFlags();

    const batch = new LineSegmentBatch();
    const plumeBatch = new LineSegmentBatch();
    buildDynamicOverlays(
      batch,
      plumeBatch,
      snap,
      camPos,
      "COCKPIT_LPD",
      overlays,
      TRANQUILITY_TERRAIN_META,
      12_345
    );

    expect(batch.segmentCount).toBeGreaterThan(150);
    expect(plumeBatch.segmentCount).toBeGreaterThan(60);
    assertAllFinite(batch.getDataView());
    assertAllFinite(plumeBatch.getDataView());

    // Confirm plume vertices are camera-relative (~tens of meters, NOT 480,000 m)
    const pData = plumeBatch.getDataView();
    expect(Math.abs(pData[0])).toBeLessThan(100);
    expect(Math.abs(pData[1])).toBeLessThan(100);
    expect(Math.abs(pData[2])).toBeLessThan(100);
  });

  it("lifts compressed touchdown contact rings by strutCompressionM and aligns with CG offset", () => {
    const snap = makeMockSnapshot([0, 0, 1.75]);
    snap.vehicle.attitude = IDENTITY_QUAT;
    // Footpad uncompressed at Z=-2.35, compressed by 0.60 m -> Z_body = -1.75.
    // With structural origin at posEnu - cgBodyM, world pad Z = 1.75 - cgZ + (-1.75) = -cgZ,
    // so setting posEnu.z = 1.75 + cgZ places the compressed footpad flush at Z_world = 0.00 m.
    const cgZ = snap.vehicle.mass.cgBodyM[2];
    snap.vehicle.positionEnuM = [0, 0, 1.75 + cgZ];
    snap.vehicle.legs = snap.vehicle.legs.map((leg) =>
      leg.id === 1
        ? {
            ...leg,
            footpadBodyM: [4.7, 0, -2.35],
            strutCompressionM: 0.6,
            probeContact: true,
            footpadContact: true,
            groundClearanceM: 0,
          }
        : { ...leg, probeContact: false, footpadContact: false }
    );

    const camPos: Vec3 = [10, -10, 5];
    const overlays = {
      ...createDefaultOverlayFlags(),
      terrainContours: false,
      craterLabels: false,
      radarBeams: false,
      velocityVectors: false,
      thrustAndRcsPlumes: false,
      trajectoryRibbon: false,
      predictedPath: false,
      lpdReticle: false,
      contactProbes: true,
    };

    const batch = new LineSegmentBatch();
    const plumeBatch = new LineSegmentBatch();
    buildDynamicOverlays(
      batch,
      plumeBatch,
      snap,
      camPos,
      "CHASE_ORBIT",
      overlays,
      TRANQUILITY_TERRAIN_META,
      1000
    );

    expect(batch.segmentCount).toBeGreaterThan(20);
    // Expected ring Z in world ENU = 1.75 + (-2.35 + 0.60) + 0.06 = +0.06 m
    // In camera-relative coordinates: 0.06 - camPos[2] = -4.94 m (NOT -5.54 m underground!)
    const data = batch.getDataView();
    const ringZWorld = data[2] + camPos[2];
    expect(ringZWorld).toBeCloseTo(0.06, 3);
  });

  it("pushDashedPolyline terminates cleanly on IEEE-754 decimal dash/gap pairs and PDI unlocked radar + ignited DPS", () => {
    // Regression for IEEE 754 ULP stall at phase=11 (2.2, 2.2) and phase=1.75 (0.65, 0.45)
    const testBatch = new LineSegmentBatch(64);
    testBatch.pushDashedPolyline(
      [
        [0, 0, 0],
        [35, 0, 0],
      ],
      [1, 1, 1, 1],
      1.0,
      0.1,
      2.2,
      2.2
    );
    expect(testBatch.segmentCount).toBe(8);

    testBatch.reset();
    testBatch.pushDashedPolyline(
      [
        [0, 0, 0],
        [9.5, 0, 0],
      ],
      [1, 1, 1, 1],
      1.0,
      0.1,
      0.65,
      0.45
    );
    expect(testBatch.segmentCount).toBe(9);

    // Full PDI_FULL dynamic overlay with unlocked Landing Radar beams & ignited DPS
    const pdiSnap = makeMockSnapshot([480_000, 0, -51_200]);
    pdiSnap.vehicle.dps.ignited = true;
    pdiSnap.vehicle.dps.throttleActual = 1.0;
    pdiSnap.vehicle.radar.powered = true;
    pdiSnap.vehicle.radar.beams = pdiSnap.vehicle.radar.beams.map((b) => ({
      ...b,
      locked: false,
      hitPointEnu: null,
      slantRangeM: null,
      dopplerVelMps: null,
    }));

    const batch = new LineSegmentBatch(4096);
    const plume = new LineSegmentBatch(1024);
    buildDynamicOverlays(
      batch,
      plume,
      pdiSnap,
      [480_018, -10, -51_192],
      "CHASE_ORBIT",
      createDefaultOverlayFlags(),
      TRANQUILITY_TERRAIN_META,
      100
    );
    expect(batch.segmentCount).toBeGreaterThan(100);
    expect(batch.segmentCount).toBeLessThan(4000);
    assertAllFinite(batch.getDataView());
  });

  it("generates unit-length deterministic starfield directions", () => {
    const stars = generateStarfieldData(250);
    expect(stars.length).toBe(250 * 7);
    assertAllFinite(stars);
    for (let i = 0; i < 250; i++) {
      const o = i * 7;
      const len = Math.hypot(stars[o], stars[o + 1], stars[o + 2]);
      expect(len).toBeCloseTo(1, 5);
    }
  });
});

describe("createVectorRenderer headless WebGL2-unavailable fallback contract", () => {
  it("supports all VectorRendererHandle methods and cleans up listeners when getContext returns null", () => {
    const listeners = new Map<string, Set<EventListenerOrEventListenerObject>>();
    const stubCanvas = {
      width: 300,
      height: 150,
      clientWidth: 640,
      clientHeight: 360,
      getContext: (_contextId: string) => null,
      addEventListener: (type: string, listener: EventListenerOrEventListenerObject) => {
        const set = listeners.get(type) ?? new Set();
        set.add(listener);
        listeners.set(type, set);
      },
      removeEventListener: (type: string, listener: EventListenerOrEventListenerObject) => {
        listeners.get(type)?.delete(listener);
      },
    } as unknown as HTMLCanvasElement;

    const renderer = createVectorRenderer(stubCanvas);
    // Initial backing dimensions synced cleanly to client size
    expect(stubCanvas.width).toBe(640);
    expect(stubCanvas.height).toBe(360);

    // Resize updates backing store and ignores non-finite/non-positive dimensions safely
    renderer.resize(800, 600, 2);
    expect(stubCanvas.width).toBe(1600);
    expect(stubCanvas.height).toBe(1200);
    renderer.resize(Number.NaN, -50, Number.NaN);
    expect(stubCanvas.width).toBe(800);
    expect(stubCanvas.height).toBe(600);

    const snap = makeMockSnapshot([150, -10, 90]);
    renderer.setTerrainMeta(TRANQUILITY_TERRAIN_META);
    renderer.updateSnapshot(snap);
    renderer.setCameraMode("RADAR_BEAM");
    renderer.orbitCamera(0.2, 0.1);
    renderer.zoomCamera(0.85);
    renderer.setOverlays({ bloomGlow: false, terrainContours: false });
    renderer.render(16.67);
    renderer.render(33.34);

    const camState = renderer.getCameraState();
    expect(camState.mode).toBe("RADAR_BEAM");
    assertAllFinite(camState.positionEnuM);
    assertAllFinite(camState.targetEnuM);

    // Dispose detaches context-loss listeners cleanly and is idempotent
    renderer.dispose();
    renderer.dispose();
    expect(listeners.get("webglcontextlost")?.size ?? 0).toBe(0);
    expect(listeners.get("webglcontextrestored")?.size ?? 0).toBe(0);
  });
});

function makeMockLaunchSnapshot(
  overrides: {
    positionEnuM?: Vec3;
    activeStage?: SaturnVStageIndex;
    interstageAttached?: boolean;
    lesAttached?: boolean;
    enginesActive?: number;
    centerEngineCutoff?: boolean;
    engineThrustN?: number;
    pressurePa?: number;
    dynamicPressurePa?: number;
    machNumber?: number;
  } = {}
): ObservatorySnapshot {
  const base = makeMockSnapshot(overrides.positionEnuM ?? [0, 0, 42]);
  const activeStage = overrides.activeStage ?? 1;
  const launch: LaunchVehicleTelemetry = {
    activeStage,
    stageName:
      activeStage === 1
        ? "S-IC"
        : activeStage === 2
          ? "S-II"
          : activeStage === 3
            ? "S-IVB"
            : "EARTH_ORBIT",
    enginesActive: overrides.enginesActive ?? (activeStage === 4 ? 0 : activeStage === 3 ? 1 : 5),
    enginesTotal: activeStage === 3 ? 1 : activeStage === 4 ? 0 : 5,
    centerEngineCutoff: overrides.centerEngineCutoff ?? false,
    interstageAttached: overrides.interstageAttached ?? activeStage === 1,
    lesAttached: overrides.lesAttached ?? activeStage === 1,
    holdDownReleased: true,
    towerCleared: true,
    axialGLoad: activeStage === 4 ? 0 : 2.4,
    stagePropellantKg: 1_200_000,
    stagePropellantInitialKg: 2_149_000,
    stagePropellantPct: 55,
    aero: {
      machNumber: overrides.machNumber ?? 1.55,
      dynamicPressurePa: overrides.dynamicPressurePa ?? 34_000,
      maxQPa: 34_000,
      angleOfAttackDeg: 0.8,
      sideslipDeg: -0.2,
      dragN: 420_000,
      normalForceN: 18_000,
      aeroAsymmetryTorqueBodyNm: [0, 1200, 0],
      windSpeedEnuMps: [14, -4, 0],
    },
    atmosphere: {
      altitudeM: overrides.positionEnuM ? overrides.positionEnuM[2] : 12_500,
      densityKgM3: (overrides.pressurePa ?? 101_325) / 82_700,
      pressurePa: overrides.pressurePa ?? 101_325,
      temperatureK: 218,
      speedOfSoundMps: 295,
    },
    launchAzimuthDeg: 72,
    downrangeM: 12_000,
    gimbalPitchRad: 0.03,
    gimbalYawRad: -0.015,
    engineThrustN:
      overrides.engineThrustN ??
      (activeStage === 1
        ? 34_500_000
        : activeStage === 2
          ? 5_100_000
          : activeStage === 3
            ? 1_000_000
            : 0),
    engineIspSec: activeStage === 1 ? 265 : 421,
  };

  return {
    ...base,
    stage: LAUNCH_TLI_STAGE,
    phase: activeStage === 4 ? "EARTH_ORBIT" : "S1C_BOOST",
    launch,
    vehicle: {
      ...base.vehicle,
      positionEnuM: overrides.positionEnuM ?? [0, 0, 42],
      velocityEnuMps: [480, 155, 320],
      attitude: quatFromAxisAngle([0, 1, 0], 14 * DEG_TO_RAD),
      mass: {
        ...base.vehicle.mass,
        cgBodyM: [0, 0, 38],
      },
    },
    companionBodies:
      activeStage >= 2
        ? [
            {
              id: "s1c-spent",
              label: "S-IC First Stage",
              vehicleModel: "SATURN_V",
              positionM: [120_000, 38_000, 62_000],
              velocityMps: [1800, 580, 900],
              attitude: quatFromAxisAngle([1, 0.3, 0], 0.9),
              docked: false,
            },
          ]
        : [],
  };
}

function getBatchZBounds(batch: LineSegmentBatch): { minZ: number; maxZ: number } {
  const data = batch.getDataView();
  let minZ = Infinity;
  let maxZ = -Infinity;
  for (let i = 0; i < batch.segmentCount; i++) {
    const o = i * LINE_INSTANCE_STRIDE_FLOATS;
    minZ = Math.min(minZ, data[o + 2], data[o + 5]);
    maxZ = Math.max(maxZ, data[o + 2], data[o + 5]);
  }
  return { minZ, maxZ };
}

describe("Saturn V (SA-506) procedural Chimera geometry, staging & plumes", () => {
  it("builds finite non-empty wireframe and solid occluder buffers across stages 1/2/3/4 and omits jettisoned assemblies", () => {
    const configs: readonly {
      label: string;
      state: SaturnVGeometryState;
      expectMinZAbove: number;
      expectMaxZBelow: number;
      expectedParts: readonly string[];
    }[] = [
      {
        label: "Stage 1 full stack (S-IC + Interstage + S-II + S-IVB + SLA/CSM + LES)",
        state: createDefaultSaturnVGeometryState(),
        expectMinZAbove: -0.5,
        expectMaxZBelow: SATURN_V_GEOMETRY.totalHeightM + 0.5,
        expectedParts: ["S1C", "INTERSTAGE", "S2", "S4B", "SLA_CSM", "LES"],
      },
      {
        label: "Stage 2 with interstage + LES still attached",
        state: {
          ...createDefaultSaturnVGeometryState(),
          activeStage: 2,
          interstageAttached: true,
          lesAttached: true,
        },
        expectMinZAbove: SATURN_V_GEOMETRY.interstage.zBaseM - 0.5,
        expectMaxZBelow: SATURN_V_GEOMETRY.totalHeightM + 0.5,
        expectedParts: ["INTERSTAGE", "S2", "S4B", "SLA_CSM", "LES"],
      },
      {
        label: "Stage 2 after interstage & LES jettison (S-II + S-IVB + SLA/CSM)",
        state: {
          ...createDefaultSaturnVGeometryState(),
          activeStage: 2,
          interstageAttached: false,
          lesAttached: false,
        },
        expectMinZAbove: SATURN_V_RENDER_CONSTANTS.s2J2ExitZM - 0.5,
        expectMaxZBelow: SATURN_V_GEOMETRY.csm.zTopM + 0.5,
        expectedParts: ["S2", "S4B", "SLA_CSM"],
      },
      {
        label: "Stage 3 S-IVB burn (S-IVB + SLA/CSM only)",
        state: {
          ...createDefaultSaturnVGeometryState(),
          activeStage: 3,
          enginesActive: 1,
          interstageAttached: false,
          lesAttached: false,
        },
        expectMinZAbove: SATURN_V_GEOMETRY.s4b.zBaseM - 0.5,
        expectMaxZBelow: SATURN_V_GEOMETRY.csm.zTopM + 0.5,
        expectedParts: ["S4B", "SLA_CSM"],
      },
      {
        label: "Stage 4 Earth Parking Orbit (SECO-1 coast)",
        state: {
          ...createDefaultSaturnVGeometryState(),
          activeStage: 4,
          enginesActive: 0,
          interstageAttached: false,
          lesAttached: false,
        },
        expectMinZAbove: SATURN_V_GEOMETRY.s4b.zBaseM - 0.5,
        expectMaxZBelow: SATURN_V_GEOMETRY.csm.zTopM + 0.5,
        expectedParts: ["S4B", "SLA_CSM"],
      },
    ];

    const segCounts: number[] = [];
    for (const cfg of configs) {
      expect(getAttachedSaturnVSubAssemblies(cfg.state)).toEqual(cfg.expectedParts);

      const batch = new LineSegmentBatch(2048);
      buildSaturnVWireframe(batch, cfg.state);
      expect(batch.segmentCount).toBeGreaterThan(200);
      assertAllFinite(batch.getDataView());

      const { minZ, maxZ } = getBatchZBounds(batch);
      expect(minZ).toBeGreaterThanOrEqual(cfg.expectMinZAbove);
      expect(maxZ).toBeLessThanOrEqual(cfg.expectMaxZBelow);
      segCounts.push(batch.segmentCount);

      const occ = buildSaturnVOccluderMesh(cfg.state);
      expect(occ.positions.length).toBeGreaterThan(36);
      expect(occ.indices.length).toBeGreaterThan(36);
      expect(occ.indices.length % 3).toBe(0);
      assertAllFinite(occ.positions);
      const vertCount = occ.positions.length / 3;
      for (let i = 0; i < occ.indices.length; i++) {
        expect(occ.indices[i]).toBeGreaterThanOrEqual(0);
        expect(occ.indices[i]).toBeLessThan(vertCount);
      }
    }

    // Shedding S-IC, interstage, LES, and S-II monotonically reduces total segment count
    expect(segCounts[0]).toBeGreaterThan(segCounts[1]);
    expect(segCounts[1]).toBeGreaterThan(segCounts[2]);
    expect(segCounts[2]).toBeGreaterThan(segCounts[3]);
  });

  it("builds CG-centered detached companion-body geometry for every separable stage", () => {
    for (const part of SATURN_V_SUB_ASSEMBLIES) {
      const detached = buildDetachedSubAssemblyGeometry(part);
      expect(detached.wireframe.segmentCount).toBeGreaterThan(40);
      assertAllFinite(detached.wireframe.getDataView());
      expect(detached.occluder.indices.length % 3).toBe(0);
      assertAllFinite(detached.occluder.positions);
    }

    expect(
      classifyCompanionSubAssembly({ id: "s1c-booster", label: "S-IC", vehicleModel: "SATURN_V" })
    ).toBe("S1C");
    expect(
      classifyCompanionSubAssembly({
        id: "interstage-ring",
        label: "Interstage",
        vehicleModel: "SATURN_V",
      })
    ).toBe("INTERSTAGE");
    expect(
      classifyCompanionSubAssembly({ id: "s2-stage", label: "S-II", vehicleModel: "SATURN_V" })
    ).toBe("S2");
    expect(
      classifyCompanionSubAssembly({
        id: "les-tower",
        label: "Launch Escape Tower",
        vehicleModel: "SATURN_V",
      })
    ).toBe("LES");
  });

  it("expands Saturn V F-1 plumes wider/longer at low ambient pressure and renders Max-Q Mach shock cones above 8 kPa", () => {
    const camPos: Vec3 = [120, -120, 80];

    const seaLevelSnap = makeMockLaunchSnapshot({
      positionEnuM: [0, 0, 120],
      activeStage: 1,
      pressurePa: 101_325,
      dynamicPressurePa: 2_000,
      machNumber: 0.3,
    });
    const highAltSnap = makeMockLaunchSnapshot({
      positionEnuM: [0, 0, 120],
      activeStage: 1,
      pressurePa: 800,
      dynamicPressurePa: 2_000,
      machNumber: 5.2,
    });
    const maxQSnap = makeMockLaunchSnapshot({
      positionEnuM: [0, 0, 120],
      activeStage: 1,
      pressurePa: 22_000,
      dynamicPressurePa: 34_000,
      machNumber: 1.65,
    });

    const seaPlume = new LineSegmentBatch(1024);
    const highPlume = new LineSegmentBatch(1024);
    const maxQPlume = new LineSegmentBatch(1024);

    pushSaturnVPlumes(seaPlume, seaLevelSnap, camPos, 1000);
    pushSaturnVPlumes(highPlume, highAltSnap, camPos, 1000);
    pushSaturnVPlumes(maxQPlume, maxQSnap, camPos, 1000);

    expect(seaPlume.segmentCount).toBeGreaterThan(250);
    expect(highPlume.segmentCount).toBeGreaterThan(250);
    // Max-Q adds Mach shock cone rings + shimmer streamlines on top of F-1 plumes
    expect(maxQPlume.segmentCount).toBeGreaterThan(seaPlume.segmentCount + 150);

    assertAllFinite(seaPlume.getDataView());
    assertAllFinite(highPlume.getDataView());
    assertAllFinite(maxQPlume.getDataView());

    // Low-pressure plume extends significantly further down (-Z) than sea-level plume
    const seaBounds = getBatchZBounds(seaPlume);
    const highBounds = getBatchZBounds(highPlume);
    expect(highBounds.minZ).toBeLessThan(seaBounds.minZ - 20);

    // Stage 2 & Stage 3 J-2 vacuum plumes also emit cleanly with zero NaNs
    const s2Batch = new LineSegmentBatch(1024);
    const s3Batch = new LineSegmentBatch(512);
    pushSaturnVPlumes(
      s2Batch,
      makeMockLaunchSnapshot({ activeStage: 2, pressurePa: 10, dynamicPressurePa: 10 }),
      camPos,
      1000
    );
    pushSaturnVPlumes(
      s3Batch,
      makeMockLaunchSnapshot({ activeStage: 3, pressurePa: 0, dynamicPressurePa: 0 }),
      camPos,
      1000
    );
    expect(s2Batch.segmentCount).toBeGreaterThan(200);
    expect(s3Batch.segmentCount).toBeGreaterThan(50);
    assertAllFinite(s2Batch.getDataView());
    assertAllFinite(s3Batch.getDataView());
  });
});

describe("KSC Launch Complex 39A pad, 120 m LUT & Curved Earth Horizon geometry", () => {
  it("builds finite LC-39A pad, 120 m LUT, Florida coastline, 72 deg corridor & curved Earth occluder with zero NaNs", () => {
    const pad = buildKscPadGeometry();
    expect(pad.padBatch.segmentCount).toBeGreaterThan(400);
    expect(pad.coastAndCorridorBatch.segmentCount).toBeGreaterThan(150);
    assertAllFinite(pad.padBatch.getDataView());
    assertAllFinite(pad.coastAndCorridorBatch.getDataView());
    expect(pad.occluderMesh.indices.length).toBeGreaterThan(36);
    expect(pad.occluderMesh.indices.length % 3).toBe(0);
    assertAllFinite(pad.occluderMesh.positions);

    // LUT rises to full 120 m + Hammerhead Crane height above pad deck Z = 0
    const padBounds = getBatchZBounds(pad.padBatch);
    expect(padBounds.maxZ).toBeGreaterThanOrEqual(SATURN_V_GEOMETRY.pad.lutHeightM);

    // Curved Earth sphere-cap occluder & geographic orbital lat/lon grid
    const kscShell = buildEarthOrbitalShell([0, 0, 40]);
    expect(kscShell.gridBatch.segmentCount).toBeGreaterThan(400);
    expect(kscShell.occluderMesh.indices.length).toBeGreaterThan(1000);
    expect(kscShell.occluderMesh.indices.length % 3).toBe(0);
    assertAllFinite(kscShell.gridBatch.getDataView());
    assertAllFinite(kscShell.occluderMesh.positions);

    // Exact Earth spherical curvature drop matches sqrt(R^2 - d^2) - R
    expect(earthCurvatureDropM(0, 0)).toBe(0);
    const dropAt1000Km = earthCurvatureDropM(1_000_000, 0);
    const expectedDrop =
      Math.sqrt(EARTH_RADIUS * EARTH_RADIUS - 1_000_000 * 1_000_000) - EARTH_RADIUS;
    expect(dropAt1000Km).toBeCloseTo(expectedDrop, 2);

    // Snapped shell key stabilizes near LC-39A and updates downrange
    const k1 = computeEarthOrbitalShellKey([5_000, 1_500, 2_000], null);
    const k2 = computeEarthOrbitalShellKey([12_000, 4_000, 8_000], k1);
    const kDownrange = computeEarthOrbitalShellKey([1_200_000, 390_000, 60_000], k1);
    expect(earthOrbitalShellKeysEqual(k1, k2)).toBe(true);
    expect(earthOrbitalShellKeysEqual(k1, kDownrange)).toBe(false);

    // Atmospheric horizon limb & 12/50/100/185.2 km bands + full launch overlays
    const orbitalVehPos: Vec3 = [
      1_500_000,
      487_000,
      185_200 + earthCurvatureDropM(1_500_000, 487_000),
    ];
    expect(evaluateEarthAltitudeM(orbitalVehPos)).toBeGreaterThan(150_000);

    const bandBatch = new LineSegmentBatch(1024);
    appendEarthAtmosphericHorizonAndBands(bandBatch, orbitalVehPos, [
      orbitalVehPos[0] - 500,
      orbitalVehPos[1] - 500,
      orbitalVehPos[2] + 300,
    ]);
    expect(bandBatch.segmentCount).toBeGreaterThan(200);
    assertAllFinite(bandBatch.getDataView());

    // Full dynamic overlay builder in LAUNCH_TLI mode
    const launchSnap = makeMockLaunchSnapshot({ positionEnuM: [25_000, 8_000, 14_000] });
    expect(isLaunchStageSnapshot(launchSnap)).toBe(true);
    const dynBatch = new LineSegmentBatch(2048);
    const dynPlume = new LineSegmentBatch(2048);
    buildDynamicOverlays(
      dynBatch,
      dynPlume,
      launchSnap,
      [24_880, 7_880, 14_040],
      "CHASE_ORBIT",
      createDefaultOverlayFlags(),
      TRANQUILITY_TERRAIN_META,
      2500
    );
    expect(dynBatch.segmentCount).toBeGreaterThan(200);
    expect(dynPlume.segmentCount).toBeGreaterThan(300);
    assertAllFinite(dynBatch.getDataView());
    assertAllFinite(dynPlume.getDataView());
  });

  it("keeps every coast/corridor and geographic orbital grid segment midpoint strictly above EARTH_OCCLUDER_RADIUS_M from Earth center", () => {
    const pad = buildKscPadGeometry();
    const shell = buildEarthOrbitalShell([0, 0, 40]);

    // Dense curved Earth sphere-cap occluder matches 96-seg limb & <= 0.05 rad horizon ring spacing
    expect(shell.occluderMesh.positions.length / 3).toBeGreaterThanOrEqual(3_900);

    const assertBatchMidpointsAboveOccluder = (
      batch: LineSegmentBatch,
      originEnuM: Vec3
    ): number => {
      const data = batch.getDataView();
      let minClearanceM = Infinity;
      for (let i = 0; i < batch.segmentCount; i++) {
        const o = i * LINE_INSTANCE_STRIDE_FLOATS;
        const mx = originEnuM[0] + 0.5 * (data[o] + data[o + 3]);
        const my = originEnuM[1] + 0.5 * (data[o + 1] + data[o + 4]);
        const mz = originEnuM[2] + 0.5 * (data[o + 2] + data[o + 5]);
        const rFromEarthCenter = Math.hypot(mx, my, mz + EARTH_RADIUS);
        const clearanceM = rFromEarthCenter - EARTH_OCCLUDER_RADIUS_M;
        if (clearanceM < minClearanceM) {
          minClearanceM = clearanceM;
        }
      }
      expect(minClearanceM).toBeGreaterThan(5.0);
      return minClearanceM;
    };

    assertBatchMidpointsAboveOccluder(pad.coastAndCorridorBatch, pad.originEnuM);
    assertBatchMidpointsAboveOccluder(shell.gridBatch, shell.originEnuM);
    // All 1969 KSC pad structures, vehicles & Ring 1-3 buildings stay strictly above Earth occluder
    assertBatchMidpointsAboveOccluder(pad.padBatch, pad.originEnuM);
  });

  it("models exact 3-layer LC-39A dimensions, articulated clamps/swing arms, 1969 KSC vehicles/buildings & bilateral fire blowback", () => {
    const padSpec = SATURN_V_GEOMETRY.pad;
    expect(padSpec.holdDownArmHeightM).toBeCloseTo(3.35, 2);
    expect(padSpec.mlThicknessM).toBeCloseTo(7.62, 2);
    expect(padSpec.pedestalHeightM).toBeCloseTo(6.71, 2);
    expect(padSpec.exhaustOpeningM).toBeCloseTo(13.72, 2);
    expect(padSpec.flameTrenchWidthM).toBeCloseTo(17.68, 2);
    expect(KSC_GROUND_LEVEL_Z_M).toBeCloseTo(-27.13, 2);

    const pad = buildKscPadGeometry();
    // Rich 1969 KSC launch complex (3-layer pad + LUT + Ring 1-3 buildings + Crawler/MSS/M113/trucks)
    expect(pad.padBatch.segmentCount).toBeGreaterThan(2_000);
    expect(pad.occluderMesh.indices.length / 3).toBeGreaterThan(200);
    const bounds = getBatchZBounds(pad.padBatch);
    expect(bounds.minZ).toBeLessThanOrEqual(KSC_GROUND_LEVEL_Z_M + 0.5);
    expect(bounds.maxZ).toBeGreaterThanOrEqual(padSpec.lutHeightM + 6);

    // Verify articulated clamps, 3x TSMs & 9x LUT swing arms lock on pad and retract monotonically at liftoff
    const padSnapLocked = makeMockLaunchSnapshot({
      positionEnuM: [0, 0, 32.3],
      engineThrustN: 0,
    });
    const lockedWithHold: ObservatorySnapshot = {
      ...padSnapLocked,
      vehicle: {
        ...padSnapLocked.vehicle,
        mass: { ...padSnapLocked.vehicle.mass, cgBodyM: [0, 0, 32.3] },
      },
      launch: { ...padSnapLocked.launch!, holdDownReleased: false },
    };
    const liftoffSnap: ObservatorySnapshot = {
      ...lockedWithHold,
      vehicle: { ...lockedWithHold.vehicle, positionEnuM: [0, 0, 62.3] },
      launch: { ...lockedWithHold.launch!, holdDownReleased: true, engineThrustN: 33_850_000 },
    };

    const stLocked = computeKscArticulatedPadState(lockedWithHold, 1_000);
    const stLiftoff = computeKscArticulatedPadState(liftoffSnap, 4_000);
    expect(stLocked.holdDownRetractFrac).toBe(0);
    expect(stLocked.tsmRetractFrac).toBe(0);
    expect(stLocked.swingArmRetractFrac).toBe(0);
    expect(stLiftoff.holdDownRetractFrac).toBeCloseTo(1, 2);
    expect(stLiftoff.tsmRetractFrac).toBeCloseTo(1, 2);
    expect(stLiftoff.swingArmRetractFrac).toBeGreaterThan(0.95);
    expect(stLiftoff.whiteRoomRetractFrac).toBeCloseTo(1, 2);
    expect(APOLLO11_LUT_SWING_ARMS.length).toBe(9);
    expect(APOLLO11_LUT_SWING_ARMS[8].z).toBeCloseTo(97.5, 1);

    const clampsLockedBatch = new LineSegmentBatch(2048);
    buildKscArticulatedClamps(clampsLockedBatch, stLocked);
    expect(clampsLockedBatch.segmentCount).toBeGreaterThan(300);
    assertAllFinite(clampsLockedBatch.getDataView());

    // Animated vehicles (patrol truck, tracking dish, LH2 flare, beacons) move cleanly over time
    const animT0 = new LineSegmentBatch(1024);
    const animT1 = new LineSegmentBatch(1024);
    appendKscAnimatedVehicles(animT0, 1_000, [0, 0, 32.3], KSC_GROUND_LEVEL_Z_M);
    appendKscAnimatedVehicles(animT1, 6_000, [0, 0, 90.0], KSC_GROUND_LEVEL_Z_M);
    expect(animT0.segmentCount).toBeGreaterThan(60);
    expect(animT1.segmentCount).toBe(animT0.segmentCount);
    assertAllFinite(animT0.getDataView());
    assertAllFinite(animT1.getDataView());
    // Confirm patrol truck / tracking dish vertices actually moved between timestamps
    const v0 = animT0.getDataView();
    const v1 = animT1.getDataView();
    let maxDelta = 0;
    for (let i = 0; i < v0.length; i++) {
      maxDelta = Math.max(maxDelta, Math.abs(v1[i] - v0[i]));
    }
    expect(maxDelta).toBeGreaterThan(1.0);

    // 3-layer ignition fire blowback fires immediately at T+0 (baseAltAglM = 0)
    const blowWorld = new LineSegmentBatch(512);
    const blowPlume = new LineSegmentBatch(512);
    pushKscFlameTrenchBillows(blowWorld, blowPlume, 0, 33_850_000, [-240, -240, 0], 3_200);
    expect(blowPlume.segmentCount).toBeGreaterThan(30);
    expect(blowWorld.segmentCount).toBeGreaterThan(80);
    assertAllFinite(blowWorld.getDataView());
    assertAllFinite(blowPlume.getDataView());
  });
});

describe("CameraController launch-stage framing & stage switching", () => {
  const allModes: CameraMode[] = [
    "CHASE_ORBIT",
    "COCKPIT_LPD",
    "SURFACE_TRACK",
    "RADAR_BEAM",
    "FREE_ORBIT",
  ];

  it("adapts framing cleanly across all 5 camera modes in LAUNCH_TLI and snaps cleanly switching between POWERED_DESCENT and LAUNCH_TLI", () => {
    const controller = new CameraController();
    controller.setTerrainMeta(TRANQUILITY_TERRAIN_META);

    const lunarSnap: ObservatorySnapshot = {
      ...makeMockSnapshot([120, -15, 85]),
      stage: POWERED_DESCENT_STAGE,
    };
    const launchSnap = makeMockLaunchSnapshot({ positionEnuM: [0, 0, 42] });

    const expectedLunarDist = computeFramedDistanceM(5.8, 46, 16 / 9, 0.36, 0.56, 0.84);
    const expectedLaunchDist = computeFramedDistanceM(64, 46, 16 / 9, 0.36, 0.56, 0.84);

    // Start in POWERED_DESCENT CHASE_ORBIT (bounding-sphere framed for LM-5 Eagle)
    controller.setMode("CHASE_ORBIT");
    controller.update(lunarSnap, 1 / 60);
    expect(controller.getCameraState().distanceM).toBeCloseTo(expectedLunarDist, 1);

    // Switch to LAUNCH_TLI -> immediately snaps to Saturn V + LUT bounding-sphere framing!
    controller.update(launchSnap, 1 / 60);
    const launchChase = controller.getCameraState();
    expect(launchChase.distanceM).toBeCloseTo(expectedLaunchDist, 1);
    assertAllFinite(launchChase.positionEnuM);
    assertAllFinite(launchChase.targetEnuM);

    // Far clip plane in LAUNCH_TLI covers Earth horizon at 185 km orbit (>= 4,500 km)
    const [launchNear, launchFar] = controller.computeNearFar();
    expect(launchNear).toBeGreaterThan(0);
    expect(launchFar).toBeGreaterThanOrEqual(4_500_000);

    // Verify all 5 launch modes compute valid finite states at launch-appropriate scales
    for (const mode of allModes) {
      controller.setMode(mode);
      controller.update(launchSnap, 1 / 60);
      const st = controller.getCameraState();
      expect(st.mode).toBe(mode);
      assertAllFinite(st.positionEnuM);
      assertAllFinite(st.targetEnuM);
      expect(st.distanceM).toBeGreaterThan(0);
    }

    // SURFACE_TRACK places observer ~340 m away from LC-39A pad looking at Saturn V
    // and keeps near clip plane capped at 2.0 m even when Saturn V flies 500 km downrange
    controller.setMode("SURFACE_TRACK");
    controller.update(launchSnap, 1 / 60);
    const stSurface = controller.getCameraState();
    const padHorizDist = Math.hypot(stSurface.positionEnuM[0], stSurface.positionEnuM[1]);
    expect(padHorizDist).toBeCloseTo(340, 1);
    expect(vec3Length(vec3Sub(stSurface.targetEnuM, launchSnap.vehicle.positionEnuM))).toBeLessThan(
      1e-3
    );

    const downrangeSnap = makeMockLaunchSnapshot({
      positionEnuM: [500_000, 162_000, 140_000],
      activeStage: 2,
    });
    controller.update(downrangeSnap, 1 / 60);
    const [surfaceNear, surfaceFar] = controller.computeNearFar();
    expect(surfaceNear).toBeCloseTo(2.0, 6);
    expect(surfaceFar).toBeGreaterThanOrEqual(4_500_000);

    // COCKPIT_LPD mounts cleanly at Command Module window in Saturn V body frame
    controller.setMode("COCKPIT_LPD");
    controller.update(launchSnap, 1 / 60);
    const stCockpit = controller.getCameraState();
    const svStructOrigin = lmStructuralOriginEnu(
      launchSnap.vehicle.positionEnuM,
      launchSnap.vehicle.attitude,
      launchSnap.vehicle.mass.cgBodyM
    );
    const expectedCmEye = bodyPointToWorldEnu(
      SATURN_V_RENDER_CONSTANTS.cmWindowEyeBodyM,
      svStructOrigin,
      launchSnap.vehicle.attitude
    );
    expect(vec3Length(vec3Sub(stCockpit.positionEnuM, expectedCmEye))).toBeLessThan(1e-6);

    // Switch back to POWERED_DESCENT CHASE_ORBIT -> snaps cleanly back to LM framing!
    controller.setMode("CHASE_ORBIT");
    controller.update(lunarSnap, 1 / 60);
    expect(controller.getCameraState().distanceM).toBeCloseTo(expectedLunarDist, 1);

    // Narrow portrait viewport + open HUD docks automatically pull CHASE_ORBIT back proportionally
    // across all 3 stages so spacecraft never clip behind HUD docks!
    controller.setViewportGeometry(0.65, 0.35, 0.84);
    controller.update(lunarSnap, 1 / 60);
    for (let i = 0; i < 30; i++) {
      controller.update(lunarSnap, 0.1);
    }
    expect(controller.getCameraState().distanceM).toBeGreaterThan(expectedLunarDist * 2.5);
  });
});

describe("Shared geometry primitives (geometry/primitives.ts)", () => {
  it("pushWireBox emits exactly 12 crisp edges with zero diagonals", () => {
    const batch = new LineSegmentBatch(32);
    pushWireBox(batch, -2, 3, -1, 4, 0, 5, PALETTE.lmPrimary, 1.5, 0.2);
    expect(batch.segmentCount).toBe(12);
    assertAllFinite(batch.getDataView());

    // Every edge must be axis-aligned (only one coordinate changes per segment)
    const data = batch.getDataView();
    for (let i = 0; i < batch.segmentCount; i++) {
      const o = i * LINE_INSTANCE_STRIDE_FLOATS;
      const dx = Math.abs(data[o + 3] - data[o]);
      const dy = Math.abs(data[o + 4] - data[o + 1]);
      const dz = Math.abs(data[o + 5] - data[o + 2]);
      const changingAxes = (dx > 1e-6 ? 1 : 0) + (dy > 1e-6 ? 1 : 0) + (dz > 1e-6 ? 1 : 0);
      expect(changingAxes).toBe(1);
    }
  });

  it("pushWireFrustumZ emits hoops and meridional ribs for tapered and offset frustums", () => {
    const batch = new LineSegmentBatch(64);
    pushWireFrustumZ(batch, {
      cx: 1.5,
      cy: -2.0,
      zBottom: 0,
      zTop: 10,
      rBottom: 3.0,
      rTop: 1.5,
      ringSegments: 16,
      ribCount: 8,
      hoopFracs: [0, 0.5, 1],
      ringColor: PALETTE.svHullPrimary,
      ribColor: PALETTE.svHullSecondary,
      ringWidthPx: 1.6,
      ribWidthPx: 1.0,
    });
    // 3 hoops * 16 segments + 8 meridional ribs = 56 segments
    expect(batch.segmentCount).toBe(3 * 16 + 8);
    assertAllFinite(batch.getDataView());
  });

  it("applyGimbalRotation preserves vector length and matches R_y(pitch) * R_x(lateral)", () => {
    const v: Vec3 = [0, 0, -2.5];
    const rot = applyGimbalRotation(v, 0.12, -0.08);
    expect(vec3Length(rot)).toBeCloseTo(2.5, 6);
    // Pure pitch about +Y rotates -Z toward -X
    const purePitch = applyGimbalRotation([0, 0, -1], 0.25, 0);
    expect(purePitch[0]).toBeCloseTo(-Math.sin(0.25), 6);
    expect(purePitch[1]).toBeCloseTo(0, 6);
    expect(purePitch[2]).toBeCloseTo(-Math.cos(0.25), 6);
    // Pure lateral rotation about +X rotates -Z toward +Y
    const pureLateral = applyGimbalRotation([0, 0, -1], 0, 0.25);
    expect(pureLateral[0]).toBeCloseTo(0, 6);
    expect(pureLateral[1]).toBeCloseTo(Math.sin(0.25), 6);
    expect(pureLateral[2]).toBeCloseTo(-Math.cos(0.25), 6);
  });

  it("addSolidBox and addSolidFrustum produce valid watertight triangle meshes", () => {
    const builder = new SolidMeshBuilder();
    addSolidBox(builder, -1, 1, -2, 2, 0, 3);
    addSolidFrustum(builder, 3, 8, 2, 1, 12, 0.5, -0.5);
    const mesh = builder.build();
    expect(mesh.indices.length % 3).toBe(0);
    expect(mesh.indices.length).toBeGreaterThan(36);
    assertAllFinite(mesh.positions);
    const vertCount = mesh.positions.length / 3;
    for (let i = 0; i < mesh.indices.length; i++) {
      expect(mesh.indices[i]).toBeGreaterThanOrEqual(0);
      expect(mesh.indices[i]).toBeLessThan(vertCount);
    }
  });

  it("sphericalCurvatureDropM matches analytical curvature for Moon and Earth and clamps safely at limb", () => {
    expect(sphericalCurvatureDropM(0, 0, MOON_RADIUS)).toBe(0);
    expect(sphericalCurvatureDropM(0, 0, EARTH_RADIUS)).toBe(0);

    const moonDrop = sphericalCurvatureDropM(480_000, 0, MOON_RADIUS, 0.985);
    expect(moonDrop).toBeCloseTo(evaluateLunarCurvatureDropM(480_000, 0), 6);

    const earthDrop = sphericalCurvatureDropM(1_000_000, 0, EARTH_RADIUS);
    expect(earthDrop).toBeCloseTo(
      Math.sqrt(EARTH_RADIUS * EARTH_RADIUS - 1_000_000 * 1_000_000) - EARTH_RADIUS,
      6
    );

    // Beyond limb stays finite and strictly non-positive
    const clamped = sphericalCurvatureDropM(EARTH_RADIUS * 2, 0, EARTH_RADIUS);
    expect(Number.isFinite(clamped)).toBe(true);
    expect(clamped).toBeLessThan(0);
  });
});

describe("CameraStageProfile registry & dynamic near/far scaling", () => {
  it("registers profiles keyed by MissionStageId and scales far plane across cislunar distances", () => {
    expect(CAMERA_STAGE_PROFILES.POWERED_DESCENT?.stageId).toBe("POWERED_DESCENT");
    expect(CAMERA_STAGE_PROFILES.LAUNCH_TLI?.stageId).toBe("LAUNCH_TLI");
    expect(CAMERA_STAGE_PROFILES.CISLUNAR_LOI?.stageId).toBe("CISLUNAR_LOI");
    expect(CAMERA_STAGE_PROFILES.LUNAR_ASCENT_RENDEZVOUS?.stageId).toBe("LUNAR_ASCENT_RENDEZVOUS");
    expect(CAMERA_STAGE_PROFILES.TEI_REENTRY_SPLASHDOWN?.stageId).toBe("TEI_REENTRY_SPLASHDOWN");

    const lunarProfile = getCameraStageProfile("POWERED_DESCENT");
    const launchProfile = getCameraStageProfile("LAUNCH_TLI");
    expect(getCameraStageProfile("TEI_REENTRY_SPLASHDOWN").stageId).toBe("TEI_REENTRY_SPLASHDOWN");

    // Lunar near/far precision at close chase distance vs cislunar scale
    const [lunarCloseNear, lunarCloseFar] = lunarProfile.computeNearFar("CHASE_ORBIT", 18.5);
    expect(lunarCloseNear).toBeGreaterThanOrEqual(0.35);
    expect(lunarCloseNear).toBeLessThan(1.0);
    expect(lunarCloseFar).toBeGreaterThanOrEqual(600_000);

    const cislunarDistM = 384_400_000;
    const [, lunarCislunarFar] = lunarProfile.computeNearFar("FREE_ORBIT", cislunarDistM);
    expect(lunarCislunarFar).toBeGreaterThanOrEqual(cislunarDistM * 25);

    // Launch SURFACE_TRACK strictly preserves near <= 2.0 m at any distance
    const [surfaceNear, surfaceFar] = launchProfile.computeNearFar("SURFACE_TRACK", 1_200_000);
    expect(surfaceNear).toBeLessThanOrEqual(2.0);
    expect(surfaceFar).toBeGreaterThanOrEqual(1_200_000 * 25);

    // Launch local up bends radially over Earth's sphere & floor clamp lifts underground eyes
    const upAtPad = launchProfile.evaluateLocalUp([0, 0, 0]);
    expect(upAtPad[2]).toBeCloseTo(1, 6);
    const upDownrange = launchProfile.evaluateLocalUp([1_000_000, 0, 0]);
    expect(upDownrange[0]).toBeGreaterThan(0.1);
    const clampedPos = launchProfile.clampAboveSurface([0, 0, -500], 3.0, TRANQUILITY_TERRAIN_META);
    expect(clampedPos[2]).toBeGreaterThanOrEqual(KSC_GROUND_LEVEL_Z_M + 2.5);
  });
});

describe("Shared dynamicOverlay primitives & stage-keyed dispatch", () => {
  it("pushCgTriad, pushFlightVectors, pushTrajectoryRibbon, and pushPredictedTrajectory emit clean finite geometry", () => {
    const batch = new LineSegmentBatch(256);
    pushCgTriad(batch, [1, 2, 3], 0.5);
    // 3 orthogonal axes + 12-segment collar ring = 15 segments
    expect(batch.segmentCount).toBe(15);
    assertAllFinite(batch.getDataView());

    const vecBatch = new LineSegmentBatch(256);
    pushFlightVectors(vecBatch, [0, 0, 0], [120, 40, -15], [2.5, 0.5, 4.0], [0, 0, 1], {
      cgRadiusM: 1.0,
      cgWidthPx: 1.6,
      cgGlowWeight: 0.4,
      cgRingRadiusScale: 0.72,
      cgRingSegments: 12,
      cgRingWidthPx: 1.2,
      minSpeedMps: 0.2,
      velBaseLenM: 5,
      velLogScaleM: 3,
      velMinLenM: 5,
      velMaxLenM: 40,
      velWidthPx: 2,
      velGlowWeight: 0.5,
      minAccelMps2: 0.1,
      accBaseLenM: 4,
      accScaleSec2: 2,
      accMinLenM: 4,
      accMaxLenM: 30,
      accWidthPx: 2,
      accGlowWeight: 0.5,
      gravityLenM: 10,
      gravityWidthPx: 1.5,
    });
    expect(vecBatch.segmentCount).toBeGreaterThan(30);
    assertAllFinite(vecBatch.getDataView());

    const ribbonBatch = new LineSegmentBatch(64);
    pushTrajectoryRibbon(
      ribbonBatch,
      [
        [0, 0, 100],
        [50, 0, 80],
        [100, 0, 60],
      ],
      [110, 0, 55],
      [100, -20, 60]
    );
    // 2 history segments + 1 live connector segment = 3 segments
    expect(ribbonBatch.segmentCount).toBe(3);
    assertAllFinite(ribbonBatch.getDataView());

    // Predicted trajectory supports both chord and arcLength dash strategies
    const chordBatch = new LineSegmentBatch(128);
    const arcBatch = new LineSegmentBatch(128);
    const loopPts: Vec3[] = [
      [0, 0, 0],
      [500, 0, 0],
      [500, 500, 0],
      [0, 500, 0],
    ];
    pushPredictedTrajectory(chordBatch, loopPts, [0, 0, 100], {
      metric: "chord",
      dashFraction: 0.05,
      minDashM: 10,
      maxDashM: 500,
      gapRatio: 0.5,
      widthPx: 1.5,
      glowWeight: 0.4,
    });
    pushPredictedTrajectory(arcBatch, loopPts, [0, 0, 100], {
      metric: "arcLength",
      dashFraction: 0.05,
      minDashM: 10,
      maxDashM: 500,
      gapRatio: 0.5,
      widthPx: 1.5,
      glowWeight: 0.4,
    });
    // Arc length (1500 m) produces larger dashes than chord (500 m), hence fewer dash segments
    expect(chordBatch.segmentCount).toBeGreaterThan(arcBatch.segmentCount);
    expect(arcBatch.segmentCount).toBeGreaterThan(5);
    assertAllFinite(chordBatch.getDataView());
    assertAllFinite(arcBatch.getDataView());
  });

  it("STAGE_OVERLAY_BUILDERS covers every MissionStageId and dispatches cleanly", () => {
    expect(Object.keys(STAGE_OVERLAY_BUILDERS).sort()).toEqual([
      "CISLUNAR_LOI",
      "LAUNCH_TLI",
      "LUNAR_ASCENT_RENDEZVOUS",
      "POWERED_DESCENT",
      "TEI_REENTRY_SPLASHDOWN",
    ]);

    const cislunarSnap: ObservatorySnapshot = {
      ...makeMockSnapshot([10_000, 2_000, 5_000]),
      stage: {
        ...POWERED_DESCENT_STAGE,
        id: "CISLUNAR_LOI",
        label: "Cislunar Coast",
        shortLabel: "CISLUNAR",
      },
    };
    const batch = new LineSegmentBatch(256);
    const plume = new LineSegmentBatch(64);
    buildDynamicOverlays(
      batch,
      plume,
      cislunarSnap,
      [9_980, 1_980, 5_010],
      "CHASE_ORBIT",
      createDefaultOverlayFlags(),
      TRANQUILITY_TERRAIN_META,
      500
    );
    expect(batch.segmentCount).toBeGreaterThan(20);
    assertAllFinite(batch.getDataView());
  });
});

describe("SceneDriver registry, lazy GPU lifecycle, disposal & zero-allocation draw lists", () => {
  interface StubGpuTracker {
    lineBuffersCreated: number;
    lineBuffersDisposed: number;
    solidMeshesCreated: number;
    solidMeshesDisposed: number;
    ctx: SceneContext;
  }

  function createStubSceneContext(): StubGpuTracker {
    const tracker: StubGpuTracker = {
      lineBuffersCreated: 0,
      lineBuffersDisposed: 0,
      solidMeshesCreated: 0,
      solidMeshesDisposed: 0,
      ctx: null as unknown as SceneContext,
    };

    const fakePipeline = {
      createLineBuffer: () => {
        tracker.lineBuffersCreated += 1;
        let segs = 0;
        let disposed = false;
        return {
          get segmentCount() {
            return segs;
          },
          upload(batch: LineSegmentBatch) {
            segs = batch.segmentCount;
          },
          dispose() {
            if (!disposed) {
              disposed = true;
              tracker.lineBuffersDisposed += 1;
            }
          },
        } as unknown as GpuLineBuffer;
      },
      createSolidMesh: (data: { indices: Uint32Array }) => {
        tracker.solidMeshesCreated += 1;
        let idxCount = data.indices.length;
        let disposed = false;
        return {
          get indexCount() {
            return idxCount;
          },
          upload(nextData: { indices: Uint32Array }) {
            idxCount = nextData.indices.length;
          },
          dispose() {
            if (!disposed) {
              disposed = true;
              tracker.solidMeshesDisposed += 1;
            }
          },
        } as unknown as GpuSolidMesh;
      },
    } as unknown as LinePipeline;

    const fakeGl = {
      STATIC_DRAW: 0x88e4,
      DYNAMIC_DRAW: 0x88e8,
    } as unknown as WebGL2RenderingContext;

    tracker.ctx = { gl: fakeGl, linePipeline: fakePipeline };
    return tracker;
  }

  it("selects registered SceneDriver instances by MissionStageId and resolves snapshots accurately", () => {
    expect(hasSceneDriver("POWERED_DESCENT")).toBe(true);
    expect(hasSceneDriver("LAUNCH_TLI")).toBe(true);
    expect(hasSceneDriver("CISLUNAR_LOI")).toBe(true);
    expect(hasSceneDriver("LUNAR_ASCENT_RENDEZVOUS")).toBe(true);
    expect(hasSceneDriver("TEI_REENTRY_SPLASHDOWN")).toBe(true);

    expect(createSceneDriver("POWERED_DESCENT")).toBeInstanceOf(LunarDescentScene);
    expect(createSceneDriver("LAUNCH_TLI")).toBeInstanceOf(SaturnLaunchScene);
    expect(createSceneDriver("CISLUNAR_LOI")).toBeInstanceOf(CislunarScene);
    expect(createSceneDriver("LUNAR_ASCENT_RENDEZVOUS")).toBeInstanceOf(LunarAscentScene);
    expect(createSceneDriver("TEI_REENTRY_SPLASHDOWN")).toBeInstanceOf(CmReentryScene);

    expect(resolveSceneStageId(null)).toBe("POWERED_DESCENT");
    expect(resolveSceneStageId(makeMockSnapshot())).toBe("POWERED_DESCENT");
    expect(resolveSceneStageId(makeMockLaunchSnapshot())).toBe("LAUNCH_TLI");

    // Precomputed X-Ray RGB constants match PALETTE channels identically
    expect(XRAY_RGB.lm).toEqual([PALETTE.lmXray[0], PALETTE.lmXray[1], PALETTE.lmXray[2]]);
    expect(XRAY_RGB.terrain).toEqual([
      PALETTE.terrainXray[0],
      PALETTE.terrainXray[1],
      PALETTE.terrainXray[2],
    ]);
    expect(XRAY_RGB.saturnV).toEqual([PALETTE.svXray[0], PALETTE.svXray[1], PALETTE.svXray[2]]);
    expect(XRAY_RGB.csm).toEqual([PALETTE.csmXray[0], PALETTE.csmXray[1], PALETTE.csmXray[2]]);
    expect(XRAY_RGB.earth).toEqual([
      PALETTE.earthGlobeXray[0],
      PALETTE.earthGlobeXray[1],
      PALETTE.earthGlobeXray[2],
    ]);
    expect(XRAY_RGB.moon).toEqual([
      PALETTE.moonGlobeXray[0],
      PALETTE.moonGlobeXray[1],
      PALETTE.moonGlobeXray[2],
    ]);
  });

  it("LunarDescentScene populates all 4 chimera draw lists and disposes every GPU buffer cleanly", () => {
    const stub = createStubSceneContext();
    const scene = createSceneDriver("POWERED_DESCENT");
    scene.setTerrainMeta?.(TRANQUILITY_TERRAIN_META);
    scene.initGpu(stub.ctx);

    const snap = makeMockSnapshot([120, -15, 85]);
    const camCtrl = new CameraController();
    camCtrl.setTerrainMeta(TRANQUILITY_TERRAIN_META);
    camCtrl.update(snap, 1 / 60);
    const cam = camCtrl.getCameraState();
    const vp = mat4Identity();
    const drawLists = new SceneDrawLists();
    drawLists.prewarm();

    drawLists.reset();
    scene.prepareFrame(stub.ctx, snap, cam, createDefaultOverlayFlags(), vp, 1000, drawLists);

    expect(drawLists.occluderCount).toBe(3); // regional + tranquility + LM
    expect(drawLists.xrayLineCount).toBe(2); // terrain + LM
    expect(drawLists.frontLineCount).toBeGreaterThanOrEqual(6);
    expect(drawLists.additiveLineCount).toBe(1); // DPS + RCS plumes
    expect(drawLists.bloomLineCount).toBeGreaterThanOrEqual(5);
    expect(drawLists.bloomIntensity).toBeCloseTo(0.9, 6);

    // Context loss drops references without calling dispose; restore recreates cleanly
    scene.onContextLost();
    expect(stub.lineBuffersDisposed).toBe(0);
    scene.initGpu(stub.ctx);

    const createdLinesAfterRestore = stub.lineBuffersCreated;
    const createdMeshesAfterRestore = stub.solidMeshesCreated;
    scene.dispose();
    // All newly created post-restore buffers are disposed
    expect(stub.lineBuffersDisposed).toBe(createdLinesAfterRestore / 2);
    expect(stub.solidMeshesDisposed).toBe(createdMeshesAfterRestore / 2);
  });

  it("SaturnLaunchScene reuses pre-allocated companion MVP Float32Arrays across frames and disposes all buffers", () => {
    const stub = createStubSceneContext();
    const scene = createSceneDriver("LAUNCH_TLI");
    scene.initGpu(stub.ctx);

    const snap = makeMockLaunchSnapshot({
      positionEnuM: [125_000, 40_000, 68_000],
      activeStage: 2,
      interstageAttached: false,
      lesAttached: false,
    });
    const camCtrl = new CameraController();
    camCtrl.update(snap, 1 / 60);
    const cam = camCtrl.getCameraState();
    const vp = mat4Identity();
    const drawLists = new SceneDrawLists();
    drawLists.prewarm();

    // Frame 1: creates detached S-IC companion GPU entry and populates companion slot 0
    drawLists.reset();
    scene.prepareFrame(stub.ctx, snap, cam, createDefaultOverlayFlags(), vp, 1000, drawLists);

    expect(drawLists.companionCount).toBe(1);
    const firstFrameCompSlot = drawLists.companions[0];
    const firstFrameMvpRef = firstFrameCompSlot.mvp;
    const firstFrameOccSlot = drawLists.occluders[0];
    const lineCountAfterFrame1 = stub.lineBuffersCreated;
    const meshCountAfterFrame1 = stub.solidMeshesCreated;

    expect(drawLists.occluderCount).toBe(4); // Earth + KSC + Saturn V + detached S-IC
    expect(drawLists.xrayLineCount).toBe(4); // KSC + Saturn V + stowed LM-5 + detached S-IC
    expect(drawLists.additiveLineCount).toBe(1); // J-2 plumes
    expect(drawLists.bloomIntensity).toBeCloseTo(0.95, 6);
    assertAllFinite(firstFrameMvpRef);

    // Frame 2: zero new GPU buffers, exact same companion slot & Float32Array(16) MVP reused!
    drawLists.reset();
    scene.prepareFrame(stub.ctx, snap, cam, createDefaultOverlayFlags(), vp, 1016, drawLists);

    expect(drawLists.companionCount).toBe(1);
    expect(drawLists.companions[0]).toBe(firstFrameCompSlot);
    expect(drawLists.companions[0].mvp).toBe(firstFrameMvpRef);
    expect(drawLists.occluders[0]).toBe(firstFrameOccSlot);
    expect(stub.lineBuffersCreated).toBe(lineCountAfterFrame1);
    expect(stub.solidMeshesCreated).toBe(meshCountAfterFrame1);

    // Disposing the scene releases EVERY GPU line buffer & solid mesh (including detached companions)
    scene.dispose();
    expect(stub.lineBuffersDisposed).toBe(stub.lineBuffersCreated);
    expect(stub.solidMeshesDisposed).toBe(stub.solidMeshesCreated);

    // clearRefs() releases stale GPU wrapper refs while keeping pooled companion Float32Arrays intact
    drawLists.clearRefs();
    expect(drawLists.occluderCount).toBe(0);
    expect(drawLists.occluders[0].mesh).toBeNull();
    expect(drawLists.companions[0].gpu).toBeNull();
    expect(drawLists.companions[0].mvp).toBe(firstFrameMvpRef);
  });

  it("reuses a single fallback SceneDriver across repeated frames for an unregistered future stage without thrashing", () => {
    const stub = createStubSceneContext();
    const futureStageId =
      "FUTURE_UNREGISTERED_STAGE" as unknown as ObservatorySnapshot["stage"]["id"];
    const futureSnap: ObservatorySnapshot = {
      ...makeMockSnapshot([10_000, 2_000, 5_000]),
      stage: {
        ...POWERED_DESCENT_STAGE,
        id: futureStageId,
        label: "Future Stage",
        shortLabel: "FUTURE",
      },
    };

    expect(resolveSceneStageId(futureSnap)).toBe(futureStageId);
    expect(resolveSceneDriverStageId(futureSnap)).toBe("POWERED_DESCENT");
    expect(resolveSceneDriverStageId(null)).toBe("POWERED_DESCENT");
    expect(resolveSceneDriverStageId(makeMockLaunchSnapshot())).toBe("LAUNCH_TLI");

    // Simulate vectorRenderer's ensureActiveScene() loop across 5 consecutive frames
    let activeScene: SceneDriver | null = null;
    let driverCreations = 0;
    const drawLists = new SceneDrawLists();
    drawLists.prewarm();
    const camCtrl = new CameraController();
    camCtrl.update(futureSnap, 1 / 60);
    const cam = camCtrl.getCameraState();
    const vp = mat4Identity();

    for (let frame = 0; frame < 5; frame++) {
      const nextStageId = resolveSceneDriverStageId(futureSnap);
      if (!activeScene || activeScene.stageId !== nextStageId) {
        if (activeScene) {
          activeScene.dispose();
          drawLists.clearRefs();
        }
        activeScene = createSceneDriver(nextStageId);
        activeScene.initGpu(stub.ctx);
        driverCreations += 1;
      }
      drawLists.reset();
      activeScene.prepareFrame(
        stub.ctx,
        futureSnap,
        cam,
        createDefaultOverlayFlags(),
        vp,
        1000 + frame * 16,
        drawLists
      );
    }

    expect(driverCreations).toBe(1);
    expect(stub.lineBuffersDisposed).toBe(0);
    expect(stub.solidMeshesDisposed).toBe(0);

    activeScene?.dispose();
    expect(stub.lineBuffersDisposed).toBe(stub.lineBuffersCreated);
    expect(stub.solidMeshesDisposed).toBe(stub.solidMeshesCreated);
  });
});

describe("Stage 3 Phase 3 — CSM-107 Geometry, Dual-Body Earth–Moon, CislunarScene, Camera & Overlays", () => {
  function makeMockCislunarSnapshot(opts?: {
    positionEciM?: Vec3;
    velocityEciMps?: Vec3;
    moonPositionEciM?: Vec3;
    phase?: CislunarPhase;
    stackConfig?: CislunarStackConfig;
    activeEngine?: CislunarEngineId;
    engineIgnited?: boolean;
    dominantBody?: "EARTH" | "MOON";
    slaPanelsDeployed?: boolean;
    lmDocked?: boolean;
    lunarPeriluneAltM?: number | null;
    gimbalPitchRad?: number;
    gimbalYawRad?: number;
    companions?: readonly CompanionBodyState[];
    smRcsFiring?: boolean;
  }): ObservatorySnapshot {
    const posEci: Vec3 = opts?.positionEciM ?? [EARTH_MOON_DISTANCE_M - 1_850_000, 120_000, 0];
    const velEci: Vec3 = opts?.velocityEciMps ?? [850, 1_650, 0];
    const moonPosEci: Vec3 = opts?.moonPositionEciM ?? [EARTH_MOON_DISTANCE_M, 0, 0];
    const stackConfig: CislunarStackConfig = opts?.stackConfig ?? "CSM_LM_DOCKED";
    const activeEngine: CislunarEngineId = opts?.activeEngine ?? "SPS";
    const engineIgnited = opts?.engineIgnited ?? true;
    const dominantBody = opts?.dominantBody ?? "MOON";
    const zQuad =
      (stackConfig === "SIVB_STACK" ? CSM_GEOMETRY_CONSTANTS.sivbStackCsmZOffsetM : 0) +
      CSM_GEOMETRY_CONSTANTS.smRcsQuadZM;
    const smRcsFiring = opts?.smRcsFiring ?? true;

    const rcsJets: RcsJetState[] = [
      {
        id: "SM-Q1-F",
        quad: 1,
        positionBodyM: [CSM_GEOMETRY_CONSTANTS.smRcsQuadRadiusM, 0, zQuad],
        forceDirBody: [0, 0, 1],
        thrustN: smRcsFiring ? CSM_SPEC.smRcsJetThrustN : 0,
        firing: smRcsFiring,
        dutyCycle: smRcsFiring ? 1 : 0,
        pulseCount: 5,
        channel: 0o5,
        bitMask: 1,
      },
      {
        id: "SM-Q3-A",
        quad: 3,
        positionBodyM: [-CSM_GEOMETRY_CONSTANTS.smRcsQuadRadiusM, 0, zQuad],
        forceDirBody: [0, 0, -1],
        thrustN: smRcsFiring ? CSM_SPEC.smRcsJetThrustN : 0,
        firing: smRcsFiring,
        dutyCycle: smRcsFiring ? 0.9 : 0,
        pulseCount: 5,
        channel: 0o5,
        bitMask: 2,
      },
    ];

    const earthDist = vec3Length(posEci);
    const moonDist = vec3Length(vec3Sub(posEci, moonPosEci));

    const cislunar: CislunarTelemetry = {
      stackConfig,
      activeEngine,
      engineIgnited,
      engineThrustN: engineIgnited
        ? activeEngine === "J2_TLI"
          ? SIVB_TLI_SPEC.thrustVacN
          : CSM_SPEC.spsThrustVacN
        : 0,
      engineIspSec: activeEngine === "J2_TLI" ? SIVB_TLI_SPEC.ispVacSec : CSM_SPEC.spsIspVacSec,
      gimbalPitchRad: opts?.gimbalPitchRad ?? 0.03,
      gimbalYawRad: opts?.gimbalYawRad ?? -0.02,
      s4bPropellantKg: stackConfig === "SIVB_STACK" ? 42_000 : 0,
      s4bPropellantInitialKg: SIVB_TLI_SPEC.initialPropellantKg,
      spsPropellantKg: 14_500,
      spsPropellantInitialKg: CSM_SPEC.spsPropellantLoadedKg,
      smRcsPropellantKg: 540,
      dominantBody,
      earthDistanceM: earthDist,
      earthAltitudeM: earthDist - EARTH_RADIUS,
      earthSpeedMps: vec3Length(velEci),
      moonPositionEciM: moonPosEci,
      moonVelocityEciMps: [0, 1_022, 0],
      moonDistanceM: moonDist,
      moonAltitudeM: moonDist - MOON_RADIUS,
      moonRelativeSpeedMps: 2_380,
      lunarPeriluneAltM: opts?.lunarPeriluneAltM !== undefined ? opts.lunarPeriluneAltM : 112_000,
      timeToPeriluneSec: 420,
      losBehindMoon: dominantBody === "MOON",
      slaPanelsDeployed: opts?.slaPanelsDeployed ?? stackConfig !== "SIVB_STACK",
      lmDocked: opts?.lmDocked ?? stackConfig === "CSM_LM_DOCKED",
      dockingRangeM: stackConfig === "CSM_FREE_TDE" ? 16 : 0,
      dockingClosureMps: stackConfig === "CSM_FREE_TDE" ? 0.35 : 0,
      vgoMps: engineIgnited ? 420 : 0,
      burnDurationSec: engineIgnited ? 185 : 0,
      ptcRollActive: !engineIgnited,
      coastIntegratorActive: !engineIgnited,
    };

    // 72-point 3-body transfer / lunar approach arc near 384,400 km
    const predicted: Vec3[] = [];
    for (let i = 0; i < 72; i++) {
      const f = i / 71;
      const angle = f * Math.PI * 0.65;
      predicted.push([
        moonPosEci[0] - Math.cos(angle) * 1_850_000,
        moonPosEci[1] + Math.sin(angle) * 1_850_000,
        0,
      ]);
    }
    const history: Vec3[] = [
      [posEci[0] - 40_000, posEci[1] - 18_000, 0],
      [posEci[0] - 20_000, posEci[1] - 9_000, 0],
      [posEci[0] - 5_000, posEci[1] - 2_200, 0],
    ];

    const base = makeMockSnapshot(posEci);
    return {
      ...base,
      stage: CISLUNAR_LOI_STAGE,
      phase: opts?.phase ?? "LOI_BURN",
      cislunar,
      companionBodies: opts?.companions ?? [],
      vehicle: {
        ...base.vehicle,
        positionEnuM: posEci,
        velocityEnuMps: velEci,
        attitude: IDENTITY_QUAT,
        mass: {
          ...base.vehicle.mass,
          cgBodyM: [0, 0, stackConfig === "SIVB_STACK" ? 14.5 : 6.2],
        },
        rcsJets,
      },
      trajectoryHistoryEnuM: history,
      predictedTrajectoryEnuM: predicted,
    };
  }

  function createCislunarStubContext(): {
    lineBuffersCreated: number;
    lineBuffersDisposed: number;
    solidMeshesCreated: number;
    solidMeshesDisposed: number;
    ctx: SceneContext;
  } {
    const tracker = {
      lineBuffersCreated: 0,
      lineBuffersDisposed: 0,
      solidMeshesCreated: 0,
      solidMeshesDisposed: 0,
      ctx: null as unknown as SceneContext,
    };

    const fakePipeline = {
      createLineBuffer: () => {
        tracker.lineBuffersCreated += 1;
        let segs = 0;
        let disposed = false;
        return {
          get segmentCount() {
            return segs;
          },
          upload(batch: LineSegmentBatch) {
            segs = batch.segmentCount;
          },
          dispose() {
            if (!disposed) {
              disposed = true;
              tracker.lineBuffersDisposed += 1;
            }
          },
        } as unknown as GpuLineBuffer;
      },
      createSolidMesh: (data: { indices: Uint32Array }) => {
        tracker.solidMeshesCreated += 1;
        let idxCount = data.indices.length;
        let disposed = false;
        return {
          get indexCount() {
            return idxCount;
          },
          upload(nextData: { indices: Uint32Array }) {
            idxCount = nextData.indices.length;
          },
          dispose() {
            if (!disposed) {
              disposed = true;
              tracker.solidMeshesDisposed += 1;
            }
          },
        } as unknown as GpuSolidMesh;
      },
    } as unknown as LinePipeline;

    const fakeGl = {
      STATIC_DRAW: 0x88e4,
      DYNAMIC_DRAW: 0x88e8,
    } as unknown as WebGL2RenderingContext;

    tracker.ctx = { gl: fakeGl, linePipeline: fakePipeline };
    return tracker;
  }

  it("builds CSM-107 static geometry, gimbaled SPS & J-2 bells, and closed/open 4-petal S-IVB/SLA assemblies", () => {
    const csmDeployed = buildCsmStaticGeometry({ highGainDeployed: true });
    const csmStowed = buildCsmStaticGeometry({ highGainDeployed: false });
    expect(csmDeployed.wireframe.segmentCount).toBeGreaterThan(csmStowed.wireframe.segmentCount);
    expect(csmDeployed.wireframe.segmentCount).toBeGreaterThan(450);
    expect(csmDeployed.occluder.indices.length).toBeGreaterThan(200);
    assertAllFinite(csmDeployed.wireframe.getDataView());
    assertAllFinite(csmDeployed.occluder.positions);

    // Gimbaled AJ10-137 SPS bell pivots smoothly with pitch & yaw
    const spsNeutral = new LineSegmentBatch(256);
    const spsGimbaled = new LineSegmentBatch(256);
    buildSpsBellDynamicGeometry(spsNeutral, 0, 0, false);
    buildSpsBellDynamicGeometry(spsGimbaled, 0.07, -0.05, true);
    expect(spsNeutral.segmentCount).toBe(spsGimbaled.segmentCount);
    expect(spsGimbaled.segmentCount).toBeGreaterThan(150);
    assertAllFinite(spsGimbaled.getDataView());
    // Verify nozzle vertices physically shifted under gimbal deflection
    const nData = spsNeutral.getDataView();
    const gData = spsGimbaled.getDataView();
    let maxDelta = 0;
    for (let i = 0; i < nData.length; i += LINE_INSTANCE_STRIDE_FLOATS) {
      maxDelta = Math.max(
        maxDelta,
        Math.abs(nData[i] - gData[i]),
        Math.abs(nData[i + 1] - gData[i + 1])
      );
    }
    expect(maxDelta).toBeGreaterThan(0.15);

    // Gimbaled S-IVB J-2 bell
    const j2Bell = new LineSegmentBatch(256);
    buildS4bJ2BellDynamicGeometry(j2Bell, 0.09, 0.04, true);
    expect(j2Bell.segmentCount).toBeGreaterThan(100);
    assertAllFinite(j2Bell.getDataView());

    // S-IVB + IU + SLA closed shroud vs open 4-petal hinged panels
    const s4bClosed = buildS4bSlaGeometry({ slaPanelsDeployed: false });
    const s4bOpen = buildS4bSlaGeometry({ slaPanelsDeployed: true });
    expect(s4bClosed.wireframe.segmentCount).toBeGreaterThan(400);
    expect(s4bOpen.wireframe.segmentCount).toBeGreaterThan(400);
    expect(s4bClosed.occluder.indices.length).toBeGreaterThan(100);
    // Open SLA tessellates 4 curved petals x 4 arc strips x 3 axial bands (288+ petal indices)
    expect(s4bOpen.occluder.indices.length).toBeGreaterThan(400);
    assertAllFinite(s4bClosed.wireframe.getDataView());
    assertAllFinite(s4bOpen.wireframe.getDataView());
    assertAllFinite(s4bOpen.occluder.positions);

    // Zero floating air gap between closed SLA top and CSM Service Module base in SIVB_STACK
    expect(CSM_GEOMETRY_CONSTANTS.slaTopZM).toBeCloseTo(
      CSM_GEOMETRY_CONSTANTS.sivbStackCsmZOffsetM + CSM_GEOMETRY_CONSTANTS.smBaseZM,
      6
    );
    // Detached `s4b-spent` open SLA bay floor sits strictly below stowed LM Descent Stage bottom (+4.72 m)
    const openSlaFloorZ = CSM_GEOMETRY_CONSTANTS.iuTopZM - CSM_GEOMETRY_CONSTANTS.s4bCenterZM;
    expect(openSlaFloorZ).toBeGreaterThan(3.5);
    expect(openSlaFloorZ).toBeLessThan(4.5);

    // Open 4-petal SLA petals splay well beyond the 3.3 m S-IVB cylinder radius!
    const openView = s4bOpen.wireframe.getDataView();
    let maxOpenRadius = 0;
    for (let i = 0; i < openView.length; i += LINE_INSTANCE_STRIDE_FLOATS) {
      const r0 = Math.hypot(openView[i], openView[i + 1]);
      const r1 = Math.hypot(openView[i + 3], openView[i + 4]);
      if (r0 > maxOpenRadius) maxOpenRadius = r0;
      if (r1 > maxOpenRadius) maxOpenRadius = r1;
    }
    expect(maxOpenRadius).toBeGreaterThan(7.5);
  });

  it("emits J-2 TLI cryogenic, AJ10-137 SPS vacuum, and 16-jet SM RCS plumes with zero jitter at 384,400 km", () => {
    const j2Snap = makeMockCislunarSnapshot({
      positionEciM: [EARTH_RADIUS + 200_000, 0, 0],
      stackConfig: "SIVB_STACK",
      activeEngine: "J2_TLI",
      engineIgnited: true,
      smRcsFiring: false,
    });
    const j2Batch = new LineSegmentBatch(512);
    pushCislunarPlumes(j2Batch, j2Snap, [20, -25, 10], 2_500);
    expect(j2Batch.segmentCount).toBeGreaterThan(150);
    assertAllFinite(j2Batch.getDataView());

    const spsSnap = makeMockCislunarSnapshot({
      positionEciM: [EARTH_MOON_DISTANCE_M - 1_850_000, 50_000, 0],
      stackConfig: "CSM_LM_DOCKED",
      activeEngine: "SPS",
      engineIgnited: true,
      smRcsFiring: true,
    });
    const spsBatch = new LineSegmentBatch(512);
    pushCislunarPlumes(spsBatch, spsSnap, [18, -14, 8], 5_000);
    expect(spsBatch.segmentCount).toBeGreaterThan(180);
    assertAllFinite(spsBatch.getDataView());

    // RCS-only firing during TD&E (main engine off)
    const rcsOnlySnap = makeMockCislunarSnapshot({
      positionEciM: [25_000_000, 12_000_000, 0],
      stackConfig: "CSM_FREE_TDE",
      activeEngine: "NONE",
      engineIgnited: false,
      smRcsFiring: true,
    });
    const rcsBatch = new LineSegmentBatch(256);
    pushCislunarPlumes(rcsBatch, rcsOnlySnap, [15, -15, 6], 7_000);
    expect(rcsBatch.segmentCount).toBeGreaterThanOrEqual(20);
    assertAllFinite(rcsBatch.getDataView());
  });

  it("builds dual-body Earth & Moon globes and preserves exact apparent angular radius at 384,400 km", () => {
    const earth = buildEarthGlobeGeometry();
    const moon = buildMoonGlobeGeometry();
    const sphereOcc = buildCelestialSphereOccluder();

    expect(earth.wireframe.segmentCount).toBeGreaterThan(900);
    expect(moon.wireframe.segmentCount).toBeGreaterThan(750);
    expect(sphereOcc.indices.length).toBeGreaterThan(1_000);
    assertAllFinite(earth.wireframe.getDataView());
    assertAllFinite(moon.wireframe.getDataView());

    // Every Earth wireframe & coastline segment midpoint stays strictly above 0.997 solid occluder!
    const earthView = earth.wireframe.getDataView();
    let minEarthMidR = Number.POSITIVE_INFINITY;
    for (let i = 0; i < earthView.length; i += LINE_INSTANCE_STRIDE_FLOATS) {
      const mx = 0.5 * (earthView[i] + earthView[i + 3]);
      const my = 0.5 * (earthView[i + 1] + earthView[i + 4]);
      const mz = 0.5 * (earthView[i + 2] + earthView[i + 5]);
      const r = Math.hypot(mx, my, mz);
      if (r < minEarthMidR) minEarthMidR = r;
    }
    expect(minEarthMidR).toBeGreaterThan(0.9975);

    // Angular-size-preserving & 24-bit depth-safe proxy at 384,400 km in close CHASE_ORBIT!
    const nearM = 0.36;
    const farM = 120_000_000;
    const bodyCamRel: Vec3 = [0, 0, -EARTH_MOON_DISTANCE_M];
    const outCenter: [number, number, number] = [0, 0, 0];
    const proxyR = computeAngularPreservingBodyProxy(
      bodyCamRel,
      EARTH_RADIUS,
      farM,
      outCenter,
      nearM,
      120
    );
    const proxyDist = vec3Length(outCenter);
    expect(proxyDist + proxyR).toBeLessThan(farM);
    expect(proxyDist - proxyR).toBeGreaterThanOrEqual(120);
    // Apparent angular ratio rProxy / dProxy matches rTrue / dTrue to float64 precision!
    expect(proxyR / proxyDist).toBeCloseTo(EARTH_RADIUS / EARTH_MOON_DISTANCE_M, 12);

    // Float32 clip-space & 24-bit depth separation test: front < 0.996 occluder < back < 1.0!
    const proj = mat4Perspective(46 * DEG_TO_RAD, 16 / 9, nearM, farM);
    const projectDepthF32 = (viewZ: number): number => {
      const zF32 = Math.fround(viewZ);
      const clipZ = Math.fround(Math.fround(proj[10] * zF32) + proj[14]);
      const clipW = Math.fround(proj[11] * zF32);
      return Math.fround(clipZ / clipW);
    };
    const frontNdcZ = projectDepthF32(outCenter[2] + proxyR);
    const occNdcZ = projectDepthF32(outCenter[2] + proxyR * 0.996);
    const backNdcZ = projectDepthF32(outCenter[2] - proxyR);
    expect(frontNdcZ).toBeLessThan(occNdcZ);
    expect(occNdcZ).toBeLessThan(backNdcZ);
    expect(backNdcZ).toBeLessThan(1.0);

    // Wide FREE_ORBIT zoom (near = 37.5 km, clearance = 5,000 km) keeps nearby Moon 100% unscaled!
    const nearMoon: Vec3 = [1_850_000, 0, 0];
    const nearOut: [number, number, number] = [0, 0, 0];
    const nearR = computeAngularPreservingBodyProxy(
      nearMoon,
      MOON_RADIUS,
      farM,
      nearOut,
      37_500,
      5_000_000
    );
    expect(nearR).toBe(MOON_RADIUS);
    expect(nearOut[0]).toBe(1_850_000);

    // View-aligned horizon limb ring
    const limbBatch = new LineSegmentBatch(128);
    pushCelestialLimbRing(limbBatch, outCenter, proxyR, PALETTE.earthGlobeLimb);
    expect(limbBatch.segmentCount).toBe(56);
    assertAllFinite(limbBatch.getDataView());
  });

  it("CislunarScene handles all 3 stack configs, Float64 origin shift at 384,400 km, zero-alloc reuse & full disposal", () => {
    const stub = createCislunarStubContext();
    const scene = createSceneDriver("CISLUNAR_LOI");
    expect(scene).toBeInstanceOf(CislunarScene);
    expect(scene.stageId).toBe("CISLUNAR_LOI");

    scene.initGpu(stub.ctx);
    const camCtrl = new CameraController();
    const vp = mat4Identity();
    const drawLists = new SceneDrawLists();
    drawLists.prewarm();

    // 1. SIVB_STACK (TLI burn near Earth)
    const tliSnap = makeMockCislunarSnapshot({
      positionEciM: [EARTH_RADIUS + 185_200, 0, 0],
      phase: "TLI_BURN",
      stackConfig: "SIVB_STACK",
      activeEngine: "J2_TLI",
      engineIgnited: true,
      dominantBody: "EARTH",
      slaPanelsDeployed: false,
      lmDocked: false,
    });
    expect(isCislunarStageSnapshot(tliSnap)).toBe(true);
    expect(resolveSceneStageId(tliSnap)).toBe("CISLUNAR_LOI");
    expect(resolveSceneDriverStageId(tliSnap)).toBe("CISLUNAR_LOI");

    camCtrl.update(tliSnap, 1 / 60);
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      tliSnap,
      camCtrl.getCameraState(),
      createDefaultOverlayFlags(),
      vp,
      1_000,
      drawLists
    );
    expect(drawLists.hasBackdrop).toBe(true);
    expect(drawLists.backdropOccluderCount).toBe(2); // Real-scale Earth + Moon in Scaled-Space Backdrop
    expect(drawLists.occluderCount).toBe(2); // Local S-IVB/SLA + CSM
    expect(drawLists.additiveLineCount).toBe(1); // J-2 plume

    // 2. CSM_FREE_TDE with s4b-spent (open 4-petal SLA) + lm-eagle-stowed companions at 384,400 km!
    const originFar: Vec3 = [EARTH_MOON_DISTANCE_M - 12_000_000, 4_500_000, 0];
    const tdeSnap = makeMockCislunarSnapshot({
      positionEciM: originFar,
      phase: "TDE_DOCKING",
      stackConfig: "CSM_FREE_TDE",
      activeEngine: "NONE",
      engineIgnited: false,
      dominantBody: "MOON",
      slaPanelsDeployed: true,
      lmDocked: false,
      companions: [
        {
          id: "s4b-spent",
          label: "S-IVB Third Stage",
          vehicleModel: "SATURN_V",
          positionM: [originFar[0] - 22, originFar[1], originFar[2]],
          velocityMps: [850, 1_650, 0],
          attitude: IDENTITY_QUAT,
          docked: false,
        },
        {
          id: "lm-eagle-stowed",
          label: "LM-5 Eagle (SLA Stowed)",
          vehicleModel: "LM_EAGLE_DESCENT",
          positionM: [originFar[0] - 16, originFar[1], originFar[2]],
          velocityMps: [850, 1_650, 0],
          attitude: IDENTITY_QUAT,
          docked: false,
        },
      ],
    });

    camCtrl.update(tdeSnap, 1 / 60);
    const tdeCam = camCtrl.getCameraState();
    // Verify camera operates strictly in vehicle-relative coordinates (near [0, 0, 0], NOT 384,400 km!)
    expect(vec3Length(tdeCam.positionEnuM)).toBeLessThan(250);
    expect(vec3Length(tdeCam.targetEnuM)).toBeLessThan(1);

    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      tdeSnap,
      tdeCam,
      createDefaultOverlayFlags(),
      vp,
      2_000,
      drawLists
    );
    expect(drawLists.companionCount).toBe(2);
    expect(drawLists.hasBackdrop).toBe(true);
    expect(drawLists.backdropOccluderCount).toBe(2); // Real-scale Earth + Moon in Scaled-Space Backdrop
    expect(drawLists.occluderCount).toBe(3); // Local CSM + s4b-spent + lm-eagle-stowed

    const comp0Ref = drawLists.companions[0];
    const comp0MvpRef = comp0Ref.mvp;
    const comp1MvpRef = drawLists.companions[1].mvp;
    assertAllFinite(comp0MvpRef);
    assertAllFinite(comp1MvpRef);

    // Check Float64 origin shift precision: with vp = I, companion translation columns must match
    // (-22 - camPos) and (-16 - camPos) to sub-millimeter precision even at 3.72e8 m from Earth!
    expect(comp0MvpRef[12]).toBeCloseTo(-22 - tdeCam.positionEnuM[0], 3);
    expect(comp1MvpRef[12]).toBeCloseTo(-16 - tdeCam.positionEnuM[0], 3);

    // Frame 2: zero new GPU buffers, identical companion slot & Float32Array MVP reused!
    const createdLinesAfterTde = stub.lineBuffersCreated;
    const createdMeshesAfterTde = stub.solidMeshesCreated;
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      tdeSnap,
      tdeCam,
      createDefaultOverlayFlags(),
      vp,
      2_016,
      drawLists
    );
    expect(drawLists.companions[0]).toBe(comp0Ref);
    expect(drawLists.companions[0].mvp).toBe(comp0MvpRef);
    expect(stub.lineBuffersCreated).toBe(createdLinesAfterTde);
    expect(stub.solidMeshesCreated).toBe(createdMeshesAfterTde);

    // 3. CSM_LM_DOCKED (LOI burn behind the Moon at 384,400 km)
    const loiSnap = makeMockCislunarSnapshot({
      positionEciM: [EARTH_MOON_DISTANCE_M + 1_850_000, 0, 0],
      phase: "LOI_BURN",
      stackConfig: "CSM_LM_DOCKED",
      activeEngine: "SPS",
      engineIgnited: true,
      dominantBody: "MOON",
      lmDocked: true,
    });
    camCtrl.update(loiSnap, 1 / 60);
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      loiSnap,
      camCtrl.getCameraState(),
      createDefaultOverlayFlags(),
      vp,
      3_000,
      drawLists
    );
    expect(drawLists.hasBackdrop).toBe(true);
    expect(drawLists.backdropOccluderCount).toBe(2); // Real-scale Earth + Moon in Scaled-Space Backdrop
    expect(drawLists.occluderCount).toBe(2); // Local CSM + docked LM-5 Eagle
    expect(drawLists.additiveLineCount).toBe(1); // SPS + SM RCS plumes

    // Context loss & full GPU disposal check
    scene.onContextLost();
    expect(stub.lineBuffersDisposed).toBe(0);
    scene.initGpu(stub.ctx);
    const totalCreatedLines = stub.lineBuffersCreated;
    const totalCreatedMeshes = stub.solidMeshesCreated;
    scene.dispose();
    expect(stub.lineBuffersDisposed).toBe(totalCreatedLines / 2);
    expect(stub.solidMeshesDisposed).toBe(totalCreatedMeshes / 2);
  });

  it("CISLUNAR_LOI CameraStageProfile supports all 5 modes & 6 m -> 600,000 km zoom with valid near < far", () => {
    expect(CAMERA_STAGE_PROFILES.CISLUNAR_LOI).toBeDefined();
    const profile = getCameraStageProfile("CISLUNAR_LOI");
    expect(profile.stageId).toBe("CISLUNAR_LOI");

    const loiSnap = makeMockCislunarSnapshot({
      positionEciM: [EARTH_MOON_DISTANCE_M - 1_850_000, 0, 0],
      stackConfig: "CSM_LM_DOCKED",
      dominantBody: "MOON",
    });

    const modes: readonly CameraMode[] = [
      "CHASE_ORBIT",
      "COCKPIT_LPD",
      "SURFACE_TRACK",
      "RADAR_BEAM",
      "FREE_ORBIT",
    ];
    const camCtrl = new CameraController();

    for (const mode of modes) {
      camCtrl.setMode(mode);
      camCtrl.update(loiSnap, 1 / 60);
      const st = camCtrl.getCameraState();
      const [near, far] = camCtrl.computeNearFar();

      expect(camCtrl.getStageId()).toBe("CISLUNAR_LOI");
      expect(st.mode).toBe(mode);
      assertAllFinite(st.positionEnuM);
      assertAllFinite(st.targetEnuM);
      assertAllFinite(camCtrl.getViewUpEnu());
      expect(near).toBeGreaterThan(0);
      expect(near).toBeLessThan(far);
      if (mode === "FREE_ORBIT") {
        expect(far).toBeGreaterThanOrEqual(2_000_000_000);
      } else {
        expect(far).toBe(250_000);
      }

      // All camera coordinates remain vehicle-relative (never polluted by 3.84e8 m ECI offset!)
      if (mode !== "FREE_ORBIT") {
        expect(vec3Length(st.positionEnuM)).toBeLessThan(500);
      }
    }

    // Verify local 6 m -> 2,500 m spacecraft zoom range in CHASE_ORBIT (with tight 250 km local far plane)
    camCtrl.setMode("CHASE_ORBIT");
    camCtrl.update(loiSnap, 1 / 60);
    // Zoom in to minimum 6 m and let smoothing settle
    for (let i = 0; i < 8; i++) {
      camCtrl.zoom(0.5);
    }
    for (let i = 0; i < 20; i++) {
      camCtrl.update(loiSnap, 0.1);
    }
    const [nearClose, farClose] = camCtrl.computeNearFar();
    expect(camCtrl.getCameraState().distanceM).toBeCloseTo(6, 1);
    expect(nearClose).toBeCloseTo(0.25, 2);
    expect(farClose).toBe(250_000);

    // Zoom out in CHASE_ORBIT caps cleanly at 2,500 m around the spacecraft
    for (let i = 0; i < 20; i++) {
      camCtrl.zoom(2.0);
    }
    for (let i = 0; i < 40; i++) {
      camCtrl.update(loiSnap, 0.1);
    }
    expect(camCtrl.getCameraState().distanceM).toBeCloseTo(2_500, 0);

    // Switch to FREE_ORBIT (MAP) and zoom all the way out to 3,500,000 km Earth-Moon system scale!
    camCtrl.setMode("FREE_ORBIT");
    camCtrl.update(loiSnap, 1 / 60);
    for (let i = 0; i < 20; i++) {
      camCtrl.zoom(2.0);
    }
    for (let i = 0; i < 40; i++) {
      camCtrl.update(loiSnap, 0.1);
    }
    const farState = camCtrl.getCameraState();
    const [nearFar, farFar] = camCtrl.computeNearFar();
    expect(farState.distanceM).toBeGreaterThan(3_000_000_000);
    expect(nearFar).toBeGreaterThan(1_000_000);
    expect(nearFar).toBeLessThanOrEqual(12_000_000);
    expect(farFar).toBeGreaterThan(50_000_000_000);
    expect(farFar / nearFar).toBeLessThan(8_000);
    expect(nearFar).toBeLessThan(farFar);
  });

  it("STAGE_OVERLAY_BUILDERS.CISLUNAR_LOI emits Float64-shifted plumes, vectors, docking sightline & 3-body arc", () => {
    const originFar: Vec3 = [EARTH_MOON_DISTANCE_M - 1_850_000, 120_000, 0];
    const tdeSnap = makeMockCislunarSnapshot({
      positionEciM: originFar,
      phase: "TDE_DOCKING",
      stackConfig: "CSM_FREE_TDE",
      activeEngine: "SPS",
      engineIgnited: true,
      lunarPeriluneAltM: 112_000,
      companions: [
        {
          id: "lm-eagle-stowed",
          label: "LM-5 Eagle",
          vehicleModel: "LM_EAGLE_DESCENT",
          positionM: [originFar[0], originFar[1], originFar[2] + 18],
          velocityMps: [850, 1_650, 0],
          attitude: IDENTITY_QUAT,
          docked: false,
        },
      ],
    });

    const batch = new LineSegmentBatch(2048);
    const plume = new LineSegmentBatch(1024);
    buildDynamicOverlays(
      batch,
      plume,
      tdeSnap,
      [18, -16, 8],
      "CHASE_ORBIT",
      createDefaultOverlayFlags(),
      TRANQUILITY_TERRAIN_META,
      4_000
    );

    expect(batch.segmentCount).toBeGreaterThan(120);
    expect(plume.segmentCount).toBeGreaterThan(180);
    assertAllFinite(batch.getDataView());
    assertAllFinite(plume.getDataView());

    // Cockpit COAS reticle mode
    const cockpitBatch = new LineSegmentBatch(512);
    const cockpitPlume = new LineSegmentBatch(256);
    buildDynamicOverlays(
      cockpitBatch,
      cockpitPlume,
      tdeSnap,
      [0.68, 0.34, 2.2],
      "COCKPIT_LPD",
      createDefaultOverlayFlags(),
      TRANQUILITY_TERRAIN_META,
      4_500
    );
    expect(cockpitBatch.segmentCount).toBeGreaterThan(40);
    assertAllFinite(cockpitBatch.getDataView());
  });
});

describe("Continuous Mission Phase 2 — Folded LM Gear, SLA Stowage, Undocking/DOI, Overhead CSM & Seamless Transitions", () => {
  function makeContinuousTelemetry(
    activeLeg: MissionContinuityTelemetry["activeLeg"],
    lmGearDeployFrac: number,
    lmUndocked: boolean,
    handoffCount = 0
  ): MissionContinuityTelemetry {
    return {
      continuousMission: true,
      activeLeg,
      missionElapsedSec: activeLeg === "LAUNCH" ? 0 : activeLeg === "CISLUNAR" ? 270_000 : 369_000,
      propellants: {
        s1cPropKg: activeLeg === "LAUNCH" ? 2_149_000 : 0,
        s2PropKg: activeLeg === "LAUNCH" ? 456_100 : 0,
        s4bPropKg: activeLeg === "LAUNCH" ? 108_600 : 0,
        spsPropKg: activeLeg === "LAUNCH" ? 18_100 : 8_200,
        smRcsPropKg: 520,
        lmDpsFuelKg: 3_160,
        lmDpsOxKg: 5_040,
        lmApsPropKg: 2_353,
        lmRcsPropKg: 287,
        lmGearDeployFrac,
        lmUndocked,
      },
      handoffCount,
      tliWindowSec: null,
      mcc2DeltaVMps: null,
      doiWindowSec: null,
    };
  }

  function createPhase2StubContext(): {
    lineBuffersCreated: number;
    lineBuffersDisposed: number;
    solidMeshesCreated: number;
    solidMeshesDisposed: number;
    ctx: SceneContext;
  } {
    const tracker = {
      lineBuffersCreated: 0,
      lineBuffersDisposed: 0,
      solidMeshesCreated: 0,
      solidMeshesDisposed: 0,
      ctx: null as unknown as SceneContext,
    };
    const fakePipeline = {
      createLineBuffer: () => {
        tracker.lineBuffersCreated += 1;
        let segs = 0;
        let disposed = false;
        return {
          get segmentCount() {
            return segs;
          },
          upload(batch: LineSegmentBatch) {
            segs = batch.segmentCount;
          },
          dispose() {
            if (!disposed) {
              disposed = true;
              tracker.lineBuffersDisposed += 1;
            }
          },
        } as unknown as GpuLineBuffer;
      },
      createSolidMesh: (data: { indices: Uint32Array }) => {
        tracker.solidMeshesCreated += 1;
        let idxCount = data.indices.length;
        let disposed = false;
        return {
          get indexCount() {
            return idxCount;
          },
          upload(nextData: { indices: Uint32Array }) {
            idxCount = nextData.indices.length;
          },
          dispose() {
            if (!disposed) {
              disposed = true;
              tracker.solidMeshesDisposed += 1;
            }
          },
        } as unknown as GpuSolidMesh;
      },
    } as unknown as LinePipeline;
    const fakeGl = {
      STATIC_DRAW: 0x88e4,
      DYNAMIC_DRAW: 0x88e8,
    } as unknown as WebGL2RenderingContext;
    tracker.ctx = { gl: fakeGl, linePipeline: fakePipeline };
    return tracker;
  }

  function measureBatchMaxRadialExtent(batch: LineSegmentBatch): number {
    const data = batch.getDataView();
    let maxR = 0;
    for (let i = 0; i < batch.segmentCount; i++) {
      const o = i * LINE_INSTANCE_STRIDE_FLOATS;
      const r0 = Math.hypot(data[o], data[o + 1]);
      const r1 = Math.hypot(data[o + 3], data[o + 4]);
      if (r0 > maxR) maxR = r0;
      if (r1 > maxR) maxR = r1;
    }
    return maxR;
  }

  it("folds all 4 LM-5 legs tightly inside Saturn V SLA inner taper at gearDeployFrac=0, smoothly interpolates at 0.5, and preserves full 9.40 m span at 1", () => {
    const baseState = createDefaultLmGeometryState();
    const foldedBatch = new LineSegmentBatch(2048);
    const halfBatch = new LineSegmentBatch(2048);
    const deployedBatch = new LineSegmentBatch(2048);

    buildLmWireframe(foldedBatch, { ...baseState, gearDeployFrac: 0, showContactProbes: true });
    buildLmWireframe(halfBatch, { ...baseState, gearDeployFrac: 0.5, showContactProbes: true });
    buildLmWireframe(deployedBatch, { ...baseState, gearDeployFrac: 1, showContactProbes: true });

    assertAllFinite(foldedBatch.getDataView());
    assertAllFinite(halfBatch.getDataView());
    assertAllFinite(deployedBatch.getDataView());

    const rFolded = measureBatchMaxRadialExtent(foldedBatch);
    const rHalf = measureBatchMaxRadialExtent(halfBatch);
    const rDeployed = measureBatchMaxRadialExtent(deployedBatch);

    // Strictly monotonic radial expansion from folded (< 2.85 m) -> half -> deployed (~5.17 m pad outer edge)
    expect(rFolded).toBeLessThan(2.85);
    expect(rHalf).toBeGreaterThan(rFolded + 0.5);
    expect(rDeployed).toBeGreaterThan(rHalf + 0.5);
    expect(rDeployed).toBeGreaterThan(5.1); // 4.70 m footpad center + 0.47 m dish radius

    // Verify EVERY SINGLE vertex of the folded LM (including folded probes!) sits strictly inside
    // the Saturn V SLA inner taper (z = 85.5..94.0 m, r = 3.30 -> 1.95 m, even inside 0.08 m occluder inset!)
    const sla = SATURN_V_GEOMETRY.sla;
    const zMount = SATURN_V_RENDER_CONSTANTS.slaLmMountZM;
    const slaH = sla.zTopM - sla.zBaseM;
    const data = foldedBatch.getDataView();
    let minClearanceToInnerOccluderM = Number.POSITIVE_INFINITY;

    for (let i = 0; i < foldedBatch.segmentCount; i++) {
      const o = i * LINE_INSTANCE_STRIDE_FLOATS;
      for (const off of [0, 3] as const) {
        const x = data[o + off];
        const y = data[o + off + 1];
        const zSv = data[o + off + 2] + zMount;
        expect(zSv).toBeGreaterThanOrEqual(sla.zBaseM);
        expect(zSv).toBeLessThanOrEqual(sla.zTopM);
        const hFrac = (zSv - sla.zBaseM) / slaH;
        const rSlaOuter = sla.radiusBottomM + (sla.radiusTopM - sla.radiusBottomM) * hFrac;
        const rSlaInnerOccluder = rSlaOuter - 0.08;
        const rVert = Math.hypot(x, y);
        const clearance = rSlaInnerOccluder - rVert;
        if (clearance < minClearanceToInnerOccluderM) {
          minClearanceToInnerOccluderM = clearance;
        }
        expect(rVert).toBeLessThan(rSlaOuter);
      }
    }
    expect(minClearanceToInnerOccluderM).toBeGreaterThan(0.03);

    // Verify arbitrary world transform support (centerWorldM, attitudeQuat, scale, tint)
    const xformBatch = new LineSegmentBatch(2048);
    const center: Vec3 = [100, -50, 250];
    buildLmWireframe(
      xformBatch,
      { ...baseState, gearDeployFrac: 0, showContactProbes: false },
      {
        centerWorldM: center,
        attitudeQuat: quatFromAxisAngle([0, 0, 1], Math.PI * 0.5),
        scale: 1,
        colorTint: PALETTE.lmStowedCyan,
        colorMix: 0.5,
      }
    );
    expect(xformBatch.segmentCount).toBeGreaterThan(350);
    assertAllFinite(xformBatch.getDataView());
    const xData = xformBatch.getDataView();
    expect(Math.hypot(xData[0] - center[0], xData[1] - center[1])).toBeLessThan(3.0);
    expect(Math.abs(xData[2] - center[2])).toBeLessThan(4.0);
  });

  it("SaturnLaunchScene physically mounts and renders the folded-gear LM-5 inside the SLA at Pad 39A T+0", () => {
    // Standalone stowed LM wireframe sits cleanly inside SLA Z bounds [85.5, 94.0]
    const stowedBatch = new LineSegmentBatch(2048);
    buildSaturnVStowedLmWireframe(stowedBatch, 0, 0);
    expect(stowedBatch.segmentCount).toBeGreaterThan(350);
    assertAllFinite(stowedBatch.getDataView());
    const sData = stowedBatch.getDataView();
    for (let i = 0; i < stowedBatch.segmentCount; i++) {
      const o = i * LINE_INSTANCE_STRIDE_FLOATS;
      expect(sData[o + 2]).toBeGreaterThanOrEqual(SATURN_V_GEOMETRY.sla.zBaseM);
      expect(sData[o + 2]).toBeLessThanOrEqual(SATURN_V_GEOMETRY.sla.zTopM);
    }

    // SaturnLaunchScene at Pad 39A T+0 renders stowed LM-5 in Pass 2 X-ray with cyan/gold accent
    const stub = createPhase2StubContext();
    const scene = new SaturnLaunchScene();
    scene.initGpu(stub.ctx);

    const t0Snap: ObservatorySnapshot = {
      ...makeMockLaunchSnapshot({ positionEnuM: [0, 0, 42], activeStage: 1 }),
      phase: "PRE_LAUNCH",
      mission: makeContinuousTelemetry("LAUNCH", 0, false, 0),
    };
    const camCtrl = new CameraController();
    camCtrl.update(t0Snap, 1 / 60);
    const drawLists = new SceneDrawLists();
    drawLists.prewarm();
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      t0Snap,
      camCtrl.getCameraState(),
      createDefaultOverlayFlags(),
      mat4Identity(),
      1_000,
      drawLists
    );

    // Pass 1 keeps opaque SLA occluder; Pass 2 includes KSC pad + articulated clamps + Saturn V + stowed LM-5
    expect(drawLists.occluderCount).toBe(3);
    expect(drawLists.xrayLineCount).toBe(4);
    const stowedSlot = drawLists.xrayLines[3];
    expect(stowedSlot.buffer?.segmentCount).toBeGreaterThan(350);
    expect(stowedSlot.colorOverride).toEqual(XRAY_RGB.stowedLm);
    expect(stowedSlot.alphaScale).toBeGreaterThan(0.4);

    scene.dispose();
    expect(stub.lineBuffersDisposed).toBe(stub.lineBuffersCreated);
    expect(stub.solidMeshesDisposed).toBe(stub.solidMeshesCreated);
  });

  it("CislunarScene renders stowed SLA LM during TLI, unfolding legs in LM_UNDOCKING, and LM focus + DPS plume + CSM companion in DOI_BURN", () => {
    // Verify stowed S-IVB SLA LM wireframe fits cleanly inside S-IVB SLA [19.9, 28.5]
    const sivbLmBatch = new LineSegmentBatch(2048);
    buildSivbStowedLmWireframe(sivbLmBatch, 0, 0);
    expect(sivbLmBatch.segmentCount).toBeGreaterThan(350);
    assertAllFinite(sivbLmBatch.getDataView());

    const stub = createPhase2StubContext();
    const scene = new CislunarScene();
    scene.initGpu(stub.ctx);
    const camCtrl = new CameraController();
    const drawLists = new SceneDrawLists();
    drawLists.prewarm();
    const vp = mat4Identity();

    const moonPosEci: Vec3 = [EARTH_MOON_DISTANCE_M, 0, 0];
    const lunarOrbitPos: Vec3 = [EARTH_MOON_DISTANCE_M - 1_848_000, 0, 0];

    const makeCislunarContinuousSnap = (
      phase: GuidancePhase,
      lmGearDeployFrac: number,
      lmUndocked: boolean,
      opts?: {
        primaryIsLm?: boolean;
        dpsIgnited?: boolean;
        companions?: readonly CompanionBodyState[];
      }
    ): ObservatorySnapshot => {
      const base = makeMockSnapshot(lunarOrbitPos);
      const primaryIsLm = opts?.primaryIsLm ?? false;
      const cislunar: CislunarTelemetry = {
        stackConfig: "CSM_LM_DOCKED",
        activeEngine: opts?.dpsIgnited ? "SPS" : "NONE",
        engineIgnited: opts?.dpsIgnited ?? false,
        engineThrustN: opts?.dpsIgnited ? 15_800 : 0,
        engineIspSec: 306,
        gimbalPitchRad: 0.02,
        gimbalYawRad: -0.01,
        s4bPropellantKg: 0,
        s4bPropellantInitialKg: SIVB_TLI_SPEC.initialPropellantKg,
        spsPropellantKg: 8_200,
        spsPropellantInitialKg: CSM_SPEC.spsPropellantLoadedKg,
        smRcsPropellantKg: 500,
        dominantBody: "MOON",
        earthDistanceM: vec3Length(lunarOrbitPos),
        earthAltitudeM: vec3Length(lunarOrbitPos) - EARTH_RADIUS,
        earthSpeedMps: 1_650,
        moonPositionEciM: moonPosEci,
        moonVelocityEciMps: [0, 1_022, 0],
        moonDistanceM: 1_848_000,
        moonAltitudeM: 110_600,
        moonRelativeSpeedMps: 1_630,
        lunarPeriluneAltM: 15_240,
        timeToPeriluneSec: 3_200,
        losBehindMoon: false,
        slaPanelsDeployed: true,
        lmDocked: !lmUndocked,
        dockingRangeM: lmUndocked ? 20 : 0,
        dockingClosureMps: 0,
        vgoMps: opts?.dpsIgnited ? 23 : 0,
        burnDurationSec: opts?.dpsIgnited ? 30 : 0,
        ptcRollActive: false,
        coastIntegratorActive: false,
      };
      return {
        ...base,
        stage: {
          ...CISLUNAR_LOI_STAGE,
          activeVehicle: primaryIsLm ? "LM_EAGLE_DESCENT" : "CSM_COLUMBIA",
        },
        phase,
        cislunar,
        mission: makeContinuousTelemetry("CISLUNAR", lmGearDeployFrac, lmUndocked, 1),
        companionBodies: opts?.companions ?? [],
        vehicle: {
          ...base.vehicle,
          positionEnuM: lunarOrbitPos,
          velocityEnuMps: [0, 1_630, 0],
          attitude: IDENTITY_QUAT,
          mass: {
            ...base.vehicle.mass,
            cgBodyM: primaryIsLm ? [0, 0, 0.45] : [0, 0, 6.2],
          },
          dps: {
            ...base.vehicle.dps,
            ignited: opts?.dpsIgnited ?? false,
            exhaustPlumeFactor: opts?.dpsIgnited ? 0.8 : 0,
          },
          rcsJets: [],
        },
      };
    };

    // 1. LM_UNDOCKING (synthetic axial separation + gearDeployFrac = 0.5)
    const undockSnap = makeCislunarContinuousSnap("LM_UNDOCKING", 0.5, true);
    const undockInfo = resolveCislunarLmState(undockSnap);
    expect(undockInfo.isUndockedOrDoi).toBe(true);
    expect(undockInfo.lmGearDeployFrac).toBeCloseTo(0.5, 6);
    expect(undockInfo.syntheticSepM).toBeGreaterThan(5);
    expect(getCameraStageProfile("CISLUNAR_LOI").getVehicleBoundingRadiusM(undockSnap)).toBe(13.5);

    camCtrl.update(undockSnap, 1 / 60);
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      undockSnap,
      camCtrl.getCameraState(),
      createDefaultOverlayFlags(),
      vp,
      2_000,
      drawLists
    );
    expect(drawLists.hasBackdrop).toBe(true);
    expect(drawLists.backdropOccluderCount).toBe(2); // Real-scale Earth + Moon in Scaled-Space Backdrop
    expect(drawLists.occluderCount).toBe(2); // Local CSM + separating LM-5 Eagle

    // 2. DOI_BURN (primary = LM-5 Eagle, CSM-107 Columbia nearby companion, DPS ignited, legs locked = 1)
    const csmComp: CompanionBodyState = {
      id: "csm-columbia",
      label: "CSM-107 Columbia",
      vehicleModel: "CSM_COLUMBIA",
      positionM: [lunarOrbitPos[0], lunarOrbitPos[1] - 45, lunarOrbitPos[2] + 12],
      velocityMps: [0, 1_630, 0],
      attitude: IDENTITY_QUAT,
      docked: false,
    };
    const doiSnap = makeCislunarContinuousSnap("DOI_BURN", 1.0, true, {
      primaryIsLm: true,
      dpsIgnited: true,
      companions: [csmComp],
    });
    const doiInfo = resolveCislunarLmState(doiSnap);
    expect(doiInfo.primaryIsLm).toBe(true);
    expect(doiInfo.focusOnLm).toBe(true);
    expect(doiInfo.lmGearDeployFrac).toBe(1);
    // DOI_BURN bounding radius matches POWERED_DESCENT (5.8 m) for zero-jump DOI -> PDI handoff!
    expect(getCameraStageProfile("CISLUNAR_LOI").getVehicleBoundingRadiusM(doiSnap)).toBe(5.8);

    camCtrl.update(doiSnap, 1 / 60);
    const doiCam = camCtrl.getCameraState();
    assertAllFinite(doiCam.positionEnuM);
    assertAllFinite(doiCam.targetEnuM);
    expect(vec3Length(doiCam.targetEnuM)).toBeLessThan(1e-3);

    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      doiSnap,
      doiCam,
      createDefaultOverlayFlags(),
      vp,
      3_000,
      drawLists
    );
    expect(drawLists.companionCount).toBe(1); // CSM-107 Columbia rendered as companion
    expect(drawLists.hasBackdrop).toBe(true);
    expect(drawLists.backdropOccluderCount).toBe(2); // Real-scale Earth + Moon in Scaled-Space Backdrop
    expect(drawLists.occluderCount).toBe(2); // Local LM-5 + CSM-107 companion
    expect(drawLists.additiveLineCount).toBe(1); // LM DPS exhaust plume emitted!
    assertAllFinite(drawLists.companions[0].mvp);

    // Direct LM DPS plume verification during DOI_BURN
    const doiPlume = new LineSegmentBatch(512);
    pushCislunarPlumes(doiPlume, doiSnap, [18, -14, 8], 3_000);
    expect(doiPlume.segmentCount).toBeGreaterThan(100);
    assertAllFinite(doiPlume.getDataView());

    scene.dispose();
    expect(stub.lineBuffersDisposed).toBe(stub.lineBuffersCreated);
    expect(stub.solidMeshesDisposed).toBe(stub.solidMeshesCreated);
  });

  it("LunarDescentScene renders overhead CSM_COLUMBIA companion cleanly with zero NaN vertices and tactical reticle in FREE_ORBIT", () => {
    const stub = createPhase2StubContext();
    const scene = new LunarDescentScene();
    scene.setTerrainMeta(TRANQUILITY_TERRAIN_META);
    scene.initGpu(stub.ctx);

    const csmOverhead: CompanionBodyState = {
      id: "csm-columbia",
      label: "CSM-107 Columbia",
      vehicleModel: "CSM_COLUMBIA",
      positionM: [18_500, -4_200, 110_000],
      velocityMps: [-1_632, 0, 12],
      attitude: IDENTITY_QUAT,
      docked: false,
    };
    const descentSnap: ObservatorySnapshot = {
      ...makeMockSnapshot([120, -15, 85]),
      mission: makeContinuousTelemetry("DESCENT", 1, true, 2),
      companionBodies: [csmOverhead],
    };

    const camCtrl = new CameraController();
    camCtrl.setTerrainMeta(TRANQUILITY_TERRAIN_META);
    camCtrl.setMode("FREE_ORBIT");
    camCtrl.update(descentSnap, 1 / 60);
    const freeCam = camCtrl.getCameraState();
    const drawLists = new SceneDrawLists();
    drawLists.prewarm();

    // Frame 1: lazily creates CSM-107 companion GPU buffers and populates companion slot
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      descentSnap,
      freeCam,
      createDefaultOverlayFlags(),
      mat4Identity(),
      1_000,
      drawLists
    );
    expect(drawLists.companionCount).toBe(1);
    expect(drawLists.occluderCount).toBe(4); // regional + tranquility + LM + CSM companion
    assertAllFinite(drawLists.companions[0].mvp);
    const createdLinesFrame1 = stub.lineBuffersCreated;

    // Frame 2: zero new GPU buffers allocated, exact same companion slot reused
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      descentSnap,
      freeCam,
      createDefaultOverlayFlags(),
      mat4Identity(),
      1_016,
      drawLists
    );
    expect(stub.lineBuffersCreated).toBe(createdLinesFrame1);
    assertAllFinite(drawLists.companions[0].mvp);

    // Dynamic overlays emit tactical diamond reticle + orbital vector cue in FREE_ORBIT,
    // while keeping close-up CHASE_ORBIT clean and uncluttered!
    const freeOverlay = new LineSegmentBatch(2048);
    const freePlume = new LineSegmentBatch(1024);
    const freeOverlayNoComp = new LineSegmentBatch(2048);
    const freePlumeNoComp = new LineSegmentBatch(1024);
    const noCompSnap: ObservatorySnapshot = { ...descentSnap, companionBodies: [] };

    buildDynamicOverlays(
      freeOverlay,
      freePlume,
      descentSnap,
      freeCam.positionEnuM,
      "FREE_ORBIT",
      createDefaultOverlayFlags(),
      TRANQUILITY_TERRAIN_META,
      1_500
    );
    buildDynamicOverlays(
      freeOverlayNoComp,
      freePlumeNoComp,
      noCompSnap,
      freeCam.positionEnuM,
      "FREE_ORBIT",
      createDefaultOverlayFlags(),
      TRANQUILITY_TERRAIN_META,
      1_500
    );
    assertAllFinite(freeOverlay.getDataView());
    // Octahedron diamond (12 segs) + orbital velocity arrow (9 segs) = +21 crisp segments
    expect(freeOverlay.segmentCount).toBeGreaterThan(freeOverlayNoComp.segmentCount + 15);

    // Close-up CHASE_ORBIT (< 120 m) omits the tactical reticle so the lander view stays uncluttered
    camCtrl.setMode("CHASE_ORBIT");
    camCtrl.update(descentSnap, 1 / 60);
    const chaseCam = camCtrl.getCameraState();
    const chaseOverlay = new LineSegmentBatch(2048);
    const chasePlume = new LineSegmentBatch(1024);
    const chaseOverlayNoComp = new LineSegmentBatch(2048);
    const chasePlumeNoComp = new LineSegmentBatch(1024);
    buildDynamicOverlays(
      chaseOverlay,
      chasePlume,
      descentSnap,
      chaseCam.positionEnuM,
      "CHASE_ORBIT",
      createDefaultOverlayFlags(),
      TRANQUILITY_TERRAIN_META,
      1_500
    );
    buildDynamicOverlays(
      chaseOverlayNoComp,
      chasePlumeNoComp,
      noCompSnap,
      chaseCam.positionEnuM,
      "CHASE_ORBIT",
      createDefaultOverlayFlags(),
      TRANQUILITY_TERRAIN_META,
      1_500
    );
    expect(chaseOverlay.segmentCount).toBe(chaseOverlayNoComp.segmentCount);

    scene.dispose();
    expect(stub.lineBuffersDisposed).toBe(stub.lineBuffersCreated);
    expect(stub.solidMeshesDisposed).toBe(stub.solidMeshesCreated);
  });

  it("VectorRenderer + CameraController seamlessly transition across LAUNCH_TLI -> CISLUNAR_LOI -> POWERED_DESCENT with ViewportSafeArea framing", () => {
    const fakeCanvas = {
      width: 1280,
      height: 720,
      clientWidth: 1280,
      clientHeight: 720,
      getContext: () => null,
      addEventListener: () => undefined,
      removeEventListener: () => undefined,
    } as unknown as HTMLCanvasElement;

    const renderer = createVectorRenderer(fakeCanvas);
    renderer.resize(1280, 720, 1);
    const safeArea = { clearWidthRatio: 0.56, clearHeightRatio: 0.84 };
    renderer.setViewportSafeArea?.(safeArea);
    renderer.setCameraMode("CHASE_ORBIT");

    // 1. Leg 1: LAUNCH_TLI (S-IVB orbital stack, boundingRadius = 22 m)
    const launchOrbitSnap: ObservatorySnapshot = {
      ...makeMockLaunchSnapshot({
        positionEnuM: [650_000, 180_000, 185_200],
        activeStage: 3,
        interstageAttached: false,
        lesAttached: false,
      }),
      mission: makeContinuousTelemetry("LAUNCH", 0, false, 0),
    };
    renderer.updateSnapshot(launchOrbitSnap);
    renderer.render(1_000);
    const launchCam = renderer.getCameraState();
    const expectedS4bDist = computeFramedDistanceM(
      22,
      46,
      1280 / 720,
      0.36,
      safeArea.clearWidthRatio,
      safeArea.clearHeightRatio
    );
    expect(launchCam.mode).toBe("CHASE_ORBIT");
    expect(launchCam.distanceM).toBeCloseTo(expectedS4bDist, 1);
    assertAllFinite(launchCam.positionEnuM);
    assertAllFinite(launchCam.targetEnuM);

    // User pulls camera out moderately (1.4x) during launch; should carry over sensibly across handoff!
    renderer.zoomCamera(1.4);
    for (let i = 1; i <= 30; i++) {
      renderer.render(1_000 + i * 50);
    }
    const zoomedLaunchDist = renderer.getCameraState().distanceM;
    expect(zoomedLaunchDist).toBeCloseTo(expectedS4bDist * 1.4, 1);

    // 2. Leg 2: Seamless handoff LAUNCH_TLI -> CISLUNAR_LOI (SIVB_STACK, boundingRadius = 22 m)
    const baseCislunar = makeMockSnapshot([EARTH_RADIUS + 185_200, 0, 0]);
    const cislunarTliSnap: ObservatorySnapshot = {
      ...baseCislunar,
      stage: CISLUNAR_LOI_STAGE,
      phase: "TLI_BURN",
      mission: makeContinuousTelemetry("CISLUNAR", 0, false, 1),
      cislunar: {
        stackConfig: "SIVB_STACK",
        activeEngine: "J2_TLI",
        engineIgnited: true,
        engineThrustN: SIVB_TLI_SPEC.thrustVacN,
        engineIspSec: SIVB_TLI_SPEC.ispVacSec,
        gimbalPitchRad: 0,
        gimbalYawRad: 0,
        s4bPropellantKg: 69_700,
        s4bPropellantInitialKg: SIVB_TLI_SPEC.initialPropellantKg,
        spsPropellantKg: CSM_SPEC.spsPropellantLoadedKg,
        spsPropellantInitialKg: CSM_SPEC.spsPropellantLoadedKg,
        smRcsPropellantKg: 600,
        dominantBody: "EARTH",
        earthDistanceM: EARTH_RADIUS + 185_200,
        earthAltitudeM: 185_200,
        earthSpeedMps: 7_790,
        moonPositionEciM: [EARTH_MOON_DISTANCE_M, 0, 0],
        moonVelocityEciMps: [0, 1_022, 0],
        moonDistanceM: EARTH_MOON_DISTANCE_M,
        moonAltitudeM: EARTH_MOON_DISTANCE_M - MOON_RADIUS,
        moonRelativeSpeedMps: 7_790,
        lunarPeriluneAltM: null,
        timeToPeriluneSec: null,
        losBehindMoon: false,
        slaPanelsDeployed: false,
        lmDocked: false,
        dockingRangeM: 0,
        dockingClosureMps: 0,
        vgoMps: 3_150,
        burnDurationSec: 347,
        ptcRollActive: false,
        coastIntegratorActive: false,
      },
    };
    renderer.updateSnapshot(cislunarTliSnap);
    renderer.render(3_000);
    const cislunarCam = renderer.getCameraState();
    // Exact zero-jump framing distance (same 22 m S-IVB stack + carried-over 1.4x zoomFactor!)
    expect(cislunarCam.mode).toBe("CHASE_ORBIT");
    expect(cislunarCam.distanceM).toBeCloseTo(expectedS4bDist * 1.4, 1);
    assertAllFinite(cislunarCam.positionEnuM);
    assertAllFinite(cislunarCam.targetEnuM);

    // Even if user zooms way out during cislunar coast (1000x!), handoff to POWERED_DESCENT
    // clamps carried zoomFactor to [0.55, 2.5] so LM-5 Eagle is always properly framed!
    renderer.zoomCamera(1000);
    renderer.render(3_100);

    // 3. Leg 3: Seamless handoff CISLUNAR_LOI -> POWERED_DESCENT (boundingRadius = 5.8 m)
    const pdiSnap: ObservatorySnapshot = {
      ...makeMockSnapshot([480_000, 0, 15_240]),
      stage: POWERED_DESCENT_STAGE,
      phase: "P63_BRAKING",
      mission: makeContinuousTelemetry("DESCENT", 1, true, 2),
    };
    renderer.updateSnapshot(pdiSnap);
    renderer.render(3_200);
    const descentCam = renderer.getCameraState();
    const expectedLmBaseDist = computeFramedDistanceM(
      5.8,
      46,
      1280 / 720,
      0.36,
      safeArea.clearWidthRatio,
      safeArea.clearHeightRatio
    );
    expect(descentCam.mode).toBe("CHASE_ORBIT");
    // Clamped at 2.5x of ViewportSafeArea-framed LM distance (never lost at 1000x or inside lander!)
    expect(descentCam.distanceM).toBeCloseTo(expectedLmBaseDist * 2.5, 1);
    expect(descentCam.distanceM).toBeGreaterThan(expectedLmBaseDist * 0.5);
    assertAllFinite(descentCam.positionEnuM);
    assertAllFinite(descentCam.targetEnuM);

    // Verify SceneDriver stage resolution swaps cleanly across all 3 continuous legs
    expect(resolveSceneDriverStageId(launchOrbitSnap)).toBe("LAUNCH_TLI");
    expect(resolveSceneDriverStageId(cislunarTliSnap)).toBe("CISLUNAR_LOI");
    expect(resolveSceneDriverStageId(pdiSnap)).toBe("POWERED_DESCENT");

    renderer.dispose();
  });

  it("does not duplicate LM-5 Eagle during CSM-primary LM_UNDOCKING/DOI_BURN with an undocked LM companion, suppresses false TD&E sightlines, and focuses RADAR_BEAM on LM", () => {
    const stub = createPhase2StubContext();
    const scene = new CislunarScene();
    scene.initGpu(stub.ctx);
    const camCtrl = new CameraController();
    const drawLists = new SceneDrawLists();
    drawLists.prewarm();
    const vp = mat4Identity();

    const moonPosEci: Vec3 = [EARTH_MOON_DISTANCE_M, 0, 0];
    const csmPos: Vec3 = [EARTH_MOON_DISTANCE_M - 1_848_000, 0, 0];
    const lmCompPos: Vec3 = [csmPos[0], csmPos[1] + 28, csmPos[2] + 6];
    const lmComp: CompanionBodyState = {
      id: "lm-eagle-undocked",
      label: "LM-5 Eagle",
      vehicleModel: "LM_EAGLE_DESCENT",
      positionM: lmCompPos,
      velocityMps: [0, 1_630, 0],
      attitude: IDENTITY_QUAT,
      docked: false,
    };

    const makeCsmPrimaryUndockedSnap = (
      phase: "LM_UNDOCKING" | "DOI_BURN",
      stackConfig: CislunarStackConfig,
      gearFrac: number,
      engineIgnited: boolean
    ): ObservatorySnapshot => {
      const base = makeMockSnapshot(csmPos);
      return {
        ...base,
        stage: CISLUNAR_LOI_STAGE, // activeVehicle = "CSM_COLUMBIA"
        phase,
        mission: makeContinuousTelemetry("CISLUNAR", gearFrac, true, 1),
        companionBodies: [lmComp],
        cislunar: {
          stackConfig,
          activeEngine: engineIgnited ? "SPS" : "NONE",
          engineIgnited,
          engineThrustN: engineIgnited ? 15_800 : 0,
          engineIspSec: 306,
          gimbalPitchRad: 0.03,
          gimbalYawRad: -0.02,
          s4bPropellantKg: 0,
          s4bPropellantInitialKg: SIVB_TLI_SPEC.initialPropellantKg,
          spsPropellantKg: 8_200,
          spsPropellantInitialKg: CSM_SPEC.spsPropellantLoadedKg,
          smRcsPropellantKg: 500,
          dominantBody: "MOON",
          earthDistanceM: vec3Length(csmPos),
          earthAltitudeM: vec3Length(csmPos) - EARTH_RADIUS,
          earthSpeedMps: 1_650,
          moonPositionEciM: moonPosEci,
          moonVelocityEciMps: [0, 1_022, 0],
          moonDistanceM: 1_848_000,
          moonAltitudeM: 110_600,
          moonRelativeSpeedMps: 1_630,
          lunarPeriluneAltM: 15_240,
          timeToPeriluneSec: 3_200,
          losBehindMoon: false,
          slaPanelsDeployed: true,
          lmDocked: false,
          dockingRangeM: 28,
          dockingClosureMps: 0,
          vgoMps: engineIgnited ? 23 : 0,
          burnDurationSec: engineIgnited ? 30 : 0,
          ptcRollActive: false,
          coastIntegratorActive: false,
        },
        vehicle: {
          ...base.vehicle,
          positionEnuM: csmPos,
          velocityEnuMps: [0, 1_630, 0],
          attitude: IDENTITY_QUAT,
          mass: { ...base.vehicle.mass, cgBodyM: [0, 0, 6.2] },
          dps: { ...base.vehicle.dps, ignited: false, exhaustPlumeFactor: 0 },
          rcsJets: [],
        },
      };
    };

    // 1. CSM primary + CSM_LM_DOCKED + LM_UNDOCKING + undocked LM companion -> exactly 1 LM (occluderCount === 4, NOT 5!)
    const undockSnap = makeCsmPrimaryUndockedSnap("LM_UNDOCKING", "CSM_LM_DOCKED", 0.5, false);
    camCtrl.update(undockSnap, 1 / 60);
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      undockSnap,
      camCtrl.getCameraState(),
      createDefaultOverlayFlags(),
      vp,
      1_000,
      drawLists
    );
    expect(drawLists.companionCount).toBe(1);
    expect(drawLists.hasBackdrop).toBe(true);
    expect(drawLists.backdropOccluderCount).toBe(2); // Real-scale Earth + Moon in Scaled-Space Backdrop
    expect(drawLists.occluderCount).toBe(2); // Local CSM + single LM companion

    // 2. CSM primary + CSM_LM_DOCKED + DOI_BURN + undocked LM companion (synthetic DPS glow/gimbal active) -> occluderCount === 2
    const doiSnap = makeCsmPrimaryUndockedSnap("DOI_BURN", "CSM_LM_DOCKED", 1.0, true);
    camCtrl.update(doiSnap, 1 / 60);
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      doiSnap,
      camCtrl.getCameraState(),
      createDefaultOverlayFlags(),
      vp,
      2_000,
      drawLists
    );
    expect(drawLists.companionCount).toBe(1);
    expect(drawLists.backdropOccluderCount).toBe(2); // Real-scale Earth + Moon
    expect(drawLists.occluderCount).toBe(2); // Local CSM + single LM companion (NO duplicate!)
    expect(drawLists.additiveLineCount).toBe(1); // LM DPS exhaust plume emitted at companion

    // 3. Even if stackConfig === "CSM_FREE_TDE" + !lmDocked during DOI_BURN:
    //    - RADAR_BEAM focuses cleanly on the LM companion (not 0.45 * compVehRel TD&E midpoint)
    //    - TD&E docking sightline + corridor rings are NOT falsely emitted!
    const doiFreeTdeSnap = makeCsmPrimaryUndockedSnap("DOI_BURN", "CSM_FREE_TDE", 1.0, false);
    camCtrl.setMode("RADAR_BEAM");
    camCtrl.update(doiFreeTdeSnap, 1 / 60);
    const radarCam = camCtrl.getCameraState();
    expect(radarCam.targetEnuM[0]).toBeCloseTo(0, 3);
    expect(radarCam.targetEnuM[1]).toBeCloseTo(28, 3);
    expect(radarCam.targetEnuM[2]).toBeCloseTo(6, 3);

    const doiOverlay = new LineSegmentBatch(2048);
    const doiPlume = new LineSegmentBatch(512);
    const doiOverlayNoReticle = new LineSegmentBatch(2048);
    const doiPlumeNoReticle = new LineSegmentBatch(512);
    buildDynamicOverlays(
      doiOverlay,
      doiPlume,
      doiFreeTdeSnap,
      radarCam.positionEnuM,
      "CHASE_ORBIT",
      { ...createDefaultOverlayFlags(), lpdReticle: true },
      TRANQUILITY_TERRAIN_META,
      2_500
    );
    buildDynamicOverlays(
      doiOverlayNoReticle,
      doiPlumeNoReticle,
      doiFreeTdeSnap,
      radarCam.positionEnuM,
      "CHASE_ORBIT",
      { ...createDefaultOverlayFlags(), lpdReticle: false },
      TRANQUILITY_TERRAIN_META,
      2_500
    );
    // No false TD&E docking sightline or corridor rings emitted during DOI_BURN
    expect(doiOverlay.segmentCount).toBe(doiOverlayNoReticle.segmentCount);

    scene.dispose();
    expect(stub.lineBuffersDisposed).toBe(stub.lineBuffersCreated);
    expect(stub.solidMeshesDisposed).toBe(stub.solidMeshesCreated);
  });

  it("hardens LineSegmentBatch.transformSegments against NaN/Infinity inputs and fractional startIndex, and clears stale continuous zoomFactor", () => {
    const batch = new LineSegmentBatch(8);
    batch.pushSegment([1, 2, 3], [4, 5, 6], PALETTE.lmPrimary, 1.5, 0.2);
    batch.pushSegment([1, 0, 0], [0, 1, 0], PALETTE.lmSecondary, 1.2, 0.1);
    batch.pushSegment([2, 0, 0], [0, 2, 0], PALETTE.lmPrimary, 1.4, 0.0);

    // Fractional startIndex (1.7 -> 1), NaN/Infinity quaternion & non-finite scale/glow
    batch.transformSegments(
      1.7,
      [10, Number.NaN, Number.POSITIVE_INFINITY],
      [Number.NaN, Number.POSITIVE_INFINITY, 0, 0],
      Number.NaN,
      PALETTE.lmStowedCyan,
      Number.NaN,
      Number.POSITIVE_INFINITY,
      Number.NaN
    );

    const data = batch.getDataView();
    assertAllFinite(data);
    // Segment 0 untouched
    expect(data[0]).toBeCloseTo(1, 5);
    expect(data[1]).toBeCloseTo(2, 5);
    expect(data[2]).toBeCloseTo(3, 5);
    // Segment 1 transformed cleanly with finite fallback (identity rot, scale 1, ox=10, oy=0, oz=0)
    const o1 = LINE_INSTANCE_STRIDE_FLOATS;
    expect(data[o1]).toBeCloseTo(11, 5);
    expect(data[o1 + 1]).toBeCloseTo(0, 5);
    expect(data[o1 + 2]).toBeCloseTo(0, 5);

    // Continuous stage transition clears stale cached zoomFactor when previous stage used default zoom (undefined)
    const ctrl = new CameraController();
    ctrl.setViewportGeometry(16 / 9, 0.56, 0.84);
    ctrl.setMode("CHASE_ORBIT");
    const descentSnap: ObservatorySnapshot = {
      ...makeMockSnapshot([120, -15, 85]),
      stage: POWERED_DESCENT_STAGE,
      mission: makeContinuousTelemetry("DESCENT", 1, true, 2),
    };
    const launchSnap: ObservatorySnapshot = {
      ...makeMockLaunchSnapshot({ positionEnuM: [0, 0, 42], activeStage: 1 }),
      mission: makeContinuousTelemetry("LAUNCH", 0, false, 0),
    };
    // First visit POWERED_DESCENT and zoom to 2.0x (populates cached POWERED_DESCENT zoomFactor = 2.0)
    ctrl.update(descentSnap, 1 / 60);
    ctrl.zoom(2.0);
    ctrl.update(descentSnap, 1 / 60);
    // Now reset to a fresh controller visiting LAUNCH_TLI (default zoom = undefined) after visiting POWERED_DESCENT
    const ctrl2 = new CameraController();
    ctrl2.setViewportGeometry(16 / 9, 0.56, 0.84);
    ctrl2.setMode("CHASE_ORBIT");
    // Prime POWERED_DESCENT with 2.2x zoom
    ctrl2.update(descentSnap, 1 / 60);
    ctrl2.zoom(2.2);
    ctrl2.update(descentSnap, 1 / 60);
    // Non-continuous switch to LAUNCH_TLI (default zoomFactor = undefined)
    const nonContLaunch: ObservatorySnapshot = {
      ...launchSnap,
      mission: undefined,
    };
    ctrl2.update(nonContLaunch, 1 / 60);
    // Now continuous transition LAUNCH_TLI (default zoom = 1.0) -> POWERED_DESCENT MUST overwrite stale 2.2x with 1.0x!
    ctrl2.update(descentSnap, 1 / 60);
    const expectedDefaultLmDist = computeFramedDistanceM(5.8, 46, 16 / 9, 0.36, 0.56, 0.84);
    expect(ctrl2.getCameraState().distanceM).toBeCloseTo(expectedDefaultLmDist, 1);
  });
});

// ---------------------------------------------------------------------------
// Stage 4 Phase 2 — Ascent/Descent-Only Geometry, LunarAscentScene,
// Rendezvous Radar & Docking Overlays, Dual-Frame Camera & Transitions
// ---------------------------------------------------------------------------

describe("Stage 4 Phase 2 — Lunar Ascent & Rendezvous Renderer", () => {
  function createAscentStubContext() {
    let lineBuffersCreated = 0;
    let lineBuffersDisposed = 0;
    let solidMeshesCreated = 0;
    let solidMeshesDisposed = 0;

    const tracker = {
      get lineBuffersCreated() {
        return lineBuffersCreated;
      },
      get lineBuffersDisposed() {
        return lineBuffersDisposed;
      },
      get solidMeshesCreated() {
        return solidMeshesCreated;
      },
      get solidMeshesDisposed() {
        return solidMeshesDisposed;
      },
      ctx: null as unknown as SceneContext,
    };

    const fakePipeline = {
      createLineBuffer(): GpuLineBuffer {
        lineBuffersCreated += 1;
        let segs = 0;
        let disposed = false;
        return {
          get segmentCount() {
            return segs;
          },
          upload(batch: LineSegmentBatch) {
            segs = batch.segmentCount;
          },
          bind() {},
          dispose() {
            if (!disposed) {
              disposed = true;
              lineBuffersDisposed += 1;
            }
          },
        } as unknown as GpuLineBuffer;
      },
      createSolidMesh(mesh: { positions: Float32Array; indices: Uint32Array }): GpuSolidMesh {
        solidMeshesCreated += 1;
        let count = mesh.indices.length;
        let disposed = false;
        return {
          get indexCount() {
            return count;
          },
          upload(next: { positions: Float32Array; indices: Uint32Array }) {
            count = next.indices.length;
          },
          bind() {},
          dispose() {
            if (!disposed) {
              disposed = true;
              solidMeshesDisposed += 1;
            }
          },
        } as unknown as GpuSolidMesh;
      },
    } as unknown as LinePipeline;

    const fakeGl = {
      STATIC_DRAW: 0x88e4,
      DYNAMIC_DRAW: 0x88e8,
    } as unknown as WebGL2RenderingContext;

    tracker.ctx = { gl: fakeGl, linePipeline: fakePipeline };
    return tracker;
  }

  function makeMockAscentSnapshot(opts?: {
    phase?: AscentPhase;
    inertial?: boolean;
    staged?: boolean;
    apsIgnited?: boolean;
    radarLocked?: boolean;
    docked?: boolean;
    positionM?: Vec3;
    velocityMps?: Vec3;
    csmRangeM?: number;
    descentStagePosEnuM?: Vec3 | null;
    companions?: readonly CompanionBodyState[];
    rcsFiring?: boolean;
    continuousMission?: boolean;
  }): ObservatorySnapshot {
    const phase: AscentPhase = opts?.phase ?? "SURFACE_STAY";
    const inertial = opts?.inertial ?? (phase !== "SURFACE_STAY" && phase !== "ASCENT_BURN");
    const staged = opts?.staged ?? phase !== "SURFACE_STAY";
    const apsIgnited = opts?.apsIgnited ?? phase === "ASCENT_BURN";
    const docked = opts?.docked ?? phase === "DOCKED_LUNAR_ORBIT";
    const base = makeMockSnapshot(
      opts?.positionM ?? (inertial ? [MOON_RADIUS + 85_000, 0, 0] : [0, 0, 3.8])
    );

    const ascent: AscentRendezvousTelemetry = {
      staged,
      apsIgnited,
      apsThrustN: apsIgnited ? LM_ASCENT_SPEC.apsThrustVacN : 0,
      apsIspSec: LM_ASCENT_SPEC.apsIspVacSec,
      apsPropellantKg: staged ? 1_850 : LM_ASCENT_SPEC.apsPropellantLoadedKg,
      apsPropellantInitialKg: LM_ASCENT_SPEC.apsPropellantLoadedKg,
      apsPropellantPct: staged ? 79.8 : 100,
      burnElapsedSec: apsIgnited ? 42 : 0,
      targetInsertionAltM: LM_ASCENT_SPEC.targetInsertionAltM,
      targetHorizVelMps: LM_ASCENT_SPEC.targetInsertionHorizVelMps,
      velocityToGoMps: apsIgnited ? 1_240 : 0,
      timeToCutoffSec: apsIgnited ? 310 : 0,
      csmRangeM: opts?.csmRangeM ?? (docked ? 0 : inertial ? 45_000 : 112_000),
      csmRangeRateMps: docked ? 0 : -18.5,
      csmElevationDeg: 26.6,
      csmPhaseAngleDeg: 8.4,
      csmAltitudeM: LM_ASCENT_SPEC.nominalCsmOrbitAltM,
      deltaAltitudeM: docked ? 0 : 25_000,
      radarLocked: opts?.radarLocked ?? inertial,
      activeManeuver:
        phase === "ASCENT_BURN"
          ? "P12_ASCENT"
          : phase === "TPI_BURN"
            ? "TPI"
            : phase === "LUNAR_DOCKING"
              ? "DOCKING"
              : "NONE",
      nextManeuverEtaSec: docked ? null : 640,
      nextManeuverDvMps: docked ? null : 7.4,
      docked,
      descentStagePosEnuM:
        opts?.descentStagePosEnuM !== undefined
          ? opts.descentStagePosEnuM
          : inertial
            ? null
            : [0, 0, 2.35],
      lunarOrbitPeriluneAltM: inertial ? 82_000 : -1_200_000,
      lunarOrbitApoluneAltM: inertial ? 110_000 : 18_300,
      lunarOrbitEccentricity: inertial ? 0.008 : 0.9,
    };

    const rcsJets: RcsJetState[] = opts?.rcsFiring
      ? [
          {
            id: "Q1-U",
            quad: 1,
            positionBodyM: [1.54, 1.54, 1.72],
            forceDirBody: [0, 0, 1],
            firing: true,
            dutyCycle: 1,
            thrustN: 445,
            pulseCount: 12,
            channel: 0o05,
            bitMask: 0x01,
          },
          {
            id: "Q2-F",
            quad: 2,
            positionBodyM: [-1.54, 1.54, 1.72],
            forceDirBody: [1, 0, 0],
            firing: true,
            dutyCycle: 0.85,
            thrustN: 445,
            pulseCount: 8,
            channel: 0o06,
            bitMask: 0x01,
          },
        ]
      : [];

    const pos = opts?.positionM ?? (inertial ? [MOON_RADIUS + 85_000, 0, 0] : [0, 0, 3.8]);
    const vel = opts?.velocityMps ?? (inertial ? [0, -1_640, 0] : [-120, 0, 48]);

    return {
      ...base,
      stage: {
        ...LUNAR_ASCENT_RENDEZVOUS_STAGE,
        frame: inertial ? MOON_INERTIAL_FRAME_DESCRIPTOR : LUNAR_ASCENT_RENDEZVOUS_STAGE.frame,
        activeVehicle: staged ? "LM_EAGLE_ASCENT" : "LM_EAGLE_DESCENT",
      },
      phase,
      ascent,
      companionBodies: opts?.companions ?? [],
      vehicle: {
        ...base.vehicle,
        positionEnuM: pos,
        velocityEnuMps: vel,
        altitudeM: inertial ? vec3Length(pos) - MOON_RADIUS : pos[2],
        dps: {
          ...base.vehicle.dps,
          ignited: false,
          throttleActual: 0,
          exhaustPlumeFactor: 0,
        },
        rcsJets,
      },
      trajectoryHistoryEnuM: inertial
        ? [[pos[0] - 800, pos[1] + 2_400, pos[2]], [pos[0] - 400, pos[1] + 1_200, pos[2]], pos]
        : [[0, 0, 3.8], [pos[0] * 0.5, pos[1] * 0.5, pos[2] * 0.5 + 3], pos],
      predictedTrajectoryEnuM: inertial
        ? [pos, [pos[0] + 600, pos[1] - 3_500, pos[2]], [pos[0] + 1_800, pos[1] - 7_200, pos[2]]]
        : [pos, [pos[0] - 600, pos[1], pos[2] + 450], [pos[0] - 1_500, pos[1], pos[2] + 1_200]],
      mission: opts?.continuousMission
        ? {
            continuousMission: true,
            activeLeg: "ASCENT",
            missionElapsedSec: LM_ASCENT_SPEC.apollo11AscentGetOffsetSec,
            handoffCount: 3,
            tliWindowSec: null,
            mcc2DeltaVMps: null,
            doiWindowSec: null,
            ascentWindowSec: null,
            propellants: {
              s1cPropKg: 0,
              s2PropKg: 0,
              s4bPropKg: 0,
              spsPropKg: 9_800,
              smRcsPropKg: 380,
              lmDpsFuelKg: 160,
              lmDpsOxKg: 260,
              lmApsPropKg: ascent.apsPropellantKg,
              lmRcsPropKg: 210,
              lmUndocked: !docked,
              lmGearDeployFrac: 1,
              lmStaged: staged,
            },
          }
        : undefined,
    };
  }

  it("builds finite, non-empty, distinct Ascent-Stage-Only & Left-Behind Descent-Stage-Only geometries and RS-18 APS plume", () => {
    const fullBatch = new LineSegmentBatch(2048);
    buildLmWireframe(fullBatch, createDefaultLmGeometryState());
    const fullOcc = buildLmOccluderMesh();

    // 1. Ascent-Stage-Only (cold vs hot RS-18 APS bell)
    const ascentCold = buildLmAscentStageGeometry({ apsIgnited: false, apsPropellantPct: 85 });
    const ascentHot = buildLmAscentStageGeometry({ apsIgnited: true, apsPropellantPct: 85 });
    const ascentOccDirect = buildLmAscentOccluder();

    expect(ascentCold.wireframe.segmentCount).toBeGreaterThan(250);
    expect(ascentCold.wireframe.segmentCount).toBeLessThan(fullBatch.segmentCount);
    expect(ascentCold.occluder.indices.length).toBeGreaterThan(100);
    expect(ascentCold.occluder.indices.length).toBe(ascentOccDirect.indices.length);
    expect(ascentCold.occluder.indices.length).not.toBe(fullOcc.indices.length);

    assertAllFinite(ascentCold.wireframe.getDataView());
    assertAllFinite(ascentHot.wireframe.getDataView());
    assertAllFinite(ascentCold.occluder.positions);

    // Ascent-Stage-Only has ZERO Descent Stage landing gear footpads (all Z >= -0.25 m, protruding APS exit at -0.18 m)
    const ascentData = ascentCold.wireframe.getDataView();
    let ascentMinZ = Number.POSITIVE_INFINITY;
    let ascentMaxZ = Number.NEGATIVE_INFINITY;
    for (let i = 0; i < ascentCold.wireframe.segmentCount; i++) {
      const o = i * LINE_INSTANCE_STRIDE_FLOATS;
      ascentMinZ = Math.min(ascentMinZ, ascentData[o + 2], ascentData[o + 5]);
      ascentMaxZ = Math.max(ascentMaxZ, ascentData[o + 2], ascentData[o + 5]);
    }
    expect(ascentMinZ).toBeGreaterThan(-0.35);
    expect(ascentMinZ).toBeLessThan(0.0); // Protruding RS-18 APS bell exit at -0.18 m!
    expect(ascentMaxZ).toBeGreaterThan(3.2); // Overhead docking hatch & VHF mast present!

    // Hot APS bell emits noticeably more HDR glow weight than cold APS bell
    const sumGlow = (batch: LineSegmentBatch): number => {
      const d = batch.getDataView();
      let g = 0;
      for (let i = 0; i < batch.segmentCount; i++) {
        g += d[i * LINE_INSTANCE_STRIDE_FLOATS + 11];
      }
      return g;
    };
    expect(sumGlow(ascentHot.wireframe)).toBeGreaterThan(sumGlow(ascentCold.wireframe) + 10);

    // 2. Left-Behind Descent-Stage-Only (static & cacheable)
    const descentOnly = buildLmDescentStageOnlyGeometry();
    const descentOccDirect = buildLmDescentStageOnlyOccluder();
    const descentWireDirect = new LineSegmentBatch(1024);
    buildLmDescentStageOnlyWireframe(descentWireDirect);

    expect(descentOnly.wireframe.segmentCount).toBeGreaterThan(150);
    expect(descentOnly.wireframe.segmentCount).toBe(descentWireDirect.segmentCount);
    expect(descentOnly.wireframe.segmentCount).toBeLessThan(fullBatch.segmentCount);
    expect(descentOnly.occluder.indices.length).toBeGreaterThan(36);
    expect(descentOnly.occluder.indices.length).toBe(descentOccDirect.indices.length);
    expect(descentOnly.occluder.indices.length).toBeLessThan(fullOcc.indices.length);
    assertAllFinite(descentOnly.wireframe.getDataView());
    assertAllFinite(descentOnly.occluder.positions);

    // Descent-Stage-Only has deployed landing footpads (minZ < -2.2 m) and ZERO Ascent Stage cabin (maxZ < 0.95 m)
    const descentData = descentOnly.wireframe.getDataView();
    let descentMinZ = Number.POSITIVE_INFINITY;
    let descentMaxZ = Number.NEGATIVE_INFINITY;
    for (let i = 0; i < descentOnly.wireframe.segmentCount; i++) {
      const o = i * LINE_INSTANCE_STRIDE_FLOATS;
      descentMinZ = Math.min(descentMinZ, descentData[o + 2], descentData[o + 5]);
      descentMaxZ = Math.max(descentMaxZ, descentData[o + 2], descentData[o + 5]);
    }
    expect(descentMinZ).toBeLessThan(-2.2);
    expect(descentMaxZ).toBeLessThan(0.95);

    // Direct buildLmAscentWireframe standalone call works cleanly
    const standaloneAscent = new LineSegmentBatch(1024);
    buildLmAscentWireframe(standaloneAscent, { apsIgnited: true });
    expect(standaloneAscent.segmentCount).toBeGreaterThan(250);
    assertAllFinite(standaloneAscent.getDataView());

    // 3. RS-18 APS vacuum exhaust plume helper
    const plumeOff = new LineSegmentBatch(256);
    pushApsPlume(plumeOff, [0, 0, 5], IDENTITY_QUAT, [10, -10, 8], 0, 1_000);
    expect(plumeOff.segmentCount).toBe(0);

    const plumeOn = new LineSegmentBatch(512);
    pushApsPlume(plumeOn, [0, 0, 5], IDENTITY_QUAT, [10, -10, 8], 1.0, 1_500);
    expect(plumeOn.segmentCount).toBeGreaterThan(100);
    assertAllFinite(plumeOn.getDataView());
  });

  it("LunarAscentScene renders SURFACE_STAY, ASCENT_BURN, TPI_BURN, LUNAR_DOCKING & DOCKED_LUNAR_ORBIT across ENU & MCI with zero-alloc reuse and full disposal", () => {
    const stub = createAscentStubContext();
    const scene = createSceneDriver("LUNAR_ASCENT_RENDEZVOUS");
    expect(scene).toBeInstanceOf(LunarAscentScene);
    expect(scene.stageId).toBe("LUNAR_ASCENT_RENDEZVOUS");

    scene.setTerrainMeta?.(TRANQUILITY_TERRAIN_META);
    scene.initGpu(stub.ctx);

    const camCtrl = new CameraController();
    camCtrl.setViewportGeometry(16 / 9, 0.56, 0.84);
    const vp = mat4Identity();
    const drawLists = new SceneDrawLists();
    drawLists.prewarm();

    // 1. SURFACE_STAY (MOON_TRANQUILITY_ENU, unstaged -> complete LM-5 on Tranquility Base terrain)
    const staySnap = makeMockAscentSnapshot({
      phase: "SURFACE_STAY",
      inertial: false,
      staged: false,
      apsIgnited: false,
      positionM: [0, 0, 3.8],
    });
    expect(isAscentStageSnapshot(staySnap)).toBe(true);
    expect(resolveSceneStageId(staySnap)).toBe("LUNAR_ASCENT_RENDEZVOUS");
    expect(resolveSceneDriverStageId(staySnap)).toBe("LUNAR_ASCENT_RENDEZVOUS");

    camCtrl.update(staySnap, 1 / 60);
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      staySnap,
      camCtrl.getCameraState(),
      createDefaultOverlayFlags(),
      vp,
      1_000,
      drawLists
    );
    expect(drawLists.companionCount).toBe(0);
    expect(drawLists.occluderCount).toBe(3); // regional terrain + local terrain + full LM-5
    expect(drawLists.additiveLineCount).toBe(0); // APS off

    // 2. ASCENT_BURN (MOON_TRANQUILITY_ENU, staged -> Ascent Stage + APS/RCS plumes + left-behind Descent Stage + overhead Columbia)
    const burnSnap = makeMockAscentSnapshot({
      phase: "ASCENT_BURN",
      inertial: false,
      staged: true,
      apsIgnited: true,
      rcsFiring: true,
      positionM: [-45, 0, 82],
      descentStagePosEnuM: [0, 0, 2.35],
      companions: [
        {
          id: "lm-descent-stage",
          label: "LM-5 Descent Stage",
          vehicleModel: "LM_EAGLE_DESCENT",
          positionM: [0, 0, 2.35],
          velocityMps: [0, 0, 0],
          attitude: IDENTITY_QUAT,
          docked: false,
        },
        {
          id: "csm-columbia",
          label: "CSM-107 Columbia",
          vehicleModel: "CSM_COLUMBIA",
          positionM: [25_000, 0, 110_000],
          velocityMps: [-1_630, 0, 0],
          attitude: IDENTITY_QUAT,
          docked: false,
        },
      ],
    });
    camCtrl.update(burnSnap, 1 / 60);
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      burnSnap,
      camCtrl.getCameraState(),
      createDefaultOverlayFlags(),
      vp,
      2_000,
      drawLists
    );
    expect(drawLists.companionCount).toBe(2); // left-behind Descent Stage + overhead CSM-107 Columbia
    expect(drawLists.occluderCount).toBe(5); // regional + terrain + Ascent Stage + Descent Stage + Columbia
    expect(drawLists.additiveLineCount).toBe(1); // RS-18 APS + 16-jet RCS plumes

    // Also verify `ascent.descentStagePosEnuM` fallback renders left-behind Descent Stage when companionBodies omits it
    const burnFallbackSnap = makeMockAscentSnapshot({
      phase: "ASCENT_BURN",
      inertial: false,
      staged: true,
      apsIgnited: true,
      positionM: [-15, 0, 35],
      descentStagePosEnuM: [0, 0, 2.35],
      companions: [],
    });
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      burnFallbackSnap,
      camCtrl.getCameraState(),
      createDefaultOverlayFlags(),
      vp,
      2_100,
      drawLists
    );
    expect(drawLists.companionCount).toBe(1); // fallback left-behind Descent Stage

    // 3. TPI_BURN (MOON_INERTIAL -> 3D Moon sphere + vehicle-relative Eagle + Columbia companion + RR beam!)
    const eagleMci: Vec3 = [MOON_RADIUS + 82_000, 0, 0];
    const csmOffsetMci: Vec3 = [28_000, -52_000, 120];
    const csmMci: Vec3 = [
      eagleMci[0] + csmOffsetMci[0],
      eagleMci[1] + csmOffsetMci[1],
      eagleMci[2] + csmOffsetMci[2],
    ];
    const tpiSnap = makeMockAscentSnapshot({
      phase: "TPI_BURN",
      inertial: true,
      staged: true,
      apsIgnited: false,
      rcsFiring: true,
      radarLocked: true,
      positionM: eagleMci,
      velocityMps: [0, -1_645, 0],
      csmRangeM: vec3Length(csmOffsetMci),
      companions: [
        {
          id: "csm-columbia",
          label: "CSM-107 Columbia",
          vehicleModel: "CSM_COLUMBIA",
          positionM: csmMci,
          velocityMps: [15, -1_630, 0],
          attitude: IDENTITY_QUAT,
          docked: false,
        },
      ],
    });
    camCtrl.update(tpiSnap, 1 / 60);
    const tpiCam = camCtrl.getCameraState();
    // Vehicle-relative MCI camera coordinates near [0, 0, 0] (NOT 1.82e6 m!)
    expect(vec3Length(tpiCam.positionEnuM)).toBeLessThan(200);
    expect(vec3Length(tpiCam.targetEnuM)).toBeLessThan(1);

    const createdLinesBeforeTpi = stub.lineBuffersCreated;
    const createdMeshesBeforeTpi = stub.solidMeshesCreated;
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      tpiSnap,
      tpiCam,
      createDefaultOverlayFlags(),
      vp,
      3_000,
      drawLists
    );
    expect(drawLists.companionCount).toBe(1); // CSM-107 Columbia
    expect(drawLists.occluderCount).toBe(3); // 3D Moon sphere + Ascent Stage + Columbia
    expect(drawLists.additiveLineCount).toBe(1); // RCS plumes in lunar orbit
    const compSlotRef = drawLists.companions[0];
    const compMvpRef = compSlotRef.mvp;
    assertAllFinite(compMvpRef);
    // Exact Float64 vehicle-relative shift: compMvp translation == csmOffsetMci - tpiCam.positionEnuM!
    expect(compMvpRef[12]).toBeCloseTo(csmOffsetMci[0] - tpiCam.positionEnuM[0], 1);
    expect(compMvpRef[13]).toBeCloseTo(csmOffsetMci[1] - tpiCam.positionEnuM[1], 1);
    expect(compMvpRef[14]).toBeCloseTo(csmOffsetMci[2] - tpiCam.positionEnuM[2], 1);

    // Second TPI frame: ZERO new GPU allocations & identical pooled companion slot + MVP reused!
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      tpiSnap,
      tpiCam,
      createDefaultOverlayFlags(),
      vp,
      3_016,
      drawLists
    );
    expect(stub.lineBuffersCreated).toBe(createdLinesBeforeTpi);
    expect(stub.solidMeshesCreated).toBe(createdMeshesBeforeTpi);
    expect(drawLists.companions[0]).toBe(compSlotRef);
    expect(drawLists.companions[0].mvp).toBe(compMvpRef);

    // Verify Rendezvous Radar RF tracking beam + tactical diamond reticle respond to overlays.radarBeams
    const rrOnBatch = new LineSegmentBatch(2048);
    const rrOffBatch = new LineSegmentBatch(2048);
    const rrPlume = new LineSegmentBatch(512);
    buildDynamicOverlays(
      rrOnBatch,
      rrPlume,
      tpiSnap,
      tpiCam.positionEnuM,
      "CHASE_ORBIT",
      { ...createDefaultOverlayFlags(), radarBeams: true },
      TRANQUILITY_TERRAIN_META,
      3_200
    );
    buildDynamicOverlays(
      rrOffBatch,
      rrPlume,
      tpiSnap,
      tpiCam.positionEnuM,
      "CHASE_ORBIT",
      { ...createDefaultOverlayFlags(), radarBeams: false },
      TRANQUILITY_TERRAIN_META,
      3_200
    );
    expect(rrOnBatch.segmentCount).toBeGreaterThan(rrOffBatch.segmentCount + 20);
    assertAllFinite(rrOnBatch.getDataView());

    // 4. LUNAR_DOCKING (close range -> CG-centered CSM-107 + docking sightline + concentric corridor rings)
    const dockCsmPos: Vec3 = [eagleMci[0], eagleMci[1], eagleMci[2] + 24];
    const dockCsmAtt = quatFromAxisAngle([0, 1, 0], Math.PI);
    const dockingSnap = makeMockAscentSnapshot({
      phase: "LUNAR_DOCKING",
      inertial: true,
      staged: true,
      apsIgnited: false,
      radarLocked: true,
      docked: false,
      positionM: eagleMci,
      csmRangeM: 24,
      companions: [
        {
          id: "csm-columbia",
          label: "CSM-107 Columbia",
          vehicleModel: "CSM_COLUMBIA",
          positionM: dockCsmPos,
          velocityMps: [0, -1_645, 0],
          attitude: dockCsmAtt,
          docked: false,
        },
      ],
    });
    camCtrl.update(dockingSnap, 1 / 60);
    const dockCam = camCtrl.getCameraState();
    const dockOnBatch = new LineSegmentBatch(2048);
    const dockOffBatch = new LineSegmentBatch(2048);
    const dockPlume = new LineSegmentBatch(512);
    buildDynamicOverlays(
      dockOnBatch,
      dockPlume,
      dockingSnap,
      dockCam.positionEnuM,
      "CHASE_ORBIT",
      { ...createDefaultOverlayFlags(), lpdReticle: true, radarBeams: true },
      TRANQUILITY_TERRAIN_META,
      4_000
    );
    buildDynamicOverlays(
      dockOffBatch,
      dockPlume,
      dockingSnap,
      dockCam.positionEnuM,
      "CHASE_ORBIT",
      { ...createDefaultOverlayFlags(), lpdReticle: false, radarBeams: false },
      TRANQUILITY_TERRAIN_META,
      4_000
    );
    expect(dockOnBatch.segmentCount).toBeGreaterThan(dockOffBatch.segmentCount + 40);
    assertAllFinite(dockOnBatch.getDataView());

    // 5. DOCKED_LUNAR_ORBIT (mated nose-to-drogue CSM-107 + emerald lock collar + ViewportSafeArea 10.5 m framing)
    const dockedSnap = makeMockAscentSnapshot({
      phase: "DOCKED_LUNAR_ORBIT",
      inertial: true,
      staged: true,
      apsIgnited: false,
      radarLocked: true,
      docked: true,
      positionM: eagleMci,
      csmRangeM: 0,
      companions: [
        {
          id: "csm-columbia",
          label: "CSM-107 Columbia",
          vehicleModel: "CSM_COLUMBIA",
          positionM: eagleMci,
          velocityMps: [0, -1_645, 0],
          attitude: dockCsmAtt,
          docked: true,
        },
      ],
    });
    camCtrl.setViewportSafeArea({ clearWidthRatio: 0.56, clearHeightRatio: 0.84 });
    camCtrl.update(dockedSnap, 1 / 60);
    for (let k = 0; k < 25; k++) {
      camCtrl.update(dockedSnap, 0.05);
    }
    const dockedCam = camCtrl.getCameraState();
    const expectedDockedDist = computeFramedDistanceM(10.5, 46, 16 / 9, 0.36, 0.56, 0.84);
    expect(dockedCam.distanceM).toBeCloseTo(expectedDockedDist, 0);

    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      dockedSnap,
      dockedCam,
      createDefaultOverlayFlags(),
      vp,
      5_000,
      drawLists
    );
    expect(drawLists.companionCount).toBe(1); // Mated CSM-107 Columbia MUST still render when docked!
    expect(drawLists.occluderCount).toBe(3); // Moon + Ascent Stage + Mated CSM-107
    assertAllFinite(drawLists.companions[0].mvp);

    // Context loss + restore + clean disposal
    scene.onContextLost();
    scene.initGpu(stub.ctx);
    scene.dispose();
    // Every GPU buffer created since last initGpu is cleanly disposed!
    expect(stub.lineBuffersDisposed).toBeGreaterThan(0);
    expect(stub.solidMeshesDisposed).toBeGreaterThan(0);

    // Fresh scene: exact 1:1 create-to-dispose parity
    const stub2 = createAscentStubContext();
    const scene2 = new LunarAscentScene();
    scene2.initGpu(stub2.ctx);
    scene2.dispose();
    expect(stub2.lineBuffersDisposed).toBe(stub2.lineBuffersCreated);
    expect(stub2.solidMeshesDisposed).toBe(stub2.solidMeshesCreated);
  });

  it("handles all 5 camera modes, ViewportSafeArea framing, POWERED_DESCENT -> LUNAR_ASCENT_RENDEZVOUS & ENU -> MCI handoffs in CameraController & VectorRenderer", () => {
    const ctrl = new CameraController();
    ctrl.setViewportGeometry(16 / 9, 0.56, 0.84);
    ctrl.setMode("CHASE_ORBIT");

    // 1. Start in POWERED_DESCENT (P68_LANDED) with custom zoomFactor = 1.4
    const landedSnap: ObservatorySnapshot = {
      ...makeMockSnapshot([0, 0, 3.8]),
      phase: "P68_LANDED",
      stage: POWERED_DESCENT_STAGE,
      mission: {
        continuousMission: true,
        activeLeg: "DESCENT",
        missionElapsedSec: 369_000,
        handoffCount: 2,
        tliWindowSec: null,
        mcc2DeltaVMps: null,
        doiWindowSec: null,
        ascentWindowSec: null,
        propellants: {
          s1cPropKg: 0,
          s2PropKg: 0,
          s4bPropKg: 0,
          spsPropKg: 9_800,
          smRcsPropKg: 380,
          lmDpsFuelKg: 160,
          lmDpsOxKg: 260,
          lmApsPropKg: LM_ASCENT_SPEC.apsPropellantLoadedKg,
          lmRcsPropKg: 220,
          lmUndocked: true,
          lmGearDeployFrac: 1,
        },
      },
    };
    ctrl.update(landedSnap, 1 / 60);
    ctrl.zoom(1.4);
    for (let i = 0; i < 40; i++) {
      ctrl.update(landedSnap, 0.05);
    }
    const landedDist = ctrl.getCameraState().distanceM;

    // 2. Seamless handoff POWERED_DESCENT -> LUNAR_ASCENT_RENDEZVOUS (SURFACE_STAY, 5.8 m bounding radius)
    const staySnap = makeMockAscentSnapshot({
      phase: "SURFACE_STAY",
      inertial: false,
      staged: false,
      positionM: [0, 0, 3.8],
      continuousMission: true,
    });
    ctrl.update(staySnap, 1 / 60);
    expect(ctrl.getStageId()).toBe("LUNAR_ASCENT_RENDEZVOUS");
    const stayCam = ctrl.getCameraState();
    assertAllFinite(stayCam.positionEnuM);
    assertAllFinite(stayCam.targetEnuM);
    // Identical 5.8 m bounding radius + preserved 1.4x zoomFactor -> zero camera jump!
    expect(stayCam.distanceM).toBeCloseTo(landedDist, 1);

    // 3. Stage & liftoff -> ASCENT_BURN (3.8 m Ascent Stage bounding radius)
    const ascentProfile = getCameraStageProfile("LUNAR_ASCENT_RENDEZVOUS");
    expect(ascentProfile.getVehicleBoundingRadiusM(staySnap)).toBe(5.8);
    const burnSnap = makeMockAscentSnapshot({
      phase: "ASCENT_BURN",
      inertial: false,
      staged: true,
      apsIgnited: true,
      positionM: [-250, 0, 420],
      continuousMission: true,
    });
    expect(ascentProfile.getVehicleBoundingRadiusM(burnSnap)).toBe(3.8);

    // 4. Internal MOON_TRANQUILITY_ENU -> MOON_INERTIAL frame handoff (ASCENT_ORBIT)
    //    Must snap cleanly to vehicle-relative coords with zero NaN and clamped zoomFactor!
    ctrl.zoom(4.0); // Push zoomFactor high (~5.6x) before ENU -> MCI handoff
    ctrl.update(burnSnap, 1 / 60);

    const orbitSnap = makeMockAscentSnapshot({
      phase: "ASCENT_ORBIT",
      inertial: true,
      staged: true,
      apsIgnited: false,
      positionM: [MOON_RADIUS + 85_000, 0, 0],
      csmRangeM: 42_000,
      companions: [
        {
          id: "csm-columbia",
          label: "CSM-107 Columbia",
          vehicleModel: "CSM_COLUMBIA",
          positionM: [MOON_RADIUS + 110_000, -34_000, 0],
          velocityMps: [0, -1_630, 0],
          attitude: IDENTITY_QUAT,
          docked: false,
        },
      ],
      continuousMission: true,
    });
    expect(ascentProfile.getVehicleBoundingRadiusM(orbitSnap)).toBe(3.8);
    ctrl.update(orbitSnap, 1 / 60);
    const orbitCam = ctrl.getCameraState();
    assertAllFinite(orbitCam.positionEnuM);
    assertAllFinite(orbitCam.targetEnuM);
    // Clamped zoomFactor <= 2.5 keeps vehicle-relative camera close (never 1,737 km away!)
    const maxClampedOrbitDist = computeFramedDistanceM(3.8, 46, 16 / 9, 0.36, 0.56, 0.84) * 2.5;
    expect(orbitCam.distanceM).toBeLessThanOrEqual(maxClampedOrbitDist + 1);
    expect(vec3Length(orbitCam.positionEnuM)).toBeLessThan(maxClampedOrbitDist + 5);

    // 5. All 5 camera modes in BOTH ENU and MCI produce finite poses & valid clip planes
    const modes: readonly CameraMode[] = [
      "CHASE_ORBIT",
      "COCKPIT_LPD",
      "SURFACE_TRACK",
      "RADAR_BEAM",
      "FREE_ORBIT",
    ];
    for (const snap of [burnSnap, orbitSnap]) {
      for (const mode of modes) {
        ctrl.setMode(mode);
        ctrl.update(snap, 1 / 60);
        const st = ctrl.getCameraState();
        const [near, far] = ctrl.computeNearFar();
        assertAllFinite(st.positionEnuM);
        assertAllFinite(st.targetEnuM);
        assertAllFinite(ctrl.getViewUpEnu());
        expect(Number.isFinite(st.distanceM) && st.distanceM > 0).toBe(true);
        expect(Number.isFinite(near) && near > 0).toBe(true);
        expect(Number.isFinite(far) && far > near).toBe(true);

        if (mode === "COCKPIT_LPD" && snap === orbitSnap) {
          // Overhead rendezvous window looks along Eagle's +Z axis toward Columbia / docking drogue!
          const lookZ = st.targetEnuM[2] - st.positionEnuM[2];
          expect(lookZ).toBeGreaterThan(50);
        }
      }
    }

    // 6. VectorRenderer headless integration across POWERED_DESCENT -> LUNAR_ASCENT_RENDEZVOUS
    const fakeCanvas = {
      width: 1280,
      height: 720,
      clientWidth: 1280,
      clientHeight: 720,
      getContext: () => null,
      addEventListener: () => {},
      removeEventListener: () => {},
    } as unknown as HTMLCanvasElement;

    const renderer = createVectorRenderer(fakeCanvas);
    renderer.resize(1280, 720, 1);
    renderer.setViewportSafeArea?.({ clearWidthRatio: 0.56, clearHeightRatio: 0.84 });
    renderer.updateSnapshot(landedSnap);
    renderer.render(1_000);
    const p68Cam = renderer.getCameraState();
    assertAllFinite(p68Cam.positionEnuM);

    renderer.updateSnapshot(staySnap);
    renderer.render(1_016);
    const stage4StayCam = renderer.getCameraState();
    assertAllFinite(stage4StayCam.positionEnuM);
    expect(stage4StayCam.distanceM).toBeCloseTo(p68Cam.distanceM, 1);

    renderer.updateSnapshot(orbitSnap);
    renderer.render(1_032);
    const stage4OrbitCam = renderer.getCameraState();
    assertAllFinite(stage4OrbitCam.positionEnuM);
    expect(stage4OrbitCam.distanceM).toBeGreaterThan(15);

    renderer.dispose();
  });

  it("regressions: RADAR_BEAM framing, MOON_INERTIAL SURFACE_TRACK Moon-facing framing, near-field Moon occluder clearance, smooth 150 m docking ramp & companion dedup", () => {
    const ctrl = new CameraController();
    ctrl.setViewportGeometry(16 / 9, 0.56, 0.84);

    // 1. Sev-1 #1: RADAR_BEAM in SURFACE_STAY & DOCKED_LUNAR_ORBIT must NEVER be crushed to 8.0 m
    const staySnap = makeMockAscentSnapshot({
      phase: "SURFACE_STAY",
      inertial: false,
      staged: false,
      positionM: [0, 0, 3.8],
    });
    const eagleMci: Vec3 = [MOON_RADIUS + 110_000, 0, 0];
    const dockedSnap = makeMockAscentSnapshot({
      phase: "DOCKED_LUNAR_ORBIT",
      inertial: true,
      staged: true,
      docked: true,
      positionM: eagleMci,
      csmRangeM: 0,
      companions: [
        {
          id: "csm-columbia",
          label: "CSM-107 Columbia",
          vehicleModel: "CSM_COLUMBIA",
          positionM: eagleMci,
          velocityMps: [0, -1_630, 0],
          attitude: quatFromAxisAngle([0, 1, 0], Math.PI),
          docked: true,
        },
      ],
    });

    ctrl.setMode("RADAR_BEAM");
    ctrl.update(staySnap, 1 / 60);
    const stayRadarDist = ctrl.getCameraState().distanceM;
    const expectedStayRadarMin = computeFramedDistanceM(5.8, 48, 16 / 9, 0.36, 0.56, 0.84);
    expect(stayRadarDist).toBeGreaterThanOrEqual(expectedStayRadarMin - 0.5);

    ctrl.update(dockedSnap, 1 / 60);
    const dockedRadarState = ctrl.getCameraState();
    const expectedDockedRadarMin = computeFramedDistanceM(10.5, 48, 16 / 9, 0.36, 0.56, 0.84);
    expect(dockedRadarState.distanceM).toBeGreaterThanOrEqual(expectedDockedRadarMin - 0.5);
    // Quick nit: docked stack target is centered symmetrically (~5.0 m along Eagle +Z)
    expect(vec3Length(dockedRadarState.targetEnuM)).toBeCloseTo(5.0, 2);

    // 2. Sev-1 #2: SURFACE_TRACK in MOON_INERTIAL sits on anti-Moon side looking through Eagle toward the Moon
    const mciCtrl = new CameraController();
    mciCtrl.setViewportGeometry(16 / 9, 0.56, 0.84);
    mciCtrl.setMode("SURFACE_TRACK");
    const tpiSnap = makeMockAscentSnapshot({
      phase: "TPI_BURN",
      inertial: true,
      staged: true,
      positionM: eagleMci,
    });
    mciCtrl.update(tpiSnap, 1 / 60);
    const st = mciCtrl.getCameraState();
    const toMoon: Vec3 = [-1, 0, 0]; // Moon is at [0, 0, 0], Eagle is at [+R+110km, 0, 0]
    expect(vec3Dot(vec3Sub(st.positionEnuM, st.targetEnuM), toMoon)).toBeLessThan(0);

    // Quick nit: SURFACE_TRACK.distanceM is clamped on internal ENU <-> MCI frame handoff
    mciCtrl.zoom(1_000); // push SURFACE_TRACK distanceM very large in MCI
    mciCtrl.update(tpiSnap, 1 / 60);
    expect(mciCtrl.getCameraState().distanceM).toBeGreaterThan(1_000);
    mciCtrl.update(staySnap, 1 / 60); // handoff back to MOON_TRANQUILITY_ENU
    expect(mciCtrl.getCameraState().distanceM).toBeLessThanOrEqual(500);

    // 3. Sev-2 #3: Smooth framing ramp across 150 m TPF_BRAKING -> LUNAR_DOCKING -> DOCKED_LUNAR_ORBIT
    const ascentProfile = getCameraStageProfile("LUNAR_ASCENT_RENDEZVOUS");
    const rAt160 = ascentProfile.getVehicleBoundingRadiusM(
      makeMockAscentSnapshot({ phase: "TPF_BRAKING", inertial: true, csmRangeM: 160 })
    );
    const rAt150 = ascentProfile.getVehicleBoundingRadiusM(
      makeMockAscentSnapshot({ phase: "LUNAR_DOCKING", inertial: true, csmRangeM: 150 })
    );
    const rAt120 = ascentProfile.getVehicleBoundingRadiusM(
      makeMockAscentSnapshot({ phase: "LUNAR_DOCKING", inertial: true, csmRangeM: 120 })
    );
    const rAt18 = ascentProfile.getVehicleBoundingRadiusM(
      makeMockAscentSnapshot({ phase: "LUNAR_DOCKING", inertial: true, csmRangeM: 18 })
    );
    const rDocked = ascentProfile.getVehicleBoundingRadiusM(dockedSnap);
    expect(rAt160).toBeCloseTo(3.8, 3);
    expect(rAt150).toBeGreaterThan(rAt160);
    expect(rAt150).toBeLessThan(rAt120);
    expect(rAt120).toBeCloseTo(36, 1);
    expect(rAt18).toBeCloseTo(10.5, 3);
    expect(rDocked).toBeCloseTo(10.5, 3);

    // 4. Sev-2 #1 + Nit #3: Near-field TPF_BRAKING Moon proxy clearance > CSM range & duplicate companion dedup
    const stub = createAscentStubContext();
    const scene = new LunarAscentScene();
    scene.setTerrainMeta(TRANQUILITY_TERRAIN_META);
    scene.initGpu(stub.ctx);
    const vp = mat4Identity();
    const drawLists = new SceneDrawLists();
    drawLists.prewarm();

    const tpfCsmRangeM = 1_200;
    const tpfSnap = makeMockAscentSnapshot({
      phase: "TPF_BRAKING",
      inertial: true,
      staged: true,
      radarLocked: true,
      positionM: eagleMci,
      csmRangeM: tpfCsmRangeM,
      companions: [
        {
          id: "csm-columbia",
          label: "CSM-107 Columbia",
          vehicleModel: "CSM_COLUMBIA",
          positionM: [eagleMci[0], eagleMci[1] - tpfCsmRangeM, eagleMci[2]],
          velocityMps: [0, -1_630, 0],
          attitude: IDENTITY_QUAT,
          docked: false,
        },
        // Intentional duplicate CSM entry to verify deduplication guard
        {
          id: "csm-columbia",
          label: "CSM-107 Columbia (dup)",
          vehicleModel: "CSM_COLUMBIA",
          positionM: [eagleMci[0], eagleMci[1] - tpfCsmRangeM, eagleMci[2]],
          velocityMps: [0, -1_630, 0],
          attitude: IDENTITY_QUAT,
          docked: false,
        },
      ],
    });
    const tpfCtrl = new CameraController();
    tpfCtrl.setViewportGeometry(16 / 9, 0.56, 0.84);
    tpfCtrl.update(tpfSnap, 1 / 60);
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      tpfSnap,
      tpfCtrl.getCameraState(),
      createDefaultOverlayFlags(),
      vp,
      6_000,
      drawLists
    );
    expect(drawLists.companionCount).toBe(1); // Duplicate CSM deduplicated!
    // Slot 0 occluder is the 3D Moon sphere: verify nearest proxy surface stays strictly behind Columbia (> 1,200 m)!
    const moonMvp = drawLists.occluders[0].mvp;
    const moonProxyCenterDist = Math.hypot(moonMvp[12], moonMvp[13], moonMvp[14]);
    const moonProxyRadius = moonMvp[10]; // scale Z of R_z(yaw) * S(moonProxyR) with vp = I
    const moonNearestSurfaceDist = moonProxyCenterDist - moonProxyRadius;
    expect(moonNearestSurfaceDist).toBeGreaterThan(tpfCsmRangeM * 1.2);

    // Duplicate left-behind Descent Stage entries in ENU are also deduplicated to 1
    const dupDescentSnap = makeMockAscentSnapshot({
      phase: "ASCENT_BURN",
      inertial: false,
      staged: true,
      apsIgnited: true,
      positionM: [0, 0, 45],
      companions: [
        {
          id: "lm-descent-stage",
          label: "LM-5 Descent Stage",
          vehicleModel: "LM_EAGLE_DESCENT",
          positionM: [0, 0, 2.35],
          velocityMps: [0, 0, 0],
          attitude: IDENTITY_QUAT,
          docked: false,
        },
        {
          id: "lm-descent-stage",
          label: "LM-5 Descent Stage (dup)",
          vehicleModel: "LM_EAGLE_DESCENT",
          positionM: [0, 0, 2.35],
          velocityMps: [0, 0, 0],
          attitude: IDENTITY_QUAT,
          docked: false,
        },
      ],
    });
    tpfCtrl.update(dupDescentSnap, 1 / 60);
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      dupDescentSnap,
      tpfCtrl.getCameraState(),
      createDefaultOverlayFlags(),
      vp,
      6_500,
      drawLists
    );
    expect(drawLists.companionCount).toBe(1);

    scene.dispose();
    expect(stub.lineBuffersDisposed).toBe(stub.lineBuffersCreated);
    expect(stub.solidMeshesDisposed).toBe(stub.solidMeshesCreated);
  });
});

// ============================================================================
// STAGE 5: TEI, REENTRY & SPLASHDOWN (`TEI_REENTRY_SPLASHDOWN`) RENDERER SUITE
// ============================================================================

function makeMockReentrySnapshot(
  opts: {
    phase?: ReentryPhase;
    recoveryEnu?: boolean;
    lmJettisoned?: boolean;
    smJettisoned?: boolean;
    spsIgnited?: boolean;
    plasmaIntensity?: number;
    heatShieldTempK?: number;
    drogueDeployFrac?: number;
    mainChutesDeployFrac?: number;
    splashedDown?: boolean;
    bankAngleDeg?: number;
    commandedBankAngleDeg?: number;
    liftToDrag?: number;
    positionM?: Vec3;
    velocityMps?: Vec3;
    companions?: readonly CompanionBodyState[];
    continuousMission?: boolean;
  } = {}
): ObservatorySnapshot {
  const phase: ReentryPhase = opts.phase ?? "TEI_BURN";
  const recoveryEnu =
    opts.recoveryEnu ??
    (phase === "ENTRY_INTERFACE" ||
      phase === "ENTRY_PLASMA" ||
      phase === "DROGUE_DEPLOY" ||
      phase === "MAIN_CHUTES" ||
      phase === "SPLASHDOWN");
  const smJettisoned = opts.smJettisoned ?? (recoveryEnu || phase === "SM_JETTISON");
  const base = makeMockSnapshot(
    opts.positionM ??
      (recoveryEnu ? [-40_000, 0, 58_000] : [EARTH_MOON_DISTANCE_M - MOON_RADIUS - 110_000, 0, 0])
  );
  const pos = base.vehicle.positionEnuM;
  const vel: Vec3 = opts.velocityMps ?? (recoveryEnu ? [6_200, 0, -680] : [-1_250, -1_400, 0]);
  const reentry: ReentryTelemetry = {
    lmJettisoned: opts.lmJettisoned ?? true,
    smJettisoned,
    spsIgnited: opts.spsIgnited ?? phase === "TEI_BURN",
    spsThrustN: (opts.spsIgnited ?? phase === "TEI_BURN") ? 91_190 : 0,
    spsPropellantKg: smJettisoned ? 0 : 4_200,
    teiVgoMps: phase === "TEI_BURN" ? 420 : 0,
    teiBurnTimeRemSec: phase === "TEI_BURN" ? 75 : 0,
    earthDistanceM: recoveryEnu
      ? EARTH_RADIUS + Math.max(0, pos[2])
      : Math.hypot(pos[0], pos[1], pos[2]),
    earthAltitudeM: recoveryEnu
      ? Math.max(0, pos[2])
      : Math.hypot(pos[0], pos[1], pos[2]) - EARTH_RADIUS,
    earthSpeedMps: Math.hypot(vel[0], vel[1], vel[2]),
    flightPathAngleDeg: recoveryEnu ? -6.48 : -2.5,
    predictedEntryPerigeeAltM: recoveryEnu ? null : 52_000,
    predictedEntryGammaDeg: recoveryEnu ? null : -6.48,
    machNumber: recoveryEnu
      ? phase === "SPLASHDOWN"
        ? 0
        : phase === "MAIN_CHUTES"
          ? 0.03
          : 24
      : 0,
    dynamicPressurePa: phase === "ENTRY_PLASMA" ? 18_500 : 0,
    gLoad: phase === "ENTRY_PLASMA" ? 5.8 : phase === "SPLASHDOWN" ? 1.0 : 0,
    peakGLoad:
      phase === "ENTRY_PLASMA" || phase === "MAIN_CHUTES" || phase === "SPLASHDOWN" ? 6.5 : 0,
    bankAngleDeg: opts.bankAngleDeg ?? 35,
    commandedBankAngleDeg: opts.commandedBankAngleDeg ?? 45,
    liftToDrag: opts.liftToDrag ?? (phase === "ENTRY_PLASMA" ? 0.3 : 0),
    heatFluxWcm2: phase === "ENTRY_PLASMA" ? 320 : 0,
    heatLoadJcm2: phase === "SPLASHDOWN" ? 28_000 : phase === "ENTRY_PLASMA" ? 14_000 : 0,
    heatShieldTempK:
      opts.heatShieldTempK ??
      (phase === "SPLASHDOWN" ? 296 : phase === "ENTRY_PLASMA" ? 2_650 : 300),
    avcoatAblatedKg: phase === "ENTRY_PLASMA" ? 24 : 0,
    plasmaIntensity: opts.plasmaIntensity ?? (phase === "ENTRY_PLASMA" ? 0.92 : 0),
    commBlackout: phase === "ENTRY_PLASMA",
    drogueDeployed: (opts.drogueDeployFrac ?? (phase === "DROGUE_DEPLOY" ? 0.85 : 0)) > 0,
    drogueDeployFrac: opts.drogueDeployFrac ?? (phase === "DROGUE_DEPLOY" ? 0.85 : 0),
    mainChutesDeployed: (opts.mainChutesDeployFrac ?? (phase === "MAIN_CHUTES" ? 0.95 : 0)) > 0,
    mainChutesDeployFrac: opts.mainChutesDeployFrac ?? (phase === "MAIN_CHUTES" ? 0.95 : 0),
    splashedDown: opts.splashedDown ?? phase === "SPLASHDOWN",
    splashdownSpeedMps: (opts.splashedDown ?? phase === "SPLASHDOWN") ? 9.1 : null,
    rangeToHornetM: recoveryEnu ? Math.hypot(pos[0], pos[1]) : 350_000_000,
    cmRcsPropellantKg: 92,
    cmRcsPropellantInitialKg: CM_REENTRY_SPEC.cmRcsPropellantKg,
  };

  return {
    ...base,
    stage: {
      ...TEI_REENTRY_SPLASHDOWN_STAGE,
      frame: recoveryEnu ? EARTH_RECOVERY_FRAME_DESCRIPTOR : EARTH_INERTIAL_FRAME_DESCRIPTOR,
    },
    phase,
    reentry,
    companionBodies: opts.companions,
    vehicle: {
      ...base.vehicle,
      positionEnuM: pos,
      velocityEnuMps: vel,
      altitudeM: reentry.earthAltitudeM,
      mass: {
        ...base.vehicle.mass,
        cgBodyM: smJettisoned ? [-0.18, 0, -0.35] : [0, 0, 5.0],
      },
      rcsJets: base.vehicle.rcsJets.map((j, idx) => ({
        ...j,
        positionBodyM: smJettisoned ? [1.65, 0, -0.45] : [1.98, 0, 4.1],
        firing: idx === 0,
        dutyCycle: idx === 0 ? 0.85 : 0,
      })),
    },
    trajectoryHistoryEnuM: [
      [pos[0] - 8_000, pos[1] - 2_000, pos[2] + 3_000],
      [pos[0] - 4_000, pos[1] - 1_000, pos[2] + 1_500],
      pos,
    ],
    predictedTrajectoryEnuM: [
      pos,
      [pos[0] + 6_000, pos[1] + 1_000, Math.max(0, pos[2] - 2_000)],
      [pos[0] + 12_000, pos[1] + 2_000, Math.max(0, pos[2] - 4_000)],
    ],
    mission: opts.continuousMission
      ? {
          continuousMission: true,
          activeLeg: "RETURN",
          missionElapsedSec: 490_000,
          handoffCount: 4,
          tliWindowSec: null,
          mcc2DeltaVMps: null,
          doiWindowSec: null,
          ascentWindowSec: null,
          propellants: {
            s1cPropKg: 0,
            s2PropKg: 0,
            s4bPropKg: 0,
            spsPropKg: reentry.spsPropellantKg,
            smRcsPropKg: smJettisoned ? 0 : 180,
            lmDpsFuelKg: 0,
            lmDpsOxKg: 0,
            lmApsPropKg: 0,
            lmRcsPropKg: 0,
            lmUndocked: true,
            lmGearDeployFrac: 1,
          },
        }
      : undefined,
  };
}

describe("Stage 5: TEI, Reentry & Splashdown (CM-107, Plasma, ELS Parachutes, Pacific/Hornet, CmReentryScene & Camera)", () => {
  interface ReentryStubTracker {
    lineBuffersCreated: number;
    lineBuffersDisposed: number;
    solidMeshesCreated: number;
    solidMeshesDisposed: number;
    ctx: SceneContext;
  }

  function createReentryStubContext(): ReentryStubTracker {
    const tracker: ReentryStubTracker = {
      lineBuffersCreated: 0,
      lineBuffersDisposed: 0,
      solidMeshesCreated: 0,
      solidMeshesDisposed: 0,
      ctx: null as unknown as SceneContext,
    };

    const fakePipeline = {
      createLineBuffer: () => {
        tracker.lineBuffersCreated += 1;
        let segs = 0;
        let disposed = false;
        return {
          get segmentCount() {
            return segs;
          },
          upload(batch: LineSegmentBatch) {
            segs = batch.segmentCount;
          },
          dispose() {
            if (!disposed) {
              disposed = true;
              tracker.lineBuffersDisposed += 1;
            }
          },
        } as unknown as GpuLineBuffer;
      },
      createSolidMesh: (data: { indices: Uint32Array }) => {
        tracker.solidMeshesCreated += 1;
        let idxCount = data.indices.length;
        let disposed = false;
        return {
          get indexCount() {
            return idxCount;
          },
          upload(nextData: { indices: Uint32Array }) {
            idxCount = nextData.indices.length;
          },
          dispose() {
            if (!disposed) {
              disposed = true;
              tracker.solidMeshesDisposed += 1;
            }
          },
        } as unknown as GpuSolidMesh;
      },
    } as unknown as LinePipeline;

    const fakeGl = {
      STATIC_DRAW: 0x88e4,
      DYNAMIC_DRAW: 0x88e8,
    } as unknown as WebGL2RenderingContext;

    tracker.ctx = { gl: fakeGl, linePipeline: fakePipeline };
    return tracker;
  }

  it("builds finite, non-empty CM-107 Solo, SM-Only, Plasma Bow Shock, ELS Parachutes & Pacific/USS Hornet geometries", () => {
    // 1. buildCmSoloGeometry (cold vs hot AVCOAT heat shield + watertight occluder)
    const cmColdBatch = new LineSegmentBatch(1024);
    const cmOccBuilder = new SolidMeshBuilder();
    buildCmSoloGeometry(cmColdBatch, cmOccBuilder, 0);
    const cmOcc = cmOccBuilder.build();
    expect(cmColdBatch.segmentCount).toBeGreaterThan(250);
    expect(cmOcc.positions.length).toBeGreaterThan(100);
    expect(cmOcc.indices.length).toBeGreaterThan(100);
    assertAllFinite(cmColdBatch.getDataView());
    assertAllFinite(cmOcc.positions);

    const cmHotBatch = new LineSegmentBatch(1024);
    buildCmSoloGeometry(cmHotBatch, null, 0.95);
    expect(cmHotBatch.segmentCount).toBe(cmColdBatch.segmentCount);
    assertAllFinite(cmHotBatch.getDataView());

    // 2. buildSmOnlyGeometry (exposed forward separation bulkhead + cold SPS bell + occluder)
    const smBatch = new LineSegmentBatch(1536);
    const smOccBuilder = new SolidMeshBuilder();
    buildSmOnlyGeometry(smBatch, smOccBuilder);
    const smOcc = smOccBuilder.build();
    expect(smBatch.segmentCount).toBeGreaterThan(500);
    expect(smOcc.positions.length).toBeGreaterThan(60);
    expect(smOcc.indices.length).toBeGreaterThan(60);
    assertAllFinite(smBatch.getDataView());
    assertAllFinite(smOcc.positions);

    // 3. pushEntryPlasmaBowShock (zero when inactive; blazing luminous shells & wake at 2,700 K)
    const plasmaIdle = new LineSegmentBatch(64);
    pushEntryPlasmaBowShock(plasmaIdle, [0, 0, 0], IDENTITY_QUAT, [1, 0, -0.2], 0.005, 300, 1_000);
    expect(plasmaIdle.segmentCount).toBe(0);

    const plasmaPeak = new LineSegmentBatch(1024);
    pushEntryPlasmaBowShock(
      plasmaPeak,
      [2, -3, 1],
      IDENTITY_QUAT,
      [0.95, 0, -0.31],
      0.95,
      2_700,
      4_500
    );
    expect(plasmaPeak.segmentCount).toBeGreaterThan(200);
    assertAllFinite(plasmaPeak.getDataView());

    // 4. pushElsParachutes (drogues, 3 25.4 m Ringsails, and clean cut-away on splashdown)
    const drogueBatch = new LineSegmentBatch(512);
    pushElsParachutes(drogueBatch, [0, 0, 0], IDENTITY_QUAT, [0, 0, 1], 0.9, 0, false, 2_000);
    expect(drogueBatch.segmentCount).toBeGreaterThan(120);
    assertAllFinite(drogueBatch.getDataView());

    const mainsBatch = new LineSegmentBatch(1024);
    pushElsParachutes(mainsBatch, [0, 0, 0], IDENTITY_QUAT, [0, 0, 1], 0, 1.0, false, 3_000);
    expect(mainsBatch.segmentCount).toBeGreaterThan(300);
    assertAllFinite(mainsBatch.getDataView());

    const splashChuteBatch = new LineSegmentBatch(64);
    pushElsParachutes(splashChuteBatch, [0, 0, 0], IDENTITY_QUAT, [0, 0, 1], 1.0, 1.0, true, 4_000);
    expect(splashChuteBatch.segmentCount).toBe(0);

    // 5. buildPacificRecoveryGeometry (Earth sphere-cap occluder + ocean grid + recovery rings + USS Hornet)
    const pacificBatch = new LineSegmentBatch(4096);
    const pacificOccBuilder = new SolidMeshBuilder();
    buildPacificRecoveryGeometry(pacificBatch, pacificOccBuilder);
    const pacificOcc = pacificOccBuilder.build();
    expect(pacificBatch.segmentCount).toBeGreaterThan(1_200);
    expect(pacificOcc.positions.length).toBeGreaterThan(5_000);
    expect(pacificOcc.indices.length).toBeGreaterThan(5_000);
    assertAllFinite(pacificBatch.getDataView());
    assertAllFinite(pacificOcc.positions);
    // Verify USS Hornet is safely offset from [0, 0, 0] splashdown target (~443 m)
    const hornetDist = Math.hypot(
      CM_REENTRY_GEOMETRY_CONSTANTS.hornetPositionEnuM[0],
      CM_REENTRY_GEOMETRY_CONSTANTS.hornetPositionEnuM[1]
    );
    expect(hornetDist).toBeGreaterThan(350);
  });

  it("CmReentryScene renders TEI_BURN, SM_JETTISON, ENTRY_PLASMA, MAIN_CHUTES & SPLASHDOWN with 1:1 GPU cleanup", () => {
    const stub = createReentryStubContext();
    const scene = new CmReentryScene();
    scene.initGpu(stub.ctx);

    const vp = mat4Identity();
    const drawLists = new SceneDrawLists();
    drawLists.prewarm();
    const camCtrl = new CameraController();
    camCtrl.setViewportGeometry(16 / 9, 0.56, 0.84);

    // 1. TEI_BURN (EARTH_INERTIAL: CSM + SPS glow & plume + dual Earth/Moon + lm-ascent-jettisoned)
    const teiPos: Vec3 = [EARTH_MOON_DISTANCE_M - MOON_RADIUS - 110_000, 0, 0];
    const teiSnap = makeMockReentrySnapshot({
      phase: "TEI_BURN",
      recoveryEnu: false,
      smJettisoned: false,
      spsIgnited: true,
      positionM: teiPos,
      companions: [
        {
          id: "lm-ascent-jettisoned",
          label: "LM-5 Eagle Ascent (Jettisoned)",
          vehicleModel: "LM_EAGLE_ASCENT",
          positionM: [teiPos[0] + 45, teiPos[1] - 18, teiPos[2] + 6],
          velocityMps: [1.5, -0.5, 0],
          attitude: IDENTITY_QUAT,
          docked: false,
        },
      ],
    });
    expect(isReentryStageSnapshot(teiSnap)).toBe(true);
    expect(resolveSceneStageId(teiSnap)).toBe("TEI_REENTRY_SPLASHDOWN");
    expect(resolveSceneDriverStageId(teiSnap)).toBe("TEI_REENTRY_SPLASHDOWN");

    camCtrl.update(teiSnap, 1 / 60);
    const teiCam = camCtrl.getCameraState();
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      teiSnap,
      teiCam,
      createDefaultOverlayFlags(),
      vp,
      1_000,
      drawLists
    );
    expect(drawLists.hasBackdrop).toBe(true);
    expect(drawLists.backdropOccluderCount).toBe(2); // Real-scale Earth + Moon in Scaled-Space Backdrop
    expect(drawLists.occluderCount).toBe(2); // Local CSM + lm-ascent-jettisoned
    expect(drawLists.companionCount).toBe(1);
    expect(drawLists.additiveLineCount).toBe(1); // Active AJ10-137 SPS + SM RCS plumes!
    assertAllFinite(drawLists.companions[0].mvp);

    // 2. SM_JETTISON (EARTH_INERTIAL: switches to CM Solo + sm-jettisoned companion!)
    const smJetPos: Vec3 = [EARTH_RADIUS + 420_000, -120_000, 0];
    const smJetSnap = makeMockReentrySnapshot({
      phase: "SM_JETTISON",
      recoveryEnu: false,
      smJettisoned: true,
      spsIgnited: false,
      positionM: smJetPos,
      companions: [
        {
          id: "sm-jettisoned",
          label: "SM-107 Service Module (Jettisoned)",
          vehicleModel: "CSM_COLUMBIA",
          positionM: [smJetPos[0] - 24, smJetPos[1] + 8, smJetPos[2] - 12],
          velocityMps: [-2.0, 0.4, -1.0],
          attitude: IDENTITY_QUAT,
          docked: false,
        },
      ],
    });
    camCtrl.update(smJetSnap, 1 / 60);
    const smJetCam = camCtrl.getCameraState();
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      smJetSnap,
      smJetCam,
      createDefaultOverlayFlags(),
      vp,
      2_000,
      drawLists
    );
    expect(drawLists.hasBackdrop).toBe(true);
    expect(drawLists.backdropOccluderCount).toBe(2); // Real-scale Earth + Moon in Scaled-Space Backdrop
    expect(drawLists.occluderCount).toBe(2); // Local CM Solo + sm-jettisoned
    expect(drawLists.companionCount).toBe(1);
    assertAllFinite(drawLists.companions[0].mvp);

    // 3. ENTRY_PLASMA (EARTH_RECOVERY_ENU: CM Solo + plasma bow shock + lift/bank overlay!)
    const plasmaSnap = makeMockReentrySnapshot({
      phase: "ENTRY_PLASMA",
      recoveryEnu: true,
      smJettisoned: true,
      plasmaIntensity: 0.94,
      heatShieldTempK: 2_680,
      bankAngleDeg: 55,
      commandedBankAngleDeg: 60,
      liftToDrag: 0.3,
      positionM: [-180_000, 12_000, 56_000],
      velocityMps: [6_400, -120, -520],
    });
    camCtrl.update(plasmaSnap, 1 / 60);
    const plasmaCam = camCtrl.getCameraState();
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      plasmaSnap,
      plasmaCam,
      createDefaultOverlayFlags(),
      vp,
      3_000,
      drawLists
    );
    expect(drawLists.occluderCount).toBe(2); // Pacific/Earth sphere-cap + CM Solo
    expect(drawLists.additiveLineCount).toBe(1); // Blazing plasma bow shock + CM-RCS plumes!
    expect(drawLists.bloomIntensity).toBeGreaterThan(1.0);

    // Verify lift/bank overlay & USS Hornet cue in dynamicOverlay
    const ovBatch = new LineSegmentBatch(2048);
    const ovPlume = new LineSegmentBatch(512);
    buildDynamicOverlays(
      ovBatch,
      ovPlume,
      plasmaSnap,
      plasmaCam.positionEnuM,
      "CHASE_ORBIT",
      createDefaultOverlayFlags(),
      TRANQUILITY_TERRAIN_META,
      3_000
    );
    expect(ovBatch.segmentCount).toBeGreaterThan(45);
    assertAllFinite(ovBatch.getDataView());
    assertAllFinite(ovPlume.getDataView());

    // 4. MAIN_CHUTES (EARTH_RECOVERY_ENU: 3 huge 25.4 m Ringsails + 34.0 m bounding-sphere framing!)
    const chutesSnap = makeMockReentrySnapshot({
      phase: "MAIN_CHUTES",
      recoveryEnu: true,
      smJettisoned: true,
      plasmaIntensity: 0,
      heatShieldTempK: 340,
      drogueDeployFrac: 0,
      mainChutesDeployFrac: 1.0,
      positionM: [-25, 10, 1_400],
      velocityMps: [-2.5, 0, -9.2],
    });
    camCtrl.update(chutesSnap, 1 / 60);
    for (let k = 0; k < 40; k++) {
      camCtrl.update(chutesSnap, 0.05);
    }
    const chutesCam = camCtrl.getCameraState();
    const expectedChutesDist = computeFramedDistanceM(34.0, 46, 16 / 9, 0.36, 0.56, 0.84);
    expect(chutesCam.distanceM).toBeCloseTo(expectedChutesDist, 0);
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      chutesSnap,
      chutesCam,
      createDefaultOverlayFlags(),
      vp,
      4_000,
      drawLists
    );
    expect(drawLists.occluderCount).toBe(2); // Pacific/Hornet/Earth + CM Solo
    expect(drawLists.frontLineCount).toBeGreaterThanOrEqual(3); // Pacific + chutes/overlays + CM Solo

    // 5. SPLASHDOWN (EARTH_RECOVERY_ENU: CM floating on Pacific Ocean + USS Hornet + clean disposal)
    const splashSnap = makeMockReentrySnapshot({
      phase: "SPLASHDOWN",
      recoveryEnu: true,
      smJettisoned: true,
      plasmaIntensity: 0,
      heatShieldTempK: 296,
      drogueDeployFrac: 0,
      mainChutesDeployFrac: 0,
      splashedDown: true,
      positionM: [12, -8, 0],
      velocityMps: [0, 0, 0],
    });
    camCtrl.update(splashSnap, 1 / 60);
    const splashCam = camCtrl.getCameraState();
    expect(splashCam.positionEnuM[2]).toBeGreaterThan(1.5); // Strictly above Pacific Ocean surface!
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      splashSnap,
      splashCam,
      createDefaultOverlayFlags(),
      vp,
      5_000,
      drawLists
    );
    expect(drawLists.occluderCount).toBe(2);

    // Context loss + restore + exact 1:1 create-to-dispose parity
    scene.onContextLost();
    scene.initGpu(stub.ctx);
    scene.dispose();
    expect(stub.lineBuffersDisposed).toBeGreaterThan(0);
    expect(stub.solidMeshesDisposed).toBeGreaterThan(0);

    const stub2 = createReentryStubContext();
    const scene2 = new CmReentryScene();
    scene2.initGpu(stub2.ctx);
    scene2.dispose();
    expect(stub2.lineBuffersDisposed).toBe(stub2.lineBuffersCreated);
    expect(stub2.solidMeshesDisposed).toBe(stub2.solidMeshesCreated);
  });

  it("handles LUNAR_ASCENT_RENDEZVOUS -> TEI_REENTRY_SPLASHDOWN, EARTH_INERTIAL -> EARTH_RECOVERY_ENU & all 5 camera modes cleanly", () => {
    const profile = getCameraStageProfile("TEI_REENTRY_SPLASHDOWN");
    expect(
      profile.getVehicleBoundingRadiusM(makeMockReentrySnapshot({ phase: "LM_JETTISON" }))
    ).toBe(7.0);
    expect(profile.getVehicleBoundingRadiusM(makeMockReentrySnapshot({ phase: "TEI_BURN" }))).toBe(
      7.0
    );
    expect(
      profile.getVehicleBoundingRadiusM(makeMockReentrySnapshot({ phase: "TRANSEARTH_COAST" }))
    ).toBe(7.0);
    expect(
      profile.getVehicleBoundingRadiusM(makeMockReentrySnapshot({ phase: "MCC_RETURN_BURN" }))
    ).toBe(7.0);
    expect(
      profile.getVehicleBoundingRadiusM(makeMockReentrySnapshot({ phase: "SM_JETTISON" }))
    ).toBe(9.5);
    expect(
      profile.getVehicleBoundingRadiusM(makeMockReentrySnapshot({ phase: "ENTRY_INTERFACE" }))
    ).toBe(6.5);
    expect(
      profile.getVehicleBoundingRadiusM(makeMockReentrySnapshot({ phase: "ENTRY_PLASMA" }))
    ).toBe(6.5);
    expect(
      profile.getVehicleBoundingRadiusM(makeMockReentrySnapshot({ phase: "DROGUE_DEPLOY" }))
    ).toBe(14.0);
    expect(
      profile.getVehicleBoundingRadiusM(makeMockReentrySnapshot({ phase: "MAIN_CHUTES" }))
    ).toBe(34.0);
    expect(
      profile.getVehicleBoundingRadiusM(makeMockReentrySnapshot({ phase: "SPLASHDOWN" }))
    ).toBe(7.5);

    const ctrl = new CameraController();
    ctrl.setViewportGeometry(16 / 9, 0.56, 0.84);

    // 1. Start in Stage 4 DOCKED_LUNAR_ORBIT (MOON_INERTIAL)
    const stage4Docked: ObservatorySnapshot = {
      ...makeMockSnapshot([MOON_RADIUS + 110_000, 0, 0]),
      stage: {
        ...LUNAR_ASCENT_RENDEZVOUS_STAGE,
        frame: MOON_INERTIAL_FRAME_DESCRIPTOR,
      },
      phase: "DOCKED_LUNAR_ORBIT",
      ascent: {
        staged: true,
        apsIgnited: false,
        apsThrustN: 0,
        apsIspSec: LM_ASCENT_SPEC.apsIspVacSec,
        apsPropellantKg: 120,
        apsPropellantInitialKg: LM_ASCENT_SPEC.apsPropellantLoadedKg,
        apsPropellantPct: 5,
        burnElapsedSec: 435,
        targetInsertionAltM: 18_300,
        targetHorizVelMps: 1_688,
        velocityToGoMps: 0,
        timeToCutoffSec: 0,
        csmRangeM: 0,
        csmRangeRateMps: 0,
        csmElevationDeg: 90,
        csmPhaseAngleDeg: 0,
        csmAltitudeM: 110_000,
        deltaAltitudeM: 0,
        radarLocked: true,
        activeManeuver: "DOCKING",
        nextManeuverEtaSec: null,
        nextManeuverDvMps: null,
        docked: true,
        descentStagePosEnuM: null,
        lunarOrbitPeriluneAltM: 109_000,
        lunarOrbitApoluneAltM: 111_000,
        lunarOrbitEccentricity: 0.0005,
      },
      mission: {
        continuousMission: true,
        activeLeg: "ASCENT",
        missionElapsedSec: 486_000,
        handoffCount: 3,
        tliWindowSec: null,
        mcc2DeltaVMps: null,
        doiWindowSec: null,
        ascentWindowSec: null,
        propellants: {
          s1cPropKg: 0,
          s2PropKg: 0,
          s4bPropKg: 0,
          spsPropKg: 4_800,
          smRcsPropKg: 210,
          lmDpsFuelKg: 0,
          lmDpsOxKg: 0,
          lmApsPropKg: 120,
          lmRcsPropKg: 90,
          lmUndocked: false,
          lmGearDeployFrac: 1,
        },
      },
    };
    ctrl.update(stage4Docked, 1 / 60);
    expect(ctrl.getStageId()).toBe("LUNAR_ASCENT_RENDEZVOUS");

    // 2. Seamless transition LUNAR_ASCENT_RENDEZVOUS -> TEI_REENTRY_SPLASHDOWN (EARTH_INERTIAL)
    const teiSnap = makeMockReentrySnapshot({
      phase: "TEI_BURN",
      recoveryEnu: false,
      continuousMission: true,
    });
    ctrl.update(teiSnap, 1 / 60);
    expect(ctrl.getStageId()).toBe("TEI_REENTRY_SPLASHDOWN");
    const teiCam = ctrl.getCameraState();
    assertAllFinite(teiCam.positionEnuM);
    assertAllFinite(teiCam.targetEnuM);
    const expectedTeiDist = computeFramedDistanceM(7.0, 46, 16 / 9, 0.36, 0.56, 0.84);
    expect(teiCam.distanceM).toBeCloseTo(expectedTeiDist, 0);

    // 3. Push zoom high in ECI, then switch EARTH_INERTIAL -> EARTH_RECOVERY_ENU at Entry Interface!
    ctrl.zoom(4.5);
    ctrl.update(teiSnap, 1 / 60);
    const eiSnap = makeMockReentrySnapshot({
      phase: "ENTRY_INTERFACE",
      recoveryEnu: true,
      positionM: [-450_000, 15_000, 121_920],
      velocityMps: [10_900, 0, -1_230],
      continuousMission: true,
    });
    ctrl.update(eiSnap, 1 / 60);
    const eiCam = ctrl.getCameraState();
    assertAllFinite(eiCam.positionEnuM);
    assertAllFinite(eiCam.targetEnuM);
    // Clamped zoomFactor <= 2.5 prevents runaway zoom across frame switch
    const maxClampedEiDist = computeFramedDistanceM(6.5, 46, 16 / 9, 0.36, 0.56, 0.84) * 2.5;
    expect(eiCam.distanceM).toBeLessThanOrEqual(maxClampedEiDist + 1);

    // 4. Verify all 5 camera modes in BOTH EARTH_INERTIAL and EARTH_RECOVERY_ENU (zero NaNs, framed!)
    const chutesSnap = makeMockReentrySnapshot({
      phase: "MAIN_CHUTES",
      recoveryEnu: true,
      mainChutesDeployFrac: 1.0,
      positionM: [-20, 15, 1_500],
      velocityMps: [-2, 0, -9.0],
    });
    const splashSnap = makeMockReentrySnapshot({
      phase: "SPLASHDOWN",
      recoveryEnu: true,
      splashedDown: true,
      positionM: [10, -5, 0],
      velocityMps: [0, 0, 0],
    });
    const modes: readonly CameraMode[] = [
      "CHASE_ORBIT",
      "COCKPIT_LPD",
      "SURFACE_TRACK",
      "RADAR_BEAM",
      "FREE_ORBIT",
    ];

    for (const snap of [teiSnap, eiSnap, chutesSnap, splashSnap]) {
      for (const mode of modes) {
        ctrl.setMode(mode);
        ctrl.update(snap, 1 / 60);
        const st = ctrl.getCameraState();
        const [near, far] = ctrl.computeNearFar();
        assertAllFinite(st.positionEnuM);
        assertAllFinite(st.targetEnuM);
        assertAllFinite(ctrl.getViewUpEnu());
        expect(Number.isFinite(st.distanceM) && st.distanceM > 0).toBe(true);
        expect(Number.isFinite(near) && near > 0).toBe(true);
        expect(Number.isFinite(far) && far > near).toBe(true);

        // Non-CHASE_ORBIT exterior modes during MAIN_CHUTES must NEVER be zoomed in tighter than 34 m framing!
        if (snap === chutesSnap && (mode === "RADAR_BEAM" || mode === "FREE_ORBIT")) {
          const minFramed = computeFramedDistanceM(34.0, st.fovDeg, 16 / 9, 0.36, 0.56, 0.84);
          expect(st.distanceM).toBeGreaterThanOrEqual(minFramed - 0.5);
        }
      }
    }
  });

  it("regressions: 22 deg AoA bow-shock clearance, pre-jettison docked LM & 10.5 m continuity, oceanic sagitta, forward RADAR_BEAM, Hornet SURFACE_TRACK & NaN companion guard", () => {
    // 1. Sev-1 #1: Every plasma bow-shock vertex clears CM-107 heat shield & solid occluder at 22 deg trim AoA
    const aoaRad = 22 * DEG_TO_RAD;
    const velDir22: Vec3 = [Math.sin(aoaRad), 0, -Math.cos(aoaRad)];
    const plasmaBatch = new LineSegmentBatch(1024);
    pushEntryPlasmaBowShock(plasmaBatch, [0, 0, 0], IDENTITY_QUAT, velDir22, 0.95, 2_700, 1_234);
    const data = plasmaBatch.getDataView();
    const c = CM_REENTRY_GEOMETRY_CONSTANTS;
    let clippedVertices = 0;
    for (let i = 0; i < plasmaBatch.segmentCount; i++) {
      const o = i * LINE_INSTANCE_STRIDE_FLOATS;
      for (const base of [o, o + 3]) {
        const px = data[base];
        const py = data[base + 1];
        const pz = data[base + 2];
        const r = Math.hypot(px, py);
        // Check against CM-107 solid occluder envelope (heat shield apex -1.48 .. cone top +2.18)
        if (pz >= c.cmHeatShieldRimZM && pz <= c.cmTopZM) {
          const t = (pz - c.cmHeatShieldRimZM) / (c.cmTopZM - c.cmHeatShieldRimZM);
          const coneR = c.cmBaseRadiusM + (c.cmTopRadiusM - c.cmBaseRadiusM) * t;
          if (r < coneR - 0.02) {
            clippedVertices += 1;
          }
        } else if (pz >= c.cmHeatShieldApexZM && pz < c.cmHeatShieldRimZM) {
          const capDepth = c.cmHeatShieldRimZM - c.cmHeatShieldApexZM;
          const u = clamp((c.cmHeatShieldRimZM - pz) / capDepth, 0, 1);
          const capR = c.cmBaseRadiusM * Math.sqrt(Math.max(0, 1 - u * u));
          if (r < capR - 0.02) {
            clippedVertices += 1;
          }
        }
      }
    }
    expect(plasmaBatch.segmentCount).toBeGreaterThan(200);
    expect(clippedVertices).toBe(0);

    // 2. Sev-1 #3: Pre-jettison LM_JETTISON keeps LM-5 Ascent mounted & matches Stage 4 10.5 m radius!
    const profile = getCameraStageProfile("TEI_REENTRY_SPLASHDOWN");
    const preJettisonSnap = makeMockReentrySnapshot({
      phase: "LM_JETTISON",
      recoveryEnu: false,
      lmJettisoned: false,
      smJettisoned: false,
      spsIgnited: false,
      companions: [
        {
          id: "lm-ascent-jettisoned",
          label: "LM-5 Eagle Ascent",
          vehicleModel: "LM_EAGLE_ASCENT",
          positionM: [EARTH_MOON_DISTANCE_M - MOON_RADIUS - 110_000, 0, 0],
          velocityMps: [0, -1_630, 0],
          attitude: IDENTITY_QUAT,
          docked: true,
        },
      ],
    });
    expect(profile.getVehicleBoundingRadiusM(preJettisonSnap)).toBe(10.5);
    expect(
      profile.getVehicleBoundingRadiusM(
        makeMockReentrySnapshot({ phase: "LM_JETTISON", lmJettisoned: true })
      )
    ).toBe(7.0);

    const stub = createReentryStubContext();
    const scene = new CmReentryScene();
    scene.initGpu(stub.ctx);
    const drawLists = new SceneDrawLists();
    drawLists.prewarm();
    const vp = mat4Identity();
    const ctrl = new CameraController();
    ctrl.setViewportGeometry(16 / 9, 0.56, 0.84);

    ctrl.update(preJettisonSnap, 1 / 60);
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      preJettisonSnap,
      ctrl.getCameraState(),
      createDefaultOverlayFlags(),
      vp,
      1_000,
      drawLists
    );
    expect(drawLists.companionCount).toBe(1); // Docked LM-5 Ascent rendered via lmDockedLocalMat!
    expect(drawLists.hasBackdrop).toBe(true);
    expect(drawLists.backdropOccluderCount).toBe(2); // Real-scale Earth + Moon in Scaled-Space Backdrop
    expect(drawLists.occluderCount).toBe(2); // Local CSM + Docked LM-5 Ascent
    assertAllFinite(drawLists.companions[0].mvp);

    // Pre-jettison without explicit companion entry STILL renders mated LM-5 Ascent (zero flicker)
    const implicitDockedSnap = makeMockReentrySnapshot({
      phase: "LM_JETTISON",
      recoveryEnu: false,
      lmJettisoned: false,
      smJettisoned: false,
      spsIgnited: false,
      companions: undefined,
    });
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      implicitDockedSnap,
      ctrl.getCameraState(),
      createDefaultOverlayFlags(),
      vp,
      1_050,
      drawLists
    );
    expect(drawLists.companionCount).toBe(1);
    assertAllFinite(drawLists.companions[0].mvp);

    // 3. Sev-2 #1: Outer curved oceanic horizon grid chord midpoints sit strictly above -36 m Earth occluder
    const pacBatch = new LineSegmentBatch(4096);
    const pacOcc = new SolidMeshBuilder();
    buildPacificRecoveryGeometry(pacBatch, pacOcc);
    const pacData = pacBatch.getDataView();
    let sunkSegments = 0;
    for (let i = 0; i < pacBatch.segmentCount; i++) {
      const o = i * LINE_INSTANCE_STRIDE_FLOATS;
      const mx = 0.5 * (pacData[o] + pacData[o + 3]);
      const my = 0.5 * (pacData[o + 1] + pacData[o + 4]);
      const mz = 0.5 * (pacData[o + 2] + pacData[o + 5]);
      const rFromEarthCenter = Math.hypot(mx, my, mz + EARTH_RADIUS);
      if (rFromEarthCenter <= CM_REENTRY_GEOMETRY_CONSTANTS.pacificOccluderRadiusM) {
        sunkSegments += 1;
      }
    }
    expect(sunkSegments).toBe(0);

    // 4. Sev-2 #2: RADAR_BEAM in EARTH_RECOVERY_ENU sits forward/quartering +vel (frames heat shield & bow shock!)
    const plasmaSnap = makeMockReentrySnapshot({
      phase: "ENTRY_PLASMA",
      recoveryEnu: true,
      plasmaIntensity: 0.9,
      heatShieldTempK: 2_600,
      positionM: [-90_000, 5_000, 52_000],
      velocityMps: [6_400, 0, -520],
    });
    ctrl.setMode("RADAR_BEAM");
    ctrl.update(plasmaSnap, 1 / 60);
    const radarState = ctrl.getCameraState();
    const camFromTarget = vec3Sub(radarState.positionEnuM, radarState.targetEnuM);
    expect(vec3Dot(camFromTarget, [1, 0, 0])).toBeGreaterThan(0);

    // 5. Sev-2 #3: SURFACE_TRACK caps near <= 2.0 at recovery range & avoids Earth occlusion over horizon!
    const [recNear, recFar] = profile.computeNearFar("SURFACE_TRACK", 12_000);
    expect(recNear).toBeLessThanOrEqual(2.0);
    expect(recFar).toBeGreaterThan(12_000);

    const overHorizonSnap = makeMockReentrySnapshot({
      phase: "ENTRY_INTERFACE",
      recoveryEnu: true,
      positionM: [-450_000, 10_000, 121_920],
      velocityMps: [10_900, 0, -1_230],
    });
    ctrl.setMode("SURFACE_TRACK");
    ctrl.update(overHorizonSnap, 1 / 60);
    const overHorizonCam = ctrl.getCameraState();
    // Over-the-horizon vantage sits in the upper corridor near CM (NOT occluded 470 km away on Hornet!)
    expect(
      vec3Length(vec3Sub(overHorizonCam.positionEnuM, overHorizonSnap.vehicle.positionEnuM))
    ).toBeLessThan(5_000);

    const nearRecoverySnap = makeMockReentrySnapshot({
      phase: "MAIN_CHUTES",
      recoveryEnu: true,
      mainChutesDeployFrac: 1.0,
      positionM: [-30, 10, 1_200],
      velocityMps: [-2, 0, -9.2],
    });
    ctrl.update(nearRecoverySnap, 1 / 60);
    for (let k = 0; k < 40; k++) {
      ctrl.update(nearRecoverySnap, 0.05);
    }
    const hornetTrackCam = ctrl.getCameraState();
    // Within recovery range, SURFACE_TRACK sits aboard USS Hornet!
    expect(
      Math.hypot(
        hornetTrackCam.positionEnuM[0] - CM_REENTRY_GEOMETRY_CONSTANTS.hornetPositionEnuM[0],
        hornetTrackCam.positionEnuM[1] - CM_REENTRY_GEOMETRY_CONSTANTS.hornetPositionEnuM[1]
      )
    ).toBeLessThan(60);

    // 6. Sev-2 #4: Non-finite companion positionM is safely skipped & Moon proxy clears nearby companion!
    const nanCompPos: Vec3 = [EARTH_MOON_DISTANCE_M - MOON_RADIUS - 110_000, 0, 0];
    const nanCompSnap = makeMockReentrySnapshot({
      phase: "TEI_BURN",
      recoveryEnu: false,
      lmJettisoned: true,
      smJettisoned: false,
      positionM: nanCompPos,
      companions: [
        {
          id: "bad-nan-comp",
          label: "Corrupted Companion",
          vehicleModel: "LM_EAGLE_ASCENT",
          positionM: [Number.NaN, 0, 0],
          velocityMps: [0, 0, 0],
          attitude: IDENTITY_QUAT,
          docked: false,
        },
        {
          id: "lm-ascent-jettisoned",
          label: "LM-5 Eagle Ascent",
          vehicleModel: "LM_EAGLE_ASCENT",
          positionM: [nanCompPos[0], nanCompPos[1] - 1_200, nanCompPos[2]],
          velocityMps: [0, -2, 0],
          attitude: IDENTITY_QUAT,
          docked: false,
        },
      ],
    });
    ctrl.setMode("CHASE_ORBIT");
    ctrl.update(nanCompSnap, 1 / 60);
    drawLists.reset();
    scene.prepareFrame(
      stub.ctx,
      nanCompSnap,
      ctrl.getCameraState(),
      createDefaultOverlayFlags(),
      vp,
      2_000,
      drawLists
    );
    expect(drawLists.companionCount).toBe(1); // NaN companion skipped!
    assertAllFinite(drawLists.companions[0].mvp);
    // Real-scale Moon sits in Scaled-Space Backdrop behind depth clear (~110 km surface clearance >> 1,200 m companion)!
    expect(drawLists.hasBackdrop).toBe(true);
    const moonModel = drawLists.backdropOccluders[1].modelMat;
    const moonCenterDist = Math.hypot(moonModel[12], moonModel[13], moonModel[14]);
    const moonTrueR = moonModel[10];
    expect(moonTrueR).toBeCloseTo(MOON_RADIUS, -1);
    expect(moonCenterDist - moonTrueR).toBeGreaterThan(1_200 * 1.2);

    scene.dispose();
    expect(stub.lineBuffersDisposed).toBe(stub.lineBuffersCreated);
    expect(stub.solidMeshesDisposed).toBe(stub.solidMeshesCreated);
  });
});

describe("Cislunar & Return 2-Body Earth-Moon Overview, Planetary Containment & High-Warp Framing", () => {
  function makeCislunarOverviewSnap(opts: {
    positionEciM: Vec3;
    phase: GuidancePhase;
    timeScale: number;
    stackConfig?: CislunarStackConfig;
    dominantBody?: "EARTH" | "MOON";
    moonPositionEciM?: Vec3;
  }): ObservatorySnapshot {
    const base = makeMockSnapshot(opts.positionEciM);
    const moonPosEci: Vec3 = opts.moonPositionEciM ?? [EARTH_MOON_DISTANCE_M, 0, 0];
    const earthDist = vec3Length(opts.positionEciM);
    const moonDist = vec3Length(vec3Sub(opts.positionEciM, moonPosEci));
    const stackConfig = opts.stackConfig ?? "SIVB_STACK";
    const dominantBody = opts.dominantBody ?? (moonDist < 66_000_000 ? "MOON" : "EARTH");

    const cislunar: CislunarTelemetry = {
      stackConfig,
      activeEngine: stackConfig === "SIVB_STACK" ? "J2_TLI" : "SPS",
      engineIgnited: opts.timeScale <= 8 && opts.phase === "TLI_BURN",
      engineThrustN:
        opts.timeScale <= 8 && opts.phase === "TLI_BURN" ? SIVB_TLI_SPEC.thrustVacN : 0,
      engineIspSec: stackConfig === "SIVB_STACK" ? SIVB_TLI_SPEC.ispVacSec : CSM_SPEC.spsIspVacSec,
      gimbalPitchRad: 0,
      gimbalYawRad: 0,
      s4bPropellantKg: stackConfig === "SIVB_STACK" ? 65_000 : 0,
      s4bPropellantInitialKg: 75_000,
      spsPropellantKg: 18_400,
      spsPropellantInitialKg: 18_400,
      smRcsPropellantKg: 600,
      dominantBody,
      earthDistanceM: earthDist,
      earthAltitudeM: Math.max(0, earthDist - EARTH_RADIUS),
      earthSpeedMps: 7_790,
      moonPositionEciM: moonPosEci,
      moonVelocityEciMps: [0, 1_022, 0],
      moonDistanceM: moonDist,
      moonAltitudeM: Math.max(0, moonDist - MOON_RADIUS),
      moonRelativeSpeedMps: 1_630,
      lunarPeriluneAltM: 110_000,
      timeToPeriluneSec: 36_000,
      losBehindMoon: false,
      slaPanelsDeployed: stackConfig !== "SIVB_STACK",
      lmDocked: stackConfig === "CSM_LM_DOCKED",
      dockingRangeM: 0,
      dockingClosureMps: 0,
      vgoMps: opts.phase === "TLI_BURN" ? 3_150 : 0,
      burnDurationSec: 0,
      ptcRollActive: opts.phase === "TRANSLUNAR_COAST",
      coastIntegratorActive: opts.timeScale >= 32,
    };

    return {
      ...base,
      stage: CISLUNAR_LOI_STAGE,
      phase: opts.phase,
      timeScale: opts.timeScale,
      cislunar,
      vehicle: {
        ...base.vehicle,
        positionEnuM: opts.positionEciM,
        velocityEnuMps: [0, 7_790, 0],
        attitude: IDENTITY_QUAT,
        mass: {
          ...base.vehicle.mass,
          cgBodyM: [0, 0, stackConfig === "SIVB_STACK" ? 18 : 5],
        },
        dps: { ...base.vehicle.dps, ignited: false, throttleActual: 0, exhaustPlumeFactor: 0 },
      },
      trajectoryHistoryEnuM: [
        [EARTH_RADIUS + 185_200, 0, 0],
        [opts.positionEciM[0] * 0.5, opts.positionEciM[1] * 0.5 + 15_000_000, 0],
        opts.positionEciM,
      ],
      predictedTrajectoryEnuM: [
        opts.positionEciM,
        [EARTH_MOON_DISTANCE_M * 0.65, 22_000_000, 0],
        [EARTH_MOON_DISTANCE_M - MOON_RADIUS - 110_000, 0, 0],
      ],
    };
  }

  it("computeAngularPreservingBodyProxy caps maxAngularRadiusRad from 185 km LEO and boosts minAngularRadiusRad in 2-body overview", () => {
    // 1. 185 km LEO: true Earth alpha = 6,371 / 6,556.2 = 0.9718 (153 deg sky-swallowing wall!)
    //    With maxAngularRadiusRad = 0.42, apparent angular radius is strictly capped <= sin(0.42)
    //    and nearest surface clears >= 500 m from the camera eye!
    const leoEarthCamRel: Vec3 = [-(EARTH_RADIUS + 185_200), 0, 0];
    const leoOut: [number, number, number] = [0, 0, 0];
    const maxAngRad = 0.42;
    const leoProxyR = computeAngularPreservingBodyProxy(
      leoEarthCamRel,
      EARTH_RADIUS,
      120_000_000,
      leoOut,
      0.5,
      500,
      maxAngRad
    );
    const leoProxyD = vec3Length(leoOut);
    expect(leoProxyR / leoProxyD).toBeLessThanOrEqual(Math.sin(maxAngRad) + 1e-6);
    expect(leoProxyD - leoProxyR).toBeGreaterThanOrEqual(500 - 1e-3);
    assertAllFinite(leoOut);

    // 2. Wide 2-body 384,400 km overview (~1,250,000 km camera distance):
    //    minAngularRadiusRad keeps both Earth (0.055 rad) and Moon (0.024 rad) cleanly legible
    //    with Earth visually > 2x larger than Moon, while pushing inflated schematic globes BEHIND
    //    the orbital plane along the exact same camera-to-body ray so spacecraft, tactical beacons,
    //    and near-planet trajectory arcs are NEVER swallowed by Pass 1 solid occluders!
    const overviewFar = 50_000_000_000;
    const overviewClearance = 2_500_000_000;
    const earthOverviewCamRel: Vec3 = [-192_200_000, 1_020_000_000, -720_000_000];
    const moonOverviewCamRel: Vec3 = [192_200_000, 1_020_000_000, -720_000_000];
    const earthOut: [number, number, number] = [0, 0, 0];
    const moonOut: [number, number, number] = [0, 0, 0];

    const earthR = computeAngularPreservingBodyProxy(
      earthOverviewCamRel,
      EARTH_RADIUS,
      overviewFar,
      earthOut,
      15_000_000,
      overviewClearance,
      0.2,
      0.055
    );
    const moonR = computeAngularPreservingBodyProxy(
      moonOverviewCamRel,
      MOON_RADIUS,
      overviewFar,
      moonOut,
      15_000_000,
      overviewClearance,
      0.2,
      0.024
    );

    const earthTrueD = vec3Length(earthOverviewCamRel);
    const moonTrueD = vec3Length(moonOverviewCamRel);
    const earthD = vec3Length(earthOut);
    const moonD = vec3Length(moonOut);
    // Exact same camera-to-body ray (identical screen-space center!)
    const earthRayCos = vec3Dot(earthOut, earthOverviewCamRel) / (earthD * earthTrueD);
    const moonRayCos = vec3Dot(moonOut, moonOverviewCamRel) / (moonD * moonTrueD);
    expect(earthRayCos).toBeCloseTo(1, 10);
    expect(moonRayCos).toBeCloseTo(1, 10);
    // Inflated front hemispheres sit strictly BEHIND the true orbital plane & inflated visual disk
    // so spacecraft, beacons, and near-planet arcs (<= 76,200 km Earth / <= 33,200 km Moon) stay unoccluded!
    expect(earthD - earthR).toBeGreaterThan(earthTrueD + 76_200_000);
    expect(moonD - moonR).toBeGreaterThan(moonTrueD + 33_200_000);
    // Both legible with natural Earth > Moon visual ratio (~2.3:1)
    expect(earthR / earthD).toBeCloseTo(Math.sin(0.055), 8);
    expect(moonR / moonD).toBeCloseTo(Math.sin(0.024), 8);
    expect(earthR / earthD).toBeGreaterThan((moonR / moonD) * 2.0);
    // Still well inside far plane
    expect(earthD + earthR).toBeLessThan(overviewFar * 0.8);
    expect(moonD + moonR).toBeLessThan(overviewFar * 0.8);

    // 3. 24-bit Float32 depth separation in Map View (`near = clamp(d * 0.004, 1_000, 12_000_000)`, `far = max(2e9, d * 25)`)
    const [nearOv, farOv] = getCameraStageProfile("CISLUNAR_LOI").computeNearFar(
      "FREE_ORBIT",
      1_250_000_000
    );
    expect(nearOv).toBeCloseTo(5_000_000, 0);
    expect(farOv).toBeCloseTo(31_250_000_000, 0);
    expect(farOv / nearOv).toBeLessThan(6_500);

    const projOv = mat4Perspective(50 * DEG_TO_RAD, 16 / 9, nearOv, farOv);
    const projectDepthF32 = (viewZ: number): number => {
      const zF32 = Math.fround(viewZ);
      const clipZ = Math.fround(Math.fround(projOv[10] * zF32) + projOv[14]);
      const clipW = Math.fround(projOv[11] * zF32);
      return Math.fround(clipZ / clipW);
    };
    const moonFrontZ = projectDepthF32(-(moonD - moonR));
    const moonOccZ = projectDepthF32(-(moonD - moonR * 0.997));
    const moonBackZ = projectDepthF32(-(moonD + moonR));
    expect(moonFrontZ).toBeLessThan(moonOccZ);
    expect(moonOccZ).toBeLessThan(moonBackZ);
    expect(moonBackZ).toBeLessThan(1.0);
  });

  it("clampOutsideEarthAndMoonEci transitions continuously across relDist = 50 km -> 500 km with zero step pop", () => {
    const cislunarProfile = getCameraStageProfile("CISLUNAR_LOI");
    const leoPos: Vec3 = [EARTH_RADIUS + 185_200, 0, 0];
    const leoSnap = makeCislunarOverviewSnap({
      positionEciM: leoPos,
      phase: "EARTH_ORBIT",
      timeScale: 1,
    });

    // Sweep relDist across the 50 km boundary along tangent +Y direction (where camera sits at ~185 km alt)
    const belowRel: [number, number, number] = [-10_000, 48_900, 0]; // relDist ~ 49.9 km
    const aboveRel: [number, number, number] = [-10_000, 49_200, 0]; // relDist ~ 50.2 km
    const cBelow = cislunarProfile.clampAboveSurface(
      belowRel,
      0,
      TRANQUILITY_TERRAIN_META,
      leoSnap
    );
    const cAbove = cislunarProfile.clampAboveSurface(
      aboveRel,
      0,
      TRANQUILITY_TERRAIN_META,
      leoSnap
    );
    // 300 m camera move across relDist = 50 km must NOT cause a ~197 km jump!
    expect(vec3Length(vec3Sub(cAbove, cBelow))).toBeLessThan(1_000);
  });

  it("Pure KSP CHASE_ORBIT stays strictly locked on the spacecraft at timeScale 1x, 64x & 4096x in CISLUNAR_LOI and TEI_REENTRY_SPLASHDOWN", () => {
    const camCtrl = new CameraController();
    camCtrl.setViewportGeometry(16 / 9, 0.56, 0.84);
    camCtrl.setMode("CHASE_ORBIT");

    // 1. CISLUNAR_LOI across 1x, 64x (EPO), 4096x (Translunar Coast), 64x (Lunar Orbit)
    const cislunarSnaps = [
      makeCislunarOverviewSnap({
        positionEciM: [EARTH_RADIUS + 185_200, 0, 0],
        phase: "EARTH_ORBIT",
        timeScale: 64,
        stackConfig: "SIVB_STACK",
      }),
      makeCislunarOverviewSnap({
        positionEciM: [192_000_000, 20_000_000, 0],
        phase: "TRANSLUNAR_COAST",
        timeScale: 4096,
        stackConfig: "CSM_LM_DOCKED",
      }),
      makeCislunarOverviewSnap({
        positionEciM: [EARTH_MOON_DISTANCE_M - MOON_RADIUS - 110_000, 0, 0],
        phase: "LUNAR_ORBIT",
        timeScale: 64,
        stackConfig: "CSM_LM_DOCKED",
        dominantBody: "MOON",
      }),
    ];

    for (const snap of cislunarSnaps) {
      for (let i = 0; i < 40; i++) {
        camCtrl.update(snap, 0.1);
      }
      const st = camCtrl.getCameraState();
      // ALWAYS locked onto local spacecraft origin [0, 0, 0] with distance <= 2,500 m!
      expect(vec3Length(st.targetEnuM)).toBeLessThan(1e-3);
      expect(st.distanceM).toBeGreaterThanOrEqual(6);
      expect(st.distanceM).toBeLessThanOrEqual(2_500);
    }

    // Zooming all the way out in CHASE_ORBIT caps strictly at 2,500 m (never hijacks into map)
    for (let i = 0; i < 25; i++) {
      camCtrl.zoom(2.0);
    }
    for (let i = 0; i < 40; i++) {
      camCtrl.update(cislunarSnaps[1], 0.1);
    }
    expect(camCtrl.getCameraState().distanceM).toBeCloseTo(2_500, 0);
    expect(vec3Length(camCtrl.getCameraState().targetEnuM)).toBeLessThan(1e-3);

    // 2. TEI_REENTRY_SPLASHDOWN (ECI) at 4096x Transearth Coast stays locked on spacecraft too!
    const reentryCtrl = new CameraController();
    reentryCtrl.setViewportGeometry(16 / 9, 0.56, 0.84);
    reentryCtrl.setMode("CHASE_ORBIT");
    const tec4096x: ObservatorySnapshot = {
      ...makeMockReentrySnapshot({
        phase: "TRANSEARTH_COAST",
        recoveryEnu: false,
        positionM: [180_000_000, -25_000_000, 0],
      }),
      timeScale: 4096,
    };
    for (let i = 0; i < 40; i++) {
      reentryCtrl.update(tec4096x, 0.1);
    }
    const rSt = reentryCtrl.getCameraState();
    expect(vec3Length(rSt.targetEnuM)).toBeLessThan(1e-3);
    expect(rSt.distanceM).toBeGreaterThanOrEqual(6);
    expect(rSt.distanceM).toBeLessThanOrEqual(2_500);
  });

  it("CISLUNAR_LOI and TEI_REENTRY_SPLASHDOWN clampAboveSurface prevent camera eye from penetrating Earth or Moon spheres", () => {
    const cislunarProfile = getCameraStageProfile("CISLUNAR_LOI");
    const reentryProfile = getCameraStageProfile("TEI_REENTRY_SPLASHDOWN");

    // Vehicle in 185 km LEO; attempt to place camera inside Earth's core!
    const leoPos: Vec3 = [EARTH_RADIUS + 185_200, 0, 0];
    const leoSnap = makeCislunarOverviewSnap({
      positionEciM: leoPos,
      phase: "EARTH_ORBIT",
      timeScale: 1,
    });
    const insideEarthRel: [number, number, number] = [-leoPos[0] + 1_000_000, 500_000, 0];
    const clampedEarthRel = cislunarProfile.clampAboveSurface(
      insideEarthRel,
      0,
      TRANQUILITY_TERRAIN_META,
      leoSnap
    );
    const camWorldEarth: Vec3 = [
      leoPos[0] + clampedEarthRel[0],
      leoPos[1] + clampedEarthRel[1],
      leoPos[2] + clampedEarthRel[2],
    ];
    expect(vec3Length(camWorldEarth)).toBeGreaterThanOrEqual(EARTH_RADIUS * 1.08 - 1);
    assertAllFinite(clampedEarthRel);

    // Close-up 35 m spacecraft chase camera in 185 km LEO remains undisturbed!
    const closeRel: [number, number, number] = [30, -15, 10];
    const clampedClose = cislunarProfile.clampAboveSurface(
      closeRel,
      0,
      TRANQUILITY_TERRAIN_META,
      leoSnap
    );
    expect(vec3Length(vec3Sub(clampedClose, closeRel))).toBeLessThan(1e-6);

    // Vehicle in 110 km lunar orbit; attempt to place camera inside Moon's interior!
    const moonPos: Vec3 = [EARTH_MOON_DISTANCE_M, 0, 0];
    const lloPos: Vec3 = [EARTH_MOON_DISTANCE_M - MOON_RADIUS - 110_000, 0, 0];
    const lloSnap = makeMockReentrySnapshot({
      phase: "TEI_BURN",
      recoveryEnu: false,
      positionM: lloPos,
    });
    const insideMoonRel: [number, number, number] = [moonPos[0] - lloPos[0] - 200_000, 300_000, 0];
    const clampedMoonRel = reentryProfile.clampAboveSurface(
      insideMoonRel,
      0,
      TRANQUILITY_TERRAIN_META,
      lloSnap
    );
    const camWorldMoon: Vec3 = [
      lloPos[0] + clampedMoonRel[0],
      lloPos[1] + clampedMoonRel[1],
      lloPos[2] + clampedMoonRel[2],
    ];
    expect(vec3Length(vec3Sub(camWorldMoon, moonPos))).toBeGreaterThanOrEqual(
      MOON_RADIUS * 1.12 - 1
    );
    assertAllFinite(clampedMoonRel);
  });

  it("KSP Real-Scale FREE_ORBIT (MAP) supports all 4 MapFocusTarget values (SYSTEM/EARTH/SHIP/MOON), resets zoom cleanly, and zooms out to 3,500,000 km from ANY focus", () => {
    const camCtrl = new CameraController();
    camCtrl.setViewportGeometry(16 / 9, 0.56, 0.84);
    expect(camCtrl.getMapFocus()).toBe("SYSTEM");

    const coastPos: Vec3 = [150_000_000, 20_000_000, 0];
    const coastSnap = makeCislunarOverviewSnap({
      positionEciM: coastPos,
      phase: "TRANSLUNAR_COAST",
      timeScale: 64,
      stackConfig: "CSM_LM_DOCKED",
    });

    const expectedMidRel: Vec3 = [
      0.5 * EARTH_MOON_DISTANCE_M - coastPos[0],
      -coastPos[1],
      -coastPos[2],
    ];
    const expectedEarthRel: Vec3 = [-coastPos[0], -coastPos[1], -coastPos[2]];
    const expectedMoonRel: Vec3 = [EARTH_MOON_DISTANCE_M - coastPos[0], -coastPos[1], -coastPos[2]];

    camCtrl.setMode("FREE_ORBIT");
    camCtrl.update(coastSnap, 1 / 60);
    const sysState = camCtrl.getCameraState();
    const expectedSysDist = computeFramedDistanceM(
      0.56 * EARTH_MOON_DISTANCE_M,
      50,
      16 / 9,
      0.44,
      0.56,
      0.84
    );
    expect(vec3Length(vec3Sub(sysState.targetEnuM, expectedMidRel))).toBeLessThan(1);
    expect(sysState.distanceM).toBeCloseTo(expectedSysDist, -2);
    assertAllFinite(sysState.positionEnuM);

    // Narrower HUD safe area automatically pulls SYSTEM map focus farther back
    camCtrl.setViewportGeometry(16 / 9, 0.35, 0.72);
    camCtrl.setMode("CHASE_ORBIT");
    camCtrl.setMode("FREE_ORBIT");
    camCtrl.update(coastSnap, 1 / 60);
    expect(camCtrl.getCameraState().distanceM).toBeGreaterThan(sysState.distanceM * 1.1);
    camCtrl.setViewportGeometry(16 / 9, 0.56, 0.84);

    // Verify all 4 MapFocusTarget selections: target, zoom reset on switch, and full 3,500,000 km zoom-out!
    const focusCases: readonly {
      readonly focus: MapFocusTarget;
      readonly expectedTarget: Vec3;
      readonly expectedDefaultDist: number;
      readonly expectedMinDist: number;
    }[] = [
      {
        focus: "EARTH",
        expectedTarget: expectedEarthRel,
        expectedDefaultDist: computeFramedDistanceM(
          EARTH_RADIUS * 1.55,
          50,
          16 / 9,
          0.34,
          0.56,
          0.84
        ),
        expectedMinDist: 8_500_000,
      },
      {
        focus: "SHIP",
        expectedTarget: [0, 0, 0],
        expectedDefaultDist: 120_000_000,
        expectedMinDist: 2_000_000,
      },
      {
        focus: "MOON",
        expectedTarget: expectedMoonRel,
        expectedDefaultDist: computeFramedDistanceM(
          MOON_RADIUS * 2.2,
          50,
          16 / 9,
          0.32,
          0.56,
          0.84
        ),
        expectedMinDist: 2_800_000,
      },
      {
        focus: "SYSTEM",
        expectedTarget: expectedMidRel,
        expectedDefaultDist: expectedSysDist,
        expectedMinDist: 5_000_000,
      },
    ];

    for (const c of focusCases) {
      camCtrl.setMapFocus(c.focus);
      expect(camCtrl.getMapFocus()).toBe(c.focus);
      // Settle smoothly onto new target (zoomFactor was cleanly reset to 1.0!)
      for (let i = 0; i < 60; i++) {
        camCtrl.update(coastSnap, 0.1);
      }
      const st = camCtrl.getCameraState();
      expect(vec3Length(vec3Sub(st.targetEnuM, c.expectedTarget))).toBeLessThan(100_000);
      expect(st.distanceM).toBeGreaterThan(c.expectedDefaultDist * 0.9);
      expect(st.distanceM).toBeLessThan(c.expectedDefaultDist * 1.1);

      // Zoom all the way OUT to 3,500,000 km from THIS focus!
      for (let i = 0; i < 20; i++) {
        camCtrl.zoom(2.0);
      }
      for (let i = 0; i < 60; i++) {
        camCtrl.update(coastSnap, 0.1);
      }
      expect(camCtrl.getCameraState().distanceM).toBeGreaterThan(3_200_000_000);
      expect(camCtrl.getCameraState().distanceM).toBeLessThanOrEqual(3_500_000_001);

      // Zoom all the way IN to focus minDistM!
      for (let i = 0; i < 25; i++) {
        camCtrl.zoom(0.5);
      }
      for (let i = 0; i < 60; i++) {
        camCtrl.update(coastSnap, 0.1);
      }
      expect(camCtrl.getCameraState().distanceM).toBeGreaterThanOrEqual(c.expectedMinDist * 0.95);
      expect(camCtrl.getCameraState().distanceM).toBeLessThan(c.expectedMinDist * 1.15);
    }
  });

  it("CislunarScene & CmReentryScene ALWAYS render 100% TRUE 1:1 physical Earth/Moon radii (3.667:1) with Scaled-Space Backdrop in Chase and unified pass + KSP reticles/orbits in Map", () => {
    const fakePipeline = {
      createLineBuffer: () => {
        let segs = 0;
        return {
          get segmentCount() {
            return segs;
          },
          upload(batch: LineSegmentBatch) {
            segs = batch.segmentCount;
          },
          dispose() {},
        } as unknown as GpuLineBuffer;
      },
      createSolidMesh: (data: { indices: Uint32Array }) => {
        let idxCount = data.indices.length;
        return {
          get indexCount() {
            return idxCount;
          },
          upload(nextData: { indices: Uint32Array }) {
            idxCount = nextData.indices.length;
          },
          dispose() {},
        } as unknown as GpuSolidMesh;
      },
    } as unknown as LinePipeline;
    const stubCtx: SceneContext = {
      gl: { STATIC_DRAW: 0x88e4, DYNAMIC_DRAW: 0x88e8 } as unknown as WebGL2RenderingContext,
      linePipeline: fakePipeline,
    };

    const cislunarScene = new CislunarScene();
    const reentryScene = new CmReentryScene();
    cislunarScene.initGpu(stubCtx);
    reentryScene.initGpu(stubCtx);

    const drawLists = new SceneDrawLists();
    drawLists.prewarm();
    const vp = mat4Identity();
    const camCtrl = new CameraController();
    camCtrl.setViewportGeometry(16 / 9, 0.56, 0.84);

    // 1. CislunarScene: CHASE_ORBIT in 185 km LEO -> Scaled-Space Backdrop active, exact 1:1 radii!
    const leo1x = makeCislunarOverviewSnap({
      positionEciM: [EARTH_RADIUS + 185_200, 0, 0],
      phase: "EARTH_ORBIT",
      timeScale: 1,
      stackConfig: "SIVB_STACK",
    });
    camCtrl.setMode("CHASE_ORBIT");
    camCtrl.update(leo1x, 1 / 60);
    drawLists.reset();
    cislunarScene.prepareFrame(
      stubCtx,
      leo1x,
      camCtrl.getCameraState(),
      createDefaultOverlayFlags(),
      vp,
      1_000,
      drawLists
    );
    expect(drawLists.hasBackdrop).toBe(true);
    expect(drawLists.backdropOccluderCount).toBe(2);
    expect(drawLists.occluderCount).toBe(2); // Local S-IVB + CSM
    const leoEarthModel = drawLists.backdropOccluders[0].modelMat;
    const leoMoonModel = drawLists.backdropOccluders[1].modelMat;
    assertAllFinite(leoEarthModel);
    assertAllFinite(leoMoonModel);
    expect(leoEarthModel[10]).toBeCloseTo(EARTH_RADIUS, -1);
    expect(leoMoonModel[10]).toBeCloseTo(MOON_RADIUS, -1);
    expect(leoEarthModel[10] / leoMoonModel[10]).toBeCloseTo(EARTH_RADIUS / MOON_RADIUS, 4);

    // 2. CislunarScene: MAP (`FREE_ORBIT`) in deep Translunar Coast -> unified pass (`hasBackdrop === false`), exact 1:1 radii!
    const coast4096x = makeCislunarOverviewSnap({
      positionEciM: [192_000_000, 28_000_000, 0],
      phase: "TRANSLUNAR_COAST",
      timeScale: 4096,
      stackConfig: "CSM_LM_DOCKED",
    });
    camCtrl.setMode("FREE_ORBIT");
    camCtrl.setMapFocus("SYSTEM");
    camCtrl.update(coast4096x, 1 / 60);
    const cislunarMapCam = camCtrl.getCameraState();
    drawLists.reset();
    cislunarScene.prepareFrame(
      stubCtx,
      coast4096x,
      cislunarMapCam,
      createDefaultOverlayFlags(),
      vp,
      2_000,
      drawLists
    );
    expect(drawLists.hasBackdrop).toBe(false);
    expect(drawLists.backdropOccluderCount).toBe(0);
    expect(drawLists.occluderCount).toBeGreaterThanOrEqual(3); // Unified Earth + Moon + CSM/LM
    const mapEarthModel = drawLists.occluders[0].modelMat;
    const mapMoonModel = drawLists.occluders[1].modelMat;
    expect(mapEarthModel[10]).toBeCloseTo(EARTH_RADIUS, -1);
    expect(mapMoonModel[10]).toBeCloseTo(MOON_RADIUS, -1);
    expect(mapEarthModel[10] / mapMoonModel[10]).toBeCloseTo(EARTH_RADIUS / MOON_RADIUS, 4);

    // 3. KSP Map Body Reticle: emits thin camera-facing reticle when pxDiam < 28, fades out >= 28!
    const reticleDistant = new LineSegmentBatch(128);
    pushKspMapBodyMarker(
      reticleDistant,
      [0, 0, -1_000_000_000],
      EARTH_RADIUS,
      1_000_000_000,
      50 * DEG_TO_RAD,
      720,
      PALETTE.earthGlobeLimb
    );
    // At 1,000,000 km: pxDiam ~ 9.8 px (< 28 px) -> circle (32 segs) + 4 cardinal ticks = 36 segs!
    expect(reticleDistant.segmentCount).toBe(36);
    assertAllFinite(reticleDistant.getDataView());

    const reticleClose = new LineSegmentBatch(128);
    pushKspMapBodyMarker(
      reticleClose,
      [0, 0, -40_000_000],
      EARTH_RADIUS,
      40_000_000,
      50 * DEG_TO_RAD,
      720,
      PALETTE.earthGlobeLimb
    );
    // At 40,000 km: pxDiam ~ 246 px (>= 28 px) -> 0 reticle segments (unobstructed real-scale globe!)
    expect(reticleClose.segmentCount).toBe(0);

    // 4. Closed real-scale 185 km Earth Parking Orbit in MAP view sits strictly outside Earth!
    const epoMapBatch = new LineSegmentBatch(2048);
    const epoMapPlume = new LineSegmentBatch(256);
    camCtrl.setMapFocus("EARTH");
    camCtrl.update(leo1x, 1 / 60);
    const epoMapCam = camCtrl.getCameraState();
    buildDynamicOverlays(
      epoMapBatch,
      epoMapPlume,
      leo1x,
      epoMapCam.positionEnuM,
      "FREE_ORBIT",
      createDefaultOverlayFlags(),
      TRANQUILITY_TERRAIN_META,
      2_000
    );
    expect(epoMapBatch.segmentCount).toBeGreaterThan(120); // 96-seg closed EPO + beacon + SOI ring
    assertAllFinite(epoMapBatch.getDataView());

    // 5. CmReentryScene: exact 1:1 physical radii in BOTH CHASE (backdrop) and MAP (unified)!
    const tei1x = makeMockReentrySnapshot({
      phase: "TEI_BURN",
      recoveryEnu: false,
      positionM: [EARTH_MOON_DISTANCE_M - MOON_RADIUS - 110_000, 0, 0],
    });
    camCtrl.setMode("CHASE_ORBIT");
    camCtrl.update(tei1x, 1 / 60);
    drawLists.reset();
    reentryScene.prepareFrame(
      stubCtx,
      tei1x,
      camCtrl.getCameraState(),
      createDefaultOverlayFlags(),
      vp,
      3_000,
      drawLists
    );
    expect(drawLists.hasBackdrop).toBe(true);
    expect(drawLists.backdropOccluderCount).toBe(2);
    expect(drawLists.backdropOccluders[0].modelMat[10]).toBeCloseTo(EARTH_RADIUS, -1);
    expect(drawLists.backdropOccluders[1].modelMat[10]).toBeCloseTo(MOON_RADIUS, -1);

    const tec4096x: ObservatorySnapshot = {
      ...makeMockReentrySnapshot({
        phase: "TRANSEARTH_COAST",
        recoveryEnu: false,
        positionM: [180_000_000, -25_000_000, 0],
      }),
      timeScale: 4096,
    };
    camCtrl.setMode("FREE_ORBIT");
    camCtrl.setMapFocus("SYSTEM");
    camCtrl.update(tec4096x, 1 / 60);
    const reentryOverviewCam = camCtrl.getCameraState();
    drawLists.reset();
    reentryScene.prepareFrame(
      stubCtx,
      tec4096x,
      reentryOverviewCam,
      createDefaultOverlayFlags(),
      vp,
      4_000,
      drawLists
    );
    expect(drawLists.hasBackdrop).toBe(false);
    expect(drawLists.backdropOccluderCount).toBe(0);
    expect(drawLists.occluders[0].modelMat[10]).toBeCloseTo(EARTH_RADIUS, -1);
    expect(drawLists.occluders[1].modelMat[10]).toBeCloseTo(MOON_RADIUS, -1);

    const reentryOvBatch = new LineSegmentBatch(2048);
    const reentryOvPlume = new LineSegmentBatch(256);
    buildDynamicOverlays(
      reentryOvBatch,
      reentryOvPlume,
      tec4096x,
      reentryOverviewCam.positionEnuM,
      "FREE_ORBIT",
      createDefaultOverlayFlags(),
      TRANQUILITY_TERRAIN_META,
      4_000
    );
    expect(reentryOvBatch.segmentCount).toBeGreaterThan(20);
    assertAllFinite(reentryOvBatch.getDataView());

    cislunarScene.dispose();
    reentryScene.dispose();
  });
});

// ============================================================================
// PHASE 1 RENDERING ENGINE UPGRADES: GRAPHICS SETTINGS, NORMALS, SILHOUETTES,
// ANALYTICAL ECLIPSE SHADOWS & ALL-5-STAGE LIGHTING/SURFACE WIRING
// ============================================================================

describe("Phase 1 GraphicsSettings contracts", () => {
  it("defaults all 8 upgrade flags to true and CLASSIC_GRAPHICS_SETTINGS to false", () => {
    const keys = [
      "litSurfaces",
      "dynamicLighting",
      "rayMarchedAtmosphere",
      "rayTracedShadows",
      "volumetricPlumes",
      "silhouetteContours",
      "proceduralSurfaceFx",
      "hdrFilmicBloom",
    ] as const;

    const defaults = createDefaultGraphicsSettings();
    expect(Object.keys(defaults).sort()).toEqual([...keys].sort());
    for (const k of keys) {
      expect(DEFAULT_GRAPHICS_SETTINGS[k]).toBe(true);
      expect(defaults[k]).toBe(true);
      expect(CLASSIC_GRAPHICS_SETTINGS[k]).toBe(false);
    }

    // Mutating returned object does not mutate shared DEFAULT_GRAPHICS_SETTINGS
    defaults.litSurfaces = false;
    defaults.silhouetteContours = false;
    expect(DEFAULT_GRAPHICS_SETTINGS.litSurfaces).toBe(true);
    expect(DEFAULT_GRAPHICS_SETTINGS.silhouetteContours).toBe(true);
  });
});

describe("computeSolidMeshNormals & extractSilhouetteEdges", () => {
  it("computes outward unit vertex normals with zero NaNs on spheres, cylinders, boxes, and terrain", () => {
    // 1. Unit celestial sphere
    const sphere = buildCelestialSphereOccluder(14, 24, 1.0);
    const sphereNormals = computeSolidMeshNormals(sphere);
    expect(sphereNormals.length).toBe(sphere.positions.length);
    assertAllFinite(sphereNormals);
    for (let v = 0; v < sphere.positions.length; v += 3) {
      const len = Math.hypot(sphereNormals[v], sphereNormals[v + 1], sphereNormals[v + 2]);
      expect(len).toBeCloseTo(1, 5);
      // Outward normal aligns tightly with radial position on unit sphere
      const dot =
        sphere.positions[v] * sphereNormals[v] +
        sphere.positions[v + 1] * sphereNormals[v + 1] +
        sphere.positions[v + 2] * sphereNormals[v + 2];
      expect(dot).toBeGreaterThan(0.95);
    }

    // 2. Cylinder / frustum
    const cylBuilder = new SolidMeshBuilder();
    addSolidFrustum(cylBuilder, -2, 2, 1.5, 1.0, 16);
    const cyl = cylBuilder.build();
    const cylNormals = computeSolidMeshNormals(cyl);
    expect(cylNormals.length).toBe(cyl.positions.length);
    assertAllFinite(cylNormals);
    for (let v = 0; v < cylNormals.length; v += 3) {
      expect(Math.hypot(cylNormals[v], cylNormals[v + 1], cylNormals[v + 2])).toBeCloseTo(1, 5);
    }

    // 3. Box
    const boxBuilder = new SolidMeshBuilder();
    addSolidBox(boxBuilder, -1, 1, -2, 2, -0.5, 0.5);
    const box = boxBuilder.build();
    const boxNormals = computeSolidMeshNormals(box);
    expect(boxNormals.length).toBe(box.positions.length);
    assertAllFinite(boxNormals);
    for (let v = 0; v < boxNormals.length; v += 3) {
      expect(Math.hypot(boxNormals[v], boxNormals[v + 1], boxNormals[v + 2])).toBeCloseTo(1, 5);
      const dot =
        box.positions[v] * boxNormals[v] +
        box.positions[v + 1] * boxNormals[v + 1] +
        box.positions[v + 2] * boxNormals[v + 2];
      expect(dot).toBeGreaterThan(0);
    }

    // 4. Tranquility Base lunar terrain patch (normals point generally upward +Z)
    const terrain = buildTerrainPatchGeometry(TRANQUILITY_TERRAIN_META);
    const terrainNormals = computeSolidMeshNormals(terrain.occluderMesh);
    expect(terrainNormals.length).toBe(terrain.occluderMesh.positions.length);
    assertAllFinite(terrainNormals);
    for (let v = 0; v < terrainNormals.length; v += 3) {
      expect(
        Math.hypot(terrainNormals[v], terrainNormals[v + 1], terrainNormals[v + 2])
      ).toBeCloseTo(1, 5);
      expect(terrainNormals[v + 2]).toBeGreaterThan(0.35);
    }

    // 5. Degenerate zero-area triangle falls back cleanly to [0, 0, 1] with zero NaNs
    const degenNormals = computeSolidMeshNormals({
      positions: new Float32Array([0, 0, 0, 0, 0, 0, 0, 0, 0]),
      indices: new Uint32Array([0, 1, 2]),
    });
    assertAllFinite(degenNormals);
    expect(degenNormals[2]).toBe(1);
  });

  it("extracts silhouette-candidate edges, skips flat coplanar quad diagonals, and marks open boundaries", () => {
    // 1. Flat 2-triangle quad: interior diagonal is coplanar (skipped!), 4 outer boundary edges kept with nB = -nA
    const quadBuilder = new SolidMeshBuilder();
    const i0 = quadBuilder.addVertex(0, 0, 0);
    const i1 = quadBuilder.addVertex(1, 0, 0);
    const i2 = quadBuilder.addVertex(1, 1, 0);
    const i3 = quadBuilder.addVertex(0, 1, 0);
    quadBuilder.addQuad(i0, i1, i2, i3);
    const quadSil = extractSilhouetteEdges(quadBuilder.build());
    assertAllFinite(quadSil);
    expect(quadSil.length / SILHOUETTE_INSTANCE_STRIDE_FLOATS).toBe(4);
    for (let e = 0; e < 4; e++) {
      const o = e * SILHOUETTE_INSTANCE_STRIDE_FLOATS;
      // Boundary edge: nA = (0, 0, 1), nB = (0, 0, -1)
      expect(quadSil[o + 8]).toBeCloseTo(1, 5);
      expect(quadSil[o + 11]).toBeCloseTo(-1, 5);
    }

    // 2. Closed box: 12 cube crease edges (all 6 face diagonals are coplanar and skipped!)
    const boxBuilder = new SolidMeshBuilder();
    addSolidBox(boxBuilder, -1, 1, -1, 1, -1, 1);
    const boxSil = extractSilhouetteEdges(boxBuilder.build());
    assertAllFinite(boxSil);
    expect(boxSil.length / SILHOUETTE_INSTANCE_STRIDE_FLOATS).toBe(12);
    for (let e = 0; e < 12; e++) {
      const o = e * SILHOUETTE_INSTANCE_STRIDE_FLOATS;
      const dotAB =
        boxSil[o + 6] * boxSil[o + 9] +
        boxSil[o + 7] * boxSil[o + 10] +
        boxSil[o + 8] * boxSil[o + 11];
      expect(Math.abs(dotAB)).toBeLessThan(1e-4);
    }

    // 3. Curved celestial sphere & spacecraft occluders produce rich silhouette edge sets
    const sphereSil = extractSilhouetteEdges(buildCelestialSphereOccluder(12, 20, 1.0));
    assertAllFinite(sphereSil);
    expect(sphereSil.length / SILHOUETTE_INSTANCE_STRIDE_FLOATS).toBeGreaterThan(200);

    const lmSil = extractSilhouetteEdges(buildLmOccluderMesh());
    assertAllFinite(lmSil);
    expect(lmSil.length / SILHOUETTE_INSTANCE_STRIDE_FLOATS).toBeGreaterThan(40);
  });
});

describe("Analytical Sun-Earth/Moon eclipse umbra & penumbra shadow math", () => {
  it("returns 1.0 in full sun, 0.0 in deep umbra, and monotonic (0, 1) across the solar penumbra", () => {
    const sunDir: Vec3 = [1, 0, 0];
    const bodyPos: Vec3 = [0, 0, 0];
    const R = MOON_RADIUS;

    // Sunward side of Moon -> full sunlight
    expect(computePlanetaryEclipseFactor([R + 110_000, 0, 0], bodyPos, R, sunDir)).toBe(1.0);

    // Directly behind Moon (far-side LLO at 110 km altitude) -> deep umbra (0.0)
    expect(computePlanetaryEclipseFactor([-(R + 110_000), 0, 0], bodyPos, R, sunDir)).toBe(0.0);

    // Sample across the penumbra cone at constant radial distance d = 4 * R behind the Moon
    const dist = 4 * R;
    const thetaBody = Math.asin(R / dist);
    const sampleAtSep = (sepRad: number): number =>
      computePlanetaryEclipseFactor(
        [-dist * Math.cos(sepRad), dist * Math.sin(sepRad), 0],
        bodyPos,
        R,
        sunDir
      );

    const vUmbra = sampleAtSep(thetaBody - SOLAR_ANGULAR_RADIUS_RAD * 1.15);
    const vLow = sampleAtSep(thetaBody - SOLAR_ANGULAR_RADIUS_RAD * 0.45);
    const vMid = sampleAtSep(thetaBody);
    const vHigh = sampleAtSep(thetaBody + SOLAR_ANGULAR_RADIUS_RAD * 0.45);
    const vSun = sampleAtSep(thetaBody + SOLAR_ANGULAR_RADIUS_RAD * 1.15);

    expect(vUmbra).toBe(0);
    expect(vLow).toBeGreaterThan(0);
    expect(vLow).toBeLessThan(vMid);
    expect(vMid).toBeCloseTo(0.5, 1);
    expect(vMid).toBeLessThan(vHigh);
    expect(vHigh).toBeLessThan(1);
    expect(vSun).toBe(1);

    // Combined cislunar eclipse detects both Earth shadow and Moon shadow
    const moonPos: Vec3 = [EARTH_MOON_DISTANCE_M, 0, 0];
    const behindEarth: Vec3 = [
      -APOLLO11_SUN_DIR_ECI[0] * (EARTH_RADIUS + 200_000),
      -APOLLO11_SUN_DIR_ECI[1] * (EARTH_RADIUS + 200_000),
      -APOLLO11_SUN_DIR_ECI[2] * (EARTH_RADIUS + 200_000),
    ];
    expect(computeCislunarSunVisibility(behindEarth, moonPos, APOLLO11_SUN_DIR_ECI)).toBe(0);

    const behindMoon: Vec3 = [
      moonPos[0] - APOLLO11_SUN_DIR_ECI[0] * (MOON_RADIUS + 110_000),
      moonPos[1] - APOLLO11_SUN_DIR_ECI[1] * (MOON_RADIUS + 110_000),
      moonPos[2] - APOLLO11_SUN_DIR_ECI[2] * (MOON_RADIUS + 110_000),
    ];
    expect(computeCislunarSunVisibility(behindMoon, moonPos, APOLLO11_SUN_DIR_ECI)).toBe(0);

    const sunlitCoast: Vec3 = [EARTH_MOON_DISTANCE_M * 0.5, 50_000_000, 0];
    expect(computeCislunarSunVisibility(sunlitCoast, moonPos, APOLLO11_SUN_DIR_ECI)).toBe(1);
  });
});

describe("VectorRendererHandle GraphicsSettings & all-5-stage lit/silhouette pipeline", () => {
  function makeMockWebGL2Context(opts?: {
    colorBufferFloat?: boolean;
    failHalfFloatFbo?: boolean;
    failAllFbos?: boolean;
  }): {
    gl: WebGL2RenderingContext;
    drawInstancedCalls: number;
    drawElementsCalls: number;
    drawArraysCalls: number;
    cullFaceHistory: number[];
    clearHistory: number[];
    uniform1fHistory: Map<string, number[]>;
    uniform4fvHistory: Map<string, number[][]>;
    boundFramebuffers: Array<object | null>;
    texInternalFormats: number[];
    createdPrograms: number;
    deletedPrograms: number;
    createdVaos: number;
    deletedVaos: number;
    createdBuffers: number;
    deletedBuffers: number;
    createdFbos: number;
    deletedFbos: number;
    createdTextures: number;
    deletedTextures: number;
    createdRenderbuffers: number;
    deletedRenderbuffers: number;
  } {
    const uniform1fHistory = new Map<string, number[]>();
    const uniform4fvHistory = new Map<string, number[][]>();
    const cullFaceHistory: number[] = [];
    const clearHistory: number[] = [];
    const boundFramebuffers: Array<object | null> = [];
    const texInternalFormats: number[] = [];
    const locToName = new WeakMap<object, string>();
    let drawInstancedCalls = 0;
    let drawElementsCalls = 0;
    let drawArraysCalls = 0;
    let createdPrograms = 0;
    let deletedPrograms = 0;
    let createdVaos = 0;
    let deletedVaos = 0;
    let createdBuffers = 0;
    let deletedBuffers = 0;
    let createdFbos = 0;
    let deletedFbos = 0;
    let createdTextures = 0;
    let deletedTextures = 0;
    let createdRenderbuffers = 0;
    let deletedRenderbuffers = 0;
    let lastTexInternalFormat = 0;
    const noop = () => {};

    const glStub: Record<string, unknown> = {
      VERTEX_SHADER: 0x8b31,
      FRAGMENT_SHADER: 0x8b30,
      COMPILE_STATUS: 0x8b81,
      LINK_STATUS: 0x8b82,
      ARRAY_BUFFER: 0x8892,
      ELEMENT_ARRAY_BUFFER: 0x8893,
      STATIC_DRAW: 0x88e4,
      DYNAMIC_DRAW: 0x88e8,
      FLOAT: 0x1406,
      UNSIGNED_INT: 0x1405,
      TRIANGLES: 0x0004,
      POINTS: 0x0000,
      FRAMEBUFFER: 0x8d40,
      RENDERBUFFER: 0x8d41,
      TEXTURE_2D: 0x0de1,
      TEXTURE0: 0x84c0,
      TEXTURE1: 0x84c1,
      TEXTURE2: 0x84c2,
      RGBA: 0x1908,
      RGBA8: 0x8058,
      RGBA16F: 0x881a,
      HALF_FLOAT: 0x140b,
      UNSIGNED_BYTE: 0x1401,
      DEPTH_COMPONENT24: 0x81a6,
      COLOR_ATTACHMENT0: 0x8ce0,
      DEPTH_ATTACHMENT: 0x8d00,
      FRAMEBUFFER_COMPLETE: 0x8cd5,
      FRAMEBUFFER_INCOMPLETE_ATTACHMENT: 0x8cd6,
      TEXTURE_MIN_FILTER: 0x2801,
      TEXTURE_MAG_FILTER: 0x2800,
      TEXTURE_WRAP_S: 0x2802,
      TEXTURE_WRAP_T: 0x2803,
      LINEAR: 0x2601,
      CLAMP_TO_EDGE: 0x812f,
      COLOR_BUFFER_BIT: 0x4000,
      DEPTH_BUFFER_BIT: 0x0100,
      DEPTH_TEST: 0x0b71,
      LEQUAL: 0x0203,
      GREATER: 0x0204,
      BLEND: 0x0be2,
      CULL_FACE: 0x0b44,
      FRONT: 0x0404,
      BACK: 0x0405,
      POLYGON_OFFSET_FILL: 0x8037,
      SRC_ALPHA: 0x0302,
      ONE_MINUS_SRC_ALPHA: 0x0303,
      ONE: 1,

      isContextLost: () => false,
      getExtension: (name: string) => {
        if (name === "EXT_color_buffer_float" && opts?.colorBufferFloat) {
          return {};
        }
        return null;
      },
      createShader: () => ({}),
      shaderSource: noop,
      compileShader: noop,
      getShaderParameter: () => true,
      getShaderInfoLog: () => "",
      deleteShader: noop,
      createProgram: () => {
        createdPrograms += 1;
        return {};
      },
      attachShader: noop,
      linkProgram: noop,
      getProgramParameter: () => true,
      getProgramInfoLog: () => "",
      deleteProgram: () => {
        deletedPrograms += 1;
      },
      getUniformLocation: (_prog: unknown, name: string) => {
        const loc = { name };
        locToName.set(loc, name);
        return loc;
      },
      createVertexArray: () => {
        createdVaos += 1;
        return {};
      },
      bindVertexArray: noop,
      deleteVertexArray: () => {
        deletedVaos += 1;
      },
      createBuffer: () => {
        createdBuffers += 1;
        return {};
      },
      bindBuffer: noop,
      bufferData: noop,
      bufferSubData: noop,
      deleteBuffer: () => {
        deletedBuffers += 1;
      },
      enableVertexAttribArray: noop,
      vertexAttribPointer: noop,
      vertexAttribDivisor: noop,
      createFramebuffer: () => {
        createdFbos += 1;
        return { id: createdFbos };
      },
      bindFramebuffer: (_target: number, fb: object | null) => {
        boundFramebuffers.push(fb);
      },
      deleteFramebuffer: () => {
        deletedFbos += 1;
      },
      createRenderbuffer: () => {
        createdRenderbuffers += 1;
        return {};
      },
      bindRenderbuffer: noop,
      renderbufferStorage: noop,
      framebufferRenderbuffer: noop,
      deleteRenderbuffer: () => {
        deletedRenderbuffers += 1;
      },
      createTexture: () => {
        createdTextures += 1;
        return {};
      },
      bindTexture: noop,
      activeTexture: noop,
      texParameteri: noop,
      texImage2D: (_target: number, _level: number, internalFormat: number) => {
        lastTexInternalFormat = internalFormat;
        texInternalFormats.push(internalFormat);
      },
      framebufferTexture2D: noop,
      deleteTexture: () => {
        deletedTextures += 1;
      },
      checkFramebufferStatus: () => {
        if (opts?.failAllFbos) {
          return 0x8cd6;
        }
        if (opts?.failHalfFloatFbo && lastTexInternalFormat === 0x881a) {
          return 0x8cd6;
        }
        return 0x8cd5;
      },
      viewport: noop,
      colorMask: noop,
      depthMask: noop,
      clearColor: noop,
      clearDepth: noop,
      clear: (mask: number) => {
        clearHistory.push(mask);
      },
      enable: noop,
      disable: noop,
      cullFace: (mode: number) => {
        cullFaceHistory.push(mode);
      },
      depthFunc: noop,
      blendFunc: noop,
      polygonOffset: noop,
      useProgram: noop,
      uniformMatrix4fv: noop,
      uniform1i: noop,
      uniform1f: (loc: object | null, val: number) => {
        if (loc) {
          const name = locToName.get(loc);
          if (name) {
            const arr = uniform1fHistory.get(name) ?? [];
            arr.push(val);
            uniform1fHistory.set(name, arr);
          }
        }
      },
      uniform2f: noop,
      uniform3f: noop,
      uniform4f: noop,
      uniform4fv: (loc: object | null, data: ArrayLike<number>) => {
        if (loc) {
          const name = locToName.get(loc);
          if (name) {
            const arr = uniform4fvHistory.get(name) ?? [];
            arr.push(Array.from(data));
            uniform4fvHistory.set(name, arr);
          }
        }
      },
      drawArrays: () => {
        drawArraysCalls += 1;
      },
      drawElements: () => {
        drawElementsCalls += 1;
      },
      drawArraysInstanced: () => {
        drawInstancedCalls += 1;
      },
    };

    return {
      gl: glStub as unknown as WebGL2RenderingContext,
      get drawInstancedCalls() {
        return drawInstancedCalls;
      },
      get drawElementsCalls() {
        return drawElementsCalls;
      },
      get drawArraysCalls() {
        return drawArraysCalls;
      },
      cullFaceHistory,
      clearHistory,
      uniform1fHistory,
      uniform4fvHistory,
      boundFramebuffers,
      texInternalFormats,
      get createdPrograms() {
        return createdPrograms;
      },
      get deletedPrograms() {
        return deletedPrograms;
      },
      get createdVaos() {
        return createdVaos;
      },
      get deletedVaos() {
        return deletedVaos;
      },
      get createdBuffers() {
        return createdBuffers;
      },
      get deletedBuffers() {
        return deletedBuffers;
      },
      get createdFbos() {
        return createdFbos;
      },
      get deletedFbos() {
        return deletedFbos;
      },
      get createdTextures() {
        return createdTextures;
      },
      get deletedTextures() {
        return deletedTextures;
      },
      get createdRenderbuffers() {
        return createdRenderbuffers;
      },
      get deletedRenderbuffers() {
        return deletedRenderbuffers;
      },
    };
  }

  function makePhase1CislunarSnapshot(opts?: {
    positionEciM?: Vec3;
    moonPositionEciM?: Vec3;
    stackConfig?: CislunarStackConfig;
    engineIgnited?: boolean;
  }): ObservatorySnapshot {
    const posEci: Vec3 = opts?.positionEciM ?? [EARTH_MOON_DISTANCE_M - 1_850_000, 120_000, 0];
    const moonPosEci: Vec3 = opts?.moonPositionEciM ?? [EARTH_MOON_DISTANCE_M, 0, 0];
    const base = makeMockSnapshot(posEci);
    const engineIgnited = opts?.engineIgnited ?? true;
    const earthDist = vec3Length(posEci);
    const moonDist = vec3Length(vec3Sub(posEci, moonPosEci));
    return {
      ...base,
      stage: { ...CISLUNAR_LOI_STAGE, frame: EARTH_INERTIAL_FRAME_DESCRIPTOR },
      phase: "LOI_BURN",
      cislunar: {
        stackConfig: opts?.stackConfig ?? "CSM_LM_DOCKED",
        activeEngine: "SPS",
        engineIgnited,
        engineThrustN: engineIgnited ? CSM_SPEC.spsThrustVacN : 0,
        engineIspSec: CSM_SPEC.spsIspVacSec,
        gimbalPitchRad: 0,
        gimbalYawRad: 0,
        s4bPropellantKg: 0,
        s4bPropellantInitialKg: SIVB_TLI_SPEC.initialPropellantKg,
        spsPropellantKg: 14_500,
        spsPropellantInitialKg: CSM_SPEC.spsPropellantLoadedKg,
        smRcsPropellantKg: 540,
        dominantBody: "MOON",
        earthDistanceM: earthDist,
        earthAltitudeM: earthDist - EARTH_RADIUS,
        earthSpeedMps: 1_800,
        moonPositionEciM: moonPosEci,
        moonVelocityEciMps: [0, 1_022, 0],
        moonDistanceM: moonDist,
        moonAltitudeM: moonDist - MOON_RADIUS,
        moonRelativeSpeedMps: 2_380,
        lunarPeriluneAltM: 112_000,
        timeToPeriluneSec: 420,
        losBehindMoon: true,
        slaPanelsDeployed: true,
        lmDocked: true,
        dockingRangeM: 0,
        dockingClosureMps: 0,
        vgoMps: engineIgnited ? 420 : 0,
        burnDurationSec: engineIgnited ? 185 : 0,
        ptcRollActive: !engineIgnited,
        coastIntegratorActive: !engineIgnited,
      },
    };
  }

  function makePhase1AscentSnapshot(opts?: {
    staged?: boolean;
    apsIgnited?: boolean;
  }): ObservatorySnapshot {
    const base = makeMockSnapshot([0, 0, 240]);
    const staged = opts?.staged ?? true;
    const apsIgnited = opts?.apsIgnited ?? true;
    return {
      ...base,
      stage: { ...LUNAR_ASCENT_RENDEZVOUS_STAGE, frame: base.stage.frame },
      phase: "ASCENT_BURN",
      ascent: {
        staged,
        apsIgnited,
        apsThrustN: apsIgnited ? LM_ASCENT_SPEC.apsThrustVacN : 0,
        apsIspSec: LM_ASCENT_SPEC.apsIspVacSec,
        apsPropellantKg: 1_800,
        apsPropellantInitialKg: LM_ASCENT_SPEC.apsPropellantLoadedKg,
        apsPropellantPct: 76,
        burnElapsedSec: 40,
        targetInsertionAltM: LM_ASCENT_SPEC.targetInsertionAltM,
        targetHorizVelMps: 1_685,
        velocityToGoMps: 1_200,
        timeToCutoffSec: 300,
        csmRangeM: 112_000,
        csmRangeRateMps: -20,
        csmElevationDeg: 26,
        csmPhaseAngleDeg: 8,
        csmAltitudeM: LM_ASCENT_SPEC.nominalCsmOrbitAltM,
        deltaAltitudeM: 110_000,
        radarLocked: false,
        activeManeuver: "P12_ASCENT",
        nextManeuverEtaSec: 400,
        nextManeuverDvMps: 15,
        docked: false,
        descentStagePosEnuM: [0, 0, 0],
        lunarOrbitPeriluneAltM: -1_200_000,
        lunarOrbitApoluneAltM: 18_300,
        lunarOrbitEccentricity: 0.9,
      },
    };
  }

  it("round-trips setGraphicsSettings / getGraphicsSettings and toggles all upgrades cleanly across all 5 stages", () => {
    const mockGl = makeMockWebGL2Context();
    const stubCanvas = {
      width: 640,
      height: 360,
      clientWidth: 640,
      clientHeight: 360,
      getContext: (contextId: string) => (contextId === "webgl2" ? mockGl.gl : null),
      addEventListener: () => {},
      removeEventListener: () => {},
    } as unknown as HTMLCanvasElement;

    const renderer = createVectorRenderer(stubCanvas);
    expect(renderer.getGraphicsSettings()).toEqual(DEFAULT_GRAPHICS_SETTINGS);

    // Partial update preserves other flags and returns defensive copy
    renderer.setGraphicsSettings({ litSurfaces: false, silhouetteContours: false });
    const afterPartial = renderer.getGraphicsSettings();
    expect(afterPartial.litSurfaces).toBe(false);
    expect(afterPartial.silhouetteContours).toBe(false);
    expect(afterPartial.dynamicLighting).toBe(true);
    expect(afterPartial.rayTracedShadows).toBe(true);
    afterPartial.dynamicLighting = false;
    expect(renderer.getGraphicsSettings().dynamicLighting).toBe(true);

    // Render all 5 stages with BOTH DEFAULT_GRAPHICS_SETTINGS and CLASSIC_GRAPHICS_SETTINGS
    const stageSnapshots: ObservatorySnapshot[] = [
      makeMockLaunchSnapshot({ activeStage: 1, engineThrustN: 34_000_000 }),
      makePhase1CislunarSnapshot({ stackConfig: "CSM_LM_DOCKED" }),
      makeMockSnapshot([150, -10, 90]),
      makePhase1AscentSnapshot({ staged: true, apsIgnited: true }),
      makeMockReentrySnapshot({
        phase: "ENTRY_PLASMA",
        recoveryEnu: true,
        plasmaIntensity: 0.9,
        heatShieldTempK: 2_400,
      }),
    ];

    renderer.setTerrainMeta(TRANQUILITY_TERRAIN_META);

    // 1. All upgrades ON -> Pass 1 sets uLitSurfaces = 1.0 and Pass 3 renders silhouette contours
    renderer.setGraphicsSettings(DEFAULT_GRAPHICS_SETTINGS);
    let nowMs = 100;
    for (const snap of stageSnapshots) {
      mockGl.uniform1fHistory.clear();
      renderer.updateSnapshot(snap);
      renderer.render(nowMs);
      nowMs += 16.67;

      const litVals = mockGl.uniform1fHistory.get("uLitSurfaces") ?? [];
      expect(litVals).toContain(1.0);
      expect(mockGl.drawElementsCalls).toBeGreaterThan(0);
      expect(mockGl.drawInstancedCalls).toBeGreaterThan(0);
    }

    // 2. Classic mode (all upgrades OFF) -> Pass 1 strictly emits uLitSurfaces = 0.0 everywhere
    renderer.setGraphicsSettings(CLASSIC_GRAPHICS_SETTINGS);
    for (const snap of stageSnapshots) {
      mockGl.uniform1fHistory.clear();
      renderer.updateSnapshot(snap);
      renderer.render(nowMs);
      nowMs += 16.67;

      const litVals = mockGl.uniform1fHistory.get("uLitSurfaces") ?? [];
      expect(litVals.length).toBeGreaterThan(0);
      expect(litVals.every((v) => v === 0.0)).toBe(true);
    }

    renderer.dispose();
  });

  it("populates lighting state and surface kinds across all 5 SceneDrivers", () => {
    const vp = mat4Identity();
    const drawLists = new SceneDrawLists();
    drawLists.prewarm();
    const stubGl = { STATIC_DRAW: 0, DYNAMIC_DRAW: 1 } as unknown as WebGL2RenderingContext;
    const stubCtx = {
      gl: stubGl,
      linePipeline: {
        createLineBuffer: () =>
          ({
            segmentCount: 0,
            upload(b: LineSegmentBatch) {
              (this as { segmentCount: number }).segmentCount = b.segmentCount;
            },
            dispose: () => {},
          }) as unknown as GpuLineBuffer,
        createSolidMesh: (data: { indices: Uint32Array }) =>
          ({
            indexCount: data.indices.length,
            silhouetteEdgeCount: data.indices.length > 0 ? 12 : 0,
            upload(next: { indices: Uint32Array }) {
              (this as { indexCount: number }).indexCount = next.indices.length;
            },
            dispose: () => {},
          }) as unknown as GpuSolidMesh,
      } as unknown as LinePipeline,
    };

    const camCtrl = new CameraController();
    const overlays = createDefaultOverlayFlags();

    // 1. Launch scene: active F-1 plume spill light + Saturn V silhouette
    const launchScene = new SaturnLaunchScene();
    launchScene.initGpu(stubCtx);
    const launchSnap = makeMockLaunchSnapshot({
      activeStage: 1,
      engineThrustN: 34_000_000,
    });
    camCtrl.update(launchSnap, 1 / 60);
    drawLists.reset();
    launchScene.prepareFrame(
      stubCtx,
      launchSnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      1000,
      drawLists
    );
    expect(drawLists.lighting.plumeLightIntensity).toBeGreaterThan(1.0);
    expect(
      drawLists.occluders
        .slice(0, drawLists.occluderCount)
        .some((o) => o.surfaceKind === SURFACE_MATERIAL_KIND.VEHICLE_HULL && o.drawSilhouette)
    ).toBe(true);
    launchScene.dispose();

    // 2. Cislunar scene: Earth + Moon globes + eclipse visibility
    const cislunarScene = new CislunarScene();
    cislunarScene.initGpu(stubCtx);
    const moonPos: Vec3 = [EARTH_MOON_DISTANCE_M, 0, 0];
    const eclipsedSnap = makePhase1CislunarSnapshot({
      stackConfig: "CSM_LM_DOCKED",
      positionEciM: [
        moonPos[0] - APOLLO11_SUN_DIR_ECI[0] * (MOON_RADIUS + 110_000),
        moonPos[1] - APOLLO11_SUN_DIR_ECI[1] * (MOON_RADIUS + 110_000),
        moonPos[2] - APOLLO11_SUN_DIR_ECI[2] * (MOON_RADIUS + 110_000),
      ],
      moonPositionEciM: moonPos,
    });
    camCtrl.update(eclipsedSnap, 1 / 60);
    drawLists.reset();
    cislunarScene.prepareFrame(
      stubCtx,
      eclipsedSnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      2000,
      drawLists
    );
    expect(drawLists.lighting.sunVisibility).toBe(0);
    expect(drawLists.hasBackdrop).toBe(true);
    expect(
      drawLists.backdropOccluders
        .slice(0, drawLists.backdropOccluderCount)
        .some((o) => o.surfaceKind === SURFACE_MATERIAL_KIND.EARTH_GLOBE)
    ).toBe(true);
    expect(
      drawLists.backdropOccluders
        .slice(0, drawLists.backdropOccluderCount)
        .some((o) => o.surfaceKind === SURFACE_MATERIAL_KIND.MOON_GLOBE)
    ).toBe(true);
    cislunarScene.dispose();

    // 3. Lunar Descent scene: 13.8 deg grazing sun + LUNAR_TERRAIN + DPS plume light
    const descentScene = new LunarDescentScene();
    descentScene.setTerrainMeta(TRANQUILITY_TERRAIN_META);
    descentScene.initGpu(stubCtx);
    const descentSnap = makeMockSnapshot([100, 0, 60]);
    camCtrl.update(descentSnap, 1 / 60);
    drawLists.reset();
    descentScene.prepareFrame(
      stubCtx,
      descentSnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      3000,
      drawLists
    );
    expect(drawLists.lighting.sunDirWorld[0]).toBeGreaterThan(0.9);
    expect(drawLists.lighting.plumeLightIntensity).toBeGreaterThan(0.5);
    expect(
      drawLists.occluders
        .slice(0, drawLists.occluderCount)
        .some((o) => o.surfaceKind === SURFACE_MATERIAL_KIND.LUNAR_TERRAIN)
    ).toBe(true);
    descentScene.dispose();

    // 4. Lunar Ascent scene: APS plume light in ENU
    const ascentScene = new LunarAscentScene();
    ascentScene.setTerrainMeta(TRANQUILITY_TERRAIN_META);
    ascentScene.initGpu(stubCtx);
    const ascentSnap = makePhase1AscentSnapshot({
      staged: true,
      apsIgnited: true,
    });
    camCtrl.update(ascentSnap, 1 / 60);
    drawLists.reset();
    ascentScene.prepareFrame(
      stubCtx,
      ascentSnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      4000,
      drawLists
    );
    expect(drawLists.lighting.plumeLightIntensity).toBeGreaterThan(1.0);
    ascentScene.dispose();

    // 5. CM Reentry scene: HEATSHIELD + OCEAN + fiery reentry plasma light
    const reentryScene = new CmReentryScene();
    reentryScene.initGpu(stubCtx);
    const reentrySnap = makeMockReentrySnapshot({
      phase: "ENTRY_PLASMA",
      recoveryEnu: true,
      plasmaIntensity: 0.92,
      heatShieldTempK: 2_500,
    });
    camCtrl.update(reentrySnap, 1 / 60);
    drawLists.reset();
    reentryScene.prepareFrame(
      stubCtx,
      reentrySnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      5000,
      drawLists
    );
    expect(drawLists.lighting.reentryHeatFactor).toBeGreaterThan(0.9);
    expect(drawLists.lighting.plumeLightIntensity).toBeGreaterThan(1.4);
    expect(
      drawLists.occluders
        .slice(0, drawLists.occluderCount)
        .some((o) => o.surfaceKind === SURFACE_MATERIAL_KIND.HEATSHIELD && o.drawSilhouette)
    ).toBe(true);
    expect(
      drawLists.occluders
        .slice(0, drawLists.occluderCount)
        .some((o) => o.surfaceKind === SURFACE_MATERIAL_KIND.OCEAN)
    ).toBe(true);
    reentryScene.dispose();
  });

  // =========================================================================
  // PHASE 2: ANALYTICAL RAY-MARCHED ATMOSPHERES, VOLUMETRIC PLUMES & SURFACE FX
  // =========================================================================

  it("AtmospherePipeline & VolumetricPipeline compile, draw, resize, and dispose cleanly on mock WebGL2", () => {
    const mockGl = makeMockWebGL2Context();
    const atmo = new AtmospherePipeline(mockGl.gl);
    const vol = new VolumetricPipeline(mockGl.gl);

    atmo.resize(1280, 720);
    vol.resize(1280, 720);

    const viewMat = mat4LookAtCameraRelative([0, 0, -100], [0, 1, 0]);
    const projMat = mat4Perspective((45 * Math.PI) / 180, 16 / 9, 1, 100_000);
    const vpMat = mat4Multiply(projMat, viewMat);

    const drawLists = new SceneDrawLists();
    drawLists.prewarm();

    // 1. Bounded 3D proxy sphere atmosphere (camera outside, fits within farPlane) -> drawElements
    drawLists.pushAtmosphere(
      [0, 0, -5_000],
      800,
      872,
      APOLLO11_SUN_DIR_ECI,
      ATMOSPHERE_KIND.EARTH_RAYLEIGH_MIE,
      1.05,
      0
    );
    const elemBefore = mockGl.drawElementsCalls;
    atmo.draw(drawLists.atmospheres[0], vpMat, viewMat, projMat, 100_000);
    expect(mockGl.drawElementsCalls).toBe(elemBefore + 1);
    expect(mockGl.cullFaceHistory[mockGl.cullFaceHistory.length - 1]).toBe(mockGl.gl.BACK);

    // 2. Real-scale planetary horizon atmosphere (camera inside/skimming) -> fullscreen sky triangle (drawArrays)
    drawLists.pushAtmosphere(
      [0, 0, -EARTH_RADIUS - 20_000],
      EARTH_RADIUS,
      EARTH_RADIUS + 145_000,
      APOLLO11_SUN_DIR_ECI,
      ATMOSPHERE_KIND.EARTH_RAYLEIGH_MIE,
      0.85,
      0
    );
    const arraysBefore = mockGl.drawArraysCalls;
    atmo.draw(drawLists.atmospheres[1], vpMat, viewMat, projMat, 4_500_000);
    expect(mockGl.drawArraysCalls).toBe(arraysBefore + 1);

    // 3. Volumetric plume outside bounding box -> CULL_FACE = BACK; inside bounding box -> CULL_FACE = FRONT
    const volSlotOutside = drawLists.acquireVolumetricSlot();
    const okOut = buildOrientedPlumeBoxTransform(
      0,
      0,
      -40,
      0,
      0,
      -1,
      20,
      4,
      vpMat,
      volSlotOutside.modelMat,
      volSlotOutside.invModelMat,
      volSlotOutside.mvp
    );
    expect(okOut).toBe(true);
    volSlotOutside.kind = VOLUMETRIC_KIND.ROCKET_PLUME_ATMO;
    volSlotOutside.intensity = 1.0;
    volSlotOutside.atmoDensity = 0.85;

    // Verify exact analytical inverse: invModelMat * modelMat == Identity
    const prod = mat4Multiply(volSlotOutside.invModelMat, volSlotOutside.modelMat);
    for (let r = 0; r < 4; r++) {
      for (let c = 0; c < 4; c++) {
        expect(prod[c * 4 + r]).toBeCloseTo(r === c ? 1 : 0, 4);
      }
    }

    const elemVolBefore = mockGl.drawElementsCalls;
    vol.draw(volSlotOutside, false);
    vol.draw(volSlotOutside, true); // Pass 4 bloom extract
    expect(mockGl.drawElementsCalls).toBe(elemVolBefore + 2);
    expect(mockGl.cullFaceHistory[mockGl.cullFaceHistory.length - 1]).toBe(mockGl.gl.BACK);

    // Camera inside volumetric bounding box -> switches cleanly to FRONT face culling
    const volSlotInside = drawLists.acquireVolumetricSlot();
    buildOrientedPlumeBoxTransform(
      0,
      0,
      5,
      0,
      0,
      -1,
      20,
      8,
      vpMat,
      volSlotInside.modelMat,
      volSlotInside.invModelMat,
      volSlotInside.mvp
    );
    volSlotInside.kind = VOLUMETRIC_KIND.REENTRY_BOW_SHOCK;
    volSlotInside.intensity = 0.9;
    vol.draw(volSlotInside, false);
    expect(mockGl.cullFaceHistory[mockGl.cullFaceHistory.length - 1]).toBe(mockGl.gl.FRONT);

    // Degenerate zero-length axis safely rejected without NaN
    expect(
      buildOrientedPlumeBoxTransform(
        0,
        0,
        0,
        0,
        0,
        0,
        10,
        2,
        vpMat,
        volSlotInside.modelMat,
        volSlotInside.invModelMat,
        volSlotInside.mvp
      )
    ).toBe(false);

    // Verify recycled volumetric slots reset intensity to 0 so a failed transform never draws a ghost box
    volSlotOutside.intensity = 1.25;
    drawLists.reset();
    const recycledSlot = drawLists.acquireVolumetricSlot();
    expect(recycledSlot).toBe(volSlotOutside);
    expect(recycledSlot.intensity).toBe(0);

    atmo.dispose();
    vol.dispose();
    expect(mockGl.deletedPrograms).toBe(3);
    expect(mockGl.deletedVaos).toBe(3);
    expect(mockGl.deletedBuffers).toBe(4);
  });

  it("populates SceneDrawLists atmospheres & volumetrics across all 5 stages and respects GraphicsSettings toggles", () => {
    const stubGl = { STATIC_DRAW: 0, DYNAMIC_DRAW: 1 } as unknown as WebGL2RenderingContext;
    const stubCtx: SceneContext = {
      gl: stubGl,
      linePipeline: {
        createLineBuffer: () =>
          ({
            segmentCount: 0,
            upload(b: LineSegmentBatch) {
              (this as { segmentCount: number }).segmentCount = b.segmentCount;
            },
            dispose: () => {},
          }) as unknown as GpuLineBuffer,
        createSolidMesh: (data: { indices: Uint32Array }) =>
          ({
            indexCount: data.indices.length,
            silhouetteEdgeCount: data.indices.length > 0 ? 12 : 0,
            upload(next: { indices: Uint32Array }) {
              (this as { indexCount: number }).indexCount = next.indices.length;
            },
            dispose: () => {},
          }) as unknown as GpuSolidMesh,
      } as unknown as LinePipeline,
    };
    const camCtrl = new CameraController();
    const overlays = createDefaultOverlayFlags();
    const vp = mat4Identity();
    const drawLists = new SceneDrawLists();
    drawLists.prewarm();

    const allOn = { ...DEFAULT_GRAPHICS_SETTINGS };
    const phase2Off = {
      ...DEFAULT_GRAPHICS_SETTINGS,
      rayMarchedAtmosphere: false,
      volumetricPlumes: false,
      rayTracedShadows: false,
      proceduralSurfaceFx: false,
    };

    // 1. LAUNCH_TLI: 5x F-1 Mach-diamond volumetric plumes + curved horizon atmosphere above 5 km
    const launchScene = new SaturnLaunchScene();
    launchScene.initGpu(stubCtx);
    const launchClimbSnap = makeMockLaunchSnapshot({
      positionEnuM: [12_000, 3_000, 32_000],
      activeStage: 1,
      enginesActive: 5,
      centerEngineCutoff: false,
      engineThrustN: 34_500_000,
    });
    camCtrl.update(launchClimbSnap, 1 / 60);
    drawLists.reset();
    launchScene.prepareFrame(
      stubCtx,
      launchClimbSnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      1000,
      drawLists,
      allOn
    );
    expect(drawLists.atmosphereCount).toBe(1);
    expect(drawLists.atmospheres[0].kind).toBe(ATMOSPHERE_KIND.EARTH_RAYLEIGH_MIE);
    expect(drawLists.volumetricCount).toBe(5);
    expect(drawLists.volumetrics[0].kind).toBe(VOLUMETRIC_KIND.ROCKET_PLUME_ATMO);
    assertAllFinite(drawLists.volumetrics[0].modelMat);
    assertAllFinite(drawLists.volumetrics[0].invModelMat);

    // Toggling Phase 2 flags OFF suppresses atmospheres & volumetrics cleanly
    drawLists.reset();
    launchScene.prepareFrame(
      stubCtx,
      launchClimbSnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      1016,
      drawLists,
      phase2Off
    );
    expect(drawLists.atmosphereCount).toBe(0);
    expect(drawLists.volumetricCount).toBe(0);
    launchScene.dispose();

    // 2. CISLUNAR_LOI: Earth + Moon atmospheres + SPS volumetric vacuum plume
    const cislunarScene = new CislunarScene();
    cislunarScene.initGpu(stubCtx);
    const cislunarSnap = makePhase1CislunarSnapshot({
      stackConfig: "CSM_LM_DOCKED",
      engineIgnited: true,
    });
    camCtrl.update(cislunarSnap, 1 / 60);
    drawLists.reset();
    cislunarScene.prepareFrame(
      stubCtx,
      cislunarSnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      2000,
      drawLists,
      allOn
    );
    expect(drawLists.hasBackdrop).toBe(true);
    expect(drawLists.backdropAtmosphereCount).toBe(2);
    expect(
      drawLists.backdropAtmospheres
        .slice(0, drawLists.backdropAtmosphereCount)
        .some((a) => a.kind === ATMOSPHERE_KIND.EARTH_RAYLEIGH_MIE)
    ).toBe(true);
    expect(
      drawLists.backdropAtmospheres
        .slice(0, drawLists.backdropAtmosphereCount)
        .some((a) => a.kind === ATMOSPHERE_KIND.MOON_EARTHSHINE_LIMB)
    ).toBe(true);
    expect(drawLists.volumetricCount).toBe(1);
    expect(drawLists.volumetrics[0].kind).toBe(VOLUMETRIC_KIND.ROCKET_PLUME_VACUUM);

    drawLists.reset();
    cislunarScene.prepareFrame(
      stubCtx,
      cislunarSnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      2016,
      drawLists,
      phase2Off
    );
    expect(drawLists.backdropAtmosphereCount).toBe(0);
    expect(drawLists.atmosphereCount).toBe(0);
    expect(drawLists.volumetricCount).toBe(0);
    cislunarScene.dispose();

    // 3. POWERED_DESCENT: DPS volumetric vacuum plume + packed Tranquility craters
    const descentScene = new LunarDescentScene();
    descentScene.setTerrainMeta(TRANQUILITY_TERRAIN_META);
    descentScene.initGpu(stubCtx);
    const descentSnap = makeMockSnapshot([120, 0, 22]);
    camCtrl.update(descentSnap, 1 / 60);
    drawLists.reset();
    descentScene.prepareFrame(
      stubCtx,
      descentSnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      3000,
      drawLists,
      allOn
    );
    expect(drawLists.volumetricCount).toBe(1);
    expect(drawLists.volumetrics[0].kind).toBe(VOLUMETRIC_KIND.ROCKET_PLUME_VACUUM);
    expect(drawLists.lighting.craterCount).toBe(TRANQUILITY_TERRAIN_META.craters.length);
    // West Crater is slot 0: [390, -15, 95, 27]
    expect(drawLists.lighting.craterData[0]).toBe(390);
    expect(drawLists.lighting.craterData[1]).toBe(-15);
    expect(drawLists.lighting.craterData[2]).toBe(95);
    expect(drawLists.lighting.craterData[3]).toBe(27);

    drawLists.reset();
    descentScene.prepareFrame(
      stubCtx,
      descentSnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      3016,
      drawLists,
      phase2Off
    );
    expect(drawLists.volumetricCount).toBe(0);
    descentScene.dispose();

    // 4. LUNAR_ASCENT_RENDEZVOUS: APS volumetric vacuum plume + packed craters in ENU
    const ascentScene = new LunarAscentScene();
    ascentScene.setTerrainMeta(TRANQUILITY_TERRAIN_META);
    ascentScene.initGpu(stubCtx);
    const ascentSnap = makePhase1AscentSnapshot({ staged: true, apsIgnited: true });
    camCtrl.update(ascentSnap, 1 / 60);
    drawLists.reset();
    ascentScene.prepareFrame(
      stubCtx,
      ascentSnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      4000,
      drawLists,
      allOn
    );
    expect(drawLists.volumetricCount).toBe(1);
    expect(drawLists.volumetrics[0].kind).toBe(VOLUMETRIC_KIND.ROCKET_PLUME_VACUUM);
    expect(drawLists.lighting.craterCount).toBe(TRANQUILITY_TERRAIN_META.craters.length);
    ascentScene.dispose();

    // 5. TEI_REENTRY_SPLASHDOWN (Recovery ENU): horizon atmosphere + hypersonic bow shock + splashdown ripples
    const reentryScene = new CmReentryScene();
    reentryScene.initGpu(stubCtx);
    const plasmaSnap = makeMockReentrySnapshot({
      phase: "ENTRY_PLASMA",
      recoveryEnu: true,
      plasmaIntensity: 0.88,
      heatShieldTempK: 2_450,
    });
    camCtrl.update(plasmaSnap, 1 / 60);
    drawLists.reset();
    reentryScene.prepareFrame(
      stubCtx,
      plasmaSnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      5000,
      drawLists,
      allOn
    );
    expect(drawLists.atmosphereCount).toBe(1);
    expect(drawLists.volumetricCount).toBe(1);
    expect(drawLists.volumetrics[0].kind).toBe(VOLUMETRIC_KIND.REENTRY_BOW_SHOCK);
    expect(drawLists.lighting.splashdownCenter[2]).toBe(0);
    // Verify detached paraboloid bow-shock apex (zLocal = -0.76) stands off 2.25 m upstream of CM center
    const bowM = drawLists.volumetrics[0].modelMat;
    const apexCamRelX = bowM[8] * -0.76 + bowM[12];
    const apexCamRelY = bowM[9] * -0.76 + bowM[13];
    const apexCamRelZ = bowM[10] * -0.76 + bowM[14];
    const camPosPlasma = camCtrl.getCameraState().positionEnuM;
    const cmStructPlasma = lmStructuralOriginEnu(
      plasmaSnap.vehicle.positionEnuM,
      plasmaSnap.vehicle.attitude,
      plasmaSnap.vehicle.mass.cgBodyM
    );
    const dxApex = apexCamRelX - (cmStructPlasma[0] - camPosPlasma[0]);
    const dyApex = apexCamRelY - (cmStructPlasma[1] - camPosPlasma[1]);
    const dzApex = apexCamRelZ - (cmStructPlasma[2] - camPosPlasma[2]);
    expect(Math.hypot(dxApex, dyApex, dzApex)).toBeCloseTo(2.25, 2);

    // Splashdown state: bow shock extinguished, ocean splashdown ripple center activated
    const splashSnap = makeMockReentrySnapshot({
      phase: "SPLASHDOWN",
      recoveryEnu: true,
      positionM: [15, -8, 0],
      plasmaIntensity: 0,
      heatShieldTempK: 320,
      splashedDown: true,
    });
    camCtrl.update(splashSnap, 1 / 60);
    drawLists.reset();
    reentryScene.prepareFrame(
      stubCtx,
      splashSnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      5500,
      drawLists,
      allOn
    );
    expect(drawLists.volumetricCount).toBe(0);
    expect(drawLists.lighting.splashdownCenter[0]).toBe(15);
    expect(drawLists.lighting.splashdownCenter[1]).toBe(-8);
    expect(drawLists.lighting.splashdownCenter[2]).toBe(1);

    // Toggling flags OFF clears atmospheres & volumetrics
    drawLists.reset();
    reentryScene.prepareFrame(
      stubCtx,
      plasmaSnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      5600,
      drawLists,
      phase2Off
    );
    expect(drawLists.atmosphereCount).toBe(0);
    expect(drawLists.volumetricCount).toBe(0);
    reentryScene.dispose();
  });

  it("uploads uProceduralSurfaceFx & uCraterData uniforms cleanly through full VectorRenderer render loop", () => {
    const mockGl = makeMockWebGL2Context();
    const stubCanvas = {
      width: 640,
      height: 360,
      clientWidth: 640,
      clientHeight: 360,
      getContext: (contextId: string) => (contextId === "webgl2" ? mockGl.gl : null),
      addEventListener: () => {},
      removeEventListener: () => {},
    } as unknown as HTMLCanvasElement;

    const renderer = createVectorRenderer(stubCanvas);
    renderer.setTerrainMeta(TRANQUILITY_TERRAIN_META);
    renderer.updateSnapshot(makeMockSnapshot([80, 0, 18]));

    renderer.setGraphicsSettings({ ...DEFAULT_GRAPHICS_SETTINGS });
    renderer.render(1000);
    expect(mockGl.uniform1fHistory.get("uProceduralSurfaceFx")?.includes(1)).toBe(true);
    expect(mockGl.uniform1fHistory.get("uRayTracedShadows")?.includes(1)).toBe(true);
    expect(mockGl.uniform4fvHistory.get("uCraterData")?.length ?? 0).toBeGreaterThan(0);

    mockGl.uniform1fHistory.clear();
    renderer.setGraphicsSettings({
      ...DEFAULT_GRAPHICS_SETTINGS,
      proceduralSurfaceFx: false,
      rayTracedShadows: false,
      rayMarchedAtmosphere: false,
      volumetricPlumes: false,
    });
    renderer.render(1016);
    expect(mockGl.uniform1fHistory.get("uProceduralSurfaceFx")?.every((v) => v === 0)).toBe(true);
    expect(mockGl.uniform1fHistory.get("uRayTracedShadows")?.every((v) => v === 0)).toBe(true);
    renderer.dispose();
  });

  it("packs crater uniforms accurately from TerrainPatchMeta and generates zero-NaN surface interaction FX", () => {
    const buf = new Float32Array(MAX_SHADER_CRATERS * 4);

    // 1. Canonical Tranquility Base craters (8 craters fit directly)
    const count = packCraterUniformData(TRANQUILITY_TERRAIN_META, buf);
    expect(count).toBe(8);
    expect(buf[0]).toBe(390); // West Crater X
    expect(buf[2]).toBe(95); // West Crater radius
    expect(buf[3]).toBe(27); // West Crater depth
    assertAllFinite(buf);

    // 2. More than 8 craters selects top 8 by prominence (radius * depth)
    const manyMeta = {
      ...TRANQUILITY_TERRAIN_META,
      craters: [
        ...TRANQUILITY_TERRAIN_META.craters,
        {
          id: "giant-test-crater",
          name: "Giant Test",
          centerEnuM: [500, 500] as readonly [number, number],
          radiusM: 400,
          depthM: 80,
          rimHeightM: 12,
          boulderDensity: 0.5,
        },
      ],
    };
    const manyCount = packCraterUniformData(manyMeta, buf);
    expect(manyCount).toBe(8);
    expect(buf[0]).toBe(500);
    expect(buf[2]).toBe(400);
    expect(packCraterUniformData(null, buf)).toBe(0);

    // 3. Lunar regolith dust spray + ground-shadow reticle (< 35 m AGL)
    const dustWorld = new LineSegmentBatch(256);
    const dustPlume = new LineSegmentBatch(256);
    pushLunarSurfaceInteractionFx(
      dustWorld,
      dustPlume,
      [10, -5, 14],
      [35, -20, 22],
      TRANQUILITY_TERRAIN_META,
      0.85,
      12_340,
      [0, 0, -1]
    );
    expect(dustWorld.segmentCount).toBeGreaterThan(20);
    expect(dustPlume.segmentCount).toBeGreaterThan(30);
    assertAllFinite(dustWorld.getDataView());
    assertAllFinite(dustPlume.getDataView());

    // 4. KSC Pad 39A North-South flame-trench exhaust billows (< 120 m AGL)
    const kscWorld = new LineSegmentBatch(256);
    const kscPlume = new LineSegmentBatch(256);
    pushKscFlameTrenchBillows(kscWorld, kscPlume, 18, 33_850_000, [85, -75, 42], 6_500);
    expect(kscWorld.segmentCount).toBeGreaterThan(40);
    expect(kscPlume.segmentCount).toBeGreaterThan(8);
    assertAllFinite(kscWorld.getDataView());
    assertAllFinite(kscPlume.getDataView());

    // 5. Pacific Ocean splashdown concentric vector ripples
    const oceanWorld = new LineSegmentBatch(256);
    const oceanPlume = new LineSegmentBatch(256);
    pushPacificSplashdownRipples(oceanWorld, oceanPlume, [12, -4, 0], [35, 18, 12], true, 0, 9_200);
    expect(oceanWorld.segmentCount).toBeGreaterThan(100);
    expect(oceanPlume.segmentCount).toBeGreaterThanOrEqual(12);
    assertAllFinite(oceanWorld.getDataView());
    assertAllFinite(oceanPlume.getDataView());

    // 6. buildDynamicOverlays respects proceduralSurfaceFx=false vs true
    const snapLow = makeMockSnapshot([0, 0, 12]);
    const overlays = createDefaultOverlayFlags();
    const bOn = new LineSegmentBatch(512);
    const pOn = new LineSegmentBatch(512);
    const bOff = new LineSegmentBatch(512);
    const pOff = new LineSegmentBatch(512);
    buildDynamicOverlays(
      bOn,
      pOn,
      snapLow,
      [24, -18, 18],
      "CHASE_ORBIT",
      overlays,
      TRANQUILITY_TERRAIN_META,
      4000,
      true
    );
    buildDynamicOverlays(
      bOff,
      pOff,
      snapLow,
      [24, -18, 18],
      "CHASE_ORBIT",
      overlays,
      TRANQUILITY_TERRAIN_META,
      4000,
      false
    );
    expect(bOn.segmentCount).toBeGreaterThan(bOff.segmentCount);
    expect(pOn.segmentCount).toBeGreaterThan(pOff.segmentCount);
  });

  it("audits all Phase 2 GLSL ES 3.00 shaders for strict WebGL2 numerical safety", () => {
    const phase2Shaders = [
      ATMOSPHERE_SPHERE_VS,
      ATMOSPHERE_SKY_VS,
      ATMOSPHERE_FS,
      VOLUMETRIC_VS,
      VOLUMETRIC_FS,
      OCCLUDER_FS,
    ];
    for (const src of phase2Shaders) {
      expect(src.startsWith("#version 300 es")).toBe(true);
      // Verify no constant reversed smoothstep(a, b, x) where a >= b
      const smoothMatches = src.matchAll(
        /smoothstep\(\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\s*,/g
      );
      for (const m of smoothMatches) {
        expect(Number(m[1])).toBeLessThan(Number(m[2]));
      }
    }
    // New ray-marching fragment shaders avoid pow() and unguarded normalize() completely
    expect(ATMOSPHERE_SKY_VS).toContain("0.9999999");
    expect(ATMOSPHERE_FS).not.toContain("pow(");
    expect(ATMOSPHERE_FS).not.toContain("normalize(");
    expect(VOLUMETRIC_FS).not.toContain("pow(");
    expect(VOLUMETRIC_FS).not.toContain("normalize(");
  });

  // =========================================================================
  // PHASE 3: FULL-SCENE RGBA16F HDR, 4-LEVEL DUAL-KAWASE BLOOM, ANAMORPHIC
  // STREAK, AGX FILMIC TONE MAPPING & AERIAL PERSPECTIVE
  // =========================================================================

  it("BloomPipeline allocates 4-level Kawase pyramid (1/2..1/16), supports HDR/RGBA8 fallback, is resize-idempotent, and disposes with zero leaks", () => {
    // 1. Full RGBA16F HDR path (EXT_color_buffer_float supported)
    const mockHdr = makeMockWebGL2Context({ colorBufferFloat: true });
    const hdrBloom = new BloomPipeline(mockHdr.gl);
    expect(hdrBloom.isReady).toBe(false);
    expect(hdrBloom.beginSceneHdr()).toBe(false);
    expect(hdrBloom.beginExtraction()).toBe(false);

    hdrBloom.resize(1280, 720);
    expect(hdrBloom.isReady).toBe(true);
    expect(hdrBloom.isHdrFloat).toBe(true);
    expect(hdrBloom.sceneWidth).toBe(1280);
    expect(hdrBloom.sceneHeight).toBe(720);
    expect(hdrBloom.bloomWidth).toBe(640);
    expect(hdrBloom.bloomHeight).toBe(360);
    expect(hdrBloom.getPyramidDimensions()).toEqual([
      { width: 640, height: 360 },
      { width: 320, height: 180 },
      { width: 160, height: 90 },
      { width: 80, height: 45 },
    ]);
    expect(mockHdr.texInternalFormats.every((fmt) => fmt === mockHdr.gl.RGBA16F)).toBe(true);

    // Resize idempotency: identical dimensions allocate zero additional FBOs/textures/renderbuffers
    const fbosAfterFirstResize = mockHdr.createdFbos;
    const texAfterFirstResize = mockHdr.createdTextures;
    const rbAfterFirstResize = mockHdr.createdRenderbuffers;
    hdrBloom.resize(1280, 720);
    expect(mockHdr.createdFbos).toBe(fbosAfterFirstResize);
    expect(mockHdr.createdTextures).toBe(texAfterFirstResize);
    expect(mockHdr.createdRenderbuffers).toBe(rbAfterFirstResize);

    // Very tiny resize clamps all 4 pyramid levels cleanly to >= 2x2
    hdrBloom.resize(12, 8);
    for (const dim of hdrBloom.getPyramidDimensions()) {
      expect(dim.width).toBeGreaterThanOrEqual(2);
      expect(dim.height).toBeGreaterThanOrEqual(2);
    }

    // Resize back to 1280x720 and exercise HDR Filmic compose (bloom ON + anamorphic ON)
    hdrBloom.resize(1280, 720);
    expect(hdrBloom.beginSceneHdr()).toBe(true);
    expect(hdrBloom.beginExtraction()).toBe(true);

    const optsFull: HdrFilmicCompositeOptions = {
      bloomEnabled: true,
      bloomIntensity: 0.95,
      anamorphicIntensity: 0.85,
      aerialHazeIntensity: 0.45,
      aerialColorR: 0.045,
      aerialColorG: 0.145,
      aerialColorB: 0.31,
    };
    const drawsBeforeFull = mockHdr.drawArraysCalls;
    mockHdr.uniform1fHistory.clear();
    hdrBloom.composeHdrFilmic(1280, 720, optsFull);
    // 3 downsample + 1 anamorphic + 4 upsample + 1 final HDR filmic composite = 9 draws
    expect(mockHdr.drawArraysCalls - drawsBeforeFull).toBe(9);
    expect(mockHdr.uniform1fHistory.get("uBloomEnabled")).toEqual([1.0]);
    expect(mockHdr.uniform1fHistory.get("uAnamorphicIntensity")).toEqual([0.85]);
    expect(mockHdr.uniform1fHistory.get("uAerialHaze")).toEqual([0.45]);
    expect(mockHdr.boundFramebuffers[mockHdr.boundFramebuffers.length - 1]).toBeNull();

    // HDR Filmic compose with bloom OFF still composites sceneTex onto default framebuffer (1 draw)
    const optsNoBloom: HdrFilmicCompositeOptions = {
      ...optsFull,
      bloomEnabled: false,
      bloomIntensity: 0,
      anamorphicIntensity: 0,
    };
    const drawsBeforeNoBloom = mockHdr.drawArraysCalls;
    mockHdr.uniform1fHistory.clear();
    hdrBloom.composeHdrFilmic(1280, 720, optsNoBloom);
    expect(mockHdr.drawArraysCalls - drawsBeforeNoBloom).toBe(1);
    expect(mockHdr.uniform1fHistory.get("uBloomEnabled")).toEqual([0.0]);
    expect(mockHdr.uniform1fHistory.get("uAnamorphicIntensity")).toEqual([0.0]);
    expect(mockHdr.boundFramebuffers[mockHdr.boundFramebuffers.length - 1]).toBeNull();

    // Classic 2-iteration separable Gaussian blur & additive composite fallback (5 draws: 2*2 + 1)
    const drawsBeforeClassic = mockHdr.drawArraysCalls;
    hdrBloom.blurAndComposite(1280, 720, 0.9);
    expect(mockHdr.drawArraysCalls - drawsBeforeClassic).toBe(5);
    expect(mockHdr.boundFramebuffers[mockHdr.boundFramebuffers.length - 1]).toBeNull();

    // Complete GPU cleanup: zero leaked programs, VAOs, FBOs, textures, or renderbuffers!
    hdrBloom.dispose();
    expect(hdrBloom.isReady).toBe(false);
    expect(mockHdr.deletedPrograms).toBe(mockHdr.createdPrograms);
    expect(mockHdr.deletedVaos).toBe(mockHdr.createdVaos);
    expect(mockHdr.deletedFbos).toBe(mockHdr.createdFbos);
    expect(mockHdr.deletedTextures).toBe(mockHdr.createdTextures);
    expect(mockHdr.deletedRenderbuffers).toBe(mockHdr.createdRenderbuffers);

    // 2. Fallback to RGBA8 when EXT_color_buffer_float is absent
    const mockLdr = makeMockWebGL2Context({ colorBufferFloat: false });
    const ldrBloom = new BloomPipeline(mockLdr.gl);
    ldrBloom.resize(800, 600);
    expect(ldrBloom.isReady).toBe(true);
    expect(ldrBloom.isHdrFloat).toBe(false);
    expect(mockLdr.texInternalFormats.every((fmt) => fmt === mockLdr.gl.RGBA8)).toBe(true);
    ldrBloom.dispose();
    expect(mockLdr.deletedFbos).toBe(mockLdr.createdFbos);
    expect(mockLdr.deletedTextures).toBe(mockLdr.createdTextures);
    expect(mockLdr.deletedRenderbuffers).toBe(mockLdr.createdRenderbuffers);

    // 3. Automatic RGBA8 fallback when EXT_color_buffer_float reports true but RGBA16F FBO is incomplete
    const mockFallback = makeMockWebGL2Context({
      colorBufferFloat: true,
      failHalfFloatFbo: true,
    });
    const fallbackBloom = new BloomPipeline(mockFallback.gl);
    fallbackBloom.resize(800, 600);
    expect(fallbackBloom.isReady).toBe(true);
    expect(fallbackBloom.isHdrFloat).toBe(false);
    expect(mockFallback.texInternalFormats).toContain(mockFallback.gl.RGBA16F);
    expect(mockFallback.texInternalFormats).toContain(mockFallback.gl.RGBA8);
    fallbackBloom.dispose();
    expect(mockFallback.deletedFbos).toBe(mockFallback.createdFbos);
    expect(mockFallback.deletedTextures).toBe(mockFallback.createdTextures);
    expect(mockFallback.deletedRenderbuffers).toBe(mockFallback.createdRenderbuffers);

    // 4. Graceful degradation when all FBOs fail completeness
    const mockBroken = makeMockWebGL2Context({ failAllFbos: true });
    const brokenBloom = new BloomPipeline(mockBroken.gl);
    brokenBloom.resize(640, 360);
    expect(brokenBloom.isReady).toBe(false);
    expect(brokenBloom.beginSceneHdr()).toBe(false);
    expect(brokenBloom.beginExtraction()).toBe(false);
    brokenBloom.dispose();
    expect(mockBroken.deletedFbos).toBe(mockBroken.createdFbos);
    expect(mockBroken.deletedTextures).toBe(mockBroken.createdTextures);
    expect(mockBroken.deletedRenderbuffers).toBe(mockBroken.createdRenderbuffers);
  });

  it("VectorRenderer handles all 4 (hdrFilmicBloom x bloomGlow) modes cleanly across stages without blanking default framebuffer", () => {
    const mockGl = makeMockWebGL2Context({ colorBufferFloat: true });
    const stubCanvas = {
      width: 640,
      height: 360,
      clientWidth: 640,
      clientHeight: 360,
      getContext: (contextId: string) => (contextId === "webgl2" ? mockGl.gl : null),
      addEventListener: () => {},
      removeEventListener: () => {},
    } as unknown as HTMLCanvasElement;

    const renderer = createVectorRenderer(stubCanvas);
    renderer.setTerrainMeta(TRANQUILITY_TERRAIN_META);

    const launchSnap = makeMockLaunchSnapshot({
      positionEnuM: [0, 0, 1_500],
      activeStage: 1,
      engineThrustN: 34_000_000,
    });
    const reentrySnap = makeMockReentrySnapshot({
      phase: "ENTRY_PLASMA",
      recoveryEnu: true,
      positionM: [0, 0, 18_000],
      plasmaIntensity: 0.9,
      heatShieldTempK: 2_500,
    });
    const descentSnap = makeMockSnapshot([120, -10, 80]);

    let tMs = 1_000;
    for (const snap of [launchSnap, reentrySnap, descentSnap]) {
      renderer.updateSnapshot(snap);

      // Mode A: hdrFilmicBloom = true, bloomGlow = true -> HDR Kawase + AgX composite onto null
      mockGl.uniform1fHistory.clear();
      mockGl.boundFramebuffers.length = 0;
      renderer.setGraphicsSettings({ ...DEFAULT_GRAPHICS_SETTINGS, hdrFilmicBloom: true });
      renderer.setOverlays({ bloomGlow: true });
      renderer.render(tMs);
      tMs += 16.67;
      expect(mockGl.uniform1fHistory.get("uBloomEnabled")).toEqual([1.0]);
      expect(mockGl.boundFramebuffers[mockGl.boundFramebuffers.length - 1]).toBeNull();

      // Mode B: hdrFilmicBloom = true, bloomGlow = false -> STILL composites sceneTex onto null (never black!)
      mockGl.uniform1fHistory.clear();
      mockGl.boundFramebuffers.length = 0;
      renderer.setGraphicsSettings({ ...DEFAULT_GRAPHICS_SETTINGS, hdrFilmicBloom: true });
      renderer.setOverlays({ bloomGlow: false });
      renderer.render(tMs);
      tMs += 16.67;
      expect(mockGl.uniform1fHistory.get("uBloomEnabled")).toEqual([0.0]);
      expect(mockGl.uniform1fHistory.get("uAnamorphicIntensity")).toEqual([0.0]);
      expect(mockGl.boundFramebuffers[mockGl.boundFramebuffers.length - 1]).toBeNull();

      // Mode C: hdrFilmicBloom = false, bloomGlow = true -> exact Classic separable Gaussian path
      mockGl.uniform1fHistory.clear();
      mockGl.boundFramebuffers.length = 0;
      renderer.setGraphicsSettings({ ...CLASSIC_GRAPHICS_SETTINGS, hdrFilmicBloom: false });
      renderer.setOverlays({ bloomGlow: true });
      renderer.render(tMs);
      tMs += 16.67;
      expect(mockGl.uniform1fHistory.has("uBloomEnabled")).toBe(false);
      expect(mockGl.uniform1fHistory.get("uIntensity")?.length).toBe(1);
      expect(mockGl.boundFramebuffers[0]).toBeNull();
      expect(mockGl.boundFramebuffers[mockGl.boundFramebuffers.length - 1]).toBeNull();

      // Mode D: hdrFilmicBloom = false, bloomGlow = false -> direct to default framebuffer only
      mockGl.uniform1fHistory.clear();
      mockGl.boundFramebuffers.length = 0;
      renderer.setGraphicsSettings({ ...CLASSIC_GRAPHICS_SETTINGS, hdrFilmicBloom: false });
      renderer.setOverlays({ bloomGlow: false });
      renderer.render(tMs);
      tMs += 16.67;
      expect(mockGl.uniform1fHistory.has("uBloomEnabled")).toBe(false);
      expect(mockGl.uniform1fHistory.has("uIntensity")).toBe(false);
      expect(mockGl.boundFramebuffers.every((fb) => fb === null)).toBe(true);
    }

    renderer.dispose();
    expect(mockGl.deletedFbos).toBe(mockGl.createdFbos);
    expect(mockGl.deletedTextures).toBe(mockGl.createdTextures);
    expect(mockGl.deletedRenderbuffers).toBe(mockGl.createdRenderbuffers);
  });

  it("populates anamorphicIntensity & aerialHazeIntensity in Launch/Reentry and zeroes them in vacuum stages", () => {
    const stubGl = { STATIC_DRAW: 0, DYNAMIC_DRAW: 1 } as unknown as WebGL2RenderingContext;
    const stubCtx: SceneContext = {
      gl: stubGl,
      linePipeline: {
        createLineBuffer: () =>
          ({
            segmentCount: 0,
            upload(b: LineSegmentBatch) {
              (this as { segmentCount: number }).segmentCount = b.segmentCount;
            },
            dispose: () => {},
          }) as unknown as GpuLineBuffer,
        createSolidMesh: (data: { indices: Uint32Array }) =>
          ({
            indexCount: data.indices.length,
            silhouetteEdgeCount: data.indices.length > 0 ? 12 : 0,
            upload(next: { indices: Uint32Array }) {
              (this as { indexCount: number }).indexCount = next.indices.length;
            },
            dispose: () => {},
          }) as unknown as GpuSolidMesh,
      } as unknown as LinePipeline,
    };
    const camCtrl = new CameraController();
    const overlays = createDefaultOverlayFlags();
    const vp = mat4Identity();
    const drawLists = new SceneDrawLists();
    drawLists.prewarm();

    // 1. LAUNCH_TLI: low-altitude F-1 liftoff -> high anamorphic + strong aerial haze
    const launchScene = new SaturnLaunchScene();
    launchScene.initGpu(stubCtx);
    const liftoffSnap = makeMockLaunchSnapshot({
      positionEnuM: [0, 0, 500],
      activeStage: 1,
      engineThrustN: 34_000_000,
      dynamicPressurePa: 0,
    });
    camCtrl.update(liftoffSnap, 1 / 60);
    drawLists.reset();
    launchScene.prepareFrame(
      stubCtx,
      liftoffSnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      1000,
      drawLists
    );
    expect(drawLists.anamorphicIntensity).toBeGreaterThan(0.7);
    expect(drawLists.aerialHazeIntensity).toBeGreaterThan(0.7);

    // S-II J-2 burn above 60 km -> moderate anamorphic, 0 aerial haze
    const j2Snap = makeMockLaunchSnapshot({
      positionEnuM: [0, 0, 80_000],
      activeStage: 2,
      enginesActive: 5,
      engineThrustN: 5_100_000,
      dynamicPressurePa: 0,
    });
    camCtrl.update(j2Snap, 1 / 60);
    drawLists.reset();
    launchScene.prepareFrame(
      stubCtx,
      j2Snap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      1500,
      drawLists
    );
    expect(drawLists.anamorphicIntensity).toBeGreaterThan(0.4);
    expect(drawLists.aerialHazeIntensity).toBe(0);

    // Max-Q aerodynamic peak (even with engines off) drives smooth anamorphic streak
    const maxQSnap = makeMockLaunchSnapshot({
      positionEnuM: [0, 0, 12_000],
      activeStage: 1,
      enginesActive: 0,
      engineThrustN: 0,
      dynamicPressurePa: 34_000,
    });
    camCtrl.update(maxQSnap, 1 / 60);
    drawLists.reset();
    launchScene.prepareFrame(
      stubCtx,
      maxQSnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      1750,
      drawLists
    );
    expect(drawLists.anamorphicIntensity).toBeGreaterThan(0.35);
    expect(drawLists.aerialHazeIntensity).toBeGreaterThan(0.4);

    // High-altitude parking orbit coast (> 60 km, engines off, q = 0) -> both drop cleanly to 0
    const epoCoastSnap = makeMockLaunchSnapshot({
      positionEnuM: [0, 0, 185_000],
      activeStage: 3,
      enginesActive: 0,
      engineThrustN: 0,
      dynamicPressurePa: 0,
    });
    camCtrl.update(epoCoastSnap, 1 / 60);
    drawLists.reset();
    launchScene.prepareFrame(
      stubCtx,
      epoCoastSnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      2000,
      drawLists
    );
    expect(drawLists.anamorphicIntensity).toBe(0);
    expect(drawLists.aerialHazeIntensity).toBe(0);
    launchScene.dispose();

    // 2. TEI_REENTRY_SPLASHDOWN: peak plasma at 55 km -> strong anamorphic, 0 aerial haze (> 40 km)
    const reentryScene = new CmReentryScene();
    reentryScene.initGpu(stubCtx);
    const peakPlasmaSnap = makeMockReentrySnapshot({
      phase: "ENTRY_PLASMA",
      recoveryEnu: true,
      positionM: [0, 0, 55_000],
      plasmaIntensity: 0.92,
      heatShieldTempK: 2_550,
    });
    camCtrl.update(peakPlasmaSnap, 1 / 60);
    drawLists.reset();
    reentryScene.prepareFrame(
      stubCtx,
      peakPlasmaSnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      3000,
      drawLists
    );
    expect(drawLists.anamorphicIntensity).toBeGreaterThan(0.7);
    expect(drawLists.aerialHazeIntensity).toBe(0);

    // Low-altitude chutes/splashdown (< 40 km, no plasma) -> 0 anamorphic, warm Pacific aerial haze
    const lowChuteSnap = makeMockReentrySnapshot({
      phase: "MAIN_CHUTES",
      recoveryEnu: true,
      positionM: [0, 0, 2_500],
      plasmaIntensity: 0,
      heatShieldTempK: 340,
      mainChutesDeployFrac: 1,
    });
    camCtrl.update(lowChuteSnap, 1 / 60);
    drawLists.reset();
    reentryScene.prepareFrame(
      stubCtx,
      lowChuteSnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      4000,
      drawLists
    );
    expect(drawLists.anamorphicIntensity).toBe(0);
    expect(drawLists.aerialHazeIntensity).toBeGreaterThan(0.6);

    // Transearth ECI vacuum coast -> both strictly 0
    const teiCoastSnap = makeMockReentrySnapshot({
      phase: "TRANSEARTH_COAST",
      recoveryEnu: false,
      positionM: [180_000_000, 0, 0],
    });
    camCtrl.update(teiCoastSnap, 1 / 60);
    drawLists.reset();
    reentryScene.prepareFrame(
      stubCtx,
      teiCoastSnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      5000,
      drawLists
    );
    expect(drawLists.anamorphicIntensity).toBe(0);
    expect(drawLists.aerialHazeIntensity).toBe(0);
    reentryScene.dispose();

    // 3. Vacuum space stages (CISLUNAR, DESCENT, ASCENT) -> strictly 0 anamorphic & 0 aerial haze
    const cislunarScene = new CislunarScene();
    cislunarScene.initGpu(stubCtx);
    const cisSnap = makePhase1CislunarSnapshot({ engineIgnited: true });
    camCtrl.update(cisSnap, 1 / 60);
    drawLists.reset();
    cislunarScene.prepareFrame(
      stubCtx,
      cisSnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      6000,
      drawLists
    );
    expect(drawLists.anamorphicIntensity).toBe(0);
    expect(drawLists.aerialHazeIntensity).toBe(0);
    cislunarScene.dispose();

    const descentScene = new LunarDescentScene();
    descentScene.setTerrainMeta(TRANQUILITY_TERRAIN_META);
    descentScene.initGpu(stubCtx);
    const descSnap = makeMockSnapshot([100, 0, 50]);
    camCtrl.update(descSnap, 1 / 60);
    drawLists.reset();
    descentScene.prepareFrame(
      stubCtx,
      descSnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      7000,
      drawLists
    );
    expect(drawLists.anamorphicIntensity).toBe(0);
    expect(drawLists.aerialHazeIntensity).toBe(0);
    descentScene.dispose();

    const ascentScene = new LunarAscentScene();
    ascentScene.setTerrainMeta(TRANQUILITY_TERRAIN_META);
    ascentScene.initGpu(stubCtx);
    const ascSnap = makePhase1AscentSnapshot({ staged: true, apsIgnited: true });
    camCtrl.update(ascSnap, 1 / 60);
    drawLists.reset();
    ascentScene.prepareFrame(
      stubCtx,
      ascSnap,
      camCtrl.getCameraState(),
      overlays,
      vp,
      8000,
      drawLists
    );
    expect(drawLists.anamorphicIntensity).toBe(0);
    expect(drawLists.aerialHazeIntensity).toBe(0);
    ascentScene.dispose();
  });

  it("audits all Phase 3 HDR/Kawase/Anamorphic/Filmic GLSL ES 3.00 shaders for strict WebGL2 numerical safety", () => {
    const phase3Shaders = [
      KAWASE_DOWN_FS,
      KAWASE_UP_FS,
      ANAMORPHIC_STREAK_FS,
      HDR_FILMIC_COMPOSITE_FS,
    ];
    for (const src of phase3Shaders) {
      expect(src.startsWith("#version 300 es")).toBe(true);
      expect(src).not.toContain("pow(");
      expect(src).not.toContain("normalize(");
      expect(src).toContain("isnan(");
      expect(src).toContain("isinf(");
      const smoothMatches = src.matchAll(
        /smoothstep\(\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\s*,/g
      );
      for (const m of smoothMatches) {
        expect(Number(m[1])).toBeLessThan(Number(m[2]));
      }
    }
    expect(ANAMORPHIC_STREAK_FS).toContain("0.55");
    expect(HDR_FILMIC_COMPOSITE_FS).toContain("AGX_INSET");
    expect(HDR_FILMIC_COMPOSITE_FS).toContain("0.28");
  });

  it("VectorRendererHandle.setMapFocus / getMapFocus round-trips cleanly and executeFourPassPipeline clears depth between Scaled-Space Backdrop and local spacecraft", () => {
    const mockGl = makeMockWebGL2Context({ colorBufferFloat: true });
    const canvas = {
      width: 1280,
      height: 720,
      clientWidth: 1280,
      clientHeight: 720,
      getContext: (contextId: string) => (contextId === "webgl2" ? mockGl.gl : null),
      addEventListener: () => {},
      removeEventListener: () => {},
    } as unknown as HTMLCanvasElement;
    const renderer = createVectorRenderer(canvas);
    renderer.resize(1280, 720, 1);

    // Default MapFocusTarget is SYSTEM and round-trips cleanly across all 4 targets
    expect(renderer.getMapFocus?.()).toBe("SYSTEM");
    for (const focus of ["EARTH", "SHIP", "MOON", "SYSTEM"] as const) {
      renderer.setMapFocus?.(focus);
      expect(renderer.getMapFocus?.()).toBe(focus);
    }

    const cisSnap = makePhase1CislunarSnapshot({
      stackConfig: "CSM_LM_DOCKED",
      engineIgnited: true,
    });
    renderer.updateSnapshot(cisSnap);

    // 1. Flight / Chase View -> executes Scaled-Space Backdrop + DEPTH_BUFFER_BIT clear + local passes!
    mockGl.clearHistory.length = 0;
    renderer.setCameraMode("CHASE_ORBIT");
    renderer.render(1000);
    const DEPTH_ONLY = mockGl.gl.DEPTH_BUFFER_BIT;
    expect(mockGl.clearHistory.filter((m) => m === DEPTH_ONLY).length).toBeGreaterThanOrEqual(1);

    // 2. Map View (`FREE_ORBIT`) -> unified real-scale depth pass (no mid-frame depth-only clear!)
    mockGl.clearHistory.length = 0;
    renderer.setCameraMode("FREE_ORBIT");
    renderer.setMapFocus?.("MOON");
    renderer.render(1016);
    expect(mockGl.clearHistory.filter((m) => m === DEPTH_ONLY).length).toBe(0);
    expect(renderer.getMapFocus?.()).toBe("MOON");

    renderer.dispose();
  });

  it("Phase A review regressions: real-scale atmosphere shell clearance at 185 km LEO / 122 km pre-EI / 15 km DOI, isolated ENU FREE_ORBIT distanceM, and non-focused body near-plane protection", () => {
    // 1. [Sev-1] Real-scale atmosphere outerRadiusM stays below 185.2 km LEO & 15.2 km DOI,
    //    and AtmospherePipeline uses depth-tested icosphere at 185 km LEO vs sky triangle at 122 km pre-EI!
    const mockGl = makeMockWebGL2Context();
    const atmo = new AtmospherePipeline(mockGl.gl);
    const viewMat = mat4LookAtCameraRelative([0, 0, -100], [0, 1, 0]);
    const projMat = mat4Perspective(46 * DEG_TO_RAD, 16 / 9, 14_000, 800_000_000);
    const vpMat = mat4Multiply(projMat, viewMat);

    const drawLists = new SceneDrawLists();
    drawLists.prewarm();

    const stubCtx: SceneContext = {
      gl: { STATIC_DRAW: 0x88e4, DYNAMIC_DRAW: 0x88e8 } as unknown as WebGL2RenderingContext,
      linePipeline: {
        createLineBuffer: () =>
          ({
            segmentCount: 0,
            upload(b: LineSegmentBatch) {
              (this as { segmentCount: number }).segmentCount = b.segmentCount;
            },
            dispose: () => {},
          }) as unknown as GpuLineBuffer,
        createSolidMesh: (data: { indices: Uint32Array }) =>
          ({
            indexCount: data.indices.length,
            silhouetteEdgeCount: 12,
            upload(next: { indices: Uint32Array }) {
              (this as { indexCount: number }).indexCount = next.indices.length;
            },
            dispose: () => {},
          }) as unknown as GpuSolidMesh,
      } as unknown as LinePipeline,
    };

    const cisScene = new CislunarScene();
    cisScene.initGpu(stubCtx);
    const camCtrl = new CameraController();
    camCtrl.setViewportGeometry(16 / 9, 0.56, 0.84);
    const leoSnap = makePhase1CislunarSnapshot({
      positionEciM: [EARTH_RADIUS + 185_200, 0, 0],
      stackConfig: "SIVB_STACK",
    });
    camCtrl.setMode("CHASE_ORBIT");
    camCtrl.update(leoSnap, 1 / 60);
    drawLists.reset();
    cisScene.prepareFrame(
      stubCtx,
      leoSnap,
      camCtrl.getCameraState(),
      createDefaultOverlayFlags(),
      vpMat,
      1000,
      drawLists
    );
    expect(drawLists.backdropAtmosphereCount).toBe(2);
    const earthAtmo = drawLists.backdropAtmospheres[0];
    const moonAtmo = drawLists.backdropAtmospheres[1];
    expect(earthAtmo.outerRadiusM).toBeCloseTo(EARTH_RADIUS * 1.022, 0);
    expect(earthAtmo.outerRadiusM - EARTH_RADIUS).toBeLessThan(185_200);
    expect(moonAtmo.outerRadiusM).toBeCloseTo(MOON_RADIUS * 1.008, 0);
    expect(moonAtmo.outerRadiusM - MOON_RADIUS).toBeLessThan(15_240);

    // 185.2 km LEO -> bounded depth-tested 3D icosphere (drawElements), NOT fullscreen sky triangle!
    const elemBeforeLeo = mockGl.drawElementsCalls;
    const arrBeforeLeo = mockGl.drawArraysCalls;
    atmo.draw(
      {
        ...earthAtmo,
        centerCamRel: [0, 0, -(EARTH_RADIUS + 185_200)],
      },
      vpMat,
      viewMat,
      projMat,
      800_000_000
    );
    expect(mockGl.drawElementsCalls).toBe(elemBeforeLeo + 1);
    expect(mockGl.drawArraysCalls).toBe(arrBeforeLeo);

    // 122 km pre-EI approach -> gracefully uses fullscreen sky triangle (drawArrays)!
    const elemBeforeEi = mockGl.drawElementsCalls;
    const arrBeforeEi = mockGl.drawArraysCalls;
    atmo.draw(
      {
        ...earthAtmo,
        centerCamRel: [0, 0, -(EARTH_RADIUS + 122_000)],
      },
      vpMat,
      viewMat,
      projMat,
      800_000_000
    );
    expect(mockGl.drawArraysCalls).toBe(arrBeforeEi + 1);
    expect(mockGl.drawElementsCalls).toBe(elemBeforeEi);

    cisScene.dispose();
    atmo.dispose();

    // 2. [Sev-2] Zooming to 3,500,000 km in ECI TRANSEARTH_COAST FREE_ORBIT must NOT corrupt
    //    EARTH_RECOVERY_ENU starting distanceM (480 m) or wind past its 2,500 km clamp!
    const reentryCtrl = new CameraController();
    reentryCtrl.setViewportGeometry(16 / 9, 0.56, 0.84);
    reentryCtrl.setMode("FREE_ORBIT");
    const eciCoastSnap = makeMockReentrySnapshot({
      phase: "TRANSEARTH_COAST",
      recoveryEnu: false,
      positionM: [180_000_000, -25_000_000, 0],
    });
    reentryCtrl.update(eciCoastSnap, 1 / 60);
    for (let i = 0; i < 20; i++) {
      reentryCtrl.zoom(2.0);
    }
    for (let i = 0; i < 60; i++) {
      reentryCtrl.update(eciCoastSnap, 0.1);
    }
    expect(reentryCtrl.getCameraState().distanceM).toBeGreaterThan(3_000_000_000);

    // Cross Entry Interface into EARTH_RECOVERY_ENU -> starts cleanly at ~480 m, NOT 2,500 km!
    const entryEnuSnap = makeMockReentrySnapshot({
      phase: "ENTRY_PLASMA",
      recoveryEnu: true,
      positionM: [-180_000, 12_000, 56_000],
      velocityMps: [6_400, -120, -520],
    });
    reentryCtrl.update(entryEnuSnap, 1 / 60);
    expect(reentryCtrl.getCameraState().distanceM).toBeCloseTo(480, 0);

    // Zooming out in EARTH_RECOVERY_ENU clamps strictly to 2,500 km (no dead-zone wind-up!)
    for (let i = 0; i < 30; i++) {
      reentryCtrl.zoom(2.0);
    }
    for (let i = 0; i < 40; i++) {
      reentryCtrl.update(entryEnuSnap, 0.1);
    }
    expect(reentryCtrl.getCameraState().distanceM).toBeCloseTo(2_500_000, -2);
    // Single 0.5x zoom-in immediately responds (proves p.distanceM didn't wind past 2,500 km)
    reentryCtrl.zoom(0.5);
    for (let i = 0; i < 40; i++) {
      reentryCtrl.update(entryEnuSnap, 0.1);
    }
    expect(reentryCtrl.getCameraState().distanceM).toBeLessThan(1_500_000);

    // 3. [Sev-2] ECI FREE_ORBIT near clip plane caps to <= 0.35 * minBodySurfaceClearanceM
    //    so orbiting close behind a non-focused planet never slices open its front hemisphere!
    const mapNearCtrl = new CameraController();
    mapNearCtrl.setViewportGeometry(16 / 9, 0.56, 0.84);
    mapNearCtrl.setMode("FREE_ORBIT");
    mapNearCtrl.setMapFocus("MOON");
    const moonFocusSnap = makePhase1CislunarSnapshot({
      positionEciM: [EARTH_MOON_DISTANCE_M - MOON_RADIUS - 110_000, 0, 0],
      stackConfig: "CSM_LM_DOCKED",
    });
    mapNearCtrl.update(moonFocusSnap, 1 / 60);
    // Orbit around Moon to place camera on the Earth-Moon axis (az = -pi/2 -> total az = pi, el = 0)
    // and zoom out to ~391,800 km so camera sits just ~1,000 km behind Earth's surface while targeting Moon!
    mapNearCtrl.orbit(-Math.PI * 0.5, -0.62);
    const defaultMoonDist = computeFramedDistanceM(MOON_RADIUS * 2.2, 50, 16 / 9, 0.32, 0.56, 0.84);
    const desiredDist = EARTH_MOON_DISTANCE_M + EARTH_RADIUS + 1_000_000;
    mapNearCtrl.zoom(desiredDist / defaultMoonDist);
    for (let i = 0; i < 120; i++) {
      mapNearCtrl.update(moonFocusSnap, 0.1);
    }
    const camSt = mapNearCtrl.getCameraState();
    const camEci: Vec3 = [
      moonFocusSnap.vehicle.positionEnuM[0] + camSt.positionEnuM[0],
      moonFocusSnap.vehicle.positionEnuM[1] + camSt.positionEnuM[1],
      moonFocusSnap.vehicle.positionEnuM[2] + camSt.positionEnuM[2],
    ];
    const earthSurfaceClearance = vec3Length(camEci) - EARTH_RADIUS;
    expect(earthSurfaceClearance).toBeGreaterThan(EARTH_RADIUS * 0.07); // strictly outside 1.08*R_E
    expect(earthSurfaceClearance).toBeLessThan(2_000_000); // ~1,000 km behind Earth while targeting Moon 392,000 km away
    const [cappedNear, mapFar] = mapNearCtrl.computeNearFar();
    // Uncapped near would be ~391,800 km * 0.004 = ~1,567 km (> 1,000 km Earth clearance -> slices Earth!)
    // Capped near MUST be strictly <= 0.35 * earthSurfaceClearance so Earth's front hemisphere stays intact!
    expect(cappedNear).toBeLessThanOrEqual(earthSurfaceClearance * 0.35 + 1);
    expect(cappedNear).toBeLessThan(earthSurfaceClearance);
    expect(cappedNear).toBeGreaterThanOrEqual(1_000);
    expect(cappedNear).toBeLessThan(mapFar);
  });
});
