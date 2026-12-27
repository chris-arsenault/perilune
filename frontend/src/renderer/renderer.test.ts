/**
 * Pure-TS unit tests for the Perilune Phase 5 WebGL2 wireframe renderer
 * math, camera controller, LM-5 CAD geometry, marching-squares terrain
 * contours, and dynamic telemetry overlays.
 */

import { describe, expect, it } from "vitest";
import {
  DEG_TO_RAD,
  IDENTITY_QUAT,
  MOON_RADIUS,
  evaluateCanonicalTranquilityReliefM,
  evaluateLunarCurvatureDropM,
  APOLLO11_REGIONAL_CRATERS,
  APOLLO11_REGIONAL_MASSIFS,
  TRANQUILITY_TERRAIN_META,
  evaluatePlanetaryReliefM,
  type AgcSnapshot,
  type CameraMode,
  type DapAxisPhasePlane,
  type LandingLegState,
  type ObservatorySnapshot,
  type RcsJetState,
  type TerrainPatchMeta,
  type Vec3,
} from "../contracts";
import { CameraController } from "./camera";
import { buildDynamicOverlays, createDefaultOverlayFlags } from "./dynamicOverlay";
import {
  LM_GEOMETRY_CONSTANTS,
  buildLmOccluderMesh,
  buildLmWireframe,
  computeGimbaledExhaustDirBody,
  computeGimbaledNozzleExitBodyM,
  createDefaultLmGeometryState,
} from "./geometry/lmGeometry";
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
import { LINE_INSTANCE_STRIDE_FLOATS, LineSegmentBatch } from "./lineBuffer";
import {
  bodyPointToWorldEnu,
  lmStructuralOriginEnu,
  mat4LookAtCameraRelative,
  mat4ModelBodyToCamRel,
  mat4Multiply,
  mat4Perspective,
  projectCamRelToNdc,
  quatFromAxisAngle,
  vec3Length,
  vec3Sub,
  worldToCameraRelative,
  worldToCameraRelativeF32,
} from "./math";
import { generateStarfieldData } from "./starfield";
import { createVectorRenderer } from "./vectorRenderer";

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
      // Camera eye must stay at chase orbit distance (~18.5 m), never lagging 170+ m behind
      expect(st.distanceM).toBeCloseTo(18.5, 2);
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

  it("buildRegionalLunarPatch builds watertight solid occluder + displaced wireframe + crater rims in < 50 ms across all altitude bands", () => {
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

    for (const st of stations) {
      const t0 = performance.now();
      const patch = buildRegionalLunarPatch(st.pos, TRANQUILITY_TERRAIN_META);
      const elapsedMs = performance.now() - t0;

      expect(patch.key.band).toBe(st.expectedBand);
      expect(patch.key.spanM).toBe(st.expectedSpanM);
      // Center is snapped to exact integer multiples of cellStepM so vertices never swim
      expect(Math.abs(patch.key.centerXEnuM % patch.key.cellStepM)).toBe(0);
      expect(Math.abs(patch.key.centerYEnuM % patch.key.cellStepM)).toBe(0);
      // Fast build budget (< 50 ms)
      expect(elapsedMs).toBeLessThan(50);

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
