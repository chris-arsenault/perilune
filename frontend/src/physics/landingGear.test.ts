import { describe, expect, it } from "vitest";
import {
  CONTACT_PROBE_LENGTH_M,
  FOOTPAD_Z_BODY_M,
  IDENTITY_QUAT,
  MAX_STRUT_COMPRESSION_M,
  ZERO_VEC3,
} from "../contracts";
import {
  computeStrutSpringForceN,
  createInitialTouchdownTracker,
  evaluateLandingGearForces,
  HONEYCOMB_YIELD_M,
} from "./landingGear";
import { IDLE_ACTUATOR_COMMAND, LmPhysicsEngine } from "./lmPhysics";
import { computeLmMassProperties } from "./massProperties";
import { getSurfaceEnuZ } from "./terrain";
import { eulerZYXToQuat } from "./vecMath";

describe("landingGear — 4-leg probes, honeycomb crushable struts & touchdown classification", () => {
  it("triggers CONTACT_LIGHT at 1.7 m probe clearance then settles to LANDED_NOMINAL on gentle descent", () => {
    const zGround = getSurfaceEnuZ(0, 0, true);
    const massLanding = computeLmMassProperties(200, 320, 220, true);
    // Start so footpads are ~2.2 m above ground (just above 1.7 m contact probe length)
    const startCgZ = zGround - (FOOTPAD_Z_BODY_M - massLanding.cgBodyM[2]) + 2.2;

    const engine = new LmPhysicsEngine(
      {
        missionTimeSec: 720,
        getSec: 369_905,
        positionEnuM: [0, 0, startCgZ],
        velocityEnuMps: [0, 0, -0.9],
        attitude: eulerZYXToQuat(0, 0, Math.PI),
        angularVelocityBodyRadPerSec: ZERO_VEC3,
        dpsFuelKg: 200,
        dpsOxidizerKg: 320,
        rcsPropellantKg: 220,
        dpsIgnited: false,
        dpsThrottle: 0,
        radarAntennaPos: 2,
      },
      { radarNoise: false, boulderFieldAtLanding: true }
    );

    const s0 = engine.getSnapshot();
    expect(s0.contactLight).toBe(false);
    expect(s0.touchdownStatus).toBe("IN_FLIGHT");

    let sawContactLight = false;
    let clearanceAtContactLight = -1;

    // Simulate 4.5 seconds of free descent and honeycomb settlement
    for (let i = 0; i < 225; i++) {
      const res = engine.step(0.02, IDLE_ACTUATOR_COMMAND);
      if (!sawContactLight && res.state.contactLight) {
        sawContactLight = true;
        clearanceAtContactLight = Math.min(...res.state.legs.map((l) => l.groundClearanceM));
        expect(res.state.touchdownStatus).toBe("CONTACT_LIGHT");
      }
    }

    expect(sawContactLight).toBe(true);
    expect(clearanceAtContactLight).toBeLessThanOrEqual(CONTACT_PROBE_LENGTH_M + 0.05);
    expect(clearanceAtContactLight).toBeGreaterThan(CONTACT_PROBE_LENGTH_M - 0.25);

    const finalState = engine.getSnapshot();
    expect(finalState.touchdownStatus).toBe("LANDED_NOMINAL");
    expect(finalState.touchdownVerticalSpeedMps).not.toBeNull();
    expect(Math.abs(finalState.touchdownVerticalSpeedMps!)).toBeLessThanOrEqual(3.0);
    expect(finalState.touchdownTiltDeg).not.toBeNull();
    expect(finalState.touchdownTiltDeg!).toBeLessThan(12);
    expect(finalState.legs.filter((l) => l.footpadContact).length).toBeGreaterThanOrEqual(3);
    // Settled velocity should be nearly zero
    expect(Math.abs(finalState.verticalSpeedMps)).toBeLessThan(0.1);
  });

  it("classifies a 4.5 m/s vertical impact as LANDED_HARD", () => {
    const zGround = getSurfaceEnuZ(0, 0, true);
    const massLanding = computeLmMassProperties(200, 320, 220, true);
    const startCgZ = zGround - (FOOTPAD_Z_BODY_M - massLanding.cgBodyM[2]) + 1.5;

    const engine = new LmPhysicsEngine(
      {
        missionTimeSec: 720,
        getSec: 369_905,
        positionEnuM: [0, 0, startCgZ],
        velocityEnuMps: [0, 0, -4.2],
        attitude: eulerZYXToQuat(0, 0, Math.PI),
        angularVelocityBodyRadPerSec: ZERO_VEC3,
        dpsFuelKg: 200,
        dpsOxidizerKg: 320,
        rcsPropellantKg: 220,
        dpsIgnited: false,
        dpsThrottle: 0,
        radarAntennaPos: 2,
      },
      { radarNoise: false, boulderFieldAtLanding: true }
    );

    for (let i = 0; i < 200; i++) {
      engine.step(0.02, IDLE_ACTUATOR_COMMAND);
    }

    const finalState = engine.getSnapshot();
    expect(finalState.touchdownStatus).toBe("LANDED_HARD");
    expect(Math.abs(finalState.touchdownVerticalSpeedMps!)).toBeGreaterThan(3.0);
    expect(Math.abs(finalState.touchdownVerticalSpeedMps!)).toBeLessThanOrEqual(6.0);
  });

  it("classifies a hard high-speed impact (> 6 m/s) as CRASHED with honeycomb compression", () => {
    const zGround = getSurfaceEnuZ(0, 0, true);
    const engine = new LmPhysicsEngine(
      {
        missionTimeSec: 720,
        getSec: 369_905,
        positionEnuM: [0, 0, zGround + 8],
        velocityEnuMps: [0, 0, -10.5],
        attitude: IDENTITY_QUAT,
        angularVelocityBodyRadPerSec: ZERO_VEC3,
        dpsFuelKg: 200,
        dpsOxidizerKg: 320,
        rcsPropellantKg: 220,
        dpsIgnited: false,
        dpsThrottle: 0,
        radarAntennaPos: 2,
      },
      { radarNoise: false, boulderFieldAtLanding: true }
    );

    for (let i = 0; i < 60; i++) {
      engine.step(0.02, IDLE_ACTUATOR_COMMAND);
    }

    const finalState = engine.getSnapshot();
    expect(finalState.touchdownStatus).toBe("CRASHED");
    expect(finalState.contactLight).toBe(true);
    expect(Math.max(...finalState.legs.map((l) => l.strutCompressionM))).toBeGreaterThan(0.1);
  });

  it("tilts naturally when settling onto the sloped inner wall of West Crater", () => {
    // Inner west wall of West Crater (~55 m west of crater center [390, -15]) has steep slope (~20 deg)
    const wallX = 335;
    const wallY = -15;
    const zWall = getSurfaceEnuZ(wallX, wallY, false);

    const engine = new LmPhysicsEngine(
      {
        missionTimeSec: 700,
        getSec: 369_885,
        positionEnuM: [wallX, wallY, zWall + 4.8],
        velocityEnuMps: [0, 0, -0.8],
        attitude: eulerZYXToQuat(0, 0, Math.PI),
        angularVelocityBodyRadPerSec: ZERO_VEC3,
        dpsFuelKg: 200,
        dpsOxidizerKg: 320,
        rcsPropellantKg: 220,
        dpsIgnited: false,
        dpsThrottle: 0,
        radarAntennaPos: 2,
      },
      { radarNoise: false, boulderFieldAtLanding: false }
    );

    for (let i = 0; i < 200; i++) {
      engine.step(0.02, IDLE_ACTUATOR_COMMAND);
    }

    const finalState = engine.getSnapshot();
    expect(finalState.contactLight).toBe(true);
    // Vehicle must tilt substantially on the ~20+ deg West Crater wall
    const [roll, pitch] = finalState.eulerAnglesRad;
    const tiltRad = Math.hypot(roll, pitch);
    expect(tiltRad).toBeGreaterThan(0.12);
  });

  it("maintains C0 continuity of honeycomb strut spring force across yield, vNormal=0, and bottom-out", () => {
    const eps = 1e-6;
    const testVels = [-2.0, -0.05, 0, 0.05, 2.0];

    for (const v of testVels) {
      // Continuity across elastic -> plastic yield boundary (0.05 m)
      const fYieldLo = computeStrutSpringForceN(HONEYCOMB_YIELD_M - eps, v);
      const fYieldHi = computeStrutSpringForceN(HONEYCOMB_YIELD_M + eps, v);
      expect(Math.abs(fYieldHi - fYieldLo)).toBeLessThan(1.0);

      // Continuity across plastic -> bottom-out boundary (0.81 m)
      const fBotLo = computeStrutSpringForceN(MAX_STRUT_COMPRESSION_M - eps, v);
      const fBotHi = computeStrutSpringForceN(MAX_STRUT_COMPRESSION_M + eps, v);
      expect(Math.abs(fBotHi - fBotLo)).toBeLessThan(1.0);
    }

    // Continuity across vNormal = 0 at mid-stroke (0.35 m) and near bottom-out (0.80 m)
    for (const pen of [0.06, 0.35, 0.8]) {
      const fNeg = computeStrutSpringForceN(pen, -eps);
      const fPos = computeStrutSpringForceN(pen, eps);
      expect(Math.abs(fPos - fNeg)).toBeLessThan(1.0);
      // Active compression (v < 0) resists more strongly than rebound (v > 0)
      expect(computeStrutSpringForceN(pen, -1.0)).toBeGreaterThan(
        computeStrutSpringForceN(pen, 1.0)
      );
    }
  });

  it("classifies inverted Ascent Stage roof / hull impact immediately as CRASHED", () => {
    const zGround = getSurfaceEnuZ(0, 0, false);
    const invertedAttitude = eulerZYXToQuat(Math.PI, 0, 0); // upside-down (180 deg roll)

    // Direct evaluateLandingGearForces check: roof guard point [0, 0, +2.5] points downward when inverted
    const tracker = createInitialTouchdownTracker();
    const mass = computeLmMassProperties(200, 320, 220, true);
    const evalRes = evaluateLandingGearForces(
      [0, 0, zGround + 1.5],
      [0, 0, -0.5],
      invertedAttitude,
      ZERO_VEC3,
      mass.cgBodyM,
      false,
      tracker,
      false
    );
    expect(evalRes.anyHullContact).toBe(true);
    expect(evalRes.anyFootpadContact).toBe(false);

    // End-to-end physics engine check: dropping inverted LM gently onto its roof -> CRASHED
    const engine = new LmPhysicsEngine(
      {
        missionTimeSec: 720,
        getSec: 369_905,
        positionEnuM: [0, 0, zGround + 3.2],
        velocityEnuMps: [0, 0, -1.0],
        attitude: invertedAttitude,
        angularVelocityBodyRadPerSec: ZERO_VEC3,
        dpsFuelKg: 200,
        dpsOxidizerKg: 320,
        rcsPropellantKg: 220,
        dpsIgnited: false,
        dpsThrottle: 0,
        radarAntennaPos: 2,
      },
      { radarNoise: false, boulderFieldAtLanding: false }
    );

    for (let i = 0; i < 80; i++) {
      engine.step(0.02, IDLE_ACTUATOR_COMMAND);
    }

    const finalState = engine.getSnapshot();
    expect(finalState.touchdownStatus).toBe("CRASHED");
  });
});
