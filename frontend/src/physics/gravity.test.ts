import { describe, expect, it } from "vitest";
import { IDENTITY_QUAT, MOON_MU, MOON_RADIUS, ZERO_VEC3 } from "../contracts";
import {
  computeCoriolisAndCentrifugalEnu,
  computeJ2GravityEnu,
  computePointMassGravityEnu,
  computeSpecificOrbitalEnergy,
  getAltitudeAboveDatum,
  MOON_POLE_UNIT_ENU,
} from "./gravity";
import { IDLE_ACTUATOR_COMMAND, LmPhysicsEngine } from "./lmPhysics";
import {
  LM5_DPS_FUEL_INITIAL_KG,
  LM5_DPS_OXIDIZER_INITIAL_KG,
  LM5_RCS_PROP_INITIAL_KG,
} from "./massProperties";
import { vecDot, vecScale } from "./vecMath";

describe("gravity — spherical lunar gravity, J2 oblateness, rotating frame & orbit energy", () => {
  it("computes exact spherical lunar curvature and surface gravity at Tranquility Base", () => {
    const gSurface = computePointMassGravityEnu([0, 0, 0]);
    const expectedG = MOON_MU / (MOON_RADIUS * MOON_RADIUS);
    expect(gSurface[0]).toBeCloseTo(0, 12);
    expect(gSurface[1]).toBeCloseTo(0, 12);
    expect(gSurface[2]).toBeCloseTo(-expectedG, 8);
    expect(Math.abs(gSurface[2])).toBeCloseTo(1.6242, 3);

    // At PDI 480 km uprange East on the curved sphere at 15,240 m altitude:
    // ENU Z drops by ~66-68 km due to lunar curvature, while altitude above datum stays 15,240 m
    const theta = 480_000 / MOON_RADIUS;
    const r = MOON_RADIUS + 15_240;
    const posPdi: readonly [number, number, number] = [
      r * Math.sin(theta),
      0,
      r * Math.cos(theta) - MOON_RADIUS,
    ];
    expect(posPdi[2]).toBeLessThan(-50_000);
    expect(getAltitudeAboveDatum(posPdi)).toBeCloseTo(15_240, 6);
  });

  it("applies physically correct J2 oblateness signs at equator vs pole", () => {
    // Near Tranquility Base (equatorial latitude 0.67 deg N), J2 adds inward equatorial bulge pull
    const gJ2Eq = computeJ2GravityEnu([0, 0, 15_000]);
    expect(gJ2Eq[2]).toBeLessThan(0);

    // Along the Moon's North spin pole at radius R + 15,000, J2 reduces inward pull (positive outward)
    const polePos = vecScale(MOON_POLE_UNIT_ENU, MOON_RADIUS + 15_000);
    const polePosEnu: readonly [number, number, number] = [
      polePos[0],
      polePos[1],
      polePos[2] - MOON_RADIUS,
    ];
    const gJ2Pole = computeJ2GravityEnu(polePosEnu);
    expect(vecDot(gJ2Pole, MOON_POLE_UNIT_ENU)).toBeGreaterThan(0);
  });

  it("computes outward centrifugal acceleration and downward Eötvös Coriolis for westward motion", () => {
    // Stationary at equator -> outward centrifugal (+Z)
    const aStatic = computeCoriolisAndCentrifugalEnu([0, 0, 0], [0, 0, 0]);
    expect(aStatic[2]).toBeGreaterThan(0);

    // Moving West (-X) at 1,695 m/s -> Coriolis -2*(Omega x v) pushes downward (-Z)
    const aWest = computeCoriolisAndCentrifugalEnu([0, 0, 15_000], [-1695, 0, 0]);
    expect(aWest[2]).toBeLessThan(0);
  });

  it("conserves specific orbital energy to < 0.01% over 1,200 s in unpowered circular lunar orbit", () => {
    const orbitAltM = 25_000;
    const rOrbit = MOON_RADIUS + orbitAltM;
    const vCirc = Math.sqrt(MOON_MU / rOrbit);

    const engine = new LmPhysicsEngine(
      {
        missionTimeSec: 0,
        getSec: 369_185,
        positionEnuM: [0, 0, orbitAltM],
        velocityEnuMps: [-vCirc, 0, 0],
        attitude: IDENTITY_QUAT,
        angularVelocityBodyRadPerSec: ZERO_VEC3,
        dpsFuelKg: LM5_DPS_FUEL_INITIAL_KG,
        dpsOxidizerKg: LM5_DPS_OXIDIZER_INITIAL_KG,
        rcsPropellantKg: LM5_RCS_PROP_INITIAL_KG,
        dpsIgnited: false,
        dpsThrottle: 0,
        radarAntennaPos: 1,
      },
      {
        j2Gravity: false,
        coriolisAndCentrifugal: false,
        sloshDamping: false,
        cgShiftWithBurn: true,
        radarNoise: false,
        boulderFieldAtLanding: false,
      }
    );

    const s0 = engine.getSnapshot();
    const e0 = computeSpecificOrbitalEnergy(s0.positionEnuM, s0.velocityEnuMps, false);

    // Propagate 1,200 s (1/6 of a full lunar orbit!) at dt = 0.5 s (RK4 substeps internally)
    for (let i = 0; i < 2400; i++) {
      engine.step(0.5, IDLE_ACTUATOR_COMMAND);
    }

    const sEnd = engine.getSnapshot();
    const eEnd = computeSpecificOrbitalEnergy(sEnd.positionEnuM, sEnd.velocityEnuMps, false);
    const relDriftPct = (Math.abs(eEnd - e0) / Math.abs(e0)) * 100;

    expect(relDriftPct).toBeLessThan(0.01);
    // Circular orbit radius should also stay virtually constant around 25,000 m altitude
    expect(getAltitudeAboveDatum(sEnd.positionEnuM)).toBeCloseTo(orbitAltM, 0);
    // Free-fall IMU must emit zero PIPA pulses
    expect(sEnd.imu.pipaPulsesTotal).toEqual([0, 0, 0]);
  });

  it("conserves J2-perturbed orbital energy to < 0.01% over 1,000 s", () => {
    const orbitAltM = 20_000;
    const rOrbit = MOON_RADIUS + orbitAltM;
    const vCirc = Math.sqrt(MOON_MU / rOrbit);

    const engine = new LmPhysicsEngine(
      {
        missionTimeSec: 0,
        getSec: 369_185,
        positionEnuM: [0, 0, orbitAltM],
        velocityEnuMps: [-vCirc, 0, 0],
        attitude: IDENTITY_QUAT,
        angularVelocityBodyRadPerSec: ZERO_VEC3,
        dpsFuelKg: LM5_DPS_FUEL_INITIAL_KG,
        dpsOxidizerKg: LM5_DPS_OXIDIZER_INITIAL_KG,
        rcsPropellantKg: LM5_RCS_PROP_INITIAL_KG,
        dpsIgnited: false,
        dpsThrottle: 0,
        radarAntennaPos: 1,
      },
      {
        j2Gravity: true,
        coriolisAndCentrifugal: false,
        sloshDamping: false,
        radarNoise: false,
      }
    );

    const s0 = engine.getSnapshot();
    const e0 = computeSpecificOrbitalEnergy(s0.positionEnuM, s0.velocityEnuMps, true);

    for (let i = 0; i < 2000; i++) {
      engine.step(0.5, IDLE_ACTUATOR_COMMAND);
    }

    const sEnd = engine.getSnapshot();
    const eEnd = computeSpecificOrbitalEnergy(sEnd.positionEnuM, sEnd.velocityEnuMps, true);
    const relDriftPct = (Math.abs(eEnd - e0) / Math.abs(e0)) * 100;

    expect(relDriftPct).toBeLessThan(0.01);
  });
});
