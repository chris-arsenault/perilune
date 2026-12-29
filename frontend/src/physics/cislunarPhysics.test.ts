import { describe, expect, it } from "vitest";
import {
  CSM_SPEC,
  EARTH_RADIUS,
  LM_STACK_MASS_KG,
  LUNAR_SOI_RADIUS_M,
  MOON_RADIUS,
  SIVB_TLI_SPEC,
  STANDARD_G0,
  ZERO_VEC3,
  type CislunarScenarioPreset,
} from "../contracts";
import {
  buildCislunarAttitude,
  CislunarPhysicsEngine,
  computeCislunarGravityEci,
  computeCislunarMassProperties,
  computeLunarOrbitElements,
  IDLE_CISLUNAR_ACTUATOR_COMMAND,
  isOccultedByMoon,
  predictCislunarTrajectoryEci,
  type CislunarActuatorCommand,
} from "./cislunarPhysics";
import { getMoonStateEci } from "./ephemeris";
import { quatMul, vecAddScaled, vecDistance, vecNorm, vecNormalize, vecScale } from "./vecMath";
import { cislunarCheckpoint } from "../mission-control";
import { referenceMission } from "../mission-control/referenceMission";
import {
  targetLunarArrival,
  targetLunarOrbitInsertion,
  type TargetedManeuver,
} from "../mission-control/targeting";

function assertAllFiniteVec3(v: readonly [number, number, number]): void {
  expect(Number.isFinite(v[0])).toBe(true);
  expect(Number.isFinite(v[1])).toBe(true);
  expect(Number.isFinite(v[2])).toBe(true);
}

describe("Apollo 11 Cislunar 3-Body 6-DOF Physics Engine", () => {
  it("coasts to the same place with 10 s steps as with 1 s steps", () => {
    const coarse = new CislunarPhysicsEngine(cislunarCheckpoint("TRANSLUNAR_COAST"));
    const fine = new CislunarPhysicsEngine(cislunarCheckpoint("TRANSLUNAR_COAST"));
    const hours = 36;
    for (let i = 0; i < hours * 360; i++) coarse.stepCoast(10);
    for (let i = 0; i < hours * 3_600; i++) fine.stepCoast(1);

    expect(
      vecDistance(
        coarse.getSnapshot(false).state.positionEnuM,
        fine.getSnapshot(false).state.positionEnuM
      )
    ).toBeLessThan(5);

    // The gravity floor keeps the Moon's centre finite.
    assertAllFiniteVec3(
      computeCislunarGravityEci(getMoonStateEci(0).positionEciM, 0, { j2Gravity: true })
    );
  });

  it("detects far-side Earth-Moon line-of-sight occultation accurately", () => {
    const moon = getMoonStateEci(0);
    const radialUnit = vecScale(moon.positionEciM, 1 / vecNorm(moon.positionEciM));
    const moonDistM = vecNorm(moon.positionEciM);
    const tangentUnit = vecNormalize([-radialUnit[1], radialUnit[0], 0]);

    // 115 km above far side (directly behind Moon as seen from Earth) -> LOS true
    const farSidePos = vecScale(radialUnit, moonDistM + MOON_RADIUS + 115_000);
    expect(isOccultedByMoon(farSidePos, moon.positionEciM)).toBe(true);

    // 115 km above near side (Earth-facing side) -> LOS false
    const nearSidePos = vecScale(radialUnit, moonDistM - MOON_RADIUS - 115_000);
    expect(isOccultedByMoon(nearSidePos, moon.positionEciM)).toBe(false);

    // 115 km above lunar limb (perpendicular to Earth-Moon axis) -> LOS false
    const limbPos = vecAddScaled(moon.positionEciM, tangentUnit, MOON_RADIUS + 115_000);
    expect(isOccultedByMoon(limbPos, moon.positionEciM)).toBe(false);

    // Low Earth Orbit spacecraft -> LOS false
    expect(isOccultedByMoon([EARTH_RADIUS + 185_200, 0, 0], moon.positionEciM)).toBe(false);
  });

  it("flies full open-loop TLI -> TD&E separation -> 3-body coast -> far-side perilune -> SPS LOI-1 capture into closed lunar orbit", () => {
    const plan = referenceMission();
    const engine = new CislunarPhysicsEngine(cislunarCheckpoint("TLI_FULL"));
    const initSnap = engine.getSnapshot();
    expect(initSnap.cislunar.stackConfig).toBe("SIVB_STACK");
    expect(initSnap.cislunar.dominantBody).toBe("EARTH");
    expect(initSnap.state.missionTimeSec).toBeCloseTo(plan.tli.tIgnSec - 10, 6);
    expect(initSnap.cislunar.earthAltitudeM).toBeGreaterThan(175_000);
    expect(initSnap.cislunar.earthAltitudeM).toBeLessThan(195_000);

    // 1. Pre-TLI 10 s coast to ignition
    const dtTick = 0.025;
    for (let i = 0; i < Math.round(10 / dtTick); i++) {
      engine.step(dtTick, IDLE_CISLUNAR_ACTUATOR_COMMAND);
    }

    // 2. Finite-burn open-loop S-IVB J-2 prograde TLI burn
    const preBurnMassKg = engine.getSnapshot(false).state.mass.totalMassKg;
    let totalPipaZ = 0;
    const tliSteps = Math.round(plan.tli.burnSec / dtTick);
    for (let i = 0; i < tliSteps; i++) {
      const cur = engine.getSnapshot(false);
      // Align +Z thrust axis along instantaneous prograde ECI velocity
      engine.setAttitude(buildCislunarAttitude(cur.state.velocityEnuMps));
      const res = engine.step(dtTick, {
        engineId: "J2_TLI",
        ignited: true,
        gimbalPitchRad: 0,
        gimbalYawRad: 0,
        rcsTorqueCmdBodyNm: ZERO_VEC3,
        rcsTranslationCmdBodyN: ZERO_VEC3,
      });
      totalPipaZ += res.pipaDeltaPulses[2];
    }

    const postTli = engine.getSnapshot(false);
    const tliDvMps =
      SIVB_TLI_SPEC.ispVacSec *
      STANDARD_G0 *
      Math.log(preBurnMassKg / postTli.state.mass.totalMassKg);
    expect(tliDvMps).toBeGreaterThan(3_130);
    expect(tliDvMps).toBeLessThan(3_180);
    expect(postTli.cislunar.s4bPropellantKg).toBeGreaterThan(50);
    expect(postTli.cislunar.s4bPropellantKg).toBeLessThan(1_500);
    expect(totalPipaZ).toBeGreaterThan(50_000); // ~3,158 / 0.0585 ≈ 54,000 PIPA pulses

    // 3. TD&E separation: CSM separates from S-IVB -> docks with LM -> S-IVB drifts away
    const massBeforeSep = postTli.state.mass.totalMassKg;
    const sepSnap = engine.step(0.025, {
      ...IDLE_CISLUNAR_ACTUATOR_COMMAND,
      separateLv: true,
    });
    expect(sepSnap.cislunar.stackConfig).toBe("CSM_FREE_TDE");
    expect(sepSnap.cislunar.slaPanelsDeployed).toBe(true);
    expect(sepSnap.cislunar.lmDocked).toBe(false);
    expect(sepSnap.companionBodies.map((c) => c.id)).toContain("s4b-spent");
    expect(sepSnap.companionBodies.map((c) => c.id)).toContain("lm-eagle-stowed");
    expect(sepSnap.state.mass.totalMassKg).toBeCloseTo(
      CSM_SPEC.dryMassKg + CSM_SPEC.spsPropellantLoadedKg,
      0
    );

    // Off the adapter, about face, and back onto the drogue
    const push = (speedMps: number, seconds: number): void => {
      const { totalMassKg } = engine.getSnapshot(false).state.mass;
      const thrustN = 1_000;
      for (let t = 0; t < (speedMps * totalMassKg) / thrustN; t += 0.025) {
        engine.step(0.025, {
          ...IDLE_CISLUNAR_ACTUATOR_COMMAND,
          rcsTranslationCmdBodyN: [0, 0, thrustN],
        });
      }
      for (let t = 0; t < seconds && !engine.getSnapshot(false).cislunar.lmDocked; t += 0.025) {
        engine.step(0.025, IDLE_CISLUNAR_ACTUATOR_COMMAND);
      }
    };
    push(0.4, 10);
    expect(engine.getSnapshot(false).cislunar.dockingRangeM).toBeGreaterThan(5);
    engine.setAttitude(quatMul(engine.getSnapshot(false).state.attitude, [0, 0, 1, 0]));
    push(0.6, 200);
    const latched = engine.getSnapshot(false).cislunar;
    expect(latched.lmDocked).toBe(true);
    expect(latched.stackConfig).toBe("CSM_FREE_TDE"); // Eagle is still held in the adapter
    expect(latched.dockingContact).toMatchObject({ captured: true });

    const dockSnap = engine.step(0.025, { ...IDLE_CISLUNAR_ACTUATOR_COMMAND, extractLm: true });
    expect(dockSnap.cislunar.stackConfig).toBe("CSM_LM_DOCKED");
    expect(dockSnap.cislunar.lmDocked).toBe(true);
    expect(dockSnap.companionBodies.map((c) => c.id)).toEqual(["s4b-spent"]);
    expect(dockSnap.state.mass.totalMassKg).toBeLessThan(massBeforeSep - 14_000);
    const rcsUsedKg = postTli.cislunar.smRcsPropellantKg - dockSnap.cislunar.smRcsPropellantKg;
    expect(dockSnap.state.mass.totalMassKg).toBeCloseTo(
      CSM_SPEC.dryMassKg + CSM_SPEC.spsPropellantLoadedKg + LM_STACK_MASS_KG - rcsUsedKg,
      0
    );

    const s4bDistStart = vecDistance(
      dockSnap.state.positionEnuM,
      dockSnap.companionBodies[0].positionM
    );
    const afterDriftSnap = engine.stepCoast(120.0);
    const s4bDistLater = vecDistance(
      afterDriftSnap.state.positionEnuM,
      afterDriftSnap.companionBodies[0].positionM
    );
    expect(s4bDistLater).toBeGreaterThan(s4bDistStart + 15); // Springs alone, 0.25 m/s

    // 4. A midcourse correction and LOI-1, each targeted from the tracked state
    const track = () => {
      const { state } = engine.getSnapshot(false);
      return {
        tSec: state.missionTimeSec,
        posEciM: state.positionEnuM,
        velEciMps: state.velocityEnuMps,
      };
    };
    const massKg = () => engine.getSnapshot(false).state.mass.totalMassKg;
    const coastUntil = (tSec: number) => {
      while (track().tSec < tSec - 1e-6) engine.stepCoast(Math.min(10, tSec - track().tSec));
    };
    const fly = (burn: TargetedManeuver) => {
      coastUntil(burn.tIgnSec);
      const steps = Math.ceil(burn.burnSec / dtTick);
      for (let k = 0; k < steps; k++) {
        // Hold the burn attitude; there is no autopilot here.
        engine.setAttitude(buildCislunarAttitude(burn.directionEci));
        engine.step(burn.burnSec / steps, {
          engineId: "SPS",
          ignited: true,
          gimbalPitchRad: 0,
          gimbalYawRad: 0,
          rcsTorqueCmdBodyNm: ZERO_VEC3,
          rcsTranslationCmdBodyN: ZERO_VEC3,
        });
      }
      engine.step(dtTick, IDLE_CISLUNAR_ACTUATOR_COMMAND);
    };

    const mcc2 = targetLunarArrival(track(), plan.mcc2.tIgnSec, massKg());
    expect(mcc2?.onTarget).toBe(true);
    fly(mcc2!);

    const loi1 = targetLunarOrbitInsertion(track(), massKg());
    expect(loi1?.onTarget).toBe(true);

    // The onboard predictor agrees with Mission Control about the arrival.
    coastUntil(60 * 3_600);
    const pred = engine.predictTrajectory(80);
    expect(pred.entersLunarSoi).toBe(true);
    expect(pred.lunarPeriluneAltM!).toBeGreaterThan(95_000);
    expect(pred.lunarPeriluneAltM!).toBeLessThan(130_000);
    expect(engine.getSnapshot(false).cislunar.ptcRollActive).toBe(true);

    coastUntil(loi1!.tIgnSec);
    expect(engine.getSnapshot(false).cislunar.losBehindMoon).toBe(true);
    fly(loi1!);

    const orbitNow = () => {
      const t = track();
      return computeLunarOrbitElements(t.posEciM, t.velEciMps, t.tSec);
    };
    expect(orbitNow().isClosedOrbit).toBe(true);
    expect(orbitNow().isRetrograde).toBe(true);
    expect(orbitNow().periluneAltM).toBeGreaterThan(95_000);
    expect(orbitNow().apoluneAltM).toBeLessThan(330_000);

    coastUntil(track().tSec + 3_600);
    expect(orbitNow().isClosedOrbit).toBe(true);
    expect(orbitNow().periluneAltM).toBeGreaterThan(80_000);
  });

  it("initializes all 5 cislunar presets cleanly with expected stack config, dominant body, and finite telemetry", () => {
    const expected: Record<
      CislunarScenarioPreset,
      {
        stackConfig: "SIVB_STACK" | "CSM_FREE_TDE" | "CSM_LM_DOCKED";
        dominantBody: "EARTH" | "MOON";
        lmDocked: boolean;
        slaDeployed: boolean;
      }
    > = {
      TLI_FULL: {
        stackConfig: "SIVB_STACK",
        dominantBody: "EARTH",
        lmDocked: false,
        slaDeployed: false,
      },
      TLI_BURN: {
        stackConfig: "SIVB_STACK",
        dominantBody: "EARTH",
        lmDocked: false,
        slaDeployed: false,
      },
      TDE_DOCKING: {
        stackConfig: "CSM_FREE_TDE",
        dominantBody: "EARTH",
        lmDocked: false,
        slaDeployed: true,
      },
      TRANSLUNAR_COAST: {
        stackConfig: "CSM_LM_DOCKED",
        dominantBody: "EARTH",
        lmDocked: true,
        slaDeployed: true,
      },
      LOI_BURN: {
        stackConfig: "CSM_LM_DOCKED",
        dominantBody: "MOON",
        lmDocked: true,
        slaDeployed: true,
      },
    };

    for (const [preset, spec] of Object.entries(expected) as [
      CislunarScenarioPreset,
      (typeof expected)[CislunarScenarioPreset],
    ][]) {
      const engine = new CislunarPhysicsEngine(cislunarCheckpoint(preset));
      const snap = engine.getSnapshot();
      expect(snap.cislunar.stackConfig).toBe(spec.stackConfig);
      expect(snap.cislunar.dominantBody).toBe(spec.dominantBody);
      expect(snap.cislunar.lmDocked).toBe(spec.lmDocked);
      expect(snap.cislunar.slaPanelsDeployed).toBe(spec.slaDeployed);
      expect(snap.state.rcsJets).toHaveLength(16);
      assertAllFiniteVec3(snap.state.positionEnuM);
      assertAllFiniteVec3(snap.state.velocityEnuMps);
      assertAllFiniteVec3(snap.cislunar.moonPositionEciM);
      assertAllFiniteVec3(snap.cislunar.moonVelocityEciMps);
      expect(Number.isFinite(snap.cislunar.earthDistanceM)).toBe(true);
      expect(Number.isFinite(snap.cislunar.moonDistanceM)).toBe(true);

      const pred = engine.predictTrajectory(72);
      expect(pred.pointsEciM).toHaveLength(72);
      for (const pt of pred.pointsEciM) {
        assertAllFiniteVec3(pt);
      }

      if (preset === "LOI_BURN") {
        expect(snap.cislunar.moonDistanceM).toBeLessThan(LUNAR_SOI_RADIUS_M);
        expect(snap.cislunar.lunarPeriluneAltM).not.toBeNull();
        expect(snap.cislunar.lunarPeriluneAltM!).toBeGreaterThan(95_000);
        expect(snap.cislunar.lunarPeriluneAltM!).toBeLessThan(160_000);
        expect(snap.cislunar.timeToPeriluneSec).not.toBeNull();
        expect(snap.cislunar.timeToPeriluneSec!).toBeGreaterThan(400);
        expect(snap.cislunar.timeToPeriluneSec!).toBeLessThan(800);
      }
    }
  });

  it("models 16-jet SM RCS torque/translation authority, propellant consumption, and dynamic CG/inertia shifts", () => {
    const mSivbFull = computeCislunarMassProperties(
      "SIVB_STACK",
      SIVB_TLI_SPEC.initialPropellantKg,
      CSM_SPEC.spsPropellantLoadedKg,
      CSM_SPEC.smRcsPropellantInitialKg
    );
    const mSivbBurned = computeCislunarMassProperties(
      "SIVB_STACK",
      1_000,
      CSM_SPEC.spsPropellantLoadedKg,
      CSM_SPEC.smRcsPropellantInitialKg
    );
    const mCsmFree = computeCislunarMassProperties(
      "CSM_FREE_TDE",
      0,
      CSM_SPEC.spsPropellantLoadedKg,
      CSM_SPEC.smRcsPropellantInitialKg
    );
    const mDocked = computeCislunarMassProperties(
      "CSM_LM_DOCKED",
      0,
      CSM_SPEC.spsPropellantLoadedKg,
      CSM_SPEC.smRcsPropellantInitialKg
    );

    // CG shifts forward along +Z as S-IVB burns propellant and shifts forward when LM docks to nose
    expect(mSivbBurned.cgBodyM[2]).toBeGreaterThan(mSivbFull.cgBodyM[2]);
    expect(mDocked.cgBodyM[2]).toBeGreaterThan(mCsmFree.cgBodyM[2]);
    expect(mDocked.totalMassKg - mCsmFree.totalMassKg).toBeCloseTo(LM_STACK_MASS_KG, 6);

    // Verify 16-jet SM RCS fires, imparts angular & linear velocity, and consumes SM RCS propellant
    const engine = new CislunarPhysicsEngine(cislunarCheckpoint("TDE_DOCKING"));
    const rcsBefore = engine.getSnapshot(false).cislunar.smRcsPropellantKg;
    const cmd: CislunarActuatorCommand = {
      engineId: "NONE",
      ignited: false,
      gimbalPitchRad: 0,
      gimbalYawRad: 0,
      rcsTorqueCmdBodyNm: [400, 600, 300],
      rcsTranslationCmdBodyN: [0, 0, 800],
    };
    let lastSnap = engine.getSnapshot(false);
    for (let i = 0; i < 40; i++) {
      lastSnap = engine.step(0.025, cmd);
    }

    const firingJets = lastSnap.state.rcsJets.filter((j) => j.firing);
    expect(firingJets.length).toBeGreaterThan(0);
    expect(lastSnap.cislunar.smRcsPropellantKg).toBeLessThan(rcsBefore);
    expect(vecNorm(lastSnap.state.angularVelocityBodyRadPerSec)).toBeGreaterThan(0.001);
  });

  it("guards step() and stepCoast() safely against NaN, Infinity, and non-positive dt inputs", () => {
    const engine = new CislunarPhysicsEngine(cislunarCheckpoint("TRANSLUNAR_COAST"));
    const before = engine.getSnapshot(false);

    const badDtValues = [Number.NaN, Number.POSITIVE_INFINITY, Number.NEGATIVE_INFINITY, 0, -5];
    for (const dt of badDtValues) {
      const s1 = engine.step(dt, IDLE_CISLUNAR_ACTUATOR_COMMAND);
      expect(s1.state.missionTimeSec).toBe(before.state.missionTimeSec);
      const s2 = engine.stepCoast(dt);
      expect(s2.state.missionTimeSec).toBe(before.state.missionTimeSec);
    }

    // Non-finite actuator command values must be sanitized cleanly
    const afterBadCmd = engine.step(0.025, {
      engineId: "SPS",
      ignited: true,
      throttleCmd: Number.NaN,
      gimbalPitchRad: Number.POSITIVE_INFINITY,
      gimbalYawRad: Number.NEGATIVE_INFINITY,
      rcsTorqueCmdBodyNm: [Number.NaN, Number.POSITIVE_INFINITY, Number.NEGATIVE_INFINITY],
      rcsTranslationCmdBodyN: [Number.POSITIVE_INFINITY, Number.NaN, Number.NaN],
      vgoMps: Number.NaN,
    });

    assertAllFiniteVec3(afterBadCmd.state.positionEnuM);
    assertAllFiniteVec3(afterBadCmd.state.velocityEnuMps);
    assertAllFiniteVec3(afterBadCmd.state.angularVelocityBodyRadPerSec);
    const q = afterBadCmd.state.attitude;
    expect(Math.hypot(q[0], q[1], q[2], q[3])).toBeCloseTo(1, 10);
    expect(Number.isFinite(afterBadCmd.cislunar.spsPropellantKg)).toBe(true);
    expect(Number.isFinite(afterBadCmd.cislunar.vgoMps)).toBe(true);

    // Non-finite PTC roll rate in stepCoast
    engine.step(0.025, IDLE_CISLUNAR_ACTUATOR_COMMAND);
    const afterBadCoast = engine.stepCoast(10.0, {
      ptcRollActive: true,
      ptcRollRateRadPerSec: Number.NaN,
    });
    assertAllFiniteVec3(afterBadCoast.state.positionEnuM);
    const q2 = afterBadCoast.state.attitude;
    expect(Math.hypot(q2[0], q2[1], q2[2], q2[3])).toBeCloseTo(1, 10);
  });

  it("will not coast with the engine burning, and leaves it burning", () => {
    const engine = new CislunarPhysicsEngine(cislunarCheckpoint("TRANSLUNAR_COAST"));
    engine.step(0.025, { ...IDLE_CISLUNAR_ACTUATOR_COMMAND, engineId: "SPS", ignited: true });
    expect(() => engine.stepCoast(2)).toThrow(/SPS is burning/);
    expect(engine.getSnapshot(false).cislunar.engineIgnited).toBe(true);
    engine.step(0.025, IDLE_CISLUNAR_ACTUATOR_COMMAND);
    expect(() => engine.stepCoast(2)).not.toThrow();
  });

  it("predicts Earth parking orbit arc cleanly when called pre-TLI", () => {
    const engine = new CislunarPhysicsEngine(cislunarCheckpoint("TLI_FULL"));
    const snap = engine.getSnapshot(false);
    const pred = predictCislunarTrajectoryEci(
      snap.state.positionEnuM,
      snap.state.velocityEnuMps,
      snap.state.missionTimeSec,
      { j2Gravity: true },
      { sampleCount: 64 }
    );
    expect(pred.pointsEciM).toHaveLength(64);
    expect(pred.entersLunarSoi).toBe(false);
    expect(pred.lunarPeriluneAltM).toBeNull();
    expect(pred.timeToPeriluneSec).toBeNull();
    for (const pt of pred.pointsEciM) {
      const altM = vecNorm(pt) - EARTH_RADIUS;
      expect(altM).toBeGreaterThan(150_000);
      expect(altM).toBeLessThan(220_000);
    }
  });

  it("sanitizes NaN/Infinity inputs on exported pure helpers and engine reset/attitude methods", () => {
    expect(computeCislunarGravityEci([Number.NaN, 0, 0], 0, { j2Gravity: true })).toEqual(
      ZERO_VEC3
    );
    expect(
      computeCislunarGravityEci([0, Number.POSITIVE_INFINITY, 0], 0, { j2Gravity: false })
    ).toEqual(ZERO_VEC3);

    expect(isOccultedByMoon([Number.NaN, 0, 0], getMoonStateEci(0).positionEciM)).toBe(false);
    expect(isOccultedByMoon(getMoonStateEci(0).positionEciM, [Number.NaN, 0, 0])).toBe(false);

    const safeMass = computeCislunarMassProperties(
      "CSM_LM_DOCKED",
      Number.NaN,
      Number.POSITIVE_INFINITY,
      Number.NEGATIVE_INFINITY
    );
    expect(Number.isFinite(safeMass.totalMassKg)).toBe(true);
    assertAllFiniteVec3(safeMass.cgBodyM);
    assertAllFiniteVec3(safeMass.inertiaDiagKgM2);

    // predictCislunarTrajectoryEci must never throw on NaN sampleCount or non-finite inputs
    const badPred = predictCislunarTrajectoryEci(
      [Number.NaN, 1e7, 0],
      [0, Number.POSITIVE_INFINITY, 0],
      Number.NaN,
      { j2Gravity: true },
      { sampleCount: Number.NaN, maxHorizonSec: Number.POSITIVE_INFINITY }
    );
    expect(badPred.pointsEciM).toHaveLength(80);
    expect(badPred.lunarPeriluneAltM).toBeNull();
    expect(badPred.timeToPeriluneSec).toBeNull();
    for (const pt of badPred.pointsEciM) {
      assertAllFiniteVec3(pt);
    }

    // Valid position with NaN sampleCount still falls back cleanly to 80 samples
    const engine = new CislunarPhysicsEngine(cislunarCheckpoint("TRANSLUNAR_COAST"));
    const snap = engine.getSnapshot(false);
    const fallbackPred = predictCislunarTrajectoryEci(
      snap.state.positionEnuM,
      snap.state.velocityEnuMps,
      snap.state.missionTimeSec,
      { j2Gravity: true },
      { sampleCount: Number.NaN }
    );
    expect(fallbackPred.pointsEciM).toHaveLength(80);

    // Non-finite quaternion in setAttitude & resetFromInitialCondition falls back to unit identity
    engine.setAttitude([Number.NaN, 0, 0, 1], [Number.POSITIVE_INFINITY, 0, 0]);
    const qAfterSet = engine.getSnapshot(false).state.attitude;
    expect(qAfterSet).toEqual([1, 0, 0, 0]);
    expect(engine.getSnapshot(false).state.angularVelocityBodyRadPerSec).toEqual(ZERO_VEC3);
  });

  it("enforces zero reactionless SM RCS thrust in deadband, TVC gimbal torque sign, and clean stepCoast -> step handoff", () => {
    // 1. Sub-threshold RCS command must apply zero torque/force and zero propellant burn
    const rcsEngine = new CislunarPhysicsEngine(cislunarCheckpoint("TDE_DOCKING"));
    const beforeSub = rcsEngine.getSnapshot(false);
    const subCmd: CislunarActuatorCommand = {
      engineId: "NONE",
      ignited: false,
      gimbalPitchRad: 0,
      gimbalYawRad: 0,
      rcsTorqueCmdBodyNm: [10, -12, 8], // all <= 15 N*m deadband
      rcsTranslationCmdBodyN: [15, -20, 10], // all <= 25 N deadband
    };
    const afterSub = rcsEngine.step(0.5, subCmd);
    expect(afterSub.cislunar.smRcsPropellantKg).toBe(beforeSub.cislunar.smRcsPropellantKg);
    expect(afterSub.state.rcsJets.some((j) => j.firing)).toBe(false);
    expect(vecNorm(afterSub.state.angularVelocityBodyRadPerSec)).toBe(0);

    // 2. TVC gimbal sign convention: +gimbalPitchRad -> +Y pitch rate, +gimbalYawRad -> +X yaw rate
    const tvcPitchEngine = new CislunarPhysicsEngine(cislunarCheckpoint("LOI_BURN"));
    const pitchSnap = tvcPitchEngine.step(0.1, {
      engineId: "SPS",
      ignited: true,
      gimbalPitchRad: 0.04,
      gimbalYawRad: 0,
      rcsTorqueCmdBodyNm: ZERO_VEC3,
      rcsTranslationCmdBodyN: ZERO_VEC3,
    });
    expect(pitchSnap.state.angularVelocityBodyRadPerSec[1]).toBeGreaterThan(0);

    const tvcYawEngine = new CislunarPhysicsEngine(cislunarCheckpoint("LOI_BURN"));
    const yawSnap = tvcYawEngine.step(0.1, {
      engineId: "SPS",
      ignited: true,
      gimbalPitchRad: 0,
      gimbalYawRad: 0.04,
      rcsTorqueCmdBodyNm: ZERO_VEC3,
      rcsTranslationCmdBodyN: ZERO_VEC3,
    });
    expect(yawSnap.state.angularVelocityBodyRadPerSec[0]).toBeGreaterThan(0);

    // 3. stepCoast() -> step() handoff produces zero spurious PIPA velocity spike
    const handoffEngine = new CislunarPhysicsEngine(cislunarCheckpoint("TRANSLUNAR_COAST"));
    handoffEngine.stepCoast(10.0);
    handoffEngine.stepCoast(10.0);
    const handoffRes = handoffEngine.step(0.025, IDLE_CISLUNAR_ACTUATOR_COMMAND);
    expect(handoffRes.pipaDeltaPulses).toEqual([0, 0, 0]);
    expect(handoffRes.cislunar.coastIntegratorActive).toBe(false);
  });
});
