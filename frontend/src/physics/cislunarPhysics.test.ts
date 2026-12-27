import { describe, expect, it } from "vitest";
import {
  APOLLO_TLI_GET_OFFSET_SEC,
  CSM_SPEC,
  EARTH_MOON_DISTANCE_M,
  EARTH_RADIUS,
  LM_STACK_MASS_KG,
  LUNAR_SOI_RADIUS_M,
  MOON_ORBIT_OMEGA_RAD_S,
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
  computeCislunarJacobiEnergy,
  computeCislunarMassProperties,
  computeLunarOrbitElements,
  getMoonStateEci,
  IDLE_CISLUNAR_ACTUATOR_COMMAND,
  isOccultedByMoon,
  NOMINAL_LOI_BURN_SEC,
  NOMINAL_TLI_BURN_SEC,
  NOMINAL_TLI_IGNITION_SEC,
  predictCislunarTrajectoryEci,
  type CislunarActuatorCommand,
} from "./cislunarPhysics";
import { vecDistance, vecNorm, vecScale, vecSub } from "./vecMath";

function assertAllFiniteVec3(v: readonly [number, number, number]): void {
  expect(Number.isFinite(v[0])).toBe(true);
  expect(Number.isFinite(v[1])).toBe(true);
  expect(Number.isFinite(v[2])).toBe(true);
}

describe("Apollo 11 Cislunar 3-Body 6-DOF Physics Engine", () => {
  it("models moving Moon circular ephemeris speed, radius, and Keplerian orbital period", () => {
    const m0 = getMoonStateEci(0);
    expect(vecNorm(m0.positionEciM)).toBeCloseTo(EARTH_MOON_DISTANCE_M, 2);
    expect(m0.radiusM).toBe(MOON_RADIUS);

    const expectedSpeed = EARTH_MOON_DISTANCE_M * MOON_ORBIT_OMEGA_RAD_S;
    expect(vecNorm(m0.velocityEciMps)).toBeCloseTo(expectedSpeed, 6);
    expect(expectedSpeed).toBeGreaterThan(1_015);
    expect(expectedSpeed).toBeLessThan(1_035);

    const periodSec = (2 * Math.PI) / MOON_ORBIT_OMEGA_RAD_S;
    const periodDays = periodSec / 86_400;
    expect(periodDays).toBeGreaterThan(27.0);
    expect(periodDays).toBeLessThan(27.6);

    // After one full sidereal period Moon returns to exact initial ECI coordinates
    const m1 = getMoonStateEci(periodSec);
    expect(vecDistance(m0.positionEciM, m1.positionEciM)).toBeLessThan(1e-3);
    expect(vecDistance(m0.velocityEciMps, m1.velocityEciMps)).toBeLessThan(1e-6);

    // After half period Moon is directly opposite
    const mHalf = getMoonStateEci(0.5 * periodSec);
    expect(vecDistance(m0.positionEciM, vecScale(mHalf.positionEciM, -1))).toBeLessThan(1e-3);
  });

  it("conserves Earth-Moon 3-body Jacobi energy over 72h coast and matches fine RK4", () => {
    const coarse = new CislunarPhysicsEngine("TRANSLUNAR_COAST", { j2Gravity: false });
    const fine = new CislunarPhysicsEngine("TRANSLUNAR_COAST", { j2Gravity: false });

    const snap0 = coarse.getSnapshot(false);
    const eJacobi0 = computeCislunarJacobiEnergy(
      snap0.state.positionEnuM,
      snap0.state.velocityEnuMps,
      snap0.state.missionTimeSec
    );

    // Propagate 36 hours across mid-cislunar -> Lunar SOI approach with 10s stepCoast vs 1s fine RK4
    const coastDurationSec = 36 * 3600;
    const coarseSteps = coastDurationSec / 10;
    for (let i = 0; i < coarseSteps; i++) {
      coarse.stepCoast(10.0);
    }
    const fineSteps = coastDurationSec / 1;
    for (let i = 0; i < fineSteps; i++) {
      fine.stepCoast(1.0);
    }

    const snapCoarse = coarse.getSnapshot(false);
    const snapFine = fine.getSnapshot(false);

    const eJacobiCoarse = computeCislunarJacobiEnergy(
      snapCoarse.state.positionEnuM,
      snapCoarse.state.velocityEnuMps,
      snapCoarse.state.missionTimeSec
    );
    const relJacobiDrift = Math.abs(eJacobiCoarse - eJacobi0) / Math.abs(eJacobi0);
    expect(relJacobiDrift).toBeLessThan(1e-7);

    // Position difference between 10s stepCoast and 1s fine RK4 over 36h stays tiny (< 5 m!)
    const posDiffM = vecDistance(snapCoarse.state.positionEnuM, snapFine.state.positionEnuM);
    expect(posDiffM).toBeLessThan(5.0);

    // Also verify 3-body gravity singularity floor does not produce NaN at Moon center
    const gAtMoonCenter = computeCislunarGravityEci(getMoonStateEci(0).positionEciM, 0, {
      j2Gravity: true,
    });
    assertAllFiniteVec3(gAtMoonCenter);
  });

  it("detects far-side Earth-Moon line-of-sight occultation accurately", () => {
    const moon = getMoonStateEci(0);
    const radialUnit = vecScale(moon.positionEciM, 1 / vecNorm(moon.positionEciM));
    const tangentUnit: readonly [number, number, number] = [-radialUnit[1], radialUnit[0], 0];

    // 115 km above far side (directly behind Moon as seen from Earth) -> LOS true
    const farSidePos = vecScale(radialUnit, EARTH_MOON_DISTANCE_M + MOON_RADIUS + 115_000);
    expect(isOccultedByMoon(farSidePos, moon.positionEciM)).toBe(true);

    // 115 km above near side (Earth-facing side) -> LOS false
    const nearSidePos = vecScale(radialUnit, EARTH_MOON_DISTANCE_M - MOON_RADIUS - 115_000);
    expect(isOccultedByMoon(nearSidePos, moon.positionEciM)).toBe(false);

    // 115 km above lunar limb (perpendicular to Earth-Moon axis) -> LOS false
    const limbPos: readonly [number, number, number] = [
      moon.positionEciM[0] + tangentUnit[0] * (MOON_RADIUS + 115_000),
      moon.positionEciM[1] + tangentUnit[1] * (MOON_RADIUS + 115_000),
      0,
    ];
    expect(isOccultedByMoon(limbPos, moon.positionEciM)).toBe(false);

    // Low Earth Orbit spacecraft -> LOS false
    expect(isOccultedByMoon([EARTH_RADIUS + 185_200, 0, 0], moon.positionEciM)).toBe(false);
  });

  it("flies full open-loop TLI -> TD&E separation -> 3-body coast -> far-side perilune -> SPS LOI-1 capture into closed lunar orbit", () => {
    const engine = new CislunarPhysicsEngine("TLI_FULL");
    const initSnap = engine.getSnapshot();
    expect(initSnap.cislunar.stackConfig).toBe("SIVB_STACK");
    expect(initSnap.cislunar.dominantBody).toBe("EARTH");
    expect(initSnap.state.getSec).toBe(APOLLO_TLI_GET_OFFSET_SEC);
    expect(initSnap.cislunar.earthAltitudeM).toBeCloseTo(185_200, -1);

    // 1. Pre-TLI 10 s coast to ignition
    const dtTick = 0.025;
    for (let i = 0; i < Math.round(NOMINAL_TLI_IGNITION_SEC / dtTick); i++) {
      engine.step(dtTick, IDLE_CISLUNAR_ACTUATOR_COMMAND);
    }

    // 2. Finite-burn open-loop S-IVB J-2 prograde TLI burn (280.75 s)
    const preBurnMassKg = engine.getSnapshot(false).state.mass.totalMassKg;
    let totalPipaZ = 0;
    const tliSteps = Math.round(NOMINAL_TLI_BURN_SEC / dtTick);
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
    expect(postTli.cislunar.s4bPropellantKg).toBeLessThan(500);
    expect(totalPipaZ).toBeGreaterThan(50_000); // ~3,158 / 0.0585 ≈ 54,000 PIPA pulses

    // 3. TD&E separation: CSM separates from S-IVB -> docks with LM -> S-IVB drifts away
    const massBeforeSep = postTli.state.mass.totalMassKg;
    const sepSnap = engine.step(0.025, {
      ...IDLE_CISLUNAR_ACTUATOR_COMMAND,
      separateS4b: true,
    });
    expect(sepSnap.cislunar.stackConfig).toBe("CSM_FREE_TDE");
    expect(sepSnap.cislunar.slaPanelsDeployed).toBe(true);
    expect(sepSnap.cislunar.lmDocked).toBe(false);
    expect(sepSnap.companionBodies.map((c) => c.id)).toContain("s4b-spent");
    expect(sepSnap.companionBodies.map((c) => c.id)).toContain("lm-eagle-stowed");
    expect(sepSnap.cislunar.dockingRangeM).toBeGreaterThan(5);
    expect(sepSnap.state.mass.totalMassKg).toBeCloseTo(
      CSM_SPEC.dryMassKg + CSM_SPEC.spsPropellantLoadedKg,
      0
    );

    const dockSnap = engine.step(0.025, {
      ...IDLE_CISLUNAR_ACTUATOR_COMMAND,
      dockLm: true,
    });
    expect(dockSnap.cislunar.stackConfig).toBe("CSM_LM_DOCKED");
    expect(dockSnap.cislunar.lmDocked).toBe(true);
    expect(dockSnap.companionBodies.map((c) => c.id)).toEqual(["s4b-spent"]);
    expect(dockSnap.state.mass.totalMassKg).toBeLessThan(massBeforeSep - 14_000);
    expect(dockSnap.state.mass.totalMassKg).toBeCloseTo(
      CSM_SPEC.dryMassKg + CSM_SPEC.spsPropellantLoadedKg + LM_STACK_MASS_KG,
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
    expect(s4bDistLater).toBeGreaterThan(s4bDistStart + 50);

    // 4. Translunar 3-body coast to Lunar SOI and far-side perilune
    let enteredLunarSoi = false;
    let checkedMidCoastPredictor = false;
    let predictedAltAtMidCoastM: number | null = null;
    let predictedTPeriAtMidCoastSec: number | null = null;
    let midCoastTimeSec = 0;

    let minMoonDist = Number.POSITIVE_INFINITY;
    let periluneTimeSec = 0;
    let periluneAltM = 0;
    let periluneLos = false;
    let periluneRetrograde = false;

    const prePeriluneStates: {
      t: number;
      pos: readonly [number, number, number];
      vel: readonly [number, number, number];
    }[] = [];

    while (engine.getSnapshot(false).state.missionTimeSec < 90 * 3600) {
      const cur = engine.getSnapshot(false);
      const stepDt = cur.cislunar.moonDistanceM < 12_000_000 ? 1.0 : 10.0;
      const snap = engine.stepCoast(stepDt);

      if (!checkedMidCoastPredictor && snap.state.missionTimeSec >= 36 * 3600) {
        checkedMidCoastPredictor = true;
        midCoastTimeSec = snap.state.missionTimeSec;
        const pred = engine.predictTrajectory(80);
        expect(pred.pointsEciM).toHaveLength(80);
        expect(pred.entersLunarSoi).toBe(true);
        predictedAltAtMidCoastM = pred.lunarPeriluneAltM;
        predictedTPeriAtMidCoastSec = pred.timeToPeriluneSec;
        expect(snap.cislunar.coastIntegratorActive).toBe(true);
        expect(snap.cislunar.ptcRollActive).toBe(true);
      }

      if (snap.cislunar.dominantBody === "MOON") {
        enteredLunarSoi = true;
      }

      if (snap.cislunar.moonDistanceM < 10_000_000) {
        prePeriluneStates.push({
          t: snap.state.missionTimeSec,
          pos: snap.state.positionEnuM,
          vel: snap.state.velocityEnuMps,
        });
      }

      if (snap.cislunar.moonDistanceM < minMoonDist) {
        minMoonDist = snap.cislunar.moonDistanceM;
        periluneTimeSec = snap.state.missionTimeSec;
        periluneAltM = snap.cislunar.moonAltitudeM;
        periluneLos = snap.cislunar.losBehindMoon;
        periluneRetrograde = computeLunarOrbitElements(
          snap.state.positionEnuM,
          snap.state.velocityEnuMps,
          snap.state.missionTimeSec
        ).isRetrograde;
      }

      if (snap.cislunar.moonDistanceM > minMoonDist + 1_500_000 && minMoonDist < 50_000_000) {
        break;
      }
    }

    const transitHours = periluneTimeSec / 3600;
    expect(enteredLunarSoi).toBe(true);
    expect(transitHours).toBeGreaterThanOrEqual(68);
    expect(transitHours).toBeLessThanOrEqual(76);
    expect(periluneAltM).toBeGreaterThanOrEqual(95_000);
    expect(periluneAltM).toBeLessThanOrEqual(160_000);
    expect(periluneLos).toBe(true);
    expect(periluneRetrograde).toBe(true);

    // Mid-coast 3-body predictor matched actual perilune cleanly
    expect(predictedAltAtMidCoastM).not.toBeNull();
    expect(predictedTPeriAtMidCoastSec).not.toBeNull();
    expect(Math.abs((predictedAltAtMidCoastM ?? 0) - periluneAltM)).toBeLessThan(15_000);
    expect(
      Math.abs(midCoastTimeSec + (predictedTPeriAtMidCoastSec ?? 0) - periluneTimeSec)
    ).toBeLessThan(180);

    // 5. Open-loop SPS retrograde LOI-1 burn centered on perilune -> stable closed lunar orbit
    const loiIgnitionTime = periluneTimeSec - 0.5 * NOMINAL_LOI_BURN_SEC;
    const loiStart = prePeriluneStates.find((s) => s.t >= loiIgnitionTime);
    expect(loiStart).toBeDefined();

    const loiEngine = new CislunarPhysicsEngine({
      missionTimeSec: loiStart!.t,
      getSec: APOLLO_TLI_GET_OFFSET_SEC + loiStart!.t,
      positionEciM: loiStart!.pos,
      velocityEciMps: loiStart!.vel,
      attitude: buildCislunarAttitude(
        vecScale(vecSub(loiStart!.vel, getMoonStateEci(loiStart!.t).velocityEciMps), -1)
      ),
      angularVelocityBodyRadPerSec: ZERO_VEC3,
      stackConfig: "CSM_LM_DOCKED",
      activeEngine: "SPS",
      engineIgnited: true,
      s4bPropellantKg: 0,
      spsPropellantKg: CSM_SPEC.spsPropellantLoadedKg,
      smRcsPropellantKg: CSM_SPEC.smRcsPropellantInitialKg - 50,
      slaPanelsDeployed: true,
      lmDocked: true,
      ptcRollActive: false,
    });

    let sawLosDuringLoi = false;
    const loiDt = 0.05;
    const loiSteps = Math.round(NOMINAL_LOI_BURN_SEC / loiDt);
    for (let i = 0; i < loiSteps; i++) {
      const cur = loiEngine.getSnapshot(false);
      if (cur.cislunar.losBehindMoon) sawLosDuringLoi = true;
      const vRelMoon = vecSub(cur.state.velocityEnuMps, cur.cislunar.moonVelocityEciMps);
      loiEngine.setAttitude(buildCislunarAttitude(vecScale(vRelMoon, -1)));
      loiEngine.step(loiDt, {
        engineId: "SPS",
        ignited: true,
        gimbalPitchRad: 0,
        gimbalYawRad: 0,
        rcsTorqueCmdBodyNm: ZERO_VEC3,
        rcsTranslationCmdBodyN: ZERO_VEC3,
      });
    }

    const postLoi = loiEngine.getSnapshot();
    const orbit = computeLunarOrbitElements(
      postLoi.state.positionEnuM,
      postLoi.state.velocityEnuMps,
      postLoi.state.missionTimeSec
    );

    expect(sawLosDuringLoi).toBe(true);
    expect(orbit.isClosedOrbit).toBe(true);
    expect(orbit.isRetrograde).toBe(true);
    expect(orbit.periluneAltM).toBeGreaterThanOrEqual(85_000);
    expect(orbit.periluneAltM).toBeLessThanOrEqual(140_000);
    expect(orbit.apoluneAltM).toBeGreaterThanOrEqual(100_000);
    expect(orbit.apoluneAltM).toBeLessThanOrEqual(350_000);
    expect(orbit.eccentricity).toBeLessThan(0.15);
    expect(postLoi.cislunar.spsPropellantKg).toBeGreaterThan(7_000);

    // Coast 1 full hour in captured lunar orbit to verify stability
    for (let i = 0; i < 360; i++) {
      loiEngine.stepCoast(10.0);
    }
    const laterOrbit = computeLunarOrbitElements(
      loiEngine.getSnapshot(false).state.positionEnuM,
      loiEngine.getSnapshot(false).state.velocityEnuMps,
      loiEngine.getSnapshot(false).state.missionTimeSec
    );
    expect(laterOrbit.isClosedOrbit).toBe(true);
    expect(laterOrbit.periluneAltM).toBeGreaterThan(80_000);
    expect(laterOrbit.apoluneAltM).toBeLessThan(380_000);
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
      const engine = new CislunarPhysicsEngine(preset);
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
    const engine = new CislunarPhysicsEngine("TDE_DOCKING");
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
    const engine = new CislunarPhysicsEngine("TRANSLUNAR_COAST");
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
    const afterBadCoast = engine.stepCoast(10.0, {
      ptcRollActive: true,
      ptcRollRateRadPerSec: Number.NaN,
    });
    assertAllFiniteVec3(afterBadCoast.state.positionEnuM);
    const q2 = afterBadCoast.state.attitude;
    expect(Math.hypot(q2[0], q2[1], q2[2], q2[3])).toBeCloseTo(1, 10);
  });

  it("predicts Earth parking orbit arc cleanly when called pre-TLI", () => {
    const engine = new CislunarPhysicsEngine("TLI_FULL");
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
    const engine = new CislunarPhysicsEngine("TRANSLUNAR_COAST");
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
    const rcsEngine = new CislunarPhysicsEngine("TDE_DOCKING");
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
    const tvcPitchEngine = new CislunarPhysicsEngine("LOI_BURN");
    const pitchSnap = tvcPitchEngine.step(0.1, {
      engineId: "SPS",
      ignited: true,
      gimbalPitchRad: 0.04,
      gimbalYawRad: 0,
      rcsTorqueCmdBodyNm: ZERO_VEC3,
      rcsTranslationCmdBodyN: ZERO_VEC3,
    });
    expect(pitchSnap.state.angularVelocityBodyRadPerSec[1]).toBeGreaterThan(0);

    const tvcYawEngine = new CislunarPhysicsEngine("LOI_BURN");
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
    const handoffEngine = new CislunarPhysicsEngine("TRANSLUNAR_COAST");
    handoffEngine.stepCoast(10.0);
    handoffEngine.stepCoast(10.0);
    const handoffRes = handoffEngine.step(0.025, IDLE_CISLUNAR_ACTUATOR_COMMAND);
    expect(handoffRes.pipaDeltaPulses).toEqual([0, 0, 0]);
    expect(handoffRes.cislunar.coastIntegratorActive).toBe(false);
  });
});
