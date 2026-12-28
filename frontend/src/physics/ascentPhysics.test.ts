import { describe, expect, it } from "vitest";
import {
  DEG_TO_RAD,
  FOOTPAD_Z_BODY_M,
  IDENTITY_QUAT,
  LM_ASCENT_SPEC,
  MOON_J2,
  MOON_MU,
  MOON_RADIUS,
  STANDARD_G0,
  TRANQUILITY_TERRAIN_META,
  ZERO_VEC3,
  type FullVehiclePropellantTree,
  type Quat,
  type Vec3,
} from "../contracts";
import {
  APS_FIXED_THRUST_N,
  APS_ISP_VAC_SEC,
  APS_MASS_FLOW_KG_S,
  LmAscentPhysicsEngine,
  buildTranquilitySurfaceAttitude,
  computeApsForceAndTorque,
  computeAscentRcsChannelWords,
  computeLmAscentMassProperties,
  computeP12AscentSteering,
  createAscentPresetInitialState,
  stepApsEngine,
} from "./ascentPhysics";
import {
  EQUATORIAL_MOON_PLANE,
  createApollo11InclinedMoonPlane,
  moonInertialToTranquilityEnu,
  tranquilityEnuToMoonInertial,
  type MoonOrbitPlane,
} from "./ephemeris";
import { LmPhysicsEngine } from "./lmPhysics";
import {
  LM_RCS_4JET_TRANSLATION_THRUST_N,
  LUNAR_DOCKING_MAX_RANGE_M,
  LUNAR_DOCKING_MAX_SPEED_MPS,
  computeCdhBurnPlanMci,
  computeCsiBurnPlanMci,
  computeLunarLiftoffWindowSec,
  computeLunarOrbitalElementsMci,
  computeMidcourseRendezvousTrimMci,
  computeRendezvousGeometryMci,
  computeTpfBrakingDeltaVMci,
  computeTpiBurnPlanMci,
  convertAscentStateToLunarOrbitMci,
  createAscentRendezvousPresetState,
  isLunarLosClear,
  solveLambertUniversalMci,
  stepMciOrbitalBody,
} from "./rendezvousTargeting";
import { getSurfaceEnuZ } from "./terrain";
import { vecDistance, vecNorm, vecNormalize, vecScale, vecSub } from "./vecMath";

// Helper for quaternion alignment magnitude |q1 · q2| without importing non-existent helpers
function quatAbsDot(
  a: readonly [number, number, number, number],
  b: readonly [number, number, number, number]
): number {
  return Math.abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]);
}

/**
 * Execute a real finite-thrust LM RCS burn (4 x 445 N = 1,780 N, 290 s Isp) in `MOON_INERTIAL`
 * while simultaneously propagating CSM-107 Columbia under exact lunar gravity + J2.
 * Zero velocity teleports — integrates real thrust acceleration and Tsiolkovsky propellant burn!
 */
function executeFiniteRcsBurnMci(params: {
  lmPos: Vec3;
  lmVel: Vec3;
  csmPos: Vec3;
  csmVel: Vec3;
  tSec: number;
  apsPropKg: number;
  rcsPropKg: number;
  deltaVMci: Vec3;
  moonPlane: MoonOrbitPlane;
  thrustN?: number;
}): {
  lmPos: Vec3;
  lmVel: Vec3;
  csmPos: Vec3;
  csmVel: Vec3;
  tSec: number;
  rcsPropKg: number;
  burnDurationSec: number;
  actualDvMps: number;
} {
  let { lmPos, lmVel, csmPos, csmVel, tSec, rcsPropKg } = params;
  const thrustN = params.thrustN ?? LM_RCS_4JET_TRANSLATION_THRUST_N;
  const ve = LM_ASCENT_SPEC.rcsIspVacSec * STANDARD_G0;
  const mDot = thrustN / ve;

  const dvTarget = vecNorm(params.deltaVMci);
  if (dvTarget < 1e-4 || rcsPropKg <= 1e-4) {
    return { lmPos, lmVel, csmPos, csmVel, tSec, rcsPropKg, burnDurationSec: 0, actualDvMps: 0 };
  }
  const uDir = vecScale(params.deltaVMci, 1 / dvTarget);

  let dvRemaining = dvTarget;
  let burnDurationSec = 0;
  let actualDvMps = 0;
  const maxStep = 0.25;

  while (dvRemaining > 1e-4 && rcsPropKg > 1e-4 && burnDurationSec < 600) {
    const massNow = LM_ASCENT_SPEC.dryMassKg + params.apsPropKg + rcsPropKg;
    const accelNow = thrustN / massNow;
    const h = Math.min(maxStep, dvRemaining / accelNow, rcsPropKg / mDot);
    if (h <= 1e-6) break;

    const dm = Math.min(rcsPropKg, mDot * h);
    const massMid = massNow - 0.5 * dm;
    const thrustAccel = vecScale(uDir, thrustN / massMid);

    const lmNext = stepMciOrbitalBody(lmPos, lmVel, h, params.moonPlane, true, thrustAccel, 0.25);
    const csmNext = stepMciOrbitalBody(csmPos, csmVel, h, params.moonPlane, true, ZERO_VEC3, 0.25);

    lmPos = lmNext.posMciM;
    lmVel = lmNext.velMciMps;
    csmPos = csmNext.posMciM;
    csmVel = csmNext.velMciMps;
    tSec += h;

    const massEnd = massNow - dm;
    const stepDv = ve * Math.log(massNow / massEnd);
    rcsPropKg = Math.max(0, rcsPropKg - dm);
    dvRemaining = Math.max(0, dvRemaining - stepDv);
    actualDvMps += stepDv;
    burnDurationSec += h;
  }

  return { lmPos, lmVel, csmPos, csmVel, tSec, rcsPropKg, burnDurationSec, actualDvMps };
}

describe("Stage 4: LM-5 Eagle Ascent Stage Physics & Lunar Rendezvous Targeting", () => {
  it("models authentic Grumman Ascent Stage mass, CG shift, and fixed non-gimbaled RS-18 APS", () => {
    expect(APS_FIXED_THRUST_N).toBe(15_570);
    expect(APS_ISP_VAC_SEC).toBe(311);
    expect(APS_MASS_FLOW_KG_S).toBeCloseTo(5.1051, 3);

    const preStageMass = computeLmAscentMassProperties(2_319, 245, false, true, 350);
    const postStageMass = computeLmAscentMassProperties(2_319, 245, true, true, 350);
    expect(preStageMass.totalMassKg - postStageMass.totalMassKg).toBeCloseTo(
      LM_ASCENT_SPEC.descentStageLeftBehindDryMassKg + 350,
      4
    );
    expect(postStageMass.dryMassKg).toBe(2_360);
    expect(postStageMass.totalMassKg).toBeCloseTo(2_360 + 2_319 + 245, 4);

    // CG shifts cleanly as APS propellant burns from full (2,319 kg) to reserve (140 kg)
    const emptyApsMass = computeLmAscentMassProperties(140, 210, true, true, 0);
    expect(vecDistance(postStageMass.cgBodyM, emptyApsMass.cgBodyM)).toBeGreaterThan(0.01);

    // Fixed RS-18 APS produces constant 15,570 N along +Z and non-zero CG-offset torque
    let aps = stepApsEngine(
      {
        armed: true,
        ignited: false,
        thrustFraction: 0,
        thrustN: 0,
        massFlowKgPerSec: 0,
        ispSec: 311,
        chamberTempK: 290,
      },
      true,
      true,
      2_319,
      1.0
    );
    expect(aps.ignited).toBe(true);
    expect(aps.thrustN).toBeCloseTo(15_570, 0);
    const ft = computeApsForceAndTorque(aps, postStageMass.cgBodyM);
    expect(ft.forceBodyN[0]).toBe(0);
    expect(ft.forceBodyN[1]).toBe(0);
    expect(ft.forceBodyN[2]).toBeCloseTo(15_570, 0);
    // Authentic CG offset produces pitch/roll disturbance torque compensated by RCS
    expect(vecNorm(ft.torqueBodyNm)).toBeGreaterThan(50);
    expect(vecNorm(ft.torqueBodyNm)).toBeLessThan(800);

    // Depleting APS propellant cleanly cuts off thrust
    aps = stepApsEngine(aps, true, true, 0, 1.0);
    expect(aps.ignited).toBe(false);
    expect(aps.thrustN).toBe(0);
  });

  it("holds zero drift during Surface Stay and executes 6-DOF P12 Powered Ascent to ~16.7 x 87 km orbit with > 80 kg APS reserve", () => {
    const engine = new LmAscentPhysicsEngine("ASCENT_FULL");
    const initSnap = engine.getSnapshot();
    expect(engine.isStaged()).toBe(false);
    expect(initSnap.touchdownStatus).toBe("LANDED_NOMINAL");

    // Simulate a 2-hour surface stay at large steps — zero position/velocity drift!
    for (let i = 0; i < 120; i++) {
      engine.step(60);
    }
    const afterStay = engine.getSnapshot();
    expect(vecDistance(afterStay.positionEnuM, initSnap.positionEnuM)).toBeLessThan(1e-9);
    expect(vecNorm(afterStay.velocityEnuMps)).toBe(0);
    expect(afterStay.missionTimeSec).toBeCloseTo(7_200, 6);

    // Fire pyrotechnic staging bolts and fly full 6-DOF P12 Powered Ascent with real AGC RCS channels!
    let cutoff = false;
    let maxBurnElapsed = 0;
    const dt = 0.05;
    let stepRes = engine.step(0);

    for (let step = 0; step < 12_000 && !cutoff; step++) {
      const snap = stepRes.state;
      const steer = computeP12AscentSteering(
        snap.positionEnuM,
        snap.velocityEnuMps,
        snap.mass.totalMassKg,
        stepRes.burnElapsedSec
      );
      if (steer.cutoff) {
        cutoff = true;
        break;
      }

      const rcs = computeAscentRcsChannelWords(
        snap.attitude,
        snap.angularVelocityBodyRadPerSec,
        steer.commandedAttitude
      );

      stepRes = engine.step(dt, {
        fireStagingBolts: true,
        apsArmed: true,
        apsIgnited: true,
        rcsChannel5: rcs.rcsChannel5,
        rcsChannel6: rcs.rcsChannel6,
      });
      maxBurnElapsed = stepRes.burnElapsedSec;
    }

    // Command APS shutdown cleanly
    stepRes = engine.step(0.25, {
      fireStagingBolts: true,
      apsArmed: true,
      apsIgnited: false,
      rcsChannel5: 0,
      rcsChannel6: 0,
    });

    expect(cutoff).toBe(true);
    expect(engine.isStaged()).toBe(true);
    // Descent Stage remains frozen at exact Tranquility Base liftoff position
    expect(stepRes.descentStagePosEnuM).not.toBeNull();
    expect(vecDistance(stepRes.descentStagePosEnuM as Vec3, initSnap.positionEnuM)).toBeLessThan(
      1e-6
    );

    // Authentic Apollo 11 ~420-450 s burn time and > 80 kg APS propellant reserve
    expect(maxBurnElapsed).toBeGreaterThan(400);
    expect(maxBurnElapsed).toBeLessThan(465);
    expect(stepRes.apsPropellantKg).toBeGreaterThan(80);
    expect(stepRes.apsPropellantKg).toBeLessThan(260);
    // Real RCS propellant consumed actively stabilizing fixed APS CG offset & pitchover
    expect(stepRes.rcsPropellantKg).toBeLessThan(245);
    expect(stepRes.rcsPropellantKg).toBeGreaterThan(180);

    // Convert insertion state to MCI and verify retrograde lunar orbit (~16-18 km x ~80-95 km)
    const mciState = convertAscentStateToLunarOrbitMci(
      stepRes.state,
      { lmApsPropKg: stepRes.apsPropellantKg, lmRcsPropKg: stepRes.rcsPropellantKg },
      EQUATORIAL_MOON_PLANE,
      0
    );
    const orbit = computeLunarOrbitalElementsMci(
      mciState.positionMciM,
      mciState.velocityMciMps,
      EQUATORIAL_MOON_PLANE
    );

    expect(orbit.isRetrograde).toBe(true);
    expect(orbit.altitudeM).toBeGreaterThan(16_500);
    expect(orbit.altitudeM).toBeLessThan(20_500);
    expect(orbit.periluneAltM).toBeGreaterThan(15_000);
    expect(orbit.periluneAltM).toBeLessThan(20_000);
    expect(orbit.apoluneAltM).toBeGreaterThan(78_000);
    expect(orbit.apoluneAltM).toBeLessThan(98_000);
    expect(Math.abs(stepRes.state.velocityEnuMps[1])).toBeLessThan(2.5);
    expect(Number.isFinite(stepRes.state.imu.pipaPulsesTotal[2])).toBe(true);
    expect(Math.abs(stepRes.state.imu.pipaPulsesTotal[2])).toBeGreaterThan(25_000);
  });

  it("preserves exact 3D round-trip precision (< 1e-6 m, < 1e-9 m/s, 0.000 kg prop loss) across ENU <-> MCI handoff", () => {
    const plane = createApollo11InclinedMoonPlane();
    const siteEpochLonRad = 0.412345;
    const tSec = 448_155.25;
    const posEnu: Vec3 = [-312_450.125, 184.5, -9_812.75];
    const velEnu: Vec3 = [-1_686.42, 0.35, 312.18];
    const attEnu = buildTranquilitySurfaceAttitude(posEnu);

    const mci = tranquilityEnuToMoonInertial(posEnu, velEnu, attEnu, tSec, plane, siteEpochLonRad);
    const back = moonInertialToTranquilityEnu(
      mci.positionMciM,
      mci.velocityMciMps,
      mci.attitudeMci,
      tSec,
      plane,
      siteEpochLonRad
    );

    expect(vecDistance(back.positionEnuM, posEnu)).toBeLessThan(1e-6);
    expect(vecDistance(back.velocityEnuMps, velEnu)).toBeLessThan(1e-9);
    expect(quatAbsDot(back.attitudeEnu, attEnu)).toBeGreaterThan(1 - 1e-12);

    // Verify zero propellant loss in convertAscentStateToLunarOrbitMci
    const engine = new LmAscentPhysicsEngine("ASCENT_LIFTOFF");
    const snap = engine.getSnapshot();
    const propTree: FullVehiclePropellantTree = {
      s1cPropKg: 0,
      s2PropKg: 0,
      s4bPropKg: 0,
      spsPropKg: 6_200,
      smRcsPropKg: 420,
      lmDpsFuelKg: 135,
      lmDpsOxKg: 215,
      lmApsPropKg: 137.425,
      lmRcsPropKg: 221.875,
      lmGearDeployFrac: 1,
      lmUndocked: true,
      lmStaged: true,
    };
    const handed = convertAscentStateToLunarOrbitMci(snap, propTree, plane, siteEpochLonRad);
    expect(handed.apsPropellantKg).toBe(137.425);
    expect(handed.rcsPropellantKg).toBe(221.875);
    expect(handed.totalMassKg).toBeCloseTo(LM_ASCENT_SPEC.dryMassKg + 137.425 + 221.875, 9);
    expect(handed.getSec).toBe(snap.getSec);
  });

  it("executes the COMPLETE ZERO-RESET PHYSICS CHAIN from Tranquility Base + live 102 km Columbia to HARD DOCK (< 1 m, < 0.25 m/s)", () => {
    // 1. Setup: Landed LM-5 Eagle on Statio Tranquillitatis + live 102 x 102 km retrograde CSM-107 Columbia
    const moonPlane = createApollo11InclinedMoonPlane();
    const siteEpochLonRad = 0.25;
    const t0 = 447_000;
    const siteBase = TRANQUILITY_TERRAIN_META.actualTranquilityBaseEnuM;
    const terrainZ = getSurfaceEnuZ(siteBase[0], siteBase[1], true);
    const landedPosEnu: Vec3 = [siteBase[0], siteBase[1], terrainZ + 3.8];
    const landedAttEnu = buildTranquilitySurfaceAttitude(landedPosEnu);

    // Live 102 x 102 km circular retrograde CSM-107 Columbia orbit passing directly over Tranquility Base
    const rCsm = MOON_RADIUS + 102_000;
    const j2Circ = 1 + 1.5 * MOON_J2 * (MOON_RADIUS / rCsm) ** 2;
    const vCsmMag = Math.sqrt((MOON_MU / rCsm) * j2Circ);
    const csmLon0 = siteEpochLonRad + 40 * DEG_TO_RAD; // 40 deg East (approaching from behind!)
    let csmPos: Vec3 = [
      rCsm * (Math.cos(csmLon0) * moonPlane.basisX[0] + Math.sin(csmLon0) * moonPlane.basisY[0]),
      rCsm * (Math.cos(csmLon0) * moonPlane.basisX[1] + Math.sin(csmLon0) * moonPlane.basisY[1]),
      rCsm * (Math.cos(csmLon0) * moonPlane.basisX[2] + Math.sin(csmLon0) * moonPlane.basisY[2]),
    ];
    let csmVel: Vec3 = [
      vCsmMag * (Math.sin(csmLon0) * moonPlane.basisX[0] - Math.cos(csmLon0) * moonPlane.basisY[0]),
      vCsmMag * (Math.sin(csmLon0) * moonPlane.basisX[1] - Math.cos(csmLon0) * moonPlane.basisY[1]),
      vCsmMag * (Math.sin(csmLon0) * moonPlane.basisX[2] - Math.cos(csmLon0) * moonPlane.basisY[2]),
    ];

    // 2. Solve dynamic liftoff window for Columbia's live overflight (~14.5 deg West of Tranquility Base)
    const liftoffWindow = computeLunarLiftoffWindowSec(
      landedPosEnu,
      csmPos,
      csmVel,
      t0,
      moonPlane,
      siteEpochLonRad,
      { minStaySec: 120, targetLeadPhaseDeg: 14.5 }
    );
    expect(liftoffWindow.waitDurationSec).toBeGreaterThanOrEqual(120);
    expect(liftoffWindow.csmPhaseAtLiftoffDeg).toBeCloseTo(14.5, 0);

    // Initialize LmAscentPhysicsEngine from exact landed Tranquility Base state
    const initialApsKg = LM_ASCENT_SPEC.apsPropellantLoadedKg;
    const initialRcsKg = 240;
    const ascentEngine = new LmAscentPhysicsEngine({
      missionTimeSec: t0,
      getSec: t0,
      positionEnuM: landedPosEnu,
      velocityEnuMps: ZERO_VEC3,
      attitude: landedAttEnu,
      angularVelocityBodyRadPerSec: ZERO_VEC3,
      staged: false,
      apsIgnited: false,
      burnElapsedSec: 0,
      apsPropellantKg: initialApsKg,
      rcsPropellantKg: initialRcsKg,
      descentResidualDpsPropKg: 320,
      descentStagePosEnuM: landedPosEnu,
      descentStageAttEnu: landedAttEnu,
    });

    // Advance both landed Eagle and live orbiting Columbia continuously to exact tLiftoffSec
    const stayDt = liftoffWindow.waitDurationSec;
    ascentEngine.step(stayDt);
    const csmAtLiftoff = stepMciOrbitalBody(
      csmPos,
      csmVel,
      stayDt,
      moonPlane,
      true,
      ZERO_VEC3,
      10.0
    );
    csmPos = csmAtLiftoff.posMciM;
    csmVel = csmAtLiftoff.velMciMps;
    let tSec = liftoffWindow.tLiftoffSec;

    // 3. Fly real 6-DOF P12 Powered Ascent at authentic 20 Hz LGC DAP cadence into Columbia's exact orbital plane
    const dtAsc = 0.05;
    let ascStep = ascentEngine.step(0);
    let ascCutoff = false;
    for (let i = 0; i < 12_000 && !ascCutoff; i++) {
      const snap = ascStep.state;
      const steer = computeP12AscentSteering(
        snap.positionEnuM,
        snap.velocityEnuMps,
        snap.mass.totalMassKg,
        ascStep.burnElapsedSec,
        { targetOrbitNormalEnu: liftoffWindow.orbitPlaneNormalEnuAtLiftoff }
      );
      if (steer.cutoff) {
        ascCutoff = true;
        break;
      }
      const rcs = computeAscentRcsChannelWords(
        snap.attitude,
        snap.angularVelocityBodyRadPerSec,
        steer.commandedAttitude
      );
      ascStep = ascentEngine.step(dtAsc, {
        fireStagingBolts: true,
        apsArmed: true,
        apsIgnited: true,
        rcsChannel5: rcs.rcsChannel5,
        rcsChannel6: rcs.rcsChannel6,
      });
      const csmNext = stepMciOrbitalBody(csmPos, csmVel, dtAsc, moonPlane, true, ZERO_VEC3, 0.1);
      csmPos = csmNext.posMciM;
      csmVel = csmNext.velMciMps;
      tSec += dtAsc;
    }
    expect(ascCutoff).toBe(true);

    // 4. Zero-reset ENU -> MCI handoff preserving exact 3D state & remaining propellants
    const handedMci = convertAscentStateToLunarOrbitMci(
      ascStep.state,
      { lmApsPropKg: ascStep.apsPropellantKg, lmRcsPropKg: ascStep.rcsPropellantKg },
      moonPlane,
      siteEpochLonRad
    );
    let lmPos = handedMci.positionMciM;
    let lmVel = handedMci.velocityMciMps;
    const apsPropKg = handedMci.apsPropellantKg;
    let rcsPropKg = handedMci.rcsPropellantKg;

    const insertionOrbit = computeLunarOrbitalElementsMci(lmPos, lmVel, moonPlane);
    expect(insertionOrbit.isRetrograde).toBe(true);
    expect(apsPropKg).toBeGreaterThan(80);
    expect(rcsPropKg).toBeGreaterThan(180);

    // 5. Coast to first apolune (radial speed crosses from positive to <= 0)
    let prevVr = computeLunarOrbitalElementsMci(lmPos, lmVel, moonPlane).radialSpeedMps;
    for (let s = 0; s < 500; s++) {
      const lmN = stepMciOrbitalBody(lmPos, lmVel, 10.0, moonPlane, true, ZERO_VEC3, 10.0);
      const csmN = stepMciOrbitalBody(csmPos, csmVel, 10.0, moonPlane, true, ZERO_VEC3, 10.0);
      lmPos = lmN.posMciM;
      lmVel = lmN.velMciMps;
      csmPos = csmN.posMciM;
      csmVel = csmN.velMciMps;
      tSec += 10.0;
      const curVr = computeLunarOrbitalElementsMci(lmPos, lmVel, moonPlane).radialSpeedMps;
      if (prevVr > 0 && curVr <= 0) break;
      prevVr = curVr;
    }

    // 6. Finite-thrust CSI burn at first apolune
    const csiPlan = computeCsiBurnPlanMci(
      lmPos,
      lmVel,
      csmPos,
      csmVel,
      moonPlane,
      LM_ASCENT_SPEC.dryMassKg + apsPropKg + rcsPropKg
    );
    expect(csiPlan.deltaVMagMps).toBeGreaterThan(8);
    expect(csiPlan.deltaVMagMps).toBeLessThan(28);
    const csiRes = executeFiniteRcsBurnMci({
      lmPos,
      lmVel,
      csmPos,
      csmVel,
      tSec,
      apsPropKg,
      rcsPropKg,
      deltaVMci: csiPlan.deltaVMciMps,
      moonPlane,
    });
    lmPos = csiRes.lmPos;
    lmVel = csiRes.lmVel;
    csmPos = csiRes.csmPos;
    csmVel = csiRes.csmVel;
    tSec = csiRes.tSec;
    rcsPropKg = csiRes.rcsPropKg;

    // 7. Coast half an orbit from CSI to CDH (radial speed crosses from negative to >= 0)
    prevVr = computeLunarOrbitalElementsMci(lmPos, lmVel, moonPlane).radialSpeedMps;
    for (let s = 0; s < 500; s++) {
      const lmN = stepMciOrbitalBody(lmPos, lmVel, 10.0, moonPlane, true, ZERO_VEC3, 10.0);
      const csmN = stepMciOrbitalBody(csmPos, csmVel, 10.0, moonPlane, true, ZERO_VEC3, 10.0);
      lmPos = lmN.posMciM;
      lmVel = lmN.velMciMps;
      csmPos = csmN.posMciM;
      csmVel = csmN.velMciMps;
      tSec += 10.0;
      const curVr = computeLunarOrbitalElementsMci(lmPos, lmVel, moonPlane).radialSpeedMps;
      if (prevVr < 0 && curVr >= 0) break;
      prevVr = curVr;
    }

    // 8. Finite-thrust CDH burn (circularizes coelliptic orbit + nulls relative inclination!)
    const cdhPlan = computeCdhBurnPlanMci(
      lmPos,
      lmVel,
      csmPos,
      csmVel,
      moonPlane,
      LM_ASCENT_SPEC.dryMassKg + apsPropKg + rcsPropKg
    );
    const cdhRes = executeFiniteRcsBurnMci({
      lmPos,
      lmVel,
      csmPos,
      csmVel,
      tSec,
      apsPropKg,
      rcsPropKg,
      deltaVMci: cdhPlan.deltaVMciMps,
      moonPlane,
    });
    lmPos = cdhRes.lmPos;
    lmVel = cdhRes.lmVel;
    csmPos = cdhRes.csmPos;
    csmVel = cdhRes.csmVel;
    tSec = cdhRes.tSec;
    rcsPropKg = cdhRes.rcsPropKg;

    const postCdhGeom = computeRendezvousGeometryMci(lmPos, lmVel, csmPos, csmVel, moonPlane);
    expect(postCdhGeom.relativeInclinationDeg).toBeLessThan(0.1);
    expect(postCdhGeom.eagleOrbit.eccentricity).toBeLessThan(0.005);
    expect(postCdhGeom.deltaAltitudeM).toBeGreaterThan(20_000);
    expect(postCdhGeom.deltaAltitudeM).toBeLessThan(35_000);

    // 9. Coelliptic coast until Columbia rises through the classic 26.6 deg TPI elevation angle
    let reachedTpi = false;
    let tpiTriggerElevDeg = 0;
    for (let s = 0; s < 1_500; s++) {
      const geom = computeRendezvousGeometryMci(lmPos, lmVel, csmPos, csmVel, moonPlane);
      if (
        geom.csmPhaseAngleDeg > 0 &&
        geom.csmPhaseAngleDeg < 8 &&
        geom.csmElevationDeg >= LM_ASCENT_SPEC.tpiElevationDeg
      ) {
        reachedTpi = true;
        tpiTriggerElevDeg = geom.csmElevationDeg;
        expect(geom.radarLocked).toBe(true);
        break;
      }
      const lmN = stepMciOrbitalBody(lmPos, lmVel, 10.0, moonPlane, true, ZERO_VEC3, 10.0);
      const csmN = stepMciOrbitalBody(csmPos, csmVel, 10.0, moonPlane, true, ZERO_VEC3, 10.0);
      lmPos = lmN.posMciM;
      lmVel = lmN.velMciMps;
      csmPos = csmN.posMciM;
      csmVel = csmN.velMciMps;
      tSec += 10.0;
    }
    expect(reachedTpi).toBe(true);
    expect(tpiTriggerElevDeg).toBeCloseTo(26.6, 0);

    // 10. Solve TPI Lambert + full-gravity shooting intercept and execute real finite-thrust RCS burn
    const tpiPlan = computeTpiBurnPlanMci(
      lmPos,
      lmVel,
      csmPos,
      csmVel,
      moonPlane,
      130 * DEG_TO_RAD,
      { vehicleMassKg: LM_ASCENT_SPEC.dryMassKg + apsPropKg + rcsPropKg }
    );
    expect(tpiPlan.predictedMissDistanceM).toBeLessThan(10);
    expect(tpiPlan.deltaVMagMps).toBeGreaterThan(4);
    expect(tpiPlan.deltaVMagMps).toBeLessThan(18);

    const tInterceptTargetSec = tSec + tpiPlan.transferDurationSec;
    const tpiRes = executeFiniteRcsBurnMci({
      lmPos,
      lmVel,
      csmPos,
      csmVel,
      tSec,
      apsPropKg,
      rcsPropKg,
      deltaVMci: tpiPlan.deltaVMciMps,
      moonPlane,
    });
    lmPos = tpiRes.lmPos;
    lmVel = tpiRes.lmVel;
    csmPos = tpiRes.csmPos;
    csmVel = tpiRes.csmVel;
    tSec = tpiRes.tSec;
    rcsPropKg = tpiRes.rcsPropKg;

    // 11. Coast along 130 deg transfer with MC-1 (tRem ~ 1200 s) and MC-2 (tRem ~ 400 s) real-RCS trims
    let mc1Done = false;
    let mc2Done = false;
    while (tSec < tInterceptTargetSec - 45) {
      const tRem = tInterceptTargetSec - tSec;
      const rangeNow = vecDistance(lmPos, csmPos);
      if (rangeNow < 600) break;

      if (!mc1Done && tRem <= 1_200) {
        mc1Done = true;
        const mc1 = computeMidcourseRendezvousTrimMci(
          lmPos,
          lmVel,
          csmPos,
          csmVel,
          tRem,
          moonPlane
        );
        const r1 = executeFiniteRcsBurnMci({
          lmPos,
          lmVel,
          csmPos,
          csmVel,
          tSec,
          apsPropKg,
          rcsPropKg,
          deltaVMci: mc1.deltaVMciMps,
          moonPlane,
        });
        lmPos = r1.lmPos;
        lmVel = r1.lmVel;
        csmPos = r1.csmPos;
        csmVel = r1.csmVel;
        tSec = r1.tSec;
        rcsPropKg = r1.rcsPropKg;
        continue;
      }

      if (!mc2Done && tRem <= 400) {
        mc2Done = true;
        const mc2 = computeMidcourseRendezvousTrimMci(
          lmPos,
          lmVel,
          csmPos,
          csmVel,
          tRem,
          moonPlane
        );
        const r2 = executeFiniteRcsBurnMci({
          lmPos,
          lmVel,
          csmPos,
          csmVel,
          tSec,
          apsPropKg,
          rcsPropKg,
          deltaVMci: mc2.deltaVMciMps,
          moonPlane,
        });
        lmPos = r2.lmPos;
        lmVel = r2.lmVel;
        csmPos = r2.csmPos;
        csmVel = r2.csmVel;
        tSec = r2.tSec;
        rcsPropKg = r2.rcsPropKg;
        continue;
      }

      const stepH = Math.min(10.0, Math.max(1.0, tRem - 45));
      const lmN = stepMciOrbitalBody(lmPos, lmVel, stepH, moonPlane, true, ZERO_VEC3, 10.0);
      const csmN = stepMciOrbitalBody(csmPos, csmVel, stepH, moonPlane, true, ZERO_VEC3, 10.0);
      lmPos = lmN.posMciM;
      lmVel = lmN.velMciMps;
      csmPos = csmN.posMciM;
      csmVel = csmN.velMciMps;
      tSec += stepH;
    }

    // Confirm Eagle arrived cleanly inside the TPF braking corridor (< 1.5 km!)
    expect(vecDistance(lmPos, csmPos)).toBeLessThan(1_500);

    // 12. Real finite-thrust TPF Braking & Final Nose-to-Nose Lunar Docking Closure
    let docked = false;
    const veRcs = LM_ASCENT_SPEC.rcsIspVacSec * STANDARD_G0;
    const dtDock = 0.5;
    for (let step = 0; step < 3_600 && !docked; step++) {
      const tpf = computeTpfBrakingDeltaVMci(lmPos, lmVel, csmPos, csmVel, moonPlane);
      if (tpf.phaseRecommendation === "DOCKED") {
        docked = true;
        break;
      }

      // Apply bounded real-RCS translational thrust (<= 4-jet 1,780 N) to track braking gates
      const massNow = LM_ASCENT_SPEC.dryMassKg + apsPropKg + rcsPropKg;
      const maxAccel = LM_RCS_4JET_TRANSLATION_THRUST_N / massNow;
      const desiredAccelMag = tpf.deltaVMagMps / dtDock;
      let thrustAccel: Vec3 = ZERO_VEC3;
      if (tpf.deltaVMagMps > 0.015 && rcsPropKg > 1e-4) {
        const appliedAccelMag = Math.min(maxAccel, desiredAccelMag);
        const uDir = vecNormalize(tpf.deltaVMciMps);
        thrustAccel = vecScale(uDir, appliedAccelMag);
        const appliedThrustN = appliedAccelMag * massNow;
        const dm = (appliedThrustN / veRcs) * dtDock;
        rcsPropKg = Math.max(0, rcsPropKg - dm);
      }

      const lmN = stepMciOrbitalBody(lmPos, lmVel, dtDock, moonPlane, true, thrustAccel, 0.5);
      const csmN = stepMciOrbitalBody(csmPos, csmVel, dtDock, moonPlane, true, ZERO_VEC3, 0.5);
      lmPos = lmN.posMciM;
      lmVel = lmN.velMciMps;
      csmPos = csmN.posMciM;
      csmVel = csmN.velMciMps;
      tSec += dtDock;
    }

    const finalRangeM = vecDistance(lmPos, csmPos);
    const finalRelSpeedMps = vecNorm(vecSub(lmVel, csmVel));

    expect(docked).toBe(true);
    expect(finalRangeM).toBeLessThan(LUNAR_DOCKING_MAX_RANGE_M);
    expect(finalRelSpeedMps).toBeLessThan(LUNAR_DOCKING_MAX_SPEED_MPS);
    expect(apsPropKg).toBeGreaterThan(80);
    expect(rcsPropKg).toBeGreaterThan(80);
    expect(rcsPropKg).toBeLessThan(initialRcsKg);
  });

  it("provides physically calibrated standalone presets for all 5 Stage 4 entry points", () => {
    const plane = createApollo11InclinedMoonPlane();

    const csiPreset = createAscentRendezvousPresetState("CSI_BURN", plane);
    const csiGeom = computeRendezvousGeometryMci(
      csiPreset.lmPosMciM,
      csiPreset.lmVelMciMps,
      csiPreset.csmPosMciM,
      csiPreset.csmVelMciMps,
      plane
    );
    expect(csiGeom.eagleOrbit.isRetrograde).toBe(true);
    expect(csiGeom.csmOrbit.isRetrograde).toBe(true);
    expect(csiGeom.radarLocked).toBe(true);
    expect(csiGeom.eagleOrbit.apoluneAltM).toBeCloseTo(85_000, -2);

    const tpiPreset = createAscentRendezvousPresetState("TPI_RENDEZVOUS", plane);
    const tpiGeom = computeRendezvousGeometryMci(
      tpiPreset.lmPosMciM,
      tpiPreset.lmVelMciMps,
      tpiPreset.csmPosMciM,
      tpiPreset.csmVelMciMps,
      plane
    );
    expect(tpiGeom.deltaAltitudeM).toBeCloseTo(LM_ASCENT_SPEC.coellipticDeltaAltM, -2);
    expect(tpiGeom.csmElevationDeg).toBeGreaterThan(20);
    expect(tpiGeom.csmElevationDeg).toBeLessThan(27);
    expect(tpiGeom.radarLocked).toBe(true);

    const dockPreset = createAscentRendezvousPresetState("LUNAR_DOCKING", plane);
    const dockGeom = computeRendezvousGeometryMci(
      dockPreset.lmPosMciM,
      dockPreset.lmVelMciMps,
      dockPreset.csmPosMciM,
      dockPreset.csmVelMciMps,
      plane
    );
    expect(dockGeom.csmRangeM).toBeGreaterThan(100);
    expect(dockGeom.csmRangeM).toBeLessThan(150);
    expect(dockGeom.csmRangeRateMps).toBeLessThan(0); // Closing!

    const liftoffPreset = createAscentPresetInitialState("ASCENT_LIFTOFF");
    expect(liftoffPreset.staged).toBe(true);
    expect(liftoffPreset.apsIgnited).toBe(true);

    // Surface rest height aligns with LM footpad datum (terrainZ - FOOTPAD_Z_BODY_M = terrainZ + 2.35 m)
    const siteBase = TRANQUILITY_TERRAIN_META.actualTranquilityBaseEnuM;
    const expectedZ = getSurfaceEnuZ(siteBase[0], siteBase[1], true) - FOOTPAD_Z_BODY_M;
    expect(liftoffPreset.positionEnuM[2]).toBeCloseTo(expectedZ, 9);

    // Surface-stay geometry keeps continuous elevation (no 180 deg flip from Eastward lunar rotation)
    const surfacePreset = createAscentRendezvousPresetState("ASCENT_LIFTOFF", plane);
    const surfaceGeom = computeRendezvousGeometryMci(
      surfacePreset.lmPosMciM,
      surfacePreset.lmVelMciMps,
      surfacePreset.csmPosMciM,
      surfacePreset.csmVelMciMps,
      plane
    );
    expect(surfaceGeom.csmPhaseAngleDeg).toBeCloseTo(14.5, 1);
    expect(surfaceGeom.csmElevationDeg).toBeGreaterThan(-10);
    expect(surfaceGeom.csmElevationDeg).toBeLessThan(40);
    expect(surfaceGeom.radarLocked).toBe(true);
  });

  it("solves universal-variable Lambert transfers (< 1 m 2-body propagation) across short-way, long-way, and hyperbolic regimes", () => {
    const orbitNormal: Vec3 = [0, 0, -1]; // Retrograde lunar equatorial plane
    const r1 = MOON_RADIUS + 82_200;
    const r2 = MOON_RADIUS + 110_000;
    const r1Vec: Vec3 = [r1, 0, 0];

    const pointAtRetroAngle = (rad: number, radius: number): Vec3 => [
      radius * Math.cos(-rad),
      radius * Math.sin(-rad),
      0,
    ];

    // 1. Short-way elliptic 30 deg & 130 deg transfers
    for (const { deg, tofSec } of [
      { deg: 30, tofSec: 590 },
      { deg: 130, tofSec: 2_560 },
    ]) {
      const r2Vec = pointAtRetroAngle(deg * DEG_TO_RAD, r2);
      const sol = solveLambertUniversalMci(r1Vec, r2Vec, tofSec, orbitNormal, MOON_MU);
      expect(sol).not.toBeNull();
      const prop = stepMciOrbitalBody(
        r1Vec,
        sol!.v1,
        tofSec,
        EQUATORIAL_MOON_PLANE,
        false,
        ZERO_VEC3,
        2.0
      );
      expect(vecDistance(prop.posMciM, r2Vec)).toBeLessThan(1.0);
      expect(vecDistance(prop.velMciMps, sol!.v2)).toBeLessThan(0.01);
    }

    // 2. Long-way elliptic 230 deg transfer
    const r2Long = pointAtRetroAngle(230 * DEG_TO_RAD, r2);
    const tofLong = 4_600;
    const solLong = solveLambertUniversalMci(r1Vec, r2Long, tofLong, orbitNormal, MOON_MU);
    expect(solLong).not.toBeNull();
    const propLong = stepMciOrbitalBody(
      r1Vec,
      solLong!.v1,
      tofLong,
      EQUATORIAL_MOON_PLANE,
      false,
      ZERO_VEC3,
      2.0
    );
    expect(vecDistance(propLong.posMciM, r2Long)).toBeLessThan(1.0);
    expect(vecDistance(propLong.velMciMps, solLong!.v2)).toBeLessThan(0.01);

    // 3. Fast short-way hyperbolic transfer (60 deg in 420 s -> positive orbital energy!)
    const r2Hyp = pointAtRetroAngle(60 * DEG_TO_RAD, r2);
    const tofHyp = 420;
    const solHyp = solveLambertUniversalMci(r1Vec, r2Hyp, tofHyp, orbitNormal, MOON_MU);
    expect(solHyp).not.toBeNull();
    const hypEnergy = 0.5 * vecNorm(solHyp!.v1) ** 2 - MOON_MU / r1;
    expect(hypEnergy).toBeGreaterThan(0);
    const propHyp = stepMciOrbitalBody(
      r1Vec,
      solHyp!.v1,
      tofHyp,
      EQUATORIAL_MOON_PLANE,
      false,
      ZERO_VEC3,
      1.0
    );
    expect(vecDistance(propHyp.posMciM, r2Hyp)).toBeLessThan(1.0);

    // 4. Degenerate / invalid geometries return null cleanly
    expect(solveLambertUniversalMci(r1Vec, r1Vec, 1_000, orbitNormal, MOON_MU)).toBeNull(); // 0 deg
    expect(solveLambertUniversalMci(r1Vec, [-r2, 0, 0], 3_000, orbitNormal, MOON_MU)).toBeNull(); // 180 deg
    expect(solveLambertUniversalMci(r1Vec, r2Hyp, 0, orbitNormal, MOON_MU)).toBeNull();
    expect(solveLambertUniversalMci(r1Vec, r2Hyp, 500, orbitNormal, -MOON_MU)).toBeNull();
    expect(solveLambertUniversalMci(r1Vec, r2Hyp, 500, [Number.NaN, 0, -1], MOON_MU)).toBeNull();
    expect(solveLambertUniversalMci(r1Vec, r2Hyp, 500, ZERO_VEC3, MOON_MU)).toBeNull();
  });

  it("preserves exact landed state, GET, propellants, and Descent Stage mass in resetFromExactLandedState", () => {
    const descentEngine = new LmPhysicsEngine("FINAL_HOVER");
    const landedSnap = descentEngine.getSnapshot();
    const ascentEngine = new LmAscentPhysicsEngine("ASCENT_FULL");

    const apsCarriedKg = 2_319;
    const rcsCarriedKg = 214.625;
    const expectedResidualDpsKg =
      landedSnap.propellant.dpsFuelKg + landedSnap.propellant.dpsOxidizerKg;

    const handedSnap = ascentEngine.resetFromExactLandedState({
      landedState: landedSnap,
      lmApsPropKg: apsCarriedKg,
      lmRcsPropKg: rcsCarriedKg,
      missionTimeSec: landedSnap.missionTimeSec,
      getSec: landedSnap.getSec,
    });

    expect(ascentEngine.isStaged()).toBe(false);
    expect(vecDistance(handedSnap.positionEnuM, landedSnap.positionEnuM)).toBeLessThan(1e-12);
    expect(quatAbsDot(handedSnap.attitude, landedSnap.attitude)).toBeGreaterThan(1 - 1e-12);
    expect(handedSnap.getSec).toBe(landedSnap.getSec);
    expect(ascentEngine.getApsPropellantKg()).toBe(apsCarriedKg);
    expect(ascentEngine.getRcsPropellantKg()).toBe(rcsCarriedKg);
    expect(ascentEngine.getDescentStagePosEnuM()).toEqual(landedSnap.positionEnuM);
    // Pre-staging total mass includes Descent Stage dry mass + residual DPS propellant left on surface
    expect(handedSnap.mass.totalMassKg).toBeCloseTo(
      LM_ASCENT_SPEC.dryMassKg +
        LM_ASCENT_SPEC.descentStageLeftBehindDryMassKg +
        expectedResidualDpsKg +
        apsCarriedKg +
        rcsCarriedKg,
      4
    );

    // Firing pyrotechnic bolts drops Descent Stage dry + residual DPS mass immediately and freezes site pos
    const afterStage = ascentEngine.step(0.05, {
      fireStagingBolts: true,
      apsArmed: true,
      apsIgnited: false,
      rcsChannel5: 0,
      rcsChannel6: 0,
    });
    expect(afterStage.staged).toBe(true);
    expect(afterStage.state.mass.totalMassKg).toBeCloseTo(
      LM_ASCENT_SPEC.dryMassKg + apsCarriedKg + rcsCarriedKg,
      4
    );
    expect(
      vecDistance(afterStage.descentStagePosEnuM as Vec3, landedSnap.positionEnuM)
    ).toBeLessThan(1e-12);
  });

  it("converges computeLunarLiftoffWindowSec across full 0..360 deg phase sweep for both immediate and 21.5h stays", () => {
    const plane = createApollo11InclinedMoonPlane();
    const siteEpochLonRad = 0.3;
    const tCurSec = 370_000;
    const rCsm = MOON_RADIUS + 110_000;
    const vCsm = Math.sqrt(MOON_MU / rCsm);
    const siteEnu: Vec3 = [0, 0, -FOOTPAD_Z_BODY_M];

    for (const minStaySec of [0, 77_400]) {
      for (const phaseDeg of [0, 45, 90, 135, 180, 225, 270, 315]) {
        const lon = siteEpochLonRad + phaseDeg * DEG_TO_RAD;
        const csmPos: Vec3 = [
          rCsm * (Math.cos(lon) * plane.basisX[0] + Math.sin(lon) * plane.basisY[0]),
          rCsm * (Math.cos(lon) * plane.basisX[1] + Math.sin(lon) * plane.basisY[1]),
          rCsm * (Math.cos(lon) * plane.basisX[2] + Math.sin(lon) * plane.basisY[2]),
        ];
        const csmVel: Vec3 = [
          vCsm * (Math.sin(lon) * plane.basisX[0] - Math.cos(lon) * plane.basisY[0]),
          vCsm * (Math.sin(lon) * plane.basisX[1] - Math.cos(lon) * plane.basisY[1]),
          vCsm * (Math.sin(lon) * plane.basisX[2] - Math.cos(lon) * plane.basisY[2]),
        ];

        const plan = computeLunarLiftoffWindowSec(
          siteEnu,
          csmPos,
          csmVel,
          tCurSec,
          plane,
          siteEpochLonRad,
          { minStaySec, targetLeadPhaseDeg: 14.5 }
        );
        expect(plan.waitDurationSec).toBeGreaterThanOrEqual(minStaySec - 1e-6);
        expect(plan.waitDurationSec).toBeLessThan(minStaySec + 8_000);
        expect(Math.abs(plan.csmPhaseAtLiftoffDeg - 14.5)).toBeLessThan(0.15);
      }
    }
  });

  it("handles negative-relief terrain LOS, piecewise-continuous TPF gates, and guards all NaN/degenerate inputs", () => {
    // 1. Negative-relief lunar terrain (r = MOON_RADIUS - 500 m): overhead CSM clear, behind-limb occulted
    const rLow = MOON_RADIUS - 500;
    const rCsm = MOON_RADIUS + 110_000;
    expect(isLunarLosClear([rLow, 0, 0], [rCsm, 0, 0])).toBe(true); // Directly overhead
    expect(isLunarLosClear([rLow, 0, 0], [rLow, 0, 0])).toBe(true); // Zero-length valid point
    expect(isLunarLosClear([rLow, 0, 0], [-rCsm, 0, 0])).toBe(false); // Opposite side of Moon
    expect(
      isLunarLosClear(
        [rLow, 0, 0],
        [rCsm * Math.cos(40 * DEG_TO_RAD), rCsm * Math.sin(40 * DEG_TO_RAD), 0]
      )
    ).toBe(false); // Beyond geometric horizon (~20 deg)

    // 2. Piecewise continuity of TPF braking schedule at every gate boundary (5, 30, 150, 500, 1500 m)
    const csmPos: Vec3 = [rCsm, 0, 0];
    const csmVel: Vec3 = [0, -Math.sqrt(MOON_MU / rCsm), 0];
    for (const boundaryM of [5, 30, 150, 500, 1_500]) {
      const below = computeTpfBrakingDeltaVMci(
        [rCsm, boundaryM - 1e-3, 0],
        csmVel,
        csmPos,
        csmVel
      ).targetClosureSpeedMps;
      const above = computeTpfBrakingDeltaVMci(
        [rCsm, boundaryM + 1e-3, 0],
        csmVel,
        csmPos,
        csmVel
      ).targetClosureSpeedMps;
      expect(Math.abs(above - below)).toBeLessThan(0.01);
    }

    // 3. NaN / Infinity / zero-brakeAccel domain guards across all guidance & targeting APIs
    const nanVec: Vec3 = [Number.NaN, Number.POSITIVE_INFINITY, Number.NEGATIVE_INFINITY];
    const nanQuat: Quat = [Number.NaN, Number.POSITIVE_INFINITY, 0, 0];

    const steer = computeP12AscentSteering(nanVec, nanVec, Number.NaN, Number.NaN, {
      targetOrbitNormalEnu: nanVec,
    });
    expect(Number.isFinite(steer.velocityToGoMps)).toBe(true);
    expect(Number.isFinite(steer.timeToCutoffSec)).toBe(true);
    expect(Number.isFinite(steer.commandedThrustDirEnu[0])).toBe(true);

    const rcsBad = computeAscentRcsChannelWords(nanQuat, nanVec, IDENTITY_QUAT, {
      brakeAccelRadPerSec2: 0,
      deadbandRad: Number.NaN,
      rateDeadbandRadPerSec: Number.NEGATIVE_INFINITY,
    });
    expect(Number.isFinite(rcsBad.attitudeErrorRad[0])).toBe(true);
    expect(Number.isFinite(rcsBad.attitudeErrorRad[1])).toBe(true);
    expect(Number.isFinite(rcsBad.attitudeErrorRad[2])).toBe(true);
    expect(rcsBad.rcsChannel5).toBeGreaterThanOrEqual(0);
    expect(rcsBad.rcsChannel6).toBeGreaterThanOrEqual(0);

    const liftoff = computeLunarLiftoffWindowSec(
      nanVec,
      nanVec,
      nanVec,
      Number.NaN,
      EQUATORIAL_MOON_PLANE,
      Number.NaN
    );
    expect(Number.isFinite(liftoff.tLiftoffSec)).toBe(true);
    expect(Number.isFinite(liftoff.csmPhaseAtLiftoffDeg)).toBe(true);

    const geom = computeRendezvousGeometryMci(nanVec, nanVec, nanVec, nanVec);
    expect(Number.isFinite(geom.csmRangeM)).toBe(true);
    expect(Number.isFinite(geom.csmElevationDeg)).toBe(true);

    const csi = computeCsiBurnPlanMci(nanVec, nanVec, nanVec, nanVec);
    expect(Number.isFinite(csi.deltaVMagMps)).toBe(true);

    const cdh = computeCdhBurnPlanMci(nanVec, nanVec, nanVec, nanVec);
    expect(Number.isFinite(cdh.deltaVMagMps)).toBe(true);

    const tpi = computeTpiBurnPlanMci(
      nanVec,
      nanVec,
      nanVec,
      nanVec,
      EQUATORIAL_MOON_PLANE,
      Number.NaN
    );
    expect(Number.isFinite(tpi.deltaVMagMps)).toBe(true);

    const mc = computeMidcourseRendezvousTrimMci(nanVec, nanVec, nanVec, nanVec, Number.NaN);
    expect(Number.isFinite(mc.deltaVMagMps)).toBe(true);

    const tpf = computeTpfBrakingDeltaVMci(nanVec, nanVec, nanVec, nanVec);
    expect(Number.isFinite(tpf.deltaVMagMps)).toBe(true);

    const lambertNull = solveLambertUniversalMci(nanVec, nanVec, -10, [0, 0, -1]);
    expect(lambertNull).toBeNull();

    // Ensure LmAscentPhysicsEngine survives non-positive dt and non-finite inputs
    const eng = new LmAscentPhysicsEngine("ASCENT_FULL");
    const r0 = eng.step(-5);
    expect(Number.isFinite(r0.state.altitudeM)).toBe(true);
    const rNan = eng.step(Number.NaN);
    expect(Number.isFinite(rNan.state.altitudeM)).toBe(true);
    expect(rNan.state.positionEnuM[2]).toBe(r0.state.positionEnuM[2]);
  });
});
