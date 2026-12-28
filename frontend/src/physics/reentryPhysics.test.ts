import { describe, expect, it } from "vitest";
import {
  CM_REENTRY_SPEC,
  DEG_TO_RAD,
  EARTH_OMEGA,
  EARTH_RADIUS,
  IDENTITY_QUAT,
  MOON_MU,
  MOON_RADIUS,
  ZERO_VEC3,
  type Quat,
  type ReentryScenarioPreset,
  type Vec3,
} from "../contracts";
import {
  createApollo11InclinedMoonPlane,
  EQUATORIAL_MOON_PLANE,
  getMoonStateInPlaneEci,
} from "./ephemeris";
import {
  buildCmEntryAttitudeEnu,
  CmReentryPhysicsEngine,
  computeCmcEntryBankAngle,
  evaluateCmAerodynamics,
  evaluateStagnationHeating,
  extractCmBankAngleRad,
  predictRemainingEntryRangeM,
} from "./reentryPhysics";
import {
  computeReturnMccDeltaVEci,
  computeTeiBurnPlanMci,
  createDefaultPacificRecoverySite,
  createRecoveryGravityFrame,
  createReturnRecoverySiteFromEntryEci,
  createTeiPresetInitialCondition,
  eciToRecoveryEnu,
  getRecoveryEnuBasisEci,
  NOMINAL_ENTRY_DOWNRANGE_ARC_M,
  predictEntryInterfaceEci,
  propagateReturn3BodyEci,
  recoveryEnuToEci,
  simulateFiniteSpsBurnEci,
} from "./teiTargeting";
import {
  eulerZYXToQuat,
  mat3MulVec,
  quatInvRotateVec,
  vecAdd,
  vecCross,
  vecDistance,
  vecDot,
  vecNorm,
  vecNormalize,
  vecScale,
  vecSub,
} from "./vecMath";

function quatDotAbs(a: Quat, b: Quat): number {
  return Math.abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]);
}

function assertFiniteVec3(v: Vec3): void {
  expect(Number.isFinite(v[0])).toBe(true);
  expect(Number.isFinite(v[1])).toBe(true);
  expect(Number.isFinite(v[2])).toBe(true);
}

describe("Stage 5: TEI Targeting, Rotating-Earth Recovery Frame & CM-107 Reentry Physics", () => {
  it("preserves exact orthonormal round-trip precision for eciToRecoveryEnu <-> recoveryEnuToEci", () => {
    const sites = [
      createDefaultPacificRecoverySite(CM_REENTRY_SPEC.apollo11EiGetOffsetSec),
      createReturnRecoverySiteFromEntryEci(
        [4_200_000, -4_800_000, 1_200_000],
        [7_400, 7_600, -2_800],
        702_185
      ),
    ];

    const sampleTimes = [0, 12_345.6, 487_422, 702_185, 703_000];
    const samplePosEci: Vec3 = [4_510_123.45, -4_480_987.65, 1_312_456.78];
    const sampleVelEci: Vec3 = [7_123.456, 7_890.123, -2_345.678];
    const sampleAtt: Quat = eulerZYXToQuat(0.42, -0.61, 1.23);

    for (const site of sites) {
      for (const tSec of sampleTimes) {
        const enu = eciToRecoveryEnu(samplePosEci, sampleVelEci, sampleAtt, tSec, site);
        const back = recoveryEnuToEci(
          enu.positionEnuM,
          enu.velocityEnuMps,
          enu.attitudeEnu,
          tSec,
          site
        );

        expect(vecDistance(back.positionEciM, samplePosEci)).toBeLessThan(1e-6);
        expect(vecDistance(back.velocityEciMps, sampleVelEci)).toBeLessThan(1e-9);
        expect(quatDotAbs(back.attitudeEci, sampleAtt)).toBeGreaterThan(1 - 1e-12);
      }
    }
  });

  it("models CM-107 aerodynamics, Sutton-Graves + radiative heating, and bank-angle extraction cleanly", () => {
    const hyper = evaluateCmAerodynamics(28, 0, 0);
    expect(hyper.cd).toBeCloseTo(CM_REENTRY_SPEC.hypersonicCd, 4);
    expect(hyper.cl).toBeCloseTo(CM_REENTRY_SPEC.hypersonicCl, 4);
    expect(hyper.liftToDrag).toBeCloseTo(0.3, 3);

    const subsonic = evaluateCmAerodynamics(0.3, 0, 0);
    expect(subsonic.cd).toBeCloseTo(CM_REENTRY_SPEC.subsonicCd, 2);

    const drogue = evaluateCmAerodynamics(0.35, 1, 0);
    expect(drogue.cdAreaM2).toBeGreaterThan(CM_REENTRY_SPEC.drogueCdAreaM2);
    expect(drogue.liftToDrag).toBe(0);

    const mains = evaluateCmAerodynamics(0.03, 0, 1);
    expect(mains.cdAreaM2).toBeGreaterThan(1_000);
    expect(mains.liftToDrag).toBe(0);

    // Sutton-Graves convective + radiative heating at lunar return speed vs vacuum
    const vacHeat = evaluateStagnationHeating(0, 11_000);
    expect(vacHeat.totalWcm2).toBe(0);

    const peakHeat = evaluateStagnationHeating(5.5e-4, 9_800);
    expect(peakHeat.convectiveWcm2).toBeGreaterThan(150);
    expect(peakHeat.radiativeWcm2).toBeGreaterThan(20);
    expect(peakHeat.totalWcm2).toBeGreaterThan(200);
    expect(peakHeat.totalWcm2).toBeLessThan(650);

    // Bank-angle construction -> extraction round-trip across quadrants
    const site = createDefaultPacificRecoverySite();
    const gf = createRecoveryGravityFrame(site);
    const pos: Vec3 = [-1_800_000, 0, -250_000];
    const vel: Vec3 = [9_800, 400, -800];
    for (const deg of [-145, -90, -35, 0, 42, 90, 138]) {
      const rad = deg * DEG_TO_RAD;
      const q = buildCmEntryAttitudeEnu(pos, vel, rad, 22 * DEG_TO_RAD, gf);
      const extracted = extractCmBankAngleRad(pos, vel, q, gf);
      expect(extracted).toBeCloseTo(rad, 5);
    }
  });

  it("executes COMPLETE ZERO-RESET RETURN CHAIN from 102 km lunar orbit through TEI, 60h Coast, MCC-5, SM Jettison, Lifting Entry, Chutes & Splashdown", () => {
    for (const moonPlane of [EQUATORIAL_MOON_PLANE, createApollo11InclinedMoonPlane()]) {
      // 1. Live 102 x 102 km circular retrograde lunar orbit CSM-107 Columbia with 5,600 kg SPS prop
      const t0 = CM_REENTRY_SPEC.apollo11TeiGetOffsetSec - 900;
      const rLunar = MOON_RADIUS + 102_000;
      const vLunar = Math.sqrt(MOON_MU / rLunar);
      const posMci0 = vecScale(moonPlane.basisX, rLunar);
      const velMci0 = vecScale(moonPlane.basisY, -vLunar);
      const spsProp0 = 5_600;
      const smRcsProp0 = 480;

      // 2. Solve exact far-side TEI burn plan
      const teiPlan = computeTeiBurnPlanMci(posMci0, velMci0, t0, moonPlane, spsProp0, smRcsProp0);
      expect(teiPlan.deltaVMps).toBeGreaterThan(860);
      expect(teiPlan.deltaVMps).toBeLessThan(1_080);
      expect(teiPlan.burnDurationSec).toBeGreaterThan(125);
      expect(teiPlan.burnDurationSec).toBeLessThan(185);
      expect(teiPlan.estimatedSpsPropRemainingKg).toBeGreaterThan(500);
      expect(teiPlan.predictedTransitSec).toBeGreaterThan(50 * 3600);
      expect(teiPlan.predictedTransitSec).toBeLessThan(72 * 3600);
      expect(teiPlan.predictedVacuumPerigeeAltM).toBeGreaterThan(15_000);
      expect(teiPlan.predictedVacuumPerigeeAltM).toBeLessThan(70_000);

      // 3. Coast in lunar orbit to exact TEI ignition time (zero resets!)
      const moon0 = getMoonStateInPlaneEci(t0, moonPlane);
      const preIgn = propagateReturn3BodyEci(
        vecAdd(moon0.positionEciM, posMci0),
        vecAdd(moon0.velocityEciMps, velMci0),
        t0,
        teiPlan.coastToIgnSec,
        moonPlane
      );

      // 4. Execute REAL finite-thrust AJ10-137 SPS TEI burn (burning real carried propellant)
      const postTei = simulateFiniteSpsBurnEci(
        preIgn.pos,
        preIgn.vel,
        preIgn.t,
        spsProp0,
        teiPlan.deltaVMps,
        moonPlane,
        smRcsProp0
      );
      expect(postTei.spsPropUsedKg).toBeGreaterThan(4_000);
      expect(postTei.spsPropRemainingKg).toBeGreaterThan(500);

      // 5. Coast ~24 h into Transearth Coast under 3-body gravity
      const coast24h = propagateReturn3BodyEci(
        postTei.posEciM,
        postTei.velEciMps,
        postTei.tEndSec,
        24 * 3600,
        moonPlane
      );

      // 6. Solve & execute REAL finite-thrust MCC-5 trim targeting -6.48 deg EI corridor
      const mcc = computeReturnMccDeltaVEci(
        coast24h.pos,
        coast24h.vel,
        coast24h.t,
        moonPlane,
        CM_REENTRY_SPEC.targetEntryGammaDeg
      );
      expect(mcc.deltaVMagMps).toBeLessThan(50);
      expect(mcc.predictedEntryGammaDeg).not.toBeNull();
      expect(
        Math.abs((mcc.predictedEntryGammaDeg ?? 0) - CM_REENTRY_SPEC.targetEntryGammaDeg)
      ).toBeLessThan(0.15);

      const postMcc =
        mcc.deltaVMagMps > 0.02
          ? simulateFiniteSpsBurnEci(
              coast24h.pos,
              coast24h.vel,
              coast24h.t,
              postTei.spsPropRemainingKg,
              mcc.deltaVMagMps,
              moonPlane,
              smRcsProp0,
              undefined,
              vecScale(mcc.deltaVEciMps, 1 / mcc.deltaVMagMps)
            )
          : {
              posEciM: coast24h.pos,
              velEciMps: coast24h.vel,
              tEndSec: coast24h.t,
              spsPropRemainingKg: postTei.spsPropRemainingKg,
            };
      expect(postMcc.spsPropRemainingKg).toBeGreaterThan(450);

      // 7. Propagate continuously to exact 121.92 km Entry Interface (after SM jettison)
      const predEi = predictEntryInterfaceEci(
        postMcc.posEciM,
        postMcc.velEciMps,
        postMcc.tEndSec,
        moonPlane
      );
      expect(predEi.reachesEntryInterface).toBe(true);
      expect(predEi.isProgradeEarthArrival).toBe(true);
      expect(predEi.entryTimeSec).not.toBeNull();
      expect(predEi.entryPosEciM).not.toBeNull();
      expect(predEi.entryVelEciMps).not.toBeNull();
      expect(predEi.entrySpeedMps ?? 0).toBeGreaterThan(10_800);
      expect(predEi.entrySpeedMps ?? 0).toBeLessThan(11_250);
      expect(
        Math.abs((predEi.entryGammaDeg ?? 0) - CM_REENTRY_SPEC.targetEntryGammaDeg)
      ).toBeLessThan(0.25);

      const eiPosEci = predEi.entryPosEciM!;
      const eiVelEci = predEi.entryVelEciMps!;
      const eiTimeSec = predEi.entryTimeSec!;

      // Verify exact Entry Interface altitude (121.92 km +- 25 m)
      expect(
        Math.abs(vecNorm(eiPosEci) - (EARTH_RADIUS + CM_REENTRY_SPEC.entryInterfaceAltM))
      ).toBeLessThan(25);

      // 8. Exact zero-reset EARTH_INERTIAL -> EARTH_RECOVERY_ENU handoff into CmReentryPhysicsEngine
      const recoverySite = createReturnRecoverySiteFromEntryEci(eiPosEci, eiVelEci, eiTimeSec);
      const gf = createRecoveryGravityFrame(recoverySite);
      const enuCheck = eciToRecoveryEnu(eiPosEci, eiVelEci, IDENTITY_QUAT, eiTimeSec, recoverySite);
      const initAttEnu = buildCmEntryAttitudeEnu(
        enuCheck.positionEnuM,
        enuCheck.velocityEnuMps,
        0,
        CM_REENTRY_SPEC.trimAngleOfAttackDeg * DEG_TO_RAD,
        gf
      );
      const initAttEci = recoveryEnuToEci(
        enuCheck.positionEnuM,
        enuCheck.velocityEnuMps,
        initAttEnu,
        eiTimeSec,
        recoverySite
      ).attitudeEci;

      const engine = new CmReentryPhysicsEngine();
      engine.resetFromExactEntryState(
        eiPosEci,
        eiVelEci,
        initAttEci,
        ZERO_VEC3,
        eiTimeSec,
        eiTimeSec,
        CM_REENTRY_SPEC.cmRcsPropellantKg,
        recoverySite,
        postMcc.spsPropRemainingKg
      );

      // Verify zero-reset handoff continuity back to ECI (< 1e-6 m, < 1e-9 m/s)
      const snap0 = engine.getSnapshot();
      const roundTripEci = recoveryEnuToEci(
        snap0.state.positionEnuM,
        snap0.state.velocityEnuMps,
        snap0.state.attitude,
        eiTimeSec,
        recoverySite
      );
      expect(vecDistance(roundTripEci.positionEciM, eiPosEci)).toBeLessThan(1e-6);
      expect(vecDistance(roundTripEci.velocityEciMps, eiVelEci)).toBeLessThan(1e-9);

      // 9. Fly full 6-DOF lifting entry, blackout, drogues, main chutes & Pacific splashdown
      let sawBlackout = false;
      let blackoutClearedAfterPeak = false;
      let peakHeatFlux = 0;
      let peakShieldTempK = 0;
      let drogueDeployAltM: number | null = null;
      let mainDeployAltM: number | null = null;
      let bankReversalCount = 0;
      let lastBankSign = 0;
      let totalPipaPulses = 0;

      let res = engine.step(0.05);
      for (let step = 0; step < 3_600; step++) {
        const dt = res.reentry.splashedDown ? 0.5 : 0.4;
        res = engine.step(dt);

        assertFiniteVec3(res.state.positionEnuM);
        assertFiniteVec3(res.state.velocityEnuMps);
        expect(Number.isFinite(res.reentry.gLoad)).toBe(true);
        expect(Number.isFinite(res.reentry.heatFluxWcm2)).toBe(true);
        expect(Number.isFinite(res.reentry.heatShieldTempK)).toBe(true);

        totalPipaPulses +=
          Math.abs(res.pipaDeltaPulses[0]) +
          Math.abs(res.pipaDeltaPulses[1]) +
          Math.abs(res.pipaDeltaPulses[2]);

        if (res.reentry.heatFluxWcm2 > peakHeatFlux) peakHeatFlux = res.reentry.heatFluxWcm2;
        if (res.reentry.heatShieldTempK > peakShieldTempK) {
          peakShieldTempK = res.reentry.heatShieldTempK;
        }
        if (res.reentry.commBlackout) {
          sawBlackout = true;
        } else if (sawBlackout && !res.reentry.drogueDeployed) {
          blackoutClearedAfterPeak = true;
        }
        if (res.reentry.drogueDeployed && drogueDeployAltM === null) {
          drogueDeployAltM = res.reentry.earthAltitudeM;
        }
        if (res.reentry.mainChutesDeployed && mainDeployAltM === null) {
          mainDeployAltM = res.reentry.earthAltitudeM;
        }
        if (!res.reentry.drogueDeployed && Math.abs(res.reentry.commandedBankAngleDeg) > 15) {
          const sign = Math.sign(res.reentry.commandedBankAngleDeg);
          if (lastBankSign !== 0 && sign !== lastBankSign) {
            bankReversalCount++;
          }
          lastBankSign = sign;
        }

        if (res.reentry.splashedDown) {
          // Run 8 seconds of ocean settling to confirm stable float
          for (let w = 0; w < 16; w++) {
            res = engine.step(0.5);
          }
          break;
        }
      }

      expect(res.reentry.splashedDown).toBe(true);
      expect(res.phase).toBe("SPLASHDOWN");
      expect(res.reentry.peakGLoad).toBeGreaterThanOrEqual(4.5);
      expect(res.reentry.peakGLoad).toBeLessThanOrEqual(8.5);
      expect(peakHeatFlux).toBeGreaterThan(220);
      expect(peakShieldTempK).toBeGreaterThan(2_200);
      expect(res.reentry.avcoatAblatedKg).toBeGreaterThan(4);
      expect(sawBlackout).toBe(true);
      expect(blackoutClearedAfterPeak).toBe(true);
      expect(res.reentry.commBlackout).toBe(false);
      expect(drogueDeployAltM).not.toBeNull();
      expect(drogueDeployAltM!).toBeLessThanOrEqual(CM_REENTRY_SPEC.drogueDeployAltM + 250);
      expect(drogueDeployAltM!).toBeGreaterThan(CM_REENTRY_SPEC.drogueDeployAltM - 500);
      expect(mainDeployAltM).not.toBeNull();
      expect(mainDeployAltM!).toBeLessThanOrEqual(CM_REENTRY_SPEC.mainDeployAltM + 200);
      expect(mainDeployAltM!).toBeGreaterThan(CM_REENTRY_SPEC.mainDeployAltM - 400);
      expect(res.reentry.splashdownSpeedMps).not.toBeNull();
      expect(res.reentry.splashdownSpeedMps!).toBeGreaterThanOrEqual(8.5);
      expect(res.reentry.splashdownSpeedMps!).toBeLessThanOrEqual(10.0);
      expect(res.reentry.rangeToHornetM).toBeLessThan(30_000);
      expect(res.reentry.cmRcsPropellantKg).toBeLessThan(CM_REENTRY_SPEC.cmRcsPropellantKg);
      expect(res.reentry.cmRcsPropellantKg).toBeGreaterThan(20);
      expect(totalPipaPulses).toBeGreaterThan(100_000);
      expect(bankReversalCount).toBeGreaterThanOrEqual(1);
      // Verify physically realistic vacuumPerigeeTimeSec > entryTimeSec and radial vertical splashdown speed
      expect(predEi.vacuumPerigeeTimeSec).toBeGreaterThan(eiTimeSec + 50);
      expect(predEi.vacuumPerigeeTimeSec).toBeLessThan(eiTimeSec + 600);
      expect(res.state.touchdownVerticalSpeedMps).not.toBeNull();
      expect(res.state.touchdownVerticalSpeedMps!).toBeLessThan(-8.0);
      expect(res.state.touchdownVerticalSpeedMps!).toBeGreaterThan(-10.5);
      // Settled smoothly on Pacific Ocean surface
      expect(Math.abs(res.reentry.earthAltitudeM)).toBeLessThan(3.0);
      expect(res.reentry.earthSpeedMps).toBeLessThan(2.0);
    }
  }, 30_000);

  it("solves TEI cleanly across all lunar-orbit phases including the synodic wrap boundary (110 s before orbit 0 optimum)", () => {
    const plane = EQUATORIAL_MOON_PLANE;
    const rL = MOON_RADIUS + 110_000;
    const vL = Math.sqrt(MOON_MU / rL);
    const tBase = CM_REENTRY_SPEC.apollo11TeiGetOffsetSec - 300;
    const basePlan = computeTeiBurnPlanMci(
      vecScale(plane.basisX, rL),
      vecScale(plane.basisY, -vL),
      tBase,
      plane,
      5_550,
      480
    );
    expect(basePlan.predictedEntryGammaDeg).not.toBeNull();
    expect(
      Math.abs((basePlan.predictedEntryGammaDeg ?? 0) - CM_REENTRY_SPEC.targetEntryGammaDeg)
    ).toBeLessThan(0.35);

    // Explicitly test starting 110 s before orbit 0's optimum (forcing wrap to orbit 1) plus 4 quadrant phases
    const moonBase = getMoonStateInPlaneEci(tBase, plane);
    const baseEciPos = vecAdd(moonBase.positionEciM, vecScale(plane.basisX, rL));
    const baseEciVel = vecAdd(moonBase.velocityEciMps, vecScale(plane.basisY, -vL));
    const wrapStartOffset = Math.max(0, basePlan.coastToIgnSec - 110);
    const wrapState = propagateReturn3BodyEci(
      baseEciPos,
      baseEciVel,
      tBase,
      wrapStartOffset,
      plane
    );
    const moonWrap = getMoonStateInPlaneEci(wrapState.t, plane);
    const wrapPlan = computeTeiBurnPlanMci(
      vecSub(wrapState.pos, moonWrap.positionEciM),
      vecSub(wrapState.vel, moonWrap.velocityEciMps),
      wrapState.t,
      plane,
      5_550,
      480
    );
    expect(wrapPlan.predictedEntryGammaDeg).not.toBeNull();
    expect(
      Math.abs((wrapPlan.predictedEntryGammaDeg ?? 0) - CM_REENTRY_SPEC.targetEntryGammaDeg)
    ).toBeLessThan(0.35);
    expect(wrapPlan.predictedVacuumPerigeeAltM).toBeGreaterThan(15_000);
    expect(wrapPlan.predictedVacuumPerigeeAltM).toBeLessThan(70_000);

    for (const angleDeg of [0, 90, 180, 270]) {
      const th = angleDeg * DEG_TO_RAD;
      const posMci = vecAdd(
        vecScale(plane.basisX, rL * Math.cos(th)),
        vecScale(plane.basisY, rL * Math.sin(th))
      );
      // Retrograde velocity (-basisZ angular momentum)
      const velMci = vecAdd(
        vecScale(plane.basisX, vL * Math.sin(th)),
        vecScale(plane.basisY, -vL * Math.cos(th))
      );
      const plan = computeTeiBurnPlanMci(posMci, velMci, tBase, plane, 5_550, 480);
      expect(plan.predictedEntryGammaDeg).not.toBeNull();
      expect(
        Math.abs((plan.predictedEntryGammaDeg ?? 0) - CM_REENTRY_SPEC.targetEntryGammaDeg)
      ).toBeLessThan(0.35);
      expect(plan.estimatedSpsPropRemainingKg).toBeGreaterThan(500);
    }
  }, 30_000);

  it("converges dispersed MCC-5 trajectories (shallow skip-out, steep impact, retrograde arrival) with real finite SPS burns and exact Tsiolkovsky cutoff", () => {
    const plane = EQUATORIAL_MOON_PLANE;
    const coastInit = createTeiPresetInitialCondition("TRANSEARTH_COAST", plane);
    const uRad = vecNormalize(coastInit.positionM);
    const uTrans = vecNormalize(vecCross(plane.basisZ, uRad));

    // Verify exact Tsiolkovsky step cutoff (no 0.005 s overshoot on tiny 0.05 m/s burn)
    const tinyBurn = simulateFiniteSpsBurnEci(
      coastInit.positionM,
      coastInit.velocityMps,
      coastInit.missionTimeSec,
      coastInit.spsPropellantKg,
      0.05,
      plane,
      coastInit.smRcsPropellantKg,
      undefined,
      uTrans
    );
    expect(Math.abs(tinyBurn.achievedDvMps - 0.05)).toBeLessThan(1e-4);

    // 1. Shallow skip-out dispersion (+35 m/s transverse -> misses EI high)
    // 2. Steep impact dispersion (-25 m/s transverse -> steep dive)
    // 3. Retrograde arrival dispersion (large negative transverse -> flips to retrograde Earth approach!)
    const hEarthNow = vecDot(vecCross(coastInit.positionM, coastInit.velocityMps), plane.basisZ);
    const rNow = vecNorm(coastInit.positionM);
    const retroFlipDv = -(hEarthNow / rNow) * 1.45; // pushes h_earth well into negative (retrograde)

    const dispersions: readonly {
      readonly name: string;
      readonly dvPertMps: number;
      readonly expectRetroBefore: boolean;
    }[] = [
      { name: "shallow_skip", dvPertMps: 35, expectRetroBefore: false },
      { name: "steep_impact", dvPertMps: -25, expectRetroBefore: false },
      { name: "retrograde_arrival", dvPertMps: retroFlipDv, expectRetroBefore: true },
    ];

    for (const disp of dispersions) {
      const dispVel = vecAdd(coastInit.velocityMps, vecScale(uTrans, disp.dvPertMps));
      const beforePred = predictEntryInterfaceEci(
        coastInit.positionM,
        dispVel,
        coastInit.missionTimeSec,
        plane
      );
      if (disp.expectRetroBefore) {
        expect(beforePred.isProgradeEarthArrival).toBe(false);
      }

      const mcc = computeReturnMccDeltaVEci(
        coastInit.positionM,
        dispVel,
        coastInit.missionTimeSec,
        plane,
        CM_REENTRY_SPEC.targetEntryGammaDeg
      );
      expect(mcc.deltaVMagMps).toBeGreaterThan(5);
      expect(mcc.predictedEntryGammaDeg).not.toBeNull();
      expect(
        Math.abs((mcc.predictedEntryGammaDeg ?? 0) - CM_REENTRY_SPEC.targetEntryGammaDeg)
      ).toBeLessThan(0.15);

      // Execute REAL finite-thrust AJ10-137 SPS burn (giving extra prop reserve for the extreme retrograde test)
      const availProp = disp.expectRetroBefore ? 2_500 : coastInit.spsPropellantKg;
      const postMcc = simulateFiniteSpsBurnEci(
        coastInit.positionM,
        dispVel,
        coastInit.missionTimeSec,
        availProp,
        mcc.deltaVMagMps,
        plane,
        coastInit.smRcsPropellantKg,
        undefined,
        vecNormalize(mcc.deltaVEciMps)
      );
      const afterPred = predictEntryInterfaceEci(
        postMcc.posEciM,
        postMcc.velEciMps,
        postMcc.tEndSec,
        plane
      );
      expect(afterPred.reachesEntryInterface).toBe(true);
      expect(afterPred.isProgradeEarthArrival).toBe(true);
      expect(
        Math.abs((afterPred.entryGammaDeg ?? 0) - CM_REENTRY_SPEC.targetEntryGammaDeg)
      ).toBeLessThan(0.25);
    }
  }, 30_000);

  it("captures and splashes down safely across the entire Apollo 11 entry corridor (-5.5 deg shallow, -6.48 deg nominal, -7.2 deg steep) with active bank reversals", () => {
    const tEi = CM_REENTRY_SPEC.apollo11EiGetOffsetSec;
    const site = createDefaultPacificRecoverySite(tEi);
    const gf = createRecoveryGravityFrame(site);
    const basis = getRecoveryEnuBasisEci(tEi, site);
    const arcAngle = NOMINAL_ENTRY_DOWNRANGE_ARC_M / EARTH_RADIUS;
    const rEi = EARTH_RADIUS + CM_REENTRY_SPEC.entryInterfaceAltM;
    const posEnuM: Vec3 = [-rEi * Math.sin(arcAngle), 0, rEi * Math.cos(arcAngle) - EARTH_RADIUS];
    const uLocal: Vec3 = [-Math.sin(arcAngle), 0, Math.cos(arcAngle)];
    const tLocal: Vec3 = [Math.cos(arcAngle), 0, Math.sin(arcAngle)];
    const posEciM = vecAdd(basis.originEciM, mat3MulVec(basis.rotMatEnuToEci, posEnuM));
    const uEci = mat3MulVec(basis.rotMatEnuToEci, uLocal);
    const tEci = mat3MulVec(basis.rotMatEnuToEci, tLocal);

    for (const gammaDeg of [-5.5, -6.48, -7.2]) {
      const gammaRad = gammaDeg * DEG_TO_RAD;
      const vInertial = 11_030;
      const velEciMps = vecAdd(
        vecScale(tEci, vInertial * Math.cos(gammaRad)),
        vecScale(uEci, vInertial * Math.sin(gammaRad))
      );
      const enu = eciToRecoveryEnu(posEciM, velEciMps, IDENTITY_QUAT, tEi, site);
      // Offset crossrange slightly (+35 km North) on nominal to verify active lateral bank reversal
      const startPos: Vec3 =
        gammaDeg === -6.48 ? [enu.positionEnuM[0], 35_000, enu.positionEnuM[2]] : enu.positionEnuM;
      const initAtt = buildCmEntryAttitudeEnu(
        startPos,
        enu.velocityEnuMps,
        0,
        CM_REENTRY_SPEC.trimAngleOfAttackDeg * DEG_TO_RAD,
        gf
      );

      const eng = new CmReentryPhysicsEngine({
        missionTimeSec: 0,
        getSec: tEi,
        positionEnuM: startPos,
        velocityEnuMps: enu.velocityEnuMps,
        attitude: initAtt,
        angularVelocityBodyRadPerSec: ZERO_VEC3,
        cmRcsPropellantKg: CM_REENTRY_SPEC.cmRcsPropellantKg,
        recoverySite: site,
      });

      let res = eng.step(0.1);
      let maxAltAfterDive = 0;
      let passedPeakG = false;
      let bankReversals = 0;
      let lastSign = 0;
      for (let i = 0; i < 4_000 && !res.reentry.splashedDown; i++) {
        res = eng.step(0.4);
        if (res.reentry.gLoad > 1.5) passedPeakG = true;
        if (passedPeakG && res.reentry.earthAltitudeM > maxAltAfterDive) {
          maxAltAfterDive = res.reentry.earthAltitudeM;
        }
        if (!res.reentry.drogueDeployed && Math.abs(res.reentry.commandedBankAngleDeg) > 15) {
          const s = Math.sign(res.reentry.commandedBankAngleDeg);
          if (lastSign !== 0 && s !== lastSign) bankReversals++;
          lastSign = s;
        }
      }

      expect(res.reentry.splashedDown).toBe(true);
      // Must never skip back out of the atmosphere above Entry Interface
      expect(maxAltAfterDive).toBeLessThan(CM_REENTRY_SPEC.entryInterfaceAltM);
      expect(res.reentry.splashdownSpeedMps!).toBeGreaterThanOrEqual(8.5);
      expect(res.reentry.splashdownSpeedMps!).toBeLessThanOrEqual(10.0);
      expect(res.reentry.peakGLoad).toBeGreaterThan(2.5);
      expect(res.reentry.peakGLoad).toBeLessThan(11.0);
      if (gammaDeg === -6.48) {
        expect(bankReversals).toBeGreaterThanOrEqual(1);
        expect(res.reentry.rangeToHornetM).toBeLessThan(30_000);
      }
    }
  }, 30_000);

  it("enforces zero RCS thrust when propellant is depleted, monotonic drogueDeployFrac on early deployMains, and exact non-zero omega round-trip in resetFromExactEntryState", () => {
    const eiPreset = createTeiPresetInitialCondition("ENTRY_INTERFACE");

    // 1. Depleted CM-RCS propellant -> zero firing jets & zero phantom torque
    const dryEng = new CmReentryPhysicsEngine({
      missionTimeSec: 0,
      getSec: eiPreset.getSec,
      positionEnuM: eiPreset.positionM,
      velocityEnuMps: eiPreset.velocityMps,
      attitude: eiPreset.attitude,
      angularVelocityBodyRadPerSec: ZERO_VEC3,
      cmRcsPropellantKg: 0,
      recoverySite: eiPreset.recoverySite,
    });
    const dryRes = dryEng.step(0.2, {
      commandedBankAngleRad: Math.PI * 0.5,
      manualRcsTorqueBodyNm: [500, 500, 500],
    });
    expect(dryRes.reentry.cmRcsPropellantKg).toBe(0);
    expect(dryRes.state.rcsJets.every((j) => !j.firing && j.thrustN === 0)).toBe(true);

    // 2. Early deployMains before drogues inflate must NEVER jump drogueDeployFrac upward
    const chutePreset = createTeiPresetInitialCondition("CHUTES_SPLASHDOWN");
    const earlyMainEng = new CmReentryPhysicsEngine({
      missionTimeSec: chutePreset.missionTimeSec,
      getSec: chutePreset.getSec,
      positionEnuM: chutePreset.positionM,
      velocityEnuMps: chutePreset.velocityMps,
      attitude: chutePreset.attitude,
      angularVelocityBodyRadPerSec: ZERO_VEC3,
      cmRcsPropellantKg: chutePreset.cmRcsPropellantKg,
      recoverySite: chutePreset.recoverySite,
    });
    const rEarly = earlyMainEng.step(0.2, { deployMains: true });
    expect(rEarly.reentry.mainChutesDeployed).toBe(true);
    expect(rEarly.reentry.drogueDeployFrac).toBe(0);

    // 3. Non-zero angularVelocityBodyEciRadPerSec round-trip in resetFromExactEntryState
    const site = eiPreset.recoverySite;
    const tEi = CM_REENTRY_SPEC.apollo11EiGetOffsetSec;
    const eciState = recoveryEnuToEci(
      eiPreset.positionM,
      eiPreset.velocityMps,
      eiPreset.attitude,
      tEi,
      site
    );
    const omegaBodyEci: Vec3 = [0.035, -0.022, 0.048];
    const handoffEng = new CmReentryPhysicsEngine();
    handoffEng.resetFromExactEntryState(
      eciState.positionEciM,
      eciState.velocityEciMps,
      eciState.attitudeEci,
      omegaBodyEci,
      tEi,
      tEi,
      CM_REENTRY_SPEC.cmRcsPropellantKg,
      site
    );
    const snap = handoffEng.getSnapshot();
    // Reconstruct inertial body angular rate: omega_eci = omega_enu + R_bodyToEci^T * omega_E
    const omegaEarthBody = quatInvRotateVec(eciState.attitudeEci, [0, 0, EARTH_OMEGA]);
    const reconstructedOmegaEci = vecAdd(snap.state.angularVelocityBodyRadPerSec, omegaEarthBody);
    expect(vecDistance(reconstructedOmegaEci, omegaBodyEci)).toBeLessThan(1e-12);
    // Verify non-zero crossrangeToTargetM reporting on off-track vehicle
    const offTrackEng = new CmReentryPhysicsEngine({
      missionTimeSec: 0,
      getSec: tEi,
      positionEnuM: [eiPreset.positionM[0], 25_000, eiPreset.positionM[2]],
      velocityEnuMps: eiPreset.velocityMps,
      attitude: eiPreset.attitude,
      angularVelocityBodyRadPerSec: ZERO_VEC3,
      cmRcsPropellantKg: CM_REENTRY_SPEC.cmRcsPropellantKg,
      recoverySite: site,
    });
    expect(Math.abs(offTrackEng.getSnapshot().state.crossrangeToTargetM)).toBeGreaterThan(20_000);
  });

  it("constructs calibrated initial conditions for all 5 Stage 5 jump-in presets and flies ENTRY_INTERFACE & CHUTES_SPLASHDOWN to splashdown", () => {
    const presets: readonly ReentryScenarioPreset[] = [
      "TEI_FULL",
      "TRANSEARTH_COAST",
      "SM_JETTISON",
      "ENTRY_INTERFACE",
      "CHUTES_SPLASHDOWN",
    ];

    for (const preset of presets) {
      const init = createTeiPresetInitialCondition(preset);
      expect(init.preset).toBe(preset);
      assertFiniteVec3(init.positionM);
      assertFiniteVec3(init.velocityMps);
      expect(Number.isFinite(init.missionTimeSec)).toBe(true);
      expect(Number.isFinite(init.getSec)).toBe(true);
      expect(Number.isFinite(init.cmRcsPropellantKg)).toBe(true);
      expect(init.cmRcsPropellantKg).toBeGreaterThan(0);

      if (preset === "TEI_FULL") {
        expect(init.frameId).toBe("EARTH_INERTIAL");
        expect(init.teiPlan).not.toBeNull();
        expect(init.spsPropellantKg).toBeGreaterThan(5_000);
      } else if (preset === "TRANSEARTH_COAST") {
        expect(init.frameId).toBe("EARTH_INERTIAL");
        expect(init.lmJettisoned).toBe(true);
        expect(init.smJettisoned).toBe(false);
        expect(init.spsPropellantKg).toBeGreaterThan(500);
      } else if (preset === "SM_JETTISON") {
        expect(init.frameId).toBe("EARTH_INERTIAL");
        expect(init.smJettisoned).toBe(false);
        const pred = predictEntryInterfaceEci(
          init.positionM,
          init.velocityMps,
          init.missionTimeSec
        );
        expect(pred.reachesEntryInterface).toBe(true);
        expect(pred.timeToEntrySec ?? 0).toBeGreaterThan(600);
        expect(pred.timeToEntrySec ?? 0).toBeLessThan(1_200);
        expect(
          Math.abs((pred.entryGammaDeg ?? 0) - CM_REENTRY_SPEC.targetEntryGammaDeg)
        ).toBeLessThan(0.25);
      } else {
        expect(init.frameId).toBe("EARTH_RECOVERY_ENU");
        expect(init.smJettisoned).toBe(true);

        const eng = new CmReentryPhysicsEngine({
          missionTimeSec: init.missionTimeSec,
          getSec: init.getSec,
          positionEnuM: init.positionM,
          velocityEnuMps: init.velocityMps,
          attitude: init.attitude,
          angularVelocityBodyRadPerSec: init.angularVelocityBodyRadPerSec,
          cmRcsPropellantKg: init.cmRcsPropellantKg,
          recoverySite: init.recoverySite,
        });

        let stepRes = eng.step(0.1);
        for (let i = 0; i < 3_000 && !stepRes.reentry.splashedDown; i++) {
          stepRes = eng.step(0.4);
        }
        expect(stepRes.reentry.splashedDown).toBe(true);
        expect(stepRes.reentry.splashdownSpeedMps!).toBeGreaterThanOrEqual(8.5);
        expect(stepRes.reentry.splashdownSpeedMps!).toBeLessThanOrEqual(10.0);
        expect(stepRes.reentry.rangeToHornetM).toBeLessThan(30_000);
        if (preset === "ENTRY_INTERFACE") {
          expect(stepRes.reentry.peakGLoad).toBeGreaterThanOrEqual(4.5);
          expect(stepRes.reentry.peakGLoad).toBeLessThanOrEqual(8.5);
        }
      }
    }
  }, 30_000);

  it("guards every public targeting & reentry function cleanly against NaN / Infinity / degenerate inputs", () => {
    const nanVec: Vec3 = [Number.NaN, Number.POSITIVE_INFINITY, Number.NEGATIVE_INFINITY];
    const site = createReturnRecoverySiteFromEntryEci(nanVec, nanVec, Number.NaN, Number.NaN);
    expect(Number.isFinite(site.latRad)).toBe(true);
    expect(Number.isFinite(site.epochLonRad)).toBe(true);

    const enuBad = eciToRecoveryEnu(nanVec, nanVec, [Number.NaN, 0, 0, 0], Number.NaN, site);
    assertFiniteVec3(enuBad.positionEnuM);
    assertFiniteVec3(enuBad.velocityEnuMps);

    const eciBad = recoveryEnuToEci(nanVec, nanVec, [Number.NaN, 0, 0, 0], Number.NaN, site);
    assertFiniteVec3(eciBad.positionEciM);
    assertFiniteVec3(eciBad.velocityEciMps);

    const predBad = predictEntryInterfaceEci(nanVec, nanVec, Number.NaN);
    expect(predBad.reachesEntryInterface).toBe(false);

    const teiBad = computeTeiBurnPlanMci(
      nanVec,
      nanVec,
      Number.NaN,
      EQUATORIAL_MOON_PLANE,
      Number.NaN
    );
    expect(Number.isFinite(teiBad.tIgnSec)).toBe(true);
    expect(Number.isFinite(teiBad.deltaVMps)).toBe(true);

    const mccBad = computeReturnMccDeltaVEci(nanVec, nanVec, Number.NaN);
    assertFiniteVec3(mccBad.deltaVEciMps);
    expect(mccBad.deltaVMagMps).toBe(0);

    const aeroBad = evaluateCmAerodynamics(Number.NaN, Number.POSITIVE_INFINITY, -5);
    expect(Number.isFinite(aeroBad.cdAreaM2)).toBe(true);
    expect(Number.isFinite(aeroBad.liftToDrag)).toBe(true);

    const heatBad = evaluateStagnationHeating(Number.NaN, Number.POSITIVE_INFINITY, -1);
    expect(heatBad.totalWcm2).toBe(0);

    const rangeBad = predictRemainingEntryRangeM(Number.NaN, Number.NaN, Number.NaN, Number.NaN);
    expect(Number.isFinite(rangeBad.rangeM)).toBe(true);

    const gf = createRecoveryGravityFrame(site);
    const guidBad = computeCmcEntryBankAngle(nanVec, nanVec, Number.NaN, 1, gf);
    expect(Number.isFinite(guidBad.commandedBankAngleRad)).toBe(true);

    const engine = new CmReentryPhysicsEngine();
    const stepBad = engine.step(Number.NaN, { commandedBankAngleRad: Number.NaN });
    assertFiniteVec3(stepBad.state.positionEnuM);
    expect(Number.isFinite(stepBad.reentry.earthAltitudeM)).toBe(true);

    // Zero-dt step returns cleanly
    const stepZero = engine.step(0);
    expect(vecDot(stepZero.pipaDeltaPulses, stepZero.pipaDeltaPulses)).toBe(0);
  });
});
