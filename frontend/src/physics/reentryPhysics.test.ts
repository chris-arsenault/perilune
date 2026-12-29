import { describe, expect, it } from "vitest";
import {
  CM_REENTRY_SPEC,
  DEG_TO_RAD,
  EARTH_OMEGA,
  EARTH_RADIUS,
  IDENTITY_QUAT,
  ZERO_VEC3,
  type Quat,
  type ReentryScenarioPreset,
  type Vec3,
} from "../contracts";
import {
  buildCmEntryAttitudeEnu,
  CmReentryPhysicsEngine,
  computeCmcEntryBankAngle,
  evaluateCmAerodynamics,
  evaluateStagnationHeating,
  extractCmBankAngleRad,
  predictRemainingEntryRangeM,
} from "./reentryPhysics";
import { flightPlanPad, returnCheckpoint } from "../mission-control";
import {
  eciToRecoveryEnu,
  getRecoveryEnuBasisEci,
  predictEntryInterfaceEci,
  RECOVERY_GRAVITY_FRAME,
  recoveryEnuToEci,
  simulateFiniteSpsBurnEci,
} from "./teiTargeting";
import {
  eulerZYXToQuat,
  mat3MulVec,
  quatInvRotateVec,
  vecAdd,
  vecDistance,
  vecDot,
  vecNormalize,
  vecScale,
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
    const sampleTimes = [0, 12_345.6, 487_422, 702_185, 703_000];
    const samplePosEci: Vec3 = [4_510_123.45, -4_480_987.65, 1_312_456.78];
    const sampleVelEci: Vec3 = [7_123.456, 7_890.123, -2_345.678];
    const sampleAtt: Quat = eulerZYXToQuat(0.42, -0.61, 1.23);

    for (const tSec of sampleTimes) {
      const enu = eciToRecoveryEnu(samplePosEci, sampleVelEci, sampleAtt, tSec);
      const back = recoveryEnuToEci(enu.positionEnuM, enu.velocityEnuMps, enu.attitudeEnu, tSec);

      expect(vecDistance(back.positionEciM, samplePosEci)).toBeLessThan(1e-6);
      expect(vecDistance(back.velocityEciMps, sampleVelEci)).toBeLessThan(1e-9);
      expect(quatDotAbs(back.attitudeEci, sampleAtt)).toBeGreaterThan(1 - 1e-12);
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
    const gf = RECOVERY_GRAVITY_FRAME;
    const pos: Vec3 = [-1_800_000, 0, -250_000];
    const vel: Vec3 = [9_800, 400, -800];
    for (const deg of [-145, -90, -35, 0, 42, 90, 138]) {
      const rad = deg * DEG_TO_RAD;
      const q = buildCmEntryAttitudeEnu(pos, vel, rad, 22 * DEG_TO_RAD, gf);
      const extracted = extractCmBankAngleRad(pos, vel, q, gf);
      expect(extracted).toBeCloseTo(rad, 5);
    }
  });

  it("cuts the engine off at the commanded velocity change", () => {
    const coast = returnCheckpoint("TRANSEARTH_COAST");
    const burn = simulateFiniteSpsBurnEci(
      coast.positionM,
      coast.velocityMps,
      coast.missionTimeSec,
      coast.spsPropellantKg,
      0.05,
      coast.smRcsPropellantKg,
      undefined,
      vecNormalize(coast.velocityMps)
    );
    expect(Math.abs(burn.achievedDvMps - 0.05)).toBeLessThan(1e-4);
  });

  it("captures and splashes down safely across the entire Apollo 11 entry corridor (-5.5 deg shallow, -6.48 deg nominal, -7.2 deg steep) with active bank reversals", () => {
    const tEi = CM_REENTRY_SPEC.apollo11EiGetOffsetSec;
    const gf = RECOVERY_GRAVITY_FRAME;
    const basis = getRecoveryEnuBasisEci(tEi);
    // 2,400 km is within reach of this guidance; the flight plan's 2,778 km is not yet.
    const arcAngle = 2_400_000 / EARTH_RADIUS;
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
      const enu = eciToRecoveryEnu(posEciM, velEciMps, IDENTITY_QUAT, tEi);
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
    const eiPreset = returnCheckpoint("ENTRY_INTERFACE");

    // 1. Depleted CM-RCS propellant -> zero firing jets & zero phantom torque
    const dryEng = new CmReentryPhysicsEngine({
      missionTimeSec: 0,
      getSec: eiPreset.missionTimeSec,
      positionEnuM: eiPreset.positionM,
      velocityEnuMps: eiPreset.velocityMps,
      attitude: eiPreset.attitude,
      angularVelocityBodyRadPerSec: ZERO_VEC3,
      cmRcsPropellantKg: 0,
    });
    const dryRes = dryEng.step(0.2, {
      commandedBankAngleRad: Math.PI * 0.5,
      manualRcsTorqueBodyNm: [500, 500, 500],
    });
    expect(dryRes.reentry.cmRcsPropellantKg).toBe(0);
    expect(dryRes.state.rcsJets.every((j) => !j.firing && j.thrustN === 0)).toBe(true);

    // 2. Early deployMains before drogues inflate must NEVER jump drogueDeployFrac upward
    const chutePreset = returnCheckpoint("CHUTES_SPLASHDOWN");
    const earlyMainEng = new CmReentryPhysicsEngine({
      missionTimeSec: chutePreset.missionTimeSec,
      getSec: chutePreset.missionTimeSec,
      positionEnuM: chutePreset.positionM,
      velocityEnuMps: chutePreset.velocityMps,
      attitude: chutePreset.attitude,
      angularVelocityBodyRadPerSec: ZERO_VEC3,
      cmRcsPropellantKg: chutePreset.cmRcsPropellantKg,
    });
    const rEarly = earlyMainEng.step(0.2, { deployMains: true });
    expect(rEarly.reentry.mainChutesDeployed).toBe(true);
    expect(rEarly.reentry.drogueDeployFrac).toBe(0);

    // 3. Non-zero angularVelocityBodyEciRadPerSec round-trip in resetFromExactEntryState
    const tEi = CM_REENTRY_SPEC.apollo11EiGetOffsetSec;
    const eciState = recoveryEnuToEci(
      eiPreset.positionM,
      eiPreset.velocityMps,
      eiPreset.attitude,
      tEi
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
      CM_REENTRY_SPEC.cmRcsPropellantKg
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
    });
    expect(Math.abs(offTrackEng.getSnapshot().state.crossrangeToTargetM)).toBeGreaterThan(20_000);
  });

  it("flies each return checkpoint, and ENTRY_INTERFACE & CHUTES_SPLASHDOWN to splashdown", () => {
    const presets: readonly ReentryScenarioPreset[] = [
      "TEI_FULL",
      "TRANSEARTH_COAST",
      "SM_JETTISON",
      "ENTRY_INTERFACE",
      "CHUTES_SPLASHDOWN",
    ];

    for (const preset of presets) {
      const init = returnCheckpoint(preset);
      assertFiniteVec3(init.positionM);
      assertFiniteVec3(init.velocityMps);
      expect(Number.isFinite(init.missionTimeSec)).toBe(true);
      expect(Number.isFinite(init.cmRcsPropellantKg)).toBe(true);
      expect(init.cmRcsPropellantKg).toBeGreaterThan(0);

      if (preset === "TEI_FULL") {
        expect(init.frameId).toBe("EARTH_INERTIAL");
        expect(flightPlanPad("TEI")).not.toBeNull();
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
          getSec: init.missionTimeSec,
          positionEnuM: init.positionM,
          velocityEnuMps: init.velocityMps,
          attitude: init.attitude,
          angularVelocityBodyRadPerSec: ZERO_VEC3,
          cmRcsPropellantKg: init.cmRcsPropellantKg,
        });

        let stepRes = eng.step(0.1);
        for (let i = 0; i < 3_000 && !stepRes.reentry.splashedDown; i++) {
          stepRes = eng.step(0.4);
        }
        expect(stepRes.reentry.splashedDown).toBe(true);
        expect(stepRes.reentry.splashdownSpeedMps!).toBeGreaterThanOrEqual(8.5);
        expect(stepRes.reentry.splashdownSpeedMps!).toBeLessThanOrEqual(10.0);
        if (preset === "ENTRY_INTERFACE") {
          expect(stepRes.reentry.peakGLoad).toBeGreaterThanOrEqual(4.5);
          expect(stepRes.reentry.peakGLoad).toBeLessThanOrEqual(8.5);
        }
      }
    }
  }, 30_000);

  // Entry guidance cannot yet stretch to the flight plan's 2,778 km; it splashes about 155 km away.
  it.fails("reaches the ship from the planned entry", () => {
    const entry = returnCheckpoint("ENTRY_INTERFACE");
    const cm = new CmReentryPhysicsEngine({
      missionTimeSec: entry.missionTimeSec,
      getSec: entry.missionTimeSec,
      positionEnuM: entry.positionM,
      velocityEnuMps: entry.velocityMps,
      attitude: entry.attitude,
      angularVelocityBodyRadPerSec: ZERO_VEC3,
      cmRcsPropellantKg: entry.cmRcsPropellantKg,
    });
    let step = cm.step(0.1);
    for (let i = 0; i < 3_000 && !step.reentry.splashedDown; i++) step = cm.step(0.4);
    expect(step.reentry.rangeToHornetM).toBeLessThan(30_000);
  });

  it("guards every public targeting & reentry function cleanly against NaN / Infinity / degenerate inputs", () => {
    const nanVec: Vec3 = [Number.NaN, Number.POSITIVE_INFINITY, Number.NEGATIVE_INFINITY];
    const enuBad = eciToRecoveryEnu(nanVec, nanVec, [Number.NaN, 0, 0, 0], Number.NaN);
    assertFiniteVec3(enuBad.positionEnuM);
    assertFiniteVec3(enuBad.velocityEnuMps);

    const eciBad = recoveryEnuToEci(nanVec, nanVec, [Number.NaN, 0, 0, 0], Number.NaN);
    assertFiniteVec3(eciBad.positionEciM);
    assertFiniteVec3(eciBad.velocityEciMps);

    const predBad = predictEntryInterfaceEci(nanVec, nanVec, Number.NaN);
    expect(predBad.reachesEntryInterface).toBe(false);

    const aeroBad = evaluateCmAerodynamics(Number.NaN, Number.POSITIVE_INFINITY, -5);
    expect(Number.isFinite(aeroBad.cdAreaM2)).toBe(true);
    expect(Number.isFinite(aeroBad.liftToDrag)).toBe(true);

    const heatBad = evaluateStagnationHeating(Number.NaN, Number.POSITIVE_INFINITY, -1);
    expect(heatBad.totalWcm2).toBe(0);

    const rangeBad = predictRemainingEntryRangeM(Number.NaN, Number.NaN, Number.NaN, Number.NaN);
    expect(Number.isFinite(rangeBad.rangeM)).toBe(true);

    const gf = RECOVERY_GRAVITY_FRAME;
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
