import { describe, expect, it } from "vitest";
import {
  AgcChannelIds,
  CM_REENTRY_SPEC,
  DEG_TO_RAD,
  EARTH_OMEGA,
  ZERO_VEC3,
  type Quat,
  type ReentryScenarioPreset,
  type Vec3,
} from "../contracts";
import {
  buildCmEntryAttitudeEnu,
  CmReentryPhysicsEngine,
  createInitialCmRcsJets,
  evaluateCmAerodynamics,
  evaluateStagnationHeating,
  extractCmBankAngleRad,
} from "./reentryPhysics";
import { flightPlanPad, returnCheckpoint } from "../mission-control";
import {
  eciToRecoveryEnu,
  predictEntryInterfaceEci,
  RECOVERY_GRAVITY_FRAME,
  recoveryEnuToEci,
  simulateFiniteSpsBurnEci,
} from "./teiTargeting";
import {
  eulerZYXToQuat,
  quatInvRotateVec,
  vecAdd,
  vecDistance,
  vecDot,
  vecNormalize,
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

  it("rolls only while the CMC holds a jet valve open, and burns propellant for it", () => {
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
    const roll = (step: ReturnType<typeof cm.step>) => step.state.angularVelocityBodyRadPerSec[2];
    const still = cm.step(1);
    expect(Math.abs(roll(still))).toBeLessThan(1e-3);
    expect(still.reentry.cmRcsPropellantKg).toBe(entry.cmRcsPropellantKg);

    const jets = createInitialCmRcsJets().filter((j) => j.channel === AgcChannelIds.CHAN_ROLLJETS);
    const rates = jets.map((jet) => {
      const before = roll(cm.step(0));
      return roll(cm.step(0.5, { rollJets: jet.bitMask })) - before;
    });
    expect(rates.some((rate) => rate > 0.01)).toBe(true);
    expect(rates.some((rate) => rate < -0.01)).toBe(true);
    expect(cm.step(0).reentry.cmRcsPropellantKg).toBeLessThan(entry.cmRcsPropellantKg);
  });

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
      rollJets: 0o77777,
      pitchYawJets: 0o77777,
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

  it("starts each return checkpoint where it should, and drops CHUTES_SPLASHDOWN into the sea", () => {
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

        // Without a computer to steer it the entry goes nowhere useful: `entryGuidance.test.ts`.
        if (preset === "ENTRY_INTERFACE") continue;
        let stepRes = eng.step(0.1);
        for (let i = 0; i < 3_000 && !stepRes.reentry.splashedDown; i++) {
          stepRes = eng.step(0.4);
        }
        expect(stepRes.reentry.splashedDown).toBe(true);
        expect(stepRes.reentry.splashdownSpeedMps!).toBeGreaterThanOrEqual(8.5);
        expect(stepRes.reentry.splashdownSpeedMps!).toBeLessThanOrEqual(10.0);
      }
    }
  }, 30_000);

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

    const engine = new CmReentryPhysicsEngine();
    const stepBad = engine.step(Number.NaN, { rollJets: Number.NaN });
    assertFiniteVec3(stepBad.state.positionEnuM);
    expect(Number.isFinite(stepBad.reentry.earthAltitudeM)).toBe(true);

    // Zero-dt step returns cleanly
    const stepZero = engine.step(0);
    expect(vecDot(stepZero.pipaDeltaPulses, stepZero.pipaDeltaPulses)).toBe(0);
  });
});
