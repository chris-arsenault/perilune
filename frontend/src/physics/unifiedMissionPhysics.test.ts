import { describe, expect, it } from "vitest";
import {
  CSM_SPEC,
  EARTH_KSC_FRAME_DESCRIPTOR,
  EARTH_MU,
  EARTH_RADIUS,
  MOON_RADIUS,
  RAD_TO_DEG,
  SATURN_V_STAGES,
  ZERO_VEC3,
  localEnuToBodyInertial,
  type LaunchScenarioPreset,
  type LvdcSnapshot,
  type MutableFullVehiclePropellantTree,
  type Quat,
  type Vec3,
} from "../contracts";
import {
  LVDC_ROLL_TORQUE_FULL_SCALE_NM,
  SaturnVLvdc,
  type LvdcLaunchCommand,
  type LvdcLaunchSensors,
} from "../lvdc";
import { CislunarPhysicsEngine } from "./cislunarPhysics";
import { columbiaAt } from "../mission-control";
import {
  eciToKscEnu,
  kscEnuToEci,
  moonInertialToTranquilityEnu,
  tranquilityEnuToMoonInertial,
} from "./ephemeris";
import { getAltitudeAboveDatum, MOON_TRANQUILITY_GRAVITY_FRAME } from "./gravity";
import { LM5_DPS_FUEL_INITIAL_KG, LM5_DPS_OXIDIZER_INITIAL_KG } from "./massProperties";
import {
  SaturnVPhysicsEngine,
  type SaturnVActuatorCommand,
  type SaturnVStepResult,
} from "./saturnVPhysics";
import {
  convertLaunchStateToCislunarInitial,
  convertLunarOrbitToLmInitial,
  createInitialFullPropellantTree,
} from "./unifiedMissionPhysics";
import {
  clamp,
  eulerZYXToQuat,
  quatNormalize,
  vecCross,
  vecDistance,
  vecDot,
  vecNorm,
} from "./vecMath";

function quatAbsDot(a: Quat, b: Quat): number {
  return Math.abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]);
}

function lvdcToSaturnVActuator(cmd: LvdcLaunchCommand, snap: LvdcSnapshot): SaturnVActuatorCommand {
  const rollNorm = clamp(cmd.rcsTorqueCmdBodyNm[2] / LVDC_ROLL_TORQUE_FULL_SCALE_NM, -1, 1);
  return {
    enginesIgnited: cmd.ignited,
    throttleCmd: cmd.throttleCmd,
    centerEngineCutoff: cmd.centerEngineCutoff,
    commandedStage: snap.activeStage,
    jettisonInterstage: cmd.jettisonInterstage,
    jettisonLes: cmd.jettisonLes,
    gimbalPitchRad: cmd.gimbalPitchRad,
    gimbalYawRad: cmd.gimbalYawRad,
    rollTorqueCmd: rollNorm,
  };
}

function buildLaunchSensors(step: SaturnVStepResult): LvdcLaunchSensors {
  return {
    missionTimeSec: step.state.missionTimeSec,
    activeStage: step.launch.activeStage,
    stagePropellantKg: step.launch.stagePropellantKg,
    stagePropellantPct: step.launch.stagePropellantPct,
    attitude: step.state.attitude,
    angularVelocityBodyRadPerSec: step.state.angularVelocityBodyRadPerSec,
    sensedSpecificForceBodyMps2: step.state.imu.sensedAccelBodyMps2,
    holdDownReleased: step.launch.holdDownReleased,
    interstageAttached: step.launch.interstageAttached,
    lesAttached: step.launch.lesAttached,
    centerEngineCutoff: step.launch.centerEngineCutoff,
    engineStopDiscrete: false,
  };
}

describe("Exact Invertible Multi-Body Ephemeris & Rotating Frame Transforms", () => {
  it("round-trips kscEnuToEci <-> eciToKscEnu to < 1e-6 m, < 1e-9 m/s, and < 1e-12 quat dot", () => {
    const times = [0, 161.6, 705.4, 9_846.25, 86_400];
    const samplePos: Vec3 = [1_842_315.25, 612_409.75, -142_310.5];
    const sampleVel: Vec3 = [6_982.45, 2_214.8, 128.35];
    const sampleAtt = eulerZYXToQuat(0.31, -0.84, 1.27);

    for (const t of times) {
      const eci = kscEnuToEci(samplePos, sampleVel, sampleAtt, t);
      const back = eciToKscEnu(eci.positionEciM, eci.velocityEciMps, eci.attitudeEci, t);

      expect(vecDistance(back.positionEnuM, samplePos)).toBeLessThan(1e-6);
      expect(vecDistance(back.velocityEnuMps, sampleVel)).toBeLessThan(1e-9);
      expect(1 - quatAbsDot(back.attitudeEnu, sampleAtt)).toBeLessThan(1e-12);

      // Exact inertial radius & speed invariants match localEnuToBodyInertial
      const inertialRef = localEnuToBodyInertial(samplePos, sampleVel, EARTH_KSC_FRAME_DESCRIPTOR);
      expect(Math.abs(vecNorm(eci.positionEciM) - vecNorm(inertialRef.rInertialM))).toBeLessThan(
        1e-6
      );
      expect(
        Math.abs(vecNorm(eci.velocityEciMps) - vecNorm(inertialRef.vInertialMps))
      ).toBeLessThan(1e-9);
    }
  });

  it("round-trips moonInertialToTranquilityEnu <-> tranquilityEnuToMoonInertial to < 1e-6 m and < 1e-9 m/s", () => {
    const pos: Vec3 = [1_210_000, -1_140_000, 680_000];
    const vel: Vec3 = [910.4, 1_180.2, -520.6];
    const att = quatNormalize(eulerZYXToQuat(-0.42, 0.77, -1.15));
    for (const t of [0, 369_185.5]) {
      const enu = moonInertialToTranquilityEnu(pos, vel, att, t);
      const back = tranquilityEnuToMoonInertial(
        enu.positionEnuM,
        enu.velocityEnuMps,
        enu.attitudeEnu,
        t
      );
      expect(vecDistance(back.positionMciM, pos)).toBeLessThan(1e-6);
      expect(vecDistance(back.velocityMciMps, vel)).toBeLessThan(1e-9);
      expect(1 - quatAbsDot(back.attitudeMci, att)).toBeLessThan(1e-12);
    }
  });
});

describe("Saturn V launch and the handoffs between frames", () => {
  it("reaches parking orbit and hands the stack to cislunar flight without changing it", () => {
    const propTree: MutableFullVehiclePropellantTree = { ...createInitialFullPropellantTree() };
    expect(propTree.lmGearDeployFrac).toBe(0);
    expect(propTree.lmUndocked).toBe(false);
    expect(propTree.s1cPropKg).toBe(SATURN_V_STAGES[0].propellantMassKg);
    expect(propTree.lmDpsFuelKg).toBe(LM5_DPS_FUEL_INITIAL_KG);
    expect(propTree.lmDpsOxKg).toBe(LM5_DPS_OXIDIZER_INITIAL_KG);

    // -----------------------------------------------------------------------
    // LEG 1: Saturn V Launch on LC-39A (T+0) flown closed-loop by SaturnVLvdc -> SECO-1
    // -----------------------------------------------------------------------
    const launchPreset: LaunchScenarioPreset = "LAUNCH_FULL";
    const saturnV = new SaturnVPhysicsEngine(launchPreset);
    let launchStep = saturnV.getSnapshot();
    const lvdc = new SaturnVLvdc();
    lvdc.resetForLaunch(
      launchPreset,
      launchStep.state.positionEnuM,
      launchStep.state.velocityEnuMps,
      launchStep.launch.activeStage
    );

    const launchDt = 0.05;
    let secoStep: SaturnVStepResult | null = null;
    for (let i = 0; i < Math.round(780 / launchDt); i++) {
      const cmd = lvdc.stepLaunch(launchDt, buildLaunchSensors(launchStep), "LVDC_PRIMARY");
      const lvdcSnap = lvdc.getSnapshot("LVDC_PRIMARY");
      launchStep = saturnV.step(launchDt, lvdcToSaturnVActuator(cmd, lvdcSnap));
      if (launchStep.launch.activeStage === 4 && secoStep === null) {
        secoStep = launchStep;
        break;
      }
    }

    expect(secoStep).not.toBeNull();
    const seco = secoStep!;

    // Update continuous propellant tree from actual launch burn (zero reset!)
    propTree.s1cPropKg = 0;
    propTree.s2PropKg = 0;
    propTree.s4bPropKg = seco.launch.stagePropellantKg;

    // -----------------------------------------------------------------------
    // HANDOFF 1: Exact EARTH_KSC_ENU -> EARTH_INERTIAL conversion (ZERO reset!)
    // -----------------------------------------------------------------------
    const cislunarInit = convertLaunchStateToCislunarInitial(seco.state, seco.launch, propTree);

    // Verify 0.000 kg propellant conservation & < 1e-6 m/s exact inertial speed match
    expect(cislunarInit.s4bPropellantKg).toBe(seco.launch.stagePropellantKg);
    expect(cislunarInit.spsPropellantKg).toBe(CSM_SPEC.spsPropellantLoadedKg);
    expect(cislunarInit.missionTimeSec).toBe(seco.state.missionTimeSec);
    expect(cislunarInit.getSec).toBe(seco.state.getSec);

    const secoInertialRef = localEnuToBodyInertial(
      seco.state.positionEnuM,
      seco.state.velocityEnuMps,
      EARTH_KSC_FRAME_DESCRIPTOR
    );
    expect(
      Math.abs(vecNorm(cislunarInit.velocityEciMps) - vecNorm(secoInertialRef.vInertialMps))
    ).toBeLessThan(1e-6);
    expect(
      Math.abs(vecNorm(cislunarInit.positionEciM) - vecNorm(secoInertialRef.rInertialM))
    ).toBeLessThan(1e-6);

    // Check actual SECO-1 orbital elements in ECI
    const rSeco = vecNorm(cislunarInit.positionEciM);
    const vSeco = vecNorm(cislunarInit.velocityEciMps);
    const epsSeco = 0.5 * vSeco * vSeco - EARTH_MU / rSeco;
    const aSeco = -EARTH_MU / (2 * epsSeco);
    const hSeco = vecCross(cislunarInit.positionEciM, cislunarInit.velocityEciMps);
    const eSeco = Math.sqrt(
      Math.max(0, 1 + (2 * epsSeco * vecDot(hSeco, hSeco)) / (EARTH_MU * EARTH_MU))
    );
    const peKm = (aSeco * (1 - eSeco) - EARTH_RADIUS) / 1000;
    const apKm = (aSeco * (1 + eSeco) - EARTH_RADIUS) / 1000;
    const incSecoDeg = Math.acos(clamp(hSeco[2] / vecNorm(hSeco), -1, 1)) * RAD_TO_DEG;

    expect(peKm).toBeGreaterThan(165);
    expect(apKm).toBeLessThan(235);
    expect(incSecoDeg).toBeGreaterThan(31);
    expect(incSecoDeg).toBeLessThan(35);

    // The cislunar engine starts with the same mass the Saturn V ended with.
    const cislunar = new CislunarPhysicsEngine(cislunarInit, { j2Gravity: true });
    const cisSnap = cislunar.getSnapshot(false);
    expect(Math.abs(cisSnap.state.mass.totalMassKg - seco.state.mass.totalMassKg)).toBeLessThan(1);
    expect(cisSnap.cislunar.s4bPropellantKg).toBeCloseTo(seco.launch.stagePropellantKg, 6);
    expect(cisSnap.cislunar.stackConfig).toBe("SIVB_STACK");
  }, 60_000);

  it("hands Eagle and Columbia to the landing-site frame and refuses non-finite propellant", () => {
    const orbit = columbiaAt(360_000);
    const handoff = convertLunarOrbitToLmInitial(
      orbit.posMciM,
      orbit.velMciMps,
      [2, 0, 0, 0], // unnormalized quaternion
      ZERO_VEC3,
      orbit.tSec,
      {
        ...createInitialFullPropellantTree(),
        lmDpsFuelKg: Number.NaN,
        lmDpsOxKg: -50,
        lmRcsPropKg: Number.POSITIVE_INFINITY,
      },
      { csmStateMci: { positionMciM: orbit.posMciM, velocityMciMps: orbit.velMciMps } }
    );
    expect(handoff.lmInitial.dpsFuelKg).toBe(0);
    expect(handoff.lmInitial.dpsOxidizerKg).toBe(0);
    expect(handoff.lmInitial.rcsPropellantKg).toBe(0);
    expect(handoff.csmCompanion.vehicleModel).toBe("CSM_COLUMBIA");
    expect(
      getAltitudeAboveDatum(handoff.csmCompanion.positionM, MOON_TRANQUILITY_GRAVITY_FRAME)
    ).toBeCloseTo(vecNorm(orbit.posMciM) - MOON_RADIUS, 0);
  });
});
