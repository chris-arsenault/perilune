import { describe, expect, it } from "vitest";
import {
  APOLLO11_LAUNCH_AZIMUTH_DEG,
  CSM_SPEC,
  DEG_TO_RAD,
  EARTH_KSC_FRAME_DESCRIPTOR,
  EARTH_MU,
  EARTH_RADIUS,
  MOON_MU,
  MOON_RADIUS,
  RAD_TO_DEG,
  SATURN_V_STAGES,
  SIVB_TLI_SPEC,
  STANDARD_G0,
  TRANQUILITY_LAT_DEG,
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
import {
  buildCislunarAttitude,
  CislunarPhysicsEngine,
  computeCislunarGravityEci,
  computeLunarOrbitElements,
  IDLE_CISLUNAR_ACTUATOR_COMMAND,
} from "./cislunarPhysics";
import {
  createApollo11InclinedMoonPlane,
  eciToKscEnu,
  EQUATORIAL_MOON_PLANE,
  getKscEnuBasisEci,
  getMoonStateInPlaneEci,
  kscEnuToEci,
  moonInertialToTranquilityEnu,
  tranquilityEnuToMoonInertial,
  type MoonOrbitPlane,
} from "./ephemeris";
import { getAltitudeAboveDatum, getDownrangeArcM, MOON_TRANQUILITY_GRAVITY_FRAME } from "./gravity";
import { rk4CombineVec3 } from "./integrator";
import { LmPhysicsEngine } from "./lmPhysics";
import {
  LM5_DPS_FUEL_INITIAL_KG,
  LM5_DPS_OF_RATIO,
  LM5_DPS_OXIDIZER_INITIAL_KG,
  LM5_DRY_PLUS_ASCENT_KG,
} from "./massProperties";
import { DPS_ISP_MAX_SEC, DPS_MAX_THRUST_N } from "./propulsion";
import {
  SaturnVPhysicsEngine,
  type SaturnVActuatorCommand,
  type SaturnVStepResult,
} from "./saturnVPhysics";
import {
  computeDoiBurnDeltaVMci,
  computeDynamicTliPlan,
  computeLoi2CircularizationDeltaVMci,
  computeMcc2DeltaVEci,
  computeSpsTliCompletionDeltaVEci,
  computeTranquilitySiteEpochLonRad,
  convertLaunchStateToCislunarInitial,
  convertLunarOrbitToLmInitial,
  createInitialFullPropellantTree,
} from "./unifiedMissionPhysics";
import {
  clamp,
  eulerZYXToQuat,
  quatNormalize,
  vecAdd,
  vecAddScaled,
  vecCross,
  vecDistance,
  vecDot,
  vecNorm,
  vecNormalize,
  vecScale,
  vecSub,
  wrapAngleRad,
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

function rk4Step3BodyPointMass(
  pos: Vec3,
  vel: Vec3,
  t: number,
  h: number,
  plane: MoonOrbitPlane,
  thrustAccelEci: Vec3 = ZERO_VEC3
): { readonly pos: Vec3; readonly vel: Vec3 } {
  const pert = { j2Gravity: true };
  const halfH = 0.5 * h;
  const a1 = vecAdd(computeCislunarGravityEci(pos, t, pert, plane), thrustAccelEci);
  const p2 = vecAddScaled(pos, vel, halfH);
  const v2 = vecAddScaled(vel, a1, halfH);
  const a2 = vecAdd(computeCislunarGravityEci(p2, t + halfH, pert, plane), thrustAccelEci);
  const p3 = vecAddScaled(pos, v2, halfH);
  const v3 = vecAddScaled(vel, a2, halfH);
  const a3 = vecAdd(computeCislunarGravityEci(p3, t + halfH, pert, plane), thrustAccelEci);
  const p4 = vecAddScaled(pos, v3, h);
  const v4 = vecAddScaled(vel, a3, h);
  const a4 = vecAdd(computeCislunarGravityEci(p4, t + h, pert, plane), thrustAccelEci);
  return {
    pos: rk4CombineVec3(pos, vel, v2, v3, v4, h),
    vel: rk4CombineVec3(vel, a1, a2, a3, a4, h),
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

  it("constructs the 3D Apollo 11 inclined Moon orbital plane coplanar with KSC LC-39A 72 deg launch azimuth (~33.4 deg)", () => {
    const plane = createApollo11InclinedMoonPlane();

    // Orthonormal right-handed basis
    expect(vecNorm(plane.basisX)).toBeCloseTo(1, 12);
    expect(vecNorm(plane.basisY)).toBeCloseTo(1, 12);
    expect(vecNorm(plane.basisZ)).toBeCloseTo(1, 12);
    expect(Math.abs(vecDot(plane.basisX, plane.basisY))).toBeLessThan(1e-12);
    expect(Math.abs(vecDot(plane.basisY, plane.basisZ))).toBeLessThan(1e-12);
    expect(Math.abs(vecDot(plane.basisZ, plane.basisX))).toBeLessThan(1e-12);
    expect(vecDistance(vecCross(plane.basisX, plane.basisY), plane.basisZ)).toBeLessThan(1e-12);

    // Inclination to Earth equator is ~33.39 deg
    const incDeg = Math.acos(clamp(plane.basisZ[2], -1, 1)) * RAD_TO_DEG;
    expect(incDeg).toBeGreaterThan(33.0);
    expect(incDeg).toBeLessThan(33.8);

    // KSC LC-39A zenith and 72 deg azimuth at t = 0 lie identically in the plane
    const ksc0 = getKscEnuBasisEci(0);
    const azRad = APOLLO11_LAUNCH_AZIMUTH_DEG * DEG_TO_RAD;
    const downrange0 = vecAdd(
      vecScale(ksc0.eastEci, Math.sin(azRad)),
      vecScale(ksc0.northEci, Math.cos(azRad))
    );
    expect(Math.abs(vecDot(ksc0.upEci, plane.basisZ))).toBeLessThan(1e-12);
    expect(Math.abs(vecDot(downrange0, plane.basisZ))).toBeLessThan(1e-12);

    // Moon ephemeris stays strictly inside plane at exact 384,400 km radius
    const m0 = getMoonStateInPlaneEci(0, plane);
    const m75h = getMoonStateInPlaneEci(75 * 3600, plane);
    expect(Math.abs(vecDot(m0.positionEciM, plane.basisZ))).toBeLessThan(1e-6);
    expect(Math.abs(vecDot(m75h.positionEciM, plane.basisZ))).toBeLessThan(1e-6);
    expect(Math.abs(vecDot(m75h.velocityEciMps, plane.basisZ))).toBeLessThan(1e-9);
  });

  it("round-trips moonInertialToTranquilityEnu <-> tranquilityEnuToMoonInertial to < 1e-6 m and < 1e-9 m/s, and maps a 110 km retrograde orbit to a zero-crossrange westward pass over Tranquility Base", () => {
    const planes = [EQUATORIAL_MOON_PLANE, createApollo11InclinedMoonPlane()];
    const sampleMciPos: Vec3 = [1_210_000, -1_140_000, 680_000];
    const sampleMciVel: Vec3 = [910.4, 1_180.2, -520.6];
    const sampleAtt = quatNormalize(eulerZYXToQuat(-0.42, 0.77, -1.15));

    for (const plane of planes) {
      for (const t of [0, 369_185.5]) {
        const siteLon0 = 0.85;
        const enu = moonInertialToTranquilityEnu(
          sampleMciPos,
          sampleMciVel,
          sampleAtt,
          t,
          plane,
          siteLon0
        );
        const back = tranquilityEnuToMoonInertial(
          enu.positionEnuM,
          enu.velocityEnuMps,
          enu.attitudeEnu,
          t,
          plane,
          siteLon0
        );

        expect(vecDistance(back.positionMciM, sampleMciPos)).toBeLessThan(1e-6);
        expect(vecDistance(back.velocityMciMps, sampleMciVel)).toBeLessThan(1e-9);
        expect(1 - quatAbsDot(back.attitudeMci, sampleAtt)).toBeLessThan(1e-12);
      }

      // 110 km retrograde circular lunar orbit inclined by TRANQUILITY_LAT_DEG (0.67408 deg)
      // passing directly overhead Statio Tranquillitatis at northern apex!
      const tPass = 360_000;
      const rOrb = MOON_RADIUS + 110_000;
      const vCirc = Math.sqrt(MOON_MU / rOrb);
      const lonPass = 1.1;
      const latRad = TRANQUILITY_LAT_DEG * DEG_TO_RAD;
      const cosLat = Math.cos(latRad);
      const sinLat = Math.sin(latRad);
      const posMci = vecAdd(
        vecAdd(
          vecScale(plane.basisX, rOrb * cosLat * Math.cos(lonPass)),
          vecScale(plane.basisY, rOrb * cosLat * Math.sin(lonPass))
        ),
        vecScale(plane.basisZ, rOrb * sinLat)
      );
      // Retrograde (-basisZ sense) pure East-to-West tangent at northern apex
      const velMci = vecAdd(
        vecScale(plane.basisX, vCirc * Math.sin(lonPass)),
        vecScale(plane.basisY, -vCirc * Math.cos(lonPass))
      );
      const siteEpochLonRad = computeTranquilitySiteEpochLonRad(posMci, velMci, tPass, plane, 0);
      const passEnu = moonInertialToTranquilityEnu(
        posMci,
        velMci,
        buildCislunarAttitude(velMci, plane.basisZ),
        tPass,
        plane,
        siteEpochLonRad
      );

      // Directly overhead at 110 km altitude with zero crossrange moving cleanly East-to-West (-X)!
      const altM = getAltitudeAboveDatum(passEnu.positionEnuM, MOON_TRANQUILITY_GRAVITY_FRAME);
      expect(altM).toBeCloseTo(110_000, 3);
      expect(Math.abs(passEnu.positionEnuM[0])).toBeLessThan(1e-3);
      expect(Math.abs(passEnu.positionEnuM[1])).toBeLessThan(100);
      expect(passEnu.velocityEnuMps[0]).toBeLessThan(-1_620);
      expect(passEnu.velocityEnuMps[0]).toBeGreaterThan(-1_645);
      expect(Math.abs(passEnu.velocityEnuMps[1])).toBeLessThan(1);
      expect(Math.abs(passEnu.velocityEnuMps[2])).toBeLessThan(1);
    }
  });

  it("isolates standalone CislunarPhysicsEngine presets to EQUATORIAL_MOON_PLANE and restores it after resetFromExactEciState", () => {
    const inclined = createApollo11InclinedMoonPlane();

    // Constructing with a string preset always uses EQUATORIAL_MOON_PLANE
    const engine = new CislunarPhysicsEngine("TLI_FULL", {}, inclined);
    expect(engine.getMoonPlane()).toBe(EQUATORIAL_MOON_PLANE);

    // Switching to an inclined continuous-mission state updates moonPlane
    const init = engine.getSnapshot(false);
    engine.resetFromExactEciState(
      {
        missionTimeSec: init.state.missionTimeSec,
        getSec: init.state.getSec,
        positionEciM: init.state.positionEnuM,
        velocityEciMps: init.state.velocityEnuMps,
        attitude: init.state.attitude,
        angularVelocityBodyRadPerSec: ZERO_VEC3,
        stackConfig: "SIVB_STACK",
        activeEngine: "NONE",
        engineIgnited: false,
        s4bPropellantKg: 70_500,
        spsPropellantKg: CSM_SPEC.spsPropellantLoadedKg,
        smRcsPropellantKg: CSM_SPEC.smRcsPropellantInitialKg,
        slaPanelsDeployed: false,
        lmDocked: false,
        ptcRollActive: false,
      },
      inclined
    );
    expect(engine.getMoonPlane()).toBe(inclined);
    // s4bPropellantInitialKg tracks >= loaded S-IVB propellant cleanly
    expect(engine.getSnapshot(false).cislunar.s4bPropellantInitialKg).toBe(70_500);

    // Loading a standalone preset restores EQUATORIAL_MOON_PLANE cleanly
    engine.loadPreset("TLI_FULL");
    expect(engine.getMoonPlane()).toBe(EQUATORIAL_MOON_PLANE);
    expect(engine.getSnapshot(false).cislunar.moonPositionEciM[2]).toBe(0);
  });
});

describe("Zero-Reset Continuous End-to-End Apollo 11 Mission Physics Proof (LC-39A -> PDI)", () => {
  it("flies strictly monotonic LC-39A T+0 -> SECO-1 -> EPO -> Dynamic TLI -> TD&E -> 26h Coast -> MCC-2 -> Far-Side Perilune -> LOI-1/2 -> LM Undock -> DOI -> PDI with ZERO resets and < 1 km crossrange", () => {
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

    // -----------------------------------------------------------------------
    // LEG 2: 3D Inclined Moon Plane EPO Coast -> Dynamic TLI -> TD&E -> MCC-2 -> LOI
    // -----------------------------------------------------------------------
    const moonPlane = createApollo11InclinedMoonPlane();
    const cislunar = new CislunarPhysicsEngine(cislunarInit, { j2Gravity: true }, moonPlane);
    let cisSnap = cislunar.getSnapshot(false);

    // Strict total mass continuity across Handoff 1 (< 1 kg, zero SLA double-count jump!)
    expect(Math.abs(cisSnap.state.mass.totalMassKg - seco.state.mass.totalMassKg)).toBeLessThan(
      1.0
    );
    expect(cisSnap.cislunar.s4bPropellantKg).toBeCloseTo(seco.launch.stagePropellantKg, 6);
    expect(cisSnap.cislunar.stackConfig).toBe("SIVB_STACK");

    let monotonicTimeSec = cisSnap.state.missionTimeSec;
    const assertMonotonic = (tNow: number) => {
      expect(tNow).toBeGreaterThanOrEqual(monotonicTimeSec - 1e-9);
      monotonicTimeSec = tNow;
    };

    const tliPlan = computeDynamicTliPlan(
      cisSnap.state.positionEnuM,
      cisSnap.state.velocityEnuMps,
      cisSnap.state.missionTimeSec,
      cisSnap.cislunar.s4bPropellantKg,
      moonPlane,
      { j2Gravity: true },
      {
        spsPropKg: cisSnap.cislunar.spsPropellantKg,
        s4bDryMassKg: cislunarInit.s4bDryMassKg,
      }
    );
    expect(tliPlan.coastDurationSec).toBeGreaterThan(2_500);
    expect(tliPlan.coastDurationSec).toBeLessThan(10_500);
    expect(tliPlan.targetVgoMps).toBeGreaterThan(3_000);
    expect(tliPlan.targetVgoMps).toBeLessThan(3_200);
    expect(tliPlan.estimatedBurnSec).toBeGreaterThan(200);
    expect(tliPlan.estimatedBurnSec).toBeLessThan(320);

    // Coast in actual EPO to computed tTliIgnSec
    const coastToTli = tliPlan.tTliIgnSec - cisSnap.state.missionTimeSec;
    cisSnap = cislunar.stepCoast(coastToTli, { ptcRollActive: false });
    assertMonotonic(cisSnap.state.missionTimeSec);
    expect(cisSnap.state.missionTimeSec).toBeCloseTo(tliPlan.tTliIgnSec, 3);

    // Fire finite S-IVB J-2 TLI burn using ONLY actual carried s4bPropKg
    const tliDt = 0.05;
    let achievedTliDv = 0;
    const s4bBeforeTli = cisSnap.cislunar.s4bPropellantKg;
    while (
      achievedTliDv < tliPlan.targetVgoMps - 0.1 &&
      cisSnap.cislunar.s4bPropellantKg > 1.0 &&
      cisSnap.state.missionTimeSec < tliPlan.tTliIgnSec + 400
    ) {
      const mBefore = cisSnap.state.mass.totalMassKg;
      cislunar.setAttitude(buildCislunarAttitude(cisSnap.state.velocityEnuMps, moonPlane.basisZ));
      cisSnap = cislunar.step(tliDt, {
        engineId: "J2_TLI",
        ignited: true,
        gimbalPitchRad: 0,
        gimbalYawRad: 0,
        rcsTorqueCmdBodyNm: ZERO_VEC3,
        rcsTranslationCmdBodyN: ZERO_VEC3,
      });
      const mAfter = cisSnap.state.mass.totalMassKg;
      if (mAfter < mBefore) {
        achievedTliDv += SIVB_TLI_SPEC.ispVacSec * STANDARD_G0 * Math.log(mBefore / mAfter);
      }
    }
    assertMonotonic(cisSnap.state.missionTimeSec);
    propTree.s4bPropKg = cisSnap.cislunar.s4bPropellantKg;
    expect(propTree.s4bPropKg).toBeLessThan(s4bBeforeTli);
    expect(achievedTliDv).toBeGreaterThan(3_100);

    // TD&E Separation & Docking (CSM extracts LM-5 Eagle from spent S-IVB)
    cisSnap = cislunar.stepCoast(180, { ptcRollActive: false });
    cisSnap = cislunar.step(0.05, { ...IDLE_CISLUNAR_ACTUATOR_COMMAND, separateS4b: true });
    expect(cisSnap.cislunar.stackConfig).toBe("CSM_FREE_TDE");
    cisSnap = cislunar.step(0.05, { ...IDLE_CISLUNAR_ACTUATOR_COMMAND, dockLm: true });
    expect(cisSnap.cislunar.stackConfig).toBe("CSM_LM_DOCKED");
    expect(cisSnap.cislunar.lmDocked).toBe(true);
    assertMonotonic(cisSnap.state.missionTimeSec);

    // If S-IVB depleted slightly short of full TLI energy, execute authentic post-TD&E SPS
    // TLI-completion burn using real carried CSM SPS propellant (zero propellant reset!)
    let spsTliCompletionDv = 0;
    if (!tliPlan.s4bMarginSufficient) {
      const completion = computeSpsTliCompletionDeltaVEci(
        cisSnap.state.positionEnuM,
        cisSnap.state.velocityEnuMps,
        tliPlan.targetTransferEnergyJPerKg
      );
      if (completion.deltaVMagMps > 0.1) {
        const compDt = 0.05;
        while (
          spsTliCompletionDv < completion.deltaVMagMps - 0.05 &&
          cisSnap.cislunar.spsPropellantKg > 100
        ) {
          const mBefore = cisSnap.state.mass.totalMassKg;
          const aMax = CSM_SPEC.spsThrustVacN / mBefore;
          const dvRem = completion.deltaVMagMps - spsTliCompletionDv;
          const throttle = clamp(dvRem / (aMax * compDt), 0.1, 1.0);
          cislunar.setAttitude(
            buildCislunarAttitude(cisSnap.state.velocityEnuMps, moonPlane.basisZ)
          );
          cisSnap = cislunar.step(compDt, {
            engineId: "SPS",
            ignited: true,
            throttleCmd: throttle,
            gimbalPitchRad: 0,
            gimbalYawRad: 0,
            rcsTorqueCmdBodyNm: ZERO_VEC3,
            rcsTranslationCmdBodyN: ZERO_VEC3,
          });
          const mAfter = cisSnap.state.mass.totalMassKg;
          spsTliCompletionDv += CSM_SPEC.spsIspVacSec * STANDARD_G0 * Math.log(mBefore / mAfter);
        }
      }
    }
    assertMonotonic(cisSnap.state.missionTimeSec);
    propTree.spsPropKg = cisSnap.cislunar.spsPropellantKg;

    // Coast 26 hours into Translunar Coast -> compute & execute MCC-2 SPS trim!
    const tMcc2Target = tliPlan.tTliIgnSec + 26 * 3600;
    cisSnap = cislunar.stepCoast(Math.max(60, tMcc2Target - cisSnap.state.missionTimeSec), {
      ptcRollActive: true,
    });
    assertMonotonic(cisSnap.state.missionTimeSec);

    const mcc2 = computeMcc2DeltaVEci(
      cisSnap.state.positionEnuM,
      cisSnap.state.velocityEnuMps,
      cisSnap.state.missionTimeSec,
      110_000,
      moonPlane,
      { j2Gravity: true }
    );
    expect(mcc2.deltaVMagMps).toBeLessThanOrEqual(80.0);
    expect(mcc2.predictedPeriluneAltM).toBeGreaterThan(90_000);
    expect(mcc2.predictedPeriluneAltM).toBeLessThan(140_000);
    expect(mcc2.predictedLosBehindMoon).toBe(true);
    expect(mcc2.predictedRetrograde).toBe(true);

    // Execute finite SPS MCC-2 burn in CislunarPhysicsEngine (consuming real spsPropKg!)
    if (mcc2.deltaVMagMps > 0.05) {
      const mccDir = vecNormalize(mcc2.deltaVEciMps);
      let mccDvDone = 0;
      const mccDt = 0.05;
      while (mccDvDone < mcc2.deltaVMagMps - 0.01 && cisSnap.cislunar.spsPropellantKg > 10) {
        const mBefore = cisSnap.state.mass.totalMassKg;
        const aMax = CSM_SPEC.spsThrustVacN / mBefore;
        const dvRem = mcc2.deltaVMagMps - mccDvDone;
        const throttle = clamp(dvRem / (aMax * mccDt), 0.05, 1.0);
        cislunar.setAttitude(buildCislunarAttitude(mccDir, moonPlane.basisZ));
        cisSnap = cislunar.step(mccDt, {
          engineId: "SPS",
          ignited: true,
          throttleCmd: throttle,
          gimbalPitchRad: 0,
          gimbalYawRad: 0,
          rcsTorqueCmdBodyNm: ZERO_VEC3,
          rcsTranslationCmdBodyN: ZERO_VEC3,
        });
        const mAfter = cisSnap.state.mass.totalMassKg;
        mccDvDone += CSM_SPEC.spsIspVacSec * STANDARD_G0 * Math.log(mBefore / mAfter);
      }
    }
    assertMonotonic(cisSnap.state.missionTimeSec);
    propTree.spsPropKg = cisSnap.cislunar.spsPropellantKg;

    // -----------------------------------------------------------------------
    // STRICTLY MONOTONIC COAST TO LOI-1 IGNITION (perilune - 185 s) -> FAR-SIDE LOI-1 & LOI-2
    // -----------------------------------------------------------------------
    const loi1IgnTimeSec = mcc2.predictedPeriluneTimeSec - 185;
    expect(loi1IgnTimeSec).toBeGreaterThan(cisSnap.state.missionTimeSec);
    cisSnap = cislunar.stepCoast(loi1IgnTimeSec - cisSnap.state.missionTimeSec, {
      ptcRollActive: true,
    });
    assertMonotonic(cisSnap.state.missionTimeSec);

    // Verify approach trajectory predicts 90-140 km perilune & far-side LOS during LOI-1 burn
    const preLoiPred = cislunar.predictTrajectory(80);
    expect(preLoiPred.entersLunarSoi).toBe(true);
    expect(preLoiPred.lunarPeriluneAltM).not.toBeNull();
    expect(preLoiPred.lunarPeriluneAltM!).toBeGreaterThan(90_000);
    expect(preLoiPred.lunarPeriluneAltM!).toBeLessThan(140_000);

    // Burn SPS retrograde continuously forward in time until captured (apolune <= 315 km)
    const loiDt = 0.05;
    let sawFarSideLosDuringLoi1 = false;
    for (let i = 0; i < Math.round(450 / loiDt); i++) {
      const moon = getMoonStateInPlaneEci(cisSnap.state.missionTimeSec, moonPlane);
      const vRel = vecSub(cisSnap.state.velocityEnuMps, moon.velocityEciMps);
      const elems = computeLunarOrbitElements(
        cisSnap.state.positionEnuM,
        cisSnap.state.velocityEnuMps,
        cisSnap.state.missionTimeSec,
        moonPlane
      );
      if (cisSnap.cislunar.losBehindMoon) {
        sawFarSideLosDuringLoi1 = true;
      }
      if (elems.isClosedOrbit && elems.apoluneAltM <= 315_000) {
        break;
      }
      cislunar.setAttitude(buildCislunarAttitude(vecScale(vRel, -1), moonPlane.basisZ));
      cisSnap = cislunar.step(loiDt, {
        engineId: "SPS",
        ignited: true,
        gimbalPitchRad: 0,
        gimbalYawRad: 0,
        rcsTorqueCmdBodyNm: ZERO_VEC3,
        rcsTranslationCmdBodyN: ZERO_VEC3,
      });
    }
    assertMonotonic(cisSnap.state.missionTimeSec);
    expect(sawFarSideLosDuringLoi1).toBe(true);

    let lunarElems = computeLunarOrbitElements(
      cisSnap.state.positionEnuM,
      cisSnap.state.velocityEnuMps,
      cisSnap.state.missionTimeSec,
      moonPlane
    );
    expect(lunarElems.isClosedOrbit).toBe(true);
    expect(lunarElems.isRetrograde).toBe(true);

    // Coast forward to next far-side perilune for LOI-2 circularization & Tranquility overflight alignment
    let prevVr = Number.POSITIVE_INFINITY;
    for (let i = 0; i < 12_000; i++) {
      cisSnap = cislunar.stepCoast(1.0, { ptcRollActive: false });
      const moon = getMoonStateInPlaneEci(cisSnap.state.missionTimeSec, moonPlane);
      const rRel = vecSub(cisSnap.state.positionEnuM, moon.positionEciM);
      const vRel = vecSub(cisSnap.state.velocityEnuMps, moon.velocityEciMps);
      const vr = vecDot(vRel, vecNormalize(rRel));
      if (prevVr < 0 && vr >= 0) {
        break;
      }
      prevVr = vr;
    }
    assertMonotonic(cisSnap.state.missionTimeSec);

    // LOI-2 circularization + 0.67408 deg Tranquility Base overflight plane alignment
    // Lock the exact LOI-2 target plane at burn start so finite-burn drift doesn't chase its own apex
    const moonAtLoi2Start = getMoonStateInPlaneEci(cisSnap.state.missionTimeSec, moonPlane);
    const initialLoi2Plan = computeLoi2CircularizationDeltaVMci(
      vecSub(cisSnap.state.positionEnuM, moonAtLoi2Start.positionEciM),
      vecSub(cisSnap.state.velocityEnuMps, moonAtLoi2Start.velocityEciMps),
      moonPlane,
      true,
      480_000
    );
    expect(initialLoi2Plan.doiTriggerLonRad).not.toBeNull();
    const doiTriggerLonRad = initialLoi2Plan.doiTriggerLonRad!;

    let loi2DvDone = 0;
    const loi2Dir = vecNormalize(initialLoi2Plan.deltaVMciMps);
    for (let i = 0; i < Math.round(160 / loiDt); i++) {
      const dvRem = initialLoi2Plan.deltaVMagMps - loi2DvDone;
      if (dvRem < 0.05) break;

      const mBefore = cisSnap.state.mass.totalMassKg;
      const aMax = CSM_SPEC.spsThrustVacN / mBefore;
      const throttle = clamp(dvRem / (aMax * loiDt), 0.05, 1.0);
      cislunar.setAttitude(buildCislunarAttitude(loi2Dir, moonPlane.basisZ));
      cisSnap = cislunar.step(loiDt, {
        engineId: "SPS",
        ignited: true,
        throttleCmd: throttle,
        gimbalPitchRad: 0,
        gimbalYawRad: 0,
        rcsTorqueCmdBodyNm: ZERO_VEC3,
        rcsTranslationCmdBodyN: ZERO_VEC3,
      });
      const mAfter = cisSnap.state.mass.totalMassKg;
      loi2DvDone += CSM_SPEC.spsIspVacSec * STANDARD_G0 * Math.log(mBefore / mAfter);
    }
    assertMonotonic(cisSnap.state.missionTimeSec);
    propTree.spsPropKg = cisSnap.cislunar.spsPropellantKg;
    propTree.smRcsPropKg = cisSnap.cislunar.smRcsPropellantKg;

    // Healthy residual SPS propellant margin in lunar orbit (sufficient for TEI!)
    expect(propTree.spsPropKg).toBeGreaterThan(4_000);

    lunarElems = computeLunarOrbitElements(
      cisSnap.state.positionEnuM,
      cisSnap.state.velocityEnuMps,
      cisSnap.state.missionTimeSec,
      moonPlane
    );
    expect(lunarElems.isClosedOrbit).toBe(true);
    expect(lunarElems.isRetrograde).toBe(true);
    expect(lunarElems.periluneAltM).toBeGreaterThan(95_000);
    expect(lunarElems.apoluneAltM).toBeLessThan(125_000);

    // Coast in circular 0.67408 deg lunar orbit to the exact DOI ignition longitude (`180 deg` ahead
    // of PDI so PDI and Statio Tranquillitatis lie right on the orbit's northern overflight corridor!)
    let prevLonDiff = Number.NaN;
    for (let i = 0; i < 10_000; i++) {
      cisSnap = cislunar.stepCoast(1.0, { ptcRollActive: false });
      const moonNow = getMoonStateInPlaneEci(cisSnap.state.missionTimeSec, moonPlane);
      const rRel = vecSub(cisSnap.state.positionEnuM, moonNow.positionEciM);
      const lonNow = Math.atan2(vecDot(rRel, moonPlane.basisY), vecDot(rRel, moonPlane.basisX));
      const lonDiff = wrapAngleRad(lonNow - doiTriggerLonRad);
      // Retrograde orbit decreases lonNow -> crosses 0 from positive to negative
      if (Number.isFinite(prevLonDiff) && prevLonDiff >= 0 && lonDiff < 0 && prevLonDiff < 0.5) {
        break;
      }
      prevLonDiff = lonDiff;
    }
    assertMonotonic(cisSnap.state.missionTimeSec);

    // -----------------------------------------------------------------------
    // LM UNDOCKING + DOI BURN + HALF-ORBIT COAST TO PDI (3-body ECI)
    // -----------------------------------------------------------------------
    // LM-5 Eagle undocks from CSM-107 Columbia, deploys landing gear, carries untouched Pad 39A propellants
    propTree.lmUndocked = true;
    propTree.lmGearDeployFrac = 1.0;

    let lmPosEci = cisSnap.state.positionEnuM;
    let lmVelEci = cisSnap.state.velocityEnuMps;
    let csmPosEci = cisSnap.state.positionEnuM;
    let csmVelEci = cisSnap.state.velocityEnuMps;
    let tCur = cisSnap.state.missionTimeSec;
    let getCur = cisSnap.state.getSec;

    const moonAtDoi = getMoonStateInPlaneEci(tCur, moonPlane);
    const doiPlan = computeDoiBurnDeltaVMci(
      vecSub(lmPosEci, moonAtDoi.positionEciM),
      vecSub(lmVelEci, moonAtDoi.velocityEciMps),
      15_240
    );
    expect(doiPlan.deltaVMagMps).toBeGreaterThan(18);
    expect(doiPlan.deltaVMagMps).toBeLessThan(28);

    // Execute finite LM DPS retrograde DOI burn (exact LM mass & DPS Isp, consuming real lmDpsFuelKg / lmDpsOxKg)
    const dpsBeforeDoiKg = propTree.lmDpsFuelKg + propTree.lmDpsOxKg;
    const doiDt = 0.05;
    let doiDvDone = 0;
    const doiDir = vecNormalize(doiPlan.deltaVMciMps);
    while (doiDvDone < doiPlan.deltaVMagMps - 0.01) {
      const lmMassKg =
        LM5_DRY_PLUS_ASCENT_KG + propTree.lmDpsFuelKg + propTree.lmDpsOxKg + propTree.lmRcsPropKg;
      const aMax = DPS_MAX_THRUST_N / lmMassKg;
      const dvRem = doiPlan.deltaVMagMps - doiDvDone;
      const throttle = clamp(dvRem / (aMax * doiDt), 0.1, 1.0);
      const thrustN = DPS_MAX_THRUST_N * throttle;
      const mdot = thrustN / (DPS_ISP_MAX_SEC * STANDARD_G0);
      const thrustAccel = vecScale(doiDir, thrustN / lmMassKg);

      const nextLm = rk4Step3BodyPointMass(lmPosEci, lmVelEci, tCur, doiDt, moonPlane, thrustAccel);
      const nextCsm = rk4Step3BodyPointMass(csmPosEci, csmVelEci, tCur, doiDt, moonPlane);
      lmPosEci = nextLm.pos;
      lmVelEci = nextLm.vel;
      csmPosEci = nextCsm.pos;
      csmVelEci = nextCsm.vel;
      tCur += doiDt;
      getCur += doiDt;

      const dm = mdot * doiDt;
      const dFuel = dm / (1 + LM5_DPS_OF_RATIO);
      const dOx = dm - dFuel;
      propTree.lmDpsFuelKg -= dFuel;
      propTree.lmDpsOxKg -= dOx;
      const lmMassAfter =
        LM5_DRY_PLUS_ASCENT_KG + propTree.lmDpsFuelKg + propTree.lmDpsOxKg + propTree.lmRcsPropKg;
      doiDvDone += DPS_ISP_MAX_SEC * STANDARD_G0 * Math.log(lmMassKg / lmMassAfter);
    }
    assertMonotonic(tCur);

    const dpsAfterDoiKg = propTree.lmDpsFuelKg + propTree.lmDpsOxKg;
    expect(dpsBeforeDoiKg - dpsAfterDoiKg).toBeGreaterThan(80);
    expect(dpsBeforeDoiKg - dpsAfterDoiKg).toBeLessThan(150);

    const postDoiElems = computeLunarOrbitElements(lmPosEci, lmVelEci, tCur, moonPlane);
    expect(postDoiElems.periluneAltM).toBeGreaterThan(14_800);
    expect(postDoiElems.periluneAltM).toBeLessThan(15_800);

    // Coast half-orbit in exact 3-body gravity to actual PDI perilune (while CSM Columbia coasts in ~105 km orbit!)
    let bestPdiDist = Number.POSITIVE_INFINITY;
    let pdiState = { lmPosEci, lmVelEci, csmPosEci, csmVelEci, tCur, getCur };
    const coastStepSec = 0.5;
    const maxCoastSteps = Math.round((doiPlan.coastToPdiSec + 600) / coastStepSec);
    for (let i = 0; i < maxCoastSteps; i++) {
      const nextLm = rk4Step3BodyPointMass(lmPosEci, lmVelEci, tCur, coastStepSec, moonPlane);
      const nextCsm = rk4Step3BodyPointMass(csmPosEci, csmVelEci, tCur, coastStepSec, moonPlane);
      lmPosEci = nextLm.pos;
      lmVelEci = nextLm.vel;
      csmPosEci = nextCsm.pos;
      csmVelEci = nextCsm.vel;
      tCur += coastStepSec;
      getCur += coastStepSec;

      const dMoon = vecDistance(lmPosEci, getMoonStateInPlaneEci(tCur, moonPlane).positionEciM);
      if (dMoon < bestPdiDist) {
        bestPdiDist = dMoon;
        pdiState = { lmPosEci, lmVelEci, csmPosEci, csmVelEci, tCur, getCur };
      } else if (i > 100 && dMoon > bestPdiDist + 5) {
        break;
      }
    }
    assertMonotonic(pdiState.tCur);

    // -----------------------------------------------------------------------
    // HANDOFF 2: Exact MOON_INERTIAL -> MOON_TRANQUILITY_ENU conversion at PDI (ZERO reset!)
    // -----------------------------------------------------------------------
    const moonAtPdi = getMoonStateInPlaneEci(pdiState.tCur, moonPlane);
    const pdiPosMci = vecSub(pdiState.lmPosEci, moonAtPdi.positionEciM);
    const pdiVelMci = vecSub(pdiState.lmVelEci, moonAtPdi.velocityEciMps);
    const csmPosMci = vecSub(pdiState.csmPosEci, moonAtPdi.positionEciM);
    const csmVelMci = vecSub(pdiState.csmVelEci, moonAtPdi.velocityEciMps);

    // Face-up braking attitude matching LmPhysicsEngine / LUMINARY-099 convention:
    // +Z DPS thrust axis retrograde (-vel), +Y port pointing South (-moonPlane.basisZ), +X windows up!
    const pdiAttMci = buildCislunarAttitude(
      vecScale(pdiVelMci, -1),
      vecScale(moonPlane.basisZ, -1)
    );
    const siteEpochLonRad = computeTranquilitySiteEpochLonRad(
      pdiPosMci,
      pdiVelMci,
      pdiState.tCur,
      moonPlane,
      480_000
    );

    const handoff = convertLunarOrbitToLmInitial(
      pdiPosMci,
      pdiVelMci,
      pdiAttMci,
      ZERO_VEC3,
      pdiState.tCur,
      moonPlane,
      siteEpochLonRad,
      propTree,
      {
        getSec: pdiState.getCur,
        csmStateMci: {
          positionMciM: csmPosMci,
          velocityMciMps: csmVelMci,
        },
      }
    );

    // Load directly into LmPhysicsEngine via resetFromExactState (ZERO propellant or state reset!)
    const lmPhysics = new LmPhysicsEngine("PDI_FULL");
    const pdiSnap = lmPhysics.resetFromExactState(handoff.lmInitial);

    const pdiDatumAltM = getAltitudeAboveDatum(
      pdiSnap.positionEnuM,
      MOON_TRANQUILITY_GRAVITY_FRAME
    );
    const pdiDownrangeM = getDownrangeArcM(pdiSnap.positionEnuM, MOON_TRANQUILITY_GRAVITY_FRAME);
    const csmDatumAltM = getAltitudeAboveDatum(
      handoff.csmCompanion.positionM,
      MOON_TRANQUILITY_GRAVITY_FRAME
    );

    // Verify exact PDI orbital state, near-zero crossrange & lateral velocity, and zero propellant reset!
    expect(pdiDatumAltM).toBeGreaterThan(14_800);
    expect(pdiDatumAltM).toBeLessThan(15_800);
    expect(pdiDownrangeM).toBeGreaterThan(475_000);
    expect(pdiDownrangeM).toBeLessThan(485_000);
    expect(Math.abs(pdiSnap.crossrangeToTargetM)).toBeLessThan(1_000);
    expect(Math.abs(pdiSnap.velocityEnuMps[1])).toBeLessThan(5);
    expect(pdiSnap.horizontalSpeedMps).toBeGreaterThan(1_680);
    expect(pdiSnap.horizontalSpeedMps).toBeLessThan(1_705);
    expect(pdiSnap.velocityEnuMps[0]).toBeLessThan(-1_600); // Westward pass!
    expect(pdiSnap.propellant.dpsFuelKg).toBeCloseTo(propTree.lmDpsFuelKg, 6);
    expect(pdiSnap.propellant.dpsOxidizerKg).toBeCloseTo(propTree.lmDpsOxKg, 6);
    expect(pdiSnap.propellant.rcsPropellantKg).toBeCloseTo(propTree.lmRcsPropKg, 6);
    expect(pdiSnap.propellant.dpsPropellantTotalKg).toBeLessThan(
      LM5_DPS_FUEL_INITIAL_KG + LM5_DPS_OXIDIZER_INITIAL_KG - 80
    );
    expect(pdiSnap.getSec).toBeCloseTo(pdiState.getCur, 6);

    // CSM-107 Columbia continues overhead in its actual ~100-120 km circular lunar orbit
    expect(handoff.csmCompanion.vehicleModel).toBe("CSM_COLUMBIA");
    expect(handoff.csmCompanion.docked).toBe(false);
    expect(csmDatumAltM).toBeGreaterThan(95_000);
    expect(csmDatumAltM).toBeLessThan(125_000);
  }, 60_000);

  it("verifies sufficient-S-IVB TLI planning, exact 110 km DOI delta-V, default overhead CSM companion, and non-finite domain guards", () => {
    const plane = createApollo11InclinedMoonPlane();
    const r0 = EARTH_RADIUS + 185_200;
    const v0 = Math.sqrt(EARTH_MU / r0);
    const pos0 = vecScale(plane.basisX, r0);
    const vel0 = vecScale(plane.basisY, v0);

    // With 71,000 kg S-IVB propellant, S-IVB alone fully covers TLI with zero SPS makeup
    const plan = computeDynamicTliPlan(pos0, vel0, 720, 71_000, plane);
    expect(plan.s4bMarginSufficient).toBe(true);
    expect(plan.spsCompletionDvMps).toBe(0);
    expect(plan.spsCompletionBurnSec).toBe(0);
    expect(plan.estimatedBurnSec).toBeGreaterThan(250);
    expect(plan.estimatedBurnSec).toBeLessThan(310);
    expect(plan.targetVgoMps).toBeGreaterThanOrEqual(3_130);
    expect(plan.targetVgoMps).toBeLessThanOrEqual(3_170);
    expect(plan.predictedPeriluneAltM).not.toBeNull();

    // Non-finite tSec & propellant inputs produce finite TLI plan without NaN
    const guardedPlan = computeDynamicTliPlan(pos0, vel0, Number.NaN, Number.NaN, plane);
    expect(Number.isFinite(guardedPlan.tTliIgnSec)).toBe(true);
    expect(Number.isFinite(guardedPlan.targetVgoMps)).toBe(true);

    // Exact 110 km circular retrograde lunar orbit DOI burn
    const rOrb = MOON_RADIUS + 110_000;
    const vCirc = Math.sqrt(MOON_MU / rOrb);
    const posMci = vecScale(plane.basisX, rOrb);
    const velMci = vecScale(plane.basisY, -vCirc);
    const doi = computeDoiBurnDeltaVMci(posMci, velMci, 15_240);
    expect(doi.deltaVMagMps).toBeCloseTo(21.58, 1);
    expect(doi.coastToPdiSec).toBeGreaterThan(3_350);
    expect(doi.coastToPdiSec).toBeLessThan(3_500);

    // DOI domain guards: radial-only velocity (vHoriz === 0) & out-of-range targetPeriluneAltM
    const radialOnlyDoi = computeDoiBurnDeltaVMci(
      [0, 0, MOON_RADIUS + 100_000],
      [0, 0, 5],
      500_000
    );
    expect(Number.isFinite(radialOnlyDoi.deltaVMagMps)).toBe(true);
    expect(radialOnlyDoi.targetPeriluneAltM).toBe(100_000);
    // Resulting tangent velocity must be orthogonal to radial [0, 0, 1]
    expect(Math.abs(radialOnlyDoi.deltaVMciMps[2] + 5)).toBeLessThan(1e-6);

    // Non-finite energy guard in computeSpsTliCompletionDeltaVEci
    const badComp = computeSpsTliCompletionDeltaVEci(pos0, vel0, Number.NaN);
    expect(badComp.deltaVMagMps).toBe(0);

    // Default overhead CSM companion + unnormalized quaternion & negative/NaN propellant guards
    const propTree = createInitialFullPropellantTree();
    const siteLon = computeTranquilitySiteEpochLonRad(posMci, velMci, 360_000, plane, 480_000);
    const handoff = convertLunarOrbitToLmInitial(
      posMci,
      velMci,
      [2, 0, 0, 0], // unnormalized quaternion
      ZERO_VEC3,
      360_000,
      plane,
      siteLon,
      {
        ...propTree,
        lmDpsFuelKg: Number.NaN,
        lmDpsOxKg: -50,
        lmRcsPropKg: Number.POSITIVE_INFINITY,
      }
    );
    expect(handoff.lmInitial.dpsFuelKg).toBe(0);
    expect(handoff.lmInitial.dpsOxidizerKg).toBe(0);
    expect(handoff.lmInitial.rcsPropellantKg).toBe(0);
    expect(handoff.csmCompanion.id).toBe("csm-columbia");
    expect(handoff.csmCompanion.vehicleModel).toBe("CSM_COLUMBIA");
    expect(
      getAltitudeAboveDatum(handoff.csmCompanion.positionM, MOON_TRANQUILITY_GRAVITY_FRAME)
    ).toBeCloseTo(110_000, 1);
  });
});
