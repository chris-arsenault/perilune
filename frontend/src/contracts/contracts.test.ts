import { describe, expect, it } from "vitest";
import {
  AGC_BANK_WORDS,
  AGC_ERASABLE_WORDS,
  AGC_FIXED_BANKS,
  AGC_FIXED_WORDS,
  AGC_MCT_HZ,
  AGC_MCT_SEC,
  AGC_PIPA_PULSE_MPS,
  APOLLO11_LAUNCH_AZIMUTH_DEG,
  APOLLO11_PARKING_ORBIT_ALT_M,
  APOLLO_STACK_ORBIT_PAYLOAD_MASS_KG,
  APOLLO_STACK_PAYLOAD_MASS_KG,
  APOLLO_TLI_GET_OFFSET_SEC,
  AgcChannelIds,
  CISLUNAR_LOI_STAGE,
  CM_REENTRY_SPEC,
  CSM_SPEC,
  DEFAULT_STAGE_ID,
  DEG_TO_RAD,
  EARTH_BODY,
  EARTH_INERTIAL_FRAME_DESCRIPTOR,
  EARTH_KSC_FRAME_DESCRIPTOR,
  EARTH_MOON_DISTANCE_M,
  EARTH_OMEGA,
  EARTH_RADIUS,
  EARTH_RECOVERY_FRAME_DESCRIPTOR,
  IDENTITY_MAT3,
  IDENTITY_QUAT,
  KSC_LC39A_FRAME,
  LAUNCH_TLI_STAGE,
  LM_ASCENT_SPEC,
  LM_STACK_MASS_KG,
  LUNAR_ASCENT_RENDEZVOUS_STAGE,
  LUNAR_SOI_RADIUS_M,
  MOON_BODY,
  MOON_INERTIAL_FRAME_DESCRIPTOR,
  MOON_J2,
  MOON_MU,
  MOON_OMEGA,
  MOON_ORBIT_OMEGA_RAD_S,
  MOON_RADIUS,
  MOON_TRANQUILITY_FRAME_DESCRIPTOR,
  PACIFIC_RECOVERY_FRAME,
  POWERED_DESCENT_STAGE,
  REFERENCE_FRAME_DESCRIPTORS,
  SATURN_V_GEOMETRY,
  SATURN_V_INTERSTAGE_MASS_KG,
  SATURN_V_LES_MASS_KG,
  SATURN_V_LIFTOFF_MASS_KG,
  SATURN_V_STAGES,
  SIVB_TLI_SPEC,
  STANDARD_G0,
  TEI_REENTRY_SPLASHDOWN_STAGE,
  TRANQUILITY_BASE_FRAME,
  TRANQUILITY_LAT_DEG,
  TRANQUILITY_LON_DEG,
  ZERO_VEC3,
  bodyFixedToSurfaceEnu,
  getCelestialBody,
  getDefaultPresetForStage,
  getStageDescriptor,
  localEnuToBodyInertial,
  surfaceEnuToBodyFixed,
  type AgcSnapshot,
  type AgcSourceLocation,
  type AscentPhase,
  type AscentRendezvousTelemetry,
  type AscentScenarioPreset,
  type FullVehiclePropellantTree,
  type GuidancePhase,
  type KlumppState,
  type LaunchVehicleTelemetry,
  type LvdcSnapshot,
  type MissionContinuityTelemetry,
  type MissionEvent,
  type ObservatorySnapshot,
  type ReentryPhase,
  type ReentryScenarioPreset,
  type ReentryTelemetry,
  type RenderOverlayFlags,
  type SimCommand,
  type SimScenarioPreset,
  type VehicleState6Dof,
  type WorkerToUiMessage,
} from "./index";

describe("Perilune shared domain contracts", () => {
  it("exposes exact SI lunar and Block II AGC constants", () => {
    expect(MOON_MU).toBe(4.902800066e12);
    expect(MOON_RADIUS).toBe(1_737_400);
    expect(MOON_J2).toBe(2.0326e-4);
    expect(MOON_OMEGA).toBe(2.6616995e-6);
    expect(STANDARD_G0).toBe(9.80665);

    expect(AGC_MCT_HZ).toBeCloseTo(85_333.333333, 4);
    expect(AGC_MCT_SEC).toBeCloseTo(11.71875e-6, 12);
    expect(AGC_MCT_HZ * AGC_MCT_SEC).toBeCloseTo(1, 12);
    expect(AGC_PIPA_PULSE_MPS).toBe(0.0585);
    expect(AGC_ERASABLE_WORDS).toBe(2048);
    expect(AGC_FIXED_BANKS).toBe(36);
    expect(AGC_BANK_WORDS).toBe(1024);
    expect(AGC_FIXED_WORDS).toBe(36_864);

    expect(TRANQUILITY_LAT_DEG).toBeCloseTo(0.67408, 5);
    expect(TRANQUILITY_LON_DEG).toBeCloseTo(23.47297, 5);
  });

  it("defines identity math constants consistent with [w, x, y, z] quaternion convention", () => {
    expect(ZERO_VEC3).toEqual([0, 0, 0]);
    expect(IDENTITY_QUAT).toEqual([1, 0, 0, 0]);
    expect(IDENTITY_MAT3).toHaveLength(9);
    expect(IDENTITY_MAT3[0]).toBe(1);
    expect(IDENTITY_MAT3[4]).toBe(1);
    expect(IDENTITY_MAT3[8]).toBe(1);
  });

  it("maps authentic Block II AGC octal channel IDs without collisions", () => {
    expect(AgcChannelIds.CHAN_L).toBe(0o1);
    expect(AgcChannelIds.CHAN_Q).toBe(0o2);
    expect(AgcChannelIds.CHAN_HISCALAR).toBe(0o3);
    expect(AgcChannelIds.CHAN_LOSCALAR).toBe(0o4);
    expect(AgcChannelIds.CHAN_PYJETS).toBe(0o5);
    expect(AgcChannelIds.CHAN_ROLLJETS).toBe(0o6);
    expect(AgcChannelIds.CHAN_SUPERBNK).toBe(0o7);
    expect(AgcChannelIds.CHAN_DSKY_OUT).toBe(0o10);
    expect(AgcChannelIds.CHAN_DSALMOUT).toBe(0o11);
    expect(AgcChannelIds.CHAN_GIMBAL_CMD).toBe(0o12);
    expect(AgcChannelIds.CHAN_RADAR_CTRL).toBe(0o13);
    expect(AgcChannelIds.CHAN_DPS_THROTTLE).toBe(0o14);
    expect(AgcChannelIds.CHAN_DSKY_IN).toBe(0o15);
    expect(AgcChannelIds.CHAN_MODE_FLAGS).toBe(0o30);
    expect(AgcChannelIds.CHAN_HAND_CTRL).toBe(0o31);
    expect(AgcChannelIds.CHAN_PROCEED).toBe(0o32);
    expect(AgcChannelIds.CHAN_RADAR_DATA).toBe(0o33);

    const channelValues = Object.values(AgcChannelIds);
    expect(new Set(channelValues).size).toBe(channelValues.length);
  });

  it("supports strongly typed SimCommand, RenderOverlayFlags, and telemetry shapes", () => {
    const commands: SimCommand[] = [
      { type: "INIT", stageId: "POWERED_DESCENT", preset: "PDI_FULL" },
      { type: "LOAD_STAGE", stageId: "LAUNCH_TLI", preset: "LAUNCH_FULL" },
      { type: "DSKY_KEY", key: "VERB" },
      { type: "INJECT_RR_OVERLOAD" },
      { type: "REDESIGNATE_LPD", downrangeClicks: 2, crossrangeClicks: -1 },
      { type: "ROD_CLICK", deltaClicks: 1 },
      { type: "STEP_SINGLE_CYCLE" },
    ];
    expect(commands).toHaveLength(7);

    const overlays: RenderOverlayFlags = {
      terrainContours: true,
      craterLabels: true,
      radarBeams: true,
      velocityVectors: true,
      thrustAndRcsPlumes: true,
      trajectoryRibbon: true,
      predictedPath: true,
      lpdReticle: false,
      contactProbes: true,
      starfield: true,
      bloomGlow: true,
    };
    expect(overlays.bloomGlow).toBe(true);

    // Compile-time structural type check for core snapshot interfaces
    type AssertKeys = {
      agcCycle: AgcSnapshot["registers"]["cycles"];
      altitude: VehicleState6Dof["altitudeM"];
      phase: ObservatorySnapshot["phase"];
      program: KlumppState["program"];
      cpuAddress: AgcSourceLocation["cpuAddress"];
    };
    const check: AssertKeys = {
      agcCycle: 0,
      altitude: 15_240,
      phase: "P65_AUTO_LAND",
      program: 70,
      cpuAddress: 0o4000,
    };
    expect(check.phase).toBe("P65_AUTO_LAND");
    expect(check.program).toBe(70);
    expect(check.cpuAddress).toBe(0o4000);
  });

  it("provides exact Earth/Moon body constants and reversible ENU <-> body-fixed transforms", () => {
    expect(getCelestialBody("MOON")).toEqual(MOON_BODY);
    expect(getCelestialBody("EARTH")).toEqual(EARTH_BODY);
    expect(MOON_BODY.hasAtmosphere).toBe(false);
    expect(EARTH_BODY.hasAtmosphere).toBe(true);
    expect(EARTH_BODY.surfaceGravityMps2).toBeCloseTo(9.81997, 3);
    expect(POWERED_DESCENT_STAGE.id).toBe("POWERED_DESCENT");
    expect(POWERED_DESCENT_STAGE.frame).toEqual(MOON_TRANQUILITY_FRAME_DESCRIPTOR);

    for (const origin of [TRANQUILITY_BASE_FRAME, KSC_LC39A_FRAME, PACIFIC_RECOVERY_FRAME]) {
      const sampleEnu: readonly [number, number, number] = [12_340, -4_560, 185_000];
      const bf = surfaceEnuToBodyFixed(sampleEnu, origin);
      const back = bodyFixedToSurfaceEnu(bf, origin);
      expect(back[0]).toBeCloseTo(sampleEnu[0], 6);
      expect(back[1]).toBeCloseTo(sampleEnu[1], 6);
      expect(back[2]).toBeCloseTo(sampleEnu[2], 6);
    }

    const moonInertial = localEnuToBodyInertial(
      [0, 0, 15_240],
      [-1_690, 0, 0],
      MOON_TRANQUILITY_FRAME_DESCRIPTOR
    );
    expect(moonInertial.rInertialM[2]).toBeCloseTo(MOON_RADIUS + 15_240, 6);
    expect(moonInertial.vInertialMps[0]).toBeCloseTo(
      -1_690 +
        MOON_OMEGA * Math.cos((TRANQUILITY_LAT_DEG * Math.PI) / 180) * (MOON_RADIUS + 15_240),
      4
    );
  });

  it("defines authentic SA-506 Saturn V stage specs, liftoff mass, and TWR", () => {
    const [s1c, s2, s4b] = SATURN_V_STAGES;
    expect(s1c.stage).toBe(1);
    expect(s1c.name).toBe("S-IC");
    expect(s1c.engineName).toBe("F-1");
    expect(s1c.engineCount).toBe(5);
    expect(s1c.dryMassKg).toBe(130_000);
    expect(s1c.propellantMassKg).toBe(2_149_000);
    expect(s1c.thrustSeaLevelN).toBe(33_850_000);
    expect(s1c.thrustVacN).toBe(38_700_000);
    expect(s1c.ispSeaLevelSec).toBe(263);
    expect(s1c.ispVacSec).toBe(304);
    expect(s1c.gimbalMaxRad).toBeCloseTo(5.1 * DEG_TO_RAD, 10);
    expect(s1c.centerCutoffSec).toBe(135.2);

    expect(s2.stage).toBe(2);
    expect(s2.name).toBe("S-II");
    expect(s2.engineName).toBe("J-2");
    expect(s2.engineCount).toBe(5);
    expect(s2.dryMassKg).toBe(36_200);
    expect(s2.propellantMassKg).toBe(456_100);
    expect(s2.thrustVacN).toBe(5_115_000);
    expect(s2.thrustSeaLevelN).toBe(2_429_929);
    expect(s2.ispVacSec).toBe(421);
    expect(s2.ispSeaLevelSec).toBe(200);
    expect(s2.gimbalMaxRad).toBeCloseTo(7.0 * DEG_TO_RAD, 10);
    expect(s2.centerCutoffSec).toBe(460.6);

    expect(s4b.stage).toBe(3);
    expect(s4b.name).toBe("S-IVB");
    expect(s4b.engineName).toBe("J-2");
    expect(s4b.engineCount).toBe(1);
    expect(s4b.dryMassKg).toBe(13_500);
    expect(s4b.propellantMassKg).toBe(108_600);
    expect(s4b.thrustVacN).toBe(1_001_000);
    expect(s4b.thrustSeaLevelN).toBe(475_534);
    expect(s4b.ispVacSec).toBe(421);
    expect(s4b.ispSeaLevelSec).toBe(200);
    expect(s4b.gimbalMaxRad).toBeCloseTo(7.0 * DEG_TO_RAD, 10);
    expect(s4b.centerCutoffSec).toBeNull();

    expect(SATURN_V_INTERSTAGE_MASS_KG).toBe(5_200);
    expect(SATURN_V_LES_MASS_KG).toBe(4_170);
    expect(APOLLO_STACK_PAYLOAD_MASS_KG).toBe(49_700);
    expect(APOLLO_STACK_ORBIT_PAYLOAD_MASS_KG).toBe(45_530);

    const summedLiftoffMassKg =
      SATURN_V_STAGES.reduce((acc, s) => acc + s.dryMassKg + s.propellantMassKg, 0) +
      SATURN_V_INTERSTAGE_MASS_KG +
      APOLLO_STACK_PAYLOAD_MASS_KG;
    expect(summedLiftoffMassKg).toBe(2_948_300);
    expect(SATURN_V_LIFTOFF_MASS_KG).toBe(summedLiftoffMassKg);

    const liftoffTwr = s1c.thrustSeaLevelN / (SATURN_V_LIFTOFF_MASS_KG * STANDARD_G0);
    expect(liftoffTwr).toBeGreaterThan(1.16);
    expect(liftoffTwr).toBeLessThan(1.18);
    expect(liftoffTwr).toBeCloseTo(1.17, 2);

    // Choked-nozzle consistency: constant mass flow implies F_SL / F_vac ≈ Isp_SL / Isp_vac
    for (const stage of SATURN_V_STAGES) {
      const thrustRatio = stage.thrustSeaLevelN / stage.thrustVacN;
      const ispRatio = stage.ispSeaLevelSec / stage.ispVacSec;
      expect(Math.abs(thrustRatio - ispRatio)).toBeLessThan(0.01);
    }
  });

  it("defines contiguous SA-506 Saturn V geometry and KSC LC-39A pad dimensions", () => {
    expect(SATURN_V_GEOMETRY.totalHeightM).toBe(110.6);
    expect(SATURN_V_GEOMETRY.s1c.zBaseM).toBe(0);
    expect(SATURN_V_GEOMETRY.s1c.zTopM).toBe(42.1);
    expect(SATURN_V_GEOMETRY.s1c.radiusM).toBe(5.03);
    expect(SATURN_V_GEOMETRY.s1c.finSpanRadiusM).toBe(9.1);
    expect(SATURN_V_GEOMETRY.s1c.finCount).toBe(4);
    expect(SATURN_V_GEOMETRY.s1c.engineGimbalPlaneZM).toBe(0);

    expect(SATURN_V_GEOMETRY.interstage.zBaseM).toBe(SATURN_V_GEOMETRY.s1c.zTopM);
    expect(SATURN_V_GEOMETRY.interstage.zTopM).toBe(48.2);
    expect(SATURN_V_GEOMETRY.interstage.radiusM).toBe(5.03);

    expect(SATURN_V_GEOMETRY.s2.zBaseM).toBe(SATURN_V_GEOMETRY.interstage.zTopM);
    expect(SATURN_V_GEOMETRY.s2.zTopM).toBe(67.0);
    expect(SATURN_V_GEOMETRY.s2.radiusM).toBe(5.03);

    expect(SATURN_V_GEOMETRY.s4b.zBaseM).toBe(SATURN_V_GEOMETRY.s2.zTopM);
    expect(SATURN_V_GEOMETRY.s4b.zTopM).toBe(85.5);
    expect(SATURN_V_GEOMETRY.s4b.radiusM).toBe(3.3);

    expect(SATURN_V_GEOMETRY.sla.zBaseM).toBe(SATURN_V_GEOMETRY.s4b.zTopM);
    expect(SATURN_V_GEOMETRY.sla.zTopM).toBe(94.0);
    expect(SATURN_V_GEOMETRY.sla.radiusBottomM).toBe(3.3);
    expect(SATURN_V_GEOMETRY.sla.radiusTopM).toBe(1.95);

    expect(SATURN_V_GEOMETRY.csm.zBaseM).toBe(SATURN_V_GEOMETRY.sla.zTopM);
    expect(SATURN_V_GEOMETRY.csm.zTopM).toBe(100.5);
    expect(SATURN_V_GEOMETRY.csm.radiusM).toBe(1.95);

    expect(SATURN_V_GEOMETRY.les.zBaseM).toBe(SATURN_V_GEOMETRY.csm.zTopM);
    expect(SATURN_V_GEOMETRY.les.zTopM).toBe(SATURN_V_GEOMETRY.totalHeightM);

    expect(SATURN_V_GEOMETRY.pad.padDeckZ).toBe(0);
    expect(SATURN_V_GEOMETRY.pad.lutHeightM).toBe(120);
    expect(SATURN_V_GEOMETRY.pad.lutOffsetEnuM).toEqual([-24, 0, 0]);
  });

  it("exposes KSC LC-39A Earth frame descriptor, launch constants, and LAUNCH_TLI_STAGE", () => {
    expect(EARTH_KSC_FRAME_DESCRIPTOR).toEqual({
      id: "EARTH_KSC_ENU",
      bodyId: "EARTH",
      kind: "LOCAL_ENU",
      originLatDeg: KSC_LC39A_FRAME.latDeg,
      originLonDeg: KSC_LC39A_FRAME.lonDeg,
      label: "KSC LC-39A ENU",
    });
    expect(APOLLO11_LAUNCH_AZIMUTH_DEG).toBe(72.0);
    expect(APOLLO11_PARKING_ORBIT_ALT_M).toBe(185_200);

    expect(LAUNCH_TLI_STAGE).toEqual({
      id: "LAUNCH_TLI",
      label: "Apollo 11 Saturn V Launch",
      shortLabel: "LAUNCH",
      primaryBody: "EARTH",
      frame: EARTH_KSC_FRAME_DESCRIPTOR,
      activeVehicle: "SATURN_V",
      flightComputer: "LVDC",
      presets: ["FULL_MISSION", "LAUNCH_FULL", "MAX_Q", "STAGING_S1C", "SII_BURN", "ORBIT_INSERT"],
      maxTimeScale: 16,
      defaultControlMode: {
        AUTO: "PGNS_AUTO",
        MANUAL: "MANUAL_DIRECT",
      },
    });
    expect(POWERED_DESCENT_STAGE.maxTimeScale).toBe(16);
    expect(POWERED_DESCENT_STAGE.defaultControlMode).toEqual({
      AUTO: "PGNS_AUTO",
      MANUAL: "P66_ROD",
    });

    expect(DEFAULT_STAGE_ID).toBe("LAUNCH_TLI");
    expect(getStageDescriptor("LAUNCH_TLI")).toBe(LAUNCH_TLI_STAGE);
    expect(getStageDescriptor("CISLUNAR_LOI")).toBe(CISLUNAR_LOI_STAGE);
    expect(getStageDescriptor("POWERED_DESCENT")).toBe(POWERED_DESCENT_STAGE);
    expect(getStageDescriptor("LUNAR_ASCENT_RENDEZVOUS")).toBe(LUNAR_ASCENT_RENDEZVOUS_STAGE);
    expect(getStageDescriptor("TEI_REENTRY_SPLASHDOWN")).toBe(TEI_REENTRY_SPLASHDOWN_STAGE);
    expect(getDefaultPresetForStage("LAUNCH_TLI")).toBe("FULL_MISSION");
    expect(getDefaultPresetForStage("CISLUNAR_LOI")).toBe("TLI_FULL");
    expect(getDefaultPresetForStage("POWERED_DESCENT")).toBe("PDI_FULL");
    expect(getDefaultPresetForStage("LUNAR_ASCENT_RENDEZVOUS")).toBe("ASCENT_FULL");
    expect(getDefaultPresetForStage("TEI_REENTRY_SPLASHDOWN")).toBe("TEI_FULL");

    // Verify TEI_REENTRY_SPLASHDOWN stage descriptor and authentic Apollo 11 CM-107 reentry specs
    expect(TEI_REENTRY_SPLASHDOWN_STAGE).toEqual({
      id: "TEI_REENTRY_SPLASHDOWN",
      label: "Apollo 11 TEI, Reentry & Splashdown",
      shortLabel: "RETURN",
      primaryBody: "EARTH",
      frame: EARTH_INERTIAL_FRAME_DESCRIPTOR,
      activeVehicle: "CSM_COLUMBIA",
      flightComputer: "CMC_COLOSSUS",
      presets: [
        "TEI_FULL",
        "TRANSEARTH_COAST",
        "SM_JETTISON",
        "ENTRY_INTERFACE",
        "CHUTES_SPLASHDOWN",
      ],
      maxTimeScale: 4096,
      defaultControlMode: {
        AUTO: "PGNS_AUTO",
        MANUAL: "MANUAL_DIRECT",
      },
    });
    expect(CM_REENTRY_SPEC.cmEntryDryMassKg).toBe(5_440);
    expect(CM_REENTRY_SPEC.cmRcsPropellantKg).toBe(110);
    expect(CM_REENTRY_SPEC.cmEntryTotalMassKg).toBe(5_550);
    expect(CM_REENTRY_SPEC.cmRcsJetCount).toBe(12);
    expect(CM_REENTRY_SPEC.cmRcsJetThrustN).toBe(414);
    expect(CM_REENTRY_SPEC.cmRcsIspVacSec).toBe(290);
    expect(CM_REENTRY_SPEC.cmDiameterM).toBe(3.91);
    expect(CM_REENTRY_SPEC.cmReferenceAreaM2).toBe(12.02);
    expect(CM_REENTRY_SPEC.cmNoseRadiusM).toBe(4.69);
    expect(CM_REENTRY_SPEC.hypersonicCd).toBe(1.28);
    expect(CM_REENTRY_SPEC.hypersonicCl).toBe(0.384);
    expect(CM_REENTRY_SPEC.hypersonicCl / CM_REENTRY_SPEC.hypersonicCd).toBeCloseTo(0.3, 6);
    expect(CM_REENTRY_SPEC.subsonicCd).toBe(1.05);
    expect(CM_REENTRY_SPEC.entryInterfaceAltM).toBe(121_920);
    expect(CM_REENTRY_SPEC.targetEntryGammaDeg).toBe(-6.48);
    expect(CM_REENTRY_SPEC.drogueDeployAltM).toBe(7_315);
    expect(CM_REENTRY_SPEC.drogueCount).toBe(2);
    expect(CM_REENTRY_SPEC.drogueCdAreaM2).toBe(44.0);
    expect(CM_REENTRY_SPEC.mainDeployAltM).toBe(3_048);
    expect(CM_REENTRY_SPEC.mainCount).toBe(3);
    expect(CM_REENTRY_SPEC.mainCdAreaM2).toBe(1_220.0);
    expect(CM_REENTRY_SPEC.blackoutHeatFluxThresholdWcm2).toBe(15.0);
    expect(CM_REENTRY_SPEC.pacificTargetLatDeg).toBe(13.3167);
    expect(CM_REENTRY_SPEC.pacificTargetLonDeg).toBe(-169.15);
    expect(CM_REENTRY_SPEC.apollo11TeiGetOffsetSec).toBe(487_422);
    expect(CM_REENTRY_SPEC.apollo11EiGetOffsetSec).toBe(702_185);

    // Verify LUNAR_ASCENT_RENDEZVOUS stage descriptor and authentic Grumman LM-5 Ascent specs
    expect(LUNAR_ASCENT_RENDEZVOUS_STAGE).toEqual({
      id: "LUNAR_ASCENT_RENDEZVOUS",
      label: "Apollo 11 Lunar Ascent & Rendezvous",
      shortLabel: "ASCENT",
      primaryBody: "MOON",
      frame: MOON_TRANQUILITY_FRAME_DESCRIPTOR,
      activeVehicle: "LM_EAGLE_ASCENT",
      flightComputer: "LGC_LUMINARY",
      presets: ["ASCENT_FULL", "ASCENT_LIFTOFF", "CSI_BURN", "TPI_RENDEZVOUS", "LUNAR_DOCKING"],
      maxTimeScale: 1_024,
      defaultControlMode: {
        AUTO: "PGNS_AUTO",
        MANUAL: "MANUAL_DIRECT",
      },
    });
    expect(LM_ASCENT_SPEC.dryMassKg).toBe(2_360);
    expect(LM_ASCENT_SPEC.apsPropellantLoadedKg).toBe(2_319);
    expect(LM_ASCENT_SPEC.apsThrustVacN).toBe(15_570);
    expect(LM_ASCENT_SPEC.apsIspVacSec).toBe(311);
    expect(LM_ASCENT_SPEC.rcsJetCount).toBe(16);
    expect(LM_ASCENT_SPEC.rcsJetThrustN).toBe(445);
    expect(LM_ASCENT_SPEC.rcsIspVacSec).toBe(290);
    expect(LM_ASCENT_SPEC.descentStageLeftBehindDryMassKg).toBe(2_034);
    expect(LM_ASCENT_SPEC.targetInsertionAltM).toBe(18_300);
    expect(LM_ASCENT_SPEC.targetInsertionApoluneAltM).toBe(87_000);
    expect(LM_ASCENT_SPEC.targetInsertionRadialVelMps).toBe(9.8);
    expect(LM_ASCENT_SPEC.targetInsertionHorizVelMps).toBe(1_686);
    expect(LM_ASCENT_SPEC.nominalCsmOrbitAltM).toBe(110_000);
    expect(LM_ASCENT_SPEC.coellipticDeltaAltM).toBe(27_800);
    expect(LM_ASCENT_SPEC.tpiElevationDeg).toBe(26.6);
    expect(LM_ASCENT_SPEC.apollo11AscentGetOffsetSec).toBe(447_720);

    // Verify CISLUNAR_LOI stage descriptor and physical Apollo 11 cislunar constants
    expect(CISLUNAR_LOI_STAGE).toEqual({
      id: "CISLUNAR_LOI",
      label: "Apollo 11 TLI, Coast & LOI",
      shortLabel: "CISLUNAR",
      primaryBody: "EARTH",
      frame: EARTH_INERTIAL_FRAME_DESCRIPTOR,
      activeVehicle: "CSM_COLUMBIA",
      flightComputer: "CMC_COLOSSUS",
      presets: [
        "TLI_FULL",
        "TLI_BURN",
        "TDE_DOCKING",
        "TRANSLUNAR_COAST",
        "LOI_BURN",
        "LUNAR_ORBIT_DOI",
      ],
      maxTimeScale: 4096,
      defaultControlMode: {
        AUTO: "PGNS_AUTO",
        MANUAL: "MANUAL_DIRECT",
      },
    });
    expect(EARTH_MOON_DISTANCE_M).toBe(384_400_000);
    expect(LUNAR_SOI_RADIUS_M).toBe(66_183_000);
    expect(APOLLO_TLI_GET_OFFSET_SEC).toBe(9_846);
    expect(LM_STACK_MASS_KG).toBe(15_103);
    expect(MOON_ORBIT_OMEGA_RAD_S).toBeCloseTo(2.6653144e-6, 11);
    expect(CSM_SPEC.dryMassKg).toBe(11_900);
    expect(CSM_SPEC.cmDryMassKg + CSM_SPEC.smDryMassKg).toBe(CSM_SPEC.dryMassKg);
    expect(CSM_SPEC.spsPropellantCapacityKg).toBe(18_413);
    expect(CSM_SPEC.spsThrustVacN).toBe(91_188);
    expect(CSM_SPEC.spsIspVacSec).toBe(314.5);
    expect(CSM_SPEC.smRcsJetCount).toBe(16);
    expect(CSM_SPEC.smRcsJetThrustN).toBe(445);
    expect(SIVB_TLI_SPEC.dryMassKg).toBe(15_300);
    expect(SIVB_TLI_SPEC.initialPropellantKg).toBe(69_700);
    expect(SIVB_TLI_SPEC.thrustVacN).toBe(894_364);
    expect(SIVB_TLI_SPEC.ispVacSec).toBe(428.7);

    expect(EARTH_INERTIAL_FRAME_DESCRIPTOR).toEqual({
      id: "EARTH_INERTIAL",
      bodyId: "EARTH",
      kind: "BODY_INERTIAL",
      originLatDeg: 0,
      originLonDeg: 0,
      label: "Earth Inertial (ECI)",
    });
    expect(MOON_INERTIAL_FRAME_DESCRIPTOR).toEqual({
      id: "MOON_INERTIAL",
      bodyId: "MOON",
      kind: "BODY_INERTIAL",
      originLatDeg: 0,
      originLonDeg: 0,
      label: "Moon Inertial (MCI)",
    });
    expect(EARTH_RECOVERY_FRAME_DESCRIPTOR).toEqual({
      id: "EARTH_RECOVERY_ENU",
      bodyId: "EARTH",
      kind: "LOCAL_ENU",
      originLatDeg: 13.3167,
      originLonDeg: -169.15,
      label: "Pacific Recovery ENU (USS Hornet)",
    });
    expect(REFERENCE_FRAME_DESCRIPTORS).toEqual({
      MOON_TRANQUILITY_ENU: MOON_TRANQUILITY_FRAME_DESCRIPTOR,
      MOON_INERTIAL: MOON_INERTIAL_FRAME_DESCRIPTOR,
      EARTH_KSC_ENU: EARTH_KSC_FRAME_DESCRIPTOR,
      EARTH_RECOVERY_ENU: EARTH_RECOVERY_FRAME_DESCRIPTOR,
      EARTH_INERTIAL: EARTH_INERTIAL_FRAME_DESCRIPTOR,
    });

    // KSC LC-39A pad rest velocity in ECI equals Earth's eastward surface rotation (~408 m/s)
    const padInertial = localEnuToBodyInertial(ZERO_VEC3, ZERO_VEC3, EARTH_KSC_FRAME_DESCRIPTOR);
    expect(padInertial.rInertialM[2]).toBeCloseTo(EARTH_RADIUS, 4);
    expect(padInertial.vInertialMps[0]).toBeCloseTo(
      EARTH_OMEGA * Math.cos(KSC_LC39A_FRAME.latDeg * DEG_TO_RAD) * EARTH_RADIUS,
      4
    );

    // Compile-time structural check for Launch telemetry, generalized Klumpp program, and nullable READY terrainMeta
    const launchPhase: ObservatorySnapshot["phase"] = "S1C_BOOST";
    const launchProg: KlumppState["program"] = 11;
    const futureProg: KlumppState["program"] = 30;
    const stageEvent: MissionEvent["kind"] = "STAGE";
    const readyMsg: WorkerToUiMessage = {
      type: "READY",
      romName: "COLOSSUS-249",
      romVersion: "1.0",
      terrainMeta: null,
      stage: LAUNCH_TLI_STAGE,
    };
    const sampleLaunchTelemetry: LaunchVehicleTelemetry = {
      activeStage: 1,
      stageName: "S-IC",
      enginesActive: 5,
      enginesTotal: 5,
      centerEngineCutoff: false,
      interstageAttached: true,
      lesAttached: true,
      holdDownReleased: true,
      towerCleared: false,
      axialGLoad: 1.17,
      stagePropellantKg: 2_149_000,
      stagePropellantInitialKg: 2_149_000,
      stagePropellantPct: 100,
      aero: {
        machNumber: 0.05,
        dynamicPressurePa: 180,
        maxQPa: 180,
        angleOfAttackDeg: 0,
        sideslipDeg: 0,
        dragN: 5000,
        normalForceN: 0,
        aeroAsymmetryTorqueBodyNm: ZERO_VEC3,
        windSpeedEnuMps: ZERO_VEC3,
      },
      atmosphere: {
        altitudeM: 0,
        densityKgM3: 1.225,
        pressurePa: 101_325,
        temperatureK: 288.15,
        speedOfSoundMps: 340.3,
      },
      launchAzimuthDeg: APOLLO11_LAUNCH_AZIMUTH_DEG,
      downrangeM: 0,
      gimbalPitchRad: 0,
      gimbalYawRad: 0,
      engineThrustN: 33_850_000,
      engineIspSec: 263,
    };
    expect(launchPhase).toBe("S1C_BOOST");
    expect(launchProg).toBe(11);
    expect(futureProg).toBe(30);
    expect(stageEvent).toBe("STAGE");
    expect(readyMsg.type).toBe("READY");
    expect(readyMsg.terrainMeta).toBeNull();
    const sampleLvdc: LvdcSnapshot = {
      mode: "S1C_BOOST",
      authority: "LVDC_PRIMARY",
      activeStage: 1,
      cycleCount: 12_190,
      majorModeLabel: "S-IC BOOST",
      igmPitchCmdDeg: 18.5,
      igmYawCmdDeg: 0,
      igmRollCmdDeg: 18,
      gimbalPitchCmdRad: 0.01,
      gimbalYawCmdRad: 0,
      targetOrbitAltKm: 185.2,
      velocityToGoMps: 7_200,
      timeToCutoffSec: 650,
      injectionTimeSec: null,
      navSpeedMps: 600,
      navAltitudeM: 12_000,
      discreteFlags: {
        holdDownRelease: true,
        centerEngineCutoff: false,
        stageSepArm: false,
        interstageJettison: false,
        lesJettison: false,
        engineCutoff: false,
      },
    };
    const lvdcSnapField: ObservatorySnapshot["lvdc"] = sampleLvdc;
    expect(lvdcSnapField?.authority).toBe("LVDC_PRIMARY");
    expect(sampleLaunchTelemetry.activeStage).toBe(1);

    // Unified continuous mission continuity & propellant-tree contracts
    const undockPhase: GuidancePhase = "LM_UNDOCKING";
    const doiPhase: GuidancePhase = "DOI_BURN";
    const fullMissionPreset: SimScenarioPreset = "FULL_MISSION";
    const lunarDoiPreset: SimScenarioPreset = "LUNAR_ORBIT_DOI";
    const propTree: FullVehiclePropellantTree = {
      s1cPropKg: 2_149_000,
      s2PropKg: 456_100,
      s4bPropKg: 108_600,
      spsPropKg: 18_100,
      smRcsPropKg: 600,
      lmDpsFuelKg: 3_154,
      lmDpsOxKg: 5_046,
      lmApsPropKg: 2_319,
      lmRcsPropKg: 287,
      lmGearDeployFrac: 0,
      lmUndocked: false,
    };
    const missionContinuity: MissionContinuityTelemetry = {
      continuousMission: true,
      activeLeg: "LAUNCH",
      missionElapsedSec: 0,
      propellants: propTree,
      handoffCount: 0,
      tliWindowSec: null,
      mcc2DeltaVMps: null,
      doiWindowSec: null,
    };
    const missionField: ObservatorySnapshot["mission"] = missionContinuity;
    const ascentPhase: AscentPhase = "TPI_BURN";
    const ascentPreset: AscentScenarioPreset = "TPI_RENDEZVOUS";
    const sampleAscentTelemetry: AscentRendezvousTelemetry = {
      staged: true,
      apsIgnited: false,
      apsThrustN: 0,
      apsIspSec: 311,
      apsPropellantKg: 140,
      apsPropellantInitialKg: 2_319,
      apsPropellantPct: (140 / 2_319) * 100,
      burnElapsedSec: 435,
      targetInsertionAltM: 18_300,
      targetHorizVelMps: 1_686,
      velocityToGoMps: 0,
      timeToCutoffSec: 0,
      csmRangeM: 60_500,
      csmRangeRateMps: -8.2,
      csmElevationDeg: 26.6,
      csmPhaseAngleDeg: 1.7,
      csmAltitudeM: 110_000,
      deltaAltitudeM: 27_800,
      radarLocked: true,
      activeManeuver: "TPI",
      nextManeuverEtaSec: 0,
      nextManeuverDvMps: 8.1,
      docked: false,
      descentStagePosEnuM: null,
      lunarOrbitPeriluneAltM: 82_200,
      lunarOrbitApoluneAltM: 82_200,
      lunarOrbitEccentricity: 0,
    };
    const ascentSnapField: ObservatorySnapshot["ascent"] = sampleAscentTelemetry;
    const reentryPhase: ReentryPhase = "ENTRY_PLASMA";
    const reentryPreset: ReentryScenarioPreset = "ENTRY_INTERFACE";
    const sampleReentryTelemetry: ReentryTelemetry = {
      lmJettisoned: true,
      smJettisoned: true,
      spsIgnited: false,
      spsThrustN: 0,
      spsPropellantKg: 720,
      teiVgoMps: 0,
      teiBurnTimeRemSec: 0,
      earthDistanceM: EARTH_RADIUS + 56_000,
      earthAltitudeM: 56_000,
      earthSpeedMps: 9_600,
      flightPathAngleDeg: -1.8,
      predictedEntryPerigeeAltM: 38_500,
      predictedEntryGammaDeg: -6.48,
      machNumber: 29.4,
      dynamicPressurePa: 23_400,
      gLoad: 6.4,
      peakGLoad: 6.5,
      bankAngleDeg: 54.0,
      commandedBankAngleDeg: 55.0,
      liftToDrag: 0.3,
      heatFluxWcm2: 342.0,
      heatLoadJcm2: 18_200,
      heatShieldTempK: 2_680,
      avcoatAblatedKg: 14.5,
      plasmaIntensity: 0.94,
      commBlackout: true,
      drogueDeployed: false,
      drogueDeployFrac: 0,
      mainChutesDeployed: false,
      mainChutesDeployFrac: 0,
      splashedDown: false,
      splashdownSpeedMps: null,
      rangeToHornetM: 940_000,
      cmRcsPropellantKg: 98.4,
      cmRcsPropellantInitialKg: 110,
    };
    const reentrySnapField: ObservatorySnapshot["reentry"] = sampleReentryTelemetry;
    expect(undockPhase).toBe("LM_UNDOCKING");
    expect(doiPhase).toBe("DOI_BURN");
    expect(fullMissionPreset).toBe("FULL_MISSION");
    expect(lunarDoiPreset).toBe("LUNAR_ORBIT_DOI");
    expect(missionField?.propellants.lmGearDeployFrac).toBe(0);
    expect(ascentPhase).toBe("TPI_BURN");
    expect(ascentPreset).toBe("TPI_RENDEZVOUS");
    expect(ascentSnapField?.csmElevationDeg).toBe(26.6);
    expect(reentryPhase).toBe("ENTRY_PLASMA");
    expect(reentryPreset).toBe("ENTRY_INTERFACE");
    expect(reentrySnapField?.commBlackout).toBe(true);
  });
});
