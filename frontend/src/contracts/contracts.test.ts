import { describe, expect, it } from "vitest";
import {
  AGC_BANK_WORDS,
  AGC_ERASABLE_WORDS,
  AGC_FIXED_BANKS,
  AGC_FIXED_WORDS,
  AGC_MCT_HZ,
  AGC_MCT_SEC,
  AGC_PIPA_PULSE_MPS,
  AgcChannelIds,
  EARTH_BODY,
  IDENTITY_MAT3,
  IDENTITY_QUAT,
  KSC_LC39A_FRAME,
  MOON_BODY,
  MOON_J2,
  MOON_MU,
  MOON_OMEGA,
  MOON_RADIUS,
  MOON_TRANQUILITY_FRAME_DESCRIPTOR,
  POWERED_DESCENT_STAGE,
  STANDARD_G0,
  TRANQUILITY_BASE_FRAME,
  TRANQUILITY_LAT_DEG,
  TRANQUILITY_LON_DEG,
  ZERO_VEC3,
  bodyFixedToSurfaceEnu,
  getCelestialBody,
  localEnuToBodyInertial,
  surfaceEnuToBodyFixed,
  type AgcSnapshot,
  type AgcSourceLocation,
  type KlumppState,
  type ObservatorySnapshot,
  type RenderOverlayFlags,
  type SimCommand,
  type VehicleState6Dof,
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
      { type: "INIT", preset: "PDI_FULL" },
      { type: "DSKY_KEY", key: "VERB" },
      { type: "INJECT_RR_OVERLOAD" },
      { type: "REDESIGNATE_LPD", downrangeClicks: 2, crossrangeClicks: -1 },
      { type: "ROD_CLICK", deltaClicks: 1 },
      { type: "STEP_SINGLE_CYCLE" },
    ];
    expect(commands).toHaveLength(6);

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

    for (const origin of [TRANQUILITY_BASE_FRAME, KSC_LC39A_FRAME]) {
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
});
