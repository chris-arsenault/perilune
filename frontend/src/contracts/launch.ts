/**
 * Apollo 11 Saturn V (SA-506) Launch stage contracts, stage propulsion & mass
 * specifications, atmospheric/aerodynamic telemetry, and shared structural geometry.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 * Strict SI units throughout (m, kg, s, rad, N, N*m, Pa, K).
 */

import { DEG_TO_RAD, type Vec3 } from "./math";

/** Full Mission starts on the pad. The launch checkpoint starts at T+0. */
export const LAUNCH_COUNTDOWN_SEC = 16;

/** Active Saturn V propulsion stage index (1=S-IC, 2=S-II, 3=S-IVB, 4=Earth Orbit / SECO-1). */
export type SaturnVStageIndex = 1 | 2 | 3 | 4;

/** Scenario checkpoint presets for the Apollo 11 Saturn V Launch stage. */
export type LaunchScenarioPreset =
  "LAUNCH_FULL" | "MAX_Q" | "STAGING_S1C" | "SII_BURN" | "ORBIT_INSERT";

/** Scenario checkpoint presets for the Apollo 11 Lunar Powered Descent stage. */
export type PoweredDescentPreset =
  "PDI_FULL" | "HIGH_GATE_P64" | "ALARM_1202" | "LOW_GATE_P66" | "FINAL_HOVER";

/** Major flight phases for Apollo 11 Saturn V Launch to Earth Parking Orbit. */
export type LaunchPhase = "PRE_LAUNCH" | "S1C_BOOST" | "S2_BOOST" | "S4B_BOOST" | "EARTH_ORBIT";

/** Standard atmosphere sample at the vehicle's instantaneous geodetic altitude. */
export interface AtmosphereSample {
  /** Geometric altitude above Earth mean spherical datum (m). */
  readonly altitudeM: number;
  /** Atmospheric mass density (kg / m^3). */
  readonly densityKgM3: number;
  /** Ambient static atmospheric pressure (Pa). */
  readonly pressurePa: number;
  /** Ambient static atmospheric temperature (K). */
  readonly temperatureK: number;
  /** Local speed of sound (m / s). */
  readonly speedOfSoundMps: number;
}

/** Aerodynamic loads, wind, and attitude-incidence telemetry during atmospheric ascent. */
export interface AeroTelemetry {
  /** Flight Mach number (dimensionless). */
  readonly machNumber: number;
  /** Instantaneous dynamic pressure `0.5 * rho * v_rel^2` (Pa). */
  readonly dynamicPressurePa: number;
  /** Peak dynamic pressure encountered so far in the flight (Pa). */
  readonly maxQPa: number;
  /** Aerodynamic pitch angle of attack alpha (deg). */
  readonly angleOfAttackDeg: number;
  /** Aerodynamic sideslip angle beta (deg). */
  readonly sideslipDeg: number;
  /** Axial aerodynamic drag magnitude opposing air-relative velocity (N). */
  readonly dragN: number;
  /** Lateral aerodynamic normal force magnitude perpendicular to centerline (N). */
  readonly normalForceN: number;
  /** Aerodynamic pitching/yawing/rolling disturbance torque in Saturn V body frame (N*m). */
  readonly aeroAsymmetryTorqueBodyNm: Vec3;
  /** Ambient wind velocity vector in KSC LC-39A local ENU frame (m / s). */
  readonly windSpeedEnuMps: Vec3;
}

/** Authentic SA-506 Saturn V stage mass, propulsion, and gimbal specification. */
export interface SaturnVStageSpec {
  readonly stage: 1 | 2 | 3;
  readonly name: string;
  readonly engineName: string;
  readonly engineCount: number;
  readonly dryMassKg: number;
  readonly propellantMassKg: number;
  /** Combined vacuum thrust of all engines on this stage (N). */
  readonly thrustVacN: number;
  /**
   * Combined sea-level thrust of all engines on this stage (N), scaled consistently with
   * `ispSeaLevelSec / ispVacSec` for constant mass-flow choked nozzles.
   */
  readonly thrustSeaLevelN: number;
  readonly ispVacSec: number;
  readonly ispSeaLevelSec: number;
  readonly gimbalMaxRad: number;
  /** Nominal active burn duration for this stage (s; Burn 1 to Earth parking orbit for S-IVB). */
  readonly nominalBurnSec: number;
  /**
   * Mission Elapsed Time (MET, seconds since `T+0` liftoff) of inboard center-engine cutoff
   * (`135.2 s` for S-IC, `460.6 s` for S-II), or `null` for single-engine stages.
   */
  readonly centerCutoffSec: number | null;
}

/** S-IC / S-II interstage skirt mass jettisoned at T+191.6 s during S-II boost (kg). */
export const SATURN_V_INTERSTAGE_MASS_KG = 5_200;

/** Launch Escape System (LES) tower mass jettisoned at T+197.9 s during S-II boost (kg). */
export const SATURN_V_LES_MASS_KG = 4_170;

/**
 * Total Apollo 11 spacecraft payload mass above the S-IVB Instrument Unit at liftoff (kg):
 * SLA (Spacecraft-LM Adapter) + LM-5 Eagle + CSM-107 Columbia + LES tower.
 * Jettisoning the 4,170 kg LES at T+197.9 s leaves 45,530 kg spacecraft stack in orbit.
 */
export const APOLLO_STACK_PAYLOAD_MASS_KG = 49_700;

/** Spacecraft payload mass remaining in Earth parking orbit after LES jettison (kg). */
export const APOLLO_STACK_ORBIT_PAYLOAD_MASS_KG =
  APOLLO_STACK_PAYLOAD_MASS_KG - SATURN_V_LES_MASS_KG;

/** Authentic Apollo 11 SA-506 three-stage Saturn V launch vehicle specifications. */
export const SATURN_V_STAGES: readonly [SaturnVStageSpec, SaturnVStageSpec, SaturnVStageSpec] = [
  {
    stage: 1,
    name: "S-IC",
    engineName: "F-1",
    engineCount: 5,
    dryMassKg: 130_000,
    propellantMassKg: 2_149_000,
    thrustVacN: 38_700_000,
    thrustSeaLevelN: 33_850_000,
    ispVacSec: 304,
    ispSeaLevelSec: 263,
    gimbalMaxRad: 5.1 * DEG_TO_RAD,
    nominalBurnSec: 161.6,
    centerCutoffSec: 135.2,
  },
  {
    stage: 2,
    name: "S-II",
    engineName: "J-2",
    engineCount: 5,
    dryMassKg: 36_200,
    propellantMassKg: 456_100,
    thrustVacN: 5_115_000,
    thrustSeaLevelN: 2_429_929,
    ispVacSec: 421,
    ispSeaLevelSec: 200,
    gimbalMaxRad: 7.0 * DEG_TO_RAD,
    nominalBurnSec: 385.2,
    centerCutoffSec: 460.6,
  },
  {
    stage: 3,
    name: "S-IVB",
    engineName: "J-2",
    engineCount: 1,
    dryMassKg: 13_500,
    propellantMassKg: 108_600,
    thrustVacN: 1_001_000,
    thrustSeaLevelN: 475_534,
    ispVacSec: 421,
    ispSeaLevelSec: 200,
    gimbalMaxRad: 7.0 * DEG_TO_RAD,
    nominalBurnSec: 147.4,
    centerCutoffSec: null,
  },
] as const;

/**
 * Total SA-506 Saturn V liftoff mass at KSC LC-39A T-0 (kg):
 * S-IC (2,279,000) + Interstage (5,200) + S-II (492,300) + S-IVB/IU (122,100) + Payload (49,700)
 * = 2,948,300 kg (liftoff TWR ≈ 1.17).
 */
export const SATURN_V_LIFTOFF_MASS_KG =
  SATURN_V_STAGES[0].dryMassKg +
  SATURN_V_STAGES[0].propellantMassKg +
  SATURN_V_INTERSTAGE_MASS_KG +
  SATURN_V_STAGES[1].dryMassKg +
  SATURN_V_STAGES[1].propellantMassKg +
  SATURN_V_STAGES[2].dryMassKg +
  SATURN_V_STAGES[2].propellantMassKg +
  APOLLO_STACK_PAYLOAD_MASS_KG;

/** Saturn V launch-specific propulsion, staging, and atmospheric flight telemetry. */
export interface LaunchVehicleTelemetry {
  readonly activeStage: SaturnVStageIndex;
  readonly stageName: string;
  readonly enginesActive: number;
  readonly enginesTotal: number;
  readonly centerEngineCutoff: boolean;
  readonly interstageAttached: boolean;
  readonly lesAttached: boolean;
  readonly holdDownReleased: boolean;
  readonly towerCleared: boolean;
  readonly axialGLoad: number;
  readonly stagePropellantKg: number;
  readonly stagePropellantInitialKg: number;
  readonly stagePropellantPct: number;
  readonly aero: AeroTelemetry;
  readonly atmosphere: AtmosphereSample;
  readonly launchAzimuthDeg: number;
  readonly downrangeM: number;
  readonly gimbalPitchRad: number;
  readonly gimbalYawRad: number;
  readonly engineThrustN: number;
  readonly engineIspSec: number;
}

/** Shared structural & pad dimensions for SA-506 Saturn V and KSC LC-39A. */
export interface SaturnVGeometry {
  readonly totalHeightM: number;
  readonly s1c: {
    readonly zBaseM: number;
    readonly zTopM: number;
    readonly radiusM: number;
    readonly finSpanRadiusM: number;
    readonly finCount: number;
    readonly engineGimbalPlaneZM: number;
  };
  readonly interstage: {
    readonly zBaseM: number;
    readonly zTopM: number;
    readonly radiusM: number;
  };
  readonly s2: {
    readonly zBaseM: number;
    readonly zTopM: number;
    readonly radiusM: number;
  };
  readonly s4b: {
    readonly zBaseM: number;
    readonly zTopM: number;
    readonly radiusM: number;
  };
  readonly sla: {
    readonly zBaseM: number;
    readonly zTopM: number;
    readonly radiusBottomM: number;
    readonly radiusTopM: number;
  };
  readonly csm: {
    readonly zBaseM: number;
    readonly zTopM: number;
    readonly radiusM: number;
  };
  readonly les: {
    readonly zBaseM: number;
    readonly zTopM: number;
  };
  readonly pad: {
    readonly padDeckZ: number;
    readonly lutHeightM: number;
    readonly lutOffsetEnuM: Vec3;
    /** 4x Saturn V Hold-Down Arm height above Mobile Launcher deck (m; authentic 11 ft = 3.35 m). */
    readonly holdDownArmHeightM: number;
    /** Mobile Launcher steel platform box thickness (m; authentic 25 ft = 7.62 m). */
    readonly mlThicknessM: number;
    /** 6x Mobile Launcher mount mechanism / support pedestal height (m; authentic 22 ft = 6.71 m). */
    readonly pedestalHeightM: number;
    /** Elevated LC-39A artificial concrete pad hill height above Florida grade (m; authentic 42 ft = 12.80 m). */
    readonly padHillHeightM: number;
    /** Square exhaust blast opening through Mobile Launcher deck (m; authentic 45 x 45 ft = 13.72 m). */
    readonly exhaustOpeningM: number;
    /** North-South concrete flame trench width through the pad hill (m; authentic 58 ft = 17.68 m). */
    readonly flameTrenchWidthM: number;
  };
}

/**
 * Shared SA-506 Saturn V reference dimensions (m) in the Saturn V body frame:
 * `+Z` up along vehicle centerline, `+X` forward/downrange after roll program,
 * `+Y` left, origin at S-IC engine gimbal plane (`Z = 0`), plus KSC LC-39A pad/LUT layout.
 */
export const SATURN_V_GEOMETRY: SaturnVGeometry = {
  totalHeightM: 110.6,
  s1c: {
    zBaseM: 0,
    zTopM: 42.1,
    radiusM: 5.03,
    finSpanRadiusM: 9.1,
    finCount: 4,
    engineGimbalPlaneZM: 0,
  },
  interstage: {
    zBaseM: 42.1,
    zTopM: 48.2,
    radiusM: 5.03,
  },
  s2: {
    zBaseM: 48.2,
    zTopM: 67.0,
    radiusM: 5.03,
  },
  s4b: {
    zBaseM: 67.0,
    zTopM: 85.5,
    radiusM: 3.3,
  },
  sla: {
    zBaseM: 85.5,
    zTopM: 94.0,
    radiusBottomM: 3.3,
    radiusTopM: 1.95,
  },
  csm: {
    zBaseM: 94.0,
    zTopM: 100.5,
    radiusM: 1.95,
  },
  les: {
    zBaseM: 100.5,
    zTopM: 110.6,
  },
  pad: {
    padDeckZ: 0,
    lutHeightM: 120,
    lutOffsetEnuM: [-24, 0, 0],
    holdDownArmHeightM: 3.35,
    mlThicknessM: 7.62,
    pedestalHeightM: 6.71,
    padHillHeightM: 12.8,
    exhaustOpeningM: 13.72,
    flameTrenchWidthM: 17.68,
  },
};
