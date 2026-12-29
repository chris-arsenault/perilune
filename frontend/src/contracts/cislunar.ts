/**
 * Apollo 11 Trans-Lunar Injection (TLI), Transposition/Docking/Extraction (TD&E),
 * Translunar Coast, and Lunar Orbit Insertion (LOI) domain contracts & physical constants.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 * Strict SI units throughout (m, kg, s, rad, N, N*m).
 */

import { EARTH_MU, type CelestialBodyId } from "./frames";
import { DEG_TO_RAD, MOON_MU, type Vec3 } from "./math";

// ---------------------------------------------------------------------------
// Earth–Moon 3-Body Cislunar Constants
// ---------------------------------------------------------------------------

/** Mean Earth–Moon center-to-center orbital distance (m). */
export const EARTH_MOON_DISTANCE_M = 384_400_000;

/** Laplace Sphere of Influence (SOI) radius of the Moon (~66,183 km, m). */
export const LUNAR_SOI_RADIUS_M = 66_183_000;

/** Keplerian Earth–Moon circular orbital angular rate omega (rad / s). */
export const MOON_ORBIT_OMEGA_RAD_S = Math.sqrt((EARTH_MU + MOON_MU) / EARTH_MOON_DISTANCE_M ** 3);

/**
 * Apollo 11 Ground Elapsed Time (GET) offset at `TLI_FULL` mission time `t = 0` (s):
 * `02:44:06` GET (`9,846 s`), exactly `T-10 s` prior to historical TLI ignition at `02:44:16` GET.
 */
export const APOLLO_TLI_GET_OFFSET_SEC = 9_846;

/** Fully fueled Apollo 11 LM-5 Eagle mass carried through TLI, Coast, and LOI (kg). */
export const LM_STACK_MASS_KG = 15_103;

// ---------------------------------------------------------------------------
// Vehicle & Propulsion Specifications (CSM-107 Columbia & S-IVB-506)
// ---------------------------------------------------------------------------

/** Physical mass, SPS main engine, and 16-jet SM RCS specification for CSM-107 Columbia. */
export interface CsmSpec {
  /** Command Module wet/dry mass including crew & CM RCS (kg). */
  readonly cmDryMassKg: number;
  /** Service Module non-SPS mass including structure, consumables & SM RCS propellants (kg). */
  readonly smDryMassKg: number;
  /** Combined CSM dry/non-SPS mass (`cmDryMassKg + smDryMassKg = 11,900 kg`). */
  readonly dryMassKg: number;
  /** Maximum Service Propulsion System (SPS) propellant tank capacity (kg). */
  readonly spsPropellantCapacityKg: number;
  /** Nominal usable SPS propellant loaded for Apollo 11 TLI / LOI / TEI (kg). */
  readonly spsPropellantLoadedKg: number;
  /** AJ10-137 SPS vacuum thrust (N; 20,500 lbf). */
  readonly spsThrustVacN: number;
  /** AJ10-137 SPS vacuum specific impulse (s). */
  readonly spsIspVacSec: number;
  /** SPS 2-axis electromechanical TVC gimbal deflection limit (rad; +/-4.5 deg). */
  readonly spsGimbalMaxRad: number;
  /** Total Service Module RCS thrusters (4 quads x 4 Marquardt R-4D jets). */
  readonly smRcsJetCount: number;
  /** Vacuum thrust per SM RCS thruster (N; 100 lbf). */
  readonly smRcsJetThrustN: number;
  /** SM RCS hypergolic vacuum specific impulse (s). */
  readonly smRcsIspVacSec: number;
  /** Initial usable SM RCS propellant mass across 4 quad tanks (kg). */
  readonly smRcsPropellantInitialKg: number;
}

/** Authentic Apollo 11 Block II CSM-107 Columbia mass & propulsion constants. */
export const CSM_SPEC: CsmSpec = {
  cmDryMassKg: 5_560,
  smDryMassKg: 6_340,
  dryMassKg: 11_900,
  spsPropellantCapacityKg: 18_413,
  spsPropellantLoadedKg: 18_100,
  spsThrustVacN: 91_188,
  spsIspVacSec: 314.5,
  spsGimbalMaxRad: 4.5 * DEG_TO_RAD,
  smRcsJetCount: 16,
  smRcsJetThrustN: 445,
  smRcsIspVacSec: 290,
  smRcsPropellantInitialKg: 600,
};

/** Physical mass & J-2 restart propulsion specification for S-IVB-506 during TLI. */
export interface SivbTliSpec {
  /** S-IVB + Instrument Unit + SLA dry mass (kg). */
  readonly dryMassKg: number;
  /** Residual S-IVB LOX/LH2 propellant available for TLI Burn 2 after SECO-1 (kg). */
  readonly initialPropellantKg: number;
  /** J-2 vacuum thrust during TLI burn (N). */
  readonly thrustVacN: number;
  /** J-2 vacuum specific impulse (s). */
  readonly ispVacSec: number;
  /** J-2 2-axis hydraulic TVC gimbal deflection limit (rad; +/-7.0 deg). */
  readonly gimbalMaxRad: number;
}

/** Authentic Apollo 11 SA-506 S-IVB third-stage TLI constants. */
export const SIVB_TLI_SPEC: SivbTliSpec = {
  dryMassKg: 15_300,
  initialPropellantKg: 69_700,
  // Measured on the second burn: AS-506 flight evaluation report MPR-SAT-FE-69-9, table 7-2.
  thrustVacN: 894_364,
  ispVacSec: 428.7,
  gimbalMaxRad: 7.0 * DEG_TO_RAD,
};

// ---------------------------------------------------------------------------
// Cislunar Stage Enums & Telemetry Contracts
// ---------------------------------------------------------------------------

/** Major flight phases for the Apollo 11 TLI, Translunar Coast & LOI stage. */
export type CislunarPhase =
  "TLI_BURN" | "TDE_DOCKING" | "TRANSLUNAR_COAST" | "MCC_BURN" | "LOI_BURN" | "LUNAR_ORBIT";

/** Scenario checkpoint presets for the Apollo 11 Cislunar & LOI stage. */
export type CislunarScenarioPreset =
  "TLI_FULL" | "TLI_BURN" | "TDE_DOCKING" | "TRANSLUNAR_COAST" | "LOI_BURN";

/** Active spacecraft stack structural configuration during the cislunar stage. */
export type CislunarStackConfig = "SIVB_STACK" | "CSM_FREE_TDE" | "CSM_LM_DOCKED";

/** Active main propulsion engine identifier for the cislunar stage. */
export type CislunarEngineId = "NONE" | "J2_TLI" | "SPS";

/** Ephemeris state of a celestial body in the `EARTH_INERTIAL` (ECI) frame. */
export interface CislunarBodyState {
  readonly positionEciM: Vec3;
  readonly velocityEciMps: Vec3;
  readonly radiusM: number;
}

/** Eye to docking target when the craft are docked (m). */
export const DOCKED_EYE_TO_TARGET_M = 2.3;

/** What the crew reads off the docking sight. */
export interface DockingSight {
  /** Distance left to contact (m), and how fast it is changing (m/s). */
  readonly rangeM: number;
  readonly rangeRateMps: number;
  /** Direction to the target off the nose, toward body +X and +Y (rad). */
  readonly lineOfSightRad: readonly [number, number];
  /** How far Columbia must turn about body X, Y and Z to face the target squarely (rad). */
  readonly attitudeErrorRad: Vec3;
}

/** How the docking probe last met the lunar module's drogue. */
export interface DockingContact {
  readonly missionTimeSec: number;
  readonly closingMps: number;
  readonly lateralM: number;
  readonly lateralMps: number;
  /** Largest of the nose misalignment and the roll error (deg). */
  readonly misalignmentDeg: number;
  /** False when it was outside the probe's limits and the craft bounced off. */
  readonly captured: boolean;
}

/** Complete cislunar 3-body navigation, propulsion, docking, and LOS telemetry. */
export interface CislunarTelemetry {
  readonly stackConfig: CislunarStackConfig;
  readonly activeEngine: CislunarEngineId;
  readonly engineIgnited: boolean;
  readonly engineThrustN: number;
  readonly engineIspSec: number;
  readonly gimbalPitchRad: number;
  readonly gimbalYawRad: number;
  readonly s4bPropellantKg: number;
  readonly s4bPropellantInitialKg: number;
  readonly spsPropellantKg: number;
  readonly spsPropellantInitialKg: number;
  readonly smRcsPropellantKg: number;
  /** Dominant gravitational body (`"MOON"` when `moonDistanceM < LUNAR_SOI_RADIUS_M`, else `"EARTH"`). */
  readonly dominantBody: CelestialBodyId;
  readonly earthDistanceM: number;
  readonly earthAltitudeM: number;
  readonly earthSpeedMps: number;
  readonly moonPositionEciM: Vec3;
  readonly moonVelocityEciMps: Vec3;
  readonly moonDistanceM: number;
  readonly moonAltitudeM: number;
  readonly moonRelativeSpeedMps: number;
  readonly lunarPeriluneAltM: number | null;
  readonly timeToPeriluneSec: number | null;
  /** True when the Earth–spacecraft line of sight is occluded by the Moon's sphere. */
  readonly losBehindMoon: boolean;
  readonly slaPanelsDeployed: boolean;
  readonly lmDocked: boolean;
  /** Probe to drogue while the target is loose or still in the S-IVB (m). */
  readonly dockingRangeM: number;
  readonly dockingClosureMps: number;
  readonly dockingContact?: DockingContact;
  /** Velocity-to-be-gained remaining in active burn (`0` during coast, m / s). */
  readonly vgoMps: number;
  readonly burnDurationSec: number;
  /** True when Passive Thermal Control ("barbecue") roll is active during coast. */
  readonly ptcRollActive: boolean;
  /** True when the high-warp 3-body coast integrator is stepping. */
  readonly coastIntegratorActive: boolean;
}
