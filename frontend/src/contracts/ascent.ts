/**
 * Apollo 11 Stage 4: Lunar Ascent & Rendezvous (`LUNAR_ASCENT_RENDEZVOUS`) domain contracts
 * & authentic Grumman LM-5 Eagle Ascent Stage / RS-18 LMAE physical constants.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 * Strict SI units throughout (m, kg, s, rad, N, N*m).
 */

import type { Vec3 } from "./math";

// ---------------------------------------------------------------------------
// Grumman LM-5 Eagle Ascent Stage & RS-18 / LMAE Specifications
// ---------------------------------------------------------------------------

/** Physical mass, RS-18 APS main engine, RCS, and orbital targeting specs for LM-5 Ascent Stage. */
export interface LmAscentSpec {
  /** Ascent Stage dry mass + 2 crew + ~21.5 kg Apollo 11 lunar samples (kg). */
  readonly dryMassKg: number;
  /** Usable Aerozine-50 / N2O4 propellant loaded in Ascent Stage tanks (O/F = 1.60, kg). */
  readonly apsPropellantLoadedKg: number;
  /** Rocketdyne / Bell RS-18 LMAE fixed vacuum thrust (N; 3,500 lbf, non-throttleable, non-gimbaled). */
  readonly apsThrustVacN: number;
  /** RS-18 LMAE vacuum specific impulse (s; m_dot ≈ 5.105 kg/s). */
  readonly apsIspVacSec: number;
  /** Number of Marquardt R-4D RCS thrusters across 4 Ascent Stage quads. */
  readonly rcsJetCount: number;
  /** Vacuum thrust per LM RCS thruster (N; 100 lbf). */
  readonly rcsJetThrustN: number;
  /** Vacuum specific impulse of LM RCS hypergolic thrusters (s). */
  readonly rcsIspVacSec: number;
  /** Dry mass of the LM-5 Descent Stage left behind at Statio Tranquillitatis (kg). */
  readonly descentStageLeftBehindDryMassKg: number;
  /** Target P12 powered ascent insertion altitude (~60,000 ft / 10 nmi, m). */
  readonly targetInsertionAltM: number;
  /** Target P12 insertion orbit apolune altitude (~47 nmi, m). */
  readonly targetInsertionApoluneAltM: number;
  /** Target P12 insertion radial velocity (+32.2 ft/s, m / s). */
  readonly targetInsertionRadialVelMps: number;
  /** Target P12 insertion horizontal inertial velocity (~5,532 ft/s, m / s). */
  readonly targetInsertionHorizVelMps: number;
  /** Nominal circular CSM-107 Columbia lunar orbit altitude (~60 nmi, m). */
  readonly nominalCsmOrbitAltM: number;
  /** Coelliptic rendezvous constant altitude separation below Columbia (~15 nmi, m). */
  readonly coellipticDeltaAltM: number;
  /** Classic Apollo Terminal Phase Initiation (TPI) LOS elevation angle above local horizontal (deg). */
  readonly tpiElevationDeg: number;
  /** Apollo 11 historical lunar liftoff Ground Elapsed Time (`124:22:00 GET`, s). */
  readonly apollo11AscentGetOffsetSec: number;
}

/** Authentic Grumman LM-5 Eagle Ascent Stage & Apollo 11 Lunar Ascent/Rendezvous constants. */
export const LM_ASCENT_SPEC: LmAscentSpec = {
  dryMassKg: 2_360,
  apsPropellantLoadedKg: 2_319,
  apsThrustVacN: 15_570,
  apsIspVacSec: 311,
  rcsJetCount: 16,
  rcsJetThrustN: 445,
  rcsIspVacSec: 290,
  descentStageLeftBehindDryMassKg: 2_034,
  targetInsertionAltM: 18_300,
  targetInsertionApoluneAltM: 87_000,
  targetInsertionRadialVelMps: 9.8,
  targetInsertionHorizVelMps: 1_686,
  nominalCsmOrbitAltM: 110_000,
  coellipticDeltaAltM: 27_800,
  tpiElevationDeg: 26.6,
  apollo11AscentGetOffsetSec: 124 * 3600 + 22 * 60, // 447,720 s
};

// ---------------------------------------------------------------------------
// Stage 4 Phases, Presets & Telemetry Contracts
// ---------------------------------------------------------------------------

/** Major flight phases for Apollo 11 Lunar Ascent, Coelliptic Rendezvous & Lunar Orbit Docking. */
export type AscentPhase =
  | "SURFACE_STAY"
  | "ASCENT_BURN"
  | "ASCENT_ORBIT"
  | "CSI_BURN"
  | "CDH_BURN"
  | "TPI_BURN"
  | "TPF_BRAKING"
  | "LUNAR_DOCKING"
  | "DOCKED_LUNAR_ORBIT";

/** Entry-point scenario presets for Apollo 11 Lunar Ascent & Rendezvous. */
export type AscentScenarioPreset =
  "ASCENT_FULL" | "ASCENT_LIFTOFF" | "CSI_BURN" | "TPI_RENDEZVOUS" | "LUNAR_DOCKING";

/** Active powered maneuver identifier during Lunar Ascent & Rendezvous. */
export type AscentManeuverId = "NONE" | "P12_ASCENT" | "CSI" | "CDH" | "TPI" | "TPF" | "DOCKING";

/** Immutable telemetry snapshot for Apollo 11 Stage 4: Lunar Ascent & Rendezvous. */
export interface AscentRendezvousTelemetry {
  /** True once pyrotechnic separation bolts fire separating Ascent Stage from Descent Stage. */
  readonly staged: boolean;
  /** True while the fixed 15.57 kN RS-18 Ascent Propulsion System is firing. */
  readonly apsIgnited: boolean;
  /** Instantaneous RS-18 APS vacuum thrust (N). */
  readonly apsThrustN: number;
  /** RS-18 APS vacuum specific impulse (s). */
  readonly apsIspSec: number;
  /** Remaining usable APS propellant mass (kg). */
  readonly apsPropellantKg: number;
  /** Initial loaded APS propellant mass (kg). */
  readonly apsPropellantInitialKg: number;
  /** Remaining APS propellant percentage in `[0, 100]`. */
  readonly apsPropellantPct: number;
  /** Elapsed time since APS ignition / liftoff (s). */
  readonly burnElapsedSec: number;
  /** Target P12 insertion altitude above lunar datum (m). */
  readonly targetInsertionAltM: number;
  /** Target P12 insertion horizontal inertial speed (m / s). */
  readonly targetHorizVelMps: number;
  /** Remaining velocity-to-be-gained for the active powered maneuver (m / s). */
  readonly velocityToGoMps: number;
  /** Estimated time to main engine / maneuver cutoff (s). */
  readonly timeToCutoffSec: number;
  /** 3D slant range from LM-5 Eagle to CSM-107 Columbia (m). */
  readonly csmRangeM: number;
  /** Line-of-sight range rate to Columbia (m / s; positive = opening, negative = closing). */
  readonly csmRangeRateMps: number;
  /** Elevation angle of CSM-107 above Eagle's local horizontal in orbital plane (deg; ~26.6 deg at TPI). */
  readonly csmElevationDeg: number;
  /** Angular phase of Columbia ahead of Eagle in retrograde orbital plane (deg; positive = ahead/West). */
  readonly csmPhaseAngleDeg: number;
  /** CSM-107 Columbia orbital altitude above lunar datum (m). */
  readonly csmAltitudeM: number;
  /** Altitude separation `csmAltitudeM - eagleAltitudeM` (m; ~27.8 km in coelliptic orbit). */
  readonly deltaAltitudeM: number;
  /** True when LM Rendezvous Radar holds transponder lock on Columbia (range <= 740 km, LOS clear). */
  readonly radarLocked: boolean;
  /** Active ascent/rendezvous maneuver identifier. */
  readonly activeManeuver: AscentManeuverId;
  /** Time remaining until the next scheduled maneuver ignition (s), or `null` when none pending. */
  readonly nextManeuverEtaSec: number | null;
  /** Planned delta-V magnitude for the next scheduled maneuver (m / s), or `null` when none pending. */
  readonly nextManeuverDvMps: number | null;
  /** True once LM-5 Eagle has achieved hard-dock latch capture with CSM-107 Columbia. */
  readonly docked: boolean;
  /** Exact Tranquility Base ENU position of the left-behind Descent Stage during surface stay & ascent, or `null` in MCI. */
  readonly descentStagePosEnuM: Vec3 | null;
  /** Eagle's osculating lunar orbit perilune altitude (m). */
  readonly lunarOrbitPeriluneAltM: number;
  /** Eagle's osculating lunar orbit apolune altitude (m). */
  readonly lunarOrbitApoluneAltM: number;
  /** Eagle's osculating lunar orbit eccentricity (dimensionless). */
  readonly lunarOrbitEccentricity: number;
}
