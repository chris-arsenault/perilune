/**
 * Apollo 11 Stage 5: Trans-Earth Injection (TEI), Atmospheric Entry, Parachutes &
 * Pacific Splashdown (`TEI_REENTRY_SPLASHDOWN`) domain contracts & physical constants.
 *
 * 100% pure float64 TypeScript with zero React or DOM dependencies.
 * Strict SI units throughout (m, kg, s, rad, N, N*m, Pa, K, W/cm^2, J/cm^2).
 */

// ---------------------------------------------------------------------------
// Authentic Apollo 11 CM-107 Columbia Entry & Earth Landing System (ELS) Specs
// ---------------------------------------------------------------------------

/** Physical mass, aerodynamic, thermal, parachute, and recovery specs for CM-107 Columbia. */
export interface CmReentrySpec {
  /** CM-107 entry dry mass including structure, crew, lunar samples & recovery gear (kg). */
  readonly cmEntryDryMassKg: number;
  /** 12-jet CM-RCS hypergolic entry attitude propellant loaded (kg). */
  readonly cmRcsPropellantKg: number;
  /** Total CM-107 entry mass at SM jettison (`cmEntryDryMassKg + cmRcsPropellantKg = 5,550 kg`). */
  readonly cmEntryTotalMassKg: number;
  /** Total Command Module RCS thrusters (two redundant 6-jet Aerojet SE-8 rings). */
  readonly cmRcsJetCount: number;
  /** Vacuum thrust per CM-RCS thruster (N; 93 lbf). */
  readonly cmRcsJetThrustN: number;
  /** CM-RCS hypergolic specific impulse (s). */
  readonly cmRcsIspVacSec: number;
  /** Maximum heat-shield base diameter (m). */
  readonly cmDiameterM: number;
  /** Aerodynamic reference cross-sectional area `pi * (D/2)^2` (m^2). */
  readonly cmReferenceAreaM2: number;
  /** Effective blunt AVCOAT spherical nose radius for Sutton-Graves stagnation heating (m). */
  readonly cmNoseRadiusM: number;
  /** Hypersonic drag coefficient `C_D` at ~22 deg offset-CG trim AoA. */
  readonly hypersonicCd: number;
  /** Hypersonic lift coefficient `C_L` at ~22 deg offset-CG trim AoA (`L/D ~= 0.30`). */
  readonly hypersonicCl: number;
  /** Nominal offset-CG hypersonic trim angle of attack (deg). */
  readonly trimAngleOfAttackDeg: number;
  /** Subsonic capsule drag coefficient `C_D` before chute deployment. */
  readonly subsonicCd: number;
  /** Canonical Entry Interface (EI) geometric altitude (`400,000 ft` = `121,920 m`). */
  readonly entryInterfaceAltM: number;
  /** Historical Apollo 11 inertial flight-path angle at Entry Interface (deg; negative descending). */
  readonly targetEntryGammaDeg: number;
  /** Shallow skip-out entry corridor limit at Entry Interface (deg). */
  readonly corridorShallowGammaDeg: number;
  /** Steep G-load entry corridor limit at Entry Interface (deg). */
  readonly corridorSteepGammaDeg: number;
  /** Drogue parachute deployment altitude (`24,000 ft` = `7,315 m`). */
  readonly drogueDeployAltM: number;
  /** Number of conical ribbon drogue parachutes. */
  readonly drogueCount: number;
  /** Combined effective drag area `C_D * A` of the 2 deployed 5.0 m drogue chutes (m^2). */
  readonly drogueCdAreaM2: number;
  /** Main parachute deployment altitude (`10,000 ft` = `3,048 m`). */
  readonly mainDeployAltM: number;
  /** Number of 25.4 m Ringsail main parachutes. */
  readonly mainCount: number;
  /** Combined nominal drag area `C_D * A` of the 3 deployed Ringsail main chutes (m^2). */
  readonly mainCdAreaM2: number;
  /** Stagnation heat-flux threshold for S-band plasma communications blackout (W / cm^2). */
  readonly blackoutHeatFluxThresholdWcm2: number;
  /** Historic Apollo 11 Pacific Recovery Zone latitude near USS Hornet CV-12 (`13°19' N`, deg). */
  readonly pacificTargetLatDeg: number;
  /** Historic Apollo 11 Pacific Recovery Zone longitude near USS Hornet CV-12 (`169°09' W`, deg). */
  readonly pacificTargetLonDeg: number;
  /** Apollo 11 historical TEI ignition GET (`135:23:42` GET = `487,422 s`). */
  readonly apollo11TeiGetOffsetSec: number;
  /** Apollo 11 historical Entry Interface GET (`195:03:05` GET = `702,185 s`). */
  readonly apollo11EiGetOffsetSec: number;
}

/** Authentic Apollo 11 CM-107 Columbia Entry & Earth Landing System constants. */
export const CM_REENTRY_SPEC: CmReentrySpec = {
  cmEntryDryMassKg: 5_440,
  cmRcsPropellantKg: 110,
  cmEntryTotalMassKg: 5_550,
  cmRcsJetCount: 12,
  cmRcsJetThrustN: 414,
  cmRcsIspVacSec: 290,
  cmDiameterM: 3.91,
  cmReferenceAreaM2: 12.02,
  cmNoseRadiusM: 4.69,
  hypersonicCd: 1.28,
  hypersonicCl: 0.384,
  trimAngleOfAttackDeg: 22.0,
  subsonicCd: 1.05,
  entryInterfaceAltM: 121_920,
  targetEntryGammaDeg: -6.48,
  corridorShallowGammaDeg: -5.3,
  corridorSteepGammaDeg: -7.7,
  drogueDeployAltM: 7_315,
  drogueCount: 2,
  drogueCdAreaM2: 44.0,
  mainDeployAltM: 3_048,
  mainCount: 3,
  mainCdAreaM2: 1_220.0,
  blackoutHeatFluxThresholdWcm2: 15.0,
  pacificTargetLatDeg: 13.3167,
  pacificTargetLonDeg: -169.15,
  apollo11TeiGetOffsetSec: 135 * 3600 + 23 * 60 + 42,
  apollo11EiGetOffsetSec: 195 * 3600 + 3 * 60 + 5,
};

// ---------------------------------------------------------------------------
// Stage 5 Phases, Presets & Telemetry Contracts
// ---------------------------------------------------------------------------

/** Major flight phases for Apollo 11 Stage 5: TEI, Reentry & Splashdown. */
export type ReentryPhase =
  | "LM_JETTISON"
  | "TEI_BURN"
  | "TRANSEARTH_COAST"
  | "MCC_RETURN_BURN"
  | "SM_JETTISON"
  | "ENTRY_INTERFACE"
  | "ENTRY_PLASMA"
  | "DROGUE_DEPLOY"
  | "MAIN_CHUTES"
  | "SPLASHDOWN";

/** Entry-point scenario presets for Apollo 11 Stage 5: TEI, Reentry & Splashdown. */
export type ReentryScenarioPreset =
  "TEI_FULL" | "TRANSEARTH_COAST" | "SM_JETTISON" | "ENTRY_INTERFACE" | "CHUTES_SPLASHDOWN";

/** Complete immutable telemetry snapshot for Stage 5 TEI, atmospheric entry, chutes & splashdown. */
export interface ReentryTelemetry {
  readonly lmJettisoned: boolean;
  readonly smJettisoned: boolean;
  readonly spsIgnited: boolean;
  readonly spsThrustN: number;
  readonly spsPropellantKg: number;
  readonly teiVgoMps: number;
  readonly teiBurnTimeRemSec: number;
  readonly earthDistanceM: number;
  readonly earthAltitudeM: number;
  readonly earthSpeedMps: number;
  /** Flight-path angle (deg; negative descending, `~-6.48 deg` at Entry Interface). */
  readonly flightPathAngleDeg: number;
  /** Predicted Earth vacuum perigee altitude during transearth coast (m), or `null`. */
  readonly predictedEntryPerigeeAltM: number | null;
  /** Predicted flight-path angle at 121.92 km Entry Interface (deg), or `null`. */
  readonly predictedEntryGammaDeg: number | null;
  readonly machNumber: number;
  readonly dynamicPressurePa: number;
  /** Total sensed aerodynamic deceleration in standard g's (peaks `~6.0-7.0 G`). */
  readonly gLoad: number;
  readonly peakGLoad: number;
  /** Actual capsule bank angle (`0 deg` = full lift-up, `+-90 deg` = lateral, `+-180 deg` = lift-down). */
  readonly bankAngleDeg: number;
  /** CMC-commanded bank angle (deg). */
  readonly commandedBankAngleDeg: number;
  /** Active aerodynamic lift-to-drag ratio (`~0.30` hypersonic, `0` under chutes). */
  readonly liftToDrag: number;
  /** Stagnation convective + radiative heat flux (W / cm^2; peaks `~280-450 W/cm^2`). */
  readonly heatFluxWcm2: number;
  /** Cumulative integrated stagnation heat load (J / cm^2). */
  readonly heatLoadJcm2: number;
  /** AVCOAT heat-shield surface temperature (K; `300 K` to `~2,750 K`). */
  readonly heatShieldTempK: number;
  /** Cumulative AVCOAT heat-shield char/ablation mass loss (kg). */
  readonly avcoatAblatedKg: number;
  /** Normalized `[0, 1]` ionized plasma sheath glow intensity for renderer & audio. */
  readonly plasmaIntensity: number;
  /** True during S-band plasma communications blackout. */
  readonly commBlackout: boolean;
  readonly drogueDeployed: boolean;
  /** Smooth `[0, 1]` inflation progress of the 2 conical ribbon drogue chutes. */
  readonly drogueDeployFrac: number;
  readonly mainChutesDeployed: boolean;
  /** Smooth `[0, 1]` reefed-to-disreefed inflation progress of the 3 Ringsail main chutes. */
  readonly mainChutesDeployFrac: number;
  readonly splashedDown: boolean;
  /** Recorded vertical/total speed at ocean water contact (m / s), or `null` while airborne. */
  readonly splashdownSpeedMps: number | null;
  /** Great-circle surface distance to USS Hornet CV-12 recovery beacon (m). */
  readonly rangeToHornetM: number;
  readonly cmRcsPropellantKg: number;
  readonly cmRcsPropellantInitialKg: number;
}
