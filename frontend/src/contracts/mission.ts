/**
 * Unified continuous Apollo 11 mission contracts (LC-39A -> Earth Parking Orbit ->
 * TLI -> Translunar Coast -> LOI -> LM Undocking -> DOI -> Powered Descent ->
 * Statio Tranquillitatis).
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 * Strict SI units throughout (m, kg, s, rad).
 */

/** Major leg identifier along the continuous Apollo 11 mission timeline. */
export type MissionLegId = "LAUNCH" | "CISLUNAR" | "DESCENT" | "ASCENT" | "RETURN";

/** Continuous-mission scenario presets spanning multiple mission legs seamlessly. */
export type ContinuousMissionPreset = "FULL_MISSION" | "LUNAR_ORBIT_DOI";

/**
 * Unified propellant & hardware state tree carried continuously from LC-39A `T+0`
 * through S-IC/S-II/S-IVB ascent, TLI, CSM SPS MCC/LOI, LM undocking, DOI, and
 * Powered Descent touchdown with zero checkpoint resets.
 */
export interface FullVehiclePropellantTree {
  /** Remaining S-IC first-stage RP-1/LOX propellant (kg). */
  readonly s1cPropKg: number;
  /** Remaining S-II second-stage LH2/LOX propellant (kg). */
  readonly s2PropKg: number;
  /** Remaining S-IVB third-stage LH2/LOX propellant (kg; shared across Burn 1 EOI & Burn 2 TLI). */
  readonly s4bPropKg: number;
  /** Remaining CSM Service Propulsion System Aerozine-50/N2O4 propellant (kg). */
  readonly spsPropKg: number;
  /** Remaining CSM Service Module RCS hypergolic propellant (kg). */
  readonly smRcsPropKg: number;
  /** Remaining LM-5 Eagle Descent Propulsion System Aerozine-50 fuel (kg). */
  readonly lmDpsFuelKg: number;
  /** Remaining LM-5 Eagle Descent Propulsion System N2O4 oxidizer (kg). */
  readonly lmDpsOxKg: number;
  /** Remaining LM-5 Eagle Ascent Propulsion System propellant (kg). */
  readonly lmApsPropKg: number;
  /** Remaining LM-5 Eagle Reaction Control System propellant (kg). */
  readonly lmRcsPropKg: number;
  /**
   * LM-5 Eagle landing gear deployment fraction:
   * `0` = folded/stowed inside Saturn V SLA from `T+0`,
   * `1` = fully deployed & locked after LM undocking in Lunar Orbit.
   */
  readonly lmGearDeployFrac: number;
  /** True once LM-5 Eagle has undocked from CSM-107 Columbia in Lunar Orbit. */
  readonly lmUndocked: boolean;
  /** True once LM-5 Eagle pyrotechnic staging bolts have separated the Ascent Stage from the Descent Stage. */
  readonly lmStaged?: boolean;
  /** True once the Service Module has been jettisoned from CM-107 Columbia prior to Earth Entry Interface. */
  readonly smJettisoned?: boolean;
}

/** Mutable working variant of `FullVehiclePropellantTree` for internal simulation state updates. */
export type MutableFullVehiclePropellantTree = {
  -readonly [K in keyof FullVehiclePropellantTree]: FullVehiclePropellantTree[K];
};

/**
 * Continuity telemetry attached to `ObservatorySnapshot` tracking exact frame handoffs,
 * continuous mission clock, full vehicle propellant tree, and dynamically solved maneuver windows.
 */
export interface MissionContinuityTelemetry {
  readonly continuousMission: boolean;
  readonly activeLeg: MissionLegId;
  readonly missionElapsedSec: number;
  readonly propellants: FullVehiclePropellantTree;
  /** Counts exact mathematical reference-frame transitions (NOT state resets). */
  readonly handoffCount: number;
  /** Dynamically computed TLI ignition time during EPO coast (s), or `null` when not applicable. */
  readonly tliWindowSec: number | null;
  /** Computed midcourse correction trim magnitude during Translunar Coast (m / s), or `null`. */
  readonly mcc2DeltaVMps: number | null;
  /** Computed Descent Orbit Insertion (DOI) burn time in Lunar Orbit (s), or `null`. */
  readonly doiWindowSec: number | null;
  /** Computed optimal lunar liftoff window time on Tranquility Base (s), or `null`. */
  readonly ascentWindowSec?: number | null;
  /** Computed far-side Trans-Earth Injection (TEI) SPS ignition window time in Lunar Orbit (s), or `null`. */
  readonly teiWindowSec?: number | null;
  /** Computed Transearth Coast return midcourse correction delta-V magnitude (m / s), or `null`. */
  readonly mccReturnDeltaVMps?: number | null;
  /** True once the Service Module has been jettisoned from CM-107 prior to Entry Interface. */
  readonly smJettisoned?: boolean;
}
