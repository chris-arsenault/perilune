/**
 * IBM Saturn V Launch Vehicle Digital Computer (LVDC) & ST-124M Inertial Platform
 * telemetry contracts for Apollo 11 Saturn V ascent and S-IVB Trans-Lunar Injection.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 * Strict SI units throughout (m, kg, s, rad, N, N·m), with deg/km fields explicitly suffixed.
 */

import type { SaturnVStageIndex } from "./launch";
import type { Vec3 } from "./math";

/**
 * Launch-day data loaded into the LVDC before liftoff. Mission Control works it out for the
 * launch time and the Moon's real place in the sky.
 */
export interface LaunchTargets {
  /** Azimuth the vehicle rolls to and pitches along (rad east of north). */
  readonly flightAzimuthRad: number;
  /** Parking orbit to steer into: inclination to the equator, ascending node, and radius. */
  readonly inclinationRad: number;
  readonly ascendingNodeRad: number;
  readonly orbitRadiusM: number;
  /** Where the pad is in inertial space at liftoff: latitude and right ascension. */
  readonly padLatitudeRad: number;
  readonly padRightAscensionRad: number;
}

/**
 * What the LVDC reads from the instrument unit: the ST-124M platform's gimbal angles, its three
 * integrating accelerometers, and the control rate gyros.
 *
 * The platform is fixed in inertial space at liftoff with X up at the pad, Y right of the flight
 * azimuth and Z along it.
 */
export interface St124mReading {
  /** Pitch about platform Y from vertical toward downrange, then yaw toward +Y, then roll (rad). */
  readonly gimbalAnglesRad: Vec3;
  /** Total accelerometer pulses since the platform was released, on platform axes. */
  readonly velocityPulses: Vec3;
  /** Body rates from the control rate gyros (rad/s). */
  readonly bodyRatesRadPerSec: Vec3;
}

/** One ST-124M accelerometer pulse (m/s). */
export const ST124M_PULSE_MPS = 0.05;

/** Major operating mode of the IBM Saturn V LVDC. */
export type LvdcMode =
  | "STANDBY"
  | "PRE_LAUNCH"
  | "S1C_BOOST"
  | "S2_IGM"
  | "S4B_IGM"
  | "ORBIT_HOLD"
  | "TLI_IGM"
  | "DETACHED";

/** Active steering & discrete command authority during Saturn V / S-IVB flight. */
export type LvdcAuthority = "LVDC_PRIMARY" | "CMC_BACKUP" | "DETACHED";

/** Discrete switch/relay command flags issued by the LVDC Switch Selector. */
export interface LvdcDiscreteFlags {
  readonly holdDownRelease: boolean;
  readonly centerEngineCutoff: boolean;
  readonly stageSepArm: boolean;
  readonly interstageJettison: boolean;
  readonly lesJettison: boolean;
  readonly engineCutoff: boolean;
}

/** Immutable telemetry snapshot of the IBM Saturn V LVDC & ST-124M navigation state. */
export interface LvdcSnapshot {
  readonly mode: LvdcMode;
  readonly authority: LvdcAuthority;
  readonly activeStage: SaturnVStageIndex;
  readonly cycleCount: number;
  readonly majorModeLabel: string;
  readonly igmPitchCmdDeg: number;
  readonly igmYawCmdDeg: number;
  readonly igmRollCmdDeg: number;
  readonly gimbalPitchCmdRad: number;
  readonly gimbalYawCmdRad: number;
  readonly targetOrbitAltKm: number;
  readonly velocityToGoMps: number;
  readonly timeToCutoffSec: number;
  /** Uplinked translunar injection time still ahead or being flown, or `null` with none aboard. */
  readonly injectionTimeSec: number | null;
  readonly navSpeedMps: number;
  readonly navAltitudeM: number;
  readonly discreteFlags: LvdcDiscreteFlags;
}
