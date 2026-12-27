/**
 * IBM Saturn V Launch Vehicle Digital Computer (LVDC) & ST-124M Inertial Platform
 * telemetry contracts for Apollo 11 Saturn V ascent and S-IVB Trans-Lunar Injection.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 * Strict SI units throughout (m, kg, s, rad, N, N·m), with deg/km fields explicitly suffixed.
 */

import type { SaturnVStageIndex } from "./launch";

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
  readonly navSpeedMps: number;
  readonly navAltitudeM: number;
  readonly discreteFlags: LvdcDiscreteFlags;
}
