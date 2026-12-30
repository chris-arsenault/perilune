/** Crew contracts: who is at the controls, and what they are doing with them. */

import type { DskyKey } from "./agc";

/** `AUTO`: the scripted crew acts. `MANUAL`: the person at the page acts. */
export type OperationMode = "AUTO" | "MANUAL";

/** Hand controller deflection, each axis in `[-1, 1]`. */
export interface StickDeflection {
  pitch: number;
  roll: number;
  yaw: number;
}

/** One DSKY keypress, numbered so a viewer can tell a new press from a repeated snapshot. */
export interface CrewKeypress {
  seq: number;
  key: DskyKey;
  missionTimeSec: number;
  /** `CREW` for the scripted crew, `USER` for the person at the page. */
  by: "CREW" | "USER";
}

/** Crew activity published with every snapshot. */
export interface CrewTelemetry {
  operationMode: OperationMode;
  /**
   * `MANUAL`: the deflection being flown. `AUTO`: the deflection that would ask for what
   * the autopilot is doing; the real controller is centered and the AGC flies.
   */
  stick: StickDeflection;
  lastKeypress: CrewKeypress | null;
  /** Eagle's ENGINE STOP button is latched in. */
  engineStopLatched?: boolean;
}

/**
 * Format Apollo 11 Ground Elapsed Time (seconds) as `HHH:MM:SS`
 * (e.g., `369185` -> `"102:33:05"`).
 */
export function formatGet(getSec: number): string {
  if (!Number.isFinite(getSec)) {
    return "---:--:--";
  }
  // Count down the remaining whole or fractional seconds until launch.
  const totalSec = Math.abs(Math.floor(getSec));
  const hours = Math.floor(totalSec / 3600);
  const minutes = Math.floor((totalSec % 3600) / 60);
  const seconds = totalSec % 60;
  const hStr = String(hours).padStart(3, "0");
  const mStr = String(minutes).padStart(2, "0");
  const sStr = String(seconds).padStart(2, "0");
  return `${getSec < 0 ? "-" : ""}${hStr}:${mStr}:${sStr}`;
}
