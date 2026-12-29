/** Messages between Mission Control and the spacecraft. */

import type { Vec3 } from "./math";

/** Burns that Mission Control targets. */
export type BurnId = "TLI" | "MCC2" | "LOI1" | "LOI2" | "DOI" | "TEI" | "MCC5";

/** A maneuver PAD: everything the crew is told about one burn. */
export interface ManeuverPad {
  readonly kind: "MANEUVER_PAD";
  readonly burn: BurnId;
  /** Ignition time, seconds after liftoff. */
  readonly tIgnSec: number;
  readonly deltaVMps: number;
  /** Unit thrust direction on inertial axes, held throughout the burn. */
  readonly directionEci: Vec3;
  readonly burnSec: number;
  /**
   * Platform torquing angles about X, Y, Z (deg) to key in first, when the burn attitude would
   * otherwise be near gimbal lock. `gimbalDeg` is for the platform after torquing.
   */
  readonly gyroTorqueDeg?: Vec3;
  /** Platform gimbal angles at that attitude: roll, pitch, yaw, each 0 to 360 (deg). */
  readonly gimbalDeg: readonly [roll: number, pitch: number, yaw: number];
  /** False when this is the best burn found but it does not reach its target. */
  readonly onTarget: boolean;
  /** Lowest point of the orbit after the burn, where that is the point of the burn. */
  readonly perilune?: { readonly tSec: number; readonly altitudeM: number };
}

/** Mission Control found no burn that could work. */
export interface NoBurnMessage {
  readonly kind: "NO_BURN";
  readonly burn: BurnId;
}

/** Ground tracking's verdict on the translunar injection. */
export interface InjectionReport {
  readonly kind: "INJECTION_REPORT";
  /** Speed minus the targeted speed at the same time (m/s). */
  readonly speedErrorMps: number;
}

/** Command uplink to the LVDC: when to relight the S-IVB and how much velocity to gain. */
export interface LvdcInjectionCommand {
  readonly kind: "LVDC_INJECTION_COMMAND";
  readonly tIgnSec: number;
  readonly deltaVMps: number;
}

export type GroundMessage = ManeuverPad | NoBurnMessage | InjectionReport | LvdcInjectionCommand;
