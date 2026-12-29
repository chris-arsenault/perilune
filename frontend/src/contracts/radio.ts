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

/** What the crew is told about powered descent. */
export interface DescentPad {
  readonly kind: "DESCENT_PAD";
  /** Powered descent ignition, seconds after liftoff. */
  readonly tIgnSec: number;
  /** When to select P63. */
  readonly selectP63Sec: number;
  /** Height above the mean surface at ignition (m). */
  readonly altitudeM: number;
}

/** Eagle's orbit does not lead to a place powered descent can start from. */
export interface NoDescentMessage {
  readonly kind: "NO_DESCENT";
  /** Height where descent would have to start (m), or `null` if the orbit never gets there. */
  readonly altitudeM: number | null;
}

/** Data for the lunar module's computer, on the axes of its platform. */
export interface LgcUplink {
  readonly kind: "LGC_UPLINK";
  /** Position and velocity from the Moon's centre at `tSec`. */
  readonly stateVector: { readonly tSec: number; readonly posM: Vec3; readonly velMps: Vec3 };
  /** Landing site from the Moon's centre at `alignSec`, when the platform's axes match it. */
  readonly landingSite: {
    readonly alignSec: number;
    readonly posM: Vec3;
    readonly lmMassKg: number;
  };
}

/** What Eagle's crew is told about liftoff from the Moon and the rendezvous. */
export interface AscentPad {
  readonly kind: "ASCENT_PAD";
  readonly liftoffSec: number;
  /** Speeds at insertion, level and upward (m/s). */
  readonly horizontalMps: number;
  readonly radialMps: number;
  /** The coelliptic sequence and terminal phase burns, seconds after liftoff from Earth. */
  readonly csiSec: number;
  readonly tpiSec: number;
}

/** No liftoff in the next revolutions leads to a rendezvous. */
export interface NoAscentMessage {
  readonly kind: "NO_ASCENT";
}

/** Columbia's position and velocity for the lunar module's computer, on its platform's axes. */
export interface ColumbiaUplink {
  readonly kind: "COLUMBIA_UPLINK";
  readonly stateVector: LgcUplink["stateVector"];
}

export type GroundMessage =
  | ManeuverPad
  | NoBurnMessage
  | InjectionReport
  | DescentPad
  | NoDescentMessage
  | LgcUplink
  | AscentPad
  | NoAscentMessage
  | ColumbiaUplink;
