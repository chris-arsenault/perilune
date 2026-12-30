/** Messages between Mission Control and the spacecraft. */

import type { Mat3, Vec3 } from "./math";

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

/** The trajectory is already good enough: a burn would do more harm than leaving it out. */
export interface BurnNotNeededMessage {
  readonly kind: "BURN_NOT_NEEDED";
  readonly burn: BurnId;
  /** What the burn would have been (m/s). */
  readonly deltaVMps: number;
}

/** Ground tracking's verdict on the translunar injection. */
export interface InjectionReport {
  readonly kind: "INJECTION_REPORT";
  /** Speed minus the targeted speed at the same time (m/s). */
  readonly speedErrorMps: number;
}

/**
 * Highest altitude from which Mission Control plans powered descent (m), a little above the
 * 15.2 km that DOI aims for. It is not where descent fails: with this limit lifted, Eagle landed
 * from ignition at 17.4 km, climbing at 7 m/s. The LGC's altitude word stops at 16,383 m, and P63
 * steers by that until the ship is lower.
 */
export const PDI_MAX_ALTITUDE_M = 15_700;

/**
 * P63 refuses to start above this height by its own reckoning (m). That is off by up to some
 * 300 m when the state vector it was sent is a few hundred metres out.
 */
export const P63_MAX_ALTITUDE_M = PDI_MAX_ALTITUDE_M + 300;

/**
 * Lowest altitude from which powered descent can start (m). The engine idles for half a minute
 * first. Coming down at 17 m/s, the steepest tried, Eagle lands from 900 m and crashes from 300 m.
 */
export const PDI_MIN_ALTITUDE_M = 1_000;

/** What the crew is told about powered descent. */
export interface DescentPad {
  readonly kind: "DESCENT_PAD";
  /** Powered descent ignition, seconds after liftoff. */
  readonly tIgnSec: number;
  /** When to select P63. */
  readonly selectP63Sec: number;
  /** Height above the mean surface at ignition (m). */
  readonly altitudeM: number;
  /**
   * Eagle goes behind the Moon again before ignition. The state vector, and a PAD to replace this
   * one, follow when it comes back into sight.
   */
  readonly stateVectorLater: boolean;
}

/** What the LGC downlinks about the data Mission Control loads into it. */
export interface LgcLoadStatus {
  /** It has a state vector and a landing site. */
  readonly descentLoaded: boolean;
  /** It has Columbia's state vector. */
  readonly columbiaLoaded: boolean;
  /** It is in P00 with the keyboard free, which is when it takes an uplink. */
  readonly canTakeUplink: boolean;
}

/** Mission Control tells the crew what the LGC's telemetry says of the data sent to it. */
export interface UplinkReport {
  readonly kind: "UPLINK_REPORT";
  readonly uplink: "LGC_UPLINK" | "COLUMBIA_UPLINK";
  /**
   * `REFUSED`: the same data follow at once. `NOT_FREE`: refused, and they follow when the crew has
   * put the LGC in P00 with the keyboard free. `TOO_LATE`: refused, and no time is left.
   */
  readonly outcome: "LOADED" | "REFUSED" | "NOT_FREE" | "TOO_LATE";
}

/** What the crew knows of the data for their computer: being sent, or as last reported to them. */
export type UplinkProgress = "NONE" | "AWAITED" | UplinkReport["outcome"];

/** Eagle's orbit does not lead to a place powered descent can start from. */
export interface NoDescentMessage {
  readonly kind: "NO_DESCENT";
  /**
   * Height where descent would have to start (m), negative if the orbit meets the surface first,
   * or `null` if it never comes over the site.
   */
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

/** Command uplink to the LVDC: when to relight the S-IVB and how much velocity to gain. */
export interface LvdcInjectionCommand {
  readonly kind: "LVDC_INJECTION_COMMAND";
  readonly tIgnSec: number;
  readonly deltaVMps: number;
}

/** What the crew is told about the entry. */
export interface EntryPad {
  readonly kind: "ENTRY_PAD";
  /** When to separate the command module, seconds after liftoff. */
  readonly tSeparationSec: number;
  /** Platform torquing angles about X, Y, Z (deg) to key in first, from where it points now. */
  readonly gyroTorqueDeg: Vec3;
  /** The alignment (REF -> ECI) those lead to, which everything else here is worked out for. */
  readonly alignment: Mat3;
  /** Gimbal angles to separate at, on the torqued platform: roll, pitch, yaw, 0 to 360 (deg). */
  readonly gimbalDeg: readonly [roll: number, pitch: number, yaw: number];
  /** Predicted crossing of 400,000 ft: time, speed (m/s) and flight-path angle (deg). */
  readonly tEntryInterfaceSec: number;
  readonly speedMps: number;
  readonly flightPathDeg: number;
  /** Distance from there to the ship (m). */
  readonly rangeToGoM: number;
}

/**
 * A state vector sent straight into the CMC over the uplink. Vectors are on the axes of the
 * platform as the entry PAD has the crew torque it.
 */
export interface CmcStateUplink {
  readonly kind: "CMC_STATE_UPLINK";
  /** When the state holds, seconds after liftoff. */
  readonly timeSec: number;
  readonly positionM: Vec3;
  readonly velocityMps: Vec3;
  /** Directions from the Earth's centre to the ship at that time, and of the Earth's pole. */
  readonly landingPointUnit: Vec3;
  readonly poleUnit: Vec3;
}

export type GroundMessage =
  | ManeuverPad
  | NoBurnMessage
  | BurnNotNeededMessage
  | InjectionReport
  | LvdcInjectionCommand
  | DescentPad
  | NoDescentMessage
  | LgcUplink
  | UplinkReport
  | EntryPad
  | CmcStateUplink
  | AscentPad
  | NoAscentMessage
  | ColumbiaUplink;
