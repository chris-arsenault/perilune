/**
 * Ground-to-spacecraft communications loop encapsulating Mission Control's tracking
 * & solution generation, the S-band RadioLink propagation delay/occultation model,
 * the crew's PadBook, ReceivedMessages UI view, and Eagle's digital UplinkReceiver.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import {
  PDI_MAX_ALTITUDE_M,
  formatGet,
  type AscentPad,
  type BurnId,
  type CmcStateUplink,
  type CrewTaskId,
  type EntryPad,
  type GroundMessage,
  type LvdcInjectionCommand,
  type ManeuverPad,
  type Mat3,
  type MissionEvent,
  type Vec3,
} from "../contracts";
import { PadBook } from "../crew";
import { MissionControl, type TrackedPhase, type TrajectoryState } from "../mission-control";
import { RadioLink } from "../radio";
import { ReceivedMessages } from "./receivedMessages";
import { UplinkReceiver } from "./uplinkReceiver";

/** Human-readable maneuver names for mission event logs. */
export const BURN_NAMES: Readonly<Record<BurnId, string>> = {
  TLI: "TLI",
  MCC2: "MCC-2",
  LOI1: "LOI-1",
  LOI2: "LOI-2",
  DOI: "DOI",
  TEI: "TEI",
  MCC5: "MCC-5",
};

/** A gimbal angle as it is keyed in: to 0.01 deg, below 360. */
export const formatGimbalDeg = (deg: number): string =>
  ((Math.round(deg * 100) % 36_000) / 100).toFixed(2);

/** Why Mission Control sees no way down from an orbit, given the height descent would start at. */
export function noDescentReason(altitudeM: number | null): string {
  if (altitudeM === null) return "this orbit does not come over the landing site from the east.";
  if (altitudeM < 0) return "this orbit meets the surface before descent can start, too low.";
  const verdict = altitudeM > PDI_MAX_ALTITUDE_M ? "too high" : "too low";
  return `Eagle would be ${(altitudeM / 1000).toFixed(1)} km up where descent has to start, ${verdict}.`;
}

export type RecordEventFn = (
  kind: MissionEvent["kind"],
  severity: MissionEvent["severity"],
  title: string,
  detail: string
) => void;

export interface GroundDeliveryRequest {
  readonly phase: TrackedPhase | null;
  readonly state: TrajectoryState;
  readonly burnMassKg: number;
  readonly receiverEciM?: Vec3;
  readonly readPlatform: () => Mat3;
  readonly uplinkLvdcInjection: (message: LvdcInjectionCommand) => boolean;
  readonly uplinkCmcState: (message: CmcStateUplink) => {
    readonly mctsConsumed: number;
    readonly accepted: boolean;
  };
  readonly onNoDescent: (reason: string) => void;
  readonly recordEvent: RecordEventFn;
}

/**
 * Owns the end-to-end Mission Control -> S-band RadioLink -> Onboard PADs / Uplinks loop.
 */
export class GroundLink {
  public radio!: RadioLink;
  public missionControl!: MissionControl;
  public crewPads!: PadBook;
  /** What the page shows of the messages aboard. */
  public received!: ReceivedMessages;
  /** Eagle's digital uplink, straight into the LGC. */
  public eagleUplink!: UplinkReceiver;
  /** Waiting for Eagle's LGC to finish clocking in and committing its descent uplink. */
  public eagleUplinkPending = false;
  public eagleUplinkIdleSec: number | null = null;
  public columbiaUplinkPending = false;
  public columbiaUplinkIdleSec: number | null = null;

  constructor() {
    this.reset();
  }

  /** Re-initialize radio link, Mission Control, crew PAD book, and uplink state for a fresh run. */
  public reset(): void {
    const radio = new RadioLink();
    this.radio = radio;
    this.missionControl = new MissionControl((message, sentSec) =>
      radio.transmit(message, sentSec)
    );
    this.crewPads = new PadBook();
    this.received = new ReceivedMessages();
    this.eagleUplink = new UplinkReceiver();
    this.eagleUplinkPending = false;
    this.eagleUplinkIdleSec = null;
    this.columbiaUplinkPending = false;
    this.columbiaUplinkIdleSec = null;
  }

  /**
   * Let Mission Control follow the flight, and hand the crew & onboard computers whatever
   * messages have finished crossing the S-band radio link.
   *
   * Returns total AGC MCTs consumed by any `CMC_STATE_UPLINK` delivered during this call.
   */
  public trackAndDeliver(req: GroundDeliveryRequest): number {
    const { phase, state, burnMassKg } = req;
    const receiverEciM = req.receiverEciM ?? state.posEciM;

    if (phase) {
      const platform = req.readPlatform();
      this.missionControl.track(phase, state, burnMassKg, platform);
    }

    let mctsConsumed = 0;
    for (const { message, sentSec } of this.radio.receive(state.tSec, receiverEciM)) {
      this.crewPads.copy(message);
      let accepted = message.kind !== "LVDC_INJECTION_COMMAND" || req.uplinkLvdcInjection(message);

      if (message.kind === "LGC_UPLINK" || message.kind === "COLUMBIA_UPLINK") {
        this.eagleUplink.accept(message);
        if (message.kind === "LGC_UPLINK") {
          this.eagleUplinkPending = true;
          this.eagleUplinkIdleSec = null;
        } else {
          this.columbiaUplinkPending = true;
          this.columbiaUplinkIdleSec = null;
        }
      }

      if (message.kind === "CMC_STATE_UPLINK") {
        const res = req.uplinkCmcState(message);
        mctsConsumed += res.mctsConsumed;
        accepted = res.accepted;
      }

      this.received.receive(message, state.tSec, accepted);
      this.logGroundMessage(message, state.tSec - sentSec, accepted, req);
    }
    return mctsConsumed;
  }

  /** A PAD that is aboard when a checkpoint begins, with these tasks behind the crew. */
  public haveAboard(
    pad: ManeuverPad | EntryPad | AscentPad,
    tSec: number,
    ...done: CrewTaskId[]
  ): void {
    this.crewPads.copy(pad);
    this.received.haveAboard(pad, tSec, done);
  }

  /** Poll whether Eagle's LGC finished committing its descent state vector + landing site uplink. */
  public stepEagleUplinkStatus(
    tSec: number,
    readiness: { readonly hasStateVector: boolean; readonly hasLandingSite: boolean }
  ): void {
    if (!this.eagleUplinkPending || this.eagleUplink.busy) return;
    if (readiness.hasStateVector && readiness.hasLandingSite) {
      this.eagleUplinkPending = false;
      this.eagleUplinkIdleSec = null;
      this.received.eagleData(true, tSec);
    } else {
      this.eagleUplinkIdleSec ??= tSec;
      if (tSec - this.eagleUplinkIdleSec >= 4) {
        this.eagleUplinkPending = false;
        this.eagleUplinkIdleSec = null;
        this.received.eagleData(false, tSec);
      }
    }
  }

  /** Poll whether Eagle's LGC finished committing Columbia's state vector uplink for rendezvous. */
  public stepColumbiaUplinkStatus(tSec: number, hasColumbiaState: boolean): void {
    if (!this.columbiaUplinkPending || this.eagleUplink.busy) return;
    if (hasColumbiaState) {
      this.columbiaUplinkPending = false;
      this.columbiaUplinkIdleSec = null;
      this.received.columbiaData(true, tSec);
    } else {
      this.columbiaUplinkIdleSec ??= tSec;
      if (tSec - this.columbiaUplinkIdleSec >= 4) {
        this.columbiaUplinkPending = false;
        this.columbiaUplinkIdleSec = null;
        this.received.columbiaData(false, tSec);
      }
    }
  }

  private logGroundMessage(
    message: GroundMessage,
    delaySec: number,
    accepted: boolean,
    req: Pick<GroundDeliveryRequest, "onNoDescent" | "recordEvent">
  ): void {
    const delay = `Received ${delaySec.toFixed(2)} s after transmission.`;
    if (message.kind === "MANEUVER_PAD") {
      const name = BURN_NAMES[message.burn];
      req.recordEvent(
        message.onTarget ? "PHASE" : "ALARM",
        message.onTarget ? "info" : "warn",
        message.onTarget ? `${name} PAD RECEIVED` : `${name} PAD RECEIVED — OFF TARGET`,
        `Ignition ${formatGet(message.tIgnSec)}, ${message.deltaVMps.toFixed(1)} m/s${message.onTarget ? "" : ", the best burn found, does not reach its target"}. Roll, pitch, yaw ${message.gimbalDeg.map(formatGimbalDeg).join(", ")}°${message.gyroTorqueDeg ? `, after torquing the platform ${message.gyroTorqueDeg.map((deg) => deg.toFixed(3)).join(", ")}°` : ""}. ${delay}`
      );
    } else if (message.kind === "NO_BURN") {
      req.recordEvent(
        "ALARM",
        "warn",
        `NO ${BURN_NAMES[message.burn]} SOLUTION`,
        `Mission Control found no burn from this trajectory. ${delay}`
      );
    } else if (message.kind === "BURN_NOT_NEEDED") {
      req.recordEvent(
        "PHASE",
        "info",
        `${BURN_NAMES[message.burn]} NOT NEEDED`,
        `Mission Control: only ${message.deltaVMps.toFixed(2)} m/s is wanted, less than the SPS can give. The coast goes on without it. ${delay}`
      );
    } else if (message.kind === "DESCENT_PAD") {
      req.recordEvent(
        "PHASE",
        "info",
        "PDI PAD RECEIVED",
        `Select P63 at ${formatGet(message.selectP63Sec)}, ignition ${formatGet(message.tIgnSec)} at ${(message.altitudeM / 1000).toFixed(1)} km.${message.stateVectorLater ? " Eagle goes behind the Moon first: its computer's data and a final PAD follow when it comes back into sight." : ""} ${delay}`
      );
    } else if (message.kind === "LGC_UPLINK") {
      req.recordEvent(
        "PHASE",
        "info",
        "LGC UPLINK — STATE VECTOR & LANDING SITE",
        `Mission Control is loading Eagle's computer: position and velocity at ${formatGet(message.stateVector.tSec)}, the landing site and a mass of ${Math.round(message.landingSite.lmMassKg)} kg. ${delay}`
      );
    } else if (message.kind === "ASCENT_PAD") {
      req.recordEvent(
        "PHASE",
        "info",
        "ASCENT PAD RECEIVED",
        `Liftoff ${formatGet(message.liftoffSec)}, insertion at ${message.horizontalMps.toFixed(1)} m/s across and ${message.radialMps.toFixed(1)} m/s up, CSI ${formatGet(message.csiSec)}, TPI ${formatGet(message.tpiSec)}. ${delay}`
      );
    } else if (message.kind === "NO_ASCENT") {
      req.recordEvent(
        "ALARM",
        "warn",
        "NO LIFTOFF TIME",
        `Mission Control found no liftoff in the next two revolutions that leads to a rendezvous with Columbia. ${delay}`
      );
    } else if (message.kind === "COLUMBIA_UPLINK") {
      req.recordEvent(
        "PHASE",
        "info",
        "LGC UPLINK — COLUMBIA'S STATE VECTOR",
        `Mission Control is loading Eagle's computer with Columbia's position and velocity at ${formatGet(message.stateVector.tSec)}. ${delay}`
      );
    } else if (message.kind === "NO_DESCENT") {
      req.onNoDescent(`Mission Control: ${noDescentReason(message.altitudeM)} ${delay}`);
    } else if (message.kind === "LVDC_INJECTION_COMMAND") {
      req.recordEvent(
        accepted ? "PHASE" : "ALARM",
        accepted ? "info" : "warn",
        accepted ? "TLI TARGET UPLINKED TO LVDC" : "LVDC REFUSED THE TLI TARGET",
        `Ignition ${formatGet(message.tIgnSec)}, ${message.deltaVMps.toFixed(1)} m/s. ${delay}`
      );
    } else if (message.kind === "ENTRY_PAD") {
      req.recordEvent(
        "PHASE",
        "info",
        "ENTRY PAD RECEIVED",
        `Separate at ${formatGet(message.tSeparationSec)}, roll, pitch, yaw ${message.gimbalDeg.map(formatGimbalDeg).join(", ")}°, after torquing the platform ${message.gyroTorqueDeg.map((deg) => deg.toFixed(3)).join(", ")}°. 400,000 ft at ${formatGet(message.tEntryInterfaceSec)}, ${Math.round(message.speedMps)} m/s, ${message.flightPathDeg.toFixed(2)}°, ${Math.round(message.rangeToGoM / 1_000)} km to go. ${delay}`
      );
    } else if (message.kind === "CMC_STATE_UPLINK") {
      req.recordEvent(
        accepted ? "PHASE" : "ALARM",
        accepted ? "info" : "warn",
        accepted ? "STATE VECTOR UPLINKED" : "CMC DID NOT TAKE THE STATE VECTOR",
        `${accepted ? "Mission Control loaded the CMC with" : "The CMC threw out"} the position and velocity for ${formatGet(message.timeSec)}. ${delay}`
      );
    } else {
      const { speedErrorMps } = message;
      req.recordEvent(
        "PHASE",
        "info",
        "MISSION CONTROL — INJECTION TRACKED",
        `${Math.abs(speedErrorMps).toFixed(1)} m/s ${speedErrorMps < 0 ? "below" : "above"} the target. ${delay}`
      );
    }
  }
}
