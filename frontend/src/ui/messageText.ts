/** What Mission Control's messages say, for somebody who has never read a PAD. */

import type {
  AwaitedMessage,
  BurnId,
  CrewTaskId,
  GroundMessage,
  ReceivedMessageView,
} from "../contracts";
import { formatGet } from "./format";

export interface MessageText {
  readonly title: string;
  /** What it means for the flight. */
  readonly lead: string;
  readonly rows: readonly (readonly [label: string, value: string])[];
}

const FEET_PER_METRE = 1 / 0.3048;

const BURNS: Readonly<Record<BurnId, { name: string; purpose: string }>> = {
  TLI: { name: "TLI", purpose: "leaves the Earth for the Moon" },
  MCC2: { name: "MCC-2", purpose: "corrects the course to the Moon" },
  LOI1: { name: "LOI-1", purpose: "slows the ship into orbit around the Moon" },
  LOI2: { name: "LOI-2", purpose: "rounds off the orbit around the Moon" },
  DOI: { name: "DOI", purpose: "lowers Eagle's orbit towards the landing site" },
  TEI: { name: "TEI", purpose: "leaves the Moon for the Earth" },
  MCC5: { name: "MCC-5", purpose: "corrects the course to the Earth" },
};

export const TASK_TEXT: Readonly<Record<CrewTaskId, { title: string; why: string }>> = {
  TURN_PLATFORM: {
    title: "Turn the platform",
    why: "The gyroscope platform tells the computer which way it points, and would jam at the angle this needs. It turns for a few minutes by itself, and the next step need not wait for that.",
  },
  KEY_INJECTION: {
    title: "Fly the injection yourself (optional)",
    why: "The rocket's own computer flies this burn unless you do this. Once you start program 15 in MANUAL, the ship's computer has the rocket instead, and needs every number here.",
  },
  KEY_BURN: {
    title: "Key in the burn",
    why: "The computer then turns the ship, lights the engine on time and shuts it down.",
  },
  FREE_COMPUTER: {
    title: "Free Eagle's computer",
    why: "It takes data by radio only in program 00 with nothing waiting on the keyboard. Mission Control can then send the data again, if there is time.",
  },
  KEY_IGNITION_TIME: {
    title: "Key in the ignition time",
    why: "Eagle's computer works out the landing from this and the position Mission Control sent it.",
  },
  SELECT_P63: {
    title: "Start the landing program",
    why: "Program 63 turns Eagle and lights the engine at the time you keyed in.",
  },
  KEY_ENTRY: {
    title: "Key in the entry angles",
    why: "These are the angles to separate at. Program 61 then prepares the entry.",
  },
  SELECT_P62: {
    title: "Turn to the separation angles",
    why: "Program 62 turns the ship and waits for you to drop the Service Module.",
  },
  SEPARATE: {
    title: "Throw the CM/SM SEP switches",
    why: "No computer can do this. It cuts the Service Module loose, and only the capsule comes home.",
  },
};

const time = (sec: number): string => `${formatGet(sec)} GET`;
const degrees = (value: number, decimals: number): string => {
  const scale = 10 ** decimals;
  const text = (Math.round(value * scale) / scale).toFixed(decimals);
  return `${text.replace("-", "−")}°`;
};
const gimbals = (angles: readonly number[]): string =>
  angles.map((deg) => degrees((Math.round(deg * 100) % 36_000) / 100, 2)).join(", ");
const speed = (mps: number): string =>
  `${(mps * FEET_PER_METRE).toFixed(1)} ft/s (${mps.toFixed(1)} m/s)`;
const km = (metres: number): string => `${(metres / 1_000).toFixed(1)} km`;

export function duration(sec: number): string {
  const s = Math.floor(Math.abs(sec));
  if (s < 60) return `${s} s`;
  if (s < 3_600) return `${Math.floor(s / 60)} min ${String(s % 60).padStart(2, "0")} s`;
  return `${Math.floor(s / 3_600)} h ${String(Math.floor((s % 3_600) / 60)).padStart(2, "0")} min`;
}

export function describeMessage(message: GroundMessage): MessageText {
  switch (message.kind) {
    case "MANEUVER_PAD": {
      const { name, purpose } = BURNS[message.burn];
      return {
        title: `${name} PAD`,
        lead: `The numbers for ${name}, the burn that ${purpose}.${
          message.onTarget ? "" : " It is the best burn found, but it falls short of its target."
        }`,
        rows: [
          ["Ignition", time(message.tIgnSec)],
          ["Speed to gain", speed(message.deltaVMps)],
          [
            "Engine runs for",
            message.burnSec < 10 ? `${message.burnSec.toFixed(1)} s` : duration(message.burnSec),
          ],
          ["Point at (roll, pitch, yaw)", gimbals(message.gimbalDeg)],
          ...(message.perilune
            ? ([["Lowest point afterwards", km(message.perilune.altitudeM)]] as const)
            : []),
        ],
      };
    }
    case "NO_BURN":
      return {
        title: `NO ${BURNS[message.burn].name}`,
        lead: `Mission Control found no burn that ${BURNS[message.burn].purpose} from where you are now. There is nothing to key in.`,
        rows: [],
      };
    case "BURN_NOT_NEEDED":
      return {
        title: `${BURNS[message.burn].name} NOT NEEDED`,
        lead: "You are already close enough to the right course, so leave this burn out.",
        rows: [["It would have been", speed(message.deltaVMps)]],
      };
    case "INJECTION_REPORT":
      return {
        title: "INJECTION TRACKED",
        lead: "Tracking from the ground shows how close the burn for the Moon came. A later correction deals with the difference.",
        rows: [
          [
            "Speed",
            `${Math.abs(message.speedErrorMps).toFixed(1)} m/s ${message.speedErrorMps < 0 ? "below" : "above"} target`,
          ],
        ],
      };
    case "LVDC_INJECTION_COMMAND":
      return {
        title: "TLI TARGET SENT TO THE ROCKET",
        lead: "Mission Control sent this straight to the rocket's own computer, which flies the burn for the Moon.",
        rows: [
          ["Ignition", time(message.tIgnSec)],
          ["Speed to gain", speed(message.deltaVMps)],
        ],
      };
    case "DESCENT_PAD":
      return {
        title: message.stateVectorLater ? "EARLY PDI PAD" : "PDI PAD",
        lead: message.stateVectorLater
          ? "An early look at when powered descent will start, the engine burn that lands Eagle. These numbers will change."
          : "The time to start powered descent, the engine burn that lands Eagle.",
        rows: [
          ["Start program 63", time(message.selectP63Sec)],
          ["Ignition", time(message.tIgnSec)],
          ["Height at ignition", km(message.altitudeM)],
        ],
      };
    case "NO_DESCENT":
      return {
        title: "NO POWERED DESCENT",
        lead: `Eagle's orbit leads to no place it can land from, so it stays in orbit. ${
          message.altitudeM === null
            ? "It does not pass over the landing site."
            : message.altitudeM < 0
              ? "It would meet the ground first."
              : "It is at the wrong height where descent would have to start."
        }`,
        rows:
          message.altitudeM !== null && message.altitudeM >= 0
            ? [["Height there", km(message.altitudeM)]]
            : [],
      };
    case "LGC_UPLINK":
      return {
        title: "POSITION SENT TO EAGLE'S COMPUTER",
        lead: "Eagle's position, speed and landing site, sent straight to its computer by radio. There is nothing to key in, but the computer takes them only in program 00 with the keyboard free.",
        rows: [
          ["Position at", time(message.stateVector.tSec)],
          ["Eagle's mass", `${Math.round(message.landingSite.lmMassKg)} kg`],
        ],
      };
    case "ENTRY_PAD":
      return {
        title: "ENTRY PAD",
        lead: "The numbers for coming home: when to drop the Service Module, which way to point, and what to expect at the top of the atmosphere.",
        rows: [
          ["Separate", time(message.tSeparationSec)],
          ["Point at (roll, pitch, yaw)", gimbals(message.gimbalDeg)],
          ["Reach the atmosphere", time(message.tEntryInterfaceSec)],
          ["Speed there", `${Math.round(message.speedMps)} m/s`],
          ["Angle of the path there", degrees(message.flightPathDeg, 2)],
          ["Distance on to the ship", `${Math.round(message.rangeToGoM / 1_000)} km`],
        ],
      };
    case "CMC_STATE_UPLINK":
      return {
        title: "POSITION SENT TO COLUMBIA'S COMPUTER",
        lead: "The ship's position and speed, sent straight to its computer by radio. There is nothing to key in.",
        rows: [["Position at", time(message.timeSec)]],
      };
    case "COLUMBIA_UPLINK":
      return {
        title: "COLUMBIA'S POSITION SENT TO EAGLE'S COMPUTER",
        lead: "Eagle's computer needs Columbia's position and speed to meet her in orbit. There is nothing to key in.",
        rows: [["Position at", time(message.stateVector.tSec)]],
      };
    case "UPLINK_REPORT":
      return {
        title: message.outcome === "LOADED" ? "DATA LOADED" : "DATA NOT LOADED",
        lead: "Mission Control's report on the data it sent to Eagle's computer.",
        rows: [],
      };
    case "ASCENT_PAD":
      return {
        title: "LUNAR LIFTOFF PAD",
        lead: "When to leave the Moon, and when the burns to reach Columbia are due.",
        rows: [
          ["Liftoff", time(message.liftoffSec)],
          ["First rendezvous burn (CSI)", time(message.csiSec)],
          ["Final approach burn (TPI)", time(message.tpiSec)],
        ],
      };
    case "NO_ASCENT":
      return {
        title: "NO LUNAR LIFTOFF",
        lead: "Mission Control found no liftoff time that leads to Columbia.",
        rows: [],
      };
  }
}

/** What happens at the moment a message is about. */
export const eventLabel = (message: GroundMessage): string =>
  message.kind === "ENTRY_PAD" ? "Separation" : "Ignition";

export const WAIT_TEXT: Readonly<Record<AwaitedMessage, string>> = {
  FINAL_PAD:
    "Do not key this in yet. Eagle goes behind the Moon first. A final PAD, and the data for its computer, follow when it comes back into sight of the Earth.",
  DATA_LOADING:
    "Wait, and leave the keys alone. Eagle's computer is taking in its position and landing site by radio.",
  DATA_AGAIN:
    "Do not key this in yet. Eagle's computer did not take the position and landing site it was sent, and cannot land without them.",
};

/** Seconds that an engine may take to light, or a switch to be thrown, after its time. */
const LATE_SEC = 10;

export const isTimeGone = (m: ReceivedMessageView, nowSec: number): boolean =>
  m.fate === "OPEN" && m.eventSec !== null && nowSec > m.eventSec + LATE_SEC;

export function fateText(m: ReceivedMessageView, nowSec: number): string {
  if (isTimeGone(m, nowSec)) return "TIME GONE";
  switch (m.fate) {
    case "LOADING":
      return "GOING IN";
    case "TAKEN":
      return "TAKEN BY COMPUTER";
    case "DONE":
      return "DONE";
    case "REPLACED":
      return "REPLACED";
    case "REFUSED":
      return "NOT TAKEN";
    case "VOID":
      return "NO LONGER HOLDS";
    case "OPEN":
      if (m.waitingFor && m.tasks.length === 0) return "WAIT";
      return m.tasks.length > 0 ? "TO DO" : "FOR INFORMATION";
  }
}

/** The message to act on next, or else the last one that arrived. */
export function currentMessage(
  messages: readonly ReceivedMessageView[],
  nowSec: number
): ReceivedMessageView | null {
  const toDo = messages.filter(
    (m) =>
      m.fate === "OPEN" && (m.tasks.length > 0 || m.waitingFor !== null) && !isTimeGone(m, nowSec)
  );
  const eventSec = (m: ReceivedMessageView) => m.eventSec ?? Infinity;
  toDo.sort((a, b) => eventSec(a) - eventSec(b));
  return toDo[0] ?? messages[messages.length - 1] ?? null;
}
