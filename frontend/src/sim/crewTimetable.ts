/** When the crew does what about each message, and with which keys. */

import type { CrewTask, DskyKey, EntryPad, GroundMessage, ManeuverPad, Vec3 } from "../contracts";
import {
  entryPadKeys,
  ignitionTimeKeys,
  injectionPadKeys,
  maneuverPadKeys,
  platformTorqueKeys,
  SELECT_P00_KEYS,
  SELECT_P62_KEYS,
  SELECT_P63_KEYS,
} from "../crew";
import { P63_MIN_LEAD_SEC } from "../fsw";
import { GYRO_TORQUE_RATE_DPS } from "../physics";

/** When the crew starts keying a PAD into the CMC, before ignition (s). */
export const PAD_ENTRY_LEAD_SEC = 300;
/** When the crew starts keying the injection PAD into P15, before ignition (s). */
export const TLI_PAD_ENTRY_LEAD_SEC = 120;
/** Margin around torquing the platform, for the keys and for settling (s). */
export const PLATFORM_TORQUE_MARGIN_SEC = 30;
/** Steadying the ship and sighting on two stars, before a turn and after it (s). */
export const PLATFORM_SIGHTINGS_SEC = 90;
/** How long before separation the crew loads the entry PAD into P61, and goes on to P62 (s). */
export const P61_LEAD_SEC = 420;
export const P62_LEAD_SEC = 300;
/** Pause between the end of the uplink and the crew's first key for powered descent (s). */
export const AFTER_UPLINK_SEC = 2.0;

/** `KEY REL`, `V37E 00E`: free the keyboard and idle the computer, so that it takes an uplink. */
export const FREE_COMPUTER_KEYS: readonly DskyKey[] = ["KEY_REL", ...SELECT_P00_KEYS];

/** How long the gyros take to torque the platform by these angles (s). */
export const platformTurnSec = (torqueDeg: Vec3): number =>
  torqueDeg.reduce((sum, deg) => sum + Math.abs(deg), 0) / GYRO_TORQUE_RATE_DPS;

const task = (
  id: CrewTask["id"],
  dueSec: number,
  bySec: number,
  keys: readonly DskyKey[]
): CrewTask => ({ id, dueSec, bySec, keys, keysPressed: 0, wrongKey: null, done: false });

function burnTasks(pad: ManeuverPad): CrewTask[] {
  const { tIgnSec, gyroTorqueDeg } = pad;
  if (pad.burn === "TLI") {
    const dueSec = tIgnSec - TLI_PAD_ENTRY_LEAD_SEC;
    return [task("KEY_INJECTION", dueSec, tIgnSec, injectionPadKeys(pad))];
  }
  const keySec = tIgnSec - PAD_ENTRY_LEAD_SEC;
  const burn = task("KEY_BURN", keySec, tIgnSec, maneuverPadKeys(pad));
  if (!gyroTorqueDeg) return [burn];
  const turnSec = platformTurnSec(gyroTorqueDeg);
  return [
    task(
      "TURN_PLATFORM",
      keySec - turnSec - PLATFORM_TORQUE_MARGIN_SEC,
      tIgnSec - turnSec,
      platformTorqueKeys(gyroTorqueDeg)
    ),
    burn,
  ];
}

function entryTasks(pad: EntryPad): CrewTask[] {
  const { tSeparationSec: sepSec, gyroTorqueDeg } = pad;
  const turnSec = platformTurnSec(gyroTorqueDeg);
  const p61Sec = sepSec - P61_LEAD_SEC;
  const turnDueSec = p61Sec - turnSec - PLATFORM_SIGHTINGS_SEC - PLATFORM_TORQUE_MARGIN_SEC;
  return [
    task("TURN_PLATFORM", turnDueSec, sepSec - turnSec, platformTorqueKeys(gyroTorqueDeg)),
    task("KEY_ENTRY", p61Sec, sepSec, entryPadKeys(pad)),
    task("SELECT_P62", sepSec - P62_LEAD_SEC, sepSec, SELECT_P62_KEYS),
    task("SEPARATE", sepSec, pad.tEntryInterfaceSec, []),
  ];
}

/** Clear the keyboard and select P00, where the LGC takes an uplink. */
export const freeComputerTask = (nowSec: number, bySec: number): CrewTask =>
  task("FREE_COMPUTER", nowSec, bySec, FREE_COMPUTER_KEYS);

/** What the crew does about a message, from `nowSec` on. */
export function crewTasks(message: GroundMessage, nowSec: number): CrewTask[] {
  return tasksFor(message, nowSec).map((t) => ({ ...t, dueSec: Math.max(t.dueSec, nowSec) }));
}

function tasksFor(message: GroundMessage, nowSec: number): CrewTask[] {
  switch (message.kind) {
    case "MANEUVER_PAD":
      return burnTasks(message);
    case "DESCENT_PAD":
      return [
        task("KEY_IGNITION_TIME", nowSec, message.tIgnSec, ignitionTimeKeys(message.tIgnSec)),
        task(
          "SELECT_P63",
          message.selectP63Sec,
          message.tIgnSec - P63_MIN_LEAD_SEC,
          SELECT_P63_KEYS
        ),
      ];
    case "ENTRY_PAD":
      return entryTasks(message);
    default:
      return [];
  }
}
