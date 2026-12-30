/** What has been received aboard from Mission Control, for the page to show. */

import type { DskyKey } from "./agc";
import type { GroundMessage } from "./radio";
import type { ControlMode } from "./telemetry";

/** One thing the crew does about a message. */
export type CrewTaskId =
  | "TURN_PLATFORM"
  | "KEY_INJECTION"
  | "KEY_BURN"
  | "FREE_COMPUTER"
  | "KEY_IGNITION_TIME"
  | "SELECT_P63"
  | "KEY_ENTRY"
  | "SELECT_P62"
  | "SEPARATE";

export interface CrewTask {
  readonly id: CrewTaskId;
  /** When the crew starts on it, seconds after liftoff. */
  readonly dueSec: number;
  /** After this it is of no use. */
  readonly bySec: number;
  /** What to key in. Empty for a switch. */
  readonly keys: readonly DskyKey[];
  /** How many of those keys have been pressed, by whoever is at the DSKY. */
  readonly keysPressed: number;
  /** A key that did not belong there, until the entry it spoiled is begun again. */
  readonly wrongKey: DskyKey | null;
  readonly done: boolean;
}

/** What has to arrive before the crew can key a message in. */
export type AwaitedMessage =
  /** This one is early: another follows with the final numbers. */
  | "FINAL_PAD"
  /** The computer is still taking in the data these numbers go with. */
  | "DATA_LOADING"
  /** The computer refused those data. They have to be sent again. */
  | "DATA_AGAIN";

/**
 * What became of a message.
 *
 * - `OPEN`: it stands. Whether its time has gone by is for the clock to say.
 * - `LOADING`: data that a computer is taking in, or has yet to be seen to have taken.
 * - `TAKEN`: the computer has the data.
 * - `DONE`: acted on. The engine lit for it, or the modules are apart.
 * - `REPLACED`: a later message is about the same thing.
 * - `REFUSED`: the computer it was sent to would not take it.
 * - `VOID`: the flight has changed since, so its numbers no longer hold.
 */
export type MessageFate = "OPEN" | "LOADING" | "TAKEN" | "DONE" | "REPLACED" | "REFUSED" | "VOID";

export interface ReceivedMessageView {
  /** Names this message among those of one flight. */
  readonly id: string;
  readonly message: GroundMessage;
  /** When it arrived, seconds after liftoff. `null` if it was aboard when this flight began. */
  readonly receivedSec: number | null;
  readonly fate: MessageFate;
  /** The moment it is about, such as ignition, if there is one. */
  readonly eventSec: number | null;
  /** Where the mode switch has to be for the computer to do its part, or `null` if it can be anywhere. */
  readonly controlMode: ControlMode | null;
  /** What to wait for before keying this in, or `null` if nothing. */
  readonly waitingFor: AwaitedMessage | null;
  /** In the order they are done. Empty once the message no longer stands. */
  readonly tasks: readonly CrewTask[];
}
