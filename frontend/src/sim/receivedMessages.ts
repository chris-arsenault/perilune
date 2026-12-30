/**
 * The messages that have reached the spacecraft, and how far the crew has got with each. This only
 * watches: it is told what the radio delivered, which keys were pressed and which engine lit, and
 * nothing in the flight depends on it.
 */

import type {
  BurnId,
  ControlMode,
  CrewTask,
  CrewTaskId,
  DskyKey,
  GroundMessage,
  MessageFate,
  ReceivedMessageView,
} from "../contracts";
import { AFTER_UPLINK_SEC, crewTasks } from "./crewTimetable";

/** What a message is about: a later one on the same subject takes its place. */
function subject(message: GroundMessage): string {
  switch (message.kind) {
    case "MANEUVER_PAD":
    case "NO_BURN":
    case "BURN_NOT_NEEDED":
      return message.burn;
    case "DESCENT_PAD":
    case "NO_DESCENT":
      return "DESCENT";
    default:
      return message.kind;
  }
}

/** The moment a message is about (s). */
function eventSec(message: GroundMessage): number | null {
  if ("tIgnSec" in message) return message.tIgnSec;
  return message.kind === "ENTRY_PAD" ? message.tSeparationSec : null;
}

/** Where the register being loaded begins, at its sign, or `null` outside a register. */
function registerStart(keys: readonly DskyKey[], index: number): number | null {
  for (let i = index - 1; i >= 0; i--) {
    if (keys[i] === "PLUS" || keys[i] === "MINUS") return i;
    if (!/^\d$/.test(keys[i])) return null;
  }
  return null;
}

/** The computers turn the ship, and Eagle's lights the engine, only with the switch on AUTO. */
function neededControlMode(message: GroundMessage): ControlMode | null {
  return ["MANEUVER_PAD", "DESCENT_PAD", "ENTRY_PAD"].includes(message.kind) ? "PGNS_AUTO" : null;
}

/** Follow one more key. One out of place spoils the entry it is in, which begins again at `VERB`. */
function followKey(task: CrewTask, key: DskyKey): CrewTask {
  const { keys, keysPressed } = task;
  if (task.done || keys.length === 0) return task;
  if (key === keys[keysPressed]) {
    const pressed = keysPressed + 1;
    return { ...task, keysPressed: pressed, wrongKey: null, done: pressed === keys.length };
  }
  const register = key === "CLR" ? registerStart(keys, keysPressed) : null;
  if (register !== null) return { ...task, keysPressed: register, wrongKey: null };
  if (keys[keysPressed] === "VERB") return task; // Between two entries a stray key spoils nothing
  const start = keys.lastIndexOf("VERB", keysPressed);
  if (key === "VERB") return { ...task, keysPressed: start + 1, wrongKey: null };
  // Until the first entry is in, these may be keys for something else
  return { ...task, keysPressed: start, wrongKey: start === 0 ? null : key };
}

export class ReceivedMessages {
  #messages: readonly ReceivedMessageView[] = [];

  /** Oldest first. The same array until something changes. */
  public get view(): readonly ReceivedMessageView[] {
    return this.#messages;
  }

  /**
   * The radio delivered this. `uplinkSec` is how long a computer still has to take in data, and
   * `accepted` is false when the computer this was sent to would not have it.
   */
  public receive(message: GroundMessage, nowSec: number, uplinkSec = 0, accepted = true): void {
    const tasks = crewTasks(message, nowSec + uplinkSec + AFTER_UPLINK_SEC);
    this.#add(message, nowSec, tasks, accepted ? "OPEN" : "REFUSED");
  }

  /** This was aboard when the flight began, with these tasks already behind the crew. */
  public haveAboard(
    message: GroundMessage,
    nowSec: number,
    done: readonly CrewTaskId[] = []
  ): void {
    const tasks = crewTasks(message, nowSec).map((task) =>
      done.includes(task.id) ? { ...task, keysPressed: task.keys.length, done: true } : task
    );
    this.#add(message, null, tasks);
  }

  /** Somebody pressed a key on the DSKY. */
  public keyPressed(key: DskyKey): void {
    this.#changeTasks((task) => followKey(task, key));
  }

  /** The crew did this in another way than by the keys planned for it. */
  public taskDone(id: CrewTaskId): void {
    this.#changeTasks((task) => (task.id === id && !task.done ? { ...task, done: true } : task));
  }

  /** The engine lit for this, or the modules are apart. */
  public actedOn(about: BurnId | "DESCENT" | "ENTRY_PAD"): void {
    this.#close(about, "DONE");
  }

  /** Another burn has changed the orbit that the descent PAD was worked out for. */
  public voidDescent(): void {
    this.#close("DESCENT", "VOID");
  }

  #add(
    message: GroundMessage,
    receivedSec: number | null,
    tasks: readonly CrewTask[],
    fate: MessageFate = "OPEN"
  ): void {
    const about = subject(message);
    if (fate === "OPEN") this.#close(about, "REPLACED");
    const id = `${this.#messages.length}-${about}-${receivedSec?.toFixed(2) ?? "aboard"}`;
    this.#messages = [
      ...this.#messages,
      {
        id,
        message,
        receivedSec,
        fate,
        eventSec: eventSec(message),
        controlMode: neededControlMode(message),
        tasks,
      },
    ];
  }

  #close(about: string, fate: MessageFate): void {
    if (!this.#messages.some((m) => m.fate === "OPEN" && subject(m.message) === about)) return;
    this.#messages = this.#messages.map((m) =>
      m.fate === "OPEN" && subject(m.message) === about ? { ...m, fate, tasks: [] } : m
    );
  }

  #changeTasks(change: (task: CrewTask) => CrewTask): void {
    let changed = false;
    const messages = this.#messages.map((m) => {
      const tasks = m.tasks.map(change);
      if (tasks.every((task, i) => task === m.tasks[i])) return m;
      changed = true;
      return { ...m, tasks };
    });
    if (changed) this.#messages = messages;
  }
}
