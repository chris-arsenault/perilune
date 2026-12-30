/**
 * The messages that have reached the spacecraft, and how far the crew has got with each. This only
 * watches: it is told what the radio delivered, which keys were pressed and which engine lit, and
 * nothing in the flight depends on it.
 */

import type {
  AwaitedMessage,
  BurnId,
  ControlMode,
  CrewTask,
  CrewTaskId,
  DskyKey,
  GroundMessage,
  MessageFate,
  ReceivedMessageView,
} from "../contracts";
import { crewTasks, freeComputerTask } from "./crewTimetable";

/** How long automatic warp waits for a person to start on what is due (s). */
const HOLD_SEC = 300;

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
  if (keysPressed === 0 || keys[keysPressed] === "VERB") {
    return task; // Between two entries a stray key spoils nothing
  }
  const start = Math.max(0, keys.lastIndexOf("VERB", keysPressed));
  if (key === "VERB") return { ...task, keysPressed: start + 1, wrongKey: null };
  // Until the first entry is in, these may be keys for something else
  return { ...task, keysPressed: start, wrongKey: start === 0 ? null : key };
}

export class ReceivedMessages {
  #messages: readonly ReceivedMessageView[] = [];
  #eagleWaitsFor: AwaitedMessage | null = null;

  /** Oldest first. The same array until something changes. */
  public get view(): readonly ReceivedMessageView[] {
    return this.#messages;
  }

  /**
   * The radio delivered this. `accepted` is false when the computer it was sent to would not have
   * it. Whether Eagle's took its data is seen only later: see `eagleData`.
   */
  public receive(message: GroundMessage, nowSec: number, accepted = true): void {
    if (!accepted) this.#add(message, nowSec, [], "REFUSED");
    else if (message.kind === "CMC_STATE_UPLINK") this.#add(message, nowSec, [], "TAKEN");
    else if (message.kind === "LGC_UPLINK") {
      this.#add(message, nowSec, [], "LOADING");
      this.#eagleWaitsFor = "DATA_LOADING";
      this.#planDescent(nowSec);
    } else {
      this.#add(message, nowSec, crewTasks(message, nowSec));
      if (message.kind === "DESCENT_PAD") this.#planDescent(nowSec);
    }
  }

  /** Eagle's computer has finished with the uplink. It is seen to have the data, or not. */
  public eagleData(taken: boolean, nowSec: number, canTakeUplink: boolean): void {
    this.#close("LGC_UPLINK", taken ? "TAKEN" : "REFUSED");
    this.#eagleWaitsFor = taken ? null : "DATA_AGAIN";
    this.#planDescent(nowSec);
    if (canTakeUplink) this.taskDone("FREE_COMPUTER");
  }

  /** P63 did not start, or gave up: select it again, and key in the ignition time if it is gone. */
  public p63Stopped(hasIgnitionTime: boolean): void {
    this.#changeTasks((task) => {
      const again =
        task.id === "SELECT_P63" || (task.id === "KEY_IGNITION_TIME" && !hasIgnitionTime);
      return again && task.done ? { ...task, keysPressed: 0, done: false } : task;
    });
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

  /** Fastest automatic warp that leaves a person time to act on what is due (x real time). */
  public warpLimit(nowSec: number): number {
    let limit = Infinity;
    for (const { fate, tasks } of this.#messages) {
      const task = fate === "OPEN" ? tasks.find((t) => !t.done && nowSec <= t.bySec) : undefined;
      if (!task) continue;
      const started = task.keysPressed > 0;
      if (started) return 1;
      // Nobody has to fly the injection by hand, and somebody may leave any of this undone
      if (task.id === "KEY_INJECTION" || nowSec > task.dueSec + HOLD_SEC) continue;
      limit = Math.min(limit, Math.max(1, task.dueSec - nowSec));
    }
    return limit;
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

  /** What the crew can do about the descent PAD depends on what Eagle's computer holds. */
  #planDescent(nowSec: number): void {
    this.#messages = this.#messages.map((m) => {
      if (m.fate !== "OPEN" || m.message.kind !== "DESCENT_PAD") return m;
      if (m.message.stateVectorLater) return { ...m, waitingFor: "FINAL_PAD", tasks: [] };
      const waitingFor = this.#eagleWaitsFor;
      let tasks = waitingFor ? [] : crewTasks(m.message, nowSec);
      if (waitingFor === "DATA_AGAIN") tasks = [freeComputerTask(nowSec, m.message.tIgnSec)];
      return { ...m, waitingFor, tasks };
    });
  }

  #add(
    message: GroundMessage,
    receivedSec: number | null,
    tasks: readonly CrewTask[],
    fate: MessageFate = "OPEN"
  ): void {
    const about = subject(message);
    if (fate !== "REFUSED") this.#close(about, "REPLACED");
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
        waitingFor: null,
        tasks,
      },
    ];
  }

  #close(about: string, fate: MessageFate): void {
    const stands = (m: ReceivedMessageView) =>
      (m.fate === "OPEN" || m.fate === "LOADING") && subject(m.message) === about;
    if (!this.#messages.some(stands)) return;
    this.#messages = this.#messages.map((m) =>
      stands(m) ? { ...m, fate, waitingFor: null, tasks: [] } : m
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
