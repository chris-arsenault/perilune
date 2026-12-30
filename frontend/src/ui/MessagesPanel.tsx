import type {
  ControlMode,
  CrewTask,
  ObservatorySnapshot,
  OperationMode,
  ReceivedMessageView,
  SimCommand,
} from "../contracts";
import { keyLabel, keyLines, type KeyLine } from "./dskyKeyGuide";
import { formatControlMode, formatGet } from "./format";
import {
  currentMessage,
  describeMessage,
  duration,
  eventLabel,
  fateText,
  isTimeGone,
  TASK_TEXT,
  WAIT_TEXT,
} from "./messageText";

export interface MessagesPanelProps {
  snapshot: ObservatorySnapshot | null;
  operationMode: OperationMode;
  onCommand: (command: SimCommand) => void;
  /** Phone: the DSKY is on another panel. */
  onOpenDsky?: () => void;
}

/** How long before its time the switch for a step is offered (s). */
const SWITCH_LEAD_SEC = 30;

const received = (m: ReceivedMessageView): string =>
  m.receivedSec === null
    ? "Aboard when this flight began"
    : `Received ${formatGet(m.receivedSec)} GET`;

/** The next thing to do about a message, if there is still time for it. */
const nextTask = (m: ReceivedMessageView, nowSec: number): CrewTask | undefined =>
  m.tasks.find((task) => !task.done && nowSec <= task.bySec);

/** Mission Control's messages that have reached the spacecraft, and what to do about them. */
export function MessagesPanel({
  snapshot,
  operationMode,
  onCommand,
  onOpenDsky,
}: MessagesPanelProps) {
  const messages = snapshot?.received ?? [];
  const nowSec = snapshot?.vehicle.missionTimeSec ?? 0;
  const current = currentMessage(messages, nowSec);

  if (!snapshot || !current) {
    return (
      <div className="obs-subpanel" data-testid="messages-panel">
        <h2 className="obs-msg-title perilune-heading">MESSAGES FROM MISSION CONTROL</h2>
        <p className="obs-msg-text">
          Nothing has been received yet. Mission Control radios up the numbers for each engine burn,
          and they appear here when they reach the spacecraft.
        </p>
      </div>
    );
  }

  const others = messages.filter((m) => m !== current).reverse();
  return (
    <div className="obs-inspector-stack" data-testid="messages-panel">
      <CurrentMessage
        key={current.id}
        message={current}
        nowSec={nowSec}
        operationMode={operationMode}
        controlMode={snapshot.controlMode}
        onCommand={onCommand}
        onOpenDsky={onOpenDsky}
      />
      {others.length > 0 && (
        <section className="obs-subpanel" aria-label="Other messages">
          <h2 className="obs-subhead">OTHER MESSAGES</h2>
          {others.map((m) => (
            <OtherMessage key={m.id} message={m} nowSec={nowSec} />
          ))}
        </section>
      )}
    </div>
  );
}

function CurrentMessage({
  message,
  nowSec,
  operationMode,
  controlMode,
  onCommand,
  onOpenDsky,
}: {
  message: ReceivedMessageView;
  nowSec: number;
  operationMode: OperationMode;
  controlMode: ControlMode;
  onCommand: (command: SimCommand) => void;
  onOpenDsky?: () => void;
}) {
  const { title, lead, rows } = describeMessage(message.message);
  const gone = isTimeGone(message, nowSec);
  const manual = operationMode === "MANUAL";
  const next = gone ? undefined : nextTask(message, nowSec);
  const toDo = message.tasks.length > 0 && !gone;
  const needed = message.controlMode;
  // The rocket flies the injection without the switch, unless the person has begun to take over
  const optional = message.tasks[0]?.id === "KEY_INJECTION" && message.tasks[0].keysPressed === 0;

  return (
    <section className="obs-subpanel obs-msg" aria-label={title} data-testid="message-current">
      <div className="obs-subpanel-header">
        <h2 className="obs-msg-title perilune-heading">{title}</h2>
        <FateTag message={message} nowSec={nowSec} />
      </div>
      <p className="obs-msg-received">{received(message)}</p>
      <p className="obs-msg-text">{lead}</p>
      {message.eventSec !== null && message.fate === "OPEN" && (
        <p className="obs-msg-countdown" data-testid="message-countdown">
          {eventLabel(message.message)}{" "}
          <strong>
            {nowSec <= message.eventSec
              ? `in ${duration(message.eventSec - nowSec)}`
              : `was ${duration(nowSec - message.eventSec)} ago`}
          </strong>
        </p>
      )}
      <MessageRows rows={rows} />

      {gone && (
        <p className="obs-msg-note obs-msg-note--warn" data-testid="message-gone">
          The time for this has gone, so do not key it in now. Mission Control does not repeat the
          numbers for a burn that was missed.
        </p>
      )}
      {!gone && message.waitingFor && (
        <p className="obs-msg-note obs-msg-note--warn" role="status" data-testid="message-wait">
          {WAIT_TEXT[message.waitingFor]}
        </p>
      )}
      {toDo && !manual && (
        <p className="obs-msg-note" data-testid="message-auto">
          The scripted crew does this for you. To do it yourself, choose MANUAL
          {onOpenDsky ? " on the FLY panel" : " at the top of the page"}.
        </p>
      )}
      {toDo && manual && !optional && needed !== null && controlMode !== needed && (
        <div className="obs-msg-note obs-msg-note--warn" data-testid="message-switch">
          <p>
            The mode switch is at {formatControlMode(controlMode)}. Set it to{" "}
            {formatControlMode(needed)}, or the computer {withoutAuto(message)}.
          </p>
          <button
            type="button"
            className="obs-btn obs-btn--amber"
            onClick={() => onCommand({ type: "SET_CONTROL_MODE", mode: needed })}
            data-testid="message-set-mode"
          >
            SET {formatControlMode(needed)}
          </button>
        </div>
      )}

      {toDo && (
        <ol className="obs-msg-tasks">
          {message.tasks.map((task) => (
            <TaskItem
              key={task.id}
              task={task}
              nowSec={nowSec}
              open={task === next}
              manual={manual}
              onCommand={onCommand}
              onOpenDsky={onOpenDsky}
            />
          ))}
        </ol>
      )}
      {toDo && !next && !message.waitingFor && message.tasks.every((t) => t.done) && (
        <p className="obs-msg-note" data-testid="message-waiting">
          {message.message.kind === "ASCENT_PAD"
            ? "Everything is keyed in. Before liftoff, stage Eagle, arm the ascent engine, and press PRO when V99 flashes."
            : "Everything is keyed in. The computer does the rest at its time."}
        </p>
      )}
    </section>
  );
}

/** What goes wrong when the mode switch is left somewhere else. */
function withoutAuto({ message }: ReceivedMessageView): string {
  if (message.kind === "ASCENT_PAD") return "may not steer Eagle during ascent";
  const eagle =
    message.kind === "DESCENT_PAD" || (message.kind === "MANEUVER_PAD" && message.burn === "DOI");
  if (eagle) return "will not turn Eagle or light its engine";
  return message.kind === "ENTRY_PAD"
    ? "may not steer the ship, or the capsule through the atmosphere"
    : "may not turn the ship for the burn";
}

function FateTag({ message, nowSec }: { message: ReceivedMessageView; nowSec: number }) {
  const text = fateText(message, nowSec);
  const tone =
    text === "TO DO"
      ? "amber"
      : text === "DONE" || text === "TAKEN BY COMPUTER"
        ? "emerald"
        : text === "NOT TAKEN"
          ? "crimson"
          : "";
  return (
    <span
      className={`obs-micro-tag ${tone && `obs-micro-tag--${tone}`}`}
      data-testid="message-fate"
    >
      {text}
    </span>
  );
}

function MessageRows({ rows }: { rows: readonly (readonly [string, string])[] }) {
  if (rows.length === 0) return null;
  return (
    <dl className="obs-msg-rows">
      {rows.map(([label, value]) => (
        <div key={label}>
          <dt>{label}</dt>
          <dd>{value}</dd>
        </div>
      ))}
    </dl>
  );
}

function OtherMessage({ message, nowSec }: { message: ReceivedMessageView; nowSec: number }) {
  const { title, lead, rows } = describeMessage(message.message);
  return (
    <details className="obs-msg-other">
      <summary>
        <span>{title}</span>
        <FateTag message={message} nowSec={nowSec} />
      </summary>
      <p className="obs-msg-received">{received(message)}</p>
      <p className="obs-msg-text">{lead}</p>
      <MessageRows rows={rows} />
    </details>
  );
}

function taskTiming(task: CrewTask, nowSec: number, manual: boolean): string {
  if (task.done) return "DONE";
  if (nowSec > task.bySec) return "TOO LATE";
  if (nowSec < task.dueSec)
    return `${manual ? "START" : "STARTS"} IN ${duration(task.dueSec - nowSec).toUpperCase()}`;
  if (!manual) return "NOW";
  return task.id === "KEY_INJECTION" ? "IF YOU WISH, NOW" : "DO IT NOW";
}

function TaskItem({
  task,
  nowSec,
  open,
  manual,
  onCommand,
  onOpenDsky,
}: {
  task: CrewTask;
  nowSec: number;
  /** This is the step to do next. */
  open: boolean;
  manual: boolean;
  onCommand: (command: SimCommand) => void;
  onOpenDsky?: () => void;
}) {
  const { title, why } = TASK_TEXT[task.id];
  const due = !task.done && nowSec >= task.dueSec && nowSec <= task.bySec;
  return (
    <li aria-current={open ? "step" : undefined} data-testid={`task-${task.id}`}>
      <div className="obs-subpanel-header">
        <h3 className="obs-msg-task-title">{title}</h3>
        <span
          className={`obs-micro-tag ${task.done ? "obs-micro-tag--emerald" : due ? "obs-micro-tag--amber" : ""}`}
        >
          {taskTiming(task, nowSec, manual)}
        </span>
      </div>
      {open && (
        <>
          <p className="obs-msg-text">
            {why}
            {manual && task.id === "KEY_BURN" && nowSec < task.dueSec && " You can start sooner."}
          </p>
          {task.keys.length > 0 && (
            <>
              <p className="obs-msg-text">
                {manual
                  ? "On the DSKY, press these keys from left to right:"
                  : "The crew presses these keys on the DSKY:"}
              </p>
              <KeySequence task={task} />
              {manual && onOpenDsky && (
                <button
                  type="button"
                  className="obs-btn"
                  onClick={onOpenDsky}
                  data-testid="message-open-dsky"
                >
                  OPEN DSKY
                </button>
              )}
            </>
          )}
          {task.keys.length === 0 && manual && nowSec >= task.dueSec - SWITCH_LEAD_SEC && (
            <button
              type="button"
              className="obs-btn obs-btn--crimson"
              onClick={() => onCommand({ type: "SEPARATE_SM" })}
              data-testid="message-separate"
            >
              CM/SM SEP
            </button>
          )}
        </>
      )}
    </li>
  );
}

function KeySequence({ task }: { task: CrewTask }) {
  return (
    <>
      <WrongKey task={task} />
      <ol className="obs-msg-keys" data-testid="message-keys">
        {keyLines(task.keys).map((line) => (
          <KeyRow key={line.start} line={line} keysPressed={task.keysPressed} />
        ))}
      </ol>
    </>
  );
}

function KeyRow({ line, keysPressed }: { line: KeyLine; keysPressed: number }) {
  const now = keysPressed >= line.start && keysPressed < line.start + line.keys.length;
  return (
    <li className={now ? "is-now" : ""} aria-current={now ? "step" : undefined}>
      <span className="obs-msg-keycaps">
        {line.keys.map((label, i) => {
          const index = line.start + i;
          const state = index < keysPressed ? "is-done" : index === keysPressed ? "is-next" : "";
          return (
            <kbd key={index} className={state} data-testid={state ? `key-${state}` : undefined}>
              {label}
            </kbd>
          );
        })}
      </span>
      <span className="obs-msg-meaning">{line.meaning}</span>
    </li>
  );
}

/** The container stays, so that screen readers hear of it. */
function WrongKey({ task }: { task: CrewTask }) {
  return (
    <div role="status">
      {task.wrongKey !== null && (
        <p className="obs-msg-note obs-msg-note--warn" data-testid="message-wrong-key">
          {keyLabel(task.wrongKey)} was not the next key. Start this entry again at VERB.
        </p>
      )}
    </div>
  );
}

/** Phone: the line to key next, above the DSKY that covers the messages. */
export function KeyGuideStrip({
  snapshot,
  operationMode,
}: Pick<MessagesPanelProps, "snapshot" | "operationMode">) {
  const nowSec = snapshot?.vehicle.missionTimeSec ?? 0;
  const message = currentMessage(snapshot?.received ?? [], nowSec);
  if (!message || operationMode !== "MANUAL" || isTimeGone(message, nowSec)) return null;
  const task = nextTask(message, nowSec);
  if (!task || task.keys.length === 0) return null;
  const line = keyLines(task.keys).findLast((l) => l.start <= task.keysPressed)!;
  return (
    <section className="obs-msg-strip" aria-label="Next keys" data-testid="key-guide-strip">
      <div className="obs-subpanel-header">
        <span className="obs-msg-task-title">{TASK_TEXT[task.id].title}</span>
        <span className="obs-micro-tag">{taskTiming(task, nowSec, true)}</span>
      </div>
      <WrongKey task={task} />
      <ol className="obs-msg-keys">
        <KeyRow line={line} keysPressed={task.keysPressed} />
      </ol>
    </section>
  );
}
