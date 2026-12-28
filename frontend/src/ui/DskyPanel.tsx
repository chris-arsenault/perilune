import { useEffect, useRef } from "react";
import type {
  DskyKey,
  DskyLamps,
  DskyState,
  MissionStageId,
  OperationMode,
  SimCommand,
} from "../contracts";
import { formatOctal } from "./format";
import { useExplain } from "./observatoryPopupContext";
import {
  buildDskyAlarmBadgePopup,
  buildDskyDisplayPopup,
  buildDskyKeyPopup,
  buildDskyLampPopup,
} from "./popupContentFlightDeck";
import { getStageUiMeta, type StageDskyMacro } from "./stageRegistry";

export interface DskyPanelProps {
  dsky: DskyState | null;
  operationMode?: OperationMode;
  highlightedKey?: DskyKey | null;
  stageId?: MissionStageId;
  onCommand: (command: SimCommand) => void;
}

interface LampSpec {
  key: keyof DskyLamps;
  label: string;
  tone: "white" | "amber" | "crimson";
}

const LEFT_LAMPS: readonly LampSpec[] = [
  { key: "uplinkActy", label: "UPLINK ACTY", tone: "white" },
  { key: "noAtt", label: "NO ATT", tone: "white" },
  { key: "stby", label: "STBY", tone: "white" },
  { key: "keyRel", label: "KEY REL", tone: "white" },
  { key: "oprErr", label: "OPR ERR", tone: "white" },
  { key: "alt", label: "ALT", tone: "amber" },
];

const RIGHT_LAMPS: readonly LampSpec[] = [
  { key: "temp", label: "TEMP", tone: "amber" },
  { key: "gimbalLock", label: "GIMBAL LOCK", tone: "crimson" },
  { key: "prog", label: "PROG", tone: "amber" },
  { key: "restart", label: "RESTART", tone: "crimson" },
  { key: "tracker", label: "TRACKER", tone: "amber" },
  { key: "vel", label: "VEL", tone: "amber" },
];

const EMPTY_DSKY: DskyState = {
  prog: "  ",
  verb: "  ",
  noun: "  ",
  r1: { sign: " ", digits: "     " },
  r2: { sign: " ", digits: "     " },
  r3: { sign: " ", digits: "     " },
  verbNounFlash: false,
  lamps: {
    compActy: false,
    uplinkActy: false,
    noAtt: false,
    stby: false,
    keyRel: false,
    oprErr: false,
    temp: false,
    gimbalLock: false,
    prog: false,
    restart: false,
    tracker: false,
    alt: false,
    vel: false,
  },
  alarmCode: null,
  alarmCount: 0,
};

function renderTwoDigit(val: string): string {
  return (val || "  ").padStart(2, " ").slice(0, 2);
}

function renderFiveDigits(val: string): string {
  return (val || "     ").padStart(5, " ").slice(0, 5);
}

const MACRO_KEY_PACE_MS = 70;

export function DskyPanel({
  dsky,
  operationMode = "MANUAL",
  highlightedKey = null,
  stageId = "POWERED_DESCENT",
  onCommand,
}: DskyPanelProps) {
  const state = dsky ?? EMPTY_DSKY;
  const isAuto = operationMode === "AUTO";
  const stageMacros = getStageUiMeta(stageId).capabilities.dskyMacros;
  const explain = useExplain();
  const macroTimersRef = useRef<number[]>([]);
  const onCommandRef = useRef(onCommand);
  onCommandRef.current = onCommand;

  const clearMacroTimers = () => {
    for (const timerId of macroTimersRef.current) {
      window.clearTimeout(timerId);
    }
    macroTimersRef.current = [];
  };

  useEffect(() => {
    return () => {
      for (const timerId of macroTimersRef.current) {
        window.clearTimeout(timerId);
      }
      macroTimersRef.current = [];
    };
  }, [stageId]);

  const pressKey = (key: DskyKey) => {
    onCommand({ type: "DSKY_KEY", key });
  };

  const keyClass = (key: DskyKey, extra = ""): string =>
    `obs-dsky-key${extra ? ` ${extra}` : ""}${highlightedKey === key ? " is-active-key" : ""}`;

  /**
   * Real Block II CHAN_DSKY_IN (0o15) is a single 5-bit hardware register serviced
   * via KEYRUPT1, so multi-key macros must be paced rather than fired synchronously.
   */
  const runKeySequence = (sequence: readonly DskyKey[]) => {
    clearMacroTimers();
    const timers: number[] = [];
    sequence.forEach((key, index) => {
      const id = window.setTimeout(() => {
        onCommandRef.current({ type: "DSKY_KEY", key });
      }, index * MACRO_KEY_PACE_MS);
      timers.push(id);
    });
    macroTimersRef.current = timers;
  };

  const triggerMacro = (macro: StageDskyMacro) => {
    switch (macro.action.type) {
      case "KEY_SEQUENCE":
        runKeySequence(macro.action.keys);
        break;
      case "SINGLE_KEY":
        pressKey(macro.action.key);
        break;
      case "COMMAND":
        onCommand(macro.action.command);
        break;
    }
  };

  return (
    <section className="obs-panel obs-dsky" aria-label="Block II DSKY Interface">
      <header className="obs-panel-header">
        <span className="obs-panel-title">BLOCK II DSKY</span>
        <div
          className="obs-panel-meta"
          {...explain("dsky-alarm-meta", () => buildDskyAlarmBadgePopup(state), "right")}
        >
          {isAuto && <span className="obs-micro-tag obs-micro-tag--cyan">AUTO</span>}
          {state.alarmCode !== null ? (
            <span className="obs-alarm-badge" data-testid="dsky-alarm-badge">
              ALARM {formatOctal(state.alarmCode, 4)}
            </span>
          ) : (
            <span className="obs-micro-tag">NOMINAL</span>
          )}
          {state.alarmCount > 0 && (
            <span className="obs-micro-tag obs-micro-tag--amber">#{state.alarmCount}</span>
          )}
        </div>
      </header>

      {/* Authentic Block II two-column top half: Caution Lamps + EL Numeric Panel */}
      <div className="obs-dsky-top">
        <div className="obs-dsky-lamps" aria-label="DSKY Status and Caution Lamps">
          <div className="obs-dsky-lamp-col">
            {LEFT_LAMPS.map((lamp) => {
              const lit = state.lamps[lamp.key];
              return (
                <div
                  key={lamp.key}
                  className={`obs-lamp obs-lamp--${lamp.tone} ${lit ? "is-lit" : ""}`}
                  data-testid={`dsky-lamp-${lamp.key}`}
                  data-lit={lit ? "true" : "false"}
                  {...explain(`lamp-${lamp.key}`, () => buildDskyLampPopup(lamp.key, lit), "right")}
                >
                  {lamp.label}
                </div>
              );
            })}
          </div>
          <div className="obs-dsky-lamp-col">
            {RIGHT_LAMPS.map((lamp) => {
              const lit = state.lamps[lamp.key];
              return (
                <div
                  key={lamp.key}
                  className={`obs-lamp obs-lamp--${lamp.tone} ${lit ? "is-lit" : ""}`}
                  data-testid={`dsky-lamp-${lamp.key}`}
                  data-lit={lit ? "true" : "false"}
                  {...explain(`lamp-${lamp.key}`, () => buildDskyLampPopup(lamp.key, lit), "right")}
                >
                  {lamp.label}
                </div>
              );
            })}
          </div>
        </div>

        <div className="obs-dsky-el" aria-label="DSKY Electroluminescent Numeric Display">
          <div className="obs-dsky-el-row obs-dsky-el-row--top">
            <div
              className={`obs-dsky-comp-acty ${state.lamps.compActy ? "is-lit" : ""}`}
              data-testid="dsky-lamp-compActy"
              data-lit={state.lamps.compActy ? "true" : "false"}
              {...explain(
                "lamp-compActy",
                () => buildDskyLampPopup("compActy", state.lamps.compActy),
                "right"
              )}
            >
              <span>COMP</span>
              <span>ACTY</span>
            </div>
            <div
              className="obs-dsky-pair"
              {...explain(
                "dsky-prog",
                () => buildDskyDisplayPopup("PROG", state, stageId),
                "right"
              )}
            >
              <span className="obs-dsky-pair-label">PROG</span>
              <span className="obs-dsky-digits obs-dsky-digits--2" data-testid="dsky-prog">
                {renderTwoDigit(state.prog)}
              </span>
            </div>
          </div>

          <div
            className={`obs-dsky-el-row obs-dsky-el-row--vn ${state.verbNounFlash ? "is-flashing" : ""}`}
            data-testid="dsky-vn-row"
            data-flashing={state.verbNounFlash ? "true" : "false"}
          >
            <div
              className="obs-dsky-pair"
              {...explain(
                "dsky-verb",
                () => buildDskyDisplayPopup("VERB", state, stageId),
                "right"
              )}
            >
              <span className="obs-dsky-pair-label">VERB</span>
              <span className="obs-dsky-digits obs-dsky-digits--2" data-testid="dsky-verb">
                {renderTwoDigit(state.verb)}
              </span>
            </div>
            <div
              className="obs-dsky-pair"
              {...explain(
                "dsky-noun",
                () => buildDskyDisplayPopup("NOUN", state, stageId),
                "right"
              )}
            >
              <span className="obs-dsky-pair-label">NOUN</span>
              <span className="obs-dsky-digits obs-dsky-digits--2" data-testid="dsky-noun">
                {renderTwoDigit(state.noun)}
              </span>
            </div>
          </div>

          <div className="obs-dsky-regs">
            {(
              [
                { id: "r1", reg: state.r1, label: "R1" },
                { id: "r2", reg: state.r2, label: "R2" },
                { id: "r3", reg: state.r3, label: "R3" },
              ] as const
            ).map(({ id, reg, label }) => (
              <div
                key={id}
                className="obs-dsky-reg-row"
                {...explain(
                  `dsky-${id}`,
                  () => buildDskyDisplayPopup(label, state, stageId),
                  "right"
                )}
              >
                <span className="obs-dsky-reg-tag">{label}</span>
                <span className="obs-dsky-sign" data-testid={`dsky-${id}-sign`}>
                  {reg.sign}
                </span>
                <span className="obs-dsky-digits obs-dsky-digits--5" data-testid={`dsky-${id}`}>
                  {renderFiveDigits(reg.digits)}
                </span>
              </div>
            ))}
          </div>
        </div>
      </div>

      {/* Authentic 19-Key Block II DSKY Keypad (7 columns: 2-3-3-3-3-3-2) */}
      <div
        className={`obs-dsky-keypad ${isAuto ? "is-auto-mirror" : ""}`}
        role="group"
        aria-label="DSKY 19-Key Keypad"
      >
        <div className="obs-dsky-keycol obs-dsky-keycol--pair">
          <button
            type="button"
            className={keyClass("VERB", "obs-dsky-key--cmd")}
            onClick={() => pressKey("VERB")}
            data-testid="dsky-key-VERB"
            {...explain(
              "key-VERB",
              () => buildDskyKeyPopup("VERB", operationMode, highlightedKey === "VERB"),
              "right"
            )}
          >
            VERB
          </button>
          <button
            type="button"
            className={keyClass("NOUN", "obs-dsky-key--cmd")}
            onClick={() => pressKey("NOUN")}
            data-testid="dsky-key-NOUN"
            {...explain(
              "key-NOUN",
              () => buildDskyKeyPopup("NOUN", operationMode, highlightedKey === "NOUN"),
              "right"
            )}
          >
            NOUN
          </button>
        </div>

        <div className="obs-dsky-keycol">
          <button
            type="button"
            className={keyClass("PLUS")}
            onClick={() => pressKey("PLUS")}
            data-testid="dsky-key-PLUS"
            {...explain(
              "key-PLUS",
              () => buildDskyKeyPopup("PLUS", operationMode, highlightedKey === "PLUS"),
              "right"
            )}
          >
            +
          </button>
          <button
            type="button"
            className={keyClass("MINUS")}
            onClick={() => pressKey("MINUS")}
            data-testid="dsky-key-MINUS"
            {...explain(
              "key-MINUS",
              () => buildDskyKeyPopup("MINUS", operationMode, highlightedKey === "MINUS"),
              "right"
            )}
          >
            −
          </button>
          <button
            type="button"
            className={keyClass("0")}
            onClick={() => pressKey("0")}
            data-testid="dsky-key-0"
            {...explain(
              "key-0",
              () => buildDskyKeyPopup("0", operationMode, highlightedKey === "0"),
              "right"
            )}
          >
            0
          </button>
        </div>

        <div className="obs-dsky-keycol">
          <button
            type="button"
            className={keyClass("7")}
            onClick={() => pressKey("7")}
            data-testid="dsky-key-7"
            {...explain(
              "key-7",
              () => buildDskyKeyPopup("7", operationMode, highlightedKey === "7"),
              "right"
            )}
          >
            7
          </button>
          <button
            type="button"
            className={keyClass("4")}
            onClick={() => pressKey("4")}
            data-testid="dsky-key-4"
            {...explain(
              "key-4",
              () => buildDskyKeyPopup("4", operationMode, highlightedKey === "4"),
              "right"
            )}
          >
            4
          </button>
          <button
            type="button"
            className={keyClass("1")}
            onClick={() => pressKey("1")}
            data-testid="dsky-key-1"
            {...explain(
              "key-1",
              () => buildDskyKeyPopup("1", operationMode, highlightedKey === "1"),
              "right"
            )}
          >
            1
          </button>
        </div>

        <div className="obs-dsky-keycol">
          <button
            type="button"
            className={keyClass("8")}
            onClick={() => pressKey("8")}
            data-testid="dsky-key-8"
            {...explain(
              "key-8",
              () => buildDskyKeyPopup("8", operationMode, highlightedKey === "8"),
              "right"
            )}
          >
            8
          </button>
          <button
            type="button"
            className={keyClass("5")}
            onClick={() => pressKey("5")}
            data-testid="dsky-key-5"
            {...explain(
              "key-5",
              () => buildDskyKeyPopup("5", operationMode, highlightedKey === "5"),
              "right"
            )}
          >
            5
          </button>
          <button
            type="button"
            className={keyClass("2")}
            onClick={() => pressKey("2")}
            data-testid="dsky-key-2"
            {...explain(
              "key-2",
              () => buildDskyKeyPopup("2", operationMode, highlightedKey === "2"),
              "right"
            )}
          >
            2
          </button>
        </div>

        <div className="obs-dsky-keycol">
          <button
            type="button"
            className={keyClass("9")}
            onClick={() => pressKey("9")}
            data-testid="dsky-key-9"
            {...explain(
              "key-9",
              () => buildDskyKeyPopup("9", operationMode, highlightedKey === "9"),
              "right"
            )}
          >
            9
          </button>
          <button
            type="button"
            className={keyClass("6")}
            onClick={() => pressKey("6")}
            data-testid="dsky-key-6"
            {...explain(
              "key-6",
              () => buildDskyKeyPopup("6", operationMode, highlightedKey === "6"),
              "right"
            )}
          >
            6
          </button>
          <button
            type="button"
            className={keyClass("3")}
            onClick={() => pressKey("3")}
            data-testid="dsky-key-3"
            {...explain(
              "key-3",
              () => buildDskyKeyPopup("3", operationMode, highlightedKey === "3"),
              "right"
            )}
          >
            3
          </button>
        </div>

        <div className="obs-dsky-keycol">
          <button
            type="button"
            className={keyClass("CLR", "obs-dsky-key--cmd")}
            onClick={() => pressKey("CLR")}
            data-testid="dsky-key-CLR"
            {...explain(
              "key-CLR",
              () => buildDskyKeyPopup("CLR", operationMode, highlightedKey === "CLR"),
              "right"
            )}
          >
            CLR
          </button>
          <button
            type="button"
            className={keyClass("PRO", "obs-dsky-key--cmd")}
            onClick={() => pressKey("PRO")}
            data-testid="dsky-key-PRO"
            {...explain(
              "key-PRO",
              () => buildDskyKeyPopup("PRO", operationMode, highlightedKey === "PRO"),
              "right"
            )}
          >
            PRO
          </button>
          <button
            type="button"
            className={keyClass("KEY_REL", "obs-dsky-key--cmd")}
            onClick={() => pressKey("KEY_REL")}
            data-testid="dsky-key-KEY_REL"
            {...explain(
              "key-KEY_REL",
              () => buildDskyKeyPopup("KEY_REL", operationMode, highlightedKey === "KEY_REL"),
              "right"
            )}
          >
            KEY REL
          </button>
        </div>

        <div className="obs-dsky-keycol obs-dsky-keycol--pair">
          <button
            type="button"
            className={keyClass("ENTR", "obs-dsky-key--entr")}
            onClick={() => pressKey("ENTR")}
            data-testid="dsky-key-ENTR"
            {...explain(
              "key-ENTR",
              () => buildDskyKeyPopup("ENTR", operationMode, highlightedKey === "ENTR"),
              "right"
            )}
          >
            ENTR
          </button>
          <button
            type="button"
            className={keyClass("RSET", "obs-dsky-key--cmd")}
            onClick={() => pressKey("RSET")}
            data-testid="dsky-key-RSET"
            {...explain(
              "key-RSET",
              () => buildDskyKeyPopup("RSET", operationMode, highlightedKey === "RSET"),
              "right"
            )}
          >
            RSET
          </button>
        </div>
      </div>

      {/* Stage-contextual quick-macro strip shown in MANUAL mode only */}
      {!isAuto && (
        <div className="obs-dsky-macros" aria-label="DSKY Quick Macros">
          {stageMacros.map((macro) => (
            <button
              key={macro.id}
              type="button"
              className={`obs-btn obs-btn--xs${macro.tone === "crimson" ? " obs-btn--crimson-outline" : ""}`}
              onClick={() => triggerMacro(macro)}
              data-testid={macro.testId}
              {...explain(
                `macro-${macro.id}`,
                () => ({
                  category: "DSKY",
                  title: macro.popup.title,
                  badge: { label: macro.popup.badgeLabel, tone: macro.popup.badgeTone },
                  what: macro.popup.what,
                  howToRead: macro.popup.howToRead,
                  now: macro.popup.now,
                  means: macro.popup.means,
                  tone: macro.popup.tone,
                }),
                "right"
              )}
            >
              {macro.label}
            </button>
          ))}
        </div>
      )}
    </section>
  );
}
