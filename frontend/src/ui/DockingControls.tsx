import { useEffect, useRef, useState } from "react";
import type {
  ControlMode,
  CrewSwitchId,
  DskyKey,
  SimCommand,
  TranslationInput,
} from "../contracts";
import { useExplain } from "./observatoryPopupContext";
import { useKeySequence } from "./useKeySequence";

const CENTRED: TranslationInput = [0, 0, 0];

const PUSHES: readonly { label: string; name: string; push: TranslationInput }[] = [
  { label: "FWD", name: "forward", push: [0, 0, 1] },
  { label: "AFT", name: "aft", push: [0, 0, -1] },
  { label: "X+", name: "along +X", push: [1, 0, 0] },
  { label: "X−", name: "along −X", push: [-1, 0, 0] },
  { label: "Y+", name: "along +Y", push: [0, 1, 0] },
  { label: "Y−", name: "along −Y", push: [0, -1, 0] },
];

const SWITCHES: readonly { id: CrewSwitchId; label: string; what: string }[] = [
  {
    id: "CSM_LV_SEP",
    label: "CSM/LV SEP",
    what: "Opens the adapter panels and lets Columbia go from the S-IVB.",
  },
  {
    id: "SIVB_LM_SEP",
    label: "SIVB/LM SEP",
    what: "Once docked, lets Eagle go from the S-IVB. Springs push the two apart.",
  },
];

const SELECT_P20: readonly DskyKey[] = ["VERB", "3", "7", "ENTR", "2", "0", "ENTR"];

interface DockingControlsProps {
  /** Program on Columbia's DSKY. */
  program: string;
  controlMode: ControlMode;
  onCommand: (command: SimCommand) => void;
}

/** What the hand controllers do now. */
function controllerNote(inP20: boolean, direct: boolean): string {
  if (!inP20) {
    return `P20 is not running, so FWD, AFT, X and Y do nothing${direct ? "" : ", and neither does the stick"}. Select it to fly by hand.`;
  }
  return direct
    ? "The stick fires the jets directly: the ship keeps turning until you stop it. ATT HOLD is easier."
    : "The stick sets how fast the ship turns. Let go and it holds that attitude.";
}

/** Columbia's translation controller and separation switches, for a person flying by hand. */
export function DockingControls({ program, controlMode, onCommand }: DockingControlsProps) {
  const explain = useExplain();
  const typeKeys = useKeySequence(onCommand);
  const inP20 = program === "20";
  const [held, setHeld] = useState<TranslationInput>(CENTRED);
  const heldRef = useRef(held);
  const sendRef = useRef(onCommand);
  sendRef.current = onCommand;

  const hold = (push: TranslationInput) => {
    if (push === heldRef.current) return;
    heldRef.current = push;
    setHeld(push);
    sendRef.current({ type: "SET_TRANSLATION", translation: push });
  };

  // Closing the panel must not leave the controller pushed
  useEffect(
    () => () => {
      if (heldRef.current !== CENTRED) {
        sendRef.current({ type: "SET_TRANSLATION", translation: CENTRED });
      }
    },
    []
  );

  return (
    <div className="obs-manual-strip obs-manual-strip--docking" data-testid="docking-controls">
      <div className="obs-auto-note" data-testid="docking-note">
        {controllerNote(inP20, controlMode === "MANUAL_DIRECT")}
      </div>
      {!inP20 && (
        <button
          type="button"
          className="obs-btn obs-btn--xxs obs-btn--amber"
          onClick={() => typeKeys(SELECT_P20)}
          data-testid="btn-select-p20"
        >
          SELECT P20 (V37E 20E)
        </button>
      )}
      <div className="obs-manual-actions" role="group" aria-label="Translation Controller">
        {PUSHES.map(({ label, name, push }) => (
          <button
            key={label}
            type="button"
            className={`obs-btn obs-btn--xxs ${held === push ? "is-active" : ""}`}
            aria-label={`Translate ${name} while held`}
            data-hold-control="true"
            data-testid={`translate-${label}`}
            onPointerDown={() => hold(push)}
            onPointerUp={() => hold(CENTRED)}
            onPointerCancel={() => hold(CENTRED)}
            onPointerLeave={() => hold(CENTRED)}
            onKeyDown={(e) => {
              if (e.key === "Enter") hold(push);
            }}
            onKeyUp={() => hold(CENTRED)}
            onBlur={() => hold(CENTRED)}
            onContextMenu={(e) => e.preventDefault()}
          >
            {label}
          </button>
        ))}
      </div>
      <div className="obs-manual-actions">
        {SWITCHES.map(({ id, label, what }) => (
          <button
            key={id}
            type="button"
            className="obs-btn obs-btn--xxs obs-btn--amber"
            onClick={() => onCommand({ type: "OPERATE_SWITCH", switch: id })}
            data-testid={`switch-${id}`}
            {...explain(
              `switch-${id}`,
              () => ({
                category: "CONTROL",
                title: label,
                what,
                howToRead: "Click once to throw the switch.",
                now: "READY",
                means: "Columbia's computer does not throw this switch. The crew does.",
                tone: "amber",
              }),
              "right"
            )}
          >
            {label}
          </button>
        ))}
      </div>
    </div>
  );
}
