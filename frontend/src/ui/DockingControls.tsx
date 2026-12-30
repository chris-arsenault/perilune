import { useEffect, useRef, useState } from "react";
import type {
  ControlMode,
  CrewSwitchId,
  DskyKey,
  MissionStageId,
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

const SWITCHES: Partial<
  Record<MissionStageId, readonly { id: CrewSwitchId; label: string; what: string }[]>
> = {
  CISLUNAR_LOI: [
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
  ],
  LUNAR_ASCENT_RENDEZVOUS: [
    {
      id: "LM_ABORT_STAGE_SEP",
      label: "ABORT STAGE",
      what: "Cuts the bolts that hold the ascent stage to the descent stage. The ascent engine cannot light before that.",
    },
    {
      id: "LM_ENGINE_ARM_ASCENT",
      label: "ENG ARM ASC",
      what: "Lets the computer's engine-on signal reach the ascent engine's valves.",
    },
    {
      id: "LM_RENDEZVOUS_RADAR",
      label: "RR POWER",
      what: "Switches the rendezvous radar on or off. Without it, P20 cannot correct its navigation.",
    },
  ],
};

const SELECT_P20: readonly DskyKey[] = ["VERB", "3", "7", "ENTR", "2", "0", "ENTR"];

interface DockingControlsProps {
  stageId: MissionStageId;
  /** Program on Columbia's DSKY, while it is Columbia that docks. */
  program?: string;
  controlMode: ControlMode;
  onCommand: (command: SimCommand) => void;
}

/** What the hand controllers do now. */
function controllerNote(inP20: boolean, direct: boolean): string {
  if (!inP20) {
    return "P20 is not running, so FWD, AFT, X and Y do nothing. Select it to dock by hand.";
  }
  return direct
    ? "The stick fires the jets directly: the ship keeps turning until you stop it. ATT HOLD is easier."
    : "The stick sets how fast the ship turns. Let go and it holds that attitude.";
}

/** The ship's translation controller and separation switches, for a person flying by hand. */
export function DockingControls({
  stageId,
  program,
  controlMode,
  onCommand,
}: DockingControlsProps) {
  const explain = useExplain();
  const typeKeys = useKeySequence(onCommand);
  const inP20 = program === undefined || program === "20";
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
      {program !== undefined && (
        <div className="obs-auto-note" data-testid="docking-note">
          {controllerNote(inP20, controlMode === "MANUAL_DIRECT")}
        </div>
      )}
      {!inP20 && (
        <button
          type="button"
          className="obs-btn obs-btn--xxs obs-btn--amber"
          onClick={() => typeKeys(SELECT_P20)}
          data-testid="btn-select-p20"
          {...explain(
            "select-p20",
            () => ({
              category: "DSKY",
              title: "SELECT P20 (V37E 20E)",
              badge: { label: "P20", tone: "amber" },
              what: "Types the 7-key DSKY sequence V-3-7-E-2-0-E to select Program 20 on Columbia's CMC.",
              howToRead:
                "During TD&E, CMC P20 translates your hand-controller rotation and translation inputs into SM RCS jet firings.",
              now: program ? `CURRENT PROG: P${program}` : "P20 NOT ACTIVE",
              means:
                "Click to select P20 so the 6-way translation buttons and hand controller work.",
              tone: "amber",
            }),
            "right"
          )}
        >
          SELECT P20 (V37E 20E)
        </button>
      )}
      <div className="obs-manual-actions" role="group" aria-label="Translation Controller">
        {PUSHES.map(({ label, name, push }) => {
          const explainProps = explain(
            `translate-${label}`,
            () => ({
              category: "CONTROL",
              title: `TRANSLATE ${label} (RCS)`,
              badge: {
                label: held === push ? "FIRING" : inP20 ? "READY" : "NEEDS P20",
                tone: held === push ? "amber" : inP20 ? "cyan" : "muted",
              },
              what: `Fires the RCS translation jets ${name} along the spacecraft's body axes while held.`,
              howToRead:
                program !== undefined && !inP20
                  ? "Select P20 (V37E 20E) first so Columbia's CMC routes hand-controller inputs to the SM RCS."
                  : "Press and hold to nudge velocity; release to stop thrusting.",
              now:
                held === push ? `FIRING ${label}` : inP20 ? "CENTERED" : "INACTIVE (P20 REQUIRED)",
              means:
                held === push
                  ? `RCS jets are actively translating the spacecraft ${name}.`
                  : inP20
                    ? `Hold to translate ${name} during docking or stationkeeping.`
                    : "P20 is not running — select P20 before translating.",
              tone: held === push ? "amber" : inP20 ? "cyan" : "muted",
            }),
            "right"
          );
          return (
            <button
              key={label}
              type="button"
              className={`obs-btn obs-btn--xxs ${held === push ? "is-active" : ""}`}
              aria-label={`Translate ${name} while held`}
              data-hold-control="true"
              data-testid={`translate-${label}`}
              {...explainProps}
              onPointerDown={() => hold(push)}
              onPointerUp={() => hold(CENTRED)}
              onPointerCancel={() => hold(CENTRED)}
              onPointerLeave={() => hold(CENTRED)}
              onKeyDown={(e) => {
                if (e.key === "Enter") hold(push);
              }}
              onKeyUp={() => hold(CENTRED)}
              onBlur={() => {
                hold(CENTRED);
                explainProps.onBlur();
              }}
              onContextMenu={(e) => e.preventDefault()}
            >
              {label}
            </button>
          );
        })}
      </div>
      <div className="obs-manual-actions">
        {(SWITCHES[stageId] ?? []).map(({ id, label, what }) => (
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
                means: "The computer does not throw this switch. The crew does.",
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
