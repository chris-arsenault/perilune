import { useEffect, useRef, useState } from "react";
import type { CrewSwitchId, MissionStageId, SimCommand, TranslationInput } from "../contracts";
import { useExplain } from "./observatoryPopupContext";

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

/** The ship's translation controller and separation switches, for a person flying by hand. */
export function DockingControls({
  stageId,
  onCommand,
}: {
  stageId: MissionStageId;
  onCommand: (command: SimCommand) => void;
}) {
  const explain = useExplain();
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
    <div className="obs-manual-strip" data-testid="docking-controls">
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
          >
            {label}
          </button>
        ))}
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
                howToRead: "Click to throw the switch.",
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
