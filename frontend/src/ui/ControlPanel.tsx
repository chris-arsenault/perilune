import type { ControlMode, PerturbationConfig, SimCommand } from "../contracts";
import { formatControlMode, formatSigned } from "./format";

export interface ControlPanelProps {
  controlMode: ControlMode;
  perturbations: PerturbationConfig;
  redesignationOffsetEnuM: readonly [number, number] | null;
  onCommand: (command: SimCommand) => void;
}

const CONTROL_MODES: readonly ControlMode[] = [
  "PGNS_AUTO",
  "P66_ROD",
  "PGNS_ATT_HOLD",
  "MANUAL_DIRECT",
];

const PERTURBATION_TOGGLES: readonly {
  key: keyof PerturbationConfig;
  label: string;
  title: string;
}[] = [
  { key: "j2Gravity", label: "J2 Gravity", title: "Lunar J2 oblateness harmonic gravity" },
  {
    key: "coriolisAndCentrifugal",
    label: "Coriolis",
    title: "Rotating-Moon Coriolis & centrifugal terms",
  },
  { key: "sloshDamping", label: "Prop Slosh", title: "DPS propellant slosh disturbance torque" },
  {
    key: "cgShiftWithBurn",
    label: "CG Shift",
    title: "Dynamic CG & inertia tensor shift with burn",
  },
  {
    key: "radarNoise",
    label: "Radar Noise",
    title: "Landing Radar range/Doppler noise & off-angle dropout",
  },
  {
    key: "rrSlewAlarm1202",
    label: "RR SLEW 1202",
    title: "Authentic Rendezvous Radar SLEW cycle-stealing (1202/1201)",
  },
  {
    key: "boulderFieldAtLanding",
    label: "Boulder Field",
    title: "West Crater & Tranquility Base boulder hazard",
  },
];

export function ControlPanel({
  controlMode,
  perturbations,
  redesignationOffsetEnuM,
  onCommand,
}: ControlPanelProps) {
  const offsetE = redesignationOffsetEnuM ? redesignationOffsetEnuM[0] : 0;
  const offsetN = redesignationOffsetEnuM ? redesignationOffsetEnuM[1] : 0;

  return (
    <section className="obs-panel obs-controls" aria-label="Flight Control and Perturbations">
      <header className="obs-panel-header">
        <span className="obs-panel-title">FLIGHT CONTROL</span>
        <span className="obs-micro-tag obs-micro-tag--cyan">{formatControlMode(controlMode)}</span>
      </header>

      {/* Control Mode Segmented Bar */}
      <div className="obs-ctrl-modes" role="group" aria-label="Flight Control Authority Mode">
        {CONTROL_MODES.map((mode) => (
          <button
            key={mode}
            type="button"
            className={`obs-btn obs-btn--xs ${controlMode === mode ? "is-active" : ""}`}
            onClick={() => onCommand({ type: "SET_CONTROL_MODE", mode })}
            aria-pressed={controlMode === mode}
            data-testid={`ctrl-mode-${mode}`}
          >
            {formatControlMode(mode)}
          </button>
        ))}
      </div>

      {/* Primary Flight Actions: P66, ROD, ENG STOP */}
      <div className="obs-ctrl-actions">
        <button
          type="button"
          className="obs-btn obs-btn--xs obs-btn--amber"
          onClick={() => onCommand({ type: "ENGAGE_P66" })}
          data-testid="btn-engage-p66"
        >
          ENGAGE P66
        </button>
        <div className="obs-seg" role="group" aria-label="P66 Rate of Descent Switch">
          <button
            type="button"
            className="obs-btn obs-btn--xs obs-btn--seg"
            onClick={() => onCommand({ type: "ROD_CLICK", deltaClicks: -1 })}
            title="Increase Descent Rate (-1 ft/s)"
            data-testid="btn-rod-minus"
          >
            ROD −1
          </button>
          <button
            type="button"
            className="obs-btn obs-btn--xs obs-btn--seg"
            onClick={() => onCommand({ type: "ROD_CLICK", deltaClicks: 1 })}
            title="Decrease Descent Rate (+1 ft/s)"
            data-testid="btn-rod-plus"
          >
            ROD +1
          </button>
        </div>
        <button
          type="button"
          className="obs-btn obs-btn--xs obs-btn--crimson"
          onClick={() => onCommand({ type: "ENGINE_STOP" })}
          data-testid="btn-engine-stop"
        >
          ENG STOP
        </button>
      </div>

      {/* P64 LPD Redesignation Pad */}
      <div className="obs-lpd-row">
        <div className="obs-lpd-info">
          <span className="obs-subhead">LPD REDESIGNATE</span>
          <span className="obs-mono-dim">
            ΔE {formatSigned(offsetE, 0)}m · ΔN {formatSigned(offsetN, 0)}m
          </span>
        </div>
        <div className="obs-lpd-pad" role="group" aria-label="LPD Target Redesignation">
          <button
            type="button"
            className="obs-btn obs-btn--icon"
            onClick={() =>
              onCommand({ type: "REDESIGNATE_LPD", downrangeClicks: 1, crossrangeClicks: 0 })
            }
            title="Redesignate Downrange +1 (Overshoot)"
            aria-label="Redesignate Downrange Forward"
          >
            ▲
          </button>
          <button
            type="button"
            className="obs-btn obs-btn--icon"
            onClick={() =>
              onCommand({ type: "REDESIGNATE_LPD", downrangeClicks: -1, crossrangeClicks: 0 })
            }
            title="Redesignate Downrange -1 (Short)"
            aria-label="Redesignate Downrange Back"
          >
            ▼
          </button>
          <button
            type="button"
            className="obs-btn obs-btn--icon"
            onClick={() =>
              onCommand({ type: "REDESIGNATE_LPD", downrangeClicks: 0, crossrangeClicks: -1 })
            }
            title="Redesignate Crossrange Left (-1)"
            aria-label="Redesignate Crossrange Left"
          >
            ◀
          </button>
          <button
            type="button"
            className="obs-btn obs-btn--icon"
            onClick={() =>
              onCommand({ type: "REDESIGNATE_LPD", downrangeClicks: 0, crossrangeClicks: 1 })
            }
            title="Redesignate Crossrange Right (+1)"
            aria-label="Redesignate Crossrange Right"
          >
            ▶
          </button>
        </div>
      </div>

      {/* Keyboard Flight Hint */}
      <div className="obs-keyhint">
        <span>W/S/A/D/Q/E</span> ATT · <span>SPACE</span> PLAY · <span>.</span> 1-AGC CYC
      </div>

      {/* 7 Real-World Perturbations */}
      <div className="obs-perturb-block">
        <div className="obs-subhead">PERTURBATIONS</div>
        <div className="obs-perturb-grid">
          {PERTURBATION_TOGGLES.map((item) => {
            const active = perturbations[item.key];
            return (
              <button
                key={item.key}
                type="button"
                className={`obs-toggle-chip ${active ? "is-on" : ""} ${
                  item.key === "rrSlewAlarm1202" && active ? "is-warn" : ""
                }`}
                onClick={() =>
                  onCommand({
                    type: "SET_PERTURBATIONS",
                    perturbations: { [item.key]: !active },
                  })
                }
                title={item.title}
                aria-pressed={active}
                data-testid={`perturb-${item.key}`}
              >
                <span className="obs-toggle-dot" aria-hidden="true" />
                <span>{item.label}</span>
              </button>
            );
          })}
        </div>
      </div>
    </section>
  );
}
