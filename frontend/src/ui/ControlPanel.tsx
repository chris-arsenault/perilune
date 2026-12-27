import { useCallback, useRef, useState } from "react";
import type {
  ControlMode,
  DapPhasePlaneState,
  DpsState,
  KlumppState,
  PerturbationConfig,
  SimCommand,
} from "../contracts";
import { formatControlMode, formatSigned } from "./format";
import { useExplain } from "./observatoryPopupContext";
import {
  buildAcaStickPopup,
  buildDpsThrottleBarPopup,
  buildDskyMacroPopup,
  buildLpdOffsetPopup,
  buildManualActionPopup,
  buildPerturbationPopup,
  buildRodTargetPopup,
  buildYawAxisPopup,
} from "./popupContentFlightDeck";
import type { OperationMode } from "./TopBar";

export interface ControlPanelProps {
  operationMode: OperationMode;
  controlMode: ControlMode;
  perturbations: PerturbationConfig;
  dap: DapPhasePlaneState | null;
  dps: DpsState | null;
  klumpp: KlumppState | null;
  onCommand: (command: SimCommand) => void;
}

const MANUAL_MODES: readonly ControlMode[] = ["P66_ROD", "PGNS_ATT_HOLD", "MANUAL_DIRECT"];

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

function clampUnit(v: number): number {
  return Math.max(-1, Math.min(1, v));
}

/**
 * Derive live normalized virtual-stick deflection `[-1, +1]` from the AGC's
 * own Digital Autopilot firing & attitude-error telemetry so AUTO mode visibly
 * mirrors what the onboard computer is commanding on the hand controller.
 */
function deriveAutoAxisDeflection(
  firing: -1 | 0 | 1,
  errorDeg: number,
  rateDegPerSec: number
): number {
  const errTerm = clampUnit(errorDeg / 12) * 0.45;
  const rateTerm = clampUnit(-rateDegPerSec / 10) * 0.2;
  const fireTerm = firing * 0.55;
  return clampUnit(fireTerm + errTerm + rateTerm);
}

const STICK_SIZE = 124;
const STICK_C = STICK_SIZE / 2;
const STICK_R = 46;

export function ControlPanel({
  operationMode,
  controlMode,
  perturbations,
  dap,
  dps,
  klumpp,
  onCommand,
}: ControlPanelProps) {
  const isAuto = operationMode === "AUTO";
  const [physicsLabOpen, setPhysicsLabOpen] = useState(false);
  const explain = useExplain();

  // Manual vector stick state (spring-returns to [0, 0] on release)
  const [manualStick, setManualStick] = useState<{ pitch: number; roll: number }>({
    pitch: 0,
    roll: 0,
  });
  const [manualYaw, setManualYaw] = useState(0);
  const stickSvgRef = useRef<SVGSVGElement | null>(null);
  const yawBarRef = useRef<HTMLDivElement | null>(null);
  const stickDraggingRef = useRef(false);
  const yawDraggingRef = useRef(false);

  // Compute displayed deflection: live AGC mirror in AUTO, interactive drag in MANUAL
  const autoPitch = dap
    ? deriveAutoAxisDeflection(
        dap.pitch.current.firing,
        klumpp ? klumpp.attitudeErrorDeg[1] : dap.pitch.current.angleErrorDeg,
        dap.pitch.current.rateErrorDegPerSec
      )
    : 0;
  const autoRoll = dap
    ? deriveAutoAxisDeflection(
        dap.roll.current.firing,
        klumpp ? klumpp.attitudeErrorDeg[0] : dap.roll.current.angleErrorDeg,
        dap.roll.current.rateErrorDegPerSec
      )
    : 0;
  const autoYaw = dap
    ? deriveAutoAxisDeflection(
        dap.yaw.current.firing,
        klumpp ? klumpp.attitudeErrorDeg[2] : dap.yaw.current.angleErrorDeg,
        dap.yaw.current.rateErrorDegPerSec
      )
    : 0;

  const dispPitch = isAuto ? autoPitch : manualStick.pitch;
  const dispRoll = isAuto ? autoRoll : manualStick.roll;
  const dispYaw = isAuto ? autoYaw : manualYaw;

  const throttlePct = Math.max(0, Math.min(100, (dps?.throttleActual ?? 0) * 100));
  const cmdThrottlePct = Math.max(
    0,
    Math.min(100, (klumpp?.commandedThrottle ?? dps?.throttleCmd ?? 0) * 100)
  );
  const offsetE = klumpp ? klumpp.redesignationOffsetEnuM[0] : 0;
  const offsetN = klumpp ? klumpp.redesignationOffsetEnuM[1] : 0;
  const activePerturbCount = PERTURBATION_TOGGLES.reduce(
    (acc, item) => acc + (perturbations[item.key] ? 1 : 0),
    0
  );

  const pushManualStick = useCallback(
    (pitch: number, roll: number, yaw: number) => {
      onCommand({
        type: "SET_MANUAL_INPUT",
        input: {
          pitchRateCmd: pitch,
          rollRateCmd: roll,
          yawRateCmd: yaw,
        },
      });
    },
    [onCommand]
  );

  const updateStickFromPointer = useCallback(
    (clientX: number, clientY: number) => {
      const svg = stickSvgRef.current;
      if (!svg) return;
      const rect = svg.getBoundingClientRect();
      if (rect.width <= 0 || rect.height <= 0) return;
      const nx = ((clientX - rect.left) / rect.width) * 2 - 1;
      const ny = ((clientY - rect.top) / rect.height) * 2 - 1;
      // Clamp to unit circle for natural 2-axis joystick feel
      const mag = Math.hypot(nx, ny);
      const scale = mag > 1 ? 1 / mag : 1;
      const roll = clampUnit(nx * scale);
      const pitch = clampUnit(-ny * scale); // Up on stick = +pitch
      setManualStick({ pitch, roll });
      pushManualStick(pitch, roll, manualYaw);
    },
    [manualYaw, pushManualStick]
  );

  const onStickPointerDown = (e: React.PointerEvent<SVGSVGElement>) => {
    if (isAuto) return;
    e.currentTarget.setPointerCapture?.(e.pointerId);
    stickDraggingRef.current = true;
    updateStickFromPointer(e.clientX, e.clientY);
  };

  const onStickPointerMove = (e: React.PointerEvent<SVGSVGElement>) => {
    if (isAuto || !stickDraggingRef.current) return;
    updateStickFromPointer(e.clientX, e.clientY);
  };

  const releaseStick = () => {
    if (!stickDraggingRef.current) return;
    stickDraggingRef.current = false;
    setManualStick({ pitch: 0, roll: 0 });
    pushManualStick(0, 0, manualYaw);
  };

  const updateYawFromPointer = useCallback(
    (clientX: number) => {
      const bar = yawBarRef.current;
      if (!bar) return;
      const rect = bar.getBoundingClientRect();
      if (rect.width <= 0) return;
      const yaw = clampUnit(((clientX - rect.left) / rect.width) * 2 - 1);
      setManualYaw(yaw);
      pushManualStick(manualStick.pitch, manualStick.roll, yaw);
    },
    [manualStick.pitch, manualStick.roll, pushManualStick]
  );

  const onYawPointerDown = (e: React.PointerEvent<HTMLDivElement>) => {
    if (isAuto) return;
    e.currentTarget.setPointerCapture?.(e.pointerId);
    yawDraggingRef.current = true;
    updateYawFromPointer(e.clientX);
  };

  const onYawPointerMove = (e: React.PointerEvent<HTMLDivElement>) => {
    if (isAuto || !yawDraggingRef.current) return;
    updateYawFromPointer(e.clientX);
  };

  const releaseYaw = () => {
    if (!yawDraggingRef.current) return;
    yawDraggingRef.current = false;
    setManualYaw(0);
    pushManualStick(manualStick.pitch, manualStick.roll, 0);
  };

  const dotX = STICK_C + dispRoll * STICK_R;
  const dotY = STICK_C - dispPitch * STICK_R;
  const activeColor = isAuto ? "#38e8ff" : "#ff9e2c";

  return (
    <section
      className="obs-panel obs-controls"
      aria-label="Hand Controller and Simulation Physics"
      data-testid="control-panel"
    >
      <header className="obs-panel-header">
        <span className="obs-panel-title">
          {isAuto ? "AGC HAND CONTROLLER" : "MANUAL ACA STICK"}
        </span>
        <span
          className={`obs-micro-tag ${isAuto ? "obs-micro-tag--cyan" : "obs-micro-tag--amber"}`}
          data-testid="ctrl-authority-badge"
        >
          {isAuto ? "AUTO MIRROR" : formatControlMode(controlMode)}
        </span>
      </header>

      {/* Primary Vector Analog Control Surface: 2-Axis Attitude Stick + Throttle/ROD Bar */}
      <div className="obs-aca-deck">
        <div className="obs-aca-stick-wrap">
          <svg
            ref={stickSvgRef}
            className={`obs-aca-svg ${isAuto ? "is-auto" : "is-manual"}`}
            viewBox={`0 0 ${STICK_SIZE} ${STICK_SIZE}`}
            role="slider"
            aria-label={
              isAuto
                ? "Live AGC Attitude Command Mirror (Pitch and Roll)"
                : "Manual Attitude Controller Stick (Drag Pitch and Roll)"
            }
            aria-valuetext={`Pitch ${(dispPitch * 100).toFixed(0)}%, Roll ${(dispRoll * 100).toFixed(0)}%`}
            onPointerDown={onStickPointerDown}
            onPointerMove={onStickPointerMove}
            onPointerUp={releaseStick}
            onPointerCancel={releaseStick}
            onLostPointerCapture={releaseStick}
            data-testid="vector-aca-stick"
            {...explain(
              "aca-stick",
              () => buildAcaStickPopup(isAuto, controlMode, dispPitch, dispRoll),
              "right"
            )}
          >
            {/* Outer gimbal ring & deadband reticle */}
            <circle
              cx={STICK_C}
              cy={STICK_C}
              r={STICK_R}
              fill="rgba(5, 8, 14, 0.9)"
              stroke="#243854"
              strokeWidth="1"
            />
            <circle
              cx={STICK_C}
              cy={STICK_C}
              r={STICK_R * 0.5}
              fill="none"
              stroke="#162438"
              strokeWidth="0.75"
              strokeDasharray="2 2"
            />
            <circle
              cx={STICK_C}
              cy={STICK_C}
              r={6}
              fill="none"
              stroke="#2d4363"
              strokeWidth="0.75"
            />
            {/* Crosshairs */}
            <line
              x1={STICK_C - STICK_R - 4}
              y1={STICK_C}
              x2={STICK_C + STICK_R + 4}
              y2={STICK_C}
              stroke="#1d2f49"
              strokeWidth="0.75"
            />
            <line
              x1={STICK_C}
              y1={STICK_C - STICK_R - 4}
              x2={STICK_C}
              y2={STICK_C + STICK_R + 4}
              stroke="#1d2f49"
              strokeWidth="0.75"
            />
            {/* Axis labels */}
            <text x={STICK_C} y={10} textAnchor="middle" className="obs-aca-label">
              +P
            </text>
            <text x={STICK_C} y={STICK_SIZE - 3} textAnchor="middle" className="obs-aca-label">
              −P
            </text>
            <text x={7} y={STICK_C + 3} textAnchor="middle" className="obs-aca-label">
              −R
            </text>
            <text x={STICK_SIZE - 7} y={STICK_C + 3} textAnchor="middle" className="obs-aca-label">
              +R
            </text>
            {/* Live deflection vector & reticle puck */}
            <line
              x1={STICK_C}
              y1={STICK_C}
              x2={dotX}
              y2={dotY}
              stroke={activeColor}
              strokeWidth="1.5"
              strokeOpacity="0.85"
            />
            <circle
              cx={dotX}
              cy={dotY}
              r={isAuto ? 4.5 : 6}
              fill={isAuto ? activeColor : "rgba(255, 158, 44, 0.2)"}
              stroke={activeColor}
              strokeWidth="1.4"
            />
          </svg>
          <div className="obs-aca-readout">
            <span>P {formatSigned(dispPitch, 2)}</span>
            <span>R {formatSigned(dispRoll, 2)}</span>
          </div>
        </div>

        {/* Right Side: Vertical DPS Throttle / ROD Gauge + Yaw Axis Strip */}
        <div className="obs-aca-side">
          <div className="obs-aca-gauge-row">
            <div
              className="obs-vbar-wrap"
              {...explain(
                "dps-vbar",
                () => buildDpsThrottleBarPopup(throttlePct, cmdThrottlePct, dps),
                "right"
              )}
            >
              <span className="obs-subhead">DPS</span>
              <div className="obs-vbar-track">
                <div className="obs-vbar-cmd" style={{ bottom: `${cmdThrottlePct.toFixed(1)}%` }} />
                <div className="obs-vbar-fill" style={{ height: `${throttlePct.toFixed(1)}%` }} />
              </div>
              <span className="obs-mono-val">{throttlePct.toFixed(0)}%</span>
            </div>

            <div className="obs-aca-metrics">
              <div
                className="obs-aca-stat"
                {...explain("yaw-axis", () => buildYawAxisPopup(isAuto, dispYaw), "right")}
              >
                <span className="obs-subhead">YAW</span>
                <div
                  ref={yawBarRef}
                  className={`obs-yaw-bar ${isAuto ? "is-auto" : "is-manual"}`}
                  onPointerDown={onYawPointerDown}
                  onPointerMove={onYawPointerMove}
                  onPointerUp={releaseYaw}
                  onPointerCancel={releaseYaw}
                  onLostPointerCapture={releaseYaw}
                  role="slider"
                  aria-label="Yaw Command Axis"
                  aria-valuenow={Number(dispYaw.toFixed(2))}
                  aria-valuemin={-1}
                  aria-valuemax={1}
                  data-testid="vector-yaw-bar"
                >
                  <div className="obs-yaw-center" />
                  <div
                    className="obs-yaw-thumb"
                    style={{
                      left: `${((dispYaw + 1) * 50).toFixed(1)}%`,
                      background: activeColor,
                    }}
                  />
                </div>
              </div>

              <div
                className="obs-aca-stat"
                {...explain("rod-tgt", () => buildRodTargetPopup(klumpp), "right")}
              >
                <span className="obs-subhead">ROD TGT</span>
                <span className="obs-mono-val">
                  {klumpp ? `${klumpp.targetVelEnuMps[2].toFixed(1)} m/s` : "--"}
                </span>
              </div>

              <div
                className="obs-aca-stat"
                {...explain("lpd-delta", () => buildLpdOffsetPopup(offsetE, offsetN), "right")}
              >
                <span className="obs-subhead">LPD Δ</span>
                <span className="obs-mono-dim">
                  {formatSigned(offsetE, 0)}E / {formatSigned(offsetN, 0)}N
                </span>
              </div>

              {isAuto ? (
                <div className="obs-auto-note">
                  AGC steering via DAP &amp; Klumpp. Switch to <strong>MANUAL</strong> to grab
                  stick.
                </div>
              ) : (
                <div className="obs-manual-rod">
                  <button
                    type="button"
                    className="obs-btn obs-btn--xxs"
                    onClick={() => onCommand({ type: "ROD_CLICK", deltaClicks: -1 })}
                    data-testid="btn-rod-minus"
                    {...explain(
                      "rod-minus",
                      () => buildManualActionPopup("ROD_MINUS", controlMode),
                      "right"
                    )}
                  >
                    ROD −1
                  </button>
                  <button
                    type="button"
                    className="obs-btn obs-btn--xxs"
                    onClick={() => onCommand({ type: "ROD_CLICK", deltaClicks: 1 })}
                    data-testid="btn-rod-plus"
                    {...explain(
                      "rod-plus",
                      () => buildManualActionPopup("ROD_PLUS", controlMode),
                      "right"
                    )}
                  >
                    ROD +1
                  </button>
                </div>
              )}
            </div>
          </div>
        </div>
      </div>

      {/* Manual Pilot Sub-Controls (only visible in MANUAL mode) */}
      {!isAuto && (
        <div className="obs-manual-strip" data-testid="manual-controls-strip">
          <div className="obs-seg" role="group" aria-label="Manual Authority Mode">
            {MANUAL_MODES.map((mode) => (
              <button
                key={mode}
                type="button"
                className={`obs-btn obs-btn--xxs obs-btn--seg ${controlMode === mode ? "is-active" : ""}`}
                onClick={() => onCommand({ type: "SET_CONTROL_MODE", mode })}
                aria-pressed={controlMode === mode}
                data-testid={`ctrl-mode-${mode}`}
                {...explain(
                  `ctrl-mode-${mode}`,
                  () => buildManualActionPopup(mode, controlMode),
                  "right"
                )}
              >
                {formatControlMode(mode)}
              </button>
            ))}
          </div>
          <div className="obs-manual-actions">
            <button
              type="button"
              className="obs-btn obs-btn--xxs obs-btn--amber"
              onClick={() => onCommand({ type: "ENGAGE_P66" })}
              data-testid="btn-engage-p66"
              {...explain(
                "btn-p66",
                () => buildManualActionPopup("ENGAGE_P66", controlMode),
                "right"
              )}
            >
              P66
            </button>
            <button
              type="button"
              className="obs-btn obs-btn--xxs obs-btn--crimson"
              onClick={() => onCommand({ type: "ENGINE_STOP" })}
              data-testid="btn-engine-stop"
              {...explain(
                "btn-eng-stop",
                () => buildManualActionPopup("ENGINE_STOP", controlMode),
                "right"
              )}
            >
              ENG STOP
            </button>
          </div>
        </div>
      )}

      {/* Collapsible Physics Perturbation Lab */}
      <div className="obs-perturb-block">
        <button
          type="button"
          className="obs-drawer-toggle"
          onClick={() => setPhysicsLabOpen((prev) => !prev)}
          aria-expanded={physicsLabOpen}
          data-testid="btn-toggle-physics-lab"
          {...explain(
            "physics-lab-toggle",
            () => ({
              category: "PHYSICS LAB",
              title: "REALISM & PERTURBATION LAB",
              badge: {
                label: `${activePerturbCount}/${PERTURBATION_TOGGLES.length} ON`,
                tone: "cyan",
              },
              what: "Expandable drawer to toggle individual Apollo 11 physical perturbations (J2 gravity, Coriolis, slosh, CG shift, radar noise, RR 1202 alarm, boulders) live.",
              howToRead:
                "Toggle any effect off to isolate how it impacts Eagle's trajectory and the AGC's control loops.",
              now: physicsLabOpen
                ? `OPEN (${activePerturbCount}/${PERTURBATION_TOGGLES.length} active)`
                : `COLLAPSED (${activePerturbCount}/${PERTURBATION_TOGGLES.length} active)`,
              means: physicsLabOpen
                ? "Click any chip below to enable or bypass its physical perturbation in real time."
                : "Click to expand the 7 physical perturbation switches and 1202 fault injector.",
              tone: "cyan",
            }),
            "right"
          )}
        >
          <span className="obs-subhead">
            PHYSICS LAB ({activePerturbCount}/{PERTURBATION_TOGGLES.length})
          </span>
          <span className="obs-mono-dim">{physicsLabOpen ? "▾ HIDE" : "▸ EXPAND"}</span>
        </button>

        {physicsLabOpen && (
          <div className="obs-perturb-drawer">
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
                    aria-pressed={active}
                    data-testid={`perturb-${item.key}`}
                    {...explain(
                      `perturb-${item.key}`,
                      () => buildPerturbationPopup(item.key, active),
                      "right"
                    )}
                  >
                    <span className="obs-toggle-dot" aria-hidden="true" />
                    <span>{item.label}</span>
                  </button>
                );
              })}
              <button
                type="button"
                className="obs-toggle-chip obs-toggle-chip--fault"
                onClick={() => onCommand({ type: "INJECT_ALARM", code: 0o1202 })}
                data-testid="lab-inject-1202"
                {...explain("lab-1202", () => buildDskyMacroPopup("INJECT_1202"), "right")}
              >
                <span className="obs-toggle-dot" aria-hidden="true" />
                <span>TEST 1202</span>
              </button>
            </div>
          </div>
        )}
      </div>
    </section>
  );
}
