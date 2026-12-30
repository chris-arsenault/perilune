import { useCallback, useEffect, useRef, useState } from "react";
import type {
  ControlMode,
  DpsState,
  KlumppState,
  MissionStageId,
  OperationMode,
  PerturbationConfig,
  SimCommand,
  StickDeflection,
} from "../contracts";
import { DockingControls } from "./DockingControls";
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
import { getStageUiMeta } from "./stageRegistry";

export interface ControlPanelProps {
  operationMode: OperationMode;
  controlMode: ControlMode;
  perturbations: PerturbationConfig;
  stick: StickDeflection | null;
  dps: DpsState | null;
  klumpp: KlumppState | null;
  stageId?: MissionStageId;
  smJettisoned?: boolean;
  /** Eagle's ENGINE STOP is in: the button lets it out again. */
  engineStopLatched?: boolean;
  /** Program on Columbia's DSKY while there is docking to do. Undefined hides its controls. */
  dockingProgram?: string;
  onCommand: (command: SimCommand) => void;
}

const PERTURBATION_TOGGLES: readonly {
  key: keyof PerturbationConfig;
  label: string;
}[] = [
  { key: "j2Gravity", label: "J2 Gravity" },
  { key: "coriolisAndCentrifugal", label: "Coriolis" },
  { key: "sloshDamping", label: "Prop Slosh" },
  { key: "cgShiftWithBurn", label: "CG Shift" },
  { key: "radarNoise", label: "Radar Noise" },
  { key: "rrSlewAlarm1202", label: "RR SLEW 1202" },
  { key: "boulderFieldAtLanding", label: "Boulder Field" },
];

function clampUnit(v: number): number {
  return Math.max(-1, Math.min(1, v));
}

const STICK_SIZE = 124;
const STICK_C = STICK_SIZE / 2;
const STICK_R = 46;

export function ControlPanel({
  operationMode,
  controlMode,
  perturbations,
  stick,
  dps,
  klumpp,
  stageId = "POWERED_DESCENT",
  smJettisoned = false,
  engineStopLatched = false,
  dockingProgram,
  onCommand,
}: ControlPanelProps) {
  const isAuto = operationMode === "AUTO";
  const stageMeta = getStageUiMeta(stageId);
  const { capabilities, popupCopy } = stageMeta;
  const visiblePerturbations = PERTURBATION_TOGGLES.filter((item) =>
    capabilities.availablePerturbations.includes(item.key)
  );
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

  // The snapshot carries the real deflection; the local one keeps a drag responsive
  const dragging = manualStick.pitch !== 0 || manualStick.roll !== 0 || manualYaw !== 0;
  const shown =
    !isAuto && dragging
      ? { pitch: manualStick.pitch, roll: manualStick.roll, yaw: manualYaw }
      : (stick ?? { pitch: 0, roll: 0, yaw: 0 });
  const dispPitch = shown.pitch;
  const dispRoll = shown.roll;
  const dispYaw = shown.yaw;

  const throttlePct = Math.max(0, Math.min(100, (dps?.throttleActual ?? 0) * 100));
  const cmdThrottlePct = Math.max(
    0,
    Math.min(100, (klumpp?.commandedThrottle ?? dps?.throttleCmd ?? 0) * 100)
  );
  const offsetE = klumpp ? klumpp.redesignationOffsetEnuM[0] : 0;
  const offsetN = klumpp ? klumpp.redesignationOffsetEnuM[1] : 0;
  const activePerturbCount = visiblePerturbations.reduce(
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

  // Closing the panel mid-drag must not leave the controller deflected
  const pushRef = useRef(pushManualStick);
  pushRef.current = pushManualStick;
  useEffect(
    () => () => {
      if (stickDraggingRef.current || yawDraggingRef.current) {
        pushRef.current(0, 0, 0);
      }
    },
    []
  );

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
        <span className="obs-panel-title perilune-heading">
          {isAuto ? "HAND CONTROLLER" : "ACA STICK"}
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
            data-hold-control={isAuto ? undefined : "true"}
            data-testid="vector-aca-stick"
            {...explain(
              "aca-stick",
              () => buildAcaStickPopup(isAuto, controlMode, dispPitch, dispRoll, stageId),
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

        {/* Right Side: Capability-Gated DPS Throttle / ROD Gauge + Yaw Axis Strip */}
        <div className="obs-aca-side">
          <div
            className={`obs-aca-gauge-row${capabilities.hasDpsThrottle ? "" : " is-single-col"}`}
          >
            {capabilities.hasDpsThrottle && (
              <div
                className="obs-vbar-wrap"
                data-testid="ctrl-dps-throttle"
                {...explain(
                  "dps-vbar",
                  () => buildDpsThrottleBarPopup(throttlePct, cmdThrottlePct, dps),
                  "right"
                )}
              >
                <span className="obs-subhead">DPS</span>
                <div className="obs-vbar-track">
                  <div
                    className="obs-vbar-cmd"
                    style={{ bottom: `${cmdThrottlePct.toFixed(1)}%` }}
                  />
                  <div className="obs-vbar-fill" style={{ height: `${throttlePct.toFixed(1)}%` }} />
                </div>
                <span className="obs-mono-val">{throttlePct.toFixed(0)}%</span>
              </div>
            )}

            <div className="obs-aca-metrics">
              <div
                className="obs-aca-stat"
                data-testid="ctrl-yaw-axis"
                {...explain("yaw-axis", () => buildYawAxisPopup(isAuto, dispYaw, stageId), "right")}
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
                  data-hold-control={isAuto ? undefined : "true"}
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

              {capabilities.hasRod && (
                <div
                  className="obs-aca-stat"
                  data-testid="ctrl-rod-tgt"
                  {...explain("rod-tgt", () => buildRodTargetPopup(klumpp), "right")}
                >
                  <span className="obs-subhead">ROD TGT</span>
                  <span className="obs-mono-val">
                    {klumpp ? `${klumpp.targetVelEnuMps[2].toFixed(1)} m/s` : "--"}
                  </span>
                </div>
              )}

              {capabilities.hasLpd && (
                <div
                  className="obs-aca-stat"
                  data-testid="ctrl-lpd-delta"
                  {...explain("lpd-delta", () => buildLpdOffsetPopup(offsetE, offsetN), "right")}
                >
                  <span className="obs-subhead">LPD Δ</span>
                  <span className="obs-mono-dim">
                    {formatSigned(offsetE, 0)}E / {formatSigned(offsetN, 0)}N
                  </span>
                </div>
              )}

              {isAuto ? (
                <div className="obs-auto-note">{popupCopy.controlAutoNote}</div>
              ) : (
                capabilities.hasRod && (
                  <div className="obs-manual-rod">
                    <button
                      type="button"
                      className="obs-btn obs-btn--xxs"
                      onClick={() => onCommand({ type: "ROD_CLICK", deltaClicks: -1 })}
                      data-testid="btn-rod-minus"
                      {...explain(
                        "rod-minus",
                        () => buildManualActionPopup("ROD_MINUS", controlMode, stageId),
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
                        () => buildManualActionPopup("ROD_PLUS", controlMode, stageId),
                        "right"
                      )}
                    >
                      ROD +1
                    </button>
                  </div>
                )
              )}
            </div>
          </div>
        </div>
      </div>

      {/* Manual Pilot Sub-Controls (only visible in MANUAL mode) */}
      {!isAuto && (
        <div className="obs-manual-strip" data-testid="manual-controls-strip">
          <div className="obs-seg" role="group" aria-label="Manual Authority Mode">
            {capabilities.manualControlModes.map((mode) => (
              <button
                key={mode}
                type="button"
                className={`obs-btn obs-btn--xxs obs-btn--seg ${controlMode === mode ? "is-active" : ""}`}
                onClick={() => onCommand({ type: "SET_CONTROL_MODE", mode })}
                aria-pressed={controlMode === mode}
                data-testid={`ctrl-mode-${mode}`}
                {...explain(
                  `ctrl-mode-${mode}`,
                  () => buildManualActionPopup(mode, controlMode, stageId),
                  "right"
                )}
              >
                {formatControlMode(mode)}
              </button>
            ))}
          </div>
          <div className="obs-manual-actions">
            {capabilities.hasRod && (
              <button
                type="button"
                className="obs-btn obs-btn--xxs obs-btn--amber"
                onClick={() => onCommand({ type: "ENGAGE_P66" })}
                data-testid="btn-engage-p66"
                {...explain(
                  "btn-p66",
                  () => buildManualActionPopup("ENGAGE_P66", controlMode, stageId),
                  "right"
                )}
              >
                P66
              </button>
            )}
            {stageId === "TEI_REENTRY_SPLASHDOWN" && !smJettisoned && (
              <button
                type="button"
                className="obs-btn obs-btn--xxs obs-btn--crimson"
                onClick={() => onCommand({ type: "SEPARATE_SM" })}
                data-testid="btn-separate-sm"
                {...explain(
                  "btn-separate-sm",
                  () => buildManualActionPopup("SEPARATE_SM", controlMode, stageId),
                  "right"
                )}
              >
                CM/SM SEP
              </button>
            )}
            <button
              type="button"
              className={`obs-btn obs-btn--xxs ${smJettisoned ? "obs-btn--disabled" : "obs-btn--crimson"} ${engineStopLatched ? "is-active" : ""}`}
              aria-disabled={smJettisoned || undefined}
              aria-pressed={engineStopLatched}
              onClick={() => {
                if (!smJettisoned) {
                  onCommand(
                    engineStopLatched
                      ? { type: "ENGINE_STOP", pressed: false }
                      : { type: "ENGINE_STOP" }
                  );
                }
              }}
              data-testid="btn-engine-stop"
              {...explain(
                "btn-eng-stop",
                () =>
                  buildManualActionPopup(
                    engineStopLatched ? "RELEASE_STOP" : "ENGINE_STOP",
                    controlMode,
                    stageId,
                    smJettisoned
                  ),
                "right"
              )}
            >
              {smJettisoned ? "NO MAIN ENG" : engineStopLatched ? "RELEASE STOP" : "ENG STOP"}
            </button>
          </div>
        </div>
      )}

      {!isAuto && stageId === "LUNAR_ASCENT_RENDEZVOUS" && (
        <DockingControls stageId={stageId} controlMode={controlMode} onCommand={onCommand} />
      )}

      {!isAuto && stageId === "CISLUNAR_LOI" && dockingProgram !== undefined && (
        <DockingControls
          stageId={stageId}
          program={dockingProgram}
          controlMode={controlMode}
          onCommand={onCommand}
        />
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
                label: `${activePerturbCount}/${visiblePerturbations.length} ON`,
                tone: "cyan",
              },
              what: `Expandable drawer to toggle physical perturbations active for ${stageMeta.vehicleFullName} live.`,
              howToRead: `Toggle any effect off to isolate how it impacts ${stageMeta.vehicleFullName}'s trajectory and guidance control loops.`,
              now: physicsLabOpen
                ? `OPEN (${activePerturbCount}/${visiblePerturbations.length} active)`
                : `COLLAPSED (${activePerturbCount}/${visiblePerturbations.length} active)`,
              means: physicsLabOpen
                ? "Click any chip below to enable or bypass its physical perturbation in real time."
                : `Click to expand the ${visiblePerturbations.length} physical perturbation switches for this stage.`,
              tone: "cyan",
            }),
            "right"
          )}
        >
          <span className="obs-subhead">
            PHYSICS LAB ({activePerturbCount}/{visiblePerturbations.length})
          </span>
          <span className="obs-mono-dim">{physicsLabOpen ? "▾ HIDE" : "▸ EXPAND"}</span>
        </button>

        {physicsLabOpen && (
          <div className="obs-perturb-drawer">
            <div className="obs-perturb-grid">
              {visiblePerturbations.map((item) => {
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
                      () => buildPerturbationPopup(item.key, active, stageId),
                      "right"
                    )}
                  >
                    <span className="obs-toggle-dot" aria-hidden="true" />
                    <span>{item.label}</span>
                  </button>
                );
              })}
              {capabilities.hasRrOverload && (
                <button
                  type="button"
                  className="obs-toggle-chip obs-toggle-chip--fault"
                  onClick={() => onCommand({ type: "INJECT_RR_OVERLOAD" })}
                  data-testid="lab-inject-rr-overload"
                  {...explain("lab-rr-overload", () => buildDskyMacroPopup("RR_OVERLOAD"), "right")}
                >
                  <span className="obs-toggle-dot" aria-hidden="true" />
                  <span>TEST RR LOAD</span>
                </button>
              )}
            </div>
          </div>
        )}
      </div>
    </section>
  );
}
