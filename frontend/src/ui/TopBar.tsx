import { useEffect, useRef, useState } from "react";
import type { SoundEngineState } from "../audio";
import type {
  CameraMode,
  ObservatorySnapshot,
  RenderOverlayFlags,
  SimCommand,
  SimScenarioPreset,
} from "../contracts";
import {
  formatGet,
  formatMet,
  formatPhaseLabel,
  formatPresetLabel,
  formatTouchdownStatus,
} from "./format";

export type OperationMode = "AUTO" | "MANUAL";

export interface TopBarProps {
  romName: string | null;
  romVersion: string | null;
  snapshot: ObservatorySnapshot | null;
  activePreset: SimScenarioPreset;
  operationMode: OperationMode;
  soundState: SoundEngineState;
  cameraMode: CameraMode;
  overlays: RenderOverlayFlags;
  leftDockOpen: boolean;
  rightDockOpen: boolean;
  onCommand: (command: SimCommand) => void;
  onSelectPreset: (preset: SimScenarioPreset) => void;
  onOperationModeChange: (mode: OperationMode) => void;
  onToggleMute: () => void;
  onToggleMusic: () => void;
  onToggleSfx: () => void;
  onCameraModeChange: (mode: CameraMode) => void;
  onToggleOverlay: (key: keyof RenderOverlayFlags) => void;
  onToggleLeftDock: () => void;
  onToggleRightDock: () => void;
}

const PRESETS: readonly SimScenarioPreset[] = [
  "PDI_FULL",
  "ALARM_1202",
  "HIGH_GATE_P64",
  "LOW_GATE_P66",
  "FINAL_HOVER",
];

const TIME_SCALES: readonly number[] = [0.25, 1, 2, 4, 8, 16];

function formatAutoScale(scale: number): string {
  if (!Number.isFinite(scale) || scale <= 0) {
    return "1×";
  }
  const rounded = Math.round(scale);
  if (Math.abs(scale - rounded) < 0.05) {
    return `${rounded}×`;
  }
  if (scale < 1) {
    return `${Number(scale.toFixed(2))}×`;
  }
  return `${Number(scale.toFixed(1))}×`;
}

const CAMERAS: readonly { mode: CameraMode; label: string; keyHint: string }[] = [
  { mode: "CHASE_ORBIT", label: "CHASE", keyHint: "1" },
  { mode: "COCKPIT_LPD", label: "LPD", keyHint: "2" },
  { mode: "SURFACE_TRACK", label: "SURFACE", keyHint: "3" },
  { mode: "RADAR_BEAM", label: "RADAR", keyHint: "4" },
  { mode: "FREE_ORBIT", label: "ORBIT", keyHint: "5" },
];

const OVERLAY_ITEMS: readonly { key: keyof RenderOverlayFlags; label: string }[] = [
  { key: "terrainContours", label: "Terrain Contours" },
  { key: "craterLabels", label: "Crater Markers" },
  { key: "radarBeams", label: "Landing Radar Beams" },
  { key: "velocityVectors", label: "Vel / Accel Vectors" },
  { key: "thrustAndRcsPlumes", label: "DPS & RCS Plumes" },
  { key: "trajectoryRibbon", label: "Flight Path Ribbon" },
  { key: "predictedPath", label: "Predicted Klumpp Arc" },
  { key: "lpdReticle", label: "LPD Window Reticle" },
  { key: "contactProbes", label: "Contact Probes" },
  { key: "starfield", label: "Inertial Starfield" },
  { key: "bloomGlow", label: "HDR Vector Bloom" },
];

export function TopBar({
  romName,
  romVersion,
  snapshot,
  activePreset,
  operationMode,
  soundState,
  cameraMode,
  overlays,
  leftDockOpen,
  rightDockOpen,
  onCommand,
  onSelectPreset,
  onOperationModeChange,
  onToggleMute,
  onToggleMusic,
  onToggleSfx,
  onCameraModeChange,
  onToggleOverlay,
  onToggleLeftDock,
  onToggleRightDock,
}: TopBarProps) {
  const [overlayOpen, setOverlayOpen] = useState(false);
  const popoverRef = useRef<HTMLDivElement | null>(null);

  useEffect(() => {
    if (!overlayOpen) {
      return;
    }
    const handleOutside = (event: MouseEvent) => {
      if (popoverRef.current && !popoverRef.current.contains(event.target as Node)) {
        setOverlayOpen(false);
      }
    };
    const handleKeyDown = (event: KeyboardEvent) => {
      if (event.key === "Escape") {
        setOverlayOpen(false);
      }
    };
    document.addEventListener("mousedown", handleOutside);
    document.addEventListener("keydown", handleKeyDown);
    return () => {
      document.removeEventListener("mousedown", handleOutside);
      document.removeEventListener("keydown", handleKeyDown);
    };
  }, [overlayOpen]);

  const paused = snapshot?.paused ?? true;
  const timeScale = snapshot?.timeScale ?? 1;
  const autoTimeScale = snapshot?.autoTimeScale ?? true;
  const contactLight = snapshot?.vehicle.contactLight ?? false;
  const touchdownStatus = snapshot?.vehicle.touchdownStatus ?? "IN_FLIGHT";
  const phase = snapshot?.phase ?? "PRE_PDI";
  const activeOverlayCount = OVERLAY_ITEMS.reduce(
    (acc, item) => acc + (overlays[item.key] ? 1 : 0),
    0
  );

  const touchdownTone =
    touchdownStatus === "LANDED_NOMINAL"
      ? "emerald"
      : touchdownStatus === "CONTACT_LIGHT"
        ? "cyan"
        : touchdownStatus === "LANDED_HARD"
          ? "amber"
          : touchdownStatus === "CRASHED" || touchdownStatus === "ABORTED"
            ? "crimson"
            : "muted";

  const phaseTone =
    phase === "P68_LANDED"
      ? "emerald"
      : phase === "ABORT"
        ? "crimson"
        : phase === "P66_TERMINAL"
          ? "amber"
          : "cyan";

  return (
    <header className="obs-topbar" aria-label="Mission Command and Transport Ribbon">
      {/* Row 1: Identity, Phase, Clocks, Contact Light, Dock Controls */}
      <div className="obs-topbar-row obs-topbar-row--primary">
        <div className="obs-topbar-group">
          <button
            type="button"
            className={`obs-btn obs-btn--dock ${leftDockOpen ? "is-active" : ""}`}
            onClick={onToggleLeftDock}
            title="Toggle Left Flight Deck ([)"
            aria-pressed={leftDockOpen}
          >
            DECK
          </button>

          <div className="obs-brand">
            <span className="obs-brand-mark">PERILUNE // LM-5 EAGLE</span>
            <span
              className="obs-rom-badge"
              title={romVersion ? `Version ${romVersion}` : undefined}
            >
              {romName ?? "AGC ROM INIT"}
            </span>
          </div>

          <span className={`obs-pill obs-pill--${phaseTone}`} data-testid="phase-pill">
            {formatPhaseLabel(phase)}
          </span>

          <div
            className="obs-seg obs-mode-switch"
            role="group"
            aria-label="Automated or Manual Mode"
          >
            <button
              type="button"
              className={`obs-btn obs-btn--seg ${operationMode === "AUTO" ? "is-active-auto" : ""}`}
              onClick={() => onOperationModeChange("AUTO")}
              aria-pressed={operationMode === "AUTO"}
              title="Automated AGC Run — watch onboard computer & crew tape fly"
              data-testid="mode-toggle-auto"
            >
              AUTO
            </button>
            <button
              type="button"
              className={`obs-btn obs-btn--seg ${operationMode === "MANUAL" ? "is-active-manual" : ""}`}
              onClick={() => onOperationModeChange("MANUAL")}
              aria-pressed={operationMode === "MANUAL"}
              title="Manual Pilot Override — drag vector stick, click DSKY, or use W/S/A/D/Q/E"
              data-testid="mode-toggle-manual"
            >
              MANUAL
            </button>
          </div>
        </div>

        <div className="obs-topbar-group obs-topbar-group--clocks">
          <div className="obs-clock">
            <span className="obs-clock-label">GET</span>
            <span className="obs-clock-val" data-testid="clock-get">
              {snapshot ? formatGet(snapshot.vehicle.getSec) : "---:--:--"}
            </span>
          </div>
          <div className="obs-clock">
            <span className="obs-clock-label">MET</span>
            <span className="obs-clock-val" data-testid="clock-met">
              {snapshot ? formatMet(snapshot.vehicle.missionTimeSec) : "T+--:--.-"}
            </span>
          </div>

          <span
            className={`obs-annunciator obs-annunciator--contact ${contactLight ? "is-lit" : ""}`}
            data-testid="contact-light"
            aria-live="polite"
          >
            CONTACT LIGHT
          </span>

          <span className={`obs-pill obs-pill--${touchdownTone}`} data-testid="touchdown-status">
            {formatTouchdownStatus(touchdownStatus)}
          </span>
        </div>

        <div className="obs-topbar-group obs-topbar-group--right">
          <div className="obs-seg" role="group" aria-label="Camera Presets">
            {CAMERAS.map((cam) => (
              <button
                key={cam.mode}
                type="button"
                className={`obs-btn obs-btn--seg ${cameraMode === cam.mode ? "is-active" : ""}`}
                onClick={() => onCameraModeChange(cam.mode)}
                title={`Camera: ${cam.label} (${cam.keyHint})`}
                aria-pressed={cameraMode === cam.mode}
              >
                {cam.label}
              </button>
            ))}
          </div>

          <div className="obs-popover-anchor" ref={popoverRef}>
            <button
              type="button"
              className={`obs-btn ${overlayOpen ? "is-active" : ""}`}
              onClick={() => setOverlayOpen((prev) => !prev)}
              aria-expanded={overlayOpen}
              aria-haspopup="dialog"
            >
              LAYERS {activeOverlayCount}/{OVERLAY_ITEMS.length}
            </button>
            {overlayOpen && (
              <div className="obs-popover" role="dialog" aria-label="Vector Overlay Layers">
                <div className="obs-popover-title">VECTOR OVERLAYS</div>
                <div className="obs-popover-list" role="group" aria-label="Overlay Layer Toggles">
                  {OVERLAY_ITEMS.map((item) => {
                    const enabled = overlays[item.key];
                    return (
                      <label key={item.key} className="obs-check-row">
                        <input
                          type="checkbox"
                          checked={enabled}
                          onChange={() => onToggleOverlay(item.key)}
                        />
                        <span className="obs-check-indicator" aria-hidden="true" />
                        <span className="obs-check-label">{item.label}</span>
                      </label>
                    );
                  })}
                </div>
              </div>
            )}
          </div>

          <button
            type="button"
            className={`obs-btn obs-btn--dock ${rightDockOpen ? "is-active" : ""}`}
            onClick={onToggleRightDock}
            title="Toggle Right Deep Inspector (])"
            aria-pressed={rightDockOpen}
          >
            CORE
          </button>
        </div>
      </div>

      {/* Row 2: Scenario Presets & Transport Controls */}
      <div className="obs-topbar-row obs-topbar-row--controls">
        <div className="obs-topbar-group" role="group" aria-label="Scenario Presets">
          <span className="obs-micro-label">PRESET</span>
          <div className="obs-seg">
            {PRESETS.map((preset) => (
              <button
                key={preset}
                type="button"
                className={`obs-btn obs-btn--seg ${activePreset === preset ? "is-active" : ""}`}
                onClick={() => onSelectPreset(preset)}
                aria-pressed={activePreset === preset}
              >
                {formatPresetLabel(preset)}
              </button>
            ))}
          </div>
        </div>

        <div className="obs-topbar-group" role="group" aria-label="Simulation Transport Controls">
          <button
            type="button"
            className={`obs-btn ${paused ? "obs-btn--emerald" : "obs-btn--amber"}`}
            onClick={() => onCommand({ type: "SET_PAUSED", paused: !paused })}
            title="Play / Pause (Space)"
            data-testid="btn-play-pause"
          >
            {paused ? "▶ PLAY" : "❚❚ PAUSE"}
          </button>

          <button
            type="button"
            className="obs-btn"
            onClick={() => onCommand({ type: "STEP_SINGLE_CYCLE" })}
            title="Execute Single Block II AGC Opcode (.)"
            data-testid="btn-step-cycle"
          >
            STEP 1 CYC
          </button>

          <button
            type="button"
            className="obs-btn"
            onClick={() => onCommand({ type: "STEP_FRAME", dtSec: 1 / 60 })}
            title="Advance 1 Frame (16.7 ms)"
            data-testid="btn-step-frame"
          >
            STEP FRM
          </button>

          <div className="obs-seg" role="group" aria-label="Time Scale">
            <button
              type="button"
              className={`obs-btn obs-btn--seg obs-btn--auto-warp ${autoTimeScale ? "is-active-auto" : ""}`}
              onClick={() => onCommand({ type: "SET_AUTO_TIME_SCALE", enabled: true })}
              aria-pressed={autoTimeScale}
              title="Adaptive AUTO Time Warp — cruises fast during P63 and slows near alarms, gate transitions, and touchdown"
              data-testid="btn-time-scale-auto"
            >
              {autoTimeScale ? `AUTO ${formatAutoScale(timeScale)}` : "AUTO"}
            </button>
            {TIME_SCALES.map((scale) => {
              const matched = Math.abs(timeScale - scale) < 1e-4;
              const manualActive = !autoTimeScale && matched;
              const autoIndicator = autoTimeScale && matched;
              return (
                <button
                  key={scale}
                  type="button"
                  className={`obs-btn obs-btn--seg ${manualActive ? "is-active" : autoIndicator ? "is-auto-matched" : ""}`}
                  onClick={() => onCommand({ type: "SET_TIME_SCALE", timeScale: scale })}
                  aria-pressed={manualActive}
                  data-testid={`btn-time-scale-${scale}`}
                >
                  {scale}×
                </button>
              );
            })}
          </div>

          <button
            type="button"
            className="obs-btn obs-btn--crimson-outline"
            onClick={() => onSelectPreset(activePreset)}
            title="Reset Active Scenario"
            data-testid="btn-reset"
          >
            RESET
          </button>
        </div>

        <div className="obs-topbar-group obs-audio-group" role="group" aria-label="Audio Controls">
          <button
            type="button"
            className={`obs-btn obs-btn--xs ${!soundState.muted && soundState.unlocked ? "is-active" : ""}`}
            onClick={onToggleMute}
            title={
              soundState.muted
                ? "Unmute Observatory Audio"
                : soundState.unlocked
                  ? `Now Playing: ${soundState.activeTrackTitle} (Click to mute)`
                  : "Click to enable Web Audio SFX & Voltaflora Soundtrack"
            }
            data-testid="btn-audio-mute"
          >
            {soundState.muted
              ? "✕ MUTED"
              : soundState.unlocked
                ? `♪ ${soundState.activeTrackTitle.toUpperCase()}`
                : "♪ ENABLE AUDIO"}
          </button>
          <button
            type="button"
            className={`obs-btn obs-btn--xxs ${soundState.musicEnabled && !soundState.muted ? "is-active" : ""}`}
            onClick={onToggleMusic}
            aria-pressed={soundState.musicEnabled}
            title="Toggle Voltaflora Stage Soundtrack"
            data-testid="btn-audio-music"
          >
            BGM
          </button>
          <button
            type="button"
            className={`obs-btn obs-btn--xxs ${soundState.sfxEnabled && !soundState.muted ? "is-active" : ""}`}
            onClick={onToggleSfx}
            aria-pressed={soundState.sfxEnabled}
            title="Toggle Boops, Beeps & Engine Shudders"
            data-testid="btn-audio-sfx"
          >
            SFX
          </button>
        </div>

        {snapshot && (
          <div className="obs-topbar-group obs-topbar-perf">
            <span className="obs-micro-label">STEP</span>
            <span className="obs-mono-val">{snapshot.perf.stepMs.toFixed(1)} ms</span>
            <span className="obs-micro-label">MCT</span>
            <span className="obs-mono-val">{snapshot.perf.agcCyclesPerStep}</span>
          </div>
        )}
      </div>
    </header>
  );
}
