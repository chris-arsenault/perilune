import { useState, type ReactNode } from "react";
import type { SoundEngineState } from "../audio";
import {
  DEFAULT_GRAPHICS_SETTINGS,
  type CameraMode,
  type GraphicsSettings,
  type MissionStageId,
  type ObservatorySnapshot,
  type OperationMode,
  type RenderOverlayFlags,
  type SimCommand,
  type SimScenarioPreset,
} from "../contracts";
import { CrewBanner } from "./CrewBanner";
import {
  formatGet,
  formatMet,
  formatPhaseLabel,
  formatPresetLabel,
  formatTouchdownStatus,
  safeFinite,
} from "./format";
import {
  GRAPHICS_SETTING_ITEMS,
  countEnabledGraphicsSettings,
  getGraphicsPresetMode,
  type GraphicsPresetChoice,
} from "./graphicsSettings";
import {
  MISSION_STAGES,
  camerasForStage,
  formatAutoScale,
  guidancePhaseTone,
  lvdcAuthorityBadge,
  overlaysForStage,
  presetsForStage,
  timeScalesForStage,
  touchdownStatusTone,
} from "./missionControls";
import { UnreadBadge } from "./MessageNotice";
import { useExplain } from "./observatoryPopupContext";
import {
  buildAscentStatusBadgePopup,
  buildCislunarSoiBadgePopup,
  buildClockPopup,
  buildContinuousMissionBadgePopup,
  buildGraphicsItemPopup,
  buildGraphicsPresetPopup,
  buildLaunchStageBadgePopup,
  buildLvdcAuthorityPopup,
  buildOperationModePopup,
  buildPhasePopup,
  buildPresetPopup,
  buildReentryStatusBadgePopup,
  buildStageSwitchPopup,
  buildTouchdownStatusPopup,
  buildTransportPopup,
} from "./popupContentTopBar";
import { getStageUiMeta } from "./stageRegistry";

export type PhonePanel = "DSKY" | "MESSAGES" | "FLY" | "AGC" | "MORE" | "MENU";

export interface PhoneShellProps {
  romName: string | null;
  snapshot: ObservatorySnapshot | null;
  activeStage: MissionStageId;
  activePreset: SimScenarioPreset;
  operationMode: OperationMode;
  soundState: SoundEngineState;
  cameraMode: CameraMode;
  overlays: RenderOverlayFlags;
  graphics?: GraphicsSettings;
  workerError: string | null;
  /** The one open sheet, or null for an unobstructed view. */
  openPanel: PhonePanel | null;
  onOpenPanel: (panel: PhonePanel | null) => void;
  onDismissError: () => void;
  onOpenLearn: () => void;
  onOpenHelp: () => void;
  onCommand: (command: SimCommand) => void;
  onSelectStage: (stageId: MissionStageId) => void;
  onSelectPreset: (preset: SimScenarioPreset) => void;
  onOperationModeChange: (mode: OperationMode) => void;
  onToggleMute: () => void;
  onToggleMusic: () => void;
  onToggleSfx: () => void;
  onCameraModeChange: (mode: CameraMode) => void;
  onToggleOverlay: (key: keyof RenderOverlayFlags) => void;
  onToggleGraphics?: (key: keyof GraphicsSettings) => void;
  onSelectGraphicsPreset?: (preset: GraphicsPresetChoice) => void;
  flightStats: ReactNode;
  mapFocusBar?: ReactNode;
  scaleBar: ReactNode;
  dsky: ReactNode;
  messages?: ReactNode;
  messageNotice?: ReactNode;
  unreadMessages?: number;
  attitude: ReactNode;
  controls: ReactNode;
  agc: ReactNode;
  guidance: ReactNode;
  vehicle: ReactNode;
}

const TABS: readonly { panel: PhonePanel | null; label: string }[] = [
  { panel: null, label: "VIEW" },
  { panel: "DSKY", label: "DSKY" },
  { panel: "MESSAGES", label: "MSGS" },
  { panel: "FLY", label: "FLY" },
  { panel: "AGC", label: "AGC" },
  { panel: "MORE", label: "MORE" },
];

/** Phone layout: the 3D view, essential readouts, and one instrument panel at a time. */
export function PhoneShell(props: PhoneShellProps) {
  const { snapshot, openPanel, onOpenPanel } = props;

  return (
    <div className="obs-phone">
      <div className="obs-phone-main">
        <PhoneHeader {...props} />
        {props.flightStats}

        {props.workerError && (
          <div className="obs-error-banner" role="alert" data-testid="worker-error">
            <span className="obs-error-msg">{props.workerError}</span>
            <button type="button" className="obs-btn" onClick={props.onDismissError}>
              DISMISS
            </button>
          </div>
        )}

        <div className="obs-phone-clear">
          {openPanel === null && (
            <div className="obs-viewport-bottom-left">
              {props.mapFocusBar}
              {props.scaleBar}
            </div>
          )}
        </div>
        {snapshot?.activeCrewCallout && (
          <CrewBanner
            callout={snapshot.activeCrewCallout}
            stageId={props.activeStage}
            commBlackout={Boolean(snapshot.reentry?.commBlackout)}
          />
        )}
        {props.messageNotice}
        <PhoneTransport {...props} />
      </div>

      {openPanel !== null && (
        <section
          key={openPanel}
          className="obs-phone-sheet"
          aria-label={`${openPanel} panel`}
          data-testid="phone-sheet"
        >
          {openPanel === "DSKY" && props.dsky}
          {openPanel === "MESSAGES" && props.messages}
          {openPanel === "FLY" && (
            <>
              <OperationModeSwitch {...props} />
              {props.controls}
              {props.attitude}
            </>
          )}
          {openPanel === "AGC" && props.agc}
          {openPanel === "MORE" && <MorePanel {...props} />}
          {openPanel === "MENU" && <MenuPanel {...props} />}
        </section>
      )}

      <nav className="obs-phone-tabs" aria-label="Panels">
        {TABS.map(({ panel, label }) => (
          <button
            key={label}
            type="button"
            className={`obs-phone-tab ${openPanel === panel ? "is-active" : ""}`}
            aria-pressed={openPanel === panel}
            onClick={() => onOpenPanel(openPanel === panel ? null : panel)}
            data-testid={`phone-tab-${label.toLowerCase()}`}
          >
            {label}
            {panel === "MESSAGES" && <UnreadBadge count={props.unreadMessages} />}
          </button>
        ))}
      </nav>
    </div>
  );
}

function PhoneHeader({ snapshot, activeStage, openPanel, onOpenPanel }: PhoneShellProps) {
  const explain = useExplain();
  const stageMeta = getStageUiMeta(activeStage);
  const launch = stageMeta.capabilities.hasAero ? (snapshot?.launch ?? null) : null;
  const cislunar = stageMeta.capabilities.hasCislunar ? (snapshot?.cislunar ?? null) : null;
  const ascent = stageMeta.capabilities.hasAscent ? (snapshot?.ascent ?? null) : null;
  const reentry = stageMeta.capabilities.hasReentry ? (snapshot?.reentry ?? null) : null;
  const phase = snapshot?.phase ?? stageMeta.defaultPhase;
  const touchdownStatus = snapshot?.vehicle.touchdownStatus ?? "IN_FLIGHT";
  const alarmCode = snapshot?.agc.dsky.alarmCode ?? null;
  const reentryBadgeBlackout = Boolean(reentry?.commBlackout);
  const reentryBadgeLabel = reentryBadgeBlackout
    ? "COMM BLACKOUT"
    : reentry?.splashedDown || phase === "SPLASHDOWN"
      ? "SPLASHDOWN"
      : reentry?.mainChutesDeployed || phase === "MAIN_CHUTES"
        ? "3× MAINS"
        : reentry?.drogueDeployed || phase === "DROGUE_DEPLOY"
          ? "DROGUES"
          : phase === "ENTRY_PLASMA"
            ? `PLASMA · ${safeFinite(reentry?.gLoad ?? 0, 0).toFixed(1)}G`
            : phase === "ENTRY_INTERFACE"
              ? "ENTRY EI"
              : reentry?.smJettisoned || phase === "SM_JETTISON"
                ? "SM JETTISON"
                : reentry?.spsIgnited || phase === "TEI_BURN"
                  ? "TEI SPS"
                  : phase === "MCC_RETURN_BURN"
                    ? "MCC-5"
                    : phase === "TRANSEARTH_COAST"
                      ? "TEC COAST"
                      : "LM JETTISON";
  const reentryBadgeTone = reentryBadgeBlackout
    ? "crimson"
    : reentry?.splashedDown ||
        phase === "SPLASHDOWN" ||
        reentry?.mainChutesDeployed ||
        phase === "MAIN_CHUTES"
      ? "emerald"
      : phase === "ENTRY_PLASMA"
        ? "crimson"
        : reentry?.drogueDeployed || phase === "DROGUE_DEPLOY"
          ? "cyan"
          : reentry?.smJettisoned ||
              reentry?.spsIgnited ||
              phase === "SM_JETTISON" ||
              phase === "ENTRY_INTERFACE" ||
              phase === "TEI_BURN"
            ? "amber"
            : phase === "MCC_RETURN_BURN" || phase === "TRANSEARTH_COAST"
              ? "cyan"
              : "muted";
  const ascentBadgeLabel =
    ascent?.docked || phase === "DOCKED_LUNAR_ORBIT"
      ? "HARD DOCK"
      : ascent?.apsIgnited || phase === "ASCENT_BURN"
        ? "APS BURN"
        : phase === "LUNAR_DOCKING" || phase === "TPF_BRAKING"
          ? "DOCKING"
          : phase === "TPI_BURN"
            ? "TPI 26.6°"
            : ascent?.radarLocked
              ? "RR LOCK"
              : "RR SRCH";
  const ascentBadgeTone =
    ascent?.docked || phase === "DOCKED_LUNAR_ORBIT" || ascent?.radarLocked
      ? "emerald"
      : ascent?.apsIgnited ||
          phase === "ASCENT_BURN" ||
          phase === "LUNAR_DOCKING" ||
          phase === "TPF_BRAKING"
        ? "amber"
        : phase === "TPI_BURN"
          ? "cyan"
          : "muted";

  return (
    <header className="obs-phone-header">
      <span
        className={`obs-pill obs-pill--${guidancePhaseTone(phase)}`}
        data-testid="phase-pill"
        {...explain("phase", () => buildPhasePopup(phase), "bottom")}
      >
        {formatPhaseLabel(phase)}
      </span>
      <span
        className="obs-clock-val"
        data-testid="clock-met"
        {...explain("met", () => buildClockPopup("MET", snapshot, activeStage), "bottom")}
      >
        {snapshot ? formatMet(snapshot.vehicle.missionTimeSec) : "T+--:--.-"}
      </span>
      {alarmCode !== null ? (
        <span className="obs-alarm-badge" role="status">
          {alarmCode.toString(8).padStart(4, "0")}
        </span>
      ) : launch ? (
        <span
          className={`obs-pill obs-pill--${launch.activeStage === 4 ? "emerald" : "amber"}`}
          data-testid="launch-stage-badge"
          {...explain("launch-stage", () => buildLaunchStageBadgePopup(launch, snapshot), "bottom")}
        >
          {launch.axialGLoad.toFixed(1)} G
        </span>
      ) : stageMeta.capabilities.hasCislunar ? (
        <span
          className={`obs-pill obs-pill--${
            cislunar?.losBehindMoon
              ? "crimson"
              : cislunar?.dominantBody === "MOON"
                ? "emerald"
                : "cyan"
          }`}
          data-testid="cislunar-soi-badge"
          {...explain("cislunar-soi", () => buildCislunarSoiBadgePopup(cislunar), "bottom")}
        >
          {cislunar?.losBehindMoon
            ? "LOS"
            : cislunar?.dominantBody === "MOON"
              ? "LUNAR SOI"
              : "EARTH SOI"}
        </span>
      ) : stageMeta.capabilities.hasAscent ? (
        <span
          className={`obs-pill obs-pill--${ascentBadgeTone}`}
          data-testid="ascent-status-badge"
          {...explain("ascent-status", () => buildAscentStatusBadgePopup(phase, ascent), "bottom")}
        >
          {ascentBadgeLabel}
        </span>
      ) : stageMeta.capabilities.hasReentry ? (
        <span
          className={`obs-pill obs-pill--${reentryBadgeTone} ${reentryBadgeBlackout ? "obs-pill--blackout-flash" : ""}`}
          data-testid="reentry-status-badge"
          {...explain(
            "reentry-status",
            () => buildReentryStatusBadgePopup(phase, reentry),
            "bottom"
          )}
        >
          {reentryBadgeLabel}
        </span>
      ) : (
        touchdownStatus !== "IN_FLIGHT" && (
          <span
            className={`obs-pill obs-pill--${touchdownStatusTone(touchdownStatus)}`}
            data-testid="touchdown-status"
            {...explain(
              "touchdown",
              () => buildTouchdownStatusPopup(touchdownStatus, snapshot?.vehicle ?? null),
              "bottom"
            )}
          >
            {formatTouchdownStatus(touchdownStatus)}
          </span>
        )
      )}
      <button
        type="button"
        className={`obs-btn obs-phone-menu-btn ${openPanel === "MENU" ? "is-active" : ""}`}
        aria-expanded={openPanel === "MENU"}
        onClick={() => onOpenPanel(openPanel === "MENU" ? null : "MENU")}
        data-testid="phone-menu"
      >
        MENU
      </button>
    </header>
  );
}

/** Pause, speed, camera and help. The pickers are native selects, which phones handle best. */
function PhoneTransport({
  snapshot,
  activeStage,
  cameraMode,
  onCommand,
  onCameraModeChange,
  onOpenHelp,
}: PhoneShellProps) {
  const explain = useExplain();
  const paused = snapshot?.paused ?? true;
  const timeScale = snapshot?.timeScale ?? 1;
  const auto = snapshot?.autoTimeScale ?? true;
  const stageCameras = camerasForStage(activeStage);
  const effectiveMaxTimeScale =
    snapshot?.stage.id === activeStage ? snapshot.stage.maxTimeScale : undefined;
  const stageTimeScales = timeScalesForStage(activeStage, effectiveMaxTimeScale);
  const showCustomScaleOption =
    !auto && !stageTimeScales.some((s) => Math.abs(s - timeScale) < 1e-4);

  return (
    <div className="obs-phone-transport" role="group" aria-label="Playback and Camera">
      <button
        type="button"
        className={`obs-btn ${paused ? "obs-btn--emerald" : "obs-btn--amber"}`}
        onClick={() => onCommand({ type: "SET_PAUSED", paused: !paused })}
        data-testid="btn-play-pause"
        {...explain(
          "play-pause",
          () => buildTransportPopup("PLAY_PAUSE", snapshot, activeStage),
          "top"
        )}
      >
        {paused ? "PLAY" : "PAUSE"}
      </button>
      <select
        className="obs-btn obs-phone-select"
        aria-label="Time Scale"
        value={auto ? "AUTO" : String(timeScale)}
        onChange={(e) =>
          onCommand(
            e.target.value === "AUTO"
              ? { type: "SET_AUTO_TIME_SCALE", enabled: true }
              : { type: "SET_TIME_SCALE", timeScale: Number(e.target.value) }
          )
        }
        data-testid="phone-time-scale"
      >
        <option value="AUTO">{auto ? `AUTO ${formatAutoScale(timeScale)}` : "AUTO"}</option>
        {showCustomScaleOption && (
          <option value={String(timeScale)}>{formatAutoScale(timeScale)}</option>
        )}
        {stageTimeScales.map((scale) => (
          <option key={scale} value={scale}>
            {scale}×
          </option>
        ))}
      </select>
      <select
        className="obs-btn obs-phone-select"
        aria-label="Camera"
        value={cameraMode}
        onChange={(e) => {
          const camera = stageCameras.find((c) => c.mode === e.target.value);
          if (camera) onCameraModeChange(camera.mode);
        }}
        data-testid="phone-camera"
      >
        {stageCameras.map((camera) => (
          <option key={camera.mode} value={camera.mode}>
            {camera.label}
          </option>
        ))}
      </select>
      <button
        type="button"
        className="obs-btn obs-btn--help"
        onClick={onOpenHelp}
        aria-label="Help"
        data-testid="btn-help"
      >
        ?
      </button>
    </div>
  );
}

function OperationModeSwitch({
  activeStage,
  operationMode,
  onOperationModeChange,
}: PhoneShellProps) {
  const explain = useExplain();
  return (
    <div className="obs-phone-choices" role="group" aria-label="Automated or Manual Mode">
      {(["AUTO", "MANUAL"] as const).map((mode) => (
        <button
          key={mode}
          type="button"
          className={`obs-btn ${operationMode === mode ? `is-active-${mode.toLowerCase()}` : ""}`}
          onClick={() => onOperationModeChange(mode)}
          aria-pressed={operationMode === mode}
          data-testid={`mode-toggle-${mode.toLowerCase()}`}
          {...explain(
            `mode-${mode}`,
            () => buildOperationModePopup(mode, operationMode, activeStage),
            "top"
          )}
        >
          {mode}
        </button>
      ))}
    </div>
  );
}

function PhoneGraphicsSection({
  graphics = DEFAULT_GRAPHICS_SETTINGS,
  onToggleGraphics,
  onSelectGraphicsPreset,
}: Pick<PhoneShellProps, "graphics" | "onToggleGraphics" | "onSelectGraphicsPreset">) {
  const explain = useExplain();
  const enabledCount = countEnabledGraphicsSettings(graphics);
  const mode = getGraphicsPresetMode(graphics);
  const badgeTone = mode === "ULTRA" ? "emerald" : mode === "CLASSIC" ? "amber" : "cyan";

  return (
    <div className="obs-phone-gfx" data-testid="phone-graphics-section">
      <h2 className="obs-subhead obs-phone-gfx-head">
        <span>GRAPHICS ENGINE</span>
        <span className={`obs-gfx-badge obs-gfx-badge--${badgeTone}`} data-testid="gfx-mode-badge">
          {mode} {enabledCount}/{GRAPHICS_SETTING_ITEMS.length}
        </span>
      </h2>
      <div className="obs-phone-choices" role="group" aria-label="Graphics Presets">
        <button
          type="button"
          className={`obs-btn obs-phone-gfx-preset ${mode === "ULTRA" ? "obs-btn--emerald is-selected" : ""}`}
          aria-pressed={mode === "ULTRA"}
          onClick={() => onSelectGraphicsPreset?.("ULTRA")}
          data-testid="btn-gfx-ultra"
          {...explain("phone-gfx-ultra", () => buildGraphicsPresetPopup("ULTRA", mode), "top")}
        >
          ULTRA (ALL ON)
        </button>
        <button
          type="button"
          className={`obs-btn obs-phone-gfx-preset ${mode === "CLASSIC" ? "obs-btn--amber is-selected" : ""}`}
          aria-pressed={mode === "CLASSIC"}
          onClick={() => onSelectGraphicsPreset?.("CLASSIC")}
          data-testid="btn-gfx-classic"
          {...explain("phone-gfx-classic", () => buildGraphicsPresetPopup("CLASSIC", mode), "top")}
        >
          CLASSIC (WIREFRAME)
        </button>
      </div>
      <div className="obs-phone-gfx-grid" role="group" aria-label="Graphics Feature Toggles">
        {GRAPHICS_SETTING_ITEMS.map((item) => {
          const enabled = graphics[item.key];
          return (
            <button
              key={item.key}
              type="button"
              role="switch"
              aria-checked={enabled}
              className={`obs-btn obs-phone-gfx-pill ${enabled ? "is-active" : ""}`}
              onClick={() => onToggleGraphics?.(item.key)}
              data-testid={`gfx-toggle-${item.key}`}
              {...explain(
                `phone-gfx-${item.key}`,
                () => buildGraphicsItemPopup(item.key, enabled),
                "top"
              )}
            >
              <span className="obs-gfx-led" aria-hidden="true" />
              <span className="obs-phone-gfx-pill-label">{item.label}</span>
            </button>
          );
        })}
      </div>
    </div>
  );
}

function MorePanel(props: PhoneShellProps) {
  const { guidance, vehicle } = props;
  const [view, setView] = useState<"GUIDANCE" | "VEHICLE">("GUIDANCE");
  return (
    <>
      <div className="obs-phone-choices" role="group" aria-label="Inspector">
        {(["GUIDANCE", "VEHICLE"] as const).map((name) => (
          <button
            key={name}
            type="button"
            className={`obs-btn ${view === name ? "is-active" : ""}`}
            aria-pressed={view === name}
            onClick={() => setView(name)}
            data-testid={`phone-more-${name.toLowerCase()}`}
          >
            {name}
          </button>
        ))}
      </div>
      {view === "GUIDANCE" ? guidance : vehicle}
      <PhoneGraphicsSection
        graphics={props.graphics}
        onToggleGraphics={props.onToggleGraphics}
        onSelectGraphicsPreset={props.onSelectGraphicsPreset}
      />
    </>
  );
}

function MenuPanel({
  romName,
  snapshot,
  activeStage,
  activePreset,
  soundState,
  overlays,
  graphics,
  onOpenPanel,
  onOpenLearn,
  onOpenHelp,
  onCommand,
  onSelectStage,
  onSelectPreset,
  onToggleMute,
  onToggleMusic,
  onToggleSfx,
  onToggleOverlay,
  onToggleGraphics,
  onSelectGraphicsPreset,
}: PhoneShellProps) {
  const explain = useExplain();
  const stageMeta = getStageUiMeta(activeStage);
  const mission = snapshot?.mission ?? null;
  const cislunar = stageMeta.capabilities.hasCislunar ? (snapshot?.cislunar ?? null) : null;
  const lvdc =
    (stageMeta.capabilities.hasAero || stageMeta.capabilities.hasCislunar) &&
    snapshot?.stage.id === activeStage
      ? (snapshot.lvdc ?? null)
      : null;
  const lvdcBadge = lvdc ? lvdcAuthorityBadge(lvdc.authority) : null;
  const stagePresets = presetsForStage(activeStage);
  const stageOverlays = overlaysForStage(activeStage);
  const startPreset = (preset: SimScenarioPreset) => {
    onSelectPreset(preset);
    onOpenPanel(null);
  };
  const selectStage = (stageId: MissionStageId) => {
    onSelectStage(stageId);
    onOpenPanel(null);
  };

  return (
    <div className="obs-phone-menu" data-testid="phone-menu-panel">
      <h2 className="obs-subhead">LEARN &amp; GUIDE</h2>
      <div className="obs-phone-learn-group">
        <button
          type="button"
          className="obs-btn obs-btn--learn obs-phone-learn-btn"
          onClick={() => {
            onOpenPanel(null);
            onOpenLearn();
          }}
          data-testid="phone-learn"
        >
          LEARN · WHITEBOARDS
        </button>
        <button
          type="button"
          className="obs-btn obs-btn--help obs-phone-help-btn"
          onClick={() => {
            onOpenPanel(null);
            onOpenHelp();
          }}
          data-testid="phone-menu-help"
        >
          HELP
        </button>
      </div>

      <h2 className="obs-subhead">MISSION STAGE</h2>
      {mission && (
        <div className="obs-phone-choices">
          <span
            className={`obs-pill ${mission.continuousMission ? "obs-pill--emerald" : "obs-pill--cyan"}`}
            data-testid="continuous-mission-badge"
            {...explain(
              "continuous-mission",
              () => buildContinuousMissionBadgePopup(mission, activeStage),
              "top"
            )}
          >
            {mission.continuousMission
              ? `FULL MISSION · ${mission.activeLeg}`
              : `CONTINUOUS · ${mission.activeLeg}`}
          </span>
        </div>
      )}
      <div className="obs-phone-choices">
        {MISSION_STAGES.map((stage) => (
          <button
            key={stage.id}
            type="button"
            className={`obs-btn ${activeStage === stage.id ? stage.accentClass : ""}`}
            aria-pressed={activeStage === stage.id}
            onClick={() => selectStage(stage.id)}
            data-testid={`stage-toggle-${stage.id}`}
            {...explain(
              `stage-${stage.id}`,
              () => buildStageSwitchPopup(stage.id, activeStage),
              "top"
            )}
          >
            {stage.label}
          </button>
        ))}
      </div>

      {lvdc && lvdcBadge && (
        <>
          <h2 className="obs-subhead">FLIGHT COMPUTER</h2>
          <div className="obs-phone-choices">
            <span
              className={`obs-pill obs-pill--${lvdcBadge.tone}`}
              data-testid="lvdc-authority-badge"
              aria-live="polite"
              {...explain(
                "lvdc-authority",
                () => buildLvdcAuthorityPopup(lvdc, activeStage, cislunar),
                "top"
              )}
            >
              {lvdcBadge.label}
            </span>
          </div>
        </>
      )}

      <h2 className="obs-subhead">START FROM</h2>
      <div className="obs-phone-choices">
        {stagePresets.map((preset) => (
          <button
            key={preset}
            type="button"
            className={`obs-btn ${activePreset === preset ? "is-active" : ""}`}
            aria-pressed={activePreset === preset}
            onClick={() => startPreset(preset)}
            data-testid={`phone-preset-${preset}`}
            {...explain(`preset-${preset}`, () => buildPresetPopup(preset, activePreset), "top")}
          >
            {formatPresetLabel(preset)}
          </button>
        ))}
        <button
          type="button"
          className="obs-btn obs-btn--crimson-outline"
          onClick={() => startPreset(activePreset)}
          data-testid="btn-reset"
        >
          RESTART
        </button>
      </div>

      <h2 className="obs-subhead">SINGLE STEP</h2>
      <div className="obs-phone-choices">
        <button
          type="button"
          className="obs-btn"
          onClick={() => onCommand({ type: "STEP_SINGLE_CYCLE" })}
          data-testid="btn-step-cycle"
        >
          1 INSTRUCTION
        </button>
        <button
          type="button"
          className="obs-btn"
          onClick={() => onCommand({ type: "STEP_FRAME", dtSec: 1 / 60 })}
          data-testid="btn-step-frame"
        >
          1 FRAME
        </button>
      </div>

      <h2 className="obs-subhead">SOUND</h2>
      <div className="obs-phone-choices">
        <button
          type="button"
          className={`obs-btn ${!soundState.muted && soundState.unlocked ? "is-active" : ""}`}
          onClick={onToggleMute}
          data-testid="btn-audio-mute"
        >
          {soundState.muted || !soundState.unlocked ? "SOUND OFF" : "SOUND ON"}
        </button>
        <button
          type="button"
          className={`obs-btn ${soundState.musicEnabled ? "is-active" : ""}`}
          aria-pressed={soundState.musicEnabled}
          onClick={onToggleMusic}
          data-testid="btn-audio-music"
        >
          MUSIC
        </button>
        <button
          type="button"
          className={`obs-btn ${soundState.sfxEnabled ? "is-active" : ""}`}
          aria-pressed={soundState.sfxEnabled}
          onClick={onToggleSfx}
          data-testid="btn-audio-sfx"
        >
          EFFECTS
        </button>
      </div>

      <PhoneGraphicsSection
        graphics={graphics}
        onToggleGraphics={onToggleGraphics}
        onSelectGraphicsPreset={onSelectGraphicsPreset}
      />

      <h2 className="obs-subhead">LAYERS</h2>
      <div className="obs-phone-layers" role="group" aria-label="Overlay Layer Toggles">
        {stageOverlays.map((item) => (
          <label key={item.key} className="obs-check-row">
            <input
              type="checkbox"
              checked={overlays[item.key]}
              onChange={() => onToggleOverlay(item.key)}
            />
            <span className="obs-check-indicator" aria-hidden="true" />
            <span className="obs-check-label">{item.label}</span>
          </label>
        ))}
      </div>

      <p className="obs-phone-about">
        {stageMeta.brandTitle} · {romName ?? "AGC ROM INIT"}
        <br />
        GET {snapshot ? formatGet(snapshot.vehicle.getSec) : "---:--:--"} · Hold any readout or
        button for an explanation.
      </p>
    </div>
  );
}
