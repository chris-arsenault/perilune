import { useEffect, useRef, useState } from "react";
import type { SoundEngineState } from "../audio";
import {
  DEFAULT_GRAPHICS_SETTINGS,
  type AscentRendezvousTelemetry,
  type CameraMode,
  type CislunarTelemetry,
  type GraphicsSettings,
  type GuidancePhase,
  type LaunchVehicleTelemetry,
  type MissionStageId,
  type ObservatorySnapshot,
  type OperationMode,
  type ReentryTelemetry,
  type RenderOverlayFlags,
  type SimCommand,
  type SimScenarioPreset,
} from "../contracts";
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
import { formatHudDistance } from "./orbitalStats";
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
import { useExplain } from "./observatoryPopupContext";
import {
  buildAscentRadarBadgePopup,
  buildAscentStatusBadgePopup,
  buildAudioPopup,
  buildCameraPopup,
  buildCislunarSoiBadgePopup,
  buildCislunarStatusBadgePopup,
  buildClockPopup,
  buildContactLightPopup,
  buildContinuousMissionBadgePopup,
  buildDockTogglePopup,
  buildGraphicsButtonPopup,
  buildGraphicsItemPopup,
  buildGraphicsPresetPopup,
  buildHelpButtonPopup,
  buildLaunchGLoadPopup,
  buildLaunchStageBadgePopup,
  buildLayersButtonPopup,
  buildLearnButtonPopup,
  buildLvdcAuthorityPopup,
  buildOperationModePopup,
  buildOverlayItemPopup,
  buildPerfPopup,
  buildPhasePopup,
  buildPresetPopup,
  buildReentryCommBadgePopup,
  buildReentryStatusBadgePopup,
  buildRomBadgePopup,
  buildStageSwitchPopup,
  buildTimeScalePopup,
  buildTouchdownStatusPopup,
  buildTransportPopup,
} from "./popupContentTopBar";
import { getStageUiMeta } from "./stageRegistry";

export interface TopBarProps {
  romName: string | null;
  romVersion: string | null;
  snapshot: ObservatorySnapshot | null;
  activeStage: MissionStageId;
  activePreset: SimScenarioPreset;
  operationMode: OperationMode;
  soundState: SoundEngineState;
  cameraMode: CameraMode;
  overlays: RenderOverlayFlags;
  graphics?: GraphicsSettings;
  leftDockOpen: boolean;
  rightDockOpen: boolean;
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
  onToggleLeftDock: () => void;
  onToggleRightDock: () => void;
  onOpenLearn: () => void;
  onOpenHelp: () => void;
}

function formatLaunchStageBadge(launch: LaunchVehicleTelemetry | null, altitudeM: number): string {
  if (!launch) {
    return "SATURN V · PAD 39A";
  }
  if (launch.activeStage === 1) {
    return `S-IC · ${launch.enginesActive}×F-1`;
  }
  if (launch.activeStage === 2) {
    return `S-II · ${launch.enginesActive}×J-2`;
  }
  if (launch.activeStage === 3) {
    return `S-IVB · ${launch.enginesActive}×J-2`;
  }
  return `ORBIT ${(altitudeM / 1000).toFixed(0)} km`;
}

function formatAscentStatusBadge(
  phase: GuidancePhase,
  ascent: AscentRendezvousTelemetry | null
): string {
  if (ascent?.docked || phase === "DOCKED_LUNAR_ORBIT") {
    return "HARD DOCK";
  }
  if (ascent?.apsIgnited || phase === "ASCENT_BURN") {
    return "APS BURN";
  }
  if (phase === "LUNAR_DOCKING" || phase === "TPF_BRAKING") {
    return "DOCKING";
  }
  if (phase === "TPI_BURN") {
    return "TPI 26.6°";
  }
  if (phase === "CSI_BURN") {
    return "CSI BURN";
  }
  if (phase === "CDH_BURN") {
    return "CDH BURN";
  }
  if (phase === "SURFACE_STAY") {
    return "PAD STAY";
  }
  return "COELLIPTIC";
}

function formatReentryStatusBadge(phase: GuidancePhase, reentry: ReentryTelemetry | null): string {
  if (reentry?.splashedDown || phase === "SPLASHDOWN") {
    return "SPLASHDOWN";
  }
  if (reentry?.mainChutesDeployed || phase === "MAIN_CHUTES") {
    return "3× MAINS";
  }
  if (reentry?.drogueDeployed || phase === "DROGUE_DEPLOY") {
    return "DROGUES";
  }
  if (phase === "ENTRY_PLASMA") {
    return `PLASMA · ${safeFinite(reentry?.gLoad ?? 0, 0).toFixed(1)}G`;
  }
  if (phase === "ENTRY_INTERFACE") {
    return "ENTRY EI";
  }
  if (reentry?.smJettisoned || phase === "SM_JETTISON") {
    return "SM JETTISON";
  }
  if (reentry?.spsIgnited || phase === "TEI_BURN") {
    return "TEI SPS";
  }
  if (phase === "MCC_RETURN_BURN") {
    return "MCC-5";
  }
  if (phase === "TRANSEARTH_COAST") {
    return "TEC COAST";
  }
  return "LM JETTISON";
}

function formatCislunarStatusBadge(
  phase: GuidancePhase,
  cislunar: CislunarTelemetry | null,
  dpsIgnited = false
): string {
  switch (phase) {
    case "TLI_BURN":
      return cislunar?.engineIgnited ? "TLI · J-2" : "TLI";
    case "TDE_DOCKING":
      return "TD&E";
    case "TRANSLUNAR_COAST":
      return cislunar?.ptcRollActive ? "COAST · PTC" : "COAST";
    case "MCC_BURN":
      return "MCC";
    case "LOI_BURN":
      return cislunar?.engineIgnited ? "LOI-1 · SPS" : "LOI-1";
    case "LUNAR_ORBIT":
      return "MOON ORB";
    case "LM_UNDOCKING":
      return "LM UNDOCK";
    case "DOI_BURN":
      return cislunar?.engineIgnited || dpsIgnited ? "DOI · DPS" : "DOI";
    default:
      return "CISLUNAR";
  }
}

export function TopBar({
  romName,
  romVersion,
  snapshot,
  activeStage,
  activePreset,
  operationMode,
  soundState,
  cameraMode,
  overlays,
  graphics = DEFAULT_GRAPHICS_SETTINGS,
  leftDockOpen,
  rightDockOpen,
  onCommand,
  onSelectStage,
  onSelectPreset,
  onOperationModeChange,
  onToggleMute,
  onToggleMusic,
  onToggleSfx,
  onCameraModeChange,
  onToggleOverlay,
  onToggleGraphics,
  onSelectGraphicsPreset,
  onToggleLeftDock,
  onToggleRightDock,
  onOpenLearn,
  onOpenHelp,
}: TopBarProps) {
  const [openPopover, setOpenPopover] = useState<"layers" | "graphics" | null>(null);
  const layersPopoverRef = useRef<HTMLDivElement | null>(null);
  const graphicsPopoverRef = useRef<HTMLDivElement | null>(null);
  const explain = useExplain();

  const overlayOpen = openPopover === "layers";
  const graphicsOpen = openPopover === "graphics";

  useEffect(() => {
    if (openPopover === null) {
      return;
    }
    const handleOutside = (event: MouseEvent) => {
      const target = event.target as Node;
      const inLayers = layersPopoverRef.current?.contains(target) ?? false;
      const inGraphics = graphicsPopoverRef.current?.contains(target) ?? false;
      if (!inLayers && !inGraphics) {
        setOpenPopover(null);
      }
    };
    const handleKeyDown = (event: KeyboardEvent) => {
      if (event.key === "Escape") {
        setOpenPopover(null);
      }
    };
    document.addEventListener("mousedown", handleOutside);
    document.addEventListener("keydown", handleKeyDown);
    return () => {
      document.removeEventListener("mousedown", handleOutside);
      document.removeEventListener("keydown", handleKeyDown);
    };
  }, [openPopover]);

  const paused = snapshot?.paused ?? true;
  const timeScale = snapshot?.timeScale ?? 1;
  const autoTimeScale = snapshot?.autoTimeScale ?? true;
  const contactLight = snapshot?.vehicle.contactLight ?? false;
  const touchdownStatus = snapshot?.vehicle.touchdownStatus ?? "IN_FLIGHT";
  const stageMeta = getStageUiMeta(activeStage);
  const showLaunchTelemetry = stageMeta.capabilities.hasAero;
  const showCislunarTelemetry = stageMeta.capabilities.hasCislunar;
  const showAscentTelemetry = stageMeta.capabilities.hasAscent;
  const showReentryTelemetry = stageMeta.capabilities.hasReentry;
  const launch = showLaunchTelemetry ? (snapshot?.launch ?? null) : null;
  const cislunar = showCislunarTelemetry ? (snapshot?.cislunar ?? null) : null;
  const ascent = showAscentTelemetry ? (snapshot?.ascent ?? null) : null;
  const reentry = showReentryTelemetry ? (snapshot?.reentry ?? null) : null;
  const lvdc =
    (showLaunchTelemetry || showCislunarTelemetry) && snapshot?.stage.id === activeStage
      ? (snapshot.lvdc ?? null)
      : null;
  const lvdcBadge = lvdc ? lvdcAuthorityBadge(lvdc.authority) : null;
  const phase = snapshot?.phase ?? stageMeta.defaultPhase;
  const mission = snapshot?.mission ?? null;
  const stagePresets = presetsForStage(activeStage);
  const stageCameras = camerasForStage(activeStage);
  const stageOverlays = overlaysForStage(activeStage);
  const effectiveMaxTimeScale =
    snapshot?.stage.id === activeStage ? snapshot.stage.maxTimeScale : undefined;
  const stageTimeScales = timeScalesForStage(activeStage, effectiveMaxTimeScale);
  const activeOverlayCount = stageOverlays.reduce(
    (acc, item) => acc + (overlays[item.key] ? 1 : 0),
    0
  );
  const enabledGraphicsCount = countEnabledGraphicsSettings(graphics);
  const graphicsMode = getGraphicsPresetMode(graphics);
  const graphicsBadgeTone =
    graphicsMode === "ULTRA" ? "emerald" : graphicsMode === "CLASSIC" ? "amber" : "cyan";

  const touchdownTone = touchdownStatusTone(touchdownStatus);
  const phaseTone = guidancePhaseTone(phase);
  const doiDpsIgnited = phase === "DOI_BURN" && Boolean(snapshot?.vehicle.dps.ignited);
  const cislunarStatusTone =
    phase === "LUNAR_ORBIT"
      ? "emerald"
      : cislunar?.engineIgnited ||
          doiDpsIgnited ||
          phase === "TDE_DOCKING" ||
          phase === "LM_UNDOCKING"
        ? "amber"
        : "cyan";
  const cislunarSoiTone = cislunar?.losBehindMoon
    ? "crimson"
    : cislunar?.dominantBody === "MOON"
      ? "emerald"
      : "cyan";
  const ascentStatusTone =
    ascent?.docked || phase === "DOCKED_LUNAR_ORBIT"
      ? "emerald"
      : ascent?.apsIgnited ||
          phase === "ASCENT_BURN" ||
          phase === "LUNAR_DOCKING" ||
          phase === "TPF_BRAKING"
        ? "amber"
        : phase === "SURFACE_STAY"
          ? "emerald"
          : "cyan";
  const ascentRadarTone = ascent?.docked || ascent?.radarLocked ? "emerald" : "muted";
  const reentryStatusTone =
    reentry?.splashedDown ||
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
  const reentryCommBlackout = Boolean(reentry?.commBlackout);
  const reentryCommTone = reentryCommBlackout
    ? "crimson"
    : reentry?.splashedDown || phase === "SPLASHDOWN"
      ? "emerald"
      : reentry?.drogueDeployed || reentry?.mainChutesDeployed
        ? "cyan"
        : reentry?.smJettisoned
          ? "amber"
          : "emerald";
  const reentryCommLabel = reentryCommBlackout
    ? "COMM BLACKOUT"
    : reentry?.splashedDown || phase === "SPLASHDOWN"
      ? "USS HORNET"
      : reentry && (reentry.drogueDeployed || reentry.mainChutesDeployed)
        ? `HRNT ${formatHudDistance(reentry.rangeToHornetM)}`
        : reentry?.smJettisoned
          ? "CM-107 SOLO"
          : "S-BAND AOS";
  const launchQKpa = launch ? launch.aero.dynamicPressurePa / 1000 : 0;
  const launchHighQ = launch !== null && launchQKpa >= 25;
  const launchStageTone = !launch ? "muted" : launch.activeStage === 4 ? "emerald" : "amber";
  const launchGTone = !launch
    ? "muted"
    : launchHighQ || launch.axialGLoad >= 3.5
      ? "amber"
      : launch.activeStage === 4
        ? "emerald"
        : "cyan";

  return (
    <header className="obs-topbar" aria-label="Mission Command and Transport Ribbon">
      {/* Row 1: Identity, Stage Switcher, Phase, Clocks, Status, Dock Controls */}
      <div className="obs-topbar-row obs-topbar-row--primary">
        <div className="obs-topbar-group">
          <button
            type="button"
            className={`obs-btn obs-btn--dock ${leftDockOpen ? "is-active" : ""}`}
            onClick={onToggleLeftDock}
            aria-pressed={leftDockOpen}
            {...explain(
              "dock-left",
              () => buildDockTogglePopup("left", leftDockOpen, activeStage),
              "bottom"
            )}
          >
            DECK
          </button>

          <div
            className="obs-brand"
            {...explain(
              "rom-badge",
              () => buildRomBadgePopup(romName, romVersion, activeStage, lvdc),
              "bottom"
            )}
          >
            <span className="obs-brand-mark perilune-title" data-testid="brand-mark">
              {stageMeta.brandTitle}
            </span>
            <span className="obs-rom-badge">{romName ?? "AGC ROM INIT"}</span>
          </div>

          <div
            className="obs-seg obs-stage-switch"
            role="group"
            aria-label="Mission Stage Switcher"
          >
            {MISSION_STAGES.map((stage) => {
              const active = activeStage === stage.id;
              return (
                <button
                  key={stage.id}
                  type="button"
                  className={`obs-btn obs-btn--seg ${active ? stage.accentClass : ""}`}
                  onClick={() => onSelectStage(stage.id)}
                  aria-pressed={active}
                  data-testid={`stage-toggle-${stage.id}`}
                  {...explain(
                    `stage-${stage.id}`,
                    () => buildStageSwitchPopup(stage.id, activeStage),
                    "bottom"
                  )}
                >
                  {stage.label}
                </button>
              );
            })}
          </div>

          <span
            className={`obs-pill obs-pill--${phaseTone}`}
            data-testid="phase-pill"
            {...explain("phase-pill", () => buildPhasePopup(phase), "bottom")}
          >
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
              data-testid="mode-toggle-auto"
              {...explain(
                "mode-auto",
                () => buildOperationModePopup("AUTO", operationMode, activeStage),
                "bottom"
              )}
            >
              AUTO
            </button>
            <button
              type="button"
              className={`obs-btn obs-btn--seg ${operationMode === "MANUAL" ? "is-active-manual" : ""}`}
              onClick={() => onOperationModeChange("MANUAL")}
              aria-pressed={operationMode === "MANUAL"}
              data-testid="mode-toggle-manual"
              {...explain(
                "mode-manual",
                () => buildOperationModePopup("MANUAL", operationMode, activeStage),
                "bottom"
              )}
            >
              MANUAL
            </button>
          </div>

          {lvdc && lvdcBadge && (
            <span
              className={`obs-pill obs-pill--${lvdcBadge.tone}`}
              data-testid="lvdc-authority-badge"
              aria-live="polite"
              {...explain(
                "lvdc-authority",
                () => buildLvdcAuthorityPopup(lvdc, activeStage, cislunar),
                "bottom"
              )}
            >
              {lvdcBadge.label}
            </span>
          )}
        </div>

        <div className="obs-topbar-group obs-topbar-group--clocks">
          <div
            className="obs-clock"
            {...explain("clock-get", () => buildClockPopup("GET", snapshot, activeStage), "bottom")}
          >
            <span className="obs-clock-label">GET</span>
            <span className="obs-clock-val" data-testid="clock-get">
              {snapshot ? formatGet(snapshot.vehicle.getSec) : "---:--:--"}
            </span>
          </div>
          <div
            className="obs-clock"
            {...explain("clock-met", () => buildClockPopup("MET", snapshot, activeStage), "bottom")}
          >
            <span className="obs-clock-label">MET</span>
            <span className="obs-clock-val" data-testid="clock-met">
              {snapshot ? formatMet(snapshot.vehicle.missionTimeSec) : "T+--:--.-"}
            </span>
          </div>

          {showLaunchTelemetry ? (
            <>
              <span
                className={`obs-pill obs-pill--${launchStageTone}`}
                data-testid="launch-stage-badge"
                aria-live="polite"
                {...explain(
                  "launch-stage-badge",
                  () => buildLaunchStageBadgePopup(launch, snapshot),
                  "bottom"
                )}
              >
                {formatLaunchStageBadge(launch, snapshot?.vehicle.altitudeM ?? 0)}
              </span>

              <span
                className={`obs-pill obs-pill--${launchGTone}`}
                data-testid="launch-gload-badge"
                {...explain("launch-gload-badge", () => buildLaunchGLoadPopup(launch), "bottom")}
              >
                {launch
                  ? launchHighQ
                    ? `MAX-Q · ${launch.axialGLoad.toFixed(1)} G`
                    : `${launch.axialGLoad.toFixed(1)} G`
                  : "1.0 G"}
              </span>
            </>
          ) : showCislunarTelemetry ? (
            <>
              <span
                className={`obs-pill obs-pill--${cislunarStatusTone}`}
                data-testid="cislunar-status-badge"
                aria-live="polite"
                {...explain(
                  "cislunar-status-badge",
                  () => buildCislunarStatusBadgePopup(phase, cislunar, snapshot?.vehicle ?? null),
                  "bottom"
                )}
              >
                {formatCislunarStatusBadge(phase, cislunar, Boolean(snapshot?.vehicle.dps.ignited))}
              </span>

              <span
                className={`obs-pill obs-pill--${cislunarSoiTone}`}
                data-testid="cislunar-soi-badge"
                {...explain(
                  "cislunar-soi-badge",
                  () => buildCislunarSoiBadgePopup(cislunar),
                  "bottom"
                )}
              >
                {cislunar?.losBehindMoon
                  ? "LOS"
                  : cislunar?.dominantBody === "MOON"
                    ? "LUNAR SOI"
                    : "EARTH SOI"}
              </span>
            </>
          ) : showAscentTelemetry ? (
            <>
              <span
                className={`obs-pill obs-pill--${ascentStatusTone}`}
                data-testid="ascent-status-badge"
                aria-live="polite"
                {...explain(
                  "ascent-status-badge",
                  () => buildAscentStatusBadgePopup(phase, ascent),
                  "bottom"
                )}
              >
                {formatAscentStatusBadge(phase, ascent)}
              </span>

              <span
                className={`obs-pill obs-pill--${ascentRadarTone}`}
                data-testid="ascent-radar-badge"
                {...explain(
                  "ascent-radar-badge",
                  () => buildAscentRadarBadgePopup(ascent),
                  "bottom"
                )}
              >
                {ascent?.docked ? "CSM MATED" : ascent?.radarLocked ? "RR LOCK" : "RR SEARCH"}
              </span>
            </>
          ) : showReentryTelemetry ? (
            <>
              <span
                className={`obs-pill obs-pill--${reentryStatusTone}`}
                data-testid="reentry-status-badge"
                aria-live="polite"
                {...explain(
                  "reentry-status-badge",
                  () => buildReentryStatusBadgePopup(phase, reentry),
                  "bottom"
                )}
              >
                {formatReentryStatusBadge(phase, reentry)}
              </span>

              <span
                className={`obs-pill obs-pill--${reentryCommTone} ${reentryCommBlackout ? "obs-pill--blackout-flash" : ""}`}
                data-testid="reentry-comm-badge"
                aria-live="polite"
                {...explain(
                  "reentry-comm-badge",
                  () => buildReentryCommBadgePopup(phase, reentry),
                  "bottom"
                )}
              >
                {reentryCommLabel}
              </span>
            </>
          ) : (
            <>
              <span
                className={`obs-annunciator obs-annunciator--contact ${contactLight ? "is-lit" : ""}`}
                data-testid="contact-light"
                aria-live="polite"
                {...explain(
                  "contact-light",
                  () => buildContactLightPopup(contactLight, touchdownStatus),
                  "bottom"
                )}
              >
                CONTACT LIGHT
              </span>

              <span
                className={`obs-pill obs-pill--${touchdownTone}`}
                data-testid="touchdown-status"
                {...explain(
                  "touchdown-status",
                  () => buildTouchdownStatusPopup(touchdownStatus, snapshot?.vehicle ?? null),
                  "bottom"
                )}
              >
                {formatTouchdownStatus(touchdownStatus)}
              </span>
            </>
          )}
        </div>

        <div className="obs-topbar-group obs-topbar-group--right">
          <div className="obs-seg" role="group" aria-label="Camera Presets">
            {stageCameras.map((cam) => (
              <button
                key={cam.mode}
                type="button"
                className={`obs-btn obs-btn--seg ${cameraMode === cam.mode ? "is-active" : ""}`}
                onClick={() => onCameraModeChange(cam.mode)}
                aria-pressed={cameraMode === cam.mode}
                {...explain(
                  `cam-${cam.mode}`,
                  () => buildCameraPopup(cam, cameraMode, activeStage),
                  "bottom"
                )}
              >
                {cam.label}
              </button>
            ))}
          </div>

          <div className="obs-popover-anchor" ref={layersPopoverRef}>
            <button
              type="button"
              className={`obs-btn obs-btn--layers ${overlayOpen ? "is-active" : ""}`}
              onClick={() => setOpenPopover((prev) => (prev === "layers" ? null : "layers"))}
              aria-expanded={overlayOpen}
              aria-haspopup="dialog"
              {...explain(
                "layers-btn",
                () => buildLayersButtonPopup(activeOverlayCount, stageOverlays.length, overlayOpen),
                "bottom"
              )}
            >
              LAYERS {activeOverlayCount}/{stageOverlays.length}
            </button>
            {overlayOpen && (
              <div className="obs-popover" role="dialog" aria-label="Vector Overlay Layers">
                <div className="obs-popover-title perilune-heading">VECTOR OVERLAYS</div>
                <div className="obs-popover-list" role="group" aria-label="Overlay Layer Toggles">
                  {stageOverlays.map((item) => {
                    const enabled = overlays[item.key];
                    return (
                      <label
                        key={item.key}
                        className="obs-check-row"
                        {...explain(
                          `overlay-${item.key}`,
                          () => buildOverlayItemPopup(item.key, item.label, enabled, activeStage),
                          "left"
                        )}
                      >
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

          <div className="obs-popover-anchor" ref={graphicsPopoverRef}>
            <button
              type="button"
              className={`obs-btn obs-btn--gfx obs-btn--gfx-${graphicsMode.toLowerCase()} ${graphicsOpen ? "is-active" : ""}`}
              onClick={() => setOpenPopover((prev) => (prev === "graphics" ? null : "graphics"))}
              aria-expanded={graphicsOpen}
              aria-haspopup="dialog"
              data-testid="btn-graphics"
              {...explain(
                "graphics-btn",
                () => buildGraphicsButtonPopup(graphics, graphicsOpen),
                graphicsOpen ? "left" : "bottom"
              )}
            >
              GFX {enabledGraphicsCount}/{GRAPHICS_SETTING_ITEMS.length}
            </button>
            {graphicsOpen && (
              <div
                className="obs-popover obs-gfx-popover"
                role="dialog"
                aria-label="Render Engine Graphics Settings"
                data-testid="graphics-popover"
              >
                <div className="obs-gfx-header">
                  <span className="obs-popover-title perilune-heading">RENDER ENGINE · GFX</span>
                  <span
                    className={`obs-gfx-badge obs-gfx-badge--${graphicsBadgeTone}`}
                    data-testid="gfx-mode-badge"
                  >
                    {graphicsMode}
                  </span>
                </div>

                <div className="obs-gfx-preset-row" role="group" aria-label="Graphics A/B Presets">
                  <button
                    type="button"
                    className={`obs-btn obs-btn--xs obs-gfx-preset-btn ${graphicsMode === "ULTRA" ? "obs-btn--emerald is-selected" : ""}`}
                    aria-pressed={graphicsMode === "ULTRA"}
                    onClick={() => onSelectGraphicsPreset?.("ULTRA")}
                    data-testid="btn-gfx-ultra"
                    {...explain(
                      "gfx-preset-ultra",
                      () => buildGraphicsPresetPopup("ULTRA", graphicsMode),
                      "left"
                    )}
                  >
                    ULTRA (ALL ON)
                  </button>
                  <button
                    type="button"
                    className={`obs-btn obs-btn--xs obs-gfx-preset-btn ${graphicsMode === "CLASSIC" ? "obs-btn--amber is-selected" : ""}`}
                    aria-pressed={graphicsMode === "CLASSIC"}
                    onClick={() => onSelectGraphicsPreset?.("CLASSIC")}
                    data-testid="btn-gfx-classic"
                    {...explain(
                      "gfx-preset-classic",
                      () => buildGraphicsPresetPopup("CLASSIC", graphicsMode),
                      "left"
                    )}
                  >
                    CLASSIC (WIREFRAME)
                  </button>
                </div>

                <div
                  className="obs-popover-list obs-gfx-list"
                  role="group"
                  aria-label="Graphics Feature Toggles"
                >
                  {GRAPHICS_SETTING_ITEMS.map((item) => {
                    const enabled = graphics[item.key];
                    return (
                      <button
                        key={item.key}
                        type="button"
                        role="switch"
                        aria-checked={enabled}
                        className={`obs-gfx-item ${enabled ? "is-on" : ""}`}
                        onClick={() => onToggleGraphics?.(item.key)}
                        data-testid={`gfx-toggle-${item.key}`}
                        {...explain(
                          `gfx-${item.key}`,
                          () => buildGraphicsItemPopup(item.key, enabled),
                          "left"
                        )}
                      >
                        <span className="obs-gfx-led" aria-hidden="true" />
                        <span className="obs-gfx-item-body">
                          <span className="obs-gfx-item-label">{item.label}</span>
                          <span className="obs-gfx-item-sub">{item.subtitle}</span>
                        </span>
                      </button>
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
            aria-pressed={rightDockOpen}
            {...explain(
              "dock-right",
              () => buildDockTogglePopup("right", rightDockOpen, activeStage),
              "bottom"
            )}
          >
            CORE
          </button>

          <button
            type="button"
            className="obs-btn obs-btn--learn"
            onClick={onOpenLearn}
            data-testid="btn-learn"
            {...explain("btn-learn", () => buildLearnButtonPopup(activeStage), "bottom")}
          >
            LEARN
          </button>

          <button
            type="button"
            className="obs-btn obs-btn--help"
            onClick={onOpenHelp}
            aria-label="Help"
            data-testid="btn-help"
            {...explain("btn-help", buildHelpButtonPopup, "bottom")}
          >
            ?
          </button>
        </div>
      </div>

      {/* Row 2: Scenario Presets & Transport Controls */}
      <div className="obs-topbar-row obs-topbar-row--controls">
        <div className="obs-topbar-group" role="group" aria-label="Scenario Presets">
          {mission && (
            <span
              className={`obs-pill ${mission.continuousMission ? "obs-pill--emerald" : "obs-pill--cyan"}`}
              data-testid="continuous-mission-badge"
              {...explain(
                "continuous-mission",
                () => buildContinuousMissionBadgePopup(mission, activeStage),
                "bottom"
              )}
            >
              {mission.continuousMission ? "FULL MISSION" : "CONTINUOUS"}
            </span>
          )}
          <span className="obs-micro-label">PRESET</span>
          <div className="obs-seg">
            {stagePresets.map((preset) => (
              <button
                key={preset}
                type="button"
                className={`obs-btn obs-btn--seg ${activePreset === preset ? "is-active" : ""}`}
                onClick={() => onSelectPreset(preset)}
                aria-pressed={activePreset === preset}
                data-testid={`preset-${preset}`}
                {...explain(
                  `preset-${preset}`,
                  () => buildPresetPopup(preset, activePreset),
                  "bottom"
                )}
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
            data-testid="btn-play-pause"
            {...explain(
              "btn-play-pause",
              () => buildTransportPopup("PLAY_PAUSE", snapshot, activeStage),
              "bottom"
            )}
          >
            {paused ? "▶ PLAY" : "❚❚ PAUSE"}
          </button>

          <button
            type="button"
            className="obs-btn"
            onClick={() => onCommand({ type: "STEP_SINGLE_CYCLE" })}
            data-testid="btn-step-cycle"
            {...explain(
              "btn-step-cycle",
              () => buildTransportPopup("STEP_CYCLE", snapshot),
              "bottom"
            )}
          >
            STEP 1 CYC
          </button>

          <button
            type="button"
            className="obs-btn"
            onClick={() => onCommand({ type: "STEP_FRAME", dtSec: 1 / 60 })}
            data-testid="btn-step-frame"
            {...explain(
              "btn-step-frame",
              () => buildTransportPopup("STEP_FRAME", snapshot),
              "bottom"
            )}
          >
            STEP FRM
          </button>

          <div className="obs-seg" role="group" aria-label="Time Scale">
            <button
              type="button"
              className={`obs-btn obs-btn--seg obs-btn--auto-warp ${autoTimeScale ? "is-active-auto" : ""}`}
              onClick={() => onCommand({ type: "SET_AUTO_TIME_SCALE", enabled: true })}
              aria-pressed={autoTimeScale}
              data-testid="btn-time-scale-auto"
              {...explain(
                "btn-auto-warp",
                () => buildTransportPopup("AUTO_WARP", snapshot),
                "bottom"
              )}
            >
              {autoTimeScale ? `AUTO ${formatAutoScale(timeScale)}` : "AUTO"}
            </button>
            {stageTimeScales.map((scale) => {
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
                  {...explain(
                    `scale-${scale}`,
                    () => buildTimeScalePopup(scale, timeScale, autoTimeScale),
                    "bottom"
                  )}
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
            data-testid="btn-reset"
            {...explain(
              "btn-reset",
              () => buildTransportPopup("RESET", snapshot, activeStage),
              "bottom"
            )}
          >
            RESET
          </button>
        </div>

        <div className="obs-topbar-group obs-audio-group" role="group" aria-label="Audio Controls">
          <button
            type="button"
            className={`obs-btn obs-btn--xs ${!soundState.muted && soundState.unlocked ? "is-active" : ""}`}
            onClick={onToggleMute}
            data-testid="btn-audio-mute"
            {...explain("audio-master", () => buildAudioPopup("MASTER", soundState), "bottom")}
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
            data-testid="btn-audio-music"
            {...explain("audio-bgm", () => buildAudioPopup("BGM", soundState), "bottom")}
          >
            BGM
          </button>
          <button
            type="button"
            className={`obs-btn obs-btn--xxs ${soundState.sfxEnabled && !soundState.muted ? "is-active" : ""}`}
            onClick={onToggleSfx}
            aria-pressed={soundState.sfxEnabled}
            data-testid="btn-audio-sfx"
            {...explain("audio-sfx", () => buildAudioPopup("SFX", soundState), "bottom")}
          >
            SFX
          </button>
        </div>

        {snapshot && (
          <div
            className="obs-topbar-group obs-topbar-perf"
            {...explain("topbar-perf", () => buildPerfPopup(snapshot), "bottom")}
          >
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
