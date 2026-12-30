import { Suspense, lazy, useCallback, useEffect, useRef, useState } from "react";
import { flushSync } from "react-dom";
import { PeriluneSoundEngine, type SoundEngineState } from "./audio";
import {
  CISLUNAR_LOI_STAGE,
  CLASSIC_GRAPHICS_SETTINGS,
  DEFAULT_PERTURBATIONS,
  DEFAULT_STAGE_ID,
  LAUNCH_TLI_STAGE,
  LUNAR_ASCENT_RENDEZVOUS_STAGE,
  POWERED_DESCENT_STAGE,
  TEI_REENTRY_SPLASHDOWN_STAGE,
  TRANQUILITY_TERRAIN_META,
  ZERO_VEC3,
  createDefaultGraphicsSettings,
  getDefaultPresetForStage,
  type CameraMode,
  type CameraState,
  type DskyKey,
  type FlightComputerId,
  type GraphicsSettings,
  type MapFocusTarget,
  type MissionStageId,
  type ObservatorySnapshot,
  type OperationMode,
  type ReferenceFrameId,
  type RenderOverlayFlags,
  type SimCommand,
  type SimScenarioPreset,
  type TerrainPatchMeta,
  type VectorRendererHandle,
  type WorkerToUiMessage,
} from "./contracts";
import { createDefaultOverlayFlags } from "./renderer";
import {
  AgcInspector,
  ControlPanel,
  CrewBanner,
  DESKTOP_TOUR,
  DskyPanel,
  FdaiBall,
  FlightStatsBar,
  GuidanceInspector,
  HelpModal,
  MAP_FOCUS_TARGETS,
  MapFocusBar,
  ObservatoryPopupProvider,
  PHONE_TOUR,
  PhoneShell,
  ScaleBar,
  SplashScreen,
  TopBar,
  VehicleInspector,
  ViewportCanvas,
  KeyGuideStrip,
  MessageNotice,
  MessagesPanel,
  UnreadBadge,
  computeRecommendedCameraForMissionState,
  createWorkerSimClient,
  getStageUiMeta,
  hideIntroPermanently,
  isEciMapAvailable,
  isIntroHidden,
  loadGraphicsSettings,
  saveGraphicsSettings,
  startGuidedTour,
  useExplain,
  useMessageNews,
  usePhoneLayout,
  type GraphicsPresetChoice,
  type InspectorTab,
  type PhonePanel,
  type SimClient,
} from "./ui";
import { buildInspectorTabPopup } from "./ui/popupContentTopBar";
import { dockingProgram } from "./ui/dockingProgram";

export interface AppProps {
  /** Optional injected SimClient for headless / unit testing. */
  simClient?: SimClient;
  /** Optional injected WebGL2 renderer factory for testing. */
  rendererFactory?: (canvas: HTMLCanvasElement) => VectorRendererHandle;
}

/** What to put back when the tour ends. */
interface TourSession {
  phone: boolean;
  wasPaused: boolean;
  leftDockOpen: boolean;
  rightDockOpen: boolean;
  inspectorTab: InspectorTab;
  phonePanel: PhonePanel | null;
}

const CAMERA_KEY_MAP: Readonly<Record<string, CameraMode>> = {
  "1": "CHASE_ORBIT",
  "2": "COCKPIT_LPD",
  "3": "SURFACE_TRACK",
  "4": "RADAR_BEAM",
  "5": "FREE_ORBIT",
};

function isEditableElement(target: EventTarget | null): boolean {
  if (!(target instanceof HTMLElement)) {
    return false;
  }
  const tag = target.tagName;
  return tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT" || target.isContentEditable;
}

const HUD_INTERACTIVE_TAB_GUARD_SELECTOR =
  'button, a[href], summary, [tabindex], [role="tab"], [role="switch"], [role="button"], .obs-topbar, .obs-dock, .obs-map-focus-bar, .obs-phone-header, .obs-phone-transport, .obs-phone-sheet, .obs-phone-tabs';

function isInteractiveHudControl(target: EventTarget | null): boolean {
  return (
    target instanceof HTMLElement && target.closest(HUD_INTERACTIVE_TAB_GUARD_SELECTOR) !== null
  );
}

const HUD_THROTTLE_MS = 80; // ~12.5 Hz React DOM telemetry updates (WebGL2 runs unthrottled)

function InspectorTabBar({
  inspectorTab,
  stageId,
  unread,
  onSelect,
}: {
  inspectorTab: InspectorTab;
  stageId: MissionStageId;
  unread: number;
  onSelect: (tab: InspectorTab) => void;
}) {
  const explain = useExplain();
  return (
    <nav className="obs-tab-bar" role="tablist" aria-label="Inspector Tabs">
      <button
        type="button"
        role="tab"
        aria-selected={inspectorTab === "AGC"}
        className={`obs-tab ${inspectorTab === "AGC" ? "is-active" : ""}`}
        onClick={() => onSelect("AGC")}
        data-testid="tab-agc"
        {...explain("tab-agc", () => buildInspectorTabPopup("AGC", inspectorTab, stageId), "left")}
      >
        AGC CORE
      </button>
      <button
        type="button"
        role="tab"
        aria-selected={inspectorTab === "GUIDANCE"}
        className={`obs-tab ${inspectorTab === "GUIDANCE" ? "is-active" : ""}`}
        onClick={() => onSelect("GUIDANCE")}
        data-testid="tab-guidance"
        {...explain(
          "tab-guidance",
          () => buildInspectorTabPopup("GUIDANCE", inspectorTab, stageId),
          "left"
        )}
      >
        GUIDANCE
      </button>
      <button
        type="button"
        role="tab"
        aria-selected={inspectorTab === "VEHICLE"}
        className={`obs-tab ${inspectorTab === "VEHICLE" ? "is-active" : ""}`}
        onClick={() => onSelect("VEHICLE")}
        data-testid="tab-vehicle"
        {...explain(
          "tab-vehicle",
          () => buildInspectorTabPopup("VEHICLE", inspectorTab, stageId),
          "left"
        )}
      >
        VEHICLE
      </button>
      <button
        type="button"
        role="tab"
        aria-selected={inspectorTab === "MESSAGES"}
        className={`obs-tab ${inspectorTab === "MESSAGES" ? "is-active" : ""}`}
        onClick={() => onSelect("MESSAGES")}
        data-testid="tab-messages"
        {...explain(
          "tab-messages",
          () => buildInspectorTabPopup("MESSAGES", inspectorTab, stageId),
          "left"
        )}
      >
        MESSAGES
        <UnreadBadge count={unread} />
      </button>
    </nav>
  );
}

const LazyMissionWhiteboardModal = lazy(() => import("./ui/learning/MissionWhiteboardModal"));

const DEFAULT_STAGE_META = getStageUiMeta(DEFAULT_STAGE_ID);

const STAGE_DESCRIPTOR_LIST = [
  LAUNCH_TLI_STAGE,
  CISLUNAR_LOI_STAGE,
  POWERED_DESCENT_STAGE,
  LUNAR_ASCENT_RENDEZVOUS_STAGE,
  TEI_REENTRY_SPLASHDOWN_STAGE,
] as const;

function findStageForPreset(preset: SimScenarioPreset): MissionStageId | null {
  for (const stage of STAGE_DESCRIPTOR_LIST) {
    if (stage.presets.includes(preset)) {
      return stage.id;
    }
  }
  return null;
}

function fallbackRomNameForComputer(computer: FlightComputerId, stageId?: MissionStageId): string {
  switch (computer) {
    case "LVDC":
      return "COLOSSUS-249-SATURN";
    case "CMC_COLOSSUS":
      return stageId === "TEI_REENTRY_SPLASHDOWN" ? "COLOSSUS-249-RETURN" : "COLOSSUS-249";
    case "LGC_LUMINARY":
      return "LUMINARY-099-PERILUNE";
  }
}

export function App({ simClient: injectedClient, rendererFactory }: AppProps) {
  const [romName, setRomName] = useState<string | null>(null);
  const [romStageId, setRomStageId] = useState<MissionStageId | null>(null);
  const [romVersion, setRomVersion] = useState<string | null>(null);
  const [terrainMeta, setTerrainMeta] = useState<TerrainPatchMeta | null>(null);
  const [snapshot, setSnapshot] = useState<ObservatorySnapshot | null>(null);
  const [workerError, setWorkerError] = useState<string | null>(null);

  const [activeStage, setActiveStage] = useState<MissionStageId>(DEFAULT_STAGE_ID);
  const [activePreset, setActivePreset] = useState<SimScenarioPreset>(() =>
    getDefaultPresetForStage(DEFAULT_STAGE_ID)
  );
  const [operationMode, setOperationMode] = useState<OperationMode>("AUTO");
  const [highlightedDskyKey, setHighlightedDskyKey] = useState<DskyKey | null>(null);
  const [soundState, setSoundState] = useState<SoundEngineState>({
    muted: false,
    unlocked: false,
    musicEnabled: true,
    sfxEnabled: true,
    activeStage: DEFAULT_STAGE_META.initialSoundTrackId,
    activeTrackTitle: DEFAULT_STAGE_META.initialSoundTrackTitle,
    activeRigLayers: [],
  });
  const [cameraMode, setCameraMode] = useState<CameraMode>("CHASE_ORBIT");
  const [mapFocus, setMapFocus] = useState<MapFocusTarget>("SYSTEM");
  const [cameraHud, setCameraHud] = useState<{
    state: CameraState;
    viewportHeightPx: number;
  } | null>(null);
  const [overlays, setOverlays] = useState<RenderOverlayFlags>(() => createDefaultOverlayFlags());
  const [graphics, setGraphics] = useState<GraphicsSettings>(() => loadGraphicsSettings());
  const [leftDockOpen, setLeftDockOpen] = useState(true);
  const [rightDockOpen, setRightDockOpen] = useState(true);
  const phone = usePhoneLayout();
  const [phonePanel, setPhonePanel] = useState<PhonePanel | null>(null);
  const [inspectorTab, setInspectorTab] = useState<InspectorTab>("AGC");
  const [dialog, setDialog] = useState<"SPLASH" | "HELP" | "LEARN" | null>(() =>
    isIntroHidden() ? null : "SPLASH"
  );
  const [tour, setTour] = useState<TourSession | null>(null);

  const messagesInView = phone
    ? phonePanel === "MESSAGES"
    : rightDockOpen && inspectorTab === "MESSAGES";
  const messageNews = useMessageNews(snapshot?.received, messagesInView);

  const clientRef = useRef<SimClient | null>(null);
  const rendererHandleRef = useRef<VectorRendererHandle | null>(null);
  const soundRef = useRef<PeriluneSoundEngine | null>(null);
  const pausedRef = useRef(true);
  const shortcutsOffRef = useRef(false);
  const operationModeRef = useRef<OperationMode>("AUTO");
  const activeStageRef = useRef<MissionStageId>(DEFAULT_STAGE_ID);
  const pendingStageSwitchRef = useRef<MissionStageId | null>(null);
  const lastAutoCameraRegimeRef = useRef<string | null>(null);
  const userPinnedPhaseRef = useRef<string | null>(null);
  const currentPhaseKeyRef = useRef<string | null>(null);
  const cameraModeRef = useRef<CameraMode>("CHASE_ORBIT");
  const mapFocusRef = useRef<MapFocusTarget>("SYSTEM");
  const keyFlashTimerRef = useRef<number | null>(null);
  const lastHudCommitMsRef = useRef(0);
  const lastHudSnapRef = useRef<ObservatorySnapshot | null>(null);
  const pendingHudSnapRef = useRef<ObservatorySnapshot | null>(null);
  const hudFlushTimerRef = useRef<number | null>(null);
  const forceNextHudFlushRef = useRef(true);
  const graphicsRef = useRef<GraphicsSettings>(graphics);
  graphicsRef.current = graphics;
  pausedRef.current = snapshot?.paused ?? true;
  operationModeRef.current = operationMode;
  activeStageRef.current = activeStage;
  cameraModeRef.current = cameraMode;
  mapFocusRef.current = mapFocus;
  shortcutsOffRef.current = dialog !== null || tour !== null;

  const handleRendererReady = useCallback((handle: VectorRendererHandle | null) => {
    rendererHandleRef.current = handle;
    if (handle) {
      handle.setGraphicsSettings?.(graphicsRef.current);
      handle.setMapFocus?.(mapFocusRef.current);
      if (pendingHudSnapRef.current) {
        handle.updateSnapshot(pendingHudSnapRef.current);
      }
    }
  }, []);

  const handleUserCameraModeChange = useCallback((mode: CameraMode) => {
    userPinnedPhaseRef.current = currentPhaseKeyRef.current;
    const snap = lastHudSnapRef.current;
    const frameId: ReferenceFrameId | undefined =
      snap && snap.stage.id === activeStageRef.current ? snap.stage.frame.id : undefined;
    if (
      mode === "FREE_ORBIT" &&
      cameraModeRef.current !== "FREE_ORBIT" &&
      isEciMapAvailable(activeStageRef.current, frameId)
    ) {
      mapFocusRef.current = "SYSTEM";
      setMapFocus("SYSTEM");
    }
    cameraModeRef.current = mode;
    setCameraMode(mode);
  }, []);

  const handleSelectMapFocus = useCallback((focus: MapFocusTarget) => {
    userPinnedPhaseRef.current = currentPhaseKeyRef.current;
    mapFocusRef.current = focus;
    setMapFocus(focus);
    if (cameraModeRef.current !== "FREE_ORBIT") {
      cameraModeRef.current = "FREE_ORBIT";
      setCameraMode("FREE_ORBIT");
    }
  }, []);

  const handleCameraChange = useCallback((state: CameraState, viewportHeightPx: number) => {
    setCameraHud({ state, viewportHeightPx });
  }, []);

  // Mount procedural SFX + Voltaflora stage-reactive soundtrack engine
  useEffect(() => {
    const engine = new PeriluneSoundEngine();
    soundRef.current = engine;
    const unsub = engine.subscribe(setSoundState);

    const onFirstGesture = () => {
      engine.unlock();
    };
    window.addEventListener("pointerdown", onFirstGesture, { passive: true });
    window.addEventListener("keydown", onFirstGesture, { passive: true });

    return () => {
      window.removeEventListener("pointerdown", onFirstGesture);
      window.removeEventListener("keydown", onFirstGesture);
      unsub();
      engine.dispose();
      soundRef.current = null;
    };
  }, []);

  useEffect(() => {
    const ownClient = !injectedClient;
    const client = injectedClient ?? createWorkerSimClient();
    clientRef.current = client;

    const unsubscribe = client.subscribe((msg: WorkerToUiMessage) => {
      switch (msg.type) {
        case "READY": {
          if (
            pendingStageSwitchRef.current !== null &&
            msg.stage &&
            msg.stage.id !== pendingStageSwitchRef.current
          ) {
            break;
          }
          setRomName(msg.romName);
          setRomVersion(msg.romVersion);
          setTerrainMeta(msg.terrainMeta);
          if (msg.stage) {
            const stage = msg.stage;
            pendingStageSwitchRef.current = null;
            activeStageRef.current = stage.id;
            setRomStageId(stage.id);
            setActiveStage(stage.id);
            setActivePreset((prev) =>
              prev === "FULL_MISSION" ||
              (prev === "LUNAR_ORBIT_DOI" &&
                (stage.id === "CISLUNAR_LOI" ||
                  stage.id === "POWERED_DESCENT" ||
                  stage.id === "LUNAR_ASCENT_RENDEZVOUS" ||
                  stage.id === "TEI_REENTRY_SPLASHDOWN")) ||
              stage.presets.includes(prev)
                ? prev
                : (stage.presets[0] ?? prev)
            );
          } else {
            pendingStageSwitchRef.current = null;
            setRomStageId(null);
          }
          setWorkerError(null);
          break;
        }
        case "SNAPSHOT": {
          const raw = msg.snapshot;
          // Push straight to 60fps WebGL2 canvas & audio with zero React overhead
          rendererHandleRef.current?.updateSnapshot(raw);
          const activeCrewCallout = soundRef.current
            ? soundRef.current.updateFromSnapshot(raw, msg.loaded)
            : raw.activeCrewCallout;
          const snap =
            activeCrewCallout === raw.activeCrewCallout ? raw : { ...raw, activeCrewCallout };
          pendingHudSnapRef.current = snap;

          // Seamlessly synchronize activeStage when continuous mission crosses leg boundaries
          // without sending LOAD_STAGE (while ignoring stale pre-switch frames during manual tab click)
          const snapStageId = snap.stage?.id;
          if (snapStageId) {
            if (pendingStageSwitchRef.current !== null) {
              if (snapStageId === pendingStageSwitchRef.current) {
                pendingStageSwitchRef.current = null;
              }
            } else if (snapStageId !== activeStageRef.current) {
              activeStageRef.current = snapStageId;
              setActiveStage(snapStageId);
            }
          }

          const prev = lastHudSnapRef.current;
          const nowMs = performance.now();
          const urgent =
            forceNextHudFlushRef.current ||
            prev === null ||
            snap.paused !== prev.paused ||
            snap.timeScale !== prev.timeScale ||
            snap.autoTimeScale !== prev.autoTimeScale ||
            snap.phase !== prev.phase ||
            snap.activeCrewCallout?.id !== prev.activeCrewCallout?.id ||
            snap.stage?.id !== prev.stage?.id ||
            snap.stage?.maxTimeScale !== prev.stage?.maxTimeScale ||
            snap.stage?.frame.id !== prev.stage?.frame.id ||
            snap.mission?.activeLeg !== prev.mission?.activeLeg ||
            snap.mission?.handoffCount !== prev.mission?.handoffCount ||
            snap.mission?.propellants.lmUndocked !== prev.mission?.propellants.lmUndocked ||
            snap.mission?.propellants.lmStaged !== prev.mission?.propellants.lmStaged ||
            snap.mission?.propellants.smJettisoned !== prev.mission?.propellants.smJettisoned ||
            snap.mission?.smJettisoned !== prev.mission?.smJettisoned ||
            snap.launch?.activeStage !== prev.launch?.activeStage ||
            snap.cislunar?.stackConfig !== prev.cislunar?.stackConfig ||
            snap.cislunar?.dominantBody !== prev.cislunar?.dominantBody ||
            snap.cislunar?.losBehindMoon !== prev.cislunar?.losBehindMoon ||
            snap.cislunar?.lmDocked !== prev.cislunar?.lmDocked ||
            snap.ascent?.staged !== prev.ascent?.staged ||
            snap.ascent?.apsIgnited !== prev.ascent?.apsIgnited ||
            snap.ascent?.radarLocked !== prev.ascent?.radarLocked ||
            snap.ascent?.docked !== prev.ascent?.docked ||
            snap.ascent?.activeManeuver !== prev.ascent?.activeManeuver ||
            snap.reentry?.lmJettisoned !== prev.reentry?.lmJettisoned ||
            snap.reentry?.smJettisoned !== prev.reentry?.smJettisoned ||
            snap.reentry?.spsIgnited !== prev.reentry?.spsIgnited ||
            snap.reentry?.commBlackout !== prev.reentry?.commBlackout ||
            snap.reentry?.drogueDeployed !== prev.reentry?.drogueDeployed ||
            snap.reentry?.mainChutesDeployed !== prev.reentry?.mainChutesDeployed ||
            snap.reentry?.splashedDown !== prev.reentry?.splashedDown ||
            snap.lvdc?.authority !== prev.lvdc?.authority ||
            snap.lvdc?.mode !== prev.lvdc?.mode ||
            snap.controlMode !== prev.controlMode ||
            snap.received?.length !== prev.received?.length ||
            snap.agc.dsky.alarmCode !== prev.agc.dsky.alarmCode ||
            snap.crew.lastKeypress?.seq !== prev.crew.lastKeypress?.seq ||
            snap.vehicle.contactLight !== prev.vehicle.contactLight ||
            snap.vehicle.touchdownStatus !== prev.vehicle.touchdownStatus;

          if (urgent || nowMs - lastHudCommitMsRef.current >= HUD_THROTTLE_MS) {
            if (hudFlushTimerRef.current !== null) {
              window.clearTimeout(hudFlushTimerRef.current);
              hudFlushTimerRef.current = null;
            }
            forceNextHudFlushRef.current = false;
            lastHudCommitMsRef.current = nowMs;
            lastHudSnapRef.current = snap;
            setSnapshot(snap);
          } else if (hudFlushTimerRef.current === null) {
            const waitMs = Math.max(8, HUD_THROTTLE_MS - (nowMs - lastHudCommitMsRef.current));
            hudFlushTimerRef.current = window.setTimeout(() => {
              hudFlushTimerRef.current = null;
              const latest = pendingHudSnapRef.current;
              if (latest) {
                lastHudCommitMsRef.current = performance.now();
                lastHudSnapRef.current = latest;
                setSnapshot(latest);
              }
            }, waitMs);
          }
          break;
        }
        case "ERROR":
          setWorkerError(msg.message);
          break;
      }
    });

    client.send({
      type: "INIT",
      stageId: DEFAULT_STAGE_ID,
      preset: getDefaultPresetForStage(DEFAULT_STAGE_ID),
    });

    return () => {
      if (hudFlushTimerRef.current !== null) {
        window.clearTimeout(hudFlushTimerRef.current);
        hudFlushTimerRef.current = null;
      }
      unsubscribe();
      if (ownClient) {
        client.dispose();
      }
      clientRef.current = null;
    };
  }, [injectedClient]);

  const flashDskyKey = useCallback((key: DskyKey) => {
    if (keyFlashTimerRef.current !== null) {
      window.clearTimeout(keyFlashTimerRef.current);
    }
    setHighlightedDskyKey(key);
    keyFlashTimerRef.current = window.setTimeout(() => {
      setHighlightedDskyKey(null);
      keyFlashTimerRef.current = null;
    }, 360);
  }, []);

  useEffect(() => {
    return () => {
      if (keyFlashTimerRef.current !== null) {
        window.clearTimeout(keyFlashTimerRef.current);
      }
    };
  }, []);

  const sendCommand = useCallback(
    (command: SimCommand) => {
      // Ensure the next snapshot after any discrete user command updates HUD immediately
      if (command.type !== "SET_MANUAL_INPUT") {
        forceNextHudFlushRef.current = true;
      }
      if (command.type === "DSKY_KEY") {
        flashDskyKey(command.key);
        soundRef.current?.playDskyKey(command.key);
      }
      clientRef.current?.send(command);
    },
    [flashDskyKey]
  );

  // Hold the pad while the introduction covers the HUD. Dismissing it also
  // gives the browser the gesture it needs to play the first radio exchange.
  useEffect(() => {
    if (dialog === "SPLASH") sendCommand({ type: "SET_PAUSED", paused: true });
  }, [dialog, sendCommand]);

  const closeDialog = () => {
    if (dialog === "SPLASH") sendCommand({ type: "SET_PAUSED", paused: false });
    setDialog(null);
  };
  const openHelp = () => setDialog("HELP");
  const openLearn = () => setDialog("LEARN");

  const startTour = () => {
    setDialog(null);
    setTour({
      phone,
      wasPaused: dialog !== "SPLASH" && (snapshot?.paused ?? false),
      leftDockOpen,
      rightDockOpen,
      inspectorTab,
      phonePanel,
    });
    setLeftDockOpen(true);
    setRightDockOpen(true);
    setPhonePanel(null);
  };

  useEffect(() => {
    if (!tour) return;
    if (!pausedRef.current) sendCommand({ type: "SET_PAUSED", paused: true });
    const stopTour = startGuidedTour({
      steps: tour.phone ? PHONE_TOUR : DESKTOP_TOUR,
      onBeforeStep: (step) =>
        flushSync(() => {
          if (step.inspectorTab) setInspectorTab(step.inspectorTab);
          setPhonePanel(step.phonePanel ?? null);
        }),
      onEnd: () => setTour(null),
    });
    return () => {
      stopTour();
      setLeftDockOpen(tour.leftDockOpen);
      setRightDockOpen(tour.rightDockOpen);
      setInspectorTab(tour.inspectorTab);
      setPhonePanel(tour.phonePanel);
      if (!tour.wasPaused) sendCommand({ type: "SET_PAUSED", paused: false });
    };
  }, [tour, sendCommand]);

  // The two layouts have different displays, so a tour cannot carry on from one to the other
  useEffect(() => setTour(null), [phone]);

  const handleToggleMute = useCallback(() => {
    const engine = soundRef.current;
    if (!engine) return;
    if (!engine.getState().unlocked) {
      engine.unlock();
      if (engine.getState().muted) {
        engine.setMuted(false);
      }
      return;
    }
    engine.toggleMuted();
  }, []);

  const handleToggleMusic = useCallback(() => {
    const engine = soundRef.current;
    if (!engine) return;
    engine.setMusicEnabled(!engine.getState().musicEnabled);
  }, []);

  const handleToggleSfx = useCallback(() => {
    const engine = soundRef.current;
    if (!engine) return;
    engine.setSfxEnabled(!engine.getState().sfxEnabled);
  }, []);

  const handleOperationModeChange = useCallback(
    (mode: OperationMode) => {
      setOperationMode(mode);
      sendCommand({ type: "SET_OPERATION_MODE", mode });
    },
    [sendCommand]
  );

  // Show and sound the keys the scripted crew presses
  const lastKeypress = snapshot?.crew.lastKeypress ?? null;
  const crewKey = lastKeypress?.by === "CREW" ? lastKeypress.key : null;
  const crewKeySeq = lastKeypress?.by === "CREW" ? lastKeypress.seq : null;
  useEffect(() => {
    if (crewKey === null || crewKeySeq === null) return;
    flashDskyKey(crewKey);
    soundRef.current?.playDskyKey(crewKey);
  }, [crewKey, crewKeySeq, flashDskyKey]);

  // KSP-style automatic CHASE <-> MAP camera switching on regime transitions,
  // preserving full user override at stage:phase:frame granularity.
  useEffect(() => {
    if (!snapshot) {
      return;
    }
    const snapStageId = snapshot.stage.id;
    if (
      snapStageId !== activeStageRef.current ||
      (pendingStageSwitchRef.current !== null && snapStageId !== pendingStageSwitchRef.current)
    ) {
      return;
    }
    const phaseKey = `${snapStageId}:${snapshot.phase}:${snapshot.stage.frame.id}`;
    if (phaseKey !== currentPhaseKeyRef.current) {
      userPinnedPhaseRef.current = null;
      currentPhaseKeyRef.current = phaseKey;
    }
    const rec = computeRecommendedCameraForMissionState(
      snapStageId,
      snapshot.phase,
      snapshot.timeScale,
      snapshot.stage.frame.id
    );
    if (rec.regimeKey !== lastAutoCameraRegimeRef.current) {
      lastAutoCameraRegimeRef.current = rec.regimeKey;
      if (userPinnedPhaseRef.current !== phaseKey) {
        cameraModeRef.current = rec.mode;
        setCameraMode(rec.mode);
        if (rec.mode === "FREE_ORBIT" && rec.mapFocus) {
          mapFocusRef.current = rec.mapFocus;
          setMapFocus(rec.mapFocus);
        }
      }
    }
  }, [snapshot]);

  /** A leg loads as a new simulation, which starts in AUTO whatever the page shows. */
  const loadStage = useCallback(
    (stageId: MissionStageId, preset: SimScenarioPreset) => {
      sendCommand({ type: "LOAD_STAGE", stageId, preset });
      if (operationModeRef.current === "MANUAL") {
        sendCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
      }
    },
    [sendCommand]
  );

  const handleSelectStage = useCallback(
    (stageId: MissionStageId) => {
      const preset = getDefaultPresetForStage(stageId);
      userPinnedPhaseRef.current = null;
      lastAutoCameraRegimeRef.current = null;
      currentPhaseKeyRef.current = null;
      pendingStageSwitchRef.current = stageId;
      activeStageRef.current = stageId;
      setActiveStage(stageId);
      setActivePreset(preset);
      loadStage(stageId, preset);
    },
    [loadStage]
  );

  const handleSelectPreset = useCallback(
    (preset: SimScenarioPreset) => {
      userPinnedPhaseRef.current = null;
      lastAutoCameraRegimeRef.current = null;
      const targetStage = findStageForPreset(preset);
      if (targetStage && targetStage !== activeStageRef.current) {
        currentPhaseKeyRef.current = null;
        pendingStageSwitchRef.current = targetStage;
        activeStageRef.current = targetStage;
        setActiveStage(targetStage);
        setActivePreset(preset);
        loadStage(targetStage, preset);
        return;
      }
      setActivePreset(preset);
      sendCommand({ type: "LOAD_PRESET", preset });
    },
    [loadStage, sendCommand]
  );

  const handleToggleOverlay = useCallback((key: keyof RenderOverlayFlags) => {
    setOverlays((prev) => ({ ...prev, [key]: !prev[key] }));
  }, []);

  const handleToggleGraphics = useCallback((key: keyof GraphicsSettings) => {
    setGraphics((prev) => {
      const next: GraphicsSettings = { ...prev, [key]: !prev[key] };
      saveGraphicsSettings(next);
      return next;
    });
  }, []);

  const handleSelectGraphicsPreset = useCallback((preset: GraphicsPresetChoice) => {
    const next: GraphicsSettings =
      preset === "ULTRA" ? createDefaultGraphicsSettings() : { ...CLASSIC_GRAPHICS_SETTINGS };
    saveGraphicsSettings(next);
    setGraphics(next);
  }, []);

  // Global keyboard shortcuts & manual rotational flight controls (W/S/A/D/Q/E)
  useEffect(() => {
    const pressedKeys = new Set<string>();

    const pushManualRates = () => {
      const pitch = (pressedKeys.has("w") ? 1 : 0) - (pressedKeys.has("s") ? 1 : 0);
      const roll = (pressedKeys.has("d") ? 1 : 0) - (pressedKeys.has("a") ? 1 : 0);
      const yaw = (pressedKeys.has("e") ? 1 : 0) - (pressedKeys.has("q") ? 1 : 0);
      clientRef.current?.send({
        type: "SET_MANUAL_INPUT",
        input: {
          pitchRateCmd: pitch,
          rollRateCmd: roll,
          yawRateCmd: yaw,
        },
      });
    };

    const isFlightKey = (k: string): boolean =>
      k === "w" || k === "s" || k === "a" || k === "d" || k === "q" || k === "e";

    const onKeyDown = (e: KeyboardEvent) => {
      if (
        shortcutsOffRef.current ||
        e.metaKey ||
        e.ctrlKey ||
        e.altKey ||
        isEditableElement(e.target)
      ) {
        return;
      }

      if (e.code === "Space") {
        e.preventDefault();
        if (!e.repeat) {
          clientRef.current?.send({ type: "SET_PAUSED", paused: !pausedRef.current });
        }
        return;
      }

      if (e.key === ".") {
        e.preventDefault();
        clientRef.current?.send({ type: "STEP_SINGLE_CYCLE" });
        return;
      }

      if (e.key === "[" && !e.repeat) {
        setLeftDockOpen((prev) => !prev);
        return;
      }

      if (e.key === "]" && !e.repeat) {
        setRightDockOpen((prev) => !prev);
        return;
      }

      const cam = CAMERA_KEY_MAP[e.key];
      if (cam && !e.repeat) {
        handleUserCameraModeChange(cam);
        return;
      }

      if ((e.key === "m" || e.key === "M") && !e.repeat) {
        e.preventDefault();
        handleUserCameraModeChange(
          cameraModeRef.current === "FREE_ORBIT" ? "CHASE_ORBIT" : "FREE_ORBIT"
        );
        return;
      }

      if (e.key === "Tab" && cameraModeRef.current === "FREE_ORBIT") {
        const snap = lastHudSnapRef.current;
        const frameId: ReferenceFrameId | undefined =
          snap && snap.stage.id === activeStageRef.current ? snap.stage.frame.id : undefined;
        if (
          !isInteractiveHudControl(e.target) &&
          isEciMapAvailable(activeStageRef.current, frameId) &&
          document.querySelector('[role="dialog"]') === null
        ) {
          e.preventDefault();
          if (!e.repeat) {
            const curIdx = MAP_FOCUS_TARGETS.indexOf(mapFocusRef.current);
            const step = e.shiftKey ? -1 : 1;
            const nextFocus =
              MAP_FOCUS_TARGETS[
                (curIdx + step + MAP_FOCUS_TARGETS.length) % MAP_FOCUS_TARGETS.length
              ];
            handleSelectMapFocus(nextFocus);
          }
          return;
        }
      }

      const lower = e.key.toLowerCase();
      if (operationModeRef.current === "MANUAL" && isFlightKey(lower) && !pressedKeys.has(lower)) {
        pressedKeys.add(lower);
        pushManualRates();
      }
    };

    const onKeyUp = (e: KeyboardEvent) => {
      const lower = e.key.toLowerCase();
      if (isFlightKey(lower) && pressedKeys.has(lower)) {
        pressedKeys.delete(lower);
        pushManualRates();
      }
    };

    const onBlur = () => {
      if (pressedKeys.size > 0) {
        pressedKeys.clear();
        pushManualRates();
      }
    };

    window.addEventListener("keydown", onKeyDown);
    window.addEventListener("keyup", onKeyUp);
    window.addEventListener("blur", onBlur);

    return () => {
      window.removeEventListener("keydown", onKeyDown);
      window.removeEventListener("keyup", onKeyUp);
      window.removeEventListener("blur", onBlur);
    };
  }, [handleSelectMapFocus, handleUserCameraModeChange]);

  const perturbations = snapshot?.perturbations ?? DEFAULT_PERTURBATIONS;
  const controlMode = snapshot?.controlMode ?? "PGNS_AUTO";

  const activeStageMeta = getStageUiMeta(activeStage);
  const activeLaunch = activeStageMeta.capabilities.hasAero ? (snapshot?.launch ?? null) : null;
  const activeCislunar = activeStageMeta.capabilities.hasCislunar
    ? (snapshot?.cislunar ?? null)
    : null;
  const activeAscent = activeStageMeta.capabilities.hasAscent ? (snapshot?.ascent ?? null) : null;
  const activeReentry = activeStageMeta.capabilities.hasReentry
    ? (snapshot?.reentry ?? null)
    : null;
  const activeLvdc =
    (activeStageMeta.capabilities.hasAero || activeStageMeta.capabilities.hasCislunar) &&
    snapshot?.stage.id === activeStage
      ? (snapshot.lvdc ?? null)
      : null;
  const activeVehicle =
    snapshot?.stage.id === activeStage
      ? snapshot.stage.activeVehicle
      : activeStageMeta.descriptor.activeVehicle;
  const effectiveTerrainMeta =
    terrainMeta ??
    (activeStage === "POWERED_DESCENT" || activeStage === "LUNAR_ASCENT_RENDEZVOUS"
      ? TRANQUILITY_TERRAIN_META
      : null);
  const effectiveRomName =
    romName !== null && (romStageId === null || romStageId === activeStage)
      ? romName
      : snapshot?.stage.id === activeStage
        ? fallbackRomNameForComputer(snapshot.stage.flightComputer, activeStage)
        : romName;

  const viewport = (
    <ViewportCanvas
      snapshot={snapshot}
      terrainMeta={effectiveTerrainMeta}
      cameraMode={cameraMode}
      mapFocus={mapFocus}
      overlays={overlays}
      graphics={graphics}
      leftDockOpen={leftDockOpen}
      rightDockOpen={rightDockOpen}
      phone={phone}
      rendererFactory={rendererFactory}
      onRendererReady={handleRendererReady}
      onCameraChange={handleCameraChange}
    />
  );
  const dskyPanel = (
    <DskyPanel
      dsky={snapshot?.agc.dsky ?? null}
      operationMode={operationMode}
      highlightedKey={highlightedDskyKey}
      stageId={activeStage}
      onCommand={sendCommand}
    />
  );
  const fdaiBall = (
    <FdaiBall
      attitude={snapshot?.vehicle.attitude ?? null}
      eulerAnglesRad={snapshot?.vehicle.eulerAnglesRad ?? null}
      imu={snapshot?.vehicle.imu ?? null}
      attitudeErrorDeg={snapshot?.klumpp.attitudeErrorDeg ?? null}
      stageId={activeStage}
      frame={snapshot?.stage?.frame}
    />
  );
  const controlPanel = (
    <ControlPanel
      operationMode={operationMode}
      controlMode={controlMode}
      perturbations={perturbations}
      stick={snapshot?.crew.stick ?? null}
      dps={snapshot?.vehicle.dps ?? null}
      klumpp={snapshot?.klumpp ?? null}
      stageId={activeStage}
      smJettisoned={Boolean(activeReentry?.smJettisoned)}
      engineStopLatched={snapshot?.crew.engineStopLatched}
      dockingProgram={dockingProgram(snapshot)}
      onCommand={sendCommand}
    />
  );
  const flightStats = (
    <FlightStatsBar
      vehicle={snapshot?.vehicle ?? null}
      targetSiteEnuM={effectiveTerrainMeta?.actualTranquilityBaseEnuM ?? ZERO_VEC3}
      frame={snapshot?.stage?.frame}
      launch={activeLaunch}
      cislunar={activeCislunar}
      ascent={activeAscent}
      reentry={activeReentry}
      stageId={activeStage}
      phase={snapshot?.phase}
    />
  );
  const activeFrameId: ReferenceFrameId | undefined =
    snapshot?.stage.id === activeStage ? snapshot.stage.frame.id : undefined;
  const showMapFocusBar =
    cameraMode === "FREE_ORBIT" && isEciMapAvailable(activeStage, activeFrameId);
  const mapFocusBar = showMapFocusBar ? (
    <MapFocusBar
      mapFocus={mapFocus}
      onSelectMapFocus={handleSelectMapFocus}
      onReturnToChase={() => handleUserCameraModeChange("CHASE_ORBIT")}
    />
  ) : null;
  const scaleBar = (
    <ScaleBar
      cameraState={cameraHud?.state ?? null}
      viewportHeightPx={cameraHud?.viewportHeightPx ?? 900}
      altitudeM={snapshot?.vehicle.altitudeM ?? null}
      stageId={activeStage}
      frame={snapshot?.stage?.frame}
    />
  );
  const agcInspector = (
    <AgcInspector
      agc={snapshot?.agc ?? null}
      agcCyclesPerStep={snapshot?.perf.agcCyclesPerStep ?? 0}
    />
  );
  const guidanceInspector = (
    <GuidanceInspector
      dap={snapshot?.dap ?? null}
      klumpp={snapshot?.klumpp ?? null}
      vehicle={snapshot?.vehicle ?? null}
      stageId={activeStage}
      frame={snapshot?.stage?.frame}
      launch={activeLaunch}
      cislunar={activeCislunar}
      ascent={activeAscent}
      reentry={activeReentry}
      lvdc={activeLvdc}
      mission={snapshot?.mission ?? null}
    />
  );
  const vehicleInspector = (
    <VehicleInspector
      vehicle={snapshot?.vehicle ?? null}
      events={snapshot?.events ?? []}
      activeVehicle={activeVehicle}
      stageId={activeStage}
      launch={activeLaunch}
      cislunar={activeCislunar}
      ascent={activeAscent}
      reentry={activeReentry}
      lvdc={activeLvdc}
      mission={snapshot?.mission ?? null}
    />
  );

  const messagesPanel = (
    <MessagesPanel
      snapshot={snapshot}
      operationMode={operationMode}
      onCommand={sendCommand}
      onOpenDsky={phone ? () => setPhonePanel("DSKY") : undefined}
    />
  );
  const messageNotice = (
    <MessageNotice
      notice={messageNews.notice}
      nowSec={snapshot?.vehicle.missionTimeSec ?? 0}
      onDismiss={messageNews.dismiss}
      onRead={() => {
        if (phone) {
          setPhonePanel("MESSAGES");
        } else {
          setRightDockOpen(true);
          setInspectorTab("MESSAGES");
        }
      }}
    />
  );

  const dialogs = (
    <>
      {dialog === "SPLASH" && (
        <SplashScreen
          phone={phone}
          onClose={closeDialog}
          onHidePermanently={() => {
            hideIntroPermanently();
            closeDialog();
          }}
          onTakeTour={startTour}
        />
      )}
      {dialog === "HELP" && (
        <HelpModal phone={phone} onClose={closeDialog} onTakeTour={startTour} />
      )}
      {dialog === "LEARN" && (
        <Suspense
          fallback={
            <div className="obs-whiteboard-loading" role="status">
              LOADING MISSION WHITEBOARD…
            </div>
          }
        >
          <LazyMissionWhiteboardModal snapshot={snapshot} phone={phone} onClose={closeDialog} />
        </Suspense>
      )}
    </>
  );

  if (phone) {
    // Same element position as the desktop tree, so the renderer survives a layout switch
    return (
      <ObservatoryPopupProvider liveRevision={snapshot}>
        <div
          className={`obs-root obs-root--phone ${phonePanel ? "is-sheet-open" : ""}`}
          data-testid="perilune-observatory"
        >
          {viewport}
          <PhoneShell
            romName={effectiveRomName}
            snapshot={snapshot}
            activeStage={activeStage}
            activePreset={activePreset}
            operationMode={operationMode}
            soundState={soundState}
            cameraMode={cameraMode}
            overlays={overlays}
            graphics={graphics}
            workerError={workerError}
            openPanel={phonePanel}
            onOpenPanel={setPhonePanel}
            onDismissError={() => setWorkerError(null)}
            onOpenLearn={openLearn}
            onOpenHelp={openHelp}
            onCommand={sendCommand}
            onSelectStage={handleSelectStage}
            onSelectPreset={handleSelectPreset}
            onOperationModeChange={handleOperationModeChange}
            onToggleMute={handleToggleMute}
            onToggleMusic={handleToggleMusic}
            onToggleSfx={handleToggleSfx}
            onCameraModeChange={handleUserCameraModeChange}
            onToggleOverlay={handleToggleOverlay}
            onToggleGraphics={handleToggleGraphics}
            onSelectGraphicsPreset={handleSelectGraphicsPreset}
            flightStats={flightStats}
            mapFocusBar={mapFocusBar}
            scaleBar={scaleBar}
            dsky={
              <>
                <KeyGuideStrip snapshot={snapshot} operationMode={operationMode} />
                {dskyPanel}
              </>
            }
            messages={messagesPanel}
            messageNotice={messageNotice}
            unreadMessages={messageNews.unread}
            attitude={fdaiBall}
            controls={controlPanel}
            agc={agcInspector}
            guidance={guidanceInspector}
            vehicle={vehicleInspector}
          />
          {dialogs}
        </div>
      </ObservatoryPopupProvider>
    );
  }

  return (
    <ObservatoryPopupProvider liveRevision={snapshot}>
      <div className="obs-root" data-testid="perilune-observatory">
        {/* Full-Viewport Super-HD WebGL2 Wireframe Background */}
        {viewport}

        {/* Floating Observatory HUD Chrome */}
        <div className="obs-hud-layer">
          <TopBar
            romName={effectiveRomName}
            romVersion={romVersion}
            snapshot={snapshot}
            activeStage={activeStage}
            activePreset={activePreset}
            operationMode={operationMode}
            soundState={soundState}
            cameraMode={cameraMode}
            overlays={overlays}
            graphics={graphics}
            leftDockOpen={leftDockOpen}
            rightDockOpen={rightDockOpen}
            onCommand={sendCommand}
            onSelectStage={handleSelectStage}
            onSelectPreset={handleSelectPreset}
            onOperationModeChange={handleOperationModeChange}
            onToggleMute={handleToggleMute}
            onToggleMusic={handleToggleMusic}
            onToggleSfx={handleToggleSfx}
            onCameraModeChange={handleUserCameraModeChange}
            onToggleOverlay={handleToggleOverlay}
            onToggleGraphics={handleToggleGraphics}
            onSelectGraphicsPreset={handleSelectGraphicsPreset}
            onToggleLeftDock={() => setLeftDockOpen((prev) => !prev)}
            onToggleRightDock={() => setRightDockOpen((prev) => !prev)}
            onOpenLearn={openLearn}
            onOpenHelp={openHelp}
          />

          {workerError && (
            <div className="obs-error-banner" role="alert" data-testid="worker-error">
              <span className="obs-error-tag">SIM LINK</span>
              <span className="obs-error-msg">{workerError}</span>
              <button
                type="button"
                className="obs-btn obs-btn--xxs"
                onClick={() => setWorkerError(null)}
              >
                DISMISS
              </button>
            </div>
          )}

          <main className="obs-stage">
            {/* Left Dock: Flight Deck Console */}
            {leftDockOpen && (
              <aside className="obs-dock obs-dock--left" aria-label="Left Flight Deck Console">
                {dskyPanel}
                {fdaiBall}
                {controlPanel}
              </aside>
            )}

            {/* Central Open 3D Viewport HUD Overlay (pointer-events: none passes all drag/zoom through) */}
            <div className="obs-center-clear">
              <div className="obs-center-top">
                {flightStats}
                {messageNotice}
              </div>
              <div className="obs-viewport-bottom-left">
                {mapFocusBar}
                {scaleBar}
              </div>
            </div>

            {/* Right Dock: Deep Process Inspectors */}
            {rightDockOpen && (
              <aside className="obs-dock obs-dock--right" aria-label="Right Deep Process Inspector">
                <div className="obs-panel obs-inspector-shell">
                  <InspectorTabBar
                    inspectorTab={inspectorTab}
                    stageId={activeStage}
                    unread={messageNews.unread}
                    onSelect={setInspectorTab}
                  />

                  <div className="obs-inspector-scroll" role="tabpanel">
                    {inspectorTab === "AGC" && agcInspector}
                    {inspectorTab === "GUIDANCE" && guidanceInspector}
                    {inspectorTab === "VEHICLE" && vehicleInspector}
                    {inspectorTab === "MESSAGES" && messagesPanel}
                  </div>
                </div>
              </aside>
            )}
          </main>

          <CrewBanner
            callout={snapshot?.activeCrewCallout ?? null}
            stageId={activeStage}
            commBlackout={Boolean(activeReentry?.commBlackout)}
          />
        </div>
        {dialogs}
      </div>
    </ObservatoryPopupProvider>
  );
}
