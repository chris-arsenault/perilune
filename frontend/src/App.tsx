import { useCallback, useEffect, useRef, useState } from "react";
import type {
  CameraMode,
  ObservatorySnapshot,
  PerturbationConfig,
  RenderOverlayFlags,
  SimCommand,
  SimScenarioPreset,
  TerrainPatchMeta,
  VectorRendererHandle,
  WorkerToUiMessage,
} from "./contracts";
import { createDefaultOverlayFlags } from "./renderer";
import {
  AgcInspector,
  ControlPanel,
  CrewBanner,
  DskyPanel,
  FdaiBall,
  GuidanceInspector,
  TopBar,
  VehicleInspector,
  ViewportCanvas,
  createWorkerSimClient,
  type SimClient,
} from "./ui";

export interface AppProps {
  /** Optional injected SimClient for headless / unit testing. */
  simClient?: SimClient;
  /** Optional injected WebGL2 renderer factory for testing. */
  rendererFactory?: (canvas: HTMLCanvasElement) => VectorRendererHandle;
}

type InspectorTab = "AGC" | "GUIDANCE" | "VEHICLE";

const DEFAULT_PERTURBATIONS: PerturbationConfig = {
  j2Gravity: true,
  coriolisAndCentrifugal: true,
  sloshDamping: true,
  cgShiftWithBurn: true,
  radarNoise: true,
  rrSlewAlarm1202: true,
  boulderFieldAtLanding: true,
};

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

export function App({ simClient: injectedClient, rendererFactory }: AppProps) {
  const [romName, setRomName] = useState<string | null>(null);
  const [romVersion, setRomVersion] = useState<string | null>(null);
  const [terrainMeta, setTerrainMeta] = useState<TerrainPatchMeta | null>(null);
  const [snapshot, setSnapshot] = useState<ObservatorySnapshot | null>(null);
  const [workerError, setWorkerError] = useState<string | null>(null);

  const [activePreset, setActivePreset] = useState<SimScenarioPreset>("PDI_FULL");
  const [cameraMode, setCameraMode] = useState<CameraMode>("CHASE_ORBIT");
  const [overlays, setOverlays] = useState<RenderOverlayFlags>(() => createDefaultOverlayFlags());
  const [leftDockOpen, setLeftDockOpen] = useState(true);
  const [rightDockOpen, setRightDockOpen] = useState(true);
  const [inspectorTab, setInspectorTab] = useState<InspectorTab>("AGC");

  const clientRef = useRef<SimClient | null>(null);
  const pausedRef = useRef(true);
  pausedRef.current = snapshot?.paused ?? true;

  useEffect(() => {
    const ownClient = !injectedClient;
    const client = injectedClient ?? createWorkerSimClient();
    clientRef.current = client;

    const unsubscribe = client.subscribe((msg: WorkerToUiMessage) => {
      switch (msg.type) {
        case "READY":
          setRomName(msg.romName);
          setRomVersion(msg.romVersion);
          setTerrainMeta(msg.terrainMeta);
          setWorkerError(null);
          break;
        case "SNAPSHOT":
          setSnapshot(msg.snapshot);
          break;
        case "ERROR":
          setWorkerError(msg.message);
          break;
      }
    });

    client.send({ type: "INIT", preset: "PDI_FULL" });

    return () => {
      unsubscribe();
      if (ownClient) {
        client.dispose();
      }
      clientRef.current = null;
    };
  }, [injectedClient]);

  const sendCommand = useCallback((command: SimCommand) => {
    clientRef.current?.send(command);
  }, []);

  const handleSelectPreset = useCallback(
    (preset: SimScenarioPreset) => {
      setActivePreset(preset);
      sendCommand({ type: "LOAD_PRESET", preset });
    },
    [sendCommand]
  );

  const handleToggleOverlay = useCallback((key: keyof RenderOverlayFlags) => {
    setOverlays((prev) => ({ ...prev, [key]: !prev[key] }));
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
      if (e.metaKey || e.ctrlKey || e.altKey || isEditableElement(e.target)) {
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
        setCameraMode(cam);
        return;
      }

      const lower = e.key.toLowerCase();
      if (isFlightKey(lower) && !pressedKeys.has(lower)) {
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
  }, []);

  const perturbations = snapshot?.perturbations ?? DEFAULT_PERTURBATIONS;
  const controlMode = snapshot?.controlMode ?? "PGNS_AUTO";

  return (
    <div className="obs-root" data-testid="perilune-observatory">
      {/* Full-Viewport Super-HD WebGL2 Wireframe Background */}
      <ViewportCanvas
        snapshot={snapshot}
        terrainMeta={terrainMeta}
        cameraMode={cameraMode}
        overlays={overlays}
        rendererFactory={rendererFactory}
      />

      {/* Floating Observatory HUD Chrome */}
      <div className="obs-hud-layer">
        <TopBar
          romName={romName}
          romVersion={romVersion}
          snapshot={snapshot}
          activePreset={activePreset}
          cameraMode={cameraMode}
          overlays={overlays}
          leftDockOpen={leftDockOpen}
          rightDockOpen={rightDockOpen}
          onCommand={sendCommand}
          onSelectPreset={handleSelectPreset}
          onCameraModeChange={setCameraMode}
          onToggleOverlay={handleToggleOverlay}
          onToggleLeftDock={() => setLeftDockOpen((prev) => !prev)}
          onToggleRightDock={() => setRightDockOpen((prev) => !prev)}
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
              <DskyPanel dsky={snapshot?.agc.dsky ?? null} onCommand={sendCommand} />
              <FdaiBall
                attitude={snapshot?.vehicle.attitude ?? null}
                eulerAnglesRad={snapshot?.vehicle.eulerAnglesRad ?? null}
                imu={snapshot?.vehicle.imu ?? null}
                attitudeErrorDeg={snapshot?.klumpp.attitudeErrorDeg ?? null}
              />
              <ControlPanel
                controlMode={controlMode}
                perturbations={perturbations}
                redesignationOffsetEnuM={snapshot?.klumpp.redesignationOffsetEnuM ?? null}
                onCommand={sendCommand}
              />
            </aside>
          )}

          {/* Central Cinema Spacer (passes all pointer events through to WebGL2 canvas) */}
          <div className="obs-center-clear" aria-hidden="true" />

          {/* Right Dock: Deep Process Inspectors */}
          {rightDockOpen && (
            <aside className="obs-dock obs-dock--right" aria-label="Right Deep Process Inspector">
              <div className="obs-panel obs-inspector-shell">
                <nav className="obs-tab-bar" role="tablist" aria-label="Inspector Tabs">
                  <button
                    type="button"
                    role="tab"
                    aria-selected={inspectorTab === "AGC"}
                    className={`obs-tab ${inspectorTab === "AGC" ? "is-active" : ""}`}
                    onClick={() => setInspectorTab("AGC")}
                    data-testid="tab-agc"
                  >
                    AGC CORE
                  </button>
                  <button
                    type="button"
                    role="tab"
                    aria-selected={inspectorTab === "GUIDANCE"}
                    className={`obs-tab ${inspectorTab === "GUIDANCE" ? "is-active" : ""}`}
                    onClick={() => setInspectorTab("GUIDANCE")}
                    data-testid="tab-guidance"
                  >
                    DAP &amp; GUIDANCE
                  </button>
                  <button
                    type="button"
                    role="tab"
                    aria-selected={inspectorTab === "VEHICLE"}
                    className={`obs-tab ${inspectorTab === "VEHICLE" ? "is-active" : ""}`}
                    onClick={() => setInspectorTab("VEHICLE")}
                    data-testid="tab-vehicle"
                  >
                    VEHICLE &amp; 6-DOF
                  </button>
                </nav>

                <div className="obs-inspector-scroll" role="tabpanel">
                  {inspectorTab === "AGC" && (
                    <AgcInspector
                      agc={snapshot?.agc ?? null}
                      agcCyclesPerStep={snapshot?.perf.agcCyclesPerStep ?? 0}
                    />
                  )}
                  {inspectorTab === "GUIDANCE" && (
                    <GuidanceInspector
                      dap={snapshot?.dap ?? null}
                      klumpp={snapshot?.klumpp ?? null}
                      vehicle={snapshot?.vehicle ?? null}
                    />
                  )}
                  {inspectorTab === "VEHICLE" && (
                    <VehicleInspector
                      vehicle={snapshot?.vehicle ?? null}
                      events={snapshot?.events ?? []}
                    />
                  )}
                </div>
              </div>
            </aside>
          )}
        </main>

        <CrewBanner callout={snapshot?.activeCrewCallout ?? null} />
      </div>
    </div>
  );
}
