// @vitest-environment happy-dom
import { act } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { App } from "../App";
import {
  CISLUNAR_LOI_STAGE,
  CM_REENTRY_SPEC,
  DEFAULT_PERTURBATIONS,
  EARTH_RECOVERY_FRAME_DESCRIPTOR,
  LAUNCH_TLI_STAGE,
  LUNAR_ASCENT_RENDEZVOUS_STAGE,
  POWERED_DESCENT_STAGE,
  TEI_REENTRY_SPLASHDOWN_STAGE,
  type LvdcSnapshot,
  type ReentryTelemetry,
  type SimCommand,
  type VectorRendererHandle,
  type WorkerToUiMessage,
} from "../contracts";
import { createStageController } from "../sim/stageDirector";
import { ControlPanel } from "./ControlPanel";
import { hideIntroPermanently } from "./introPreference";
import type { SimClient } from "./simClient";

let container: HTMLDivElement;
let root: Root;
let sent: SimCommand[];

const client: SimClient = {
  send: (command) => sent.push(command),
  subscribe: (_listener: (msg: WorkerToUiMessage) => void) => () => {},
  dispose: () => {},
};

function createRenderer(): VectorRendererHandle {
  return {
    setTerrainMeta: vi.fn(),
    updateSnapshot: vi.fn(),
    resize: vi.fn(),
    setCameraMode: vi.fn(),
    setMapFocus: vi.fn(),
    getMapFocus: vi.fn(() => "SYSTEM" as const),
    setOverlays: vi.fn(),
    setGraphicsSettings: vi.fn(),
    getGraphicsSettings: vi.fn(),
    orbitCamera: vi.fn(),
    zoomCamera: vi.fn(),
    getCameraState: vi.fn(() => ({
      mode: "CHASE_ORBIT" as const,
      azimuthRad: 0,
      elevationRad: 0,
      distanceM: 20,
      fovDeg: 45,
      targetEnuM: [0, 0, 0] as const,
      positionEnuM: [20, 0, 5] as const,
    })),
    render: vi.fn(),
    dispose: vi.fn(),
  } as unknown as VectorRendererHandle;
}

function find(testId: string): HTMLElement | null {
  return document.querySelector(`[data-testid="${testId}"]`);
}

function get(testId: string): HTMLElement {
  const el = find(testId);
  if (!el) throw new Error(`${testId} is not on the page`);
  return el;
}

function touch(type: string, target: Element, at = { clientX: 5, clientY: 5 }): void {
  const event = new Event(type, { bubbles: true, cancelable: true });
  Object.assign(event, { touches: type === "touchend" ? [] : [at] });
  act(() => {
    target.dispatchEvent(event);
  });
}

beforeEach(() => {
  (globalThis as unknown as { IS_REACT_ACT_ENVIRONMENT: boolean }).IS_REACT_ACT_ENVIRONMENT = true;
  hideIntroPermanently();
  sent = [];
  container = document.createElement("div");
  document.body.appendChild(container);
  root = createRoot(container);
});

afterEach(() => {
  act(() => root.unmount());
  container.remove();
  vi.useRealTimers();
  vi.unstubAllGlobals();
});

describe("Phone layout", () => {
  let phone: boolean;
  let onLayoutChange: () => void;

  beforeEach(() => {
    phone = true;
    onLayoutChange = () => {};
    vi.stubGlobal("matchMedia", (query: string) => ({
      get matches() {
        return phone && query.includes("max-width");
      },
      addEventListener: (_type: string, listener: () => void) => (onLayoutChange = listener),
      removeEventListener: () => {},
    }));
  });

  it("starts with an unobstructed view and opens one panel at a time", () => {
    act(() => root.render(<App simClient={client} rendererFactory={createRenderer} />));
    expect(find("phone-sheet")).toBeNull();

    act(() => get("phone-tab-dsky").click());
    expect(find("dsky-key-VERB")).not.toBeNull();
    expect(find("control-panel")).toBeNull();

    act(() => get("phone-tab-fly").click());
    expect(find("dsky-key-VERB")).toBeNull();
    expect(find("control-panel")).not.toBeNull();

    act(() => get("phone-tab-view").click());
    expect(find("phone-sheet")).toBeNull();
  });

  it("loads a preset from the menu and returns to the view", () => {
    act(() => root.render(<App simClient={client} rendererFactory={createRenderer} />));
    act(() => get("phone-menu").click());
    act(() => get("phone-preset-MAX_Q").click());
    expect(sent).toContainEqual({ type: "LOAD_PRESET", preset: "MAX_Q" });
    expect(find("phone-sheet")).toBeNull();
  });

  it("stays in MANUAL when another leg is loaded", () => {
    act(() => root.render(<App simClient={client} rendererFactory={createRenderer} />));
    act(() => get("phone-tab-fly").click());
    act(() => get("mode-toggle-manual").click());
    act(() => get("phone-menu").click());
    act(() => get("stage-toggle-CISLUNAR_LOI").click());
    expect(sent.slice(-2)).toEqual([
      { type: "LOAD_STAGE", stageId: "CISLUNAR_LOI", preset: "TLI_FULL" },
      { type: "SET_OPERATION_MODE", mode: "MANUAL" },
    ]);
  });

  it("switches to CISLUNAR_LOI from the phone menu and exposes high-warp options (64×, 512×, 4096×)", () => {
    act(() => root.render(<App simClient={client} rendererFactory={createRenderer} />));
    act(() => get("phone-menu").click());
    act(() => get("stage-toggle-CISLUNAR_LOI").click());
    expect(sent).toContainEqual({
      type: "LOAD_STAGE",
      stageId: "CISLUNAR_LOI",
      preset: "TLI_FULL",
    });
    expect(find("phone-sheet")).toBeNull();
    expect(find("cislunar-soi-badge")).not.toBeNull();

    const select = get("phone-time-scale") as HTMLSelectElement;
    const values = Array.from(select.options).map((o) => o.value);
    expect(values).toContain("64");
    expect(values).toContain("512");
    expect(values).toContain("4096");
  });

  it("keeps the renderer when the screen switches between layouts", () => {
    const factory = vi.fn(createRenderer);
    act(() => root.render(<App simClient={client} rendererFactory={factory} />));
    expect(find("phone-tab-view")).not.toBeNull();

    phone = false;
    act(() => onLayoutChange());
    expect(find("phone-tab-view")).toBeNull();
    expect(find("btn-time-scale-auto")).not.toBeNull();
    expect(factory).toHaveBeenCalledTimes(1);
  });

  it("explains on a long press without pressing the button, and stays quiet on a tap", () => {
    vi.useFakeTimers();
    act(() => root.render(<App simClient={client} rendererFactory={createRenderer} />));
    const button = get("btn-play-pause");
    const presses = () => sent.filter((c) => c.type === "SET_PAUSED").length;

    touch("touchstart", button);
    act(() => vi.advanceTimersByTime(600));
    expect(find("observatory-popup")).not.toBeNull();
    touch("touchend", button);
    act(() => button.click());
    expect(presses()).toBe(0);

    act(() => window.dispatchEvent(new Event("pointerdown")));
    expect(find("observatory-popup")).toBeNull();
    touch("touchstart", button);
    touch("touchend", button);
    act(() => button.click());
    act(() => vi.advanceTimersByTime(600));
    expect(presses()).toBe(1);
    expect(find("observatory-popup")).toBeNull();
  });

  it("treats a moving finger as a scroll, not a long press", () => {
    vi.useFakeTimers();
    act(() => root.render(<App simClient={client} rendererFactory={createRenderer} />));
    const button = get("btn-play-pause");
    touch("touchstart", button);
    touch("touchmove", button, { clientX: 5, clientY: 40 });
    act(() => vi.advanceTimersByTime(600));
    expect(find("observatory-popup")).toBeNull();
  });

  it("displays LVDC PRI, CMC BKUP, and CMC PRI authority badges in the phone menu without overflowing the narrow header", () => {
    let emit: (msg: WorkerToUiMessage) => void = () => {};
    const liveClient: SimClient = {
      send: (command) => sent.push(command),
      subscribe: (listener) => {
        emit = listener;
        return () => {};
      },
      dispose: () => {},
    };
    const baseLaunch = createStageController("LAUNCH_TLI", "LAUNCH_FULL").getSnapshot();
    const mkLvdc = (overrides: Partial<LvdcSnapshot> = {}): LvdcSnapshot => ({
      mode: "S1C_BOOST",
      authority: "LVDC_PRIMARY",
      activeStage: 1,
      cycleCount: 120,
      majorModeLabel: "S-IC TILT",
      igmPitchCmdDeg: 78,
      igmYawCmdDeg: 0,
      igmRollCmdDeg: 72,
      gimbalPitchCmdRad: 0.01,
      gimbalYawCmdRad: 0,
      targetOrbitAltKm: 185.2,
      velocityToGoMps: 7_200,
      timeToCutoffSec: 140,
      injectionTimeSec: null,
      navSpeedMps: 450,
      navAltitudeM: 12_000,
      discreteFlags: {
        holdDownRelease: true,
        centerEngineCutoff: false,
        stageSepArm: false,
        interstageJettison: false,
        lesJettison: false,
        engineCutoff: false,
      },
      ...overrides,
    });

    act(() => root.render(<App simClient={liveClient} rendererFactory={createRenderer} />));
    act(() =>
      emit({
        type: "SNAPSHOT",
        snapshot: { ...baseLaunch, stage: LAUNCH_TLI_STAGE, lvdc: mkLvdc() },
      })
    );
    // Header stays compact (4 items max; authority badge lives inside Menu drawer)
    expect(document.querySelector(".obs-phone-header")?.children.length).toBeLessThanOrEqual(4);
    expect(find("lvdc-authority-badge")).toBeNull();

    act(() => get("phone-menu").click());
    expect(get("lvdc-authority-badge").textContent).toBe("LVDC PRI");

    act(() =>
      emit({
        type: "SNAPSHOT",
        snapshot: {
          ...baseLaunch,
          stage: LAUNCH_TLI_STAGE,
          lvdc: mkLvdc({ authority: "CMC_BACKUP" }),
        },
      })
    );
    expect(get("lvdc-authority-badge").textContent).toBe("CMC BKUP");

    // Switching stage suppresses stale previous-stage LVDC until matching stage snapshot arrives
    act(() => get("stage-toggle-CISLUNAR_LOI").click());
    act(() => get("phone-menu").click());
    expect(find("lvdc-authority-badge")).toBeNull();

    act(() =>
      emit({
        type: "SNAPSHOT",
        snapshot: {
          ...baseLaunch,
          stage: CISLUNAR_LOI_STAGE,
          phase: "LOI_BURN",
          lvdc: mkLvdc({ mode: "DETACHED", authority: "DETACHED" }),
        },
      })
    );
    expect(get("lvdc-authority-badge").textContent).toBe("CMC PRI");
  });

  it("auto-syncs activeStage and time-scale options on continuous mission handoffs without sending LOAD_STAGE", () => {
    let emit: (msg: WorkerToUiMessage) => void = () => {};
    const liveClient: SimClient = {
      send: (command) => sent.push(command),
      subscribe: (listener) => {
        emit = listener;
        return () => {};
      },
      dispose: () => {},
    };
    const baseLaunch = createStageController("LAUNCH_TLI", "LAUNCH_FULL").getSnapshot();
    const baseMission = {
      continuousMission: true,
      activeLeg: "LAUNCH" as const,
      missionElapsedSec: 600,
      propellants: {
        s1cPropKg: 0,
        s2PropKg: 0,
        s4bPropKg: 70_000,
        spsPropKg: 18_100,
        smRcsPropKg: 600,
        lmDpsFuelKg: 3_154,
        lmDpsOxKg: 5_046,
        lmApsPropKg: 2_319,
        lmRcsPropKg: 287,
        lmGearDeployFrac: 0,
        lmUndocked: false,
      },
      handoffCount: 0,
      tliWindowSec: 9_856,
      mcc2DeltaVMps: null,
      doiWindowSec: null,
    };

    act(() => root.render(<App simClient={liveClient} rendererFactory={createRenderer} />));
    act(() =>
      emit({
        type: "SNAPSHOT",
        snapshot: { ...baseLaunch, stage: LAUNCH_TLI_STAGE, mission: baseMission },
      })
    );
    expect(document.querySelector(".obs-phone-header")?.children.length).toBeLessThanOrEqual(4);

    // Seamless transition to CISLUNAR_LOI exposes 4096× without sending LOAD_STAGE,
    // and preserves a manual non-table scale (e.g. 16×) cleanly as an option in the select
    act(() =>
      emit({
        type: "SNAPSHOT",
        snapshot: {
          ...baseLaunch,
          stage: CISLUNAR_LOI_STAGE,
          phase: "LM_UNDOCKING",
          autoTimeScale: false,
          timeScale: 16,
          mission: { ...baseMission, activeLeg: "CISLUNAR", handoffCount: 1 },
        },
      })
    );
    expect(sent.filter((c) => c.type === "LOAD_STAGE")).toHaveLength(0);
    const cislunarSelect = get("phone-time-scale") as HTMLSelectElement;
    const cislunarOptions = Array.from(cislunarSelect.options).map((o) => o.value);
    expect(cislunarOptions).toContain("4096");
    expect(cislunarOptions).toContain("16");
    expect(cislunarSelect.value).toBe("16");

    // Seamless transition to POWERED_DESCENT clamps warp options back to 16×
    act(() =>
      emit({
        type: "SNAPSHOT",
        snapshot: {
          ...baseLaunch,
          stage: POWERED_DESCENT_STAGE,
          phase: "P63_BRAKING",
          mission: { ...baseMission, activeLeg: "DESCENT", handoffCount: 2 },
        },
      })
    );
    expect(sent.filter((c) => c.type === "LOAD_STAGE")).toHaveLength(0);
    const descentOptions = Array.from((get("phone-time-scale") as HTMLSelectElement).options).map(
      (o) => o.value
    );
    expect(descentOptions).not.toContain("4096");
    expect(descentOptions).toContain("16");

    // Continuous badge lives inside Menu drawer
    act(() => get("phone-menu").click());
    expect(get("continuous-mission-badge").textContent).toBe("FULL MISSION · DESCENT");

    // Seamless transition POWERED_DESCENT -> LUNAR_ASCENT_RENDEZVOUS exposes 256× warp without LOAD_STAGE
    // and preserves unmatched manual scale (e.g. 8×) via PhoneShell's guard option
    act(() =>
      emit({
        type: "SNAPSHOT",
        snapshot: {
          ...baseLaunch,
          stage: LUNAR_ASCENT_RENDEZVOUS_STAGE,
          phase: "TPI_BURN",
          autoTimeScale: false,
          timeScale: 8,
          mission: { ...baseMission, activeLeg: "ASCENT", handoffCount: 3 },
        },
      })
    );
    expect(sent.filter((c) => c.type === "LOAD_STAGE")).toHaveLength(0);
    expect(document.querySelector(".obs-phone-header")?.children.length).toBeLessThanOrEqual(4);
    expect(get("ascent-status-badge").textContent).toBe("TPI 26.6°");

    const ascentSelect = get("phone-time-scale") as HTMLSelectElement;
    const ascentOptions = Array.from(ascentSelect.options).map((o) => o.value);
    expect(ascentOptions).toContain("256");
    expect(ascentOptions).not.toContain("4096");
    expect(ascentOptions).toContain("8");
    expect(ascentSelect.value).toBe("8");
  });

  it("renders all 5 stage tabs in the phone menu, switches cleanly to ASCENT and RETURN, and shifts warp 4096× -> 16× at Entry Interface with compact header", () => {
    let emit: (msg: WorkerToUiMessage) => void = () => {};
    const liveClient: SimClient = {
      send: (command) => sent.push(command),
      subscribe: (listener) => {
        emit = listener;
        return () => {};
      },
      dispose: () => {},
    };
    const baseLaunch = createStageController("LAUNCH_TLI", "LAUNCH_FULL").getSnapshot();

    act(() => root.render(<App simClient={liveClient} rendererFactory={createRenderer} />));
    act(() => get("phone-menu").click());

    expect(find("stage-toggle-LAUNCH_TLI")).not.toBeNull();
    expect(find("stage-toggle-CISLUNAR_LOI")).not.toBeNull();
    expect(find("stage-toggle-POWERED_DESCENT")).not.toBeNull();
    expect(find("stage-toggle-LUNAR_ASCENT_RENDEZVOUS")).not.toBeNull();
    expect(find("stage-toggle-TEI_REENTRY_SPLASHDOWN")).not.toBeNull();

    act(() => get("stage-toggle-LUNAR_ASCENT_RENDEZVOUS").click());
    expect(sent).toContainEqual({
      type: "LOAD_STAGE",
      stageId: "LUNAR_ASCENT_RENDEZVOUS",
      preset: "ASCENT_FULL",
    });
    expect(find("phone-sheet")).toBeNull();
    expect(document.querySelector(".obs-phone-header")?.children.length).toBeLessThanOrEqual(4);

    const ascentSelect = get("phone-time-scale") as HTMLSelectElement;
    expect(Array.from(ascentSelect.options).map((o) => o.value)).toEqual([
      "AUTO",
      "1",
      "4",
      "32",
      "256",
      "1024",
    ]);

    // Switch to RETURN (TEI_REENTRY_SPLASHDOWN) from phone menu -> 4096× warp in Transearth Coast
    act(() => get("phone-menu").click());
    act(() => get("stage-toggle-TEI_REENTRY_SPLASHDOWN").click());
    expect(sent).toContainEqual({
      type: "LOAD_STAGE",
      stageId: "TEI_REENTRY_SPLASHDOWN",
      preset: "TEI_FULL",
    });
    expect(find("phone-sheet")).toBeNull();
    expect(document.querySelector(".obs-phone-header")?.children.length).toBeLessThanOrEqual(4);

    const returnSelect = get("phone-time-scale") as HTMLSelectElement;
    expect(Array.from(returnSelect.options).map((o) => o.value)).toEqual([
      "AUTO",
      "1",
      "8",
      "64",
      "512",
      "4096",
    ]);

    // Entry Interface snapshot clamps maxTimeScale to 16 and flashes COMM BLACKOUT in compact header
    const entryReentry: ReentryTelemetry = {
      lmJettisoned: true,
      smJettisoned: true,
      spsIgnited: false,
      spsThrustN: 0,
      spsPropellantKg: 0,
      teiVgoMps: 0,
      teiBurnTimeRemSec: 0,
      earthDistanceM: 6_430_000,
      earthAltitudeM: 59_000,
      earthSpeedMps: 8_200,
      flightPathAngleDeg: -4.2,
      predictedEntryPerigeeAltM: null,
      predictedEntryGammaDeg: null,
      machNumber: 25.0,
      dynamicPressurePa: 21_000,
      gLoad: 6.4,
      peakGLoad: 6.4,
      bankAngleDeg: -50,
      commandedBankAngleDeg: -55,
      liftToDrag: 0.3,
      heatFluxWcm2: 340,
      heatLoadJcm2: 14_000,
      heatShieldTempK: 2_690,
      avcoatAblatedKg: 21,
      plasmaIntensity: 0.92,
      commBlackout: true,
      drogueDeployed: false,
      drogueDeployFrac: 0,
      mainChutesDeployed: false,
      mainChutesDeployFrac: 0,
      splashedDown: false,
      splashdownSpeedMps: null,
      rangeToHornetM: 450_000,
      cmRcsPropellantKg: CM_REENTRY_SPEC.cmRcsPropellantKg,
      cmRcsPropellantInitialKg: CM_REENTRY_SPEC.cmRcsPropellantKg,
    };

    act(() =>
      emit({
        type: "SNAPSHOT",
        snapshot: {
          ...baseLaunch,
          stage: {
            ...TEI_REENTRY_SPLASHDOWN_STAGE,
            frame: EARTH_RECOVERY_FRAME_DESCRIPTOR,
            maxTimeScale: 16,
          },
          phase: "ENTRY_PLASMA",
          reentry: entryReentry,
        },
      })
    );
    expect(document.querySelector(".obs-phone-header")?.children.length).toBeLessThanOrEqual(4);
    expect(get("reentry-status-badge").textContent).toBe("COMM BLACKOUT");
    const entryWarpValues = Array.from((get("phone-time-scale") as HTMLSelectElement).options).map(
      (o) => o.value
    );
    expect(entryWarpValues).not.toContain("4096");
    expect(entryWarpValues).toContain("16");
  });

  it("renders MapFocusBar in ECI MAP view on phone, wires focus & CHASE buttons, and hides it in sheets and EARTH_RECOVERY_ENU", () => {
    let emit: (msg: WorkerToUiMessage) => void = () => {};
    const liveClient: SimClient = {
      send: (command) => sent.push(command),
      subscribe: (listener) => {
        emit = listener;
        return () => {};
      },
      dispose: () => {},
    };
    const renderer = createRenderer();
    const baseCislunar = createStageController("CISLUNAR_LOI", "TLI_FULL").getSnapshot();

    act(() => root.render(<App simClient={liveClient} rendererFactory={() => renderer} />));

    // Translunar Coast auto-switches to FREE_ORBIT (MAP) and renders MapFocusBar in unobstructed view
    act(() =>
      emit({
        type: "SNAPSHOT",
        snapshot: {
          ...baseCislunar,
          stage: CISLUNAR_LOI_STAGE,
          phase: "TRANSLUNAR_COAST",
          timeScale: 512,
        },
      })
    );
    expect(find("map-focus-bar")).not.toBeNull();
    expect(renderer.setCameraMode).toHaveBeenLastCalledWith("FREE_ORBIT");
    expect(renderer.setMapFocus).toHaveBeenLastCalledWith("SYSTEM");

    // Phone camera dropdown reflects "MAP" label
    const camSelect = get("phone-camera") as HTMLSelectElement;
    expect(Array.from(camSelect.options).map((o) => o.textContent)).toContain("MAP");

    // Tapping EARTH / MOON focus buttons updates renderer.setMapFocus
    act(() => get("map-focus-EARTH").click());
    expect(renderer.setMapFocus).toHaveBeenLastCalledWith("EARTH");
    act(() => get("map-focus-MOON").click());
    expect(renderer.setMapFocus).toHaveBeenLastCalledWith("MOON");

    // Opening a phone sheet hides MapFocusBar; closing restores it
    act(() => get("phone-tab-dsky").click());
    expect(find("map-focus-bar")).toBeNull();
    act(() => get("phone-tab-view").click());
    expect(find("map-focus-bar")).not.toBeNull();

    // Tapping CHASE button returns to CHASE_ORBIT and hides MapFocusBar
    act(() => get("btn-map-return-chase").click());
    expect(renderer.setCameraMode).toHaveBeenLastCalledWith("CHASE_ORBIT");
    expect(find("map-focus-bar")).toBeNull();

    // EARTH_RECOVERY_ENU hides MapFocusBar even if FREE_ORBIT is manually selected
    act(() =>
      emit({
        type: "SNAPSHOT",
        snapshot: {
          ...baseCislunar,
          stage: {
            ...TEI_REENTRY_SPLASHDOWN_STAGE,
            frame: EARTH_RECOVERY_FRAME_DESCRIPTOR,
            maxTimeScale: 16,
          },
          phase: "ENTRY_INTERFACE",
          timeScale: 1,
        },
      })
    );
    act(() => {
      camSelect.value = "FREE_ORBIT";
      camSelect.dispatchEvent(new Event("change", { bubbles: true }));
    });
    expect(find("map-focus-bar")).toBeNull();
  });
});

it("centres the hand controller if its panel closes mid-drag", () => {
  act(() =>
    root.render(
      <ControlPanel
        operationMode="MANUAL"
        controlMode="P66_ROD"
        perturbations={DEFAULT_PERTURBATIONS}
        stick={null}
        dps={null}
        klumpp={null}
        onCommand={(command) => sent.push(command)}
      />
    )
  );
  const stick = get("vector-aca-stick");
  stick.getBoundingClientRect = () => new DOMRect(0, 0, 100, 100);
  act(() => {
    stick.dispatchEvent(
      new PointerEvent("pointerdown", { bubbles: true, clientX: 90, clientY: 50 })
    );
  });
  expect(sent.at(-1)).toMatchObject({ input: { rollRateCmd: 0.8 } });

  act(() => root.render(null));
  expect(sent.at(-1)).toEqual({
    type: "SET_MANUAL_INPUT",
    input: { pitchRateCmd: 0, rollRateCmd: 0, yawRateCmd: 0 },
  });
});

describe("docking by hand", () => {
  const show = (program: string | undefined, controlMode: "PGNS_ATT_HOLD" | "MANUAL_DIRECT") =>
    act(() =>
      root.render(
        <ControlPanel
          operationMode="MANUAL"
          controlMode={controlMode}
          perturbations={DEFAULT_PERTURBATIONS}
          stick={null}
          dps={null}
          klumpp={null}
          stageId="CISLUNAR_LOI"
          dockingProgram={program}
          onCommand={(command) => sent.push(command)}
        />
      )
    );
  const fire = (id: string, type: string) =>
    act(() => {
      get(id).dispatchEvent(new PointerEvent(type, { bubbles: true }));
    });
  const pushes = () => sent.flatMap((c) => (c.type === "SET_TRANSLATION" ? [c.translation] : []));

  it.each([
    ["FWD", [0, 0, 1]],
    ["AFT", [0, 0, -1]],
    ["X+", [1, 0, 0]],
    ["X−", [-1, 0, 0]],
    ["Y+", [0, 1, 0]],
    ["Y−", [0, -1, 0]],
  ])("thrusts %s only while the button is held", (label, push) => {
    show("20", "PGNS_ATT_HOLD");
    fire(`translate-${label}`, "pointerdown");
    expect(pushes()).toEqual([push]);
    fire(`translate-${label}`, "pointerup");
    expect(pushes()).toEqual([push, [0, 0, 0]]);
  });

  it("is not offered once Eagle has gone", () => {
    show(undefined, "MANUAL_DIRECT");
    expect(find("docking-controls")).toBeNull();
  });

  it("lets go when the touch is cancelled, or the panel closes", () => {
    show("20", "PGNS_ATT_HOLD");
    fire("translate-FWD", "pointerdown");
    fire("translate-FWD", "pointercancel");
    expect(pushes().at(-1)).toEqual([0, 0, 0]);
    fire("translate-AFT", "pointerdown");
    act(() => root.render(null));
    expect(pushes().at(-1)).toEqual([0, 0, 0]);
  });

  it("says when the controllers are dead, and types V37E 20E to wake them", () => {
    vi.useFakeTimers();
    show("00", "PGNS_ATT_HOLD");
    expect(get("docking-note").textContent).toMatch(/P20 is not running.*neither does the stick/);
    act(() => get("btn-select-p20").click());
    act(() => void vi.advanceTimersByTime(1_000));
    vi.useRealTimers();
    expect(sent.flatMap((c) => (c.type === "DSKY_KEY" ? [c.key] : []))).toEqual([
      "VERB",
      "3",
      "7",
      "ENTR",
      "2",
      "0",
      "ENTR",
    ]);
    show("20", "PGNS_ATT_HOLD");
    expect(document.querySelector('[data-testid="btn-select-p20"]')).toBeNull();
    expect(get("docking-note").textContent).toContain("holds that attitude");
    show("20", "MANUAL_DIRECT");
    expect(get("docking-note").textContent).toContain("keeps turning");
  });
});
