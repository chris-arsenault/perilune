// @vitest-environment happy-dom

import { StrictMode, act, useEffect } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import type { ArconisViewerProps, ViewerHandle } from "arconis/viewer";
import type { ObservatorySnapshot } from "../../contracts";
import { createDefaultOverlayFlags } from "../../renderer";
import { createStageController } from "../../sim/stageDirector";
import { ObservatoryPopupProvider } from "../ObservatoryPopup";
import { PhoneShell } from "../PhoneShell";
import { TopBar } from "../TopBar";
import { AgcExecLab } from "./AgcExecLab";

import { ReentryCorridorLab } from "./ReentryCorridorLab";
import { RendezvousPhasingLab } from "./RendezvousPhasingLab";

import { APOLLO11_AGC_WHITEBOARD_SOURCE, AGC_WHITEBOARD_SLIDES } from "./agcWhiteboardSource";
import {
  APOLLO11_REENTRY_WHITEBOARD_SOURCE,
  REENTRY_WHITEBOARD_SLIDES,
} from "./reentryWhiteboardSource";
import {
  APOLLO11_RENDEZVOUS_WHITEBOARD_SOURCE,
  RENDEZVOUS_WHITEBOARD_SLIDES,
} from "./rendezvousWhiteboardSource";
import {
  WHITEBOARD_MODULES,
  getWhiteboardModule,
  recommendWhiteboardModuleForSnapshot,
} from "./whiteboardRegistry";
// Capture latest ArconisViewer props and expose a deterministic mock ViewerHandle
let latestViewerProps: ArconisViewerProps | null = null;
let mockHandle: ViewerHandle;

function createMockViewerHandle(): ViewerHandle {
  return {
    fit: vi.fn(() => true),
    zoomIn: vi.fn(),
    zoomOut: vi.fn(),
    getScale: vi.fn(() => 1),
    flyTo: vi.fn(() => true),
    flyToItems: vi.fn(() => true),
    setBright: vi.fn(),
    getSlides: vi.fn(() => []),
    goToSlide: vi.fn((deck: string, index: number) => {
      const slide = AGC_WHITEBOARD_SLIDES[index];
      return slide ? { id: slide.id, name: slide.title, deck, slide: slide.number } : null;
    }),
    applyPatches: vi.fn(),
  };
}

vi.mock("arconis/viewer", () => ({
  ArconisViewer: (props: ArconisViewerProps) => {
    latestViewerProps = props;
    const { onReady } = props;
    useEffect(() => {
      onReady?.(mockHandle);
      return () => onReady?.(null);
    }, [onReady]);
    return (
      <div
        data-testid="mock-arconis-viewer"
        data-theme={props.theme}
        data-show-grid={String(Boolean(props.showGrid))}
      />
    );
  },
}));

// Import after vi.mock so MissionWhiteboardModal receives the mocked arconis/viewer
import { MissionWhiteboardModal } from "./MissionWhiteboardModal";

let container: HTMLDivElement;
let root: Root;

const launchSnapshot: ObservatorySnapshot = createStageController(
  "LAUNCH_TLI",
  "LAUNCH_FULL"
).getSnapshot();

const cislunarSnapshot: ObservatorySnapshot = createStageController(
  "CISLUNAR_LOI",
  "TLI_FULL"
).getSnapshot();

const descentSnapshot: ObservatorySnapshot = createStageController("POWERED_DESCENT").getSnapshot();

const ascentSnapshot: ObservatorySnapshot =
  createStageController("LUNAR_ASCENT_RENDEZVOUS").getSnapshot();

const reentrySnapshot: ObservatorySnapshot =
  createStageController("TEI_REENTRY_SPLASHDOWN").getSnapshot();

function find(testId: string): HTMLElement | null {
  return document.querySelector(`[data-testid="${testId}"]`);
}

function get(testId: string): HTMLElement {
  const el = find(testId);
  if (!el) {
    throw new Error(`Expected element [data-testid="${testId}"] to exist`);
  }
  return el;
}

function activeSliders() {
  return container.querySelectorAll<HTMLInputElement>(
    ".volvelle-control:not(.is-control-hidden) input"
  );
}

function setRangeValue(el: HTMLInputElement, value: number): void {
  const setter = Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, "value")?.set;
  if (!setter) {
    throw new Error("Could not find HTMLInputElement.value setter");
  }
  act(() => {
    setter.call(el, String(value));
    el.dispatchEvent(new Event("input", { bubbles: true }));
    el.dispatchEvent(new Event("change", { bubbles: true }));
  });
}

function setSelectValue(el: HTMLSelectElement, value: string): void {
  const setter = Object.getOwnPropertyDescriptor(HTMLSelectElement.prototype, "value")?.set;
  if (!setter) {
    throw new Error("Could not find HTMLSelectElement.value setter");
  }
  act(() => {
    setter.call(el, value);
    el.dispatchEvent(new Event("change", { bubbles: true }));
  });
}

beforeEach(() => {
  (globalThis as unknown as { IS_REACT_ACT_ENVIRONMENT: boolean }).IS_REACT_ACT_ENVIRONMENT = true;
  latestViewerProps = null;
  mockHandle = createMockViewerHandle();
  container = document.createElement("div");
  document.body.appendChild(container);
  root = createRoot(container);
});

afterEach(() => {
  act(() => root.unmount());
  container.remove();
  vi.useRealTimers();
  vi.restoreAllMocks();
});

describe("MissionWhiteboardModal", () => {
  it("renders the real flight guide and keeps the simulated flight separate while exploring", () => {
    const render = (snapshot: ObservatorySnapshot) =>
      act(() => {
        root.render(
          <StrictMode>
            <MissionWhiteboardModal snapshot={snapshot} phone={false} onClose={vi.fn()} />
          </StrictMode>
        );
      });
    render(launchSnapshot);
    const chapter = container.querySelector(".volvelle-nav select") as HTMLSelectElement;
    const item = (id: string) => container.querySelector(`[data-volvelle-raw-id="${id}"]`);
    expect(container.querySelectorAll(".volvelle-figure")).toHaveLength(1);
    const figure = container.querySelector<HTMLElement>(".volvelle-figure")!;
    expect(figure.dataset.volvellePresentation).toBe("lesson");
    expect(figure.querySelector<HTMLElement>(".volvelle-figure__eyebrow")?.hidden).toBe(true);
    expect(figure.dataset.volvelleFit).toBe("contain");
    expect(
      figure.querySelector(".volvelle-figure__grid")?.getAttribute("data-volvelle-stage-layout")
    ).toBe("primary-aside");
    expect(chapter.value).toBe("overview");
    expect(activeSliders()).toHaveLength(1);
    expect(item("event")?.textContent).toBe("Launch from Pad 39A");
    const origin = item("liveDot")?.getAttribute("transform");
    setRangeValue(activeSliders()[0], 9);
    expect(item("event")?.textContent).toBe("Tranquility Base");
    expect(item("gear")?.getAttribute("display")).toBeNull();
    expect(item("orbiting")?.getAttribute("display")).toBeNull();
    expect(item("liveDot")?.getAttribute("transform")).toBe(origin);
    render(descentSnapshot);
    expect(item("liveDot")?.getAttribute("transform")).not.toBe(origin);
    expect(item("event")?.textContent).toBe("Tranquility Base");
    const action = (label: string) =>
      Array.from(container.querySelectorAll("button")).find((b) => b.textContent === label)!;
    act(() => action("Sync to Live").click());
    expect(activeSliders()[0].valueAsNumber).toBeLessThan(9);
    act(() => action("Follow Live").click());
    expect(chapter.value).toBe("moon");
    render(launchSnapshot);
    expect(chapter.value).toBe("staging");
    render(descentSnapshot);
    expect(chapter.value).toBe("moon");
    act(() => action("Next →").click());
    expect(chapter.value).toBe("home");
    expect(action("Follow Live").getAttribute("aria-pressed")).toBe("false");
  });

  it("retains the intercept experiment through chapter navigation and resets independently", () => {
    act(() => {
      root.render(
        <MissionWhiteboardModal snapshot={launchSnapshot} phone={false} onClose={vi.fn()} />
      );
    });
    const chapter = container.querySelector(".volvelle-nav select") as HTMLSelectElement;
    setSelectValue(chapter, "aim");
    expect(container.textContent).toContain("behind the Moon");
    const aim = activeSliders()[0];
    setRangeValue(aim, 39.6);
    expect(container.textContent).toContain("Aligned");
    setSelectValue(chapter, "arrival");
    expect(activeSliders()[0]).toBe(aim);
    expect(activeSliders()[0].valueAsNumber).toBe(39.6);
    expect(container.textContent).toContain("+0.02° from target");
    setSelectValue(chapter, "aim");
    expect(activeSliders()[0].valueAsNumber).toBe(39.6);
    act(() =>
      container.querySelector<HTMLButtonElement>(".volvelle-figure__actions button")!.click()
    );
    expect(activeSliders()[0].valueAsNumber).toBe(0);
  });

  it("compares the same burn and the same height while changing only the mass retained", () => {
    act(() => {
      root.render(
        <MissionWhiteboardModal snapshot={launchSnapshot} phone={false} onClose={vi.fn()} />
      );
    });
    const chapter = container.querySelector<HTMLSelectElement>(".volvelle-nav select")!;
    setSelectValue(chapter, "fuel");
    const label = (id: string) =>
      container.querySelector(`[data-volvelle-raw-id="${id}"]`)?.textContent;
    const [mass, burn] = activeSliders();
    expect(mass.valueAsNumber).toBe(130);
    expect(burn.valueAsNumber).toBe(456.1);
    expect(label("attachedPeak")).toBe("731 km");
    expect(label("droppedPeak")).toBe("1,338 km");
    expect(label("heightGain")).toBe("607 km higher");
    expect(label("targetHeight")).toBe("To reach 731 km");
    expect(label("attachedFuel")).toBe("456.1 t");
    expect(label("droppedFuel")).toBe("344.1 t");
    expect(label("fuelSaved")).toBe("112.0 t saved");

    setRangeValue(mass, 0);
    expect(label("attachedPeak")).toBe(label("droppedPeak"));
    expect(label("heightGain")).toBe("Same peak height");
    expect(label("attachedFuel")).toBe(label("droppedFuel"));
    setRangeValue(mass, 130);
    setRangeValue(burn, 0);
    expect(label("attachedPeak")).toBe("179 km");
    expect(label("fuelSaved")).toBe("0.0 t saved");
    setSelectValue(chapter, "staging");
    setSelectValue(chapter, "fuel");
    expect(label("heightGain")).toBe("Same peak height");
    act(() =>
      container.querySelector<HTMLButtonElement>(".volvelle-figure__actions button")!.click()
    );
    expect(label("heightGain")).toBe("607 km higher");
  });

  it("updates both launch window controls and restores the route when returning from a lab", () => {
    act(() => {
      root.render(
        <MissionWhiteboardModal snapshot={launchSnapshot} phone={true} onClose={vi.fn()} />
      );
    });
    const chapter = container.querySelector<HTMLSelectElement>(".volvelle-nav select")!;
    const guide = container.querySelector<HTMLElement>(".mission-guide")!;
    const visiblePanels = () =>
      Array.from(
        guide.querySelectorAll<HTMLElement>("[data-volvelle-panel]:not(.is-panel-hidden)"),
        (panel) => panel.dataset.volvellePanel
      );
    const label = (id: string) =>
      guide.querySelector(`[data-volvelle-raw-id="${id}"]`)?.textContent;
    guide.scrollTop = 125;
    setSelectValue(chapter, "timing");
    expect(guide.scrollTop).toBe(0);
    expect(visiblePanels()).toEqual(["window", "parking"]);
    expect(guide.querySelector(".volvelle-figure__title")?.textContent).toBe(
      "Why orbit Earth before leaving?"
    );
    expect(activeSliders()).toHaveLength(2);
    const [delay, loops] = activeSliders();
    expect(label("alignment")).toBe("In window");
    setRangeValue(delay, 6);
    expect(label("alignment")).toBe("Out of plane");
    const wait = label("wait");
    setRangeValue(loops, 0.5);
    expect(label("wait")).not.toBe(wait);
    expect(label("checkout")).toBe("Under one lap");
    setSelectValue(chapter, "docking");
    expect(visiblePanels()).toEqual(["route", "vehicle"]);
    expect(guide.querySelectorAll(".volvelle-path-marker[transform]")).toHaveLength(4);
    expect(label("event")).toBe("Turn and dock");
    setSelectValue(chapter, "timing");
    expect(label("checkout")).toBe("Under one lap");
    expect(label("alignment")).toBe("Out of plane");
  });

  it("sheds the correct hardware and restores it when scrubbing backwards", () => {
    act(() => {
      root.render(
        <MissionWhiteboardModal snapshot={launchSnapshot} phone={false} onClose={vi.fn()} />
      );
    });
    const [slider] = activeSliders();
    const display = (id: string) =>
      container.querySelector(`[data-volvelle-raw-id="${id}"]`)?.getAttribute("display");
    setRangeValue(slider, 1.6);
    expect(display("first")).toBe("none");
    expect(display("second")).toBeNull();
    setRangeValue(slider, 6.5);
    expect(display("third")).toBe("none");
    expect(display("lander")).toBeNull();
    expect(display("gear")).toBe("none");
    setRangeValue(slider, 10.25);
    expect(display("descent")).toBe("none");
    expect(display("lander")).toBeNull();
    setRangeValue(slider, 14.8);
    expect(display("lander")).toBe("none");
    expect(display("sm")).toBe("none");
    expect(display("chutes")).toBeNull();
    setRangeValue(slider, 0);
    expect(display("first")).toBeNull();
    expect(display("sm")).toBeNull();
    expect(display("chutes")).toBe("none");
  });

  it("throttles rapid same-phase snapshots to 250ms with trailing flush and cleans up timers on unmount", () => {
    vi.useFakeTimers();
    const onClose = vi.fn();
    const withGet = (getSec: number): ObservatorySnapshot => ({
      ...launchSnapshot,
      vehicle: { ...launchSnapshot.vehicle, getSec },
      mission: launchSnapshot.mission
        ? { ...launchSnapshot.mission, missionElapsedSec: getSec }
        : undefined,
    });

    act(() => {
      root.render(
        <MissionWhiteboardModal snapshot={withGet(10)} phone={false} onClose={onClose} />
      );
    });
    expect(container.querySelector(".mission-live")?.textContent).toContain("000:00:10");

    // Rapid same-phase updates within 250ms are held until trailing edge
    act(() => {
      vi.advanceTimersByTime(50);
      root.render(
        <MissionWhiteboardModal snapshot={withGet(15)} phone={false} onClose={onClose} />
      );
    });
    expect(container.querySelector(".mission-live")?.textContent).toContain("000:00:10");

    act(() => {
      vi.advanceTimersByTime(50);
      root.render(
        <MissionWhiteboardModal snapshot={withGet(22)} phone={false} onClose={onClose} />
      );
    });
    expect(container.querySelector(".mission-live")?.textContent).toContain("000:00:10");

    // Advancing past the 250ms window flushes the latest snapshot (GET 000:00:22)
    act(() => {
      vi.advanceTimersByTime(200);
    });
    expect(container.querySelector(".mission-live")?.textContent).toContain("000:00:22");

    // Schedule another trailing flush and unmount before it fires -> timer is cancelled cleanly
    act(() => {
      vi.advanceTimersByTime(40);
      root.render(
        <MissionWhiteboardModal snapshot={withGet(30)} phone={false} onClose={onClose} />
      );
    });
    act(() => {
      root.unmount();
    });
    expect(() => {
      act(() => {
        vi.advanceTimersByTime(500);
      });
    }).not.toThrow();
  });

  it("closes on Close button click and Escape cancel event, and keeps phone experiments with the figure", () => {
    const onClose = vi.fn();
    act(() => {
      root.render(
        <MissionWhiteboardModal snapshot={launchSnapshot} phone={true} onClose={onClose} />
      );
    });

    expect(container.querySelector(".volvelle-figure")).not.toBeNull();
    expect(find("wb-mobile-tab-lab")).toBeNull();

    // Escape key (dialog cancel event) invokes onClose
    const dialog = get("mission-whiteboard-modal");
    act(() => {
      dialog.dispatchEvent(new Event("cancel", { cancelable: true }));
    });
    expect(onClose).toHaveBeenCalledTimes(1);

    // Close button invokes onClose
    act(() => get("wb-close").click());
    expect(onClose).toHaveBeenCalledTimes(2);
  });
});

describe("LEARN entry point wiring", () => {
  const soundState = {
    muted: true,
    unlocked: false,
    musicEnabled: true,
    sfxEnabled: true,
    activeStage: "launch-ascent" as const,
    activeTrackTitle: "Saturn Ignition",
    activeRigLayers: [],
  };

  it("triggers onOpenLearn from the TopBar LEARN button", () => {
    const onOpenLearn = vi.fn();
    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <TopBar
            romName="COLOSSUS-249-SATURN"
            romVersion="1.0"
            snapshot={launchSnapshot}
            activeStage="LAUNCH_TLI"
            activePreset="FULL_MISSION"
            operationMode="AUTO"
            soundState={soundState}
            cameraMode="CHASE_ORBIT"
            overlays={createDefaultOverlayFlags()}
            leftDockOpen={true}
            rightDockOpen={true}
            onCommand={vi.fn()}
            onSelectStage={vi.fn()}
            onSelectPreset={vi.fn()}
            onOperationModeChange={vi.fn()}
            onToggleMute={vi.fn()}
            onToggleMusic={vi.fn()}
            onToggleSfx={vi.fn()}
            onCameraModeChange={vi.fn()}
            onToggleOverlay={vi.fn()}
            onToggleLeftDock={vi.fn()}
            onToggleRightDock={vi.fn()}
            onOpenLearn={onOpenLearn}
            onOpenHelp={vi.fn()}
          />
        </ObservatoryPopupProvider>
      );
    });

    act(() => get("btn-learn").click());
    expect(onOpenLearn).toHaveBeenCalledTimes(1);
  });

  it("triggers onOpenLearn from the PhoneShell MENU sheet", () => {
    const onOpenLearn = vi.fn();
    const onOpenPanel = vi.fn();
    act(() => {
      root.render(
        <ObservatoryPopupProvider openDelayMs={0}>
          <PhoneShell
            romName="COLOSSUS-249-SATURN"
            snapshot={launchSnapshot}
            activeStage="LAUNCH_TLI"
            activePreset="FULL_MISSION"
            operationMode="AUTO"
            soundState={soundState}
            cameraMode="CHASE_ORBIT"
            overlays={createDefaultOverlayFlags()}
            workerError={null}
            openPanel="MENU"
            onOpenPanel={onOpenPanel}
            onDismissError={vi.fn()}
            onOpenLearn={onOpenLearn}
            onOpenHelp={vi.fn()}
            onCommand={vi.fn()}
            onSelectStage={vi.fn()}
            onSelectPreset={vi.fn()}
            onOperationModeChange={vi.fn()}
            onToggleMute={vi.fn()}
            onToggleMusic={vi.fn()}
            onToggleSfx={vi.fn()}
            onCameraModeChange={vi.fn()}
            onToggleOverlay={vi.fn()}
            flightStats={<div />}
            scaleBar={<div />}
            dsky={<div />}
            attitude={<div />}
            controls={<div />}
            agc={<div />}
            guidance={<div />}
            vehicle={<div />}
          />
        </ObservatoryPopupProvider>
      );
    });

    act(() => get("phone-learn").click());
    expect(onOpenPanel).toHaveBeenCalledWith(null);
    expect(onOpenLearn).toHaveBeenCalledTimes(1);
  });
});

describe("Multi-Module Learning Studio Integration", () => {
  it("switches across all 4 modules via the lesson selector and desktop tabs with distinct sources, live patches, and clean state resets", () => {
    act(() => {
      root.render(
        <MissionWhiteboardModal snapshot={descentSnapshot} phone={false} onClose={vi.fn()} />
      );
    });

    // Starts on Module 01 (Mission & Stack), while recommending Module 02 (AGC) LIVE NOW for Powered Descent
    expect(WHITEBOARD_MODULES).toHaveLength(4);
    expect(container.querySelector(".mission-guide")).not.toBeNull();
    expect(container.querySelector(".mission-live")).not.toBeNull();
    const lessons = get("wb-module-select") as HTMLSelectElement;
    expect(lessons.value).toBe("mission");
    expect(lessons.options).toHaveLength(4);
    expect(lessons.options[1].textContent).toContain("LIVE NOW");
    expect(lessons.options[0].textContent).not.toContain("LIVE NOW");
    expect(find("wb-module-bar")).toBeNull();

    // Switch to Module 02 (AGC & Info Flow)
    setSelectValue(lessons, "agc");
    expect(get("wb-module-tab-agc").getAttribute("aria-selected")).toBe("true");
    expect(latestViewerProps?.source).toBe(APOLLO11_AGC_WHITEBOARD_SOURCE);
    expect(latestViewerProps?.patches?.agc_live_banner).toBeDefined();
    expect(latestViewerProps?.patches?.core_live_ledger).toBeDefined();
    expect(latestViewerProps?.brightIds).toBeNull();
    expect(find("wb-concept-inspector")).toBeNull();
    expect(get("wb-slide-pill").textContent).toContain(`1 / ${AGC_WHITEBOARD_SLIDES.length}`);
    act(() => get("wb-btn-lab").click());
    expect(find("agc-exec-lab")).not.toBeNull();
    expect(find("wb-lab-tab-agc-exec")).not.toBeNull();

    // Click an AGC concept and open its recommended lab via Concept Inspector
    act(() => latestViewerProps?.onItemClick?.("topic_1202"));
    expect(get("wb-concept-inspector").textContent).toContain("1202");
    act(() => get("wb-concept-open-lab").click());
    expect(find("agc-exec-lab")).not.toBeNull();

    // Switch to Module 03 (Orbits & Rendezvous)
    act(() => get("wb-module-tab-rendezvous").click());
    expect(get("wb-module-tab-rendezvous").getAttribute("aria-selected")).toBe("true");
    expect(latestViewerProps?.source).toBe(APOLLO11_RENDEZVOUS_WHITEBOARD_SOURCE);
    expect(latestViewerProps?.patches?.orb_live_banner).toBeDefined();
    expect(latestViewerProps?.patches?.orb_live_marker).toBeDefined();
    expect(latestViewerProps?.brightIds).toBeNull();
    expect(find("wb-concept-inspector")).toBeNull();
    expect(get("wb-slide-pill").textContent).toContain(
      `1 / ${RENDEZVOUS_WHITEBOARD_SLIDES.length}`
    );
    expect(find("rendezvous-phasing-lab")).not.toBeNull();
    expect(find("wb-lab-tab-rendezvous-phasing")).not.toBeNull();

    // Advance slide on Module 03, then switch to Module 04 (Reentry Corridor) and verify clean reset
    act(() => get("wb-slide-next").click());
    expect(latestViewerProps?.brightIds).not.toBeNull();
    act(() => get("wb-module-tab-reentry").click());
    expect(get("wb-module-tab-reentry").getAttribute("aria-selected")).toBe("true");
    expect(latestViewerProps?.source).toBe(APOLLO11_REENTRY_WHITEBOARD_SOURCE);
    expect(latestViewerProps?.patches?.ent_live_banner).toBeDefined();
    expect(latestViewerProps?.patches?.ent_live_marker).toBeDefined();
    expect(latestViewerProps?.brightIds).toBeNull();
    expect(get("wb-slide-pill").textContent).toContain(`1 / ${REENTRY_WHITEBOARD_SLIDES.length}`);
    expect(find("reentry-corridor-lab")).not.toBeNull();
    expect(find("wb-lab-tab-reentry-corridor")).not.toBeNull();

    // Switch back to Module 01 (Mission & Stack) and verify the separate lab drawer is gone
    act(() => get("wb-module-tab-mission").click());
    expect(container.querySelector(".mission-guide")).not.toBeNull();
    expect(find("wb-lab-drawer")).toBeNull();
  });

  it("switches across all 4 modules via the phone <select> dropdown and swaps mobile LAB panes cleanly", () => {
    act(() => {
      root.render(
        <MissionWhiteboardModal snapshot={reentrySnapshot} phone={true} onClose={vi.fn()} />
      );
    });

    const select = get("wb-module-select") as HTMLSelectElement;
    expect(select.value).toBe("mission");
    expect(select.options).toHaveLength(4);
    expect(select.options[3]?.textContent).toContain("LIVE NOW");

    setSelectValue(select, "agc");
    expect(latestViewerProps?.source).toBe(APOLLO11_AGC_WHITEBOARD_SOURCE);
    act(() => get("wb-mobile-tab-lab").click());
    expect(find("agc-exec-lab")).not.toBeNull();

    setSelectValue(get("wb-module-select") as HTMLSelectElement, "rendezvous");
    expect(find("rendezvous-phasing-lab")).not.toBeNull();

    setSelectValue(get("wb-module-select") as HTMLSelectElement, "reentry");
    expect(find("reentry-corridor-lab")).not.toBeNull();

    act(() => get("wb-mobile-tab-board").click());
    expect(latestViewerProps?.source).toBe(APOLLO11_REENTRY_WHITEBOARD_SOURCE);
    expect(latestViewerProps?.patches?.ent_live_banner).toBeDefined();
  });

  it("recommends the live-relevant module across alarms, CPU overload, and all 5 mission stages", () => {
    expect(recommendWhiteboardModuleForSnapshot(null)).toBe("mission");
    expect(recommendWhiteboardModuleForSnapshot(launchSnapshot)).toBe("mission");
    expect(recommendWhiteboardModuleForSnapshot(cislunarSnapshot)).toBe("mission");
    expect(recommendWhiteboardModuleForSnapshot(descentSnapshot)).toBe("agc");
    expect(recommendWhiteboardModuleForSnapshot(ascentSnapshot)).toBe("rendezvous");
    expect(recommendWhiteboardModuleForSnapshot(reentrySnapshot)).toBe("reentry");

    // Active 1202 alarm overrides any mission stage to recommend Module 02 (AGC)
    const alarmOnLaunch: ObservatorySnapshot = {
      ...launchSnapshot,
      agc: {
        ...launchSnapshot.agc,
        dsky: { ...launchSnapshot.agc.dsky, alarmCode: 0o1202 },
      },
    };
    expect(recommendWhiteboardModuleForSnapshot(alarmOnLaunch)).toBe("agc");

    // High Executive CPU load (>= 85%) overrides any mission stage to recommend Module 02 (AGC)
    const highExecOnAscent: ObservatorySnapshot = {
      ...ascentSnapshot,
      agc: {
        ...ascentSnapshot.agc,
        execLoadPct: 88,
      },
    };
    expect(recommendWhiteboardModuleForSnapshot(highExecOnAscent)).toBe("agc");

    // Registry lookup returns matching descriptor for every module ID
    for (const mod of WHITEBOARD_MODULES) {
      expect(getWhiteboardModule(mod.id)).toBe(mod);
    }
  });
});

describe("AgcExecLab", () => {
  it("supports 1202 preset, Nominal P63 preset, Sync from Live AGC, and interactive DAP phase plane tab", () => {
    act(() => {
      root.render(<AgcExecLab snapshot={descentSnapshot} />);
    });

    // Starts on Apollo 11 1202 preset
    expect(find("agc-exec-lab")).not.toBeNull();
    expect(get("agc-alarm-badge").textContent).toContain("1202");

    // Switch to Nominal P63 preset -> alarm clears
    act(() => get("agc-preset-nominal").click());
    expect(get("agc-alarm-badge").textContent).not.toContain("1202");

    // Restore 1202 preset
    act(() => get("agc-preset-1202").click());
    expect(get("agc-alarm-badge").textContent).toContain("1202");

    // Sync from Live AGC displays synced source banner
    act(() => get("agc-sync-live").click());
    expect(get("agc-synced-banner").textContent).toContain("SYNCED LIVE AGC");

    // Switch to DAP Phase Plane tab -> renders SVG and toggles deadbands
    act(() => get("agc-lab-tab-dap").click());
    expect(find("dap-phase-svg")).not.toBeNull();
    expect(get("dap-deadband-tight").getAttribute("aria-pressed")).toBe("true");
    act(() => get("dap-deadband-wide").click());
    expect(get("dap-deadband-wide").getAttribute("aria-pressed")).toBe("true");
    act(() => get("dap-sync-live").click());
    expect(get("dap-synced-banner").textContent).toContain("SYNCED LIVE DAP");
  });
});

describe("RendezvousPhasingLab", () => {
  it("snaps to Apollo 11 26.6° TPI, syncs from live sim, and renders the lunar orbit SVG", () => {
    act(() => {
      root.render(<RendezvousPhasingLab snapshot={ascentSnapshot} />);
    });

    expect(find("rendezvous-phasing-lab")).not.toBeNull();
    expect(find("rendezvous-phasing-svg")).not.toBeNull();

    // Snap Apollo 11 TPI opens the 26.6° TPI window immediately
    act(() => get("phasing-snap-tpi").click());
    expect(get("phasing-status-badge").textContent).toContain("26.6° TPI WINDOW OPEN");
    expect(get("phasing-time-to-tpi").textContent).toBe("OPEN NOW");

    // Trailing far behind (+30°) switches to catch-up regime
    act(() => get("phasing-trailing-far").click());
    expect(get("phasing-status-badge").textContent).toContain("COELLIPTIC CATCH-UP");

    // Sync from Live Sim populates from ascent snapshot and displays banner
    act(() => get("phasing-sync-live").click());
    expect(get("phasing-synced-banner").textContent).toContain("SYNCED:");
  });
});

describe("ReentryCorridorLab", () => {
  it("supports Skip-Out, LEO, Nominal presets, Sync from Live Sim, and renders non-degenerate corridor wedge paths", () => {
    act(() => {
      root.render(<ReentryCorridorLab snapshot={reentrySnapshot} />);
    });

    expect(find("reentry-corridor-lab")).not.toBeNull();
    const svg = get("reentry-corridor-svg");
    expect(get("reentry-verdict-badge").textContent).toContain("NOMINAL");

    // Verify all 3 filled corridor wedge <path> elements are non-degenerate closed polygons
    const wedgePaths = Array.from(svg.querySelectorAll("path")).filter((p) => {
      const fill = p.getAttribute("fill") ?? "";
      return fill.startsWith("rgba(");
    });
    expect(wedgePaths).toHaveLength(3);
    const uniqueDs = new Set<string>();
    for (const pathEl of wedgePaths) {
      const d = pathEl.getAttribute("d") ?? "";
      expect(d.startsWith("M ")).toBe(true);
      expect(d.endsWith("Z")).toBe(true);
      expect(d).not.toContain("NaN");
      expect(d).not.toContain("Infinity");
      const vertices = d.match(/[ML]\s*-?\d+(?:\.\d+)?\s+-?\d+(?:\.\d+)?/g) ?? [];
      expect(vertices.length).toBeGreaterThanOrEqual(3);
      uniqueDs.add(d);
    }
    expect(uniqueDs.size).toBe(3);

    // Skip-Out preset triggers skip-out verdict
    act(() => get("reentry-preset-skip").click());
    expect(get("reentry-verdict-badge").textContent).toContain("SKIP");
    expect(get("reentry-hornet-miss").textContent).toContain("SKIPPED");

    // LEO preset lowers specific kinetic energy to ~1.0x LEO
    act(() => get("reentry-preset-leo").click());
    expect(get("reentry-kpi-energy").textContent).toContain("1.00× LEO");

    // Nominal preset restores Apollo 11 lunar return corridor capture (~2.0x LEO)
    act(() => get("reentry-preset-nominal").click());
    expect(get("reentry-verdict-badge").textContent).toContain("NOMINAL");
    expect(get("reentry-kpi-energy").textContent).toContain("1.99× LEO");

    // Sync from Live Sim displays synced banner
    act(() => get("reentry-sync-live").click());
    expect(get("reentry-synced-banner").textContent).toContain("SYNCED:");
  });
});
