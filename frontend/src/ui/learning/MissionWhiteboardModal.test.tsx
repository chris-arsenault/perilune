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
import { LaunchWindowLab } from "./LaunchWindowLab";
import { ReentryCorridorLab } from "./ReentryCorridorLab";
import { RendezvousPhasingLab } from "./RendezvousPhasingLab";
import { RocketEquationLab } from "./RocketEquationLab";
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
import {
  APOLLO11_WHITEBOARD_SOURCE,
  WHITEBOARD_FRAME_CHILDREN,
  WHITEBOARD_SLIDES,
  expandWhiteboardBrightIds,
} from "./whiteboardSource";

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
      const slide = WHITEBOARD_SLIDES[index];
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
  it("mounts ArconisViewer in dark theme with live patches, advances walkthrough slides, and clears dimming cleanly", () => {
    const onClose = vi.fn();
    act(() => {
      root.render(
        <MissionWhiteboardModal snapshot={launchSnapshot} phone={false} onClose={onClose} />
      );
    });

    expect(find("mission-whiteboard-modal")).not.toBeNull();
    expect(latestViewerProps).not.toBeNull();
    expect(latestViewerProps?.theme).toBe("dark");
    expect(latestViewerProps?.showGrid).toBe(true);
    expect(latestViewerProps?.hideSlideFrames).toBe(true);
    expect(latestViewerProps?.patches?.live_craft_marker).toBeDefined();
    expect(latestViewerProps?.patches?.live_status_banner).toBeDefined();
    expect(latestViewerProps?.brightIds).toBeNull();
    expect(get("wb-slide-pill").textContent).toContain("1 / 7");

    // Step forward from 1 / 7 (Overview) -> 2 / 7 (Stack & Rocket Equation)
    act(() => get("wb-slide-next").click());
    expect(get("wb-slide-pill").textContent).toContain("2 / 7");
    expect(mockHandle.goToSlide).toHaveBeenCalledWith("walkthrough", 1, { animate: true });
    expect(latestViewerProps?.brightIds).toEqual(
      expandWhiteboardBrightIds(WHITEBOARD_SLIDES[1].focusIds)
    );
    expect(latestViewerProps?.brightIds).toContain("deltav_formula");
    expect(latestViewerProps?.brightIds).toContain("live_mass_ledger");

    // Step forward to 3 / 7 (EPO) -> includes topic_epo child nodes & live sequence marker/banner
    act(() => get("wb-slide-next").click());
    expect(get("wb-slide-pill").textContent).toContain("3 / 7");
    expect(latestViewerProps?.brightIds).toContain("epo_explain");
    expect(latestViewerProps?.brightIds).toContain("epo_numbers");
    expect(latestViewerProps?.brightIds).toContain("live_epo_note");
    expect(latestViewerProps?.brightIds).toContain("live_craft_marker");
    expect(latestViewerProps?.brightIds).toContain("live_status_banner");

    // Clicking active slide pill exits dimming cleanly
    act(() => get("wb-slide-pill").click());
    expect(latestViewerProps?.brightIds).toBeNull();

    // Step back twice to 1 / 7 (Overview clears dimming)
    act(() => get("wb-slide-prev").click());
    act(() => get("wb-slide-prev").click());
    expect(get("wb-slide-pill").textContent).toContain("1 / 7");
    expect(mockHandle.goToSlide).toHaveBeenCalledWith("walkthrough", 0, { animate: true });
    expect(latestViewerProps?.brightIds).toBeNull();

    // Overview / Fit calls handle.fit()
    act(() => get("wb-btn-fit").click());
    expect(mockHandle.fit).toHaveBeenCalledTimes(1);
  });

  it("expands all frame children deterministically for slides 2..7", () => {
    expect(WHITEBOARD_FRAME_CHILDREN.topic_epo).toEqual([
      "epo_explain",
      "epo_numbers",
      "live_epo_note",
    ]);
    expect(WHITEBOARD_FRAME_CHILDREN.topic_deltav).toEqual([
      "deltav_formula",
      "deltav_explain",
      "deltav_staging",
      "live_deltav_note",
    ]);
    expect(WHITEBOARD_FRAME_CHILDREN.stack_frame).toContain("live_mass_ledger");
    expect(WHITEBOARD_FRAME_CHILDREN.stack_frame).toContain("bar_s1c");

    // Verify slides 2..7 each expand every referenced frame to include all its children
    for (let i = 1; i < WHITEBOARD_SLIDES.length; i += 1) {
      const slide = WHITEBOARD_SLIDES[i];
      const expanded = expandWhiteboardBrightIds(slide.focusIds);
      for (const id of slide.focusIds) {
        expect(expanded).toContain(id);
        const frameChildren = WHITEBOARD_FRAME_CHILDREN[id] ?? [];
        for (const childId of frameChildren) {
          expect(expanded).toContain(childId);
        }
      }
    }
  });

  it("toggles Follow Live with exactly one flyTo call (including under StrictMode)", () => {
    const onClose = vi.fn();
    act(() => {
      root.render(
        <StrictMode>
          <MissionWhiteboardModal snapshot={launchSnapshot} phone={false} onClose={onClose} />
        </StrictMode>
      );
    });

    (mockHandle.flyTo as ReturnType<typeof vi.fn>).mockClear();
    act(() => get("wb-btn-follow").click());
    expect(get("wb-btn-follow").getAttribute("aria-pressed")).toBe("true");
    // In StrictMode dev, React runs effects once on state update (no imperative + effect duplicate)
    expect(mockHandle.flyTo).toHaveBeenCalledTimes(1);
    expect(mockHandle.flyTo).toHaveBeenCalledWith("seq_pad", { fill: 0.72, animate: true });
  });

  it("clears walkthrough dimming when clicking a dimmed item and flies to its parent concept block", () => {
    const onClose = vi.fn();
    act(() => {
      root.render(
        <MissionWhiteboardModal snapshot={launchSnapshot} phone={false} onClose={onClose} />
      );
    });

    // Move to Slide 3 (EPO) where bar_s1c / veh_s1c are dimmed
    act(() => get("wb-slide-next").click());
    act(() => get("wb-slide-next").click());
    expect(latestViewerProps?.brightIds).not.toBeNull();
    expect(latestViewerProps?.brightIds).not.toContain("veh_s1c");

    (mockHandle.flyTo as ReturnType<typeof vi.fn>).mockClear();
    act(() => {
      latestViewerProps?.onItemClick?.("bar_s1c");
    });

    // Clicking dimmed bar_s1c clears dimming and frames its full veh_s1c block
    expect(latestViewerProps?.brightIds).toBeNull();
    expect(mockHandle.flyTo).toHaveBeenCalledWith("veh_s1c", { fill: 0.72, animate: true });
    expect(get("wb-concept-inspector").textContent).toContain("S-IC First Stage");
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
    expect(latestViewerProps?.patches?.live_status_banner?.name).toContain("000:00:10");

    // Rapid same-phase updates within 250ms are held until trailing edge
    act(() => {
      vi.advanceTimersByTime(50);
      root.render(
        <MissionWhiteboardModal snapshot={withGet(15)} phone={false} onClose={onClose} />
      );
    });
    expect(latestViewerProps?.patches?.live_status_banner?.name).toContain("000:00:10");

    act(() => {
      vi.advanceTimersByTime(50);
      root.render(
        <MissionWhiteboardModal snapshot={withGet(22)} phone={false} onClose={onClose} />
      );
    });
    expect(latestViewerProps?.patches?.live_status_banner?.name).toContain("000:00:10");

    // Advancing past the 250ms window flushes the latest snapshot (GET 000:00:22)
    act(() => {
      vi.advanceTimersByTime(200);
    });
    expect(latestViewerProps?.patches?.live_status_banner?.name).toContain("000:00:22");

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

  it("inspects clicked concepts, opens related labs, and supports Follow Live across phase transitions", () => {
    const onClose = vi.fn();
    act(() => {
      root.render(
        <MissionWhiteboardModal snapshot={launchSnapshot} phone={false} onClose={onClose} />
      );
    });

    // Enable Follow Live and verify it flies to the active sequence block
    act(() => get("wb-btn-follow").click());
    expect(get("wb-btn-follow").getAttribute("aria-pressed")).toBe("true");
    expect(mockHandle.flyTo).toHaveBeenCalledWith("seq_pad", { fill: 0.72, animate: true });

    // Advance snapshot to CISLUNAR_LOI / TLI_BURN -> auto-flies to seq_tli
    act(() => {
      root.render(
        <MissionWhiteboardModal snapshot={cislunarSnapshot} phone={false} onClose={onClose} />
      );
    });
    expect(mockHandle.flyTo).toHaveBeenCalledWith("seq_tli", { fill: 0.72, animate: true });

    // Clicking a diagram item opens the Concept Inspector and disengages Follow Live
    act(() => {
      latestViewerProps?.onItemClick?.("seq_tli");
    });
    expect(get("wb-btn-follow").getAttribute("aria-pressed")).toBe("false");
    expect(get("wb-concept-inspector").textContent).toContain("Trans-Lunar Injection (TLI)");

    // Clicking Focus on Board highlights and flies to related items
    act(() => get("wb-concept-focus").click());
    expect(mockHandle.flyToItems).toHaveBeenCalled();

    // Opening the related lab opens the drawer directly on Launch Window Lab
    act(() => get("wb-concept-open-lab").click());
    expect(find("wb-lab-drawer")).not.toBeNull();
    expect(find("launch-window-lab")).not.toBeNull();

    // Dismissing the concept strip hides it
    act(() => get("wb-concept-dismiss").click());
    expect(find("wb-concept-inspector")).toBeNull();
  });

  it("closes on Close button click and Escape cancel event, and supports phone BOARD/LAB tabs", () => {
    const onClose = vi.fn();
    act(() => {
      root.render(
        <MissionWhiteboardModal snapshot={launchSnapshot} phone={true} onClose={onClose} />
      );
    });

    // Phone layout starts on BOARD, switches cleanly to LAB
    expect(find("mock-arconis-viewer")).not.toBeNull();
    expect(find("wb-lab-drawer")).toBeNull();
    act(() => get("wb-mobile-tab-lab").click());
    expect(find("mock-arconis-viewer")).toBeNull();
    expect(find("wb-lab-drawer")).not.toBeNull();
    act(() => get("wb-mobile-tab-board").click());
    expect(find("mock-arconis-viewer")).not.toBeNull();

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

describe("RocketEquationLab", () => {
  it("shows the Tsiolkovsky structural wall in Saturn V vs. 1 Giant Tank mode, syncs from live sim, and updates sliders", () => {
    act(() => {
      root.render(<RocketEquationLab snapshot={launchSnapshot} />);
    });

    // Default COMPARE view shows structural wall and Saturn V 3-stage breakdown
    expect(get("rocket-structural-wall").textContent).toContain("TSIOLKOVSKY STRUCTURAL WALL");
    expect(get("rocket-saturn-breakdown").textContent).toContain("S-IC");
    expect(get("rocket-saturn-breakdown").textContent).toContain("S-II");
    expect(get("rocket-saturn-breakdown").textContent).toContain("S-IVB");

    const initialDv = get("rocket-delta-v").textContent;

    // Switching to J-2 LH2 preset (421 s) increases delta-v significantly
    act(() => get("rocket-preset-j2").click());
    expect(get("rocket-delta-v").textContent).not.toBe(initialDv);

    // Switch to Custom Single-Stage mode
    act(() => get("rocket-mode-custom").click());
    expect(find("rocket-saturn-breakdown")).toBeNull();

    // Adjust payload slider
    const payloadSlider = get("rocket-slider-payload") as HTMLInputElement;
    const beforeMass = get("rocket-liftoff-mass").textContent;
    setRangeValue(payloadSlider, 120);
    expect(get("rocket-liftoff-mass").textContent).not.toBe(beforeMass);

    // Sync from live simulation populates from active S-IC stage
    act(() => get("rocket-sync-live").click());
    expect(get("rocket-synced-banner").textContent).toContain("SYNCED STAGE");

    // Reset Apollo 11 restores COMPARE view
    act(() => get("rocket-reset").click());
    expect(find("rocket-saturn-breakdown")).not.toBeNull();
    expect(find("rocket-synced-banner")).toBeNull();
  });

  it("keeps all synced slider values clamped to [min, max] and step-aligned for null and depleted stages", () => {
    const assertSlidersInBounds = () => {
      for (const id of [
        "rocket-slider-payload",
        "rocket-slider-dry",
        "rocket-slider-propellant",
        "rocket-slider-isp",
      ]) {
        const input = get(id) as HTMLInputElement;
        const val = Number(input.value);
        const min = Number(input.min);
        const max = Number(input.max);
        const step = Number(input.step);
        expect(val).toBeGreaterThanOrEqual(min);
        expect(val).toBeLessThanOrEqual(max);
        const stepsFromMin = (val - min) / step;
        expect(Math.abs(stepsFromMin - Math.round(stepsFromMin))).toBeLessThan(1e-6);
      }
    };

    // 1. Sync with null snapshot (Pad 39A S-IC default)
    act(() => {
      root.render(<RocketEquationLab snapshot={null} />);
    });
    act(() => get("rocket-sync-live").click());
    assertSlidersInBounds();

    // 2. Sync with a depleted / tiny-propellant stage (0 kg propellant, small payload)
    const depletedSnap: ObservatorySnapshot = {
      ...launchSnapshot,
      launch: launchSnapshot.launch
        ? { ...launchSnapshot.launch, activeStage: 3, stagePropellantKg: 0 }
        : undefined,
      vehicle: {
        ...launchSnapshot.vehicle,
        mass: { ...launchSnapshot.vehicle.mass, totalMassKg: 5_550 },
        propellant: {
          ...launchSnapshot.vehicle.propellant,
          dpsFuelKg: 0,
          dpsOxidizerKg: 0,
          rcsPropellantKg: 0,
        },
      },
    };
    act(() => {
      root.render(<RocketEquationLab snapshot={depletedSnap} />);
    });
    act(() => get("rocket-sync-live").click());
    assertSlidersInBounds();
  });
});

describe("LaunchWindowLab", () => {
  it("snaps from a 0-degree deep space miss to optimal 39.5-degree Lunar SOI capture and renders live sim windows", () => {
    const snapWithWindows: ObservatorySnapshot = {
      ...launchSnapshot,
      mission: {
        continuousMission: true,
        activeLeg: "LAUNCH",
        missionElapsedSec: 1800,
        handoffCount: 0,
        tliWindowSec: 9840,
        doiWindowSec: null,
        ascentWindowSec: null,
        teiWindowSec: null,
        mcc2DeltaVMps: null,
        smJettisoned: false,
        propellants: {
          s1cPropKg: 0,
          s2PropKg: 0,
          s4bPropKg: 69_700,
          spsPropKg: 18_100,
          smRcsPropKg: 572,
          lmDpsFuelKg: 3_154,
          lmDpsOxKg: 5_046,
          lmApsPropKg: 2_320,
          lmRcsPropKg: 287,
          lmGearDeployFrac: 0,
          lmUndocked: false,
          lmStaged: false,
          smJettisoned: false,
        },
      },
    };

    act(() => {
      root.render(<LaunchWindowLab snapshot={snapWithWindows} />);
    });

    // Initially aiming straight at Moon NOW (0 deg) misses into deep space
    expect(find("launch-window-svg")).not.toBeNull();
    expect(get("window-status-badge").textContent).toBe("DEEP SPACE MISS");

    // Snap to Optimal Lead (~39.5 deg) captures cleanly into Lunar SOI
    act(() => get("window-snap-optimal").click());
    expect(get("window-status-badge").textContent).toBe("LUNAR SOI CAPTURE");

    // Live Sim Solved Windows table lists TLI, DOI, ASCENT, TEI with live countdown
    expect(get("live-window-tli").textContent).toContain("T-2h 14m");
    expect(get("live-window-doi").textContent).toContain("PENDING");
    expect(get("live-window-ascent").textContent).toContain("PENDING");
    expect(get("live-window-tei").textContent).toContain("PENDING");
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
  it("switches across all 4 modules via desktop tabs with distinct sources, live patches, and clean state resets", () => {
    act(() => {
      root.render(
        <MissionWhiteboardModal snapshot={descentSnapshot} phone={false} onClose={vi.fn()} />
      );
    });

    // Starts on Module 01 (Mission & Stack), while recommending Module 02 (AGC) LIVE NOW for Powered Descent
    expect(WHITEBOARD_MODULES).toHaveLength(4);
    expect(latestViewerProps?.source).toBe(APOLLO11_WHITEBOARD_SOURCE);
    expect(latestViewerProps?.patches?.live_craft_marker).toBeDefined();
    expect(get("wb-module-tab-mission").getAttribute("aria-selected")).toBe("true");
    expect(find("wb-module-live-agc")).not.toBeNull();
    expect(find("wb-module-live-mission")).toBeNull();

    // Advance slide, enable dimming, open a concept, and open the lab drawer
    act(() => get("wb-slide-next").click());
    expect(get("wb-slide-pill").textContent).toContain("2 / 7");
    expect(latestViewerProps?.brightIds).not.toBeNull();
    act(() => latestViewerProps?.onItemClick?.("seq_pdi"));
    expect(find("wb-concept-inspector")).not.toBeNull();
    act(() => get("wb-btn-lab").click());
    expect(find("rocket-equation-lab")).not.toBeNull();

    // Switch to Module 02 (AGC & Info Flow)
    act(() => get("wb-module-tab-agc").click());
    expect(get("wb-module-tab-agc").getAttribute("aria-selected")).toBe("true");
    expect(latestViewerProps?.source).toBe(APOLLO11_AGC_WHITEBOARD_SOURCE);
    expect(latestViewerProps?.patches?.agc_live_banner).toBeDefined();
    expect(latestViewerProps?.patches?.core_live_ledger).toBeDefined();
    expect(latestViewerProps?.brightIds).toBeNull();
    expect(find("wb-concept-inspector")).toBeNull();
    expect(get("wb-slide-pill").textContent).toContain(`1 / ${AGC_WHITEBOARD_SLIDES.length}`);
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

    // Switch back to Module 01 (Mission & Stack) and verify 2-tab lab drawer returns cleanly
    act(() => get("wb-module-tab-mission").click());
    expect(latestViewerProps?.source).toBe(APOLLO11_WHITEBOARD_SOURCE);
    expect(find("wb-lab-tab-rocket")).not.toBeNull();
    expect(find("wb-lab-tab-window")).not.toBeNull();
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

    setSelectValue(select, "rendezvous");
    expect(find("rendezvous-phasing-lab")).not.toBeNull();

    setSelectValue(select, "reentry");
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
