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
import { LaunchWindowLab } from "./LaunchWindowLab";
import { RocketEquationLab } from "./RocketEquationLab";
import {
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
