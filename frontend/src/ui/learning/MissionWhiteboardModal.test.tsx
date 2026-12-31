// @vitest-environment happy-dom

import { StrictMode, act } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";

import type { ObservatorySnapshot } from "../../contracts";
import { createDefaultOverlayFlags } from "../../renderer";
import { createStageController } from "../../sim/stageDirector";
import { ObservatoryPopupProvider } from "../ObservatoryPopup";
import { PhoneShell } from "../PhoneShell";
import { TopBar } from "../TopBar";
import {
  WHITEBOARD_MODULES,
  getWhiteboardModule,
  recommendWhiteboardModuleForSnapshot,
} from "./whiteboardRegistry";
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
  const render = (snapshot: ObservatorySnapshot | null, phone = false) =>
    act(() => {
      root.render(
        <StrictMode>
          <MissionWhiteboardModal snapshot={snapshot} phone={phone} onClose={vi.fn()} />
        </StrictMode>
      );
    });
  const choose = (id: string) => setSelectValue(get("wb-module-select") as HTMLSelectElement, id);
  const menu = () => container.querySelector<HTMLSelectElement>(".volvelle-nav select")!;
  const scene = (id: string) => setSelectValue(menu(), id);
  const slider = (id: string) =>
    container.querySelector<HTMLInputElement>(`[data-volvelle-control="${id}"] input`)!;
  const item = (id: string) => container.querySelector(`[data-volvelle-raw-id="${id}"]`)!;
  const value = (id: string) => item(id).textContent;
  const action = (name: string) =>
    Array.from(container.querySelectorAll("button")).find((el) => el.textContent === name)!;
  const click = (name: string) => act(() => action(name).click());

  const activePanel = ".volvelle-panel:not(.is-panel-hidden)";
  const examples = () =>
    Array.from(
      container.querySelectorAll<HTMLButtonElement>(".volvelle-preset-bar:not([hidden]) button")
    );
  const applyExample = (name: string) =>
    act(() =>
      examples()
        .find((el) => el.textContent === name)!
        .click()
    );
  const title = () => container.querySelector(".volvelle-concept-popover__title")?.textContent;
  const open = (id: string) => {
    const trigger = container.querySelector(`${activePanel} [data-concept="${id}"]`)!;
    act(() => {
      trigger.dispatchEvent(new MouseEvent("click", { bubbles: true }));
    });
  };

  it("mounts one lesson at a time and navigates every experiment using real Volvelle controls", () => {
    render(null);
    for (const id of ["agc", "rendezvous", "reentry"]) {
      choose(id);
      expect(container.querySelectorAll(".volvelle-figure")).toHaveLength(1);
      expect(action("Follow Live").disabled).toBe(true);
      const options = Array.from(menu().options, (o) => o.value);
      expect(options).toHaveLength(6);
      for (const [index, chapter] of options.entries()) {
        if (index) click("Next →");
        expect(menu().value).toBe(chapter);
        const panels = container.querySelectorAll(".volvelle-panel:not(.is-panel-hidden)");
        expect(panels).toHaveLength(2);
        expect(panels[1].querySelector("[data-concept]")).not.toBeNull();
        const target = panels[0].querySelector("[data-concept]")!;
        act(() => {
          target.dispatchEvent(new KeyboardEvent("keydown", { key: "Enter", bubbles: true }));
        });
        expect(title()).toBeTruthy();
        expect(
          container.querySelector(".volvelle-concept-popover__summary")?.textContent
        ).toBeTruthy();
        click("Close");
        expect(examples()).toHaveLength(3);
        expect(activeSliders().length).toBeGreaterThan(0);
        for (const bound of ["min", "max"] as const) {
          for (const control of activeSliders()) setRangeValue(control, Number(control[bound]));
          for (const panel of panels) expect(panel.innerHTML).not.toMatch(/NaN|Infinity|undefined/);
        }
        click("Reset");
      }
    }
    choose("mission");
    expect(menu().value).toBe("overview");
    expect(container.querySelectorAll(".volvelle-figure")).toHaveLength(1);
  });

  it("explains the active steering loop and compares the two workspace failures", () => {
    render(null);
    choose("agc");
    open("platform");
    expect(title()).toContain("rocket");
    applyExample("Landing");
    expect(title()).toBeUndefined();
    open("landingSensor");
    expect(title()).toContain("ground");
    scene("alarm");
    expect(title()).toBeUndefined();
    applyExample("Radar off");
    expect(value("poolAnswer")).toBe("Jobs fit");
    applyExample("Alarm 1202");
    expect(value("poolAnswer")).toBe("Alarm 1202");
    expect(value("used0")).toContain("full");
    applyExample("Alarm 1201");
    expect(value("poolAnswer")).toBe("Alarm 1201");
    expect(value("used1")).toContain("full");
    open("vector");
    expect(title()).toContain("1201");
  });

  it("moves Eagle at a selected waypoint and shows the consequence of missing the braking burn", () => {
    render(null);
    choose("rendezvous");
    open("cdh");
    expect(title()).toContain("CDH");
    expect(slider("step").valueAsNumber).toBe(2);
    expect(value("routeAnswer")).toBe("Hold below Columbia");
    scene("transfer");
    applyExample("No braking");
    const drift = parseFloat(value("arcAnswer")!);
    expect(drift).toBeGreaterThan(0);
    applyExample("Half burn");
    expect(Math.abs(parseFloat(value("arcAnswer")!) - drift / 2)).toBeLessThanOrEqual(1);
    applyExample("Match");
    expect(value("arcAnswer")).toBe("Speeds matched");
  });

  it("samples one return across altitude and blackout and selects chute milestones", () => {
    render(null);
    choose("reentry");
    scene("corridor");
    applyExample("On target");
    const peak = value("loadsData3");
    setRangeValue(slider("cursor"), 0);
    expect(value("loadsData1")).toBe("11.00 km/s");
    expect(value("loadsData3")).toBe(peak);
    scene("blackout");
    expect(value("radioData0")).toBe("Clear");
    const dot = container.querySelector(`${activePanel} [data-volvelle-handle]`)!;
    act(() => {
      dot.dispatchEvent(
        new KeyboardEvent("keydown", { key: "ArrowRight", shiftKey: true, bubbles: true })
      );
    });
    expect(value("radioData0")).toBe("Clear");
    scene("corridor");
    expect(slider("cursor").valueAsNumber).toBe(1);
    setRangeValue(slider("cursor"), 32);
    scene("blackout");
    expect(value("radioData0")).toBe("Blackout");
    scene("chutes");
    open("drogues");
    expect(value("descentAnswer")).toBe("Two drogues");
    expect(title()).toContain("small canopies");
    open("mains");
    expect(value("descentAnswer")).toBe("Three main parachutes");
  });

  it("uses the same AGC workload through priority restart and compares both coast bands", () => {
    render(launchSnapshot);
    choose("agc");
    scene("radio");
    applyExample("Near Earth");
    expect(value("signalAnswer")).toBe("2.7 ms round trip");
    applyExample("At Moon");
    expect(value("latencyAnswer")).toBe("25 local checks");
    scene("memory");
    expect(value("oct1")).toBe("77725 octal");
    setRangeValue(slider("word"), 42);
    expect(value("oct1")).toBe(value("oct0"));
    scene("alarm");
    expect(value("poolAnswer")).toBe("Alarm 1202");
    expect(value("baseline")).toBe("92 ms");
    setRangeValue(slider("radar"), 0);
    expect(value("poolAnswer")).toBe("Jobs fit");
    click("Next →");
    expect(value("job4")).toBe("Running");
    setRangeValue(slider("radar"), 13);
    expect(value("job4")).toBe("Dropped");
    expect(value("job0")).toBe("Protected");
    expect(value("reliefValue1")).toBe("85%");
    setRangeValue(slider("background"), 0);
    scene("alarm");
    setRangeValue(slider("radar"), 0);
    setRangeValue(slider("guidance"), 80);
    expect(value("poolAnswer")).toBe("Alarm 1201");
    scene("steer");
    expect(value("verdict0")).toBe("+JET");
    expect(value("verdict1")).toBe("Coast");
    setRangeValue(slider("rate"), 3);
    expect(value("verdict0")).toBe("-JET");
  });

  it("keeps the time comparison separate from the zoomed-in optical cue and follows real radar", () => {
    render(launchSnapshot, true);
    choose("rendezvous");
    scene("cue");
    expect(action("Sync to Live").disabled).toBe(true);
    expect(value("sightAnswer")).toBe("Window open");
    setRangeValue(slider("approach"), 5);
    expect(value("sightAnswer")).toBe("Keep coasting");
    click("Next →");
    expect(slider("phase").valueAsNumber).toBe(10);
    expect(parseFloat(value("until0")!)).toBeGreaterThan(parseFloat(value("until1")!));
    setRangeValue(slider("phase"), -1);
    expect(value("clockAnswer")).toBe("Window passed");
    scene("cue");
    expect(slider("approach").valueAsNumber).toBe(5);
    click("Reset");
    expect(value("sightAnswer")).toBe("Window open");
    render(
      {
        ...ascentSnapshot,
        phase: "TPI_BURN",
        ascent: {
          ...ascentSnapshot.ascent!,
          deltaAltitudeM: 16000,
          csmPhaseAngleDeg: 2.4,
          csmRangeM: 82400,
          radarLocked: true,
        },
      },
      true
    );
    expect(container.querySelector(".mission-live")?.textContent).toContain("82.40 km");
    click("Follow Live");
    expect(slider("height").valueAsNumber).toBe(16);
    expect(slider("approach").valueAsNumber).toBeCloseTo(2.4);
    setRangeValue(slider("height"), 30);
    expect(action("Follow Live").getAttribute("aria-pressed")).toBe("false");
    expect(menu().value).toBe("cue");
  });

  it("replots the entry path as the angle changes and follows blackout through splashdown", () => {
    render(reentrySnapshot);
    choose("reentry");
    scene("corridor");
    const track = () =>
      container
        .querySelector('[data-volvelle-panel="path"] .volvelle-line.volvelle-tone--accent path')
        ?.getAttribute("d");
    const baseline = track();
    expect(baseline).toBeTruthy();
    expect(value("loadsAnswer")).toBe("Captured");
    setRangeValue(slider("gamma"), -4.5);
    expect(track()).not.toBe(baseline);
    expect(value("loadsAnswer")).toBe("Skip out");
    setRangeValue(slider("gamma"), -9);
    expect(value("loadsAnswer")).toBe("Overload");
    click("Reset");
    scene("energy");
    setRangeValue(slider("speed"), 7.8);
    expect(value("peak1")).toBe(value("peak0"));
    expect(value("energyAnswer")).toContain("1.00×");
    click("Follow Live");
    render({
      ...reentrySnapshot,
      phase: "ENTRY_PLASMA",
      reentry: { ...reentrySnapshot.reentry!, commBlackout: true },
    });
    expect(menu().value).toBe("blackout");
    expect(value("radioData3")).toBe("Lost");
    render({
      ...reentrySnapshot,
      phase: "DROGUE_DEPLOY",
      reentry: { ...reentrySnapshot.reentry!, earthAltitudeM: 6000 },
    });
    expect(menu().value).toBe("chutes");
    expect(value("descentAnswer")).toBe("Two drogues");
    setRangeValue(slider("altitude"), 2800);
    expect(value("descentAnswer")).toBe("Three main parachutes");
    setRangeValue(slider("altitude"), 0);
    expect(value("descentAnswer")).toBe("Splashdown");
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
