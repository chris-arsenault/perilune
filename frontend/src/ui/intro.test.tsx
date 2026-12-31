// @vitest-environment happy-dom
import { act } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import { App } from "../App";
import type {
  ObservatorySnapshot,
  SimCommand,
  VectorRendererHandle,
  WorkerToUiMessage,
} from "../contracts";
import { createStageController } from "../sim/stageDirector";
import { DESKTOP_TOUR, PHONE_TOUR } from "./guidedTour";
import type { SimClient } from "./simClient";

let container: HTMLDivElement;
let root: Root;
let sent: SimCommand[];
let listener: (msg: WorkerToUiMessage) => void;

const client: SimClient = {
  send: (command) => sent.push(command),
  subscribe: (l) => {
    listener = l;
    return () => {};
  },
  dispose: () => {},
};

const renderer = {
  setTerrainMeta: vi.fn(),
  updateSnapshot: vi.fn(),
  resize: vi.fn(),
  setCameraMode: vi.fn(),
  setOverlays: vi.fn(),
  setGraphicsSettings: vi.fn(),
  getGraphicsSettings: vi.fn(),
  orbitCamera: vi.fn(),
  zoomCamera: vi.fn(),
  getCameraState: () => ({
    mode: "CHASE_ORBIT",
    azimuthRad: 0,
    elevationRad: 0,
    distanceM: 20,
    fovDeg: 45,
  }),
  render: vi.fn(),
  dispose: vi.fn(),
} as unknown as VectorRendererHandle;

const snapshot: ObservatorySnapshot = createStageController(
  "LAUNCH_TLI",
  "LAUNCH_FULL"
).getSnapshot();

const find = (testId: string) => document.querySelector<HTMLElement>(`[data-testid="${testId}"]`);

function press(testId: string): void {
  const el = find(testId);
  if (!el) throw new Error(`${testId} is not on the page`);
  act(() => el.click());
}

function openApp({ paused = true } = {}): void {
  act(() => root.render(<App simClient={client} rendererFactory={() => renderer} />));
  act(() => listener({ type: "SNAPSHOT", snapshot: { ...snapshot, paused } }));
}

const pauses = () => sent.flatMap((c) => (c.type === "SET_PAUSED" ? [c.paused] : []));
const tourTitle = () => document.querySelector(".driver-popover-title")?.textContent ?? null;
const highlighted = () => document.querySelector(".driver-active-element");
const pressNext = () =>
  act(() => document.querySelector<HTMLElement>(".driver-popover-next-btn")?.click());

beforeEach(() => {
  (globalThis as unknown as { IS_REACT_ACT_ENVIRONMENT: boolean }).IS_REACT_ACT_ENVIRONMENT = true;
  window.localStorage.clear();
  sent = [];
  container = document.createElement("div");
  document.body.appendChild(container);
  root = createRoot(container);
});

afterEach(() => {
  act(() => root.unmount());
  container.remove();
  vi.unstubAllGlobals();
});

describe("Splash screen", () => {
  it("comes back next time after OK, but not after HIDE PERMANENTLY", () => {
    openApp();
    press("splash-ok");
    expect(find("splash-screen")).toBeNull();

    act(() => root.unmount());
    root = createRoot(container);
    openApp();
    press("splash-hide");
    expect(find("splash-screen")).toBeNull();

    act(() => root.unmount());
    root = createRoot(container);
    openApp();
    expect(find("splash-screen")).toBeNull();
    expect(find("btn-help")).not.toBeNull();
  });

  it("keeps keyboard shortcuts away from the simulation until it is closed", () => {
    const space = () =>
      act(() => {
        window.dispatchEvent(new KeyboardEvent("keydown", { code: "Space", key: " " }));
      });
    openApp();
    space();
    expect(pauses()).toEqual([true]);
    press("splash-ok");
    expect(pauses()).toEqual([true, false]);
    act(() => listener({ type: "SNAPSHOT", snapshot: { ...snapshot, paused: false } }));
    space();
    expect(pauses()).toEqual([true, false, true]);
  });
});

describe("Help", () => {
  it("opens from the ? button, changes topic, documents Stage 4 ASCENT and Stage 5 RETURN, and leads to the tour", () => {
    openApp();
    expect(find("splash-screen")?.textContent).toContain("195 hours");
    expect(find("splash-screen")?.textContent).toContain("Pacific");
    press("splash-ok");
    press("btn-help");
    press("help-topic-missions");
    expect(find("help-content")?.textContent).toContain("ASCENT");
    expect(find("help-content")?.textContent).toContain("TPI RNDZ");
    expect(find("help-content")?.textContent).toContain("RETURN");
    expect(find("help-content")?.textContent).toContain("ENTRY EI");
    expect(find("help-content")?.textContent).toContain("USS Hornet");
    press("help-topic-alarm");
    expect(find("help-content")?.textContent).toContain("alarm 1202");
    press("help-topic-credits");
    const creditsContent = find("help-content");
    expect(creditsContent?.textContent).toContain("Utilized packages");
    expect(creditsContent?.textContent).toContain("Volvelle");
    expect(creditsContent?.textContent).toContain("Arconis");
    expect(creditsContent?.textContent).toContain("Voltaflora");
    expect(creditsContent?.textContent).toContain("Inspired by");
    expect(creditsContent?.textContent).toContain("Chimera");
    const links = [...(creditsContent?.querySelectorAll("a") ?? [])].map((a) =>
      a.getAttribute("href")
    );
    expect(links).toEqual([
      "https://volvelle.ahara.io",
      "https://arconis.ahara.io",
      "https://voltaflora.ahara.io",
      "https://www.chimera.audio/",
    ]);
    press("help-tour");
    expect(find("help-modal")).toBeNull();
    expect(tourTitle()).toBe(DESKTOP_TOUR[0].title);
  });
});

describe("Guided tour", () => {
  // Reduced motion makes each step appear at once
  const useScreen = (phone: boolean) =>
    vi.stubGlobal("matchMedia", (query: string) => ({
      matches: query.includes("reduced-motion") || phone,
      addEventListener: () => {},
      removeEventListener: () => {},
    }));

  for (const [name, steps, phone] of [
    ["desktop", DESKTOP_TOUR, false],
    ["phone", PHONE_TOUR, true],
  ] as const) {
    it(`pauses, shows every ${name} display, and resumes`, () => {
      useScreen(phone);
      openApp();
      press("splash-tour");
      expect(pauses()).toEqual([true]);
      for (const step of steps) {
        expect(tourTitle()).toBe(step.title);
        expect(highlighted()).toBe(document.querySelector(step.element));
        if (step.inspectorTab) {
          expect(
            find(`tab-${step.inspectorTab.toLowerCase()}`)?.getAttribute("aria-selected")
          ).toBe("true");
        }
        pressNext();
      }
      expect(tourTitle()).toBeNull();
      expect(find("phone-sheet")).toBeNull();
      expect(pauses()).toEqual([true, false]);
    });
  }

  it("goes back to the previous display, and resumes when ended early", () => {
    const click = (selector: string) =>
      act(() => document.querySelector<HTMLElement>(selector)?.click());
    useScreen(false);
    openApp();
    press("splash-tour");
    const guidance = DESKTOP_TOUR.findIndex((s) => s.inspectorTab === "GUIDANCE");
    for (let i = 0; i < guidance; i++) pressNext();
    expect(find("tab-guidance")?.getAttribute("aria-selected")).toBe("true");
    click(".driver-popover-prev-btn");
    expect(find("tab-agc")?.getAttribute("aria-selected")).toBe("true");
    click(".driver-popover-close-btn");
    expect(tourTitle()).toBeNull();
    expect(pauses()).toEqual([true, false]);
  });

  it("leaves a simulation paused if it was paused before", () => {
    openApp();
    press("splash-ok");
    press("btn-help");
    press("help-tour");
    act(() => document.querySelector<HTMLElement>(".driver-popover-close-btn")?.click());
    expect(tourTitle()).toBeNull();
    expect(pauses()).toEqual([true, false]);
  });
});
