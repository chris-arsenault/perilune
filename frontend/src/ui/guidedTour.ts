import { driver, type Driver } from "driver.js";
import "driver.js/dist/driver.css";
import type { PhonePanel } from "./PhoneShell";

export type InspectorTab = "AGC" | "GUIDANCE" | "VEHICLE" | "MESSAGES";

export interface TourStep {
  /** Selector of the display being explained. */
  readonly element: string;
  readonly title: string;
  readonly text: string;
  /** Desktop: the inspector tab that has to be open. */
  readonly inspectorTab?: InspectorTab;
  /** Phone: the panel that has to be open; none means the bare view. */
  readonly phonePanel?: PhonePanel;
}

const STATS_TEXT =
  "The essentials at a glance: speed, height, distance, engine thrust, fuel and the current orbit.";
const DSKY_TEXT =
  "The astronauts' keyboard and display. PROG is the program that is running, and the three rows of digits are its answers.";
const AGC_TEXT =
  "The core readout of the Apollo Guidance Computer: its registers, the jobs it is juggling, and each instruction as it runs.";
const MESSAGES_TEXT =
  "Mission Control works out the numbers for each engine burn and radios them up. They appear here when they reach the spacecraft, with the exact keys to press. In AUTO a scripted crew keys them in; in MANUAL that is up to you.";
const GUIDANCE_TEXT =
  "How the computer steers. The plots show how far off course it is pointing, and the numbers below show where it is trying to go.";

export const DESKTOP_TOUR: readonly TourStep[] = [
  {
    element: ".obs-center-clear",
    title: "The flight view",
    text: "This is the flight itself, paused while you look around. Drag to turn the camera and scroll to zoom. The camera buttons at the top right include the crew's window and the KSP-style 1:1 System MAP / CHASE toggle (M to switch, Tab or SYS | EARTH | SHIP | MOON to refocus).",
  },
  {
    element: ".obs-flight-stats",
    title: "Summary bar",
    text: STATS_TEXT,
  },
  {
    element: ".obs-stage-switch",
    title: "Mission legs & checkpoints",
    text: "Apollo 11 flies continuously across all 5 legs — LAUNCH, CISLUNAR, DESCENT, ASCENT, and RETURN — with zero resets from Pad 39A to Pacific splashdown. These buttons highlight the live leg automatically and let you jump to any stage or PRESET checkpoint anytime.",
  },
  {
    element: '[aria-label="Simulation Transport Controls"]',
    title: "Time controls",
    text: "Pause, step, change speed or start again. AUTO speed hurries through the quiet parts and slows down for the important ones.",
  },
  {
    element: ".obs-dsky",
    title: "DSKY",
    text: DSKY_TEXT,
  },
  {
    element: ".obs-fdai",
    title: "8-ball",
    text: "Shows which way the spacecraft is pointing, like the artificial horizon in an aeroplane.",
  },
  {
    element: ".obs-controls",
    title: "Hand controller",
    text: "In AUTO this mirrors what the autopilot is doing. Choose MANUAL in the top bar and the scripted crew stops — the stick, keys, switches, and burns in MESSAGES are all yours. Returning to AUTO logs an out-of-alignment notice if you are off-script.",
  },
  {
    element: ".obs-inspector-shell",
    title: "AGC core",
    text: AGC_TEXT,
    inspectorTab: "AGC",
  },
  {
    element: ".obs-inspector-shell",
    title: "Autopilot and guidance",
    text: GUIDANCE_TEXT,
    inspectorTab: "GUIDANCE",
  },
  {
    element: ".obs-inspector-shell",
    title: "Vehicle",
    text: "The physical truth: weight, fuel, engines and a log of events. Compare it with what the computer believes.",
    inspectorTab: "VEHICLE",
  },
  {
    element: ".obs-inspector-shell",
    title: "Messages from Mission Control",
    text: MESSAGES_TEXT,
    inspectorTab: "MESSAGES",
  },
  {
    element: ".obs-crew-banner",
    title: "Radio calls",
    text: "What the crew and Mission Control were saying at this point in the real mission.",
  },
  {
    element: '[data-testid="btn-graphics"]',
    title: "Chimera HD graphics",
    text: "Open GFX to A/B switch in one click between ULTRA and CLASSIC wireframe, or toggle each of the 8 GPU shaders individually.",
  },
  {
    element: '[data-testid="btn-learn"]',
    title: "Mission whiteboards",
    text: "Open LEARN for 4 live-synced Arconis Mission Whiteboards and interactive labs covering the Saturn V stack, AGC internals, rendezvous phasing, and the reentry corridor.",
  },
  {
    element: '[data-testid="btn-help"]',
    title: "Find out more",
    text: "Point at almost anything for an explanation of what it is and what it means right now. This button opens the full help, and you can take this tour again from there.",
  },
];

export const PHONE_TOUR: readonly TourStep[] = [
  {
    element: ".obs-phone-clear",
    title: "The flight view",
    text: "This is the flight itself, paused while you look around. Drag to turn the camera and pinch to zoom.",
  },
  {
    element: ".obs-flight-stats",
    title: "Summary bar",
    text: STATS_TEXT,
  },
  {
    element: ".obs-phone-transport",
    title: "Time and camera",
    text: "Pause, change speed, or pick another camera — including the KSP-style 1:1 System MAP / CHASE view (M, Tab, and SYS | EARTH | SHIP | MOON focus bar). AUTO speed slows down for the important moments.",
  },
  {
    element: ".obs-phone-sheet",
    title: "DSKY",
    text: DSKY_TEXT,
    phonePanel: "DSKY",
  },
  {
    element: ".obs-phone-sheet",
    title: "Fly",
    text: "The stick and the 8-ball, which shows where you are pointing. Choose MANUAL to fly yourself: the scripted crew stops, so burns in MESSAGES and crew switches are up to you, and returning to AUTO logs an out-of-alignment notice if off-script.",
    phonePanel: "FLY",
  },
  {
    element: ".obs-phone-sheet",
    title: "Messages from Mission Control",
    text: MESSAGES_TEXT,
    phonePanel: "MESSAGES",
  },
  {
    element: ".obs-phone-sheet",
    title: "AGC core",
    text: AGC_TEXT,
    phonePanel: "AGC",
  },
  {
    element: ".obs-phone-sheet",
    title: "Guidance and vehicle",
    text: `${GUIDANCE_TEXT} Switch to VEHICLE for mass, fuel, heat shield, chutes, and the event log, or scroll to GRAPHICS ENGINE for the ULTRA / CLASSIC wireframe switch and 8 GPU shaders.`,
    phonePanel: "MORE",
  },
  {
    element: '[data-testid="phone-menu"]',
    title: "Menu",
    text: "Open LEARN · WHITEBOARDS or HELP, switch legs and checkpoints, adjust GRAPHICS ENGINE, and set sound and layers.",
  },
  {
    element: '[data-testid="btn-help"]',
    title: "Find out more",
    text: "Press and hold almost anything for an explanation. This button opens the full help, and you can take this tour again from there.",
  },
];

export interface GuidedTourOptions {
  readonly steps: readonly TourStep[];
  /** Must have the step's panel on the page by the time it returns. */
  readonly onBeforeStep: (step: TourStep) => void;
  readonly onEnd: () => void;
}

/** Starts the tour and returns a function that ends it early. */
export function startGuidedTour({ steps, onBeforeStep, onEnd }: GuidedTourOptions): () => void {
  const goTo = (tour: Driver, index: number) => {
    const step = steps[index];
    if (!step) {
      tour.destroy();
      return;
    }
    onBeforeStep(step);
    tour.moveTo(index);
  };

  // Showing the lower instruments scrolls their dock
  const dock = document.querySelector(".obs-dock--left");
  const dockScroll = dock?.scrollTop ?? 0;

  const tour = driver({
    steps: steps.map(({ element, title, text }) => ({
      element,
      popover: { title, description: text },
    })),
    animate: !window.matchMedia?.("(prefers-reduced-motion: reduce)").matches,
    popoverClass: "obs-tour",
    overlayColor: "#02040a",
    overlayOpacity: 0.72,
    overlayClickBehavior: "none",
    stagePadding: 4,
    stageRadius: 0,
    disableActiveInteraction: true,
    showProgress: true,
    progressText: "{{current}} of {{total}}",
    nextBtnText: "NEXT",
    prevBtnText: "BACK",
    doneBtnText: "DONE",
    closeBtnLabel: "End tour",
    onNextClick: (_element, _step, { driver: d, index }) => goTo(d, (index ?? 0) + 1),
    onPrevClick: (_element, _step, { driver: d, index }) => goTo(d, Math.max(0, (index ?? 0) - 1)),
    onDestroyed: () => {
      if (dock) dock.scrollTop = dockScroll;
      onEnd();
    },
  });
  tour.drive();
  return () => tour.destroy();
}
