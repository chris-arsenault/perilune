// @vitest-environment happy-dom
import { act } from "react";
import { createRoot } from "react-dom/client";
import { afterEach, describe, expect, it, onTestFinished, vi } from "vitest";
import { App } from "../App";
import type { SimCommand, VectorRendererHandle, WorkerToUiMessage } from "../contracts";
import { UnifiedMissionSimulation } from "../sim/unifiedMissionSimulation";
import { hideIntroPermanently } from "./introPreference";

const find = (testId: string) => document.querySelector<HTMLElement>(`[data-testid="${testId}"]`);

const CAMERA = {
  mode: "CHASE_ORBIT",
  azimuthRad: 0,
  elevationRad: 0,
  distanceM: 20,
  fovDeg: 45,
  targetEnuM: [0, 0, 0],
  positionEnuM: [20, 0, 5],
};
/** Draws nothing. */
const RENDERER = new Proxy({} as VectorRendererHandle, {
  get: (_, method) => (method === "getCameraState" ? () => CAMERA : () => undefined),
});

/** The whole page on top of a simulation that this test moves on. */
function openPage(preset: "LUNAR_ORBIT_DOI" | "TRANSEARTH_COAST") {
  const sim = new UnifiedMissionSimulation(preset);
  const commands: SimCommand[] = [];
  let listener: (message: WorkerToUiMessage) => void = () => {};
  let clockMs = 0; // The page redraws its panels a dozen times a second at most
  vi.spyOn(performance, "now").mockImplementation(() => (clockMs += 100));
  hideIntroPermanently();
  (globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;
  const root = createRoot(document.body.appendChild(document.createElement("div")));
  act(() =>
    root.render(
      <App
        rendererFactory={() => RENDERER}
        simClient={{
          send: (command) => {
            if (command.type === "INIT") return;
            commands.push(command);
            sim.handleCommand(command);
          },
          subscribe: (next) => {
            listener = next;
            return () => {};
          },
          dispose: () => {},
        }}
      />
    )
  );
  onTestFinished(() => act(() => root.unmount()));
  const draw = () => act(() => listener({ type: "SNAPSHOT", snapshot: sim.getSnapshot() }));
  const click = (testId: string) => {
    act(() => find(testId)!.click());
    draw();
  };
  draw();
  return { sim, commands, draw, click };
}

const DSKY_KEYS: Readonly<Record<string, string>> = {
  "+": "PLUS",
  "−": "MINUS",
  "KEY REL": "KEY_REL",
};

/**
 * Do what the messages panel says, when it says so, until an event with this title. Gives the
 * titles of all events and of the messages that were at the top of the panel. `slipAt` names an
 * event at which a stray key is pressed.
 */
function flyByPanel(
  { sim, draw, click }: ReturnType<typeof openPage>,
  last: string,
  sec: number,
  slipAt?: string
) {
  click("mode-toggle-manual");
  click("tab-messages");
  const events = new Set<string>();
  const read = new Set<string>();
  const endSec = sim.getSnapshot().vehicle.missionTimeSec + sec;
  for (let i = 0; !events.has(last); i++) {
    const { timeScale } = sim.getSnapshot();
    const snap = sim.step(timeScale > 16 ? timeScale * 0.05 : 0.5);
    for (const e of snap.events) {
      if (e.title === slipAt && !events.has(slipAt)) click("dsky-key-VERB"); // A slip of the hand
      events.add(e.title);
    }
    if (snap.vehicle.missionTimeSec > endSec) break;
    if (i % 10) continue;
    draw();
    const title = document.querySelector('[data-testid="message-current"] h2')?.textContent;
    if (title) read.add(title);

    if (find("message-set-mode")) click("message-set-mode");
    while (document.querySelector('[aria-current="step"]')?.textContent?.includes("DO IT NOW")) {
      if (find("message-separate")) {
        click("message-separate");
        break;
      }
      const label = find("key-is-next")!.textContent!;
      click(`dsky-key-${DSKY_KEYS[label] ?? label}`);
      sim.step(0.25 * sim.getSnapshot().timeScale);
      draw();
    }
  }
  return { events: [...events], read: [...read] };
}

describe("flying in MANUAL from the messages panel alone", () => {
  afterEach(() => vi.restoreAllMocks());

  it("lights Eagle's engine for DOI and for powered descent, in spite of a stray key", () => {
    const page = openPage("LUNAR_ORBIT_DOI");
    const uplink = "LGC UPLINK — STATE VECTOR & LANDING SITE";
    const last = "PDI — POWERED DESCENT IGNITION";
    const { events, read } = flyByPanel(page, last, 7_500, uplink);
    expect(events).toContain("DOI IGNITION — LM-5 EAGLE DPS");
    expect(events).toContain("DOI CUTOFF — DESCENT TRANSFER ORBIT");
    expect(events).toContain("LGC DID NOT TAKE THE UPLINK");
    expect(events).toContain(last);
    expect(read).toEqual(expect.arrayContaining(["DOI PAD", "PDI PAD"]));
    expect(new Set(page.commands.map((c) => c.type))).toEqual(
      new Set(["SET_OPERATION_MODE", "SET_CONTROL_MODE", "DSKY_KEY"])
    );
    const uplinks = page.sim
      .getSnapshot()
      .received!.filter(({ message }) => message.kind === "LGC_UPLINK");
    expect(uplinks.map((m) => m.fate)).toEqual(["REFUSED", "TAKEN"]);
  }, 240_000);

  it("corrects the course home and brings the capsule down by the ship", () => {
    const page = openPage("TRANSEARTH_COAST");
    const last = "SPLASHDOWN — USS HORNET RECOVERY ZONE";
    const { events, read } = flyByPanel(page, last, 180_000);
    expect(events).toContain("MCC-5 COMPLETE");
    expect(events).toContain(last);
    expect(read).toEqual(expect.arrayContaining(["MCC-5 PAD", "ENTRY PAD"]));
    expect(page.sim.getSnapshot().reentry!.splashdownSpeedMps!).toBeLessThan(10);
  }, 240_000);

  it("does not light it with the mode switch where MANUAL put it", () => {
    const sim = new UnifiedMissionSimulation("LUNAR_ORBIT_DOI");
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    const doi = sim.getSnapshot().received![0];
    const press = () => {
      for (const key of doi.tasks[0].keys) {
        sim.handleCommand({ type: "DSKY_KEY", key });
        sim.step(0.25);
      }
    };
    const endSec = doi.eventSec! + 60;
    let keyed = false;
    for (let snap = sim.step(0.5); snap.vehicle.missionTimeSec < endSec;) {
      if (!keyed && snap.vehicle.missionTimeSec >= doi.tasks[0].dueSec) {
        press();
        keyed = true;
      }
      snap = sim.step(snap.timeScale > 16 ? snap.timeScale * 0.05 : 0.5);
    }
    const after = sim.getSnapshot();
    expect(after.received![0].tasks[0]?.done).toBe(true);
    expect(after.received![0].fate).toBe("OPEN");
    expect(after.vehicle.dps.ignited).toBe(false);
  }, 120_000);
});
