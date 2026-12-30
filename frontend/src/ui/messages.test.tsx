// @vitest-environment happy-dom
import { act } from "react";
import { createRoot, type Root } from "react-dom/client";
import { afterEach, beforeEach, describe, expect, it, vi } from "vitest";
import type {
  DskyKey,
  GroundMessage,
  ManeuverPad,
  ObservatorySnapshot,
  OperationMode,
  SimCommand,
} from "../contracts";
import {
  ascentPadKeys,
  coellipticKeys,
  entryPadKeys,
  ignitionTimeKeys,
  injectionPadKeys,
  maneuverPadKeys,
  platformTorqueKeys,
  SELECT_P20_KEYS,
  SELECT_P33_KEYS,
  SELECT_P34_KEYS,
  SELECT_P35_KEYS,
  SELECT_P41_KEYS,
  SELECT_P62_KEYS,
  SELECT_P63_KEYS,
  SELECT_P68_KEYS,
} from "../crew";
import { flightPlanPad } from "../mission-control";
import { ReceivedMessages } from "../sim/receivedMessages";
import { UnifiedMissionSimulation } from "../sim/unifiedMissionSimulation";
import { keyLines } from "./dskyKeyGuide";
import { MessageNotice } from "./MessageNotice";
import { describeMessage } from "./messageText";
import { KeyGuideStrip, MessagesPanel } from "./MessagesPanel";
import { useMessageNews } from "./useMessageNews";

const base = new UnifiedMissionSimulation("LUNAR_ORBIT_DOI").getSnapshot();
const pad = flightPlanPad("LOI1");

let container: HTMLDivElement;
let root: Root;
let sent: SimCommand[];

beforeEach(() => {
  (globalThis as { IS_REACT_ACT_ENVIRONMENT?: boolean }).IS_REACT_ACT_ENVIRONMENT = true;
  sent = [];
  container = document.body.appendChild(document.createElement("div"));
  root = createRoot(container);
});
afterEach(() => {
  act(() => root.unmount());
  container.remove();
  vi.useRealTimers();
});

const find = (id: string) => container.querySelector<HTMLElement>(`[data-testid="${id}"]`);

function at(
  nowSec: number,
  received: ReceivedMessages,
  controlMode: ObservatorySnapshot["controlMode"] = "PGNS_AUTO"
): ObservatorySnapshot {
  const vehicle = { ...base.vehicle, missionTimeSec: nowSec };
  return { ...base, vehicle, controlMode, received: received.view };
}

function show(snapshot: ObservatorySnapshot | null, operationMode: OperationMode = "MANUAL") {
  act(() =>
    root.render(
      <MessagesPanel
        snapshot={snapshot}
        operationMode={operationMode}
        onCommand={(command) => sent.push(command)}
      />
    )
  );
}

function with1(message: GroundMessage = pad, atSec = 1_000) {
  const received = new ReceivedMessages();
  received.receive(message, atSec);
  return received;
}

describe("messages panel", () => {
  it("says so when nothing has arrived", () => {
    show(null);
    expect(container.textContent).toContain("Nothing has been received yet");
  });

  it("gives the time left and every key in order", () => {
    show(at(pad.tIgnSec - 200, with1()));
    expect(find("message-countdown")?.textContent).toBe("Ignition in 3 min 20 s");
    expect(find("task-KEY_BURN")?.textContent).toContain("DO IT NOW");
    const caps = [...container.querySelectorAll("kbd")].map((k) => k.textContent);
    const names: Record<string, string> = { "+": "PLUS", "−": "MINUS" };
    expect(caps.map((c) => names[c!] ?? c)).toEqual(maneuverPadKeys(pad));
    expect(find("key-is-next")?.textContent).toBe("VERB");
  });

  it("moves on with the keys and says when one was wrong", () => {
    const received = with1();
    const keys = maneuverPadKeys(pad);
    keys.slice(0, 8).forEach((k) => received.keyPressed(k));
    show(at(pad.tIgnSec - 200, received));
    expect(container.querySelectorAll(".is-done")).toHaveLength(8);
    received.keyPressed("RSET" as DskyKey);
    show(at(pad.tIgnSec - 200, received));
    expect(find("message-wrong-key")?.textContent).toContain("RSET was not the next key");
    expect(container.querySelectorAll(".is-done")).toHaveLength(7);
  });

  it("says when the time has gone, and offers no keys", () => {
    show(at(pad.tIgnSec + 125, with1()));
    expect(find("message-countdown")?.textContent).toBe("Ignition was 2 min 05 s ago");
    expect(find("message-gone")).not.toBeNull();
    expect(find("message-fate")?.textContent).toBe("TIME GONE");
    expect(find("message-keys")).toBeNull();
  });

  it("asks for PGNS AUTO, and the button sets it", () => {
    show(at(pad.tIgnSec - 200, with1(), "PGNS_ATT_HOLD"));
    expect(find("message-switch")?.textContent).toContain("The mode switch is at ATT HOLD");
    act(() => find("message-set-mode")!.click());
    expect(sent).toEqual([{ type: "SET_CONTROL_MODE", mode: "PGNS_AUTO" }]);
    show(at(pad.tIgnSec - 200, with1(), "PGNS_AUTO"));
    expect(find("message-switch")).toBeNull();
  });

  it("leaves the work to the scripted crew in AUTO", () => {
    show(at(pad.tIgnSec - 200, with1(), "PGNS_ATT_HOLD"), "AUTO");
    expect(find("message-auto")?.textContent).toContain("scripted crew does this for you");
    expect(find("message-switch")).toBeNull();
    expect(container.textContent).not.toContain("DO IT NOW");
  });

  it("offers the injection as a choice, and the switch only once it is begun", () => {
    const tli = flightPlanPad("TLI");
    const received = with1(tli);
    show(at(tli.tIgnSec - 60, received, "PGNS_ATT_HOLD"));
    expect(find("task-KEY_INJECTION")?.textContent).toContain("IF YOU WISH, NOW");
    expect(find("message-switch")).toBeNull();
    received.keyPressed("VERB");
    show(at(tli.tIgnSec - 60, received, "PGNS_ATT_HOLD"));
    expect(find("message-switch")).not.toBeNull();
  });

  it("does not have an early PAD, or one the computer is not ready for, keyed in", () => {
    const pdi = { kind: "DESCENT_PAD", tIgnSec: 9_000, selectP63Sec: 8_500, altitudeM: 15_000 };
    const early = with1({ ...pdi, stateVectorLater: true } as GroundMessage);
    show(at(2_000, early));
    expect(find("message-wait")?.textContent).toContain("Do not key this in yet");
    expect(find("message-fate")?.textContent).toBe("WAIT");
    expect(find("message-keys")).toBeNull();

    const received = with1({
      kind: "LGC_UPLINK",
      stateVector: { tSec: 990 },
      landingSite: { lmMassKg: 15_000 },
    } as GroundMessage);
    received.receive({ ...pdi, stateVectorLater: false } as GroundMessage, 1_000);
    show(at(1_005, received));
    expect(find("message-wait")?.textContent).toContain("leave the keys alone");
  });

  it("puts the burn that comes first on top and keeps the others below", () => {
    const received = with1(flightPlanPad("TEI"));
    received.receive(pad, 1_100);
    received.receive({ kind: "INJECTION_REPORT", speedErrorMps: -1.2 }, 1_200);
    show(at(2_000, received));
    expect(find("message-current")?.querySelector("h2")?.textContent).toBe("LOI-1 PAD");
    const others = [...container.querySelectorAll("summary span:first-child")];
    expect(others.map((s) => s.textContent)).toEqual(["INJECTION TRACKED", "TEI PAD"]);
  });

  it("shows the next line of keys beside the phone's DSKY, in MANUAL only", () => {
    const received = with1();
    maneuverPadKeys(pad)
      .slice(0, 7)
      .forEach((k) => received.keyPressed(k));
    const snapshot = at(pad.tIgnSec - 200, received);
    act(() => root.render(<KeyGuideStrip snapshot={snapshot} operationMode="MANUAL" />));
    expect(find("key-guide-strip")?.textContent).toContain("load the ignition time");
    act(() => root.render(<KeyGuideStrip snapshot={snapshot} operationMode="AUTO" />));
    expect(find("key-guide-strip")).toBeNull();
  });
});

describe("what each line of keys means", () => {
  const meanings = (keys: readonly DskyKey[]) => keyLines(keys).map((l) => l.meaning);
  const burn: ManeuverPad = {
    ...pad,
    tIgnSec: 3_600 * 2 + 60 * 3 + 4.5,
    gimbalDeg: [359.999, 90.25, 1],
    deltaVMps: 100 * 0.3048,
  };

  it("names program, numbers and units as they are keyed", () => {
    expect(meanings(maneuverPadKeys(burn))).toEqual([
      "start program 30, which takes the numbers for a burn",
      "load the ignition time",
      "hours: 2",
      "minutes: 3",
      "seconds: 4.50",
      "load the angles to point the ship at",
      "roll 0.00°",
      "pitch 90.25°",
      "yaw 1.00°",
      "load the speed to gain",
      "speed to gain: 100.0 ft/s",
      "sideways: none",
      "up or down: none",
      "show the countdown to the burn",
      "start program 40, which turns the ship and burns the engine",
    ]);
    expect(describeMessage(burn).rows).toContainEqual([
      "Point at (roll, pitch, yaw)",
      "0.00°, 90.25°, 1.00°",
    ]);
  });

  it("leaves no line without a meaning, and loses no key", () => {
    const ascent = {
      kind: "ASCENT_PAD",
      liftoffSec: 448_000,
      horizontalMps: 1_687,
      radialMps: 9.8,
      csiSec: 451_600,
      tpiSec: 458_900,
    } as const;
    const entry = { gimbalDeg: [0, 150, 0] } as unknown as Parameters<typeof entryPadKeys>[0];
    for (const keys of [
      injectionPadKeys(burn),
      platformTorqueKeys([-1.5, 0, 40]),
      ignitionTimeKeys(368_000),
      ascentPadKeys(ascent),
      coellipticKeys(ascent),
      entryPadKeys(entry),
      SELECT_P20_KEYS,
      SELECT_P33_KEYS,
      SELECT_P34_KEYS,
      SELECT_P35_KEYS,
      SELECT_P41_KEYS,
      SELECT_P62_KEYS,
      SELECT_P63_KEYS,
      SELECT_P68_KEYS,
    ]) {
      expect(meanings(keys)).not.toContain("");
      expect(keyLines(keys).flatMap((l) => l.keys)).toHaveLength(keys.length);
    }
    expect(meanings(platformTorqueKeys([-1.5, 0, 40]))[1]).toBe("about X −1.500°");
  });

  it("shows the lunar liftoff PAD with Liftoff countdown and P12 key guide once Columbia's uplink is in", () => {
    const received = new ReceivedMessages();
    const ascentPad = {
      kind: "ASCENT_PAD",
      liftoffSec: 448_000,
      horizontalMps: 1_687,
      radialMps: 9.8,
      csiSec: 451_600,
      tpiSec: 458_900,
    } as const;
    received.receive(
      {
        kind: "COLUMBIA_UPLINK",
        stateVector: {
          tSec: 444_400,
          posM: [1_840_000, 0, 0],
          velMps: [0, 1_630, 0],
        },
      },
      444_400
    );
    received.receive(ascentPad, 444_400);
    show(at(444_405, received));
    expect(find("message-current")?.textContent).toContain("LUNAR LIFTOFF PAD");
    expect(find("message-countdown")?.textContent).toContain("Liftoff");
    expect(find("message-wait")?.textContent).toContain("taking in data by radio");
    received.columbiaData(true, 444_420);
    show(at(447_000, received));
    expect(find("task-KEY_ASCENT")?.textContent).toContain("Key in the liftoff PAD");
    expect(find("message-keys")?.textContent).toContain("start program 12");
  });
});

describe("notice of a new message", () => {
  function News({ received, inView }: { received: ReceivedMessages; inView: boolean }) {
    const { unread, notice, dismiss } = useMessageNews(received.view, inView);
    return (
      <>
        <output>{unread}</output>
        <MessageNotice notice={notice} nowSec={1_000} onRead={() => {}} onDismiss={dismiss} />
      </>
    );
  }
  const draw = (received: ReceivedMessages, inView = false) =>
    act(() => root.render(<News received={received} inView={inView} />));
  const unread = () => container.querySelector("output")!.textContent;

  it("is read out, goes away by itself, and leaves the count until the panel is opened", () => {
    vi.useFakeTimers();
    const received = new ReceivedMessages();
    draw(received);
    expect(find("message-notice-slot")?.getAttribute("role")).toBe("status");
    expect(find("message-notice")).toBeNull();
    received.receive(pad, 1_000);
    draw(received);
    expect(find("message-notice")?.textContent).toContain("Mission Control: LOI-1 PAD");
    expect(unread()).toBe("1");
    act(() => vi.advanceTimersByTime(13_000));
    expect(find("message-notice")).toBeNull();
    expect(unread()).toBe("1");
    draw(received, true);
    expect(unread()).toBe("0");
    draw(received);
    expect(unread()).toBe("0");
  });

  it("does not announce what was aboard from the start, but does announce in a new flight", () => {
    const first = with1();
    draw(first);
    act(() => find("message-notice-dismiss")!.click());
    expect(find("message-notice")).toBeNull();

    const second = new ReceivedMessages();
    second.haveAboard(pad, 0);
    draw(second);
    expect(find("message-notice")).toBeNull();
    expect(unread()).toBe("0");
    second.receive(flightPlanPad("TEI"), 1_000);
    draw(second);
    expect(find("message-notice")?.textContent).toContain("TEI PAD");
  });
});
