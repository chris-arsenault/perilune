import { describe, expect, it } from "vitest";
import type { DskyKey, EntryPad, GroundMessage, ManeuverPad } from "../contracts";
import { entryPadKeys, injectionPadKeys, maneuverPadKeys, platformTorqueKeys } from "../crew";
import { flightPlanPad } from "../mission-control";
import { ReceivedMessages } from "./receivedMessages";

const loi1 = flightPlanPad("LOI1");
const only = (r: ReceivedMessages) => r.view[r.view.length - 1];
const press = (r: ReceivedMessages, keys: readonly DskyKey[]) =>
  keys.forEach((k) => r.keyPressed(k));
const turned: ManeuverPad = { ...loi1, gyroTorqueDeg: [30, 0, -40] };

function withPad(pad: GroundMessage = loi1) {
  const received = new ReceivedMessages();
  received.receive(pad, 1_000, 0);
  return received;
}

describe("messages received aboard", () => {
  it("shows a message with the time it arrived and nothing before that", () => {
    const received = new ReceivedMessages();
    expect(received.view).toEqual([]);
    received.receive(loi1, 1_234.5, 0);
    expect(received.view).toHaveLength(1);
    expect(only(received)).toMatchObject({ message: loi1, receivedSec: 1_234.5, fate: "OPEN" });
    expect(only(received).eventSec).toBe(loi1.tIgnSec);
  });

  it("gives the keys the crew uses, in order, with when each is due", () => {
    const tasks = only(withPad(turned)).tasks;
    expect(tasks.map((t) => t.id)).toEqual(["TURN_PLATFORM", "KEY_BURN"]);
    expect(tasks[0].keys).toEqual(platformTorqueKeys([30, 0, -40]));
    expect(tasks[1].keys).toEqual(maneuverPadKeys(turned));
    expect(tasks[1].dueSec).toBe(loi1.tIgnSec - 300);
    expect(tasks[0].dueSec).toBeLessThan(tasks[1].dueSec - 70 / 0.5);
    expect(only(withPad()).tasks.map((t) => t.id)).toEqual(["KEY_BURN"]);
    const tli = flightPlanPad("TLI");
    expect(only(withPad(tli)).tasks[0].keys).toEqual(injectionPadKeys(tli));
  });

  it("waits with powered descent until the computer has taken in the uplink", () => {
    const received = new ReceivedMessages();
    const pad = {
      kind: "DESCENT_PAD",
      tIgnSec: 5_000,
      selectP63Sec: 4_500,
      altitudeM: 15_000,
    } as const;
    received.receive(pad, 2_000, 12);
    const [time, p63] = only(received).tasks;
    expect(time).toMatchObject({ id: "KEY_IGNITION_TIME", dueSec: 2_014, bySec: 5_000 });
    expect(p63).toMatchObject({ id: "SELECT_P63", dueSec: 4_500, bySec: 4_955 });
  });

  it("takes the crew through entry up to the separation switch", () => {
    const pad: EntryPad = {
      kind: "ENTRY_PAD",
      tSeparationSec: 10_000,
      gyroTorqueDeg: [1, 2, 3],
      alignment: [1, 0, 0, 0, 1, 0, 0, 0, 1],
      gimbalDeg: [0, 150, 0],
      tEntryInterfaceSec: 10_900,
      speedMps: 11_000,
      flightPathDeg: -6.5,
      rangeToGoM: 2_000_000,
    };
    const tasks = only(withPad(pad)).tasks;
    expect(tasks.map((t) => t.id)).toEqual([
      "TURN_PLATFORM",
      "KEY_ENTRY",
      "SELECT_P62",
      "SEPARATE",
    ]);
    expect(tasks[1].keys).toEqual(entryPadKeys(pad));
    expect(tasks[3].keys).toEqual([]);
    expect(tasks.map((t) => t.dueSec)).toEqual(
      [...tasks.map((t) => t.dueSec)].sort((a, b) => a - b)
    );
  });

  it("lets a later message about the same burn take the earlier one's place", () => {
    const received = withPad();
    received.receive({ ...loi1, tIgnSec: loi1.tIgnSec + 60 }, 2_000, 0);
    expect(received.view.map((m) => m.fate)).toEqual(["REPLACED", "OPEN"]);
    expect(received.view[0].tasks).toEqual([]);
    received.receive(flightPlanPad("TEI"), 3_000, 0);
    expect(received.view.map((m) => m.fate)).toEqual(["REPLACED", "OPEN", "OPEN"]);
    expect(new Set(received.view.map((m) => m.id)).size).toBe(3);
  });

  it("closes a message once it has been acted on, or no longer holds", () => {
    const received = withPad();
    received.actedOn("TEI");
    expect(only(received).fate).toBe("OPEN");
    received.actedOn("LOI1");
    expect(only(received)).toMatchObject({ fate: "DONE", tasks: [] });
    received.receive({ kind: "DESCENT_PAD", tIgnSec: 9, selectP63Sec: 5, altitudeM: 1 }, 1, 0);
    received.voidDescent();
    expect(only(received).fate).toBe("VOID");
  });

  it("says so when a computer refused what was sent to it", () => {
    const received = new ReceivedMessages();
    const target = { kind: "LVDC_INJECTION_COMMAND", tIgnSec: 9_000, deltaVMps: 3_000 } as const;
    received.receive(target, 5_000);
    received.receive({ ...target, tIgnSec: 1 }, 6_000, 0, false);
    expect(received.view.map((m) => m.fate)).toEqual(["OPEN", "REFUSED"]);
  });

  it("keeps the same array while nothing changes, so that a snapshot costs nothing", () => {
    const received = withPad();
    const before = received.view;
    received.keyPressed("ENTR");
    received.actedOn("DOI");
    expect(received.view).toBe(before);
  });
});

describe("following the keys", () => {
  const keys = maneuverPadKeys(loi1);
  const at = (r: ReceivedMessages) => only(r).tasks[0];

  it("counts them to the end", () => {
    const received = withPad();
    press(received, keys.slice(0, 9));
    expect(at(received)).toMatchObject({ keysPressed: 9, done: false });
    press(received, keys.slice(9));
    expect(at(received)).toMatchObject({ keysPressed: keys.length, done: true });
  });

  it("goes back to VERB after a wrong key, and says which key it was", () => {
    const received = withPad();
    const second = keys.indexOf("VERB", 1);
    press(received, keys.slice(0, second + 3));
    received.keyPressed("PRO");
    expect(at(received)).toMatchObject({ keysPressed: second, wrongKey: "PRO" });
    press(received, keys.slice(second));
    expect(at(received)).toMatchObject({ done: true, wrongKey: null });
  });

  it("goes back to the sign after CLR within a number", () => {
    const received = withPad();
    const sign = keys.findIndex((k) => k === "PLUS" || k === "MINUS");
    press(received, keys.slice(0, sign + 3));
    received.keyPressed("CLR");
    expect(at(received)).toMatchObject({ keysPressed: sign, wrongKey: null });
  });

  it("ignores keys pressed for something else before the first entry", () => {
    const received = withPad();
    press(received, ["VERB", "1", "6", "NOUN", "4", "0", "ENTR"]);
    expect(at(received)).toMatchObject({ keysPressed: 0, wrongKey: null });
  });

  it("knows what was done before a checkpoint", () => {
    const received = new ReceivedMessages();
    received.haveAboard(flightPlanPad("TLI"), 0, ["KEY_INJECTION"]);
    expect(only(received).receivedSec).toBeNull();
    expect(at(received).done).toBe(true);
  });
});
