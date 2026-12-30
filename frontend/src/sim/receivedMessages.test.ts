import { describe, expect, it } from "vitest";
import type { DskyKey, EntryPad, GroundMessage, LgcUplink, ManeuverPad } from "../contracts";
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
  received.receive(pad, 1_000);
  return received;
}

describe("messages received aboard", () => {
  it("shows a message with the time it arrived and nothing before that", () => {
    const received = new ReceivedMessages();
    expect(received.view).toEqual([]);
    received.receive(loi1, 1_234.5);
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

  describe("powered descent", () => {
    const pdi = {
      kind: "DESCENT_PAD",
      tIgnSec: 5_000,
      selectP63Sec: 4_500,
      altitudeM: 15_000,
      stateVectorLater: false,
    } as const;
    const uplink = { kind: "LGC_UPLINK" } as LgcUplink;
    const find = (r: ReceivedMessages, kind: GroundMessage["kind"]) =>
      r.view.findLast((m) => m.message.kind === kind)!;

    it("waits until the computer has taken what it was sent, not until it is received", () => {
      const received = withPad(uplink);
      received.receive(pdi, 1_000);
      expect(find(received, "LGC_UPLINK").fate).toBe("LOADING");
      expect(only(received)).toMatchObject({ waitingFor: "DATA_LOADING", tasks: [] });
      received.eagleData(true, 1_020);
      expect(find(received, "LGC_UPLINK").fate).toBe("TAKEN");
      expect(only(received).waitingFor).toBeNull();
      expect(only(received).tasks).toMatchObject([
        { id: "KEY_IGNITION_TIME", dueSec: 1_020, bySec: 5_000 },
        { id: "SELECT_P63", dueSec: 4_500, bySec: 4_955 },
      ]);
    });

    it("holds an early PAD until the final one takes its place", () => {
      const received = withPad({ ...pdi, stateVectorLater: true });
      expect(only(received)).toMatchObject({ waitingFor: "FINAL_PAD", tasks: [] });
      received.receive(uplink, 3_000);
      expect(received.view[0]).toMatchObject({ waitingFor: "FINAL_PAD", tasks: [] });
      received.receive(pdi, 3_000);
      received.eagleData(true, 3_020);
      expect(received.view[0].fate).toBe("REPLACED");
      expect(only(received).tasks).toHaveLength(2);
    });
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
    received.receive({ ...loi1, tIgnSec: loi1.tIgnSec + 60 }, 2_000);
    expect(received.view.map((m) => m.fate)).toEqual(["REPLACED", "OPEN"]);
    expect(received.view[0].tasks).toEqual([]);
    received.receive(flightPlanPad("TEI"), 3_000);
    expect(received.view.map((m) => m.fate)).toEqual(["REPLACED", "OPEN", "OPEN"]);
    expect(new Set(received.view.map((m) => m.id)).size).toBe(3);
  });

  it("closes a message once it has been acted on", () => {
    const received = withPad();
    received.actedOn("TEI");
    expect(only(received).fate).toBe("OPEN");
    received.actedOn("LOI1");
    expect(only(received)).toMatchObject({ fate: "DONE", tasks: [] });
  });

  it("says so when a computer refused what was sent to it", () => {
    const received = new ReceivedMessages();
    const target = { kind: "LVDC_INJECTION_COMMAND", tIgnSec: 9_000, deltaVMps: 3_000 } as const;
    received.receive(target, 5_000);
    received.receive({ ...target, tIgnSec: 1 }, 6_000, false);
    expect(received.view.map((m) => m.fate)).toEqual(["OPEN", "REFUSED"]);
  });

  it("holds automatic warp to real time while something is due, but not for ever", () => {
    const received = withPad();
    const { dueSec } = only(received).tasks[0];
    expect(received.warpLimit(dueSec - 500)).toBe(500);
    expect(received.warpLimit(dueSec)).toBe(1);
    received.receive(turned, dueSec + 10); // Late: it is due at once
    expect(only(received).tasks.map((t) => t.dueSec)).toEqual([dueSec + 10, dueSec + 10]);
    const tli = withPad(flightPlanPad("TLI"));
    expect(tli.warpLimit(only(tli).tasks[0].dueSec)).toBe(Infinity);

    const pdi = withPad({
      kind: "DESCENT_PAD",
      tIgnSec: 9_000,
      selectP63Sec: 8_000,
      altitudeM: 15_000,
      stateVectorLater: false,
    });
    expect(pdi.warpLimit(1_100)).toBe(1);
    expect(pdi.warpLimit(1_400)).toBe(Infinity);
    pdi.keyPressed("VERB");
    expect(pdi.warpLimit(1_400)).toBe(1);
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

  it("tracks the ascent PAD and Columbia's uplink through liftoff", () => {
    const received = new ReceivedMessages();
    const ascentPad = {
      kind: "ASCENT_PAD",
      liftoffSec: 448_000,
      horizontalMps: 1_687,
      radialMps: 9.8,
      csiSec: 451_600,
      tpiSec: 458_900,
    } as const;
    const columbiaUplink = {
      kind: "COLUMBIA_UPLINK",
      stateVector: {
        tSec: 444_400,
        posM: [1_840_000, 0, 0],
        velMps: [0, 1_630, 0],
      },
    } as const;
    received.receive(columbiaUplink, 444_400);
    received.receive(ascentPad, 444_400);
    expect(received.view[0]).toMatchObject({ fate: "LOADING" });
    expect(received.view[1]).toMatchObject({
      fate: "OPEN",
      eventSec: 448_000,
      controlMode: "PGNS_AUTO",
      waitingFor: "DATA_LOADING",
      tasks: [],
    });
    received.columbiaData(true, 444_420);
    expect(received.view[0]).toMatchObject({ fate: "TAKEN" });
    expect(received.view[1]).toMatchObject({ fate: "OPEN", waitingFor: null });
    expect(received.view[1].tasks.map((t) => t.id)).toEqual(["KEY_ASCENT"]);
    received.actedOn("ASCENT");
    expect(received.view[1]).toMatchObject({ fate: "DONE", tasks: [] });

    const refused = new ReceivedMessages();
    refused.receive(columbiaUplink, 444_400);
    refused.columbiaData(false, 444_420);
    expect(refused.view[0]).toMatchObject({ fate: "REFUSED" });
  });

  it("knows what was done before a checkpoint", () => {
    const received = new ReceivedMessages();
    received.haveAboard(flightPlanPad("TLI"), 0, ["KEY_INJECTION"]);
    expect(only(received).receivedSec).toBeNull();
    expect(at(received).done).toBe(true);
  });
});
