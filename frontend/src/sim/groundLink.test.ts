import { describe, expect, it, vi } from "vitest";
import type {
  CmcStateUplink,
  ColumbiaUplink,
  LgcUplink,
  LvdcInjectionCommand,
  MissionEvent,
  NoDescentMessage,
} from "../contracts";
import { flightPlanPad } from "../mission-control";
import { CISLUNAR_CMC_REFSMMAT } from "../physics";
import { GroundLink, noDescentReason } from "./groundLink";

interface RecordedEvent {
  readonly kind: MissionEvent["kind"];
  readonly severity: MissionEvent["severity"];
  readonly title: string;
  readonly detail: string;
}

function createHarness() {
  const ground = new GroundLink();
  const events: RecordedEvent[] = [];
  const noDescentReasons: string[] = [];

  const deliver = (
    tSec: number,
    overrides: Partial<Parameters<GroundLink["trackAndDeliver"]>[0]> = {}
  ) =>
    ground.trackAndDeliver({
      phase: null,
      state: { tSec, posEciM: [7_000_000, 0, 0], velEciMps: [0, 7_800, 0] },
      burnMassKg: 45_000,
      readPlatform: () => CISLUNAR_CMC_REFSMMAT,
      uplinkLvdcInjection: () => true,
      uplinkCmcState: () => ({ mctsConsumed: 0, accepted: true }),
      onNoDescent: (reason) => noDescentReasons.push(reason),
      recordEvent: (kind, severity, title, detail) =>
        events.push({ kind, severity, title, detail }),
      ...overrides,
    });

  return { ground, events, noDescentReasons, deliver };
}

describe("GroundLink", () => {
  it("delivers radio messages into PadBook, ReceivedMessages, and mission events", () => {
    const { ground, events, deliver } = createHarness();
    const pad = flightPlanPad("LOI1");

    ground.radio.transmit(pad, 1_000);
    // Still in flight at t = 1_000
    expect(deliver(1_000)).toBe(0);
    expect(ground.crewPads.pad("LOI1")).toBeNull();
    expect(ground.received.view).toHaveLength(0);

    // Delivered once light-time passes
    expect(deliver(1_005)).toBe(0);
    expect(ground.crewPads.pad("LOI1")).toEqual(pad);
    expect(ground.received.view).toHaveLength(1);
    expect(ground.received.view[0]).toMatchObject({
      message: pad,
      receivedSec: 1_005,
      fate: "OPEN",
    });
    expect(events).toHaveLength(1);
    expect(events[0].title).toBe("LOI-1 PAD RECEIVED");
    expect(events[0].detail).toContain("Received 5.00 s after transmission.");
  });

  it("seeds PadBook and ReceivedMessages via haveAboard with completed tasks", () => {
    const { ground } = createHarness();
    const tli = flightPlanPad("TLI");

    ground.haveAboard(tli, 500, "KEY_INJECTION");

    expect(ground.crewPads.pad("TLI")).toEqual(tli);
    expect(ground.received.view).toHaveLength(1);
    expect(ground.received.view[0].tasks[0]).toMatchObject({
      id: "KEY_INJECTION",
      done: true,
    });
  });

  it("routes LVDC injection commands and records accepted vs refused outcomes", () => {
    const { ground, events, deliver } = createHarness();
    const cmd: LvdcInjectionCommand = {
      kind: "LVDC_INJECTION_COMMAND",
      tIgnSec: 9_800,
      deltaVMps: 3_150,
    };

    ground.radio.transmit(cmd, 100);
    deliver(105, { uplinkLvdcInjection: () => true });
    expect(ground.received.view[0].fate).toBe("OPEN");
    expect(events[0]).toMatchObject({
      severity: "info",
      title: "TLI TARGET UPLINKED TO LVDC",
    });

    ground.radio.transmit(cmd, 200);
    deliver(205, { uplinkLvdcInjection: () => false });
    expect(ground.received.view[1].fate).toBe("REFUSED");
    expect(events[1]).toMatchObject({
      severity: "warn",
      title: "LVDC REFUSED THE TLI TARGET",
    });
  });

  it("routes CMC state uplinks, returns consumed MCTs, and records acceptance", () => {
    const { ground, events, deliver } = createHarness();
    const uplink: CmcStateUplink = {
      kind: "CMC_STATE_UPLINK",
      timeSec: 500_000,
      positionM: [10_000_000, 0, 0],
      velocityMps: [-10_000, 0, 0],
      landingPointUnit: [1, 0, 0],
      poleUnit: [0, 0, 1],
    };

    ground.radio.transmit(uplink, 500_000);
    const mcts = deliver(500_005, {
      uplinkCmcState: () => ({ mctsConsumed: 12_345, accepted: true }),
    });
    expect(mcts).toBe(12_345);
    expect(ground.received.view[0].fate).toBe("TAKEN");
    expect(events[0]).toMatchObject({ severity: "info", title: "STATE VECTOR UPLINKED" });

    ground.radio.transmit(uplink, 500_100);
    const mcts2 = deliver(500_105, {
      uplinkCmcState: () => ({ mctsConsumed: 400, accepted: false }),
    });
    expect(mcts2).toBe(400);
    expect(ground.received.view[1].fate).toBe("REFUSED");
    expect(events[1]).toMatchObject({
      severity: "warn",
      title: "CMC DID NOT TAKE THE STATE VECTOR",
    });
  });

  it("tracks Eagle descent uplink from busy queueing to TAKEN or timeout REFUSED", () => {
    const { ground, deliver } = createHarness();
    const lgcUplink: LgcUplink = {
      kind: "LGC_UPLINK",
      stateVector: { tSec: 360_000, posM: [1_750_000, 0, 0], velMps: [0, 1_650, 0] },
      landingSite: { alignSec: 365_000, posM: [1_738_000, 0, 0], lmMassKg: 15_100 },
    };

    ground.radio.transmit(lgcUplink, 360_000);
    deliver(360_005);

    expect(ground.eagleUplink.busy).toBe(true);
    expect(ground.eagleUplinkPending).toBe(true);
    expect(ground.received.view[0].fate).toBe("LOADING");

    // Drain uplink receiver
    while (ground.eagleUplink.busy) {
      ground.eagleUplink.step(0.1);
    }

    // Confirm TAKEN once LGC reports state vector & landing site loaded
    ground.stepEagleUplinkStatus(360_020, { hasStateVector: true, hasLandingSite: true });
    expect(ground.eagleUplinkPending).toBe(false);
    expect(ground.received.view[0].fate).toBe("TAKEN");

    // Second uplink that times out after 4s idle -> REFUSED
    ground.radio.transmit(lgcUplink, 361_000);
    deliver(361_005);
    while (ground.eagleUplink.busy) {
      ground.eagleUplink.step(0.1);
    }
    ground.stepEagleUplinkStatus(361_010, { hasStateVector: false, hasLandingSite: false });
    expect(ground.eagleUplinkPending).toBe(true);
    ground.stepEagleUplinkStatus(361_014, { hasStateVector: false, hasLandingSite: false });
    expect(ground.eagleUplinkPending).toBe(false);
    expect(ground.received.view[1].fate).toBe("REFUSED");
  });

  it("tracks Columbia state uplink for lunar ascent rendezvous", () => {
    const { ground, deliver } = createHarness();
    const columbiaUplink: ColumbiaUplink = {
      kind: "COLUMBIA_UPLINK",
      stateVector: { tSec: 440_000, posM: [1_850_000, 0, 0], velMps: [0, 1_620, 0] },
    };

    ground.radio.transmit(columbiaUplink, 440_000);
    deliver(440_005);
    expect(ground.columbiaUplinkPending).toBe(true);
    expect(ground.eagleUplink.busy).toBe(true);

    while (ground.eagleUplink.busy) {
      ground.eagleUplink.step(0.1);
    }
    ground.stepColumbiaUplinkStatus(440_015, true);
    expect(ground.columbiaUplinkPending).toBe(false);
    expect(ground.received.view[0].fate).toBe("TAKEN");
  });

  it("delegates NO_DESCENT to onNoDescent with an explanatory reason", () => {
    const { ground, noDescentReasons, deliver } = createHarness();
    const msg: NoDescentMessage = { kind: "NO_DESCENT", altitudeM: 35_000 };

    ground.radio.transmit(msg, 1_000);
    deliver(1_005);

    expect(noDescentReasons).toHaveLength(1);
    expect(noDescentReasons[0]).toContain("35.0 km");
    expect(noDescentReasons[0]).toContain("too high");
    expect(noDescentReason(null)).toContain("does not come over the landing site");
    expect(noDescentReason(-10)).toContain("meets the surface");
  });

  it("resets radio, pads, received view, and pending flags cleanly", () => {
    const { ground, deliver } = createHarness();
    const trackSpy = vi.spyOn(ground.missionControl, "track");
    ground.haveAboard(flightPlanPad("TEI"), 100);
    ground.eagleUplinkPending = true;
    ground.columbiaUplinkPending = true;

    ground.reset();
    expect(ground.crewPads.pad("TEI")).toBeNull();
    expect(ground.received.view).toEqual([]);
    expect(ground.eagleUplinkPending).toBe(false);
    expect(ground.columbiaUplinkPending).toBe(false);
    expect(ground.eagleUplink.busy).toBe(false);
    deliver(200);
    expect(trackSpy).not.toHaveBeenCalled();
  });
});
