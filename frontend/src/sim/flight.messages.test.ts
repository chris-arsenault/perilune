import { afterEach, describe, expect, it, vi } from "vitest";
import type { GroundMessage, ReceivedMessageView } from "../contracts";
import { RadioLink } from "../radio";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

/** Coast home in short steps and note when Mission Control sends each message. */
function coast(seconds: number, sim = new UnifiedMissionSimulation("TRANSEARTH_COAST")) {
  const sent: { message: GroundMessage; sentSec: number }[] = [];
  const transmit = RadioLink.prototype.transmit;
  vi.spyOn(RadioLink.prototype, "transmit").mockImplementation(function (this: RadioLink, m, t) {
    sent.push({ message: m, sentSec: t });
    transmit.call(this, m, t);
  });
  const shown = new Map<string, { view: ReceivedMessageView; atSec: number }>();
  let betweenSec = 0;
  sim.handleCommand({ type: "SET_TIME_SCALE", timeScale: 1 });
  const endSec = sim.getSnapshot().vehicle.missionTimeSec + seconds;
  for (let snap = sim.getSnapshot(); snap.vehicle.missionTimeSec < endSec; snap = sim.step(0.1)) {
    if (sent.length > snap.received!.length) betweenSec += 0.1;
    for (const view of snap.received!) {
      if (!shown.has(view.id)) shown.set(view.id, { view, atSec: snap.vehicle.missionTimeSec });
    }
  }
  return { sent, shown: [...shown.values()], betweenSec };
}

describe("the page shows only what has been received aboard", () => {
  afterEach(() => vi.restoreAllMocks());

  it("shows a PAD one light time after it was sent, and not before", () => {
    const { sent, shown, betweenSec } = coast(30);
    expect(sent.length).toBeGreaterThan(0);
    expect(shown[0].view.message).toBe(sent[0].message);
    expect(shown[0].view.receivedSec! - sent[0].sentSec).toBeGreaterThan(0.9);
    expect(shown[0].atSec).toBeGreaterThanOrEqual(shown[0].view.receivedSec! - 1e-6);
    expect(betweenSec).toBeGreaterThan(0.8);
  }, 30_000);

  it("shows nothing that was lost", () => {
    vi.spyOn(RadioLink.prototype, "receive").mockReturnValue([]);
    const { sent, shown } = coast(30);
    expect(sent.length).toBeGreaterThan(0);
    expect(shown).toEqual([]);
  }, 30_000);

  it("shows a late message only when it arrives, with the time that it did", () => {
    const real = RadioLink.prototype.receive;
    let startSec: number | null = null;
    vi.spyOn(RadioLink.prototype, "receive").mockImplementation(function (this: RadioLink, t, pos) {
      startSec ??= t;
      return t < startSec + 20 ? [] : real.call(this, t, pos);
    });
    const { shown } = coast(30);
    expect(shown[0].view.receivedSec!).toBeGreaterThanOrEqual(startSec! + 20);
    expect(shown[0].view.receivedSec!).toBeLessThan(startSec! + 21);
  }, 30_000);
});
