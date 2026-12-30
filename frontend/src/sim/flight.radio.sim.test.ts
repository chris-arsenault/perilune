import { afterEach, describe, expect, it, vi } from "vitest";
import { RadioLink } from "../radio";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

/** Fly the return midcourse correction and give the velocity change it made and the event log. */
function flyMcc5() {
  const sim = new UnifiedMissionSimulation("TRANSEARTH_COAST");
  let snap = sim.step(0);
  for (let i = 0; i < 400; i++) snap = sim.step(1);
  return { titles: snap.events.map((e) => e.title), burnMps: snap.mission?.mccReturnDeltaVMps };
}

describe("burns come from the PADs the crew received", () => {
  afterEach(() => vi.restoreAllMocks());

  it("flies the correction that was read up", () => {
    const { titles } = flyMcc5();
    expect(titles).toContain("MCC-5 PAD RECEIVED");
    expect(titles.some((t) => t.startsWith("MCC-5 COMPLETE"))).toBe(true);
  }, 30_000);

  it("makes no burn when the radio is dead, and says so", () => {
    vi.spyOn(RadioLink.prototype, "receive").mockReturnValue([]);
    const { titles, burnMps } = flyMcc5();
    expect(titles).toContain("MCC-5 NOT FLOWN");
    expect(titles.some((t) => t.startsWith("MCC-5 COMPLETE"))).toBe(false);
    expect(burnMps ?? null).toBeNull();
  }, 30_000);

  it("flies a wrong PAD as read", () => {
    const real = RadioLink.prototype.receive;
    vi.spyOn(RadioLink.prototype, "receive").mockImplementation(function (this: RadioLink, t, pos) {
      return real.call(this, t, pos).map((m) => ({
        ...m,
        message: m.message.kind === "MANEUVER_PAD" ? { ...m.message, deltaVMps: 5 } : m.message,
      }));
    });
    expect(flyMcc5().burnMps).toBeCloseTo(5, 0);
  }, 30_000);
});
