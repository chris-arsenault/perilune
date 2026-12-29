import { afterEach, describe, expect, it, vi } from "vitest";
import type { ManeuverPad } from "../contracts";
import { AutomatedCrew } from "../crew";
import { RadioLink } from "../radio";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

const AFTER_MCC2_SEC = 27 * 3600;

/** Fly from docking past the second midcourse correction. */
function flyPastMcc2() {
  const sim = new UnifiedMissionSimulation("TDE_DOCKING");
  let snap = sim.step(0);
  let sawEngine = false;
  while (snap.vehicle.missionTimeSec < AFTER_MCC2_SEC) {
    snap = sim.step(snap.timeScale > 16 ? snap.timeScale * 0.016 : 0.25);
    sawEngine ||= snap.vehicle.missionTimeSec > 90_000 && (snap.cislunar?.engineIgnited ?? false);
  }
  return {
    titles: snap.events.map((e) => e.title),
    burnMps: snap.mission?.mcc2DeltaVMps ?? null,
    sawEngine,
  };
}

/** Change what the crew hears of the MCC-2 PAD. */
function alterMcc2Pad(change: Partial<ManeuverPad>): void {
  const real = RadioLink.prototype.receive;
  vi.spyOn(RadioLink.prototype, "receive").mockImplementation(function (this: RadioLink, t, pos) {
    return real.call(this, t, pos).map((m) => ({
      ...m,
      message:
        m.message.kind === "MANEUVER_PAD" && m.message.burn === "MCC2"
          ? { ...m.message, ...change }
          : m.message,
    }));
  });
}

describe("MCC-2 is flown by the CMC from what the crew keys in", () => {
  afterEach(() => vi.restoreAllMocks());

  it("burns the velocity change on the PAD, right or wrong", () => {
    alterMcc2Pad({ deltaVMps: 12 });
    const { titles, burnMps } = flyPastMcc2();
    expect(titles).toContain("MCC-2 CUTOFF");
    expect(titles).not.toContain("LOI-1 CUTOFF");
    expect(Math.abs((burnMps ?? 0) - 12)).toBeLessThan(0.5);
  }, 60_000);

  it("does not burn when the radio is dead", () => {
    vi.spyOn(RadioLink.prototype, "receive").mockReturnValue([]);
    const { titles, burnMps, sawEngine } = flyPastMcc2();
    expect(titles).toContain("MCC-2 NOT FLOWN");
    expect(sawEngine).toBe(false);
    expect(burnMps).toBeNull();
  }, 60_000);

  it("does not burn when the crew has the PAD but keys nothing", () => {
    vi.spyOn(AutomatedCrew.prototype, "scheduleProcedure").mockImplementation(() => {});
    const { titles, burnMps, sawEngine } = flyPastMcc2();
    expect(titles).toContain("MCC-2 PAD RECEIVED");
    expect(sawEngine).toBe(false);
    expect(burnMps).toBeNull();
  }, 60_000);

  // The platform keeps one alignment all the way to the Moon; the real crew realigned it (P52).
  it.fails(
    "holds a burn attitude clear of gimbal lock",
    () => {
      const heard: ManeuverPad[] = [];
      const real = RadioLink.prototype.receive;
      vi.spyOn(RadioLink.prototype, "receive").mockImplementation(function (
        this: RadioLink,
        t,
        pos
      ) {
        const messages = real.call(this, t, pos);
        for (const { message } of messages)
          if (message.kind === "MANEUVER_PAD") heard.push(message);
        return messages;
      });
      flyPastMcc2();
      const yaw = heard.find((pad) => pad.burn === "MCC2")?.gimbalDeg[2] ?? 0;
      expect(Math.min(yaw, 360 - yaw)).toBeLessThan(70);
    },
    60_000
  );
});
