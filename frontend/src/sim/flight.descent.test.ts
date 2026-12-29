import { afterEach, describe, expect, it, onTestFinished, vi } from "vitest";
import type { GroundMessage, Vec3 } from "../contracts";
import { RadioLink } from "../radio";
import { guardLgcMemory } from "./lgcMemoryGuard.test-helper";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

/** Change or drop (`null`) messages on their way to Eagle. */
function interfere(change: (message: GroundMessage) => GroundMessage | null): void {
  const real = RadioLink.prototype.receive;
  vi.spyOn(RadioLink.prototype, "receive").mockImplementation(function (this: RadioLink, t, pos) {
    return real.call(this, t, pos).flatMap((received) => {
      const message = change(received.message);
      return message ? [{ ...received, message }] : [];
    });
  });
}

/**
 * Fly from undocking to the surface, or until powered descent has been given up. The scripted
 * crew and the autopilot go off after the event titled `manualAfter`.
 */
function flyDown(manualAfter?: string) {
  const sim = new UnifiedMissionSimulation("LUNAR_ORBIT_DOI");
  const seen = new Map<string, string>();
  let snap = sim.getSnapshot();
  const endSec = snap.vehicle.missionTimeSec + 7_500;
  while (snap.vehicle.missionTimeSec < endSec) {
    snap = sim.step(snap.timeScale > 16 ? snap.timeScale * 0.05 : 0.5);
    for (const e of snap.events) seen.set(e.title, e.detail);
    if (manualAfter && seen.has(manualAfter)) {
      sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    }
    if (snap.phase === "P68_LANDED" && snap.vehicle.touchdownStatus.startsWith("LANDED")) break;
    if (seen.has("NO POWERED DESCENT")) break;
  }
  return { sim, seen, snap, positionM: snap.vehicle.positionEnuM };
}

/** Shift the state vector in the uplink. The platform's axes are west, south and up at the site. */
function shiftUplink(offsetM: Vec3): void {
  interfere((message) => {
    if (message.kind !== "LGC_UPLINK") return message;
    const { posM, ...rest } = message.stateVector;
    const shifted: Vec3 = [posM[0] + offsetM[0], posM[1] + offsetM[1], posM[2] + offsetM[2]];
    return { ...message, stateVector: { ...rest, posM: shifted } };
  });
}

describe("powered descent is flown by the LGC from Mission Control's uplink and the crew's keys", () => {
  afterEach(() => vi.restoreAllMocks());

  it("lands near the site, and only the LGC writes its memory", () => {
    const guard = guardLgcMemory();
    onTestFinished(() => guard.remove());
    const { seen, snap, positionM } = flyDown();
    expect(seen.has("PDI — POWERED DESCENT IGNITION")).toBe(true);
    expect(snap.vehicle.touchdownStatus).toBe("LANDED_NOMINAL");
    expect(Math.hypot(positionM[0], positionM[1])).toBeLessThan(150);
    expect([...guard.outsideWrites]).toEqual([]);
    expect(guard.powerUps).toBe(1);
  }, 180_000);

  // An error in the uplink changes by the time of landing, because the LGC carries it along an
  // orbit: 3,000 m across the track shrinks to about 530 m, and 600 m along it grows to 940 m.
  it.each<[string, Vec3, Vec3]>([
    ["3,000 m south", [0, 3_000, 0], [290, 533, 0]],
    ["600 m east", [-600, 0, 0], [-945, -45, 0]],
  ])(
    "misses the site by an uplink error: %s",
    (_, errorM, missM) => {
      shiftUplink(errorM);
      const { sim, snap, positionM } = flyDown();
      expect(snap.phase).toBe("P68_LANDED");
      expect(Math.abs(positionM[0] - missM[0])).toBeLessThan(150);
      expect(Math.abs(positionM[1] - missM[1])).toBeLessThan(150);
      // The LGC does not know: by its own reckoning it is at the site.
      const believedM = sim["descentComputer"].readNavigation().posEnuM;
      expect(Math.hypot(believedM[0], believedM[1])).toBeLessThan(150);
    },
    180_000
  );

  it("lands softly with a state vector 300 m too high: the landing radar corrects height", () => {
    shiftUplink([0, 0, 300]);
    const { snap } = flyDown();
    expect(snap.vehicle.touchdownStatus).toBe("LANDED_NOMINAL");
    expect(Math.abs(snap.vehicle.touchdownVerticalSpeedMps!)).toBeLessThan(3);
  }, 180_000);

  it("stays in orbit when the uplink is lost, though the crew has the PAD", () => {
    interfere((message) => (message.kind === "LGC_UPLINK" ? null : message));
    const { seen, snap } = flyDown();
    expect(seen.has("PDI PAD RECEIVED")).toBe(true);
    expect(seen.get("NO POWERED DESCENT")).toMatch(/no state vector/);
    expect(snap.mission!.activeLeg).toBe("CISLUNAR");
  }, 120_000);

  it("stays in orbit when no message arrives", () => {
    interfere(() => null);
    const { seen, snap } = flyDown();
    expect(seen.get("NO POWERED DESCENT")).toMatch(/No descent PAD/);
    expect(snap.mission!.activeLeg).toBe("CISLUNAR");
  }, 120_000);

  it("stays in orbit when nobody selects P63", () => {
    const { seen, snap } = flyDown("PDI PAD RECEIVED");
    expect(seen.has("LGC UPLINK — STATE VECTOR & LANDING SITE")).toBe(true);
    expect(seen.get("NO POWERED DESCENT")).toMatch(/without P63 running/);
    expect(snap.mission!.activeLeg).toBe("CISLUNAR");
  }, 120_000);

  it("does not light the engine with the autopilot off", () => {
    const { seen, snap } = flyDown("HANDOFF 2 — P63 AVERAGE-G");
    expect(seen.get("NO POWERED DESCENT")).toMatch(/did not light/);
    expect(seen.has("PDI — POWERED DESCENT IGNITION")).toBe(false);
    expect(snap.vehicle.dps.thrustN).toBe(0);
  }, 120_000);
});
