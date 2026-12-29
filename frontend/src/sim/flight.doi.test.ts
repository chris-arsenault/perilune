import { afterEach, describe, expect, it, vi } from "vitest";
import type { ManeuverPad } from "../contracts";
import { PadBook } from "../crew";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

/** Fly from undocking until powered descent starts or `endSec` after undocking. */
function flyDoi(endSec: number, manual = false) {
  const sim = new UnifiedMissionSimulation("LUNAR_ORBIT_DOI");
  if (manual) sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
  const seen = new Map<string, string>();
  let snap = sim.getSnapshot();
  const startSec = snap.vehicle.missionTimeSec;
  let lit = false;
  while (snap.vehicle.missionTimeSec < startSec + endSec) {
    snap = sim.step(snap.timeScale > 16 ? snap.timeScale * 0.05 : 0.25);
    lit ||= snap.vehicle.dps.ignited;
    for (const e of snap.events) seen.set(e.title, e.detail);
    if (snap.mission!.activeLeg !== "CISLUNAR") break;
  }
  return { seen, lit, snap };
}

function alterDoiPad(change: Partial<ManeuverPad>): void {
  const real = PadBook.prototype.pad;
  vi.spyOn(PadBook.prototype, "pad").mockImplementation(function (this: PadBook, burn) {
    const pad = real.call(this, burn);
    return burn === "DOI" && pad ? { ...pad, ...change } : pad;
  });
}

describe("DOI is flown by the LGC from what the crew keys in", () => {
  afterEach(() => vi.restoreAllMocks());

  it("reaches a 15 km perilune with the right PAD", () => {
    const { seen, snap } = flyDoi(5_000);
    expect(seen.get("DOI CUTOFF — DESCENT TRANSFER ORBIT")).toMatch(
      /LGC P40 cut off after 2\d\.\d/
    );
    expect(snap.mission!.activeLeg).toBe("DESCENT");
    expect(snap.vehicle.altitudeM).toBeGreaterThan(14_500);
    expect(snap.vehicle.altitudeM).toBeLessThan(16_000);
  }, 120_000);

  it("does not start down after a burn that is too small", () => {
    alterDoiPad({ deltaVMps: 5 });
    const { seen, snap } = flyDoi(8_000);
    const cutoff = seen.get("DOI CUTOFF — DESCENT TRANSFER ORBIT") ?? "";
    expect(Math.abs(Number(/after ([\d.]+) m\/s/.exec(cutoff)?.[1]) - 5)).toBeLessThan(0.15);
    expect(seen.has("NO POWERED DESCENT")).toBe(true);
    expect(snap.mission!.activeLeg).toBe("CISLUNAR");
  }, 120_000);

  it("does not burn when nobody keys the PAD in", () => {
    const { seen, lit, snap } = flyDoi(660, true);
    expect(lit).toBe(false);
    expect(seen.has("DOI NOT FLOWN")).toBe(true);
    expect(snap.phase).toBe("LUNAR_ORBIT");
  }, 120_000);
});
