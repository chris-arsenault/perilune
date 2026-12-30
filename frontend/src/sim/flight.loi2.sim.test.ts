import { afterEach, describe, expect, it, vi } from "vitest";
import type { ManeuverPad } from "../contracts";
import { PadBook } from "../crew";
import { RadioLink } from "../radio";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

/** Fly from LOI-1 past the time of LOI-2, with every event title seen on the way. */
function flyToParkingOrbit() {
  const sim = new UnifiedMissionSimulation("LOI_BURN");
  const seen = new Map<string, string>();
  let snap = sim.getSnapshot();
  let wasInOrbit = false;
  let loi2Lit = false;
  while (snap.vehicle.missionTimeSec < 80.4 * 3600 && snap.phase !== "LM_UNDOCKING") {
    snap = sim.step(snap.timeScale > 16 ? snap.timeScale * 0.016 : 0.25);
    wasInOrbit ||= snap.phase === "LUNAR_ORBIT";
    loi2Lit ||= wasInOrbit && (snap.cislunar?.engineIgnited ?? false);
    for (const e of snap.events) seen.set(e.title, e.detail);
  }
  return { seen, loi2Lit };
}

/** Change the LOI-2 PAD the crew has in hand. */
function alterLoi2Pad(change: Partial<ManeuverPad>): void {
  const real = PadBook.prototype.pad;
  vi.spyOn(PadBook.prototype, "pad").mockImplementation(function (this: PadBook, burn) {
    const pad = real.call(this, burn);
    return burn === "LOI2" && pad ? { ...pad, ...change } : pad;
  });
}

describe("LOI-2 is flown by the CMC from what the crew keys in", () => {
  afterEach(() => vi.restoreAllMocks());

  it("circularizes with the right PAD", () => {
    const { seen } = flyToParkingOrbit();
    expect(seen.has("LOI-2 PAD RECEIVED")).toBe(true);
    expect(seen.get("LOI-2 CUTOFF")).toContain("CMC P40");
    expect(seen.has("CIRCULAR LUNAR ORBIT — STATIO TRANQUILLITATIS PLANE")).toBe(true);
  }, 120_000);

  it("leaves an elliptical orbit with a wrong PAD", () => {
    alterLoi2Pad({ deltaVMps: 10 });
    const { seen } = flyToParkingOrbit();
    const counted = /after ([\d.]+) m\/s/.exec(seen.get("LOI-2 CUTOFF") ?? "")?.[1];
    expect(Math.abs(Number(counted) - 10)).toBeLessThan(0.2);
    expect(seen.has("LUNAR ORBIT NOT CIRCULARIZED")).toBe(true);
  }, 120_000);

  it("does not burn when the PAD never reaches the crew", () => {
    vi.spyOn(RadioLink.prototype, "receive").mockReturnValue([]);
    const { seen, loi2Lit } = flyToParkingOrbit();
    expect(seen.has("LUNAR ORBIT ACHIEVED")).toBe(true);
    expect(seen.has("LOI-2 NOT FLOWN")).toBe(true);
    expect(loi2Lit).toBe(false);
  }, 120_000);
});
