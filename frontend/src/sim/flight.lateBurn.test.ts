import { describe, expect, it } from "vitest";
import type { ManeuverPad } from "../contracts";
import { maneuverPadKeys, platformTorqueKeys } from "../crew";
import type { PadBook } from "../crew";
import type { CislunarComputerHarness } from "./cislunarComputerHarness";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

const insides = (sim: UnifiedMissionSimulation) =>
  sim as unknown as { crewPads: PadBook; cislunarComputer: CislunarComputerHarness };

function start(preset: "TRANSEARTH_COAST" | "TEI_FULL"): UnifiedMissionSimulation {
  const sim = new UnifiedMissionSimulation(preset);
  sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
  sim.handleCommand({ type: "SET_CONTROL_MODE", mode: "PGNS_AUTO" });
  return sim;
}

function waitForPad(sim: UnifiedMissionSimulation, burn: "MCC5" | "TEI"): ManeuverPad {
  for (let i = 0; i < 900 && !insides(sim).crewPads.pad(burn); i++) sim.step(1);
  return insides(sim).crewPads.pad(burn)!;
}

/** Key a PAD in by hand at the page, turning the platform first if it says so. */
function keyIn(sim: UnifiedMissionSimulation, pad: ManeuverPad): void {
  const press = (keys: ReturnType<typeof maneuverPadKeys>) => {
    for (const key of keys) {
      sim.handleCommand({ type: "DSKY_KEY", key });
      sim.step(0.2);
    }
  };
  if (pad.gyroTorqueDeg) press(platformTorqueKeys(pad.gyroTorqueDeg));
  while (insides(sim).cislunarComputer.isTorquingPlatform()) sim.step(1);
  press(maneuverPadKeys(pad));
}

/** Fly on with automatic warp, as the page does, and return when each event was logged. */
function flyUntil(sim: UnifiedMissionSimulation, tSec: number): Map<string, number> {
  const seen = new Map<string, number>();
  let snap = sim.getSnapshot();
  while (snap.vehicle.missionTimeSec < tSec) {
    snap = sim.step(snap.timeScale > 16 ? snap.timeScale * 0.05 : 1);
    for (const e of snap.events) {
      if (!seen.has(e.title)) seen.set(e.title, snap.vehicle.missionTimeSec);
    }
  }
  return seen;
}

describe("a burn keyed for later than the PAD says", () => {
  it.each([60, 200, 1_500])(
    "flies MCC-5 %i s late",
    (lateSec) => {
      const sim = start("TRANSEARTH_COAST");
      const pad = waitForPad(sim, "MCC5");
      const tIgnSec = pad.tIgnSec + lateSec;
      keyIn(sim, { ...pad, deltaVMps: 3, tIgnSec });
      const seen = flyUntil(sim, tIgnSec + 60);
      expect(seen.get("MCC-5 IGNITION — AJ10-137 SPS")).toBeCloseTo(tIgnSec, -1);
      expect([...seen.keys()]).toContain("MCC-5 COMPLETE");
      expect([...seen.keys()]).not.toContain("CONTINUING WITHOUT MCC-5");
    },
    180_000
  );

  it("still flies MCC-5 if it is only keyed in once the coast has gone on without it", () => {
    const sim = start("TRANSEARTH_COAST");
    const pad = waitForPad(sim, "MCC5");
    const seen = flyUntil(sim, pad.tIgnSec + 60);
    expect([...seen.keys()]).toContain("CONTINUING WITHOUT MCC-5");
    const tIgnSec = sim.getSnapshot().vehicle.missionTimeSec + 900;
    keyIn(sim, { ...pad, deltaVMps: 3, tIgnSec });
    const later = flyUntil(sim, tIgnSec + 60);
    expect(later.get("MCC-5 IGNITION — AJ10-137 SPS")).toBeCloseTo(tIgnSec, -1);
  }, 180_000);

  it("goes on without MCC-5 once the CMC has refused the ignition", () => {
    const sim = start("TRANSEARTH_COAST");
    const pad = waitForPad(sim, "MCC5");
    const tooSoonSec = sim.getSnapshot().vehicle.missionTimeSec + 45; // No time to turn the ship
    keyIn(sim, { ...pad, gyroTorqueDeg: undefined, deltaVMps: 3, tIgnSec: tooSoonSec });
    const seen = flyUntil(sim, pad.tIgnSec + 60);
    expect([...seen.keys()]).toContain("CONTINUING WITHOUT MCC-5");
    expect([...seen.keys()]).not.toContain("MCC-5 IGNITION — AJ10-137 SPS");
  }, 180_000);

  it.each(["keyed by hand", "keyed again over the crew's entry"])(
    "flies TEI 200 s late, %s",
    (how) => {
      const sim = start("TEI_FULL");
      const pad = waitForPad(sim, "TEI");
      if (how !== "keyed by hand") {
        sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });
        flyUntil(sim, pad.tIgnSec - 150);
        sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
        sim.handleCommand({ type: "SET_CONTROL_MODE", mode: "PGNS_AUTO" });
      }
      const tIgnSec = pad.tIgnSec + 200;
      keyIn(sim, { ...pad, gyroTorqueDeg: undefined, tIgnSec });
      const seen = flyUntil(sim, tIgnSec + 20);
      expect(seen.get("TEI IGNITION — AJ10-137 SPS")).toBeCloseTo(tIgnSec, -1);
      expect([...seen.keys()]).not.toContain("TEI NOT FLOWN");
    },
    180_000
  );
});
