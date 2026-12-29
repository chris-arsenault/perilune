import { afterEach, describe, expect, it, vi } from "vitest";
import type { EntryPad, ObservatorySnapshot } from "../contracts";
import { PadBook } from "../crew";
import { RadioLink } from "../radio";
import { CislunarComputerHarness } from "./cislunarComputerHarness";
import { guardErasable } from "./erasableGuard.test-helper";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

const cmcOf = (sim: UnifiedMissionSimulation) =>
  (sim as unknown as { cislunarComputer: CislunarComputerHarness }).cislunarComputer;

/** Fly on to the water, or until `done`. */
async function flyHome(
  sim: UnifiedMissionSimulation,
  done: (snap: ObservatorySnapshot) => boolean = () => false
) {
  let snap = sim.getSnapshot();
  const titles = new Set<string>();
  const programs: string[] = [];
  const alarms = new Set<number>();
  let worstRangeKm = 0;
  let separation: { snap: ObservatorySnapshot; before: ObservatorySnapshot } | null = null;
  for (let i = 0; i < 40_000 && !snap.reentry!.splashedDown && !done(snap); i++) {
    const before = snap;
    // Tick by tick around separation, to see across it
    const near = before.phase === "SM_JETTISON" && !before.reentry!.smJettisoned;
    snap = sim.step(near ? 0.025 : snap.timeScale > 16 ? snap.timeScale * 0.05 : 1);
    for (const e of snap.events) titles.add(e.title);
    if (programs.at(-1) !== snap.agc.dsky.prog) programs.push(snap.agc.dsky.prog);
    if (!before.reentry!.smJettisoned && snap.reentry!.smJettisoned) separation = { snap, before };
    const { dsky, lastAlarmCode } = snap.agc;
    if (lastAlarmCode !== null) alarms.add(lastAlarmCode);
    if (dsky.prog === "67" && dsky.noun === "67" && snap.reentry!.earthSpeedMps > 1_000) {
      const shownKm = Number(dsky.r1.digits);
      worstRangeKm = Math.max(
        worstRangeKm,
        Math.abs(shownKm - snap.reentry!.rangeToHornetM / 1_000)
      );
    }
    if (i % 200 === 0) await new Promise<void>((resolve) => setTimeout(resolve, 0));
  }
  return { snap, titles, programs, alarms, separation, worstRangeKm };
}

function alterEntryPad(change: Partial<EntryPad>): void {
  const real = PadBook.prototype.entryPad;
  vi.spyOn(PadBook.prototype, "entryPad").mockImplementation(function (this: PadBook) {
    const pad = real.call(this);
    return pad && { ...pad, ...change };
  });
}

describe("the way home from the last midcourse correction", () => {
  afterEach(() => vi.restoreAllMocks());

  it("flies one CMC, by radio, crew and jets alone, from transearth coast to the ship", async () => {
    const checkpoint = vi.spyOn(CislunarComputerHarness.prototype, "loadEntryCheckpoint");
    const sim = new UnifiedMissionSimulation("TRANSEARTH_COAST");
    const guard = guardErasable(cmcOf(sim).cpu);
    const { snap, titles, programs, alarms, separation, worstRangeKm } = await flyHome(sim);

    expect(titles).toContain("ENTRY PAD RECEIVED");
    expect(titles).toContain("STATE VECTOR UPLINKED");
    expect(titles).toContain("SPLASHDOWN — USS HORNET RECOVERY ZONE");
    expect(programs.slice(-6)).toEqual(["61", "62", "63", "64", "65", "67"]);
    expect(snap.reentry!.rangeToHornetM).toBeLessThan(5_000);
    expect(snap.reentry!.peakGLoad).toBeLessThan(8);
    expect(snap.reentry!.splashdownSpeedMps!).toBeLessThan(10);

    // What N67 shows is the CMC's own reckoning, and it is right.
    expect(worstRangeKm).toBeGreaterThan(0);
    expect(worstRangeKm).toBeLessThan(25);

    expect(alarms.size).toBe(0);
    expect([...guard.writes]).toEqual([]);
    expect(guard.reloads()).toBe(0);
    expect(checkpoint).not.toHaveBeenCalled();

    // The capsule leaves the service module with the attitude and rates the ship had.
    const { before, snap: after } = separation!;
    const dot = before.vehicle.attitude.reduce((s, q, i) => s + q * after.vehicle.attitude[i], 0);
    expect(Math.abs(dot)).toBeGreaterThan(1 - 1e-6);
    before.vehicle.angularVelocityBodyRadPerSec.forEach((rate, i) => {
      expect(Math.abs(rate - after.vehicle.angularVelocityBodyRadPerSec[i])).toBeLessThan(0.005);
    });
  }, 300_000);

  it("comes in unguided, and says so, when nothing gets through from the ground", async () => {
    const real = RadioLink.prototype.receive;
    vi.spyOn(RadioLink.prototype, "receive").mockImplementation(function (this: RadioLink, t, p) {
      return real
        .call(this, t, p)
        .filter(({ message: { kind } }) => kind !== "ENTRY_PAD" && kind !== "CMC_STATE_UPLINK");
    });
    const { snap, titles, programs, alarms } = await flyHome(
      new UnifiedMissionSimulation("TRANSEARTH_COAST"),
      (s) => s.reentry!.peakGLoad > 3
    );
    expect(titles).toContain("NO ENTRY PAD");
    expect(titles).not.toContain("STATE VECTOR UPLINKED");
    expect(snap.reentry!.smJettisoned).toBe(true);
    expect(programs.at(-1)).toBe("63");
    expect([...alarms]).toEqual([0o1703]);
    expect(snap.reentry!.commandedBankAngleDeg).toBe(0);
  }, 300_000);

  it("separates when the PAD says, even if the PAD is wrong", async () => {
    const { separation: right } = await flyHome(
      new UnifiedMissionSimulation("SM_JETTISON"),
      (s) => s.reentry!.smJettisoned
    );
    alterEntryPad({ tSeparationSec: right!.snap.simTimeSec + 60 });
    const { separation: late } = await flyHome(
      new UnifiedMissionSimulation("SM_JETTISON"),
      (s) => s.reentry!.smJettisoned
    );
    expect(late!.snap.simTimeSec - right!.snap.simTimeSec).toBeGreaterThan(59);
    expect(late!.snap.simTimeSec - right!.snap.simTimeSec).toBeLessThan(61);
  }, 120_000);

  it("separates only when somebody throws the switch", () => {
    const sim = new UnifiedMissionSimulation("SM_JETTISON");
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    let snap = sim.step(120);
    expect(snap.reentry!.smJettisoned).toBe(false);
    snap = sim.handleCommand({ type: "SEPARATE_SM" });
    expect(snap.reentry!.smJettisoned).toBe(true);
    expect(sim.step(1).agc.dsky.prog).toBe("63");
  }, 60_000);

  it("keeps the switches guarded far from Earth", () => {
    const sim = new UnifiedMissionSimulation("TRANSEARTH_COAST");
    const snap = sim.handleCommand({ type: "SEPARATE_SM" });
    expect(snap.reentry!.smJettisoned).toBe(false);
    expect(snap.events.some((e) => e.title === "CM/SM SEP SWITCHES GUARDED")).toBe(true);
  });
});
