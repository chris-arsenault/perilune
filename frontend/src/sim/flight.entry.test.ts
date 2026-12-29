import { afterEach, describe, expect, it, onTestFinished, vi } from "vitest";
import type { EntryPad, ObservatorySnapshot, Vec3 } from "../contracts";
import { PadBook } from "../crew";
import { cduWordToRad } from "../fsw";
import {
  CmReentryPhysicsEngine,
  platformAxes,
  vecCross,
  vecDot,
  vecNorm,
  vecNormalize,
  vecSub,
} from "../physics";
import { AgcAddr } from "../agc";
import { RadioLink } from "../radio";
import { CislunarComputerHarness } from "./cislunarComputerHarness";
import { guardCmcMemory } from "./cmcMemoryGuard.test-helper";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

const cmcOf = (sim: UnifiedMissionSimulation) =>
  (sim as unknown as { cislunarComputer: CislunarComputerHarness }).cislunarComputer;

const padOf = (sim: UnifiedMissionSimulation) =>
  (sim as unknown as { crewPads: PadBook }).crewPads.entryPad();

/** Degrees between two angles. */
const apart = (a: number, b: number) => Math.abs(((((a - b) % 360) + 540) % 360) - 180);

/** Gimbal angles on the CMC's counters: roll, pitch, yaw, as on the PAD (deg). */
function gimbalsDeg(sim: UnifiedMissionSimulation): number[] {
  const { erasable } = cmcOf(sim).cpu.memory;
  return [AgcAddr.CDUZ, AgcAddr.CDUY, AgcAddr.CDUX].map(
    (counter) => (cduWordToRad(erasable[counter]) * 180) / Math.PI
  );
}

/** Fly on to the water, or until `done`. */
async function flyHome(
  sim: UnifiedMissionSimulation,
  done: (snap: ObservatorySnapshot) => boolean = () => false,
  atSeparation: () => void = () => {}
) {
  let snap = sim.getSnapshot();
  const titles = new Set<string>();
  const programs: string[] = [];
  const alarms = new Set<number>();
  let worstRangeKm = 0;
  let worstFarRangeKm = 0;
  let farthestShownKm = 0;
  let separation: { snap: ObservatorySnapshot; before: ObservatorySnapshot } | null = null;
  for (let i = 0; i < 40_000 && !snap.reentry!.splashedDown && !done(snap); i++) {
    const before = snap;
    // Tick by tick around separation, to see across it
    const near = before.phase === "SM_JETTISON" && !before.reentry!.smJettisoned;
    snap = sim.step(near ? 0.025 : snap.timeScale > 16 ? snap.timeScale * 0.05 : 1);
    for (const e of snap.events) titles.add(e.title);
    if (programs.at(-1) !== snap.agc.dsky.prog) programs.push(snap.agc.dsky.prog);
    if (!before.reentry!.smJettisoned && snap.reentry!.smJettisoned) {
      separation = { snap, before };
      atSeparation();
    }
    const { dsky, lastAlarmCode } = snap.agc;
    if (lastAlarmCode !== null) alarms.add(lastAlarmCode);
    // Before the air bites the capsule is a third of the way round the Earth from the ship.
    if (dsky.noun === "64" && Number(dsky.r3.digits) > 0 && snap.reentry!.gLoad < 0.01) {
      const shownKm = Number(dsky.r3.digits);
      farthestShownKm = Math.max(farthestShownKm, shownKm);
      const errorKm = Math.abs(shownKm - snap.reentry!.rangeToHornetM / 1_000);
      worstFarRangeKm = Math.max(worstFarRangeKm, errorKm);
    }
    if (dsky.prog === "67" && dsky.noun === "67" && snap.reentry!.earthSpeedMps > 1_000) {
      const shownKm = Number(dsky.r1.digits);
      worstRangeKm = Math.max(
        worstRangeKm,
        Math.abs(shownKm - snap.reentry!.rangeToHornetM / 1_000)
      );
    }
    if (i % 200 === 0) await new Promise<void>((resolve) => setTimeout(resolve, 0));
  }
  return {
    snap,
    titles,
    programs,
    alarms,
    separation,
    worstRangeKm,
    worstFarRangeKm,
    farthestShownKm,
  };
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
    const checkpoint = vi.spyOn(CislunarComputerHarness.prototype, "loadReturnCheckpoint");
    const guard = guardCmcMemory();
    onTestFinished(guard.remove);
    // The capsule as it comes off the service module, before its own jets have fired
    const capsule = vi.spyOn(CmReentryPhysicsEngine.prototype, "step");
    onTestFinished(() => capsule.mockRestore());
    const sim = new UnifiedMissionSimulation("TRANSEARTH_COAST");
    guard.startOver();
    capsule.mockClear();
    let gimbals: number[] = [];
    let platformY: Vec3 = [0, 0, 0];
    const flight = await flyHome(sim, undefined, () => {
      gimbals = gimbalsDeg(sim);
      platformY = platformAxes(cmcOf(sim).readPlatform())[1];
      guard.displayFeeds.clear();
    });
    const { snap, titles, programs, alarms, separation } = flight;

    expect(titles).toContain("ENTRY PAD RECEIVED");
    expect(titles).toContain("STATE VECTOR UPLINKED");
    expect(titles).toContain("SPLASHDOWN — USS HORNET RECOVERY ZONE");
    expect(programs.slice(-6)).toEqual(["61", "62", "63", "64", "65", "67"]);
    expect(snap.reentry!.rangeToHornetM).toBeLessThan(5_000);
    expect(snap.reentry!.peakGLoad).toBeLessThan(8);
    expect(snap.reentry!.splashdownSpeedMps!).toBeLessThan(10);

    // What N67 shows is the CMC's own reckoning, and it is right.
    expect(flight.worstRangeKm).toBeGreaterThan(0);
    expect(flight.worstRangeKm).toBeLessThan(25);
    expect(flight.farthestShownKm).toBeGreaterThan(8_000);
    expect(flight.worstFarRangeKm).toBeLessThan(40);

    expect(alarms.size).toBe(0);
    expect([...guard.outsideWrites]).toEqual([]);
    expect([...guard.displayFeeds]).toEqual([]);
    expect(guard.powerUps).toBe(0);
    expect(checkpoint).not.toHaveBeenCalled();

    // The capsule leaves the service module with the attitude and rates the ship had.
    const { before, snap: after } = separation!;
    expect(capsule.mock.calls[0][0]).toBe(0);
    const { angularVelocityBodyRadPerSec } = capsule.mock.results[0].value.state;
    const dot = before.vehicle.attitude.reduce((s, q, i) => s + q * after.vehicle.attitude[i], 0);
    expect(Math.abs(dot)).toBeGreaterThan(1 - 1e-6);
    const rates = before.vehicle.angularVelocityBodyRadPerSec;
    expect(vecNorm(rates)).toBeGreaterThan(4e-4); // Enough that losing them would show
    const jump = vecSub(angularVelocityBodyRadPerSec, rates);
    expect(vecNorm(jump)).toBeLessThan(2e-4);

    // That is the attitude on the PAD, on a platform turned square to the trajectory.
    padOf(sim)!.gimbalDeg.forEach((deg, i) => expect(apart(deg, gimbals[i])).toBeLessThan(1));
    const { positionEnuM, velocityEnuMps } = after.vehicle; // Inertial at this stage
    const across = vecNormalize(vecCross(positionEnuM, velocityEnuMps));
    expect(vecDot(platformY, across)).toBeGreaterThan(Math.cos((0.1 * Math.PI) / 180));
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

  it("separates the modules itself at 400,000 ft, and says so, if nobody has", () => {
    const sim = new UnifiedMissionSimulation("SM_JETTISON");
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    let snap = sim.getSnapshot();
    for (let i = 0; i < 1_200 && !snap.reentry!.smJettisoned; i++) snap = sim.step(1);
    expect(snap.reentry!.earthAltitudeM).toBeGreaterThan(110_000);
    expect(snap.reentry!.earthAltitudeM).toBeLessThan(122_500);
    const event = snap.events.find((e) => e.title === "SM-107 SERVICE MODULE JETTISONED");
    expect(event?.detail).toContain("Flown by the simulator");
  }, 60_000);

  it("does not say the CMC flies when the hand controller has the jets", () => {
    const sim = new UnifiedMissionSimulation("SM_JETTISON");
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    sim.handleCommand({ type: "SET_CONTROL_MODE", mode: "MANUAL_DIRECT" });
    sim.handleCommand({ type: "SEPARATE_SM" });
    let snap = sim.step(1);
    const details = new Map<string, string>();
    for (let i = 0; i < 1_200 && snap.reentry!.gLoad < 1; i++) {
      snap = sim.step(1);
      for (const e of snap.events) details.set(e.title, e.detail);
    }
    for (const title of [
      "SM-107 SERVICE MODULE JETTISONED",
      "CMC PROGRAM 63",
      "HANDOFF — EARTH ENTRY INTERFACE (400,000 FT)",
      "CMC PROGRAM 64",
    ]) {
      expect(details.get(title), title).toContain("the CMC does not steer");
    }
    // Nobody called up another noun, so N62 is still there, now on the CMC's own altitude.
    expect(snap.agc.dsky.noun).toBe("62");
    const shownKm = Number(snap.agc.dsky.r2.digits);
    expect(Math.abs(shownKm - snap.reentry!.earthAltitudeM / 1_000)).toBeLessThan(5);
  }, 60_000);

  it("gets its entry PAD, and home, though nobody flew MCC-5", async () => {
    const sim = new UnifiedMissionSimulation("TRANSEARTH_COAST");
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    const manual = await flyHome(sim, (s) =>
      s.events.some((e) => e.title === "ENTRY PAD RECEIVED")
    );
    expect(manual.titles).toContain("CONTINUING WITHOUT MCC-5");
    expect(manual.titles).toContain("STATE VECTOR UPLINKED");
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });
    const { snap, titles } = await flyHome(sim);
    expect(titles).not.toContain("MCC-5 COMPLETE");
    expect(snap.reentry!.rangeToHornetM).toBeLessThan(5_000);
    expect(snap.reentry!.peakGLoad).toBeLessThan(8);
  }, 300_000);

  it("keeps the switches guarded far from Earth", () => {
    const sim = new UnifiedMissionSimulation("TRANSEARTH_COAST");
    const snap = sim.handleCommand({ type: "SEPARATE_SM" });
    expect(snap.reentry!.smJettisoned).toBe(false);
    expect(snap.events.some((e) => e.title === "CM/SM SEP SWITCHES GUARDED")).toBe(true);
  });
});
