/** Focused checks for the simplified AscentCrew and MANUAL -> AUTO alignment reporting. */

import { describe, expect, it } from "vitest";
import type {
  AscentScenarioPreset,
  DskyKey,
  MissionEvent,
  ObservatorySnapshot,
} from "../contracts";
import type { AscentCrew } from "../crew";
import type { AscentLeg } from "./ascentLeg";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

interface Flight {
  readonly sim: UnifiedMissionSimulation;
  readonly leg: AscentLeg;
  readonly events: ReadonlyMap<string, MissionEvent>;
  fly(done: (snap: ObservatorySnapshot) => boolean, forSec: number, dt?: number): Promise<boolean>;
}

function start(preset: AscentScenarioPreset): Flight {
  const sim = new UnifiedMissionSimulation(preset);
  const events = new Map<string, MissionEvent>();
  return {
    sim,
    leg: sim["ascentLeg"]!,
    events,
    async fly(done, forSec, dt) {
      let snap = sim.getSnapshot();
      const untilSec = snap.simTimeSec + forSec;
      for (let i = 1; !done(snap) && snap.simTimeSec < untilSec; i++) {
        const beforeSec = snap.simTimeSec;
        snap = sim.step(dt ?? (snap.timeScale > 16 ? Math.min(snap.timeScale * 0.05, 40) : 1));
        for (const event of snap.events) events.set(event.title, event);
        if (snap.simTimeSec === beforeSec) break;
        if (i % 30 === 0) await new Promise<void>((resolve) => setTimeout(resolve, 0));
      }
      return done(snap);
    },
  };
}

const crewOf = ({ leg }: Flight): AscentCrew => (leg as unknown as { crew: AscentCrew }).crew;

function keyIn(sim: UnifiedMissionSimulation, keys: readonly DskyKey[]): void {
  for (const key of keys) {
    sim.handleCommand({ type: "DSKY_KEY", key });
    sim.step(0.2);
  }
}

describe("AscentCrew behavior and MANUAL -> AUTO alignment warning", () => {
  it("warns AUTO RESUMED OUT OF ALIGNMENT when resuming AUTO off-program without crashing", async () => {
    const flight = start("TPI_RENDEZVOUS");
    await flight.fly(() => crewOf(flight).task === "FIRST", 60, 0.25);

    flight.sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    flight.sim.step(0.5);
    // Select P00 while the checklist expects P34
    keyIn(flight.sim, ["VERB", "3", "7", "ENTR", "0", "0", "ENTR"]);
    flight.sim.step(1);
    expect(flight.sim.getSnapshot().agc.dsky.prog).toBe("00");

    flight.sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });
    await flight.fly(() => flight.events.has("AUTO RESUMED OUT OF ALIGNMENT"), 10, 0.25);
    expect(flight.events.get("AUTO RESUMED OUT OF ALIGNMENT")?.severity).toBe("warn");
  }, 60_000);

  it("does not warn when resuming AUTO in alignment with the current step", async () => {
    const flight = start("ASCENT_LIFTOFF");
    await flight.fly(() => crewOf(flight).task === "COUNTDOWN", 30, 0.25);
    flight.sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    flight.sim.step(0.5);
    flight.sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });
    await flight.fly(() => false, 2, 0.25);
    expect(flight.events.has("AUTO RESUMED OUT OF ALIGNMENT")).toBe(false);
  }, 60_000);

  it("shows how long the ascent still has to burn, from the program's own count", async () => {
    const flight = start("ASCENT_LIFTOFF");
    await flight.fly((s) => s.ascent!.burnElapsedSec > 100, 200);
    const { klumpp, ascent } = flight.sim.getSnapshot();
    expect(klumpp.tgoSec).toBeCloseTo(ascent!.timeToCutoffSec, 6);
    expect(klumpp.tgoSec).toBeGreaterThan(300);
    expect(klumpp.tgoSec).toBeLessThan(360);
  }, 60_000);

  it("says so when no PAD ever comes", async () => {
    const flight = start("ASCENT_FULL");
    flight.sim["workGroundLoop"] = () => {};
    const title = "NO LIFTOFF — NO PAD RECEIVED";
    expect(await flight.fly(() => flight.events.has(title), 12_000)).toBe(true);
  }, 120_000);

  it("names the cause when ENGINE STOP cuts the ascent short", async () => {
    const flight = start("ASCENT_LIFTOFF");
    await flight.fly((s) => s.ascent!.burnElapsedSec > 430, 520);
    flight.sim.handleCommand({ type: "ENGINE_STOP" });
    await flight.fly((s) => s.mission!.handoffCount === 1, 60);
    const titles = [...flight.events.keys()];
    expect(titles.some((t) => t.endsWith("ENGINE STOP WAS PRESSED"))).toBe(true);
    expect(titles.some((t) => t.includes("LGC CUT"))).toBe(false);
  }, 120_000);
});
