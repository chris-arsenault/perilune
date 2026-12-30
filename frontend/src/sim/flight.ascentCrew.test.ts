/** The scripted crew when things go wrong: interrupted by a person, or let down by the ship. */

import { describe, expect, it } from "vitest";
import type {
  AscentScenarioPreset,
  DskyKey,
  MissionEvent,
  ObservatorySnapshot,
  SimCommand,
} from "../contracts";
import type { AscentCrew } from "../crew";
import type { AscentLeg } from "./ascentLeg";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

type Task = AscentCrew["task"];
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
        if (snap.simTimeSec === beforeSec) break; // Eagle has hit the Moon
        if (i % 30 === 0) await new Promise<void>((resolve) => setTimeout(resolve, 0));
      }
      return done(snap);
    },
  };
}

const crewOf = ({ leg }: Flight): AscentCrew => (leg as unknown as { crew: AscentCrew }).crew;
const docked = (snap: ObservatorySnapshot): boolean => snap.ascent!.docked;

/** Take over for a few seconds with another display on the DSKY, then give the controls back. */
function interrupt({ sim }: Flight, keys: readonly DskyKey[]): void {
  sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
  sim.step(0.5);
  for (const key of keys) {
    sim.handleCommand({ type: "DSKY_KEY", key });
    sim.step(0.3);
  }
  sim.step(1);
  sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });
}
const NOTHING: readonly DskyKey[] = [];
const OTHER_DISPLAY: readonly DskyKey[] = ["VERB", "1", "6", "NOUN", "5", "4", "ENTR"];

describe("the crew carries on after MANUAL", () => {
  /** What shows that nothing was lost, and how long that may take (s). */
  type Goal = readonly [reached: (flight: Flight) => boolean, withinSec: number];
  const logged = (title: string) => (flight: Flight) => flight.events.has(title);
  const COUNTING: Goal = [(flight) => crewOf(flight).task === "COUNTDOWN", 400];
  const INSERTED: Goal = [logged("RENDEZVOUS RADAR ON"), 600];
  const TRACKING: Goal = [(f) => f.sim.getSnapshot().agc.dsky.prog === "20", 60];
  const SOLVED: Goal = [logged("TPI SOLUTION"), 600];
  const BURNT: Goal = [logged("TPI COMPLETE"), 1_200];
  const CAPTURE: Goal = [logged("CAPTURE — DOCKED WITH COLUMBIA"), 2_000];

  const CASES: readonly (readonly [Task, AscentScenarioPreset, Goal])[] = [
    ["SURFACE", "ASCENT_FULL", COUNTING],
    ["LOADED", "ASCENT_FULL", COUNTING],
    ["COUNTDOWN", "ASCENT_LIFTOFF", [logged("ASCENT ENGINE IGNITION"), 90]],
    ["ASCENT", "ASCENT_LIFTOFF", INSERTED],
    ["INSERTED", "ASCENT_LIFTOFF", TRACKING],
    ["TRACK", "TPI_RENDEZVOUS", SOLVED],
    ["FIRST", "TPI_RENDEZVOUS", SOLVED],
    ["WAIT", "TPI_RENDEZVOUS", SOLVED],
    ["FINAL", "TPI_RENDEZVOUS", SOLVED],
    ["READ", "TPI_RENDEZVOUS", BURNT],
    ["ARM", "TPI_RENDEZVOUS", BURNT],
    ["BURN", "TPI_RENDEZVOUS", BURNT],
    ["BRAKE", "LUNAR_DOCKING", CAPTURE],
    ["TRANSFER", "LUNAR_DOCKING", CAPTURE],
    ["DOCK", "LUNAR_DOCKING", CAPTURE],
  ];

  describe.each([
    ["at once, in the middle of a procedure", 0.5, NOTHING],
    ["later, with another noun left on display", 6, OTHER_DISPLAY],
  ] as const)("%s", (_, afterSec, keys) => {
    it.each(CASES)(
      "%s",
      async (task, preset, [goal, withinSec]) => {
        const flight = start(preset);
        const crew = crewOf(flight);
        expect(await flight.fly(() => crew.task === task, 1_400, 0.2)).toBe(true);
        await flight.fly(() => false, afterSec, 0.1);
        interrupt(flight, keys);
        const reached = await flight.fly(() => goal(flight), withinSec);
        const failures = [...flight.events.keys()].filter((t) =>
          /NOT FLOWN|GIVEN UP|NO LI/.test(t)
        );
        expect(failures).toEqual([]);
        expect(reached).toBe(true);
      },
      240_000
    );
  });
});

describe("the LGC and the crew find each other again", () => {
  it("makes the burn when a person has already asked for the final answer", async () => {
    const flight = start("TPI_RENDEZVOUS");
    await flight.fly(() => crewOf(flight).task === "WAIT", 400);
    interrupt(flight, ["PRO"]);
    expect(await flight.fly(() => flight.events.has("TPI COMPLETE"), 1_200)).toBe(true);
    expect(flight.events.has("TPI NOT FLOWN")).toBe(false);
  }, 120_000);

  it("solves again however quickly another program is selected and left", () => {
    for (const afterSec of [140, 146, 152]) {
      const { sim } = start("TPI_RENDEZVOUS");
      sim.step(afterSec);
      sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
      const keys = "VERB 3 7 ENTR 2 0 ENTR VERB 3 7 ENTR 3 4 ENTR VERB 1 6 NOUN 7 4 ENTR";
      for (const key of keys.split(" ") as DskyKey[]) {
        sim.handleCommand({ type: "DSKY_KEY", key });
        sim.step(0.1);
      }
      expect(sim.getSnapshot().agc.dsky.verbNounFlash).toBe(false);
      let flashing = false;
      for (let t = 0; t < 120 && !flashing; t++) {
        flashing = sim.step(1).agc.dsky.verbNounFlash;
      }
      expect(flashing, `selected ${afterSec} s in`).toBe(true);
    }
  }, 120_000);

  it("docks after drifting round behind Columbia, who turns to face Eagle again", async () => {
    const flight = start("LUNAR_DOCKING");
    await flight.fly(() => crewOf(flight).task === "BRAKE", 60);
    const radar: SimCommand = { type: "OPERATE_SWITCH", switch: "LM_RENDEZVOUS_RADAR" };
    flight.sim.handleCommand(radar);
    await flight.fly(() => crewOf(flight).task === "STUCK", 300);
    // By now Eagle has drifted past Columbia, who is behind her
    await flight.fly(() => false, 60);
    interrupt(flight, NOTHING);
    expect(await flight.fly(docked, 2_400)).toBe(true);
  }, 120_000);

  it("finds Columbia again when Eagle has been turned away before docking", async () => {
    const flight = start("LUNAR_DOCKING");
    await flight.fly(() => crewOf(flight).task === "DOCK", 600);
    await flight.fly(() => false, 20);
    const { sim } = flight;
    const turn = (pitchRateCmd: number) =>
      sim.handleCommand({ type: "SET_MANUAL_INPUT", input: { pitchRateCmd } });
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    turn(1);
    await flight.fly(() => false, 40);
    turn(0);
    await flight.fly(() => false, 3);
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });
    expect(await flight.fly(docked, 1_500)).toBe(true);
  }, 120_000);
});

describe("what the crew reports", () => {
  const change = ({ sim }: Flight, spoil: (command: SimCommand) => SimCommand | null): void => {
    const target = sim as unknown as { executeCommand(c: SimCommand, by: "CREW" | "USER"): void };
    const execute = target.executeCommand.bind(sim);
    target.executeCommand = (command, by) => {
      const left = spoil(command);
      if (left) execute(left, by);
    };
  };

  it("does not call a burn made when the jets never fired", async () => {
    const flight = start("TPI_RENDEZVOUS");
    const lgc = flight.sim["descentComputer"];
    const read = lgc.readAscentStageOutputs.bind(lgc);
    lgc.readAscentStageOutputs = () => ({ ...read(), rcsChannel5: 0, rcsChannel6: 0 });
    expect(await flight.fly(() => flight.events.has("TPI NOT FLOWN"), 1_200)).toBe(true);
    expect(flight.events.get("TPI NOT FLOWN")!.detail).toMatch(/felt no push/);
    expect(flight.events.has("TPI — RCS THRUSTING")).toBe(false);
    expect(flight.events.has("TPI COMPLETE")).toBe(false);
  }, 120_000);

  it("says that ENGINE STOP cut a burn short, and lets the button out before the next", async () => {
    const flight = start("TPI_RENDEZVOUS");
    await flight.fly((s) => s.phase === "TPI_BURN", 1_200);
    flight.sim.handleCommand({ type: "ENGINE_STOP" });
    expect(flight.sim.step(0.1).crew.engineStopLatched).toBe(true);
    expect(await flight.fly(() => flight.events.has("MCC1 COMPLETE"), 1_500)).toBe(true);
    expect(flight.events.get("TPI STOPPED SHORT")!.detail).toMatch(/ENGINE STOP is pressed/);
    expect(flight.events.has("ENGINE STOP RELEASED")).toBe(true);
    expect(flight.sim.getSnapshot().crew.engineStopLatched).toBe(false);
  }, 240_000);

  it.each([
    ["ENGINE STOP WAS PRESSED", (f: Flight) => f.sim.handleCommand({ type: "ENGINE_STOP" })],
    [
      "PROPELLANT RAN OUT",
      (f: Flight) => {
        // The valves stay open whatever the LGC says
        const lgc = f.sim["descentComputer"];
        const read = lgc.readAscentStageOutputs.bind(lgc);
        lgc.readAscentStageOutputs = () => ({ ...read(), engineOn: true });
      },
    ],
  ])(
    "names the cause when the ascent ends: %s",
    async (cause, act) => {
      const flight = start("ASCENT_LIFTOFF");
      await flight.fly((s) => s.ascent!.burnElapsedSec > 430, 520);
      act(flight);
      await flight.fly((s) => s.mission!.handoffCount === 1, 60);
      const titles = [...flight.events.keys()];
      expect(titles.some((t) => t.endsWith(cause))).toBe(true);
      expect(titles.some((t) => t.includes("LGC CUT"))).toBe(false);
    },
    120_000
  );

  it("gives up without the radar instead of waiting for ever", async () => {
    const flight = start("LUNAR_DOCKING");
    await flight.fly(() => crewOf(flight).task === "BRAKE", 60);
    flight.sim.handleCommand({ type: "OPERATE_SWITCH", switch: "LM_RENDEZVOUS_RADAR" });
    const GIVEN_UP = "RENDEZVOUS GIVEN UP — NO RADAR";
    expect(await flight.fly(() => flight.events.has(GIVEN_UP), 300)).toBe(true);
    expect(flight.sim.getSnapshot().phase).toBe("ASCENT_ORBIT");
  }, 60_000);

  it("switches the radar on again when it finds it off after MANUAL", async () => {
    const flight = start("LUNAR_DOCKING");
    await flight.fly(() => crewOf(flight).task === "BRAKE", 60);
    flight.sim.handleCommand({ type: "OPERATE_SWITCH", switch: "LM_RENDEZVOUS_RADAR" });
    interrupt(flight, NOTHING);
    expect(await flight.fly(docked, 1_500)).toBe(true);
  }, 120_000);

  it("leaves a radar on that a person has already switched on", async () => {
    const flight = start("ASCENT_LIFTOFF");
    await flight.fly((s) => s.ascent!.apsIgnited, 60);
    flight.sim.handleCommand({ type: "OPERATE_SWITCH", switch: "LM_RENDEZVOUS_RADAR" });
    await flight.fly(() => crewOf(flight).task === "TRACK", 600);
    expect(crewOf(flight).task).toBe("TRACK");
    expect(flight.leg.flight.switches.radarOn).toBe(true);
  }, 120_000);

  it("says so when no PAD ever comes", async () => {
    const flight = start("ASCENT_FULL");
    flight.sim["workGroundLoop"] = () => {};
    const title = "NO LIFTOFF — NO PAD RECEIVED";
    expect(await flight.fly(() => flight.events.has(title), 12_000)).toBe(true);
  }, 120_000);

  it("does not hang when the display it needs never comes", async () => {
    const flight = start("TPI_RENDEZVOUS");
    change(flight, (c) => (c.type === "DSKY_KEY" && c.key === "NOUN" ? null : c));
    expect(await flight.fly(() => flight.events.has("TPI NOT FLOWN"), 1_500)).toBe(true);
  }, 120_000);

  it("shows how long the ascent still has to burn, from the program's own count", async () => {
    const flight = start("ASCENT_LIFTOFF");
    await flight.fly((s) => s.ascent!.burnElapsedSec > 100, 200);
    const { klumpp, ascent } = flight.sim.getSnapshot();
    expect(klumpp.tgoSec).toBeCloseTo(ascent!.timeToCutoffSec, 6);
    expect(klumpp.tgoSec).toBeGreaterThan(300);
    expect(klumpp.tgoSec).toBeLessThan(360);
  }, 60_000);
});
