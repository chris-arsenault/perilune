import { describe, expect, it, onTestFinished } from "vitest";
import {
  DEG_TO_RAD,
  MOON_MU,
  RAD_TO_DEG,
  type AscentScenarioPreset,
  type GroundMessage,
  type MissionEvent,
  type ObservatorySnapshot,
  type SimCommand,
  type Vec3,
} from "../contracts";
import {
  getMoonStateEci,
  quatFromAxisAngle,
  quatRotateVec,
  vecAddScaled,
  vecCross,
  vecDistance,
  vecDot,
  vecNorm,
  vecNormalize,
  vecSub,
} from "../physics";
import type { AscentLeg } from "./ascentLeg";
import type { LuminaryLgcHarness } from "./computerHarness";
import { guardLgcMemory } from "./memoryGuard.test-helper";
import { createStageController } from "./stageDirector";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

interface Flight {
  readonly sim: UnifiedMissionSimulation;
  readonly leg: AscentLeg;
  readonly events: ReadonlyMap<string, MissionEvent>;
  readonly phases: ReadonlySet<string>;
  /** Every program and noun the DSKY has shown. */
  readonly shown: { readonly programs: ReadonlySet<string>; readonly nouns: ReadonlySet<string> };
  /** Columbia's elevation as the TPI burn began (deg). */
  readonly tpiElevationDeg: () => number | null;
  /** Fly until `done`, or for so many seconds of mission time at most. */
  fly(done: (snap: ObservatorySnapshot) => boolean, forSec: number): Promise<ObservatorySnapshot>;
  /** From now on, change what the LGC's outputs say before the ship reads them. */
  spoilOutputs(change: Partial<Outputs>): void;
}

type Outputs = ReturnType<LuminaryLgcHarness["readAscentStageOutputs"]>;

/** Start at a checkpoint, with everything written to the LGC from outside counted. */
function start(preset: AscentScenarioPreset): Flight {
  const sim = new UnifiedMissionSimulation(preset);
  const events = new Map<string, MissionEvent>();
  const phases = new Set<string>();
  const shown = { programs: new Set<string>(), nouns: new Set<string>() };
  let tpiElevationDeg: number | null = null;
  return {
    sim,
    leg: sim["ascentLeg"]!,
    events,
    phases,
    shown,
    tpiElevationDeg: () => tpiElevationDeg,
    async fly(done, forSec) {
      let snap = sim.getSnapshot();
      const untilSec = snap.simTimeSec + forSec;
      for (let i = 1; !done(snap) && snap.simTimeSec < untilSec; i++) {
        const beforeSec = snap.simTimeSec;
        snap = sim.step(snap.timeScale > 16 ? Math.min(snap.timeScale * 0.05, 40) : 1);
        phases.add(snap.phase);
        shown.programs.add(snap.agc.dsky.prog);
        shown.nouns.add(snap.agc.dsky.noun);
        if (snap.phase === "TPI_BURN") tpiElevationDeg ??= snap.ascent!.csmElevationDeg;
        for (const event of snap.events) events.set(event.title, event);
        if (snap.simTimeSec === beforeSec) break; // Eagle has hit the Moon
        if (i % 30 === 0) await new Promise<void>((resolve) => setTimeout(resolve, 0));
      }
      return snap;
    },
    spoilOutputs(change) {
      const lgc = sim["descentComputer"];
      const read = lgc.readAscentStageOutputs.bind(lgc);
      lgc.readAscentStageOutputs = () => ({ ...read(), ...change });
    },
  };
}

const over = (snap: ObservatorySnapshot) => snap.ascent!.docked;
const seen = (flight: Flight, title: string) => () => flight.events.has(title);

/** Angle between the planes of Eagle's and Columbia's orbits (deg). */
function planeErrorDeg({ leg }: Flight): number {
  const { eagle, columbia } = leg.flight;
  const moon = getMoonStateEci(eagle.state.missionTimeSec);
  const [mine, hers] = [eagle.state, columbia].map(({ positionEciM, velocityEciMps }) =>
    vecNormalize(
      vecCross(vecSub(positionEciM, moon.positionEciM), vecSub(velocityEciMps, moon.velocityEciMps))
    )
  );
  return Math.acos(Math.min(1, vecDot(mine, hers))) * RAD_TO_DEG;
}

/** Change what Mission Control's messages say on their way to the ship. */
function garbleRadio(
  sim: UnifiedMissionSimulation,
  change: (message: GroundMessage) => GroundMessage
): void {
  const radio = sim["radio"];
  const receive = radio.receive.bind(radio);
  radio.receive = (tSec, posM) =>
    receive(tSec, posM).map((r) => ({ ...r, message: change(r.message) }));
}

/** Ignore crew actions that `block` picks out. */
function holdBack(sim: UnifiedMissionSimulation, block: (command: SimCommand) => boolean): void {
  const target = sim as unknown as {
    executeCommand(command: SimCommand, by: "CREW" | "USER"): void;
  };
  const execute = target.executeCommand.bind(sim);
  target.executeCommand = (command, by) => {
    if (!block(command)) execute(command, by);
  };
}

describe("Eagle from Tranquility Base to Columbia", () => {
  it("climbs as Apollo 11 did", async () => {
    const flight = start("ASCENT_LIFTOFF");
    await flight.fly((s) => s.ascent!.burnElapsedSec > 0, 60);
    const rise: number[] = [];
    // Aldrin's readings on the way up (seconds, ft/s, ft)
    for (const [sec, upFps, altitudeFt] of [
      [96, 150, 9_000],
      [125, 170, 14_000],
    ]) {
      const s = await flight.fly((snap) => snap.ascent!.burnElapsedSec >= sec, 200);
      const up = s.vehicle.velocityEnuMps[2];
      expect(Math.abs(up - upFps * 0.3048)).toBeLessThan(5);
      expect(Math.abs(s.vehicle.altitudeM - altitudeFt * 0.3048)).toBeLessThan(500);
    }
    await flight.fly((s) => {
      if (s.ascent!.burnElapsedSec > 20 && s.vehicle.velocityEnuMps[2] < 25) rise.push(1);
      return s.ascent!.burnElapsedSec >= 200;
    }, 100);
    expect(rise).toHaveLength(0);
  }, 60_000);

  it("flies from the surface to docking on uplink, PAD, sensors and crew input alone", async () => {
    const guard = guardLgcMemory();
    onTestFinished(() => guard.remove());
    const flight = start("ASCENT_FULL");
    const first = flight.sim.getSnapshot();
    expect(first.phase).toBe("SURFACE_STAY");
    expect(first.ascent!.staged).toBe(false);
    // The checkpoint itself is written into memory. Nothing after it may be.
    await flight.fly(() => false, 1);
    guard.outsideWrites.clear();
    const powerUps = guard.powerUps;

    const inserted = await flight.fly((s) => s.mission!.handoffCount === 1, 2_000);
    const orbit = inserted.ascent!;
    expect(orbit.lunarOrbitPeriluneAltM).toBeGreaterThan(14_000);
    expect(orbit.lunarOrbitPeriluneAltM).toBeLessThan(20_000);
    expect(orbit.lunarOrbitApoluneAltM).toBeGreaterThan(75_000);
    expect(orbit.lunarOrbitApoluneAltM).toBeLessThan(95_000);
    // 83 kg are left from a liftoff on time
    expect(orbit.apsPropellantKg).toBeGreaterThan(75);
    expect(orbit.apsPropellantKg).toBeLessThan(100);
    expect(planeErrorDeg(flight)).toBeLessThan(0.1);

    const end = await flight.fly(over, 15_000);
    for (const phase of [
      "ASCENT_BURN",
      "CSI_BURN",
      "CDH_BURN",
      "TPI_BURN",
      "TPF_BRAKING",
      "LUNAR_DOCKING",
    ]) {
      expect(flight.phases).toContain(phase);
    }
    const { contact } = flight.leg.flight;
    expect(end.ascent!.docked).toBe(true);
    expect(contact!.captured).toBe(true);
    expect(contact!.closingMps).toBeLessThan(0.31);
    expect(flight.tpiElevationDeg()).toBeGreaterThan(24);
    expect(flight.tpiElevationDeg()).toBeLessThan(31);
    for (const program of ["12", "20", "32", "33", "34", "35", "41"]) {
      expect(flight.shown.programs).toContain(program);
    }
    for (const noun of ["54", "74", "76", "81"]) expect(flight.shown.nouns).toContain(noun);
    expect(end.mission!.propellants.lmRcsPropKg).toBeGreaterThan(65);
    expect(end.mission!.propellants.lmRcsPropKg).toBeLessThan(115);
    expect([...guard.outsideWrites]).toEqual([]);
    expect(guard.powerUps).toBe(powerUps);
  }, 900_000);

  it("starts every checkpoint in the right place", () => {
    const presets: readonly AscentScenarioPreset[] = [
      "ASCENT_FULL",
      "ASCENT_LIFTOFF",
      "CSI_BURN",
      "TPI_RENDEZVOUS",
      "LUNAR_DOCKING",
    ];
    for (const preset of presets) {
      const snap = createStageController("LUNAR_ASCENT_RENDEZVOUS", preset).getSnapshot();
      expect(snap.mission!.activeLeg).toBe("ASCENT");
      expect(snap.vehicle.dps.ignited).toBe(false);
      expect(snap.stage.frame.id).toBe(
        preset.startsWith("ASCENT") ? "MOON_TRANQUILITY_ENU" : "MOON_INERTIAL"
      );
    }
  }, 60_000);
});

describe("liftoff", () => {
  const lit = (s: ObservatorySnapshot) => s.ascent!.apsThrustN > 10_000;

  it("waits for the crew to press PROCEED", async () => {
    const flight = start("ASCENT_LIFTOFF");
    holdBack(flight.sim, (c) => c.type === "DSKY_KEY" && c.key === "PRO");
    const snap = await flight.fly(lit, 90);
    expect(snap.phase).toBe("SURFACE_STAY");
    expect(snap.ascent!.apsPropellantKg).toBe(snap.ascent!.apsPropellantInitialKg);
  }, 60_000);

  it("keeps its place on the Moon in P68 when nobody keys V37E68E, whatever the radar reads", async () => {
    const sim = new UnifiedMissionSimulation("FINAL_HOVER");
    holdBack(sim, (c) => c.type === "DSKY_KEY");
    let snap = sim.getSnapshot();
    for (let i = 0; i < 120 && snap.mission!.activeLeg !== "ASCENT"; i++) snap = sim.step(1);
    const { flight } = sim["ascentLeg"]!;
    const lgc = sim["descentComputer"];
    const landed = lgc.readNavigation().posEnuM;
    // The rendezvous radar locks on to Columbia: 36 km away and coming nearer
    flight.readRadar = () => ({ rangeM: 36_000, rangeRateMps: 100, shaftRad: 0.1, trunnionRad: 0 });
    for (let i = 0; i < 60; i++) snap = sim.step(1);
    expect(snap.agc.dsky.prog).toBe("68");
    // The accelerometers' own drift is all there is
    expect(vecDistance(lgc.readNavigation().posEnuM, landed)).toBeLessThan(25);
  }, 60_000);

  it("needs the staging and engine-arm switches", async () => {
    for (const blocked of ["LM_ABORT_STAGE_SEP", "LM_ENGINE_ARM_ASCENT"]) {
      const flight = start("ASCENT_LIFTOFF");
      holdBack(flight.sim, (c) => c.type === "OPERATE_SWITCH" && c.switch === blocked);
      const snap = await flight.fly(lit, 90);
      expect(snap.ascent!.apsThrustN).toBe(0);
    }
  }, 60_000);

  it("stops at ENGINE STOP and does not light again", async () => {
    const flight = start("ASCENT_LIFTOFF");
    await flight.fly(lit, 60);
    await flight.fly(() => false, 20);
    flight.sim.handleCommand({ type: "ENGINE_STOP" });
    const stopped = await flight.fly(() => false, 3);
    expect(stopped.ascent!.apsThrustN).toBe(0);
    const later = await flight.fly(() => false, 10);
    expect(later.ascent!.apsThrustN).toBe(0);
    expect(flight.sim["descentComputer"].readAscentStageOutputs().engineOn).toBe(false);
  }, 60_000);

  it("does not take a late jet-timer interrupt for the end of the burn", async () => {
    const flight = start("ASCENT_LIFTOFF");
    await flight.fly(lit, 60);
    const { cpu } = flight.sim["descentComputer"];
    for (let i = 0; i < 20; i++) {
      cpu.requestInterrupt("T6RUPT");
      flight.sim.step(0.13);
    }
    expect(flight.sim.getSnapshot().ascent!.apsThrustN).toBeGreaterThan(10_000);
  }, 60_000);

  it("loses its steering when the LGC's jet commands are cut off", async () => {
    const flight = start("ASCENT_LIFTOFF");
    flight.spoilOutputs({ rcsChannel5: 0, rcsChannel6: 0 });
    const HIT = "EAGLE HIT THE MOON";
    await flight.fly((s) => seen(flight, HIT)() || s.mission!.handoffCount === 1, 560);
    expect(flight.events.has(HIT)).toBe(true);
    expect(flight.events.has("INSERTION — LGC CUT THE ENGINE OFF")).toBe(false);
  }, 120_000);

  it("does not lift off without Columbia's state vector", async () => {
    const flight = start("ASCENT_FULL");
    // The words are lost on the way up; the PAD is read up by voice.
    flight.sim["descentComputer"].receiveUplinkWord = () => {};
    const NO_LIFTOFF = "NO LIFTOFF — COMPUTER WITHOUT COLUMBIA'S STATE VECTOR";
    await flight.fly(seen(flight, NO_LIFTOFF), 1_100);
    expect(flight.events.has("NO TIME LEFT TO LOAD THE LGC")).toBe(true);
    expect(flight.events.has(NO_LIFTOFF)).toBe(true);
    const snap = await flight.fly(lit, 120);
    expect(snap.phase).toBe("SURFACE_STAY");
  }, 120_000);

  it("flies to the wrong orbit on a wrong PAD and a wrong state vector", async () => {
    const flight = start("ASCENT_FULL");
    const tilt = quatFromAxisAngle([1, 0, 0], 0.5 * DEG_TO_RAD);
    garbleRadio(flight.sim, (message) => {
      if (message.kind === "ASCENT_PAD") {
        return { ...message, horizontalMps: message.horizontalMps + 10 };
      }
      if (message.kind !== "COLUMBIA_UPLINK") return message;
      const { tSec, posM, velMps } = message.stateVector;
      return {
        ...message,
        stateVector: {
          tSec,
          posM: quatRotateVec(tilt, posM),
          velMps: quatRotateVec(tilt, velMps),
        },
      };
    });
    const { ascent } = await flight.fly((s) => s.mission!.handoffCount === 1, 2_000);
    expect(ascent!.lunarOrbitApoluneAltM).toBeGreaterThan(110_000);
    expect(planeErrorDeg(flight)).toBeGreaterThan(0.3);
  }, 240_000);

  it("stays on the Moon when no PAD comes", async () => {
    const flight = start("ASCENT_FULL");
    flight.sim["workGroundLoop"] = () => {};
    const snap = await flight.fly(lit, 1_100);
    expect(snap.phase).toBe("SURFACE_STAY");
    expect(snap.agc.dsky.prog).toBe("00");
  }, 120_000);
});

describe("the rendezvous", () => {
  const RADAR_SWITCH = "LM_RENDEZVOUS_RADAR";

  /** How far wrong the LGC has the speed of Eagle's orbit (m/s), from its energy. */
  const speedErrorMps = (flight: Flight): number => {
    const energy = (posM: Vec3, velMps: Vec3) => vecNorm(velMps) ** 2 / 2 - MOON_MU / vecNorm(posM);
    const { state } = flight.leg.flight.eagle;
    const moon = getMoonStateEci(state.missionTimeSec);
    const posM = vecSub(state.positionEciM, moon.positionEciM);
    const velMps = vecSub(state.velocityEciMps, moon.velocityEciMps);
    const lgc = flight.sim["descentComputer"].readRendezvous();
    return Math.abs(energy(lgc.posM, lgc.velMps) - energy(posM, velMps)) / vecNorm(velMps);
  };

  it("navigates by the radar, and worse without it", async () => {
    const errors: number[] = [];
    for (const radar of [true, false]) {
      const flight = start("CSI_BURN");
      // Eagle is 3 m/s faster than her computer thinks, as after a poor ascent
      const { eagle } = flight.leg.flight;
      const { missionTimeSec, velocityEciMps } = eagle.state;
      const { velocityEciMps: moonMps } = getMoonStateEci(missionTimeSec);
      const along = vecNormalize(vecSub(velocityEciMps, moonMps));
      eagle.strike(vecAddScaled(velocityEciMps, along, 3), [0, 0, 0]);
      if (!radar) {
        holdBack(flight.sim, (c) => c.type === "OPERATE_SWITCH" && c.switch === RADAR_SWITCH);
        if (flight.leg.flight.switches.radarOn) flight.leg.flight.toggleRadar();
      }
      // P20 takes no marks while P41 is up, so give it time after the burn
      await flight.fly(() => false, 1_300);
      errors.push(speedErrorMps(flight));
    }
    expect(errors[0]).toBeLessThan(1);
    expect(errors[1]).toBeGreaterThan(2);
  }, 400_000);

  it("makes no burn when the crew does not press PROCEED", async () => {
    const flight = start("TPI_RENDEZVOUS");
    holdBack(flight.sim, (c) => c.type === "DSKY_KEY" && c.key === "PRO");
    const before = flight.sim.getSnapshot().mission!.propellants.lmRcsPropKg;
    const snap = await flight.fly(() => false, 1_200);
    expect(flight.phases.has("TPI_BURN")).toBe(false);
    expect(before - snap.mission!.propellants.lmRcsPropKg).toBeLessThan(8);
  }, 240_000);

  it("stops a burn at ENGINE STOP", async () => {
    const flight = start("TPI_RENDEZVOUS");
    const lit = await flight.fly((s) => s.phase === "TPI_BURN", 1_200);
    expect(lit.phase).toBe("TPI_BURN");
    const toGain = () => flight.sim["descentComputer"].readRendezvous().toGainMps;
    expect(toGain()).toBeGreaterThan(3);
    flight.sim.handleCommand({ type: "ENGINE_STOP" });
    // The figure is a few seconds old
    await flight.fly(() => false, 5);
    const left = toGain();
    expect(left).toBeGreaterThan(2);
    await flight.fly(() => false, 60);
    // What the attitude jets add is all that changes: no trim either
    expect(Math.abs(toGain() - left)).toBeLessThan(0.4);
  }, 240_000);

  it("does not dock when the hand controllers are dead", async () => {
    const flight = start("LUNAR_DOCKING");
    holdBack(flight.sim, (c) => c.type === "SET_TRANSLATION");
    const snap = await flight.fly(over, 900);
    expect(snap.ascent!.docked).toBe(false);
  }, 120_000);

  it("docks from the last checkpoint and hands Columbia over for TEI", async () => {
    const flight = start("LUNAR_DOCKING");
    await flight.fly(over, 900);
    const rcsKg = flight.leg.rcsPropellantKg;
    expect(flight.leg.docked).toBe(true);
    expect(rcsKg).toBeGreaterThan(80);

    const home = await flight.fly((s) => s.mission!.activeLeg === "RETURN", 300);
    expect(home.mission!.activeLeg).toBe("RETURN");
    expect(home.mission!.propellants.lmRcsPropKg).toBeCloseTo(rcsKg, 3);
    const csm = flight.sim["returnCsm"]!;
    // Columbia flies on from where the ascent leg left her, a step ago at most
    const left = flight.leg.flight.columbia;
    expect(vecDistance(csm.velEci, left.velocityEciMps)).toBeLessThan(3);
    expect(vecDistance(csm.posEci, left.positionEciM)).toBeLessThan(4_000);
    expect(vecDistance(flight.sim["returnCompanion"]!.posEci, csm.posEci)).toBeLessThan(10);
    expect(flight.events.get("TEI PAD RECEIVED")).toBeDefined();
  }, 240_000);
});
