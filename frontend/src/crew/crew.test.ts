import { describe, expect, it } from "vitest";
import type { DapAxisPhasePlane, DskyKey, EntryPad } from "../contracts";
import {
  ALARM_REACTION_SEC,
  ASCENT_CREW_TAPE,
  ASCENT_MILESTONE_KEYS,
  ASCENT_PROCEDURES,
  AutomatedCrew,
  entryPadKeys,
  buildAscentCrewCallout,
  buildContinuousCrewCallout,
  buildReentryCrewCallout,
  CISLUNAR_CREW_TAPE,
  CREW_TAPE,
  DISPLAY_N62_KEYS,
  getActiveAscentCrewCallout,
  getActiveCislunarCrewCallout,
  getActiveCrewCallout,
  getActiveLaunchCrewCallout,
  getActiveReentryCrewCallout,
  getActiveTapeEvent,
  gimbalEquivalentStick,
  LAUNCH_CREW_TAPE,
  LAUNCH_PROCEDURES,
  MONITOR_N40_KEYS,
  MONITOR_N62_KEYS,
  MONITOR_N64_KEYS,
  MONITOR_N68_KEYS,
  MONITOR_N76_KEYS,
  MONITOR_N81_KEYS,
  PROCEED_KEYS,
  REENTRY_CREW_TAPE,
  REENTRY_MILESTONE_KEYS,
  SELECT_P12_KEYS,
  SELECT_P32_KEYS,
  SELECT_P34_KEYS,
  SELECT_P35_KEYS,
  SELECT_P61_KEYS,
  SELECT_P62_KEYS,
  SELECT_P68_KEYS,
} from "./index";

const TICK = 0.025;

/** Run the crew over a time span and collect the keys pressed, with their times. */
function run(
  crew: AutomatedCrew,
  fromSec: number,
  toSec: number,
  progLampLit: (t: number) => boolean = () => false
): { t: number; key: DskyKey }[] {
  const pressed: { t: number; key: DskyKey }[] = [];
  for (let i = 0; fromSec + i * TICK < toSec; i++) {
    const t = fromSec + i * TICK;
    for (const a of crew.step({ missionTimeSec: t, progLampLit: progLampLit(t) })) {
      if (a.type === "DSKY_KEY") pressed.push({ t, key: a.key });
    }
  }
  return pressed;
}

describe("AutomatedCrew", () => {
  it("types scheduled procedures one key at a time", () => {
    const crew = new AutomatedCrew([{ id: "monitor", missionTimeSec: 10, keys: MONITOR_N68_KEYS }]);
    crew.takeOver(0);
    const pressed = run(crew, 0, 20);
    expect(pressed.map((p) => p.key)).toEqual(MONITOR_N68_KEYS);
    expect(pressed[0].t).toBeCloseTo(10, 6);
    for (let i = 1; i < pressed.length; i++) {
      expect(pressed[i].t - pressed[i - 1].t).toBeGreaterThan(0.19);
    }
  });

  it("does not replay procedures from before it took over", () => {
    const crew = new AutomatedCrew([{ id: "monitor", missionTimeSec: 10, keys: MONITOR_N68_KEYS }]);
    crew.takeOver(11);
    expect(run(crew, 11, 30)).toEqual([]);
  });

  it("answers each program alarm once, after its reaction time", () => {
    const crew = new AutomatedCrew([]);
    crew.takeOver(0);
    const pressed = run(crew, 0, 40, (t) => (t >= 5 && t < 15) || t >= 30);
    expect(pressed.map((p) => p.key)).toEqual(["KEY_REL", "KEY_REL"]);
    expect(pressed[0].t).toBeCloseTo(5 + ALARM_REACTION_SEC, 1);
    expect(pressed[1].t).toBeCloseTo(30 + ALARM_REACTION_SEC, 1);
  });

  it("types a procedure again when an alarm breaks into it, but only once", () => {
    const first = { id: "first", missionTimeSec: 1, keys: MONITOR_N68_KEYS };
    const second = { id: "second", missionTimeSec: 1, keys: SELECT_P68_KEYS };
    const crew = new AutomatedCrew([first, second]);
    crew.takeOver(0);
    const once = run(crew, 0, 20, (t) => t < 3).map((p) => p.key);
    const start = once.indexOf("KEY_REL");
    expect(start).toBeGreaterThan(0);
    expect(once.slice(start + 1)).toEqual([...MONITOR_N68_KEYS, ...SELECT_P68_KEYS]);

    const again = new AutomatedCrew([first, second]);
    again.takeOver(0);
    const twice = run(again, 0, 20, (t) => t < 2 || (t > 2.1 && t < 4)).map((p) => p.key);
    expect(twice.slice(twice.lastIndexOf("KEY_REL") + 1)).toEqual(SELECT_P68_KEYS);
  });

  it.each(["takeOver", "resetDynamic", "resumeDynamic"] as const)(
    "types a procedure again after %s, though an alarm broke into the same one before",
    (start) => {
      const procedure = { id: "first", missionTimeSec: 1, keys: MONITOR_N68_KEYS };
      const crew = new AutomatedCrew([procedure]);
      crew.takeOver(0);
      const fly = () => run(crew, 0, 20, (t) => t < 3).map((p) => p.key);
      const before = fly();
      expect(before.slice(before.indexOf("KEY_REL") + 1)).toEqual(MONITOR_N68_KEYS);
      crew[start](0);
      crew.scheduleProcedure(procedure);
      expect(fly()).toEqual(before);
    }
  );

  it("executes LAUNCH_PROCEDURES in chronological order across liftoff, staging, and S-IVB orbit insertion", () => {
    expect(LAUNCH_PROCEDURES.map((p) => p.missionTimeSec)).toEqual([4.0, 165.0, 552.0]);
    expect(LAUNCH_PROCEDURES.map((p) => p.keys)).toEqual([
      MONITOR_N62_KEYS,
      DISPLAY_N62_KEYS,
      MONITOR_N62_KEYS,
    ]);

    const crew = new AutomatedCrew(LAUNCH_PROCEDURES);
    crew.takeOver(0);
    const liftoffKeys = run(crew, 0, 10);
    expect(liftoffKeys.map((p) => p.key)).toEqual(MONITOR_N62_KEYS);
    expect(liftoffKeys[0].t).toBeCloseTo(4.0, 6);

    const stagingKeys = run(crew, 164, 170);
    expect(stagingKeys.map((p) => p.key)).toEqual(DISPLAY_N62_KEYS);
    expect(stagingKeys[0].t).toBeCloseTo(165.0, 6);

    const orbitKeys = run(crew, 551, 558);
    expect(orbitKeys.map((p) => p.key)).toEqual(MONITOR_N62_KEYS);
    expect(orbitKeys[0].t).toBeCloseTo(552.0, 6);
  });

  it("dynamically schedules deduplicated continuous-mission DSKY procedures and builds continuous voice callouts", () => {
    const crew = new AutomatedCrew([]);
    crew.takeOver(360_000);
    crew.scheduleProcedure({
      id: "cont-undock",
      missionTimeSec: 363_005,
      keys: MONITOR_N81_KEYS,
    });
    // Duplicate ID is ignored cleanly
    crew.scheduleProcedure({
      id: "cont-undock",
      missionTimeSec: 363_006,
      keys: MONITOR_N40_KEYS,
    });
    crew.scheduleProcedure({
      id: "cont-doi",
      missionTimeSec: 363_035,
      keys: MONITOR_N40_KEYS,
    });

    const keys = run(crew, 363_000, 363_045);
    expect(keys.map((k) => k.key)).toEqual([...MONITOR_N81_KEYS, ...MONITOR_N40_KEYS]);

    const undockCall = buildContinuousCrewCallout("LM_UNDOCKING", 363_000, 363_000);
    expect(undockCall.getLabel).toBe("100:50:00");
    expect(undockCall.text).toContain("Eagle has wings");
    const doiCall = buildContinuousCrewCallout("DOI_IGNITION", 363_035, 363_035);
    expect(doiCall.text).toContain("DOI ignition");
  });

  it("preserves upcoming dynamically scheduled procedures across AUTO -> MANUAL -> AUTO via resumeDynamic", () => {
    const crew = new AutomatedCrew([]);
    crew.resetDynamic(1_000);
    crew.scheduleProcedure({
      id: "past-proc",
      missionTimeSec: 1_010,
      keys: MONITOR_N62_KEYS,
    });
    crew.scheduleProcedure({
      id: "future-proc",
      missionTimeSec: 1_050,
      keys: MONITOR_N40_KEYS,
    });

    // Returning to AUTO at t = 1,025 s drops past-proc but retains future-proc
    crew.resumeDynamic(1_025);
    const keys = run(crew, 1_025, 1_060);
    expect(keys.map((k) => k.key)).toEqual(MONITOR_N40_KEYS);
    expect(keys[0].t).toBeCloseTo(1_050, 6);
  });

  it("tells the LGC once that the ship has landed", () => {
    const crew = new AutomatedCrew([]);
    crew.takeOver(0);
    const keys: string[] = [];
    for (let t = 0; t < 20; t += 0.1) {
      for (const a of crew.step({ missionTimeSec: t, progLampLit: false, onSurface: t > 5 })) {
        if (a.type === "DSKY_KEY") keys.push(a.key);
      }
    }
    expect(keys).toEqual(SELECT_P68_KEYS);
  });

  it("executes Stage 4 ASCENT_PROCEDURES and dynamic ASCENT_MILESTONE_KEYS (V37E 12E, V16N76E, PRO, P32/P34/P35 V16N81E)", () => {
    const crew = new AutomatedCrew(ASCENT_PROCEDURES);
    crew.takeOver(0);
    const prepKeys = run(crew, 0, 12);
    expect(prepKeys.map((k) => k.key)).toEqual([...SELECT_P12_KEYS, ...MONITOR_N76_KEYS]);

    const proKeys = run(crew, 113, 116);
    expect(proKeys.map((k) => k.key)).toEqual(PROCEED_KEYS);

    const dyn = new AutomatedCrew([]);
    dyn.resetDynamic(400);
    dyn.scheduleProcedure({
      id: "ascent-csi",
      missionTimeSec: 405,
      keys: ASCENT_MILESTONE_KEYS.P32_CSI_SELECT,
    });
    dyn.scheduleProcedure({
      id: "ascent-tpi",
      missionTimeSec: 420,
      keys: ASCENT_MILESTONE_KEYS.P34_TPI_SELECT,
    });
    dyn.scheduleProcedure({
      id: "ascent-tpf",
      missionTimeSec: 435,
      keys: ASCENT_MILESTONE_KEYS.P35_TPF_SELECT,
    });
    const dynKeys = run(dyn, 400, 445);
    expect(dynKeys.map((k) => k.key)).toEqual([
      ...SELECT_P32_KEYS,
      ...MONITOR_N81_KEYS,
      ...SELECT_P34_KEYS,
      ...MONITOR_N81_KEYS,
      ...SELECT_P35_KEYS,
      ...MONITOR_N81_KEYS,
    ]);
  });

  it("works the entry PAD: P61 with the separation angles, P62, the SEP switches, then displays", () => {
    const pad: EntryPad = {
      kind: "ENTRY_PAD",
      tSeparationSec: 130,
      gyroTorqueDeg: [0, 0, 0],
      alignment: [1, 0, 0, 0, 1, 0, 0, 0, 1],
      gimbalDeg: [0, 263.3, 315],
      tEntryInterfaceSec: 957,
      speedMps: 11_036,
      flightPathDeg: -6.56,
      rangeToGoM: 2_778_000,
    };
    const crew = new AutomatedCrew([]);
    crew.resetDynamic(100);
    crew.scheduleProcedure({ id: "p61", missionTimeSec: 101, keys: entryPadKeys(pad) });
    crew.scheduleProcedure({
      id: "p62",
      missionTimeSec: 115,
      keys: REENTRY_MILESTONE_KEYS.P62_SM_SEP,
    });
    crew.scheduleProcedure({ id: "sep", missionTimeSec: 130, keys: [], action: "SEPARATE_SM" });
    crew.scheduleProcedure({
      id: "n64",
      missionTimeSec: 131,
      keys: REENTRY_MILESTONE_KEYS.ENTRY_N64_MONITOR,
    });

    const keys: string[] = [];
    let separatedSec = 0;
    for (let t = 100; t < 140; t += 0.025) {
      for (const action of crew.step({ missionTimeSec: t, progLampLit: false })) {
        if (action.type === "SEPARATE_SM") separatedSec = t;
        if (action.type === "DSKY_KEY") keys.push(action.key);
      }
    }
    expect(separatedSec).toBeCloseTo(130, 1);
    const angle = (digits: string) => ["PLUS", ...digits, "ENTR"];
    expect(keys).toEqual([
      ...["VERB", "2", "5", "NOUN", "2", "2", "ENTR"],
      ...angle("00000"),
      ...angle("26330"),
      ...angle("31500"),
      ...SELECT_P61_KEYS,
      ...SELECT_P62_KEYS,
      ...MONITOR_N64_KEYS,
    ]);
  });
});

describe("gimbalEquivalentStick", () => {
  const makeRollPlane = (
    angleErrorDeg: number,
    rateErrorDegPerSec: number,
    firing: -1 | 0 | 1
  ): DapAxisPhasePlane => ({
    axis: "ROLL",
    current: { angleErrorDeg, rateErrorDegPerSec, firing },
    trail: [],
    deadbandDeg: 0.3,
    rateLimitDegPerSec: 6.0,
    switchLinearSec: 0.9,
    switchQuadSec2PerDeg: 0.05,
  });

  it("normalizes gimbal pitch/yaw by gimbalMaxRad and mirrors DAP roll axis deflection", () => {
    const rollPlane = makeRollPlane(6, 0, 1);
    const stick = gimbalEquivalentStick(0.06, -0.03, 0.12, rollPlane);
    expect(stick.pitch).toBeCloseTo(0.5, 6);
    expect(stick.yaw).toBeCloseTo(-0.25, 6);
    // 1 * 0.55 + (6 / 12) * 0.45 = 0.775
    expect(stick.roll).toBeCloseTo(0.775, 6);
  });

  it("clamps saturated deflections to [-1, 1] and guards zero/non-finite gimbal limits", () => {
    const neutralRoll = makeRollPlane(0, 0, 0);
    const clamped = gimbalEquivalentStick(0.5, -0.5, 0.1, neutralRoll);
    expect(clamped).toEqual({ pitch: 1, roll: 0, yaw: -1 });

    const zeroMax = gimbalEquivalentStick(0.05, -0.05, 0, neutralRoll);
    expect(zeroMax).toEqual({ pitch: 0, roll: 0, yaw: 0 });

    const nonFinite = gimbalEquivalentStick(Number.NaN, Number.POSITIVE_INFINITY, 0.1, neutralRoll);
    expect(nonFinite).toEqual({ pitch: 0, roll: 0, yaw: 0 });
  });
});

describe("Crew tape", () => {
  it("provides ordered historical Apollo 11 crew tape callouts", () => {
    expect(CREW_TAPE.length).toBeGreaterThanOrEqual(15);
    for (let i = 1; i < CREW_TAPE.length; i++) {
      expect(CREW_TAPE[i].missionTimeSec).toBeGreaterThan(CREW_TAPE[i - 1].missionTimeSec);
    }
    const alarmCall = getActiveCrewCallout(321);
    expect(alarmCall?.text).toContain("1202");
    const landedCall = getActiveCrewCallout(754);
    expect(landedCall?.text).toContain("Eagle has landed");
  });

  it("provides ordered historical Apollo 11 Saturn V launch crew tape callouts", () => {
    expect(LAUNCH_CREW_TAPE.length).toBeGreaterThanOrEqual(10);
    for (let i = 1; i < LAUNCH_CREW_TAPE.length; i++) {
      expect(LAUNCH_CREW_TAPE[i].missionTimeSec).toBeGreaterThan(
        LAUNCH_CREW_TAPE[i - 1].missionTimeSec
      );
    }
    expect(getActiveLaunchCrewCallout(0)?.text).toContain("Liftoff");
    expect(getActiveLaunchCrewCallout(12)?.text).toContain("Roll program");
    expect(getActiveLaunchCrewCallout(84)?.text).toContain("Max-Q");
    expect(getActiveLaunchCrewCallout(136)?.text).toContain("Inboard cutoff");
    expect(getActiveLaunchCrewCallout(163)?.text).toContain("five J-2s");
    expect(getActiveLaunchCrewCallout(199)?.text).toContain("Tower jettisoned");
    expect(getActiveLaunchCrewCallout(462)?.text).toContain("center engine cutoff");
    expect(getActiveLaunchCrewCallout(550)?.text).toContain("S-IVB ignition");
    expect(getActiveLaunchCrewCallout(700)?.text).toContain("SECO");
    expect(getActiveLaunchCrewCallout(750)).toBeNull();
  });

  it("provides ordered historical Apollo 11 cislunar & LOI crew tape callouts", () => {
    expect(CISLUNAR_CREW_TAPE.length).toBeGreaterThanOrEqual(10);
    for (let i = 1; i < CISLUNAR_CREW_TAPE.length; i++) {
      expect(CISLUNAR_CREW_TAPE[i].missionTimeSec).toBeGreaterThan(
        CISLUNAR_CREW_TAPE[i - 1].missionTimeSec
      );
    }
    expect(getActiveCislunarCrewCallout(0)?.text).toContain("Go for TLI");
    expect(getActiveCislunarCrewCallout(10)?.text).toContain("J-2 burn");
    expect(getActiveCislunarCrewCallout(291)?.text).toContain("SECO-2");
    expect(getActiveCislunarCrewCallout(305)?.text).toContain("SLA panels deployed");
    expect(getActiveCislunarCrewCallout(405)?.text).toContain("hard-docked");
    expect(getActiveCislunarCrewCallout(465)?.text).toContain("PTC barbecue roll");
    expect(getActiveCislunarCrewCallout(212_505)?.text).toContain("lunar sphere of influence");
    expect(getActiveCislunarCrewCallout(267_080)?.text).toContain("Loss of Signal");
    expect(getActiveCislunarCrewCallout(267_735)?.text).toContain("SPS ignition");
    expect(getActiveCislunarCrewCallout(268_105)?.text).toContain("in orbit around the Moon");
    expect(getActiveCislunarCrewCallout(300_000)).toBeNull();
  });

  it("provides ordered authentic Apollo 11 Stage 4 Lunar Ascent & Rendezvous callouts", () => {
    expect(ASCENT_CREW_TAPE.length).toBe(11);
    for (let i = 1; i < ASCENT_CREW_TAPE.length; i++) {
      expect(ASCENT_CREW_TAPE[i].missionTimeSec).toBeGreaterThan(
        ASCENT_CREW_TAPE[i - 1].missionTimeSec
      );
    }
    expect(getActiveAscentCrewCallout(-120)?.text).toContain("cleared for takeoff");
    expect(getActiveAscentCrewCallout(0)?.text).toContain("abort stage");
    expect(getActiveAscentCrewCallout(10)?.text).toContain("Pitchover");
    expect(getActiveAscentCrewCallout(435)?.text).toContain("back in lunar orbit");
    expect(getActiveAscentCrewCallout(9_720)?.text).toContain("26.6 degrees");
    expect(getActiveAscentCrewCallout(12_780)?.text).toContain("hard dock");

    const dynamicDock = buildAscentCrewCallout("HARD_DOCK", 460_500, 460_500);
    expect(dynamicDock.getLabel).toBe("127:55:00");
    expect(dynamicDock.highlight).toBe(true);
  });

  it("provides ordered authentic Apollo 11 Stage 5 TEI, Reentry & Splashdown callouts", () => {
    expect(REENTRY_CREW_TAPE.length).toBe(12);
    for (let i = 1; i < REENTRY_CREW_TAPE.length; i++) {
      expect(REENTRY_CREW_TAPE[i].missionTimeSec).toBeGreaterThan(
        REENTRY_CREW_TAPE[i - 1].missionTimeSec
      );
    }
    expect(getActiveReentryCrewCallout(487_242)?.text).toContain("jettisoned");
    expect(getActiveReentryCrewCallout(487_422)?.text).toContain("P40 SPS ignition");
    expect(getActiveReentryCrewCallout(701_285)?.text).toContain("Service Module jettisoned");
    expect(getActiveReentryCrewCallout(702_185)?.text).toContain("400,000 feet");
    expect(getActiveReentryCrewCallout(702_255)?.text).toContain("blackout");
    expect(getActiveReentryCrewCallout(702_690)?.text).toContain("drogue chutes");
    expect(getActiveReentryCrewCallout(702_755)?.text).toContain("Ringsail");
    expect(getActiveReentryCrewCallout(703_115)?.text).toContain("USS Hornet");

    const splash = buildReentryCrewCallout("SPLASHDOWN", 703_115, 703_115);
    expect(splash.getLabel).toBe("195:18:35");
    expect(splash.highlight).toBe(true);
  });

  it("supports generic time-windowed lookup via getActiveTapeEvent", () => {
    const tape = [
      { missionTimeSec: 10, label: "first" },
      { missionTimeSec: 25, label: "second" },
    ] as const;
    expect(getActiveTapeEvent([], 10)).toBeNull();
    expect(getActiveTapeEvent(tape, 9.9)).toBeNull();
    expect(getActiveTapeEvent(tape, 10)).toEqual(tape[0]);
    expect(getActiveTapeEvent(tape, 20, 10)).toEqual(tape[0]);
    expect(getActiveTapeEvent(tape, 20.1, 10)).toBeNull();
    expect(getActiveTapeEvent(tape, 30, 5)).toEqual(tape[1]);
    expect(getActiveTapeEvent(tape, 30.1, 5)).toBeNull();
  });
});
