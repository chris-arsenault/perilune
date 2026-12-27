import { describe, expect, it } from "vitest";
import type { DskyKey } from "../contracts";
import {
  ALARM_REACTION_SEC,
  AutomatedCrew,
  CISLUNAR_CREW_TAPE,
  CREW_TAPE,
  getActiveCislunarCrewCallout,
  getActiveCrewCallout,
  getActiveLaunchCrewCallout,
  getActiveTapeEvent,
  LAUNCH_CREW_TAPE,
  MONITOR_N68_KEYS,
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
