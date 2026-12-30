import { describe, expect, it } from "vitest";
import type { DskyKey, DskyState } from "../contracts";
import { AscentCrew, type AscentCabin } from "./ascentCrew";
import { MONITOR_N74_KEYS, SELECT_P34_KEYS } from "./procedures";

/** A cabin in lunar orbit in P20, with the radar on and Columbia far off. */
function cabin(tSec: number, dsky: Partial<DskyState> = {}, progLit = false): AscentCabin {
  const register = { sign: "+", digits: "00000" };
  return {
    missionTimeSec: tSec,
    dsky: {
      prog: "20",
      verb: "16",
      noun: "54",
      verbNounFlash: false,
      alarmCode: null,
      r1: register,
      r2: register,
      r3: register,
      lamps: { prog: progLit },
      ...dsky,
    } as DskyState,
    pad: null,
    uplinkBusy: false,
    engineRunning: false,
    captured: false,
    landed: false,
    radarOn: true,
    engineStop: false,
    tape: { rangeM: 80_000, rangeRateMps: -35 },
    needles: { up: 0, left: 0 },
    byEyeM: null,
    sight: null,
  };
}

const SELECT_P34: readonly DskyKey[] = [...SELECT_P34_KEYS, ...MONITOR_N74_KEYS];

describe("AscentCrew", () => {
  it("selects the scheduled rendezvous targeting program on cue", () => {
    const crew = new AscentCrew(() => {}, 0);
    crew.takeOver(0, { next: "TPI" });
    const keys: DskyKey[] = [];
    for (let t = 0; t < 15; t += 0.1) {
      const prog = keys.length >= SELECT_P34.length ? "34" : "20";
      for (const action of crew.step(cabin(t, { prog }))) {
        if (action.type === "DSKY_KEY") keys.push(action.key);
      }
    }
    expect(keys).toEqual(SELECT_P34);
    expect(crew.task).toBe("FIRST");
  });

  it("throws staging/engine-arm switches and presses PROCEED once at V99 for liftoff", () => {
    const crew = new AscentCrew(() => {}, 0);
    crew.takeOver(0, "COUNTDOWN");
    const keys: DskyKey[] = [];
    const switches: string[] = [];
    const r1 = { sign: "+" as const, digits: "00008" };
    const asking = { prog: "12", verb: "99", noun: "74", verbNounFlash: true, r1 };
    let flying = false;
    for (let t = 0; t < 20; t += 0.1) {
      const seen = { ...cabin(t, flying ? { prog: "12" } : asking), landed: !flying };
      for (const action of crew.step({ ...seen, engineRunning: flying })) {
        if (action.type === "DSKY_KEY") keys.push(action.key);
        if (action.type === "OPERATE_SWITCH") switches.push(action.switch);
      }
      if (keys.includes("PRO")) flying = true;
    }
    expect(switches).toEqual(["LM_ABORT_STAGE_SEP", "LM_ENGINE_ARM_ASCENT"]);
    expect(keys.filter((key) => key === "PRO")).toHaveLength(1);
    expect(keys.join(" ")).toMatch(/PRO VERB 1 6 NOUN 7 6 ENTR/);
  });

  it("waits for V99 flash before pressing PROCEED in P41", () => {
    const crew = new AscentCrew(() => {}, 0);
    crew.takeOver(0, { next: "MCC1" });
    const reg = (value: number) =>
      ({ sign: value < 0 ? "-" : "+", digits: String(Math.abs(value)).padStart(5, "0") }) as const;
    const pressedAt: number[] = [];
    let armedSec = 0;
    for (let t = 0; t < 150; t += 0.1) {
      const { task } = crew;
      if (task === "ARM") armedSec ||= t;
      const toGo = 190 - Math.round(t);
      const shown: Partial<DskyState> =
        task === "ARM" || task === "BURN"
          ? { prog: "41", noun: "74", r1: reg(t < armedSec + 12 ? -1 : toGo) }
          : task === "READ"
            ? { prog: "35", noun: "81", r1: reg(-1), r2: reg(0), r3: reg(-3) }
            : { prog: "35", noun: "74", r1: reg(toGo), verbNounFlash: true };
      for (const action of crew.step(cabin(t, shown))) {
        if (action.type === "DSKY_KEY" && action.key === "PRO") pressedAt.push(t);
      }
    }
    expect(armedSec).toBeGreaterThan(0);
    // Only the PROCEED that asked for the final answer (V99 never flashed in ARM)
    expect(pressedAt).toHaveLength(1);
    expect(pressedAt[0]).toBeLessThan(armedSec);
  });

  it("reports AUTO RESUMED OUT OF ALIGNMENT when MANUAL -> AUTO finds the wrong program", () => {
    const reports: { severity: string; title: string; detail: string }[] = [];
    const crew = new AscentCrew(
      (severity, title, detail) => reports.push({ severity, title, detail }),
      0
    );
    crew.takeOver(0, { next: "TPI" });
    // In alignment: P20 with radar on
    crew.resume(1);
    crew.step(cabin(1, { prog: "20" }));
    expect(reports).toEqual([]);

    // Out of alignment: user left LGC in P00
    crew.resume(2);
    crew.step(cabin(2, { prog: "00" }));
    expect(reports).toHaveLength(1);
    expect(reports[0]).toMatchObject({
      severity: "warn",
      title: "AUTO RESUMED OUT OF ALIGNMENT",
    });
    expect(reports[0].detail).toContain("P00");
    expect(reports[0].detail).toContain("P20");
  });
});
