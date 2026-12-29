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
    uplinkActive: false,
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

describe("the ascent crew's typing", () => {
  it("keys a procedure again from the start after an alarm cut it short", () => {
    const crew = new AscentCrew(() => {}, 0);
    crew.takeOver(0, { next: "TPI" });
    const keys: DskyKey[] = [];
    for (let t = 0; t < 25; t += 0.1) {
      const lit = keys.length >= 5 && !keys.includes("KEY_REL");
      for (const action of crew.step(cabin(t, {}, lit))) {
        if (action.type === "DSKY_KEY") keys.push(action.key);
      }
      if (crew.task === "FIRST" && keys.length > 40) break;
    }
    const released = keys.indexOf("KEY_REL");
    expect(released).toBeGreaterThan(4);
    expect(keys.slice(released + 1, released + 1 + SELECT_P34.length)).toEqual(SELECT_P34);
  });

  it("presses PROCEED no second time for a procedure that began with it", () => {
    const crew = new AscentCrew(() => {}, 0);
    crew.takeOver(0, "COUNTDOWN");
    const keys: DskyKey[] = [];
    const r1 = { sign: "+" as const, digits: "00008" };
    const asking = { prog: "12", verb: "99", noun: "74", verbNounFlash: true, r1 };
    let flying = false;
    for (let t = 0; t < 30; t += 0.1) {
      const seen = { ...cabin(t, flying ? { prog: "12" } : asking), landed: !flying };
      for (const action of crew.step({ ...seen, engineRunning: flying })) {
        if (action.type === "DSKY_KEY") keys.push(action.key);
      }
      if (!flying && keys.includes("PRO")) {
        flying = true;
        crew.resume(t);
      }
    }
    expect(keys.filter((key) => key === "PRO")).toHaveLength(1);
    expect(keys.join(" ")).toMatch(/PRO VERB 1 6 NOUN 7 6 ENTR/);
  });
});
