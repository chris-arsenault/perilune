import { describe, expect, it } from "vitest";
import type { DskyKey } from "../contracts";
import { ignitionTimeKeys, SELECT_P63_KEYS, type PadBook } from "../crew";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

const UPLINK = "LGC UPLINK — STATE VECTOR & LANDING SITE";
const NOT_TAKEN = "LGC DID NOT TAKE THE UPLINK";
const HANDOFF = "HANDOFF 2 — P63 AVERAGE-G";

function flight(preset: "LUNAR_ORBIT_DOI" | "ASCENT_FULL" = "LUNAR_ORBIT_DOI") {
  const sim = new UnifiedMissionSimulation(preset);
  const log: { id: string; title: string; detail: string }[] = [];
  const step = (sec: number) => {
    const snap = sim.step(sec);
    for (const e of snap.events) if (!log.some(({ id }) => id === e.id)) log.push(e);
    return snap;
  };
  /** Fly on until something with this title is logged. */
  const flyTo = (title: string) => {
    const before = log.length;
    let snap = step(0.1);
    const endSec = snap.vehicle.missionTimeSec + 5_000;
    while (!log.slice(before).some((e) => e.title === title)) {
      if (snap.vehicle.missionTimeSec > endSec) throw new Error(`${title} was never logged`);
      snap = step(snap.timeScale > 16 ? snap.timeScale * 0.05 : 0.2);
    }
  };
  const press = (keys: readonly DskyKey[]) => {
    for (const key of keys) {
      sim.handleCommand({ type: "DSKY_KEY", key });
      step(0.2);
    }
  };
  const all = (title: string) => log.filter((e) => e.title === title);
  const pads = (sim as unknown as { crewPads: PadBook }).crewPads;
  return { sim, step, flyTo, press, all, pads };
}

describe("Eagle's uplink when somebody is at the DSKY", () => {
  it("is refused, logged as refused, and sent again when the crew frees the computer", () => {
    const { flyTo, press, all } = flight();
    flyTo(UPLINK);
    press(["VERB"]);
    flyTo(HANDOFF);
    expect(all(NOT_TAKEN)).toHaveLength(1);
    expect(all(UPLINK)).toHaveLength(2);
  }, 120_000);

  it.each([32, 128])(
    "is sent again with warp held at %ix",
    (timeScale) => {
      const { sim, step, flyTo, press, all, pads } = flight();
      flyTo(UPLINK);
      press(["VERB"]);
      sim.handleCommand({ type: "SET_TIME_SCALE", timeScale });
      let snap = step(0.1);
      while (snap.vehicle.missionTimeSec < pads.descent!.tIgnSec - 300) snap = step(timeScale / 60);
      expect(all(NOT_TAKEN)).toHaveLength(1);
      expect(all(UPLINK)).toHaveLength(2);
    },
    120_000
  );

  it("waits for P00 when the time was keyed first, and says why P63 does not start", () => {
    const { sim, step, flyTo, press, all, pads } = flight();
    flyTo(UPLINK);
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    sim.handleCommand({ type: "SET_CONTROL_MODE", mode: "PGNS_AUTO" });
    press(ignitionTimeKeys(pads.descent!.tIgnSec));
    flyTo(NOT_TAKEN);
    for (let i = 0; i < 300; i++) step(0.2);
    expect(all(UPLINK)).toHaveLength(1);
    press(SELECT_P63_KEYS);
    flyTo("P63 DID NOT START");
    expect(all("P63 DID NOT START")[0].detail).toMatch(/no state vector/);
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });
    flyTo(HANDOFF);
    expect(all(UPLINK)).toHaveLength(2);
  }, 120_000);

  it("says that P63 needs its ignition time again after the LGC has refused it", () => {
    const { sim, step, flyTo, press, all, pads } = flight();
    flyTo(UPLINK);
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    sim.handleCommand({ type: "SET_CONTROL_MODE", mode: "PGNS_AUTO" });
    for (let i = 0; i < 100; i++) step(0.2);
    press(ignitionTimeKeys(pads.descent!.tIgnSec - 500));
    press(SELECT_P63_KEYS);
    flyTo("P63 ENDED BEFORE IGNITION");
    expect(all("P63 DID NOT START")).toEqual([]);
    press(SELECT_P63_KEYS);
    flyTo("P63 DID NOT START");
    expect(all("P63 DID NOT START")[0].detail).toMatch(/no ignition time/);
  }, 120_000);
});

describe("Columbia's state vector when somebody is at the DSKY", () => {
  const COLUMBIA = "LGC UPLINK — COLUMBIA'S STATE VECTOR";
  const CONFIRMED = "LGC UPLINK CONFIRMED";
  const LIFTOFF = "ASCENT ENGINE IGNITION";

  /** Stop within 0.1 s of the first word, whatever the warp. */
  const arrive = ({ sim, step, all }: ReturnType<typeof flight>) => {
    while (all(COLUMBIA).length === 0) step(0.1 / sim.getSnapshot().timeScale);
  };

  it("is refused, logged as refused, and sent again when the crew frees the computer", () => {
    const flown = flight("ASCENT_FULL");
    const { flyTo, press, all } = flown;
    arrive(flown);
    press(["VERB"]);
    flyTo(NOT_TAKEN);
    expect(all(CONFIRMED)).toEqual([]);
    flyTo(LIFTOFF);
    expect(all(NOT_TAKEN)).toHaveLength(1);
    expect(all(COLUMBIA)).toHaveLength(2);
    expect(all(CONFIRMED)).toHaveLength(1);
  }, 120_000);

  it("waits for the computer in MANUAL, and comes when the crew is back in AUTO", () => {
    const flown = flight("ASCENT_FULL");
    const { sim, step, flyTo, press, all } = flown;
    arrive(flown);
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    press(["VERB"]);
    flyTo(NOT_TAKEN);
    for (let i = 0; i < 300; i++) step(0.2);
    expect(all(COLUMBIA)).toHaveLength(1);
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });
    flyTo(LIFTOFF);
    expect(all(NOT_TAKEN)).toHaveLength(1);
    expect(all(COLUMBIA)).toHaveLength(2);
  }, 120_000);

  it("is given up, and said to be, when nobody frees the computer in time", () => {
    const flown = flight("ASCENT_FULL");
    const { sim, step, flyTo, press, all } = flown;
    arrive(flown);
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    press(["VERB"]);
    flyTo("NO TIME LEFT TO LOAD THE LGC");
    for (let i = 0; i < 100; i++) step(0.2);
    expect(all(COLUMBIA)).toHaveLength(1);
    expect(all(CONFIRMED)).toEqual([]);
  }, 120_000);
});
