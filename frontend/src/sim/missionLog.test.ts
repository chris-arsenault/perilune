import { describe, expect, it } from "vitest";
import type { VehicleState6Dof } from "../contracts";
import { MissionLog } from "./missionLog";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

describe("the descent log", () => {
  it("logs a landing radar that drops in and out as one lock", () => {
    const { vehicle } = new UnifiedMissionSimulation("PDI_FULL").getSnapshot();
    const program = {
      phase: "P63_BRAKING",
      progId: 63,
      alarmCode: null,
      restartCount: 0,
    } as const;
    const log = new MissionLog();
    const at = (sec: number, dataGood: boolean): VehicleState6Dof => ({
      ...vehicle,
      missionTimeSec: vehicle.missionTimeSec + sec,
      radar: { ...vehicle.radar, dataGood },
    });
    log.reset(at(0, false), "P63_BRAKING");
    for (let i = 1; i < 100; i++) log.observe(program, at(i / 10, i % 2 === 0));
    const locks = () => log.getEvents().filter((e) => e.title === "Landing Radar Lock").length;
    expect(locks()).toBe(1);
    log.observe(program, at(40, false));
    log.observe(program, at(41, true));
    expect(locks()).toBe(2);
  });

  it("goes on reaching the mission log once it is full", () => {
    const sim = new UnifiedMissionSimulation("ALARM_1202");
    const { descentLog } = sim as unknown as { descentLog: MissionLog };
    for (let i = 0; i < 100; i++) descentLog.add("PHASE", "info", `Old ${i}`, "");
    let snap = sim.getSnapshot();
    for (let i = 0; i < 80 && !snap.events.some((e) => /ALARM 1202/.test(e.title)); i++) {
      snap = sim.step(0.5);
    }
    expect(snap.events.map((e) => e.title)).toContain("PROGRAM ALARM 1202");
  }, 30_000);
});
