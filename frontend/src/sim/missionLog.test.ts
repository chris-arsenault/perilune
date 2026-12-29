import { expect, it } from "vitest";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";
import { MissionLog } from "./missionLog";

it("logs the landing radar once when it settles on lock and once when it loses it", () => {
  const { vehicle, phase } = new UnifiedMissionSimulation("PDI_FULL").getSnapshot();
  const log = new MissionLog();
  const program = { progId: 63, phase, alarmCode: null, restartCount: 0 };
  const at = (tSec: number, dataGood: boolean) => {
    const missionTimeSec = vehicle.missionTimeSec + tSec;
    return { ...vehicle, missionTimeSec, radar: { ...vehicle.radar, dataGood } };
  };
  log.reset(at(0, false), phase);
  const titles = () => log.getEvents().map((e) => e.title);

  for (let t = 0; t < 20; t += 0.1) log.observe(program, at(t, Math.round(t * 10) % 3 === 0));
  expect(titles()).toEqual([]);
  for (let t = 20; t < 40; t += 0.1) log.observe(program, at(t, true));
  expect(titles()).toEqual(["Landing Radar Lock"]);
  for (let t = 40; t < 60; t += 0.1) log.observe(program, at(t, false));
  expect(titles().sort()).toEqual(["Landing Radar Lock", "Landing Radar Lock Lost"]);
});
