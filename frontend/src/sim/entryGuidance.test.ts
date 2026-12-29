import { describe, expect, it } from "vitest";
import type { Vec3 } from "../contracts";
import { returnCheckpoint } from "../mission-control";
import { recoveryEnuToEci, vecAdd, vecNormalize, vecScale } from "../physics";
import { entryAt, flyEntry, type EntryState } from "./entryFlight.test-helper";

const PLANNED_RANGE_M = 2_778_000;
/** By now a guided capsule hangs on its parachutes near the ship; an unguided one is far away. */
const UNGUIDED_SEC = 600;
const planned = entryAt(-6.48, PLANNED_RANGE_M);

function checkpointEntry(): EntryState {
  const { positionM, velocityMps, missionTimeSec } = returnCheckpoint("ENTRY_INTERFACE");
  const s = recoveryEnuToEci(positionM, velocityMps, [1, 0, 0, 0], missionTimeSec);
  return { posEciM: s.positionEciM, velEciMps: s.velocityEciMps };
}

const AS_PLANNED = { density: 1, lift: 1, drag: 1 };

describe("the CMC flies the entry from its own navigation", () => {
  it("reaches the ship from the planned entry", () => {
    const flight = flyEntry(checkpointEntry());
    expect(flight.missM).toBeLessThan(5_000);
    expect(flight.programs).toEqual([63, 64, 65, 67]);
    expect(flight.alarm).toBe(0);
    expect(flight.peakG).toBeLessThan(7.5);
    expect(flight.splashSpeedMps).toBeLessThan(10);
    expect(flight.propellantKg).toBeLessThan(60);
  }, 180_000);

  it.each([
    ["shallow", -5.5, PLANNED_RANGE_M, 0, 6],
    ["steep", -6.8, PLANNED_RANGE_M, 0, 8.5],
    ["35 km to one side", -6.48, PLANNED_RANGE_M, 35_000, 7],
    ["400 km nearer", -6.48, 2_378_000, 0, 7],
    ["220 km farther", -6.48, 3_000_000, 0, 8.5],
  ])(
    "reaches the ship when the entry is %s",
    (_, gamma, rangeM, sideM, maxG) => {
      const flight = flyEntry(entryAt(gamma, rangeM, sideM), { dtSec: 0.05 });
      expect(flight.missM).toBeLessThan(5_000);
      expect(flight.peakG).toBeLessThan(maxG);
      expect(flight.highestAfterDiveM).toBeLessThan(100_000);
      expect(flight.reversals).toBeGreaterThan(0);
    },
    180_000
  );

  it.each([
    ["thin air", { density: 0.8, lift: 1, drag: 1 }],
    ["thick air", { density: 1.2, lift: 1, drag: 1 }],
    ["little lift", { density: 1, lift: 0.8, drag: 1 }],
    ["more drag and less lift", { density: 1, lift: 0.9, drag: 1.1 }],
  ])(
    "reaches the ship in %s",
    (_, dispersion) => {
      const flight = flyEntry(planned, { dtSec: 0.05, dispersion });
      expect(flight.missM).toBeLessThan(5_000);
      expect(flight.peakG).toBeLessThan(9);
    },
    180_000
  );

  it.each([
    ["-7.5 degrees", -7.5, 2_778_000, AS_PLANNED],
    [
      "-6.9 degrees with thick air and little lift",
      -6.9,
      2_778_000,
      { ...AS_PLANNED, density: 1.2, lift: 0.8 },
    ],
    ["3,500 km out", -6.48, 3_500_000, AS_PLANNED],
  ])(
    "lifts up early enough to keep the load survivable from %s",
    (_, angleDeg, rangeM, dispersion) => {
      const flight = flyEntry(entryAt(angleDeg, rangeM), { dtSec: 0.05, dispersion });
      expect(flight.splashedDown).toBe(true);
      expect(flight.peakG).toBeLessThan(12);
    },
    180_000
  );

  it("overshoots from a -7.2 degree entry, which bounces high and may not dive past 8 g", () => {
    const flight = flyEntry(entryAt(-7.2, PLANNED_RANGE_M), { dtSec: 0.05 });
    expect(flight.splashedDown).toBe(true);
    expect(flight.peakG).toBeLessThan(11);
    expect(flight.splashEnuM[0]).toBeGreaterThan(20_000);
  }, 180_000);

  it("lands in the same place whatever the time step", () => {
    const misses = [0.0125, 0.05].map((dtSec) => flyEntry(planned, { dtSec }).missM);
    expect(Math.max(...misses)).toBeLessThan(5_000);
    expect(Math.max(...misses) - Math.min(...misses)).toBeLessThan(2_000);
  }, 180_000);

  it("goes to the landing point it was sent, right or wrong", () => {
    const flight = flyEntry(planned, {
      dtSec: 0.05,
      uplink: (state) => ({
        ...state,
        // 40 km north
        landingPointUnit: vecNormalize(
          vecAdd(state.landingPointUnit, vecScale(state.poleUnit, 40_000 / 6_371_000 / 0.97))
        ) as Vec3,
      }),
    });
    expect(flight.splashEnuM[1]).toBeGreaterThan(33_000);
    expect(flight.splashEnuM[1]).toBeLessThan(47_000);
  }, 180_000);

  it("raises an alarm and does not steer without a state vector", () => {
    const flight = flyEntry(planned, { dtSec: 0.05, maxSec: UNGUIDED_SEC, uplink: () => null });
    expect(flight.alarm).toBe(0o1703);
    expect(flight.programs).toEqual([63]);
    expect(flight.reversals).toBe(0);
    expect(flight.missM).toBeGreaterThan(100_000);
  }, 180_000);

  it("refuses a state vector with a spoilt character", () => {
    const flight = flyEntry(planned, {
      dtSec: 0.05,
      maxSec: UNGUIDED_SEC,
      characters: (words) => words.map((word, i) => (i === 40 ? word ^ 1 : word)),
    });
    expect(flight.alarm).toBe(0o1703);
    expect(flight.programs).toEqual([63]);
  }, 180_000);

  it("cannot steer once its jet commands are cut off", () => {
    const flight = flyEntry(planned, { dtSec: 0.05, maxSec: UNGUIDED_SEC, jetsBlocked: true });
    expect(flight.jetTicks).toBe(0);
    expect(flight.reversals).toBe(0);
    expect(flight.missM).toBeGreaterThan(100_000);
  }, 180_000);
});
