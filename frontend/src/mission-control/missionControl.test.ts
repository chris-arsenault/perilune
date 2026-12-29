import { describe, expect, it } from "vitest";
import {
  CM_REENTRY_SPEC,
  DEG_TO_RAD,
  MOON_RADIUS,
  TRANQUILITY_TERRAIN_META,
  type AscentScenarioPreset,
  type CislunarScenarioPreset,
  type ReentryScenarioPreset,
} from "../contracts";
import {
  computeRendezvousGeometryMci,
  LUNAR_EQUATOR_FRAME,
  vecAdd,
  vecCross,
  vecDistance,
  vecDot,
  vecNorm,
  vecNormalize,
  vecScale,
} from "../physics";
import {
  ascentCheckpoint,
  cislunarCheckpoint,
  coastTo,
  columbiaAt,
  DOI_ENGINE,
  FLIGHT_PLAN,
  lunarAltitudeM,
  lunarOrbit,
  massAfterSpsBurn,
  referenceMission,
  relativeToMoon,
  returnCheckpoint,
  targetCircularization,
  targetDescentOrbit,
  targetEntryCorridor,
  targetLunarArrival,
  targetLunarOrbitInsertion,
  targetTransearthInjection,
  targetTranslunarInjection,
} from "./index";

const MINUTE = 60;

describe("the planned mission", () => {
  const plan = referenceMission();

  it("puts every burn on target", () => {
    for (const burn of [plan.tli, plan.mcc2, plan.loi1, plan.loi2, plan.doi, plan.tei]) {
      expect(burn.onTarget).toBe(true);
      expect(vecNorm(burn.directionEci)).toBeCloseTo(1, 9);
    }
  });

  it("ignites close to the real flight's times", () => {
    const near = (actual: number, planned: number, minutes: number) =>
      expect(Math.abs(actual - planned)).toBeLessThan(minutes * MINUTE);
    near(plan.tli.tIgnSec, FLIGHT_PLAN.translunarInjectionSec, 5);
    near(plan.loi1.tIgnSec, FLIGHT_PLAN.lunarArrivalSec, 10);
    near(plan.loi2.tIgnSec, FLIGHT_PLAN.loi2Sec, 10);
    near(plan.doi.tIgnSec, FLIGHT_PLAN.descentOrbitInsertionSec, 10);
    near(plan.tei.tIgnSec, FLIGHT_PLAN.transEarthInjectionSec, 10);
  });

  it("needs about the velocity changes Apollo 11 needed", () => {
    expect(plan.tli.deltaVMps).toBeGreaterThan(3_100);
    expect(plan.tli.deltaVMps).toBeLessThan(3_250);
    expect(plan.loi1.deltaVMps).toBeGreaterThan(840);
    expect(plan.loi1.deltaVMps).toBeLessThan(930);
    expect(plan.doi.deltaVMps).toBeGreaterThan(18);
    expect(plan.doi.deltaVMps).toBeLessThan(26);
    expect(plan.tei.deltaVMps).toBeGreaterThan(950);
    expect(plan.tei.deltaVMps).toBeLessThan(1_060);
  });

  it("orbits the Moon backwards, over the landing site, down to a 15 km perilune", () => {
    const orbit = lunarOrbit(plan.loi2.cutoff);
    expect(orbit.periluneAltM).toBeGreaterThan(95_000);
    expect(orbit.apoluneAltM).toBeLessThan(130_000);
    expect(vecDot(orbit.normalMci, LUNAR_EQUATOR_FRAME.basisZ)).toBeLessThan(-0.99);
    expect(lunarAltitudeM(plan.doi.perilune)).toBeGreaterThan(14_500);
    expect(lunarAltitudeM(plan.doi.perilune)).toBeLessThan(16_000);
  });

  it("comes home to the entry corridor near the ship", () => {
    const { entry } = plan.tei;
    expect(entry.flightPathDeg).toBeCloseTo(CM_REENTRY_SPEC.targetEntryGammaDeg, 1);
    expect(Math.abs(entry.downrangeMissM)).toBeLessThan(50_000);
    expect(Math.abs(entry.crossrangeMissM)).toBeLessThan(50_000);
    expect(Math.abs(entry.entry.tSec - FLIGHT_PLAN.entryInterfaceSec)).toBeLessThan(15 * MINUTE);
  });
});

describe("targeting from an orbit nobody planned", () => {
  const { parkingOrbit, stackDryKg, csmDryKg } = referenceMission();
  const normal = vecNormalize(vecCross(parkingOrbit.posEciM, parkingOrbit.velEciMps));
  const cases: readonly (readonly [string, number, number, number, number])[] = [
    ["10 m/s fast", 10, 0, 0, 0],
    ["15 m/s out of plane", 0, 15, 0, 0],
    ["60 s late", 0, 0, 60, 0],
    ["high, fast, skewed and early", 3, 8, -40, 10_000],
  ];

  it.each(cases)("re-solves the whole mission when insertion is %s", (_, dv, cross, dt, dr) => {
    const r = vecNorm(parkingOrbit.posEciM);
    const v = vecNorm(parkingOrbit.velEciMps);
    const start = {
      tSec: parkingOrbit.tSec + dt,
      posEciM: vecScale(parkingOrbit.posEciM, 1 + dr / r),
      velEciMps: vecAdd(vecScale(parkingOrbit.velEciMps, 1 + dv / v), vecScale(normal, cross)),
    };
    const stackKg = stackDryKg + 18_100;
    const tli = targetTranslunarInjection(start, stackKg + 84_800, 6_600)!;
    const mcc2 = targetLunarArrival(tli.cutoff, FLIGHT_PLAN.mcc2Sec, stackKg)!;
    let massKg = massAfterSpsBurn(stackKg, mcc2.deltaVMps);
    const loi1 = targetLunarOrbitInsertion(mcc2.cutoff, massKg)!;
    massKg = massAfterSpsBurn(massKg, loi1.deltaVMps);
    const loi2 = targetCircularization(loi1.cutoff, massKg)!;
    const doi = targetDescentOrbit(loi2.cutoff, DOI_ENGINE, 15_103)!;
    const tei = targetTransearthInjection(coastTo(loi2.cutoff, 130 * 3_600), csmDryKg + 6_000)!;
    const mcc5 = targetEntryCorridor(tei.cutoff, FLIGHT_PLAN.mcc5Sec, csmDryKg + 1_600)!;
    for (const burn of [tli, mcc2, loi1, loi2, doi, tei, mcc5]) expect(burn.onTarget).toBe(true);
    // A different path means different burns: nothing is played back.
    expect(tli.deltaVMps).not.toBeCloseTo(referenceMission().tli.deltaVMps, 3);
  });
});

describe("checkpoints", () => {
  it("cuts every checkpoint from the same mission, in order", () => {
    const cislunar: CislunarScenarioPreset[] = [
      "TLI_FULL",
      "TLI_BURN",
      "TDE_DOCKING",
      "TRANSLUNAR_COAST",
      "LOI_BURN",
    ];
    const home: ReentryScenarioPreset[] = [
      "TEI_FULL",
      "TRANSEARTH_COAST",
      "SM_JETTISON",
      "ENTRY_INTERFACE",
      "CHUTES_SPLASHDOWN",
    ];
    const times = [
      ...cislunar.map((p) => cislunarCheckpoint(p).missionTimeSec),
      ...home.map((p) => returnCheckpoint(p).missionTimeSec),
    ];
    expect(times).toEqual([...times].sort((a, b) => a - b));
    expect(times.every(Number.isFinite)).toBe(true);
  });

  it("starts the rendezvous checkpoints beside the Columbia that is really there", () => {
    const presets: AscentScenarioPreset[] = ["CSI_BURN", "TPI_RENDEZVOUS", "LUNAR_DOCKING"];
    for (const preset of presets) {
      const c = ascentCheckpoint(preset);
      const real = columbiaAt(c.missionTimeSec);
      expect(vecDistance(c.csmPosMciM, real.posMciM)).toBeLessThan(1);
      const geometry = computeRendezvousGeometryMci(
        c.lmPosMciM,
        c.lmVelMciMps,
        c.csmPosMciM,
        c.csmVelMciMps
      );
      expect(geometry.csmRangeM).toBeLessThan(700_000);
    }
  });

  it("waits on the surface at the landing site for Columbia", () => {
    const c = ascentCheckpoint("ASCENT_FULL");
    const siteEastM = TRANQUILITY_TERRAIN_META.actualTranquilityBaseEnuM[0];
    expect(Math.abs(siteEastM)).toBeLessThan(20_000);
    expect(vecNorm(c.lmPosMciM)).toBeCloseTo(MOON_RADIUS, -4);
    expect(Math.abs(c.missionTimeSec - FLIGHT_PLAN.lunarLiftoffSec)).toBeLessThan(60 * MINUTE);
    const columbia = relativeToMoon(coastTo(referenceMission().loi2.cutoff, c.missionTimeSec));
    const lead = Math.acos(vecDot(vecNormalize(c.lmPosMciM), vecNormalize(columbia.posMciM)));
    expect(lead).toBeLessThan(40 * DEG_TO_RAD);
  });
});
