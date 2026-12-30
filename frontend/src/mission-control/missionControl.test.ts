import { describe, expect, it } from "vitest";
import {
  CM_REENTRY_SPEC,
  DEG_TO_RAD,
  MOON_RADIUS,
  PDI_MIN_ALTITUDE_M,
  TRANQUILITY_TERRAIN_META,
  type AscentScenarioPreset,
  type GroundMessage,
  type CislunarScenarioPreset,
  type LgcLoadStatus,
  type ReentryScenarioPreset,
} from "../contracts";
import {
  computeRendezvousGeometryMci,
  getMoonStateEci,
  isOccultedByMoon,
  LUNAR_EQUATOR_FRAME,
  vecAdd,
  vecCross,
  vecDistance,
  vecDot,
  vecNorm,
  vecAddScaled,
  vecNormalize,
  vecScale,
} from "../physics";
import {
  ascentCheckpoint,
  cislunarCheckpoint,
  columbiaAt,
  FLIGHT_PLAN,
  MissionControl,
  returnCheckpoint,
} from "./index";
import * as publicInterface from "./index";
import { DESCENT_NOTICE_SEC, descentPad } from "./descentTargeting";
import { coastTo, lunarAltitudeM, relativeToMoon } from "./propagation";
import { DOI_ENGINE, massAfterSpsBurn, referenceMission } from "./referenceMission";
import {
  lunarOrbit,
  predictEntry,
  targetCircularization,
  targetDescentOrbit,
  targetEntryCorridor,
  targetLunarArrival,
  targetLunarOrbitInsertion,
  targetTransearthInjection,
  targetTranslunarInjection,
} from "./targeting";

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

  it.each([-0.2, -0.05, 0.05, 0.2])(
    "still reaches the lunar orbit wanted after a midcourse burn %s m/s off",
    (errorMps) => {
      // 0.1 m/s here moves the perilune about 12 km, above or below the orbit wanted
      const { cutoff } = referenceMission().mcc2;
      const [vx, vy, vz] = cutoff.velEciMps;
      const arriving = { ...cutoff, velEciMps: [vx + errorMps, vy, vz] as const };
      const loi1 = targetLunarOrbitInsertion(arriving, referenceMission().afterMcc2Kg)!;
      expect(loi1.onTarget).toBe(true);
      const orbit = lunarOrbit(loi1.cutoff);
      expect(Math.abs(orbit.periluneAltM - 111_000)).toBeLessThan(600);
      expect(Math.abs(orbit.apoluneAltM - 314_800)).toBeLessThan(1_100);
    }
  );

  it("brings a return that would miss the atmosphere back to the corridor", () => {
    const { cutoff } = referenceMission().tei;
    const paths = [-4, -2, 2, 4].map((mps) => ({
      ...cutoff,
      velEciMps: vecAddScaled(cutoff.velEciMps, vecNormalize(cutoff.velEciMps), mps),
    }));
    const missing = paths.filter((path) => !predictEntry(path));
    expect(missing.length).toBeGreaterThan(0);
    for (const path of missing) {
      const mcc5 = targetEntryCorridor(path, FLIGHT_PLAN.mcc5Sec, 12_500);
      expect(mcc5?.onTarget).toBe(true);
      expect(mcc5!.deltaVMps).toBeLessThan(40);
    }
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

describe("Mission Control", () => {
  const plan = referenceMission();

  it("keeps its solvers private", () => {
    expect(
      Object.keys(publicInterface).filter((k) => /^(target|predict|burn|solve)/.test(k))
    ).toEqual([]);
  });

  it("answers only through its transmitter, once per burn", () => {
    const sent: { message: GroundMessage; sentSec: number }[] = [];
    const ground = new MissionControl((message, sentSec) => sent.push({ message, sentSec }));
    const orbit = coastTo(plan.loi1.cutoff, plan.loi1.cutoff.tSec + 60);
    expect(ground.track("LUNAR_CAPTURE_ORBIT", orbit, 32_000)).toBeUndefined();
    ground.track("LUNAR_CAPTURE_ORBIT", orbit, 32_000);
    expect(sent).toHaveLength(1);
    expect(sent[0].sentSec).toBe(orbit.tSec);
    expect(sent[0].message).toMatchObject({ kind: "MANEUVER_PAD", burn: "LOI2", onTarget: true });
  });

  it("sends a midcourse PAD half an hour ahead, and never after the ignition time", () => {
    const sent: GroundMessage[] = [];
    const ground = new MissionControl((message) => sent.push(message));
    const at = (beforeSec: number) => coastTo(plan.tli.cutoff, FLIGHT_PLAN.mcc2Sec - beforeSec);
    ground.track("TRANSLUNAR_COAST", at(3_600), 46_000);
    ground.track("TRANSLUNAR_COAST", at(-10), 46_000);
    expect(sent).toHaveLength(0);
    ground.track("TRANSLUNAR_COAST", at(1_200), 46_000);
    expect(sent).toMatchObject([{ burn: "MCC2", tIgnSec: FLIGHT_PLAN.mcc2Sec }]);
  });

  it.each([
    ["MCC2", "TRANSLUNAR_COAST", 46_000, [0.03, 0.4]],
    ["MCC5", "TRANSEARTH_COAST", 13_500, [0, 0.8]],
  ] as const)(
    "tells the crew when %s is too small to be worth making, and only then",
    (burn, phase, massKg, [little, much]) => {
      const inbound = burn === "MCC5";
      const tIgnSec = inbound ? FLIGHT_PLAN.mcc5Sec : FLIGHT_PLAN.mcc2Sec;
      const start = coastTo(inbound ? plan.tei.cutoff : plan.tli.cutoff, tIgnSec - 1_200);
      // Put it on a good path by a burn made at once
      const correct = inbound ? targetEntryCorridor : targetLunarArrival;
      const good = correct(start, start.tSec, massKg)!.cutoff;
      const answerTo = (offMps: number) => {
        const sent: GroundMessage[] = [];
        const along = vecNormalize(good.velEciMps);
        const velEciMps = vecAddScaled(good.velEciMps, along, offMps);
        new MissionControl((m) => sent.push(m)).track(phase, { ...good, velEciMps }, massKg);
        expect(sent).toHaveLength(1);
        return sent[0];
      };
      expect(answerTo(0)).toMatchObject({ kind: "BURN_NOT_NEEDED", burn });
      expect(answerTo(little)).toMatchObject({ kind: "BURN_NOT_NEEDED", burn });
      const needed = answerTo(much);
      expect(needed).toMatchObject({ kind: "MANEUVER_PAD", burn, onTarget: true });
      expect(needed.kind === "MANEUVER_PAD" && needed.deltaVMps).toBeGreaterThan(little);
    }
  );

  it("sends Eagle its descent data once, and only in line of sight", () => {
    const sent: { message: GroundMessage; sentSec: number }[] = [];
    const ground = new MissionControl((message, sentSec) => sent.push({ message, sentSec }));
    const { cutoff, perilune } = plan.doi;
    for (let t = cutoff.tSec; t < perilune.tSec - 300; t += 60) {
      ground.track("DESCENT_ORBIT", coastTo(cutoff, t), 15_000);
    }
    expect(sent.map((s) => s.message.kind)).toEqual(["LGC_UPLINK", "DESCENT_PAD"]);
    const { sentSec } = sent[0];
    const at = coastTo(cutoff, sentSec);
    expect(isOccultedByMoon(at.posEciM, getMoonStateEci(sentSec).positionEciM)).toBe(false);
    expect(perilune.tSec - sentSec).toBeGreaterThan(600);
    const pad = sent[1].message;
    if (pad.kind !== "DESCENT_PAD") throw new Error("no PAD");
    expect(Math.abs(pad.tIgnSec - perilune.tSec)).toBeLessThan(60);
    expect(pad.selectP63Sec).toBeLessThan(pad.tIgnSec);
    expect(pad.altitudeM).toBeLessThan(16_000);
  });

  /** Follow Eagle from the time given to ignition, with its computer reporting as `lgc` says. */
  function followDescent(fromSec: number, untilSec: number, lgc: (tSec: number) => LgcLoadStatus) {
    const sent: { message: GroundMessage; sentSec: number }[] = [];
    const ground = new MissionControl((message, sentSec) => sent.push({ message, sentSec }));
    for (let t = fromSec; t < untilSec; t += 10) {
      ground.trackLgcLoad(lgc(t));
      ground.track("DESCENT_ORBIT", coastTo(plan.doi.cutoff, t), 15_000);
    }
    const uplinks = sent.filter((s) => s.message.kind === "LGC_UPLINK").map((s) => s.sentSec);
    const pads = sent.flatMap(({ message }) => (message.kind === "DESCENT_PAD" ? [message] : []));
    return { uplinks, pads };
  }

  it("sends Eagle's data again once telemetry shows that its computer can take them", () => {
    const start = plan.doi.perilune.tSec - 900;
    const missed = (t: number) => ({ loaded: t > start + 210, canTakeUplink: t >= start + 200 });
    const { uplinks, pads } = followDescent(start, start + 600, missed);
    expect(uplinks.map((t) => t - start)).toEqual([0, 200]);
    expect(pads).toHaveLength(1);
    // Too late for it to be of use
    const never = followDescent(start, start + 900, () => ({ loaded: false, canTakeUplink: true }));
    const last = never.uplinks.at(-1)!;
    expect(never.uplinks.length).toBeGreaterThan(5);
    expect(last).toBeLessThanOrEqual(never.pads[0].tIgnSec - DESCENT_NOTICE_SEC);
  });

  it("gives the next revolution's descent when there is no time for this one", () => {
    const { tSec } = plan.doi.perilune;
    const loaded = () => ({ loaded: true, canTakeUplink: true });
    const { uplinks, pads } = followDescent(tSec - 200, tSec + 6_600, loaded);
    // Told at once, and again with a state vector when it has been round the Moon
    expect(pads.map((pad) => pad.stateVectorLater)).toEqual([true, false]);
    expect(pads[0].tIgnSec - tSec).toBeGreaterThan(6_000);
    expect(Math.abs(pads[1].tIgnSec - pads[0].tIgnSec)).toBeLessThan(1);
    expect(uplinks).toHaveLength(1);
    expect(pads[1].tIgnSec - uplinks[0]).toBeGreaterThan(600);
    expect(pads[1].tIgnSec - uplinks[0]).toBeLessThan(2_000);
  });

  it("sends no descent PAD to an orbit that stays high", () => {
    const sent: GroundMessage[] = [];
    const ground = new MissionControl((message) => sent.push(message));
    const start = plan.loi2.cutoff;
    for (let t = 60; t < 7_200 && sent.length === 0; t += 60) {
      ground.track("DESCENT_ORBIT", coastTo(start, start.tSec + t), 15_000);
    }
    expect(sent).toHaveLength(1);
    const [message] = sent;
    if (message.kind !== "NO_DESCENT") throw new Error(`sent ${message.kind}`);
    expect(message.altitudeM).toBeGreaterThan(80_000);
  });

  it("sends no descent PAD to a start too high for the LGC or too low to fly", () => {
    // The same transfer orbit turned west: over the ignition point it is not yet at perilune
    const from = (lateSec: number, extraMps = 0) => {
      const start = coastTo(plan.loi2.cutoff, plan.doi.tIgnSec + lateSec);
      const v = relativeToMoon(start).velMciMps;
      const slowed = vecAddScaled(
        start.velEciMps,
        vecNormalize(v),
        -(plan.doi.deltaVMps + extraMps)
      );
      return descentPad({ ...start, velEciMps: slowed });
    };
    expect(from(50)).toMatchObject({ kind: "DESCENT_PAD" });
    const late = from(300);
    if (late.kind !== "NO_DESCENT") throw new Error(`sent ${late.kind}`);
    expect(late.altitudeM).toBeGreaterThan(16_384);
    expect(late.altitudeM).toBeLessThan(20_000);
    // Slowed too much, it is too low there, or meets the surface on the way
    expect(from(0, 3)).toMatchObject({ kind: "DESCENT_PAD" });
    const low = from(0, 3.5);
    if (low.kind !== "NO_DESCENT") throw new Error(`sent ${low.kind}`);
    expect(low.altitudeM).toBeGreaterThan(0);
    expect(low.altitudeM).toBeLessThan(PDI_MIN_ALTITUDE_M);
    const crash = from(300, 9);
    expect(crash.kind === "NO_DESCENT" && crash.altitudeM).toBeLessThan(0);
  });

  it("does not blame altitude when the orbit never comes to the landing site", () => {
    // Turned 60 degrees about the Moon's centre, the ground track stays far from the site.
    const s = plan.doi.cutoff;
    const { posMciM, velMciMps } = relativeToMoon(s);
    const up = vecNormalize(posMciM);
    const turned = vecAdd(
      vecScale(velMciMps, Math.cos(Math.PI / 3)),
      vecScale(vecCross(up, velMciMps), Math.sin(Math.PI / 3))
    );
    const velEciMps = vecAdd(s.velEciMps, vecAddScaled(turned, velMciMps, -1));
    const tilted = { ...s, velEciMps };
    expect(descentPad(tilted)).toEqual({ kind: "NO_DESCENT", altitudeM: null });
  });
});
