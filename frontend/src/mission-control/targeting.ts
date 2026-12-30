/**
 * Mission Control's maneuver targeting.
 *
 * Each function starts from a tracked state and returns the burn that reaches a fixed place: a
 * perilune over the far side, the orbit that passes over Tranquility Base, or the recovery ship.
 * A burn is described the way it was read up to the crew: an ignition time, a velocity change and
 * one inertial direction held throughout.
 */

import {
  CM_REENTRY_SPEC,
  CSM_SPEC,
  DEG_TO_RAD,
  EARTH_OMEGA,
  EARTH_RADIUS,
  MOON_MU,
  MOON_RADIUS,
  PACIFIC_RECOVERY_FRAME,
  SIVB_TLI_SPEC,
  type Vec3,
} from "../contracts";
import {
  getMoonStateEci,
  getTranquilityBasisMci,
  GREENWICH_SIDEREAL_ANGLE_AT_LIFTOFF_RAD,
  LUNAR_EQUATOR_FRAME,
  vecAddScaled,
  vecCross,
  vecDot,
  vecNorm,
  vecNormalize,
  vecScale,
  vecSub,
} from "../physics";
import { FLIGHT_PLAN } from "./flightPlan";
import { solveNewton, type NewtonResult } from "./newton";
import {
  burn,
  burnDurationSec,
  coastTo,
  coastToEntryInterface,
  coastToPerigee,
  coastToPerilune,
  relativeToMoon,
  type BurnEngine,
  type TrajectoryState,
} from "./propagation";

/** One burn: when, how much, and which way. */
export interface Maneuver {
  readonly tIgnSec: number;
  readonly deltaVMps: number;
  /** Unit thrust direction in `EARTH_INERTIAL`. */
  readonly directionEci: Vec3;
  readonly burnSec: number;
}

/** A maneuver with the state predicted at engine cutoff. */
export interface TargetedManeuver extends Maneuver {
  readonly cutoff: TrajectoryState;
  /** False when no burn within reach meets the targets; the maneuver is then the best found. */
  readonly onTarget: boolean;
}

export const J2_ENGINE: BurnEngine = {
  thrustN: SIVB_TLI_SPEC.thrustVacN,
  ispSec: SIVB_TLI_SPEC.ispVacSec,
};
export const SPS_ENGINE: BurnEngine = {
  thrustN: CSM_SPEC.spsThrustVacN,
  ispSec: CSM_SPEC.spsIspVacSec,
};

/** Perilune of the arrival hyperbola and radius of the parking orbit (m from the Moon's centre). */
const ARRIVAL_PERILUNE_RADIUS_M = MOON_RADIUS + 111_000;
/** Apolune altitude after LOI-1, 170 nautical miles (m). */
const LOI1_APOLUNE_ALT_M = 314_800;
const DESCENT_PERILUNE_ALT_M = 15_240;
/** Ground distance from powered descent initiation to the landing site (m). */
const DESCENT_RANGE_M = 480_000;
/**
 * Ground distance from the entry interface to splashdown (m): 1,500 nautical miles, the range
 * flown after the landing point was moved downrange of bad weather to 13.3 N, 169.15 W.
 */
const ENTRY_RANGE_M = 2_778_000;

const EARTH_SPIN: Vec3 = [0, 0, EARTH_OMEGA];

/** Unit vector from the Moon's centre to Tranquility Base, on inertial axes. */
function landingSiteDirection(tSec: number): Vec3 {
  return getTranquilityBasisMci(tSec).upMci;
}

/**
 * Unit angular momentum of the retrograde orbit through `alongMci` that passes over the landing
 * site at the planned landing time.
 */
function landingOrbitNormal(alongMci: Vec3): Vec3 {
  const n = vecNormalize(vecCross(landingSiteDirection(FLIGHT_PLAN.landingSec), alongMci));
  return vecDot(n, LUNAR_EQUATOR_FRAME.basisZ) > 0 ? vecScale(n, -1) : n;
}

/** Miss of an arrival hyperbola from its aim point, in the plane across the approach path (m). */
function arrivalMiss(perilune: TrajectoryState): {
  readonly along: number;
  readonly across: number;
} {
  const { posMciM: r, velMciMps: v } = relativeToMoon(perilune);
  const rMag = vecNorm(r);
  const vInfSq = Math.max(1, vecDot(v, v) - (2 * MOON_MU) / rMag);
  const ecc = 1 + (rMag * vInfSq) / MOON_MU;
  const p = vecNormalize(r);
  const q = vecNormalize(v);
  const approach = vecNormalize(vecAddScaled(p, q, Math.sqrt(ecc * ecc - 1)));
  const vInf = Math.sqrt(vInfSq);
  const b = vecScale(vecCross(approach, vecCross(r, v)), 1 / vInf);
  const normal = landingOrbitNormal(approach);
  const aim =
    ARRIVAL_PERILUNE_RADIUS_M * Math.sqrt(1 + (2 * MOON_MU) / (ARRIVAL_PERILUNE_RADIUS_M * vInfSq));
  return { along: vecDot(b, vecCross(approach, normal)) - aim, across: vecDot(b, normal) };
}

/** Local axes at a state about a body: along the horizontal velocity, orbit normal, and up. */
function localAxes(pos: Vec3, vel: Vec3): readonly [Vec3, Vec3, Vec3] {
  const up = vecNormalize(pos);
  const normal = vecNormalize(vecCross(pos, vel));
  return [vecCross(normal, up), normal, up];
}

function combine(axes: readonly [Vec3, Vec3, Vec3], c: readonly number[]): Vec3 {
  return vecAddScaled(vecAddScaled(vecScale(axes[0], c[0]), axes[1], c[1]), axes[2], c[2]);
}

function describe(
  start: TrajectoryState,
  engine: BurnEngine,
  massKg: number,
  dv: Vec3,
  result: NewtonResult
): TargetedManeuver {
  const deltaVMps = vecNorm(dv);
  const directionEci = vecNormalize(dv);
  return {
    tIgnSec: start.tSec,
    deltaVMps,
    directionEci,
    burnSec: burnDurationSec(engine, massKg, deltaVMps),
    cutoff: burn(start, engine, massKg, deltaVMps, directionEci),
    onTarget: result.converged,
  };
}

const burnVector = (s: TrajectoryState, engine: BurnEngine, massKg: number, dv: Vec3) =>
  burn(s, engine, massKg, vecNorm(dv), vecNormalize(dv));

const prograde = (s: TrajectoryState): Vec3 => vecNormalize(s.velEciMps);

/**
 * Translunar injection: ignition time and velocity to be gained for a burn that follows the
 * velocity vector out of the parking orbit and arrives behind the Moon on schedule.
 */
export function targetTranslunarInjection(
  parkingOrbit: TrajectoryState,
  massKg: number,
  earliestSec: number
): (TargetedManeuver & { readonly perilune: TrajectoryState; readonly acrossM: number }) | null {
  // Leave from the side of the Earth opposite where the Moon will be.
  const arrival = FLIGHT_PLAN.lunarArrivalSec;
  const antipode = vecScale(getMoonStateEci(arrival).positionEciM, -1);
  let state = coastTo(parkingOrbit, earliestSec);
  const [fwd, , up] = localAxes(state.posEciM, state.velEciMps);
  const rate =
    vecNorm(vecCross(state.posEciM, state.velEciMps)) / vecDot(state.posEciM, state.posEciM);
  const lead = 14 * DEG_TO_RAD;
  const ahead = Math.atan2(vecDot(antipode, fwd), vecDot(antipode, up)) - lead;
  const wait = (((ahead % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI)) / rate;
  state = coastTo(state, earliestSec + wait);

  const fly = (x: readonly number[]): TrajectoryState | null => {
    const cutoff = burn(coastTo(parkingOrbit, x[0]), J2_ENGINE, massKg, x[1], prograde);
    return coastToPerilune(cutoff, 130 * 3600);
  };
  const result = solveNewton({
    start: [state.tSec, 3_160],
    scale: [60, 10],
    residuals: (x) => {
      const p = fly(x);
      return p && [arrivalMiss(p).along / 50_000, (p.tSec - arrival) / 120];
    },
  });
  if (!result) return null;
  const [tIgnSec, deltaVMps] = result.x;
  const ignition = coastTo(parkingOrbit, tIgnSec);
  const perilune = fly(result.x);
  if (!perilune) return null;
  return {
    tIgnSec,
    deltaVMps,
    directionEci: prograde(ignition),
    burnSec: burnDurationSec(J2_ENGINE, massKg, deltaVMps),
    cutoff: burn(ignition, J2_ENGINE, massKg, deltaVMps, prograde),
    onTarget: result.converged,
    perilune,
    acrossM: arrivalMiss(perilune).across,
  };
}

/** Midcourse correction to a far-side perilune whose orbit will pass over the landing site. */
export function targetLunarArrival(
  tracked: TrajectoryState,
  tIgnSec: number,
  massKg: number
): (TargetedManeuver & { readonly perilune: TrajectoryState }) | null {
  const start = coastTo(tracked, tIgnSec);
  const fly = (dv: readonly number[]) =>
    coastToPerilune(burnVector(start, SPS_ENGINE, massKg, dv as unknown as Vec3), 130 * 3600);
  const result = solveNewton({
    start: [0.01, 0, 0],
    scale: [1, 1, 1],
    residuals: (x) => {
      const p = fly(x);
      if (!p) return null;
      const miss = arrivalMiss(p);
      return [miss.along / 500, miss.across / 500];
    },
  });
  if (!result) return null;
  const perilune = fly(result.x);
  if (!perilune) return null;
  return { ...describe(start, SPS_ENGINE, massKg, result.x as unknown as Vec3, result), perilune };
}

/** Radii of the lowest and highest points of a lunar orbit (m), and its unit normal. */
export function lunarOrbit(s: TrajectoryState): {
  readonly periluneAltM: number;
  readonly apoluneAltM: number;
  readonly periodSec: number;
  readonly normalMci: Vec3;
} {
  const { posMciM: r, velMciMps: v } = relativeToMoon(s);
  const h = vecCross(r, v);
  const a = 1 / (2 / vecNorm(r) - vecDot(v, v) / MOON_MU);
  const ecc = Math.sqrt(Math.max(0, 1 - vecDot(h, h) / (MOON_MU * a)));
  return {
    periluneAltM: a * (1 - ecc) - MOON_RADIUS,
    apoluneAltM: a > 0 ? a * (1 + ecc) - MOON_RADIUS : Number.POSITIVE_INFINITY,
    periodSec: a > 0 ? 2 * Math.PI * Math.sqrt(a ** 3 / MOON_MU) : Number.POSITIVE_INFINITY,
    normalMci: vecNormalize(h),
  };
}

/** Distance by which an orbit misses passing over the landing site at the planned landing (m). */
function siteCrossrangeM(s: TrajectoryState): number {
  const atLanding = coastTo(s, FLIGHT_PLAN.landingSec);
  return (
    MOON_RADIUS *
    vecDot(lunarOrbit(atLanding).normalMci, landingSiteDirection(FLIGHT_PLAN.landingSec))
  );
}

/** Coast away from perilune until `radiusM` from the Moon's centre; at once if already there. */
function coastToRadius(perilune: TrajectoryState, radiusM: number): TrajectoryState {
  const radiusAt = (s: TrajectoryState) => vecNorm(relativeToMoon(s).posMciM);
  if (radiusAt(perilune) >= radiusM) return perilune;
  let lo = 0;
  let hi = 900;
  while (hi - lo > 0.5) {
    const mid = 0.5 * (lo + hi);
    if (radiusAt(coastTo(perilune, perilune.tSec + mid)) < radiusM) lo = mid;
    else hi = mid;
  }
  return coastTo(perilune, perilune.tSec + hi);
}

/** First lunar orbit insertion: capture into a 111 x 315 km orbit over the landing site. */
export function targetLunarOrbitInsertion(
  tracked: TrajectoryState,
  massKg: number
): TargetedManeuver | null {
  const perilune = coastToPerilune(tracked, 130 * 3600);
  if (!perilune) return null;
  // Arriving low, the approach only touches the wanted orbit once it has climbed back to the
  // orbit's lowest point. A search that starts at perilune cannot see that far.
  const meeting = coastToRadius(perilune, ARRIVAL_PERILUNE_RADIUS_M);
  const { posMciM, velMciMps } = relativeToMoon(meeting);
  const axes = localAxes(posMciM, velMciMps);
  const rMeet = vecNorm(posMciM);
  const aGoal = 0.5 * (rMeet + MOON_RADIUS + LOI1_APOLUNE_ALT_M);
  const dv0 = vecDot(velMciMps, axes[0]) - Math.sqrt(MOON_MU * (2 / rMeet - 1 / aGoal));
  const climb = vecDot(velMciMps, axes[2]);
  const half = 0.5 * burnDurationSec(SPS_ENGINE, massKg, Math.hypot(dv0, climb));
  const result = solveNewton({
    start: [meeting.tSec - half, -dv0, 0, -climb],
    scale: [10, 20, 20, 20],
    residuals: (x) => {
      const end = burnVector(coastTo(tracked, x[0]), SPS_ENGINE, massKg, combine(axes, x.slice(1)));
      const orbit = lunarOrbit(end);
      if (!Number.isFinite(orbit.apoluneAltM)) return null;
      return [
        (orbit.periluneAltM - (ARRIVAL_PERILUNE_RADIUS_M - MOON_RADIUS)) / 500,
        (orbit.apoluneAltM - LOI1_APOLUNE_ALT_M) / 1_000,
        siteCrossrangeM(end) / 1_000,
      ];
    },
  });
  if (!result) return null;
  const dv = combine(axes, result.x.slice(1));
  return describe(coastTo(tracked, result.x[0]), SPS_ENGINE, massKg, dv, result);
}

/** Second lunar orbit insertion: circularize at the perilune nearest the flight-plan time. */
export function targetCircularization(
  tracked: TrajectoryState,
  massKg: number
): TargetedManeuver | null {
  let perilune = coastToPerilune(tracked, 3 * 3600);
  const period = lunarOrbit(tracked).periodSec;
  while (perilune && perilune.tSec < FLIGHT_PLAN.loi2Sec - 0.5 * period) {
    perilune = coastToPerilune(coastTo(perilune, perilune.tSec + 60), 3 * 3600);
  }
  if (!perilune) return null;
  const { posMciM, velMciMps } = relativeToMoon(perilune);
  const axes = localAxes(posMciM, velMciMps);
  const dv0 = vecNorm(velMciMps) - Math.sqrt(MOON_MU / vecNorm(posMciM));
  const start = coastTo(tracked, perilune.tSec - 0.5 * burnDurationSec(SPS_ENGINE, massKg, dv0));
  const result = solveNewton({
    start: [-dv0, 0, 0],
    scale: [5, 5, 5],
    residuals: (x) => {
      const end = burnVector(start, SPS_ENGINE, massKg, combine(axes, x));
      const { posMciM: r, velMciMps: v } = relativeToMoon(end);
      const radial = vecDot(vecNormalize(r), v);
      const speedError = vecNorm(v) - Math.sqrt(MOON_MU / vecNorm(r));
      return [radial / 0.1, speedError / 0.1, siteCrossrangeM(end) / 200];
    },
  });
  return result && describe(start, SPS_ENGINE, massKg, combine(axes, result.x), result);
}

/** Descent orbit insertion: a 15 km perilune at powered-descent range from the landing site. */
export function targetDescentOrbit(
  tracked: TrajectoryState,
  engine: BurnEngine,
  massKg: number
): (TargetedManeuver & { readonly perilune: TrajectoryState }) | null {
  // How far past the site's meridian line the vehicle is, around its orbit.
  const angleToSite = (s: TrajectoryState): number => {
    const { posMciM, velMciMps } = relativeToMoon(s);
    const [fwd, , up] = localAxes(posMciM, velMciMps);
    const site = landingSiteDirection(s.tSec);
    return Math.atan2(vecDot(site, fwd), vecDot(site, up));
  };
  const range = DESCENT_RANGE_M / MOON_RADIUS;
  const near = coastTo(tracked, Math.max(tracked.tSec + 60, FLIGHT_PLAN.descentOrbitInsertionSec));
  // Ignition is half a revolution before powered descent.
  const excess = angleToSite(near) - (range + Math.PI);
  const turn = Math.atan2(Math.sin(excess), Math.cos(excess));
  const tGuess = near.tSec + (turn / (2 * Math.PI)) * lunarOrbit(near).periodSec;
  const guess = coastTo(tracked, tGuess);
  const { posMciM, velMciMps } = relativeToMoon(guess);
  const axes = localAxes(posMciM, velMciMps);
  const r0 = vecNorm(posMciM);
  const aGoal = 0.5 * (r0 + MOON_RADIUS + DESCENT_PERILUNE_ALT_M);
  const dv0 = vecNorm(velMciMps) - Math.sqrt(MOON_MU * (2 / r0 - 1 / aGoal));
  const fly = (x: readonly number[]) =>
    coastToPerilune(
      burnVector(coastTo(tracked, x[0]), engine, massKg, combine(axes, x.slice(1))),
      2 * 3600
    );
  const result = solveNewton({
    start: [tGuess, -dv0, 0, 0],
    scale: [10, 1, 1, 1],
    residuals: (x) => {
      const p = fly(x);
      if (!p) return null;
      const across = MOON_RADIUS * vecDot(lunarOrbit(p).normalMci, landingSiteDirection(p.tSec));
      return [
        (lunarOrbit(p).periluneAltM - DESCENT_PERILUNE_ALT_M) / 50,
        ((angleToSite(p) - range) * MOON_RADIUS) / 500,
        across / 100,
      ];
    },
  });
  if (!result) return null;
  const perilune = fly(result.x);
  if (!perilune) return null;
  const dv = combine(axes, result.x.slice(1));
  return {
    ...describe(coastTo(tracked, result.x[0]), engine, massKg, dv, result),
    perilune,
  };
}

/** Inertial unit vector to the recovery ship. */
export function recoveryShipDirection(tSec: number): Vec3 {
  const lat = PACIFIC_RECOVERY_FRAME.latDeg * DEG_TO_RAD;
  const lon =
    GREENWICH_SIDEREAL_ANGLE_AT_LIFTOFF_RAD +
    PACIFIC_RECOVERY_FRAME.lonDeg * DEG_TO_RAD +
    EARTH_OMEGA * tSec;
  return [Math.cos(lat) * Math.cos(lon), Math.cos(lat) * Math.sin(lon), Math.sin(lat)];
}

/** What a return trajectory does at the top of the atmosphere. */
export interface EntryPrediction {
  readonly entry: TrajectoryState;
  /** Inertial flight-path angle, negative downward (degrees). */
  readonly flightPathDeg: number;
  /** Splashdown short (-) or long (+) of the ship along the ground track (m). */
  readonly downrangeMissM: number;
  /** Ship's distance to the left of the ground track (m). */
  readonly crossrangeMissM: number;
}

/** Predict entry from a return trajectory, or `null` if it misses the atmosphere. */
export function predictEntry(tracked: TrajectoryState): EntryPrediction | null {
  const entry = coastToEntryInterface(tracked, 130 * 3600);
  if (!entry) return null;
  const up = vecNormalize(entry.posEciM);
  const flightPathDeg =
    Math.asin(vecDot(up, entry.velEciMps) / vecNorm(entry.velEciMps)) / DEG_TO_RAD;
  const relative = vecSub(entry.velEciMps, vecCross(EARTH_SPIN, entry.posEciM));
  const [fwd, left] = localAxes(entry.posEciM, relative);
  const ship = recoveryShipDirection(entry.tSec);
  return {
    entry,
    flightPathDeg,
    downrangeMissM: ENTRY_RANGE_M - EARTH_RADIUS * Math.atan2(vecDot(ship, fwd), vecDot(ship, up)),
    crossrangeMissM: EARTH_RADIUS * Math.asin(vecDot(ship, left)),
  };
}

function entryResiduals(p: EntryPrediction | null): readonly number[] | null {
  return (
    p && [
      (p.flightPathDeg - CM_REENTRY_SPEC.targetEntryGammaDeg) / 0.01,
      // The capsule steers its own range during entry, so aim only needs to be this close.
      p.downrangeMissM / 20_000,
      p.crossrangeMissM / 10_000,
    ]
  );
}

/** Vacuum perigee radius that meets the entry interface at the planned flight-path angle (m). */
const ENTRY_PERIGEE_RADIUS_M = EARTH_RADIUS + 38_500;

/**
 * How far off the entry may be before the coast home has to be corrected. The CMC steers these
 * misses out: entryGuidance.sim.test.ts flies to the ship from entries at least this far off.
 */
const ENTRY_LEEWAY = { flightPathDeg: 0.3, downrangeM: 200_000, crossrangeM: 30_000 };

/** The coast as it is comes to an entry from which the capsule can steer to the ship. */
export function entersWithinLeeway(tracked: TrajectoryState): boolean {
  const p = predictEntry(tracked);
  return (
    p !== null &&
    Math.abs(p.flightPathDeg - CM_REENTRY_SPEC.targetEntryGammaDeg) < ENTRY_LEEWAY.flightPathDeg &&
    Math.abs(p.downrangeMissM) < ENTRY_LEEWAY.downrangeM &&
    Math.abs(p.crossrangeMissM) < ENTRY_LEEWAY.crossrangeM
  );
}

/** Transearth injection to the entry corridor above the recovery ship. */
export function targetTransearthInjection(
  tracked: TrajectoryState,
  massKg: number
): (TargetedManeuver & { readonly entry: EntryPrediction }) | null {
  const horizon = 130 * 3600;
  const axesAt = (s: TrajectoryState) => {
    const { posMciM, velMciMps } = relativeToMoon(s);
    return localAxes(posMciM, velMciMps);
  };
  const cutoffFor = (x: readonly number[]): TrajectoryState => {
    const s = coastTo(tracked, x[0]);
    return burnVector(s, SPS_ENGINE, massKg, combine(axesAt(s), x.slice(1)));
  };
  // Walk one revolution around the flight-plan time for the burn that comes closest to Earth.
  const period = lunarOrbit(tracked).periodSec;
  const first = Math.max(tracked.tSec + 300, FLIGHT_PLAN.transEarthInjectionSec - 0.5 * period);
  let seed: { x: number[]; miss: number } | null = null;
  for (let i = 0; i < 48; i++) {
    const x = [first + (i / 48) * period, 1_000, 0, 0];
    const perigee = coastToPerigee(cutoffFor(x), horizon);
    // Arrive with the Earth's rotation, not against it.
    if (!perigee || vecCross(perigee.posEciM, perigee.velEciMps)[2] <= 0) continue;
    const miss = Math.abs(vecNorm(perigee.posEciM) - ENTRY_PERIGEE_RADIUS_M);
    if (!seed || miss < seed.miss) seed = { x, miss };
  }
  if (!seed) return null;

  // First reach the Earth on schedule, near the Moon's orbital plane where the burn is cheapest,
  // then refine onto the corridor and the ship.
  const approach = solveNewton({
    start: seed.x,
    scale: [60, 20, 20, 20],
    residuals: (x) => {
      const p = coastToPerigee(cutoffFor(x), horizon);
      if (!p) return null;
      return [
        (vecNorm(p.posEciM) - ENTRY_PERIGEE_RADIUS_M) / 20_000,
        (p.tSec - FLIGHT_PLAN.entryInterfaceSec) / 600,
      ];
    },
    maxIterations: 40,
  });
  if (!approach) return null;
  const result = solveNewton({
    start: approach.x,
    scale: [60, 20, 20, 20],
    residuals: (x) => entryResiduals(predictEntry(cutoffFor(x))),
    maxIterations: 40,
  });
  if (!result) return null;
  const start = coastTo(tracked, result.x[0]);
  const maneuver = describe(
    start,
    SPS_ENGINE,
    massKg,
    combine(axesAt(start), result.x.slice(1)),
    result
  );
  const entry = predictEntry(maneuver.cutoff);
  return entry && { ...maneuver, entry };
}

/** Transearth midcourse correction back to the entry corridor above the recovery ship. */
export function targetEntryCorridor(
  tracked: TrajectoryState,
  tIgnSec: number,
  massKg: number
): (TargetedManeuver & { readonly entry: EntryPrediction }) | null {
  const start = coastTo(tracked, tIgnSec);
  const cutoffFor = (x: readonly number[]) =>
    burnVector(start, SPS_ENGINE, massKg, x as unknown as Vec3);
  let guess: readonly number[] = [0.01, 0, 0];
  if (!predictEntry(cutoffFor(guess))) {
    // The path passes above the atmosphere: bring its perigee down before refining.
    const horizon = 130 * 3600;
    const approach = solveNewton({
      start: [0.01, 0, 0],
      scale: [1, 1, 1],
      residuals: (x) => {
        const p = coastToPerigee(cutoffFor(x), horizon);
        return p && [(vecNorm(p.posEciM) - ENTRY_PERIGEE_RADIUS_M) / 20_000];
      },
      maxIterations: 40,
    });
    if (!approach) return null;
    guess = approach.x;
  }
  const result = solveNewton({
    start: [...guess],
    scale: [1, 1, 1],
    residuals: (x) => entryResiduals(predictEntry(cutoffFor(x))),
  });
  if (!result) return null;
  const maneuver = describe(start, SPS_ENGINE, massKg, result.x as unknown as Vec3, result);
  const entry = predictEntry(maneuver.cutoff);
  return entry && { ...maneuver, entry };
}
