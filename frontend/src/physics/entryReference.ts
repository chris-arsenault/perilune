/**
 * The reference entry that Colossus carries as a table.
 *
 * Apollo's final-phase entry law compared the range to go with the range a stored reference
 * trajectory would still cover from the present speed, corrected for the drag and altitude-rate
 * differences by stored partial derivatives. This module flies that reference with this simulator's
 * own capsule and atmosphere and works out the table: full lift up through the first pull-out, then
 * a constant bank whose size is chosen to land on the ship, with the bank side alternating.
 */

import { CM_REENTRY_SPEC, DEFAULT_PERTURBATIONS, type Vec3 } from "../contracts";
import { evaluateUs76Atmosphere } from "./atmosphere";
import {
  computeGravity,
  decomposeSurfaceVelocity,
  getAltitudeAboveDatum,
  getLocalUpUnit,
} from "./gravity";
import { evaluateCmAerodynamics } from "./reentryPhysics";
import { RECOVERY_GRAVITY_FRAME } from "./teiTargeting";
import { vecAddScaled, vecCross, vecDot, vecNorm, vecNormalize, vecScale } from "./vecMath";

export interface EntryReferenceNode {
  readonly speedMps: number;
  readonly dragMps2: number;
  readonly altitudeRateMps: number;
  /** Range still to be covered on the reference (m). */
  readonly rangeM: number;
  /** Change of range with drag (m per m/s^2), altitude rate (m per m/s) and cosine of bank (m). */
  readonly rangePerDragM: number;
  readonly rangePerAltitudeRateM: number;
  readonly rangePerLiftM: number;
}

export interface EntryReference {
  /** Cosine of the constant bank angle flown after the pull-out. */
  readonly cosBank: number;
  readonly nodes: readonly EntryReferenceNode[];
}

/** Position from the ship and Earth-relative velocity, in recovery-area axes. */
export interface EntryStart {
  readonly positionM: Vec3;
  readonly velocityMps: Vec3;
}

/** The pull-out is over once the capsule sinks slower than this. */
export const PULL_OUT_ALTITUDE_RATE_MPS = -213;
const NODE_SPEEDS_MPS = [
  9850, 9400, 8800, 8200, 7600, 7100, 6700, 6400, 6200, 6000, 5700, 5300, 4700, 4000, 3200, 2400,
  1700, 1100, 700, 400, 250,
];
const END_ALTITUDE_M = 7_315;
const SIDE_SWITCH_SEC = 5;
const MAX_ENTRY_SEC = 3_000;

function acceleration(p: Vec3, v: Vec3, bankRad: number): { total: Vec3; drag: number } {
  const air = evaluateUs76Atmosphere(getAltitudeAboveDatum(p, RECOVERY_GRAVITY_FRAME));
  const speed = vecNorm(v);
  const aero = evaluateCmAerodynamics(speed / air.speedOfSoundMps, 0, 0);
  const perArea = (0.5 * air.densityKgM3 * speed * speed) / CM_REENTRY_SPEC.cmEntryTotalMassKg;
  const along = vecScale(v, 1 / speed);
  const up = getLocalUpUnit(p, RECOVERY_GRAVITY_FRAME);
  const liftUp = vecNormalize(vecAddScaled(up, along, -vecDot(up, along)));
  const liftRight = vecCross(along, liftUp);
  const drag = perArea * aero.cdAreaM2;
  const lift = perArea * aero.liftAreaM2;
  let total = computeGravity(p, v, RECOVERY_GRAVITY_FRAME, DEFAULT_PERTURBATIONS);
  total = vecAddScaled(total, along, -drag);
  total = vecAddScaled(total, liftUp, lift * Math.cos(bankRad));
  total = vecAddScaled(total, liftRight, lift * Math.sin(bankRad));
  return { total, drag };
}

function advance(state: EntryStart, bankRad: number, dt: number): EntryStart {
  const { positionM: p, velocityMps: v } = state;
  const midV = vecAddScaled(v, acceleration(p, v, bankRad).total, dt / 2);
  const midP = vecAddScaled(p, v, dt / 2);
  const { total } = acceleration(midP, midV, bankRad);
  return { positionM: vecAddScaled(p, midV, dt), velocityMps: vecAddScaled(v, total, dt) };
}

const altitudeRate = (state: EntryStart) =>
  decomposeSurfaceVelocity(state.positionM, state.velocityMps, RECOVERY_GRAVITY_FRAME)
    .verticalSpeedMps;
const altitude = (state: EntryStart) =>
  getAltitudeAboveDatum(state.positionM, RECOVERY_GRAVITY_FRAME);

/** Fly the reference for `start` and tabulate it. */
export function buildEntryReference(start: EntryStart): EntryReference {
  const approach = vecNormalize([-start.positionM[0], -start.positionM[1], 0]);
  /** Distance past the ship along the approach (m). */
  const past = (state: EntryStart) => vecDot(approach, state.positionM);

  const flyOut = (from: EntryStart, cosBank: number): number => {
    const bank = Math.acos(cosBank);
    let state = from;
    for (let t = 0; t < MAX_ENTRY_SEC && altitude(state) > END_ALTITUDE_M; t += 0.5) {
      state = advance(state, Math.floor(t / SIDE_SWITCH_SEC) % 2 === 0 ? bank : -bank, 0.5);
    }
    return past(state);
  };

  let pullOut = start;
  for (let t = 0; t < 40 || altitudeRate(pullOut) < PULL_OUT_ALTITUDE_RATE_MPS; t += 0.25) {
    pullOut = advance(pullOut, 0, 0.25);
  }
  let [low, high] = [0, 0.8];
  for (let i = 0; i < 24; i += 1) {
    const middle = (low + high) / 2;
    if (flyOut(pullOut, middle) < 0) low = middle;
    else high = middle;
  }
  const cosBank = (low + high) / 2;
  const bank = Math.acos(cosBank);

  const node = (state: EntryStart): EntryReferenceNode => {
    const { positionM: p, velocityMps: v } = state;
    const up = getLocalUpUnit(p, RECOVERY_GRAVITY_FRAME);
    const drag = acceleration(p, v, 0).drag;
    const rate = altitudeRate(state);
    const end = flyOut(state, cosBank);
    const higher = { positionM: vecAddScaled(p, up, 100), velocityMps: v };
    const rising = {
      positionM: p,
      velocityMps: vecScale(vecNormalize(vecAddScaled(v, up, 5)), vecNorm(v)),
    };
    const higherDrag = acceleration(higher.positionM, v, 0).drag;
    return {
      speedMps: vecNorm(v),
      dragMps2: drag,
      altitudeRateMps: rate,
      rangeM: end - past(state),
      rangePerDragM: (flyOut(higher, cosBank) - end) / (higherDrag - drag),
      rangePerAltitudeRateM: (flyOut(rising, cosBank) - end) / (altitudeRate(rising) - rate),
      rangePerLiftM: (flyOut(state, cosBank + 0.02) - end) / 0.02,
    };
  };

  const nodes: EntryReferenceNode[] = [];
  let state = pullOut;
  for (let t = 0; nodes.length < NODE_SPEEDS_MPS.length && t < MAX_ENTRY_SEC; t += 0.25) {
    if (vecNorm(state.velocityMps) <= NODE_SPEEDS_MPS[nodes.length]) nodes.push(node(state));
    state = advance(state, Math.floor(t / SIDE_SWITCH_SEC) % 2 === 0 ? bank : -bank, 0.25);
  }
  return { cosBank, nodes };
}
