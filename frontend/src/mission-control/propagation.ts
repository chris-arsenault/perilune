/**
 * Trajectory prediction for Mission Control.
 *
 * Coasts use an adaptive Dormand–Prince 5(4) integrator over the same gravity the vehicles feel,
 * so a predicted encounter varies smoothly with the state it starts from and Newton targeting
 * converges in a few steps.
 */

import { CM_REENTRY_SPEC, EARTH_RADIUS, MOON_RADIUS, STANDARD_G0, type Vec3 } from "../contracts";
import { computeCislunarGravityEci, getMoonStateEci, vecDot, vecNorm, vecSub } from "../physics";

/** A point-mass trajectory state in `EARTH_INERTIAL`. */
export interface TrajectoryState {
  readonly tSec: number;
  readonly posEciM: Vec3;
  readonly velEciMps: Vec3;
}

type Phase = [number, number, number, number, number, number];
type Accel = (t: number, y: Phase) => Vec3;

const GRAVITY_MODEL = { j2Gravity: true } as const;

const A = [
  [],
  [1 / 5],
  [3 / 40, 9 / 40],
  [44 / 45, -56 / 15, 32 / 9],
  [19372 / 6561, -25360 / 2187, 64448 / 6561, -212 / 729],
  [9017 / 3168, -355 / 33, 46732 / 5247, 49 / 176, -5103 / 18656],
  [35 / 384, 0, 500 / 1113, 125 / 192, -2187 / 6784, 11 / 84],
] as const;
const C = [0, 1 / 5, 3 / 10, 4 / 5, 8 / 9, 1, 1] as const;
const E = [71 / 57600, 0, -71 / 16695, 71 / 1920, -17253 / 339200, 22 / 525, -1 / 40] as const;

const gravity: Accel = (t, y) => computeCislunarGravityEci([y[0], y[1], y[2]], t, GRAVITY_MODEL);

function toPhase(s: TrajectoryState): Phase {
  return [...s.posEciM, ...s.velEciMps] as Phase;
}

function toState(tSec: number, y: Phase): TrajectoryState {
  return { tSec, posEciM: [y[0], y[1], y[2]], velEciMps: [y[3], y[4], y[5]] };
}

/** One Dormand–Prince trial step; `error` is relative to the tolerance (accept when `<= 1`). */
function trialStep(t: number, y: Phase, h: number, accel: Accel): { y: Phase; error: number } {
  const k: Phase[] = [];
  let yi = y;
  for (let stage = 0; stage < 7; stage++) {
    if (stage > 0) {
      const next = [...y] as Phase;
      const row = A[stage];
      for (let j = 0; j < stage; j++) {
        const w = h * row[j];
        for (let c = 0; c < 6; c++) next[c] += w * k[j][c];
      }
      yi = next;
    }
    const a = accel(t + C[stage] * h, yi);
    k.push([yi[3], yi[4], yi[5], a[0], a[1], a[2]]);
  }
  let posErr = 0;
  let velErr = 0;
  for (let c = 0; c < 6; c++) {
    let e = 0;
    for (let stage = 0; stage < 7; stage++) e += E[stage] * k[stage][c];
    if (c < 3) posErr = Math.max(posErr, Math.abs(h * e));
    else velErr = Math.max(velErr, Math.abs(h * e));
  }
  return { y: yi, error: Math.max(posErr / 1e-3, velErr / 1e-7) };
}

/** Integrate to `tEndSec`, or to the first zero of `event` crossed in the rising direction. */
function integrate(
  start: TrajectoryState,
  tEndSec: number,
  accel: Accel,
  event?: (s: TrajectoryState) => number,
  maxStepSec = 7_200
): { readonly state: TrajectoryState; readonly hit: boolean } {
  let t = start.tSec;
  let y = toPhase(start);
  let h = Math.min(30, maxStepSec);
  let g = event ? event(start) : 0;
  while (tEndSec - t > 1e-7) {
    const step = Math.min(h, tEndSec - t);
    const trial = trialStep(t, y, step, accel);
    const factor = Math.min(4, Math.max(0.2, 0.9 * Math.max(trial.error, 1e-8) ** -0.2));
    if (trial.error > 1 && step > 1e-3) {
      h = step * factor;
      continue;
    }
    if (event) {
      const next = toState(t + step, trial.y);
      const gNext = event(next);
      if (g < 0 && gNext >= 0) {
        let lo = 0;
        let hi = step;
        let found = next;
        for (let i = 0; i < 40 && hi - lo > 1e-6; i++) {
          const mid = 0.5 * (lo + hi);
          const s = toState(t + mid, trialStep(t, y, mid, accel).y);
          if (event(s) >= 0) {
            hi = mid;
            found = s;
          } else {
            lo = mid;
          }
        }
        return { state: found, hit: true };
      }
      g = gNext;
    }
    t += step;
    y = trial.y;
    h = Math.min(step * factor, maxStepSec);
  }
  return { state: toState(t, y), hit: false };
}

/** Unpowered flight to `tEndSec`. */
export function coastTo(start: TrajectoryState, tEndSec: number): TrajectoryState {
  return integrate(start, tEndSec, gravity).state;
}

/** Position and velocity relative to the Moon's centre, on inertial axes. */
export function relativeToMoon(s: TrajectoryState): {
  readonly posMciM: Vec3;
  readonly velMciMps: Vec3;
} {
  const moon = getMoonStateEci(s.tSec);
  return {
    posMciM: vecSub(s.posEciM, moon.positionEciM),
    velMciMps: vecSub(s.velEciMps, moon.velocityEciMps),
  };
}

/** Coast to the next closest approach to the Moon, or `null` if none falls within the horizon. */
export function coastToPerilune(
  start: TrajectoryState,
  horizonSec: number
): TrajectoryState | null {
  const radialRate = (s: TrajectoryState): number => {
    const { posMciM, velMciMps } = relativeToMoon(s);
    return vecDot(posMciM, velMciMps);
  };
  const { state, hit } = integrate(start, start.tSec + horizonSec, gravity, radialRate, 1_800);
  return hit ? state : null;
}

/** Geocentric radius of the 400,000 ft entry interface (m). */
export const ENTRY_INTERFACE_RADIUS_M = EARTH_RADIUS + CM_REENTRY_SPEC.entryInterfaceAltM;

/** Coast down to the entry interface, or `null` if the path misses the atmosphere. */
export function coastToEntryInterface(
  start: TrajectoryState,
  horizonSec: number
): TrajectoryState | null {
  const depth = (s: TrajectoryState): number => ENTRY_INTERFACE_RADIUS_M - vecNorm(s.posEciM);
  const { state, hit } = integrate(start, start.tSec + horizonSec, gravity, depth, 1_800);
  return hit ? state : null;
}

/** Coast to the next closest approach to the Earth, ignoring the atmosphere and surface. */
export function coastToPerigee(start: TrajectoryState, horizonSec: number): TrajectoryState | null {
  const radialRate = (s: TrajectoryState): number => vecDot(s.posEciM, s.velEciMps);
  const { state, hit } = integrate(start, start.tSec + horizonSec, gravity, radialRate, 1_800);
  return hit ? state : null;
}

/** An engine as Mission Control models it for a burn. */
export interface BurnEngine {
  readonly thrustN: number;
  readonly ispSec: number;
}

/** Length of a burn that changes speed by `deltaVMps` from `massKg` (s). */
export function burnDurationSec(engine: BurnEngine, massKg: number, deltaVMps: number): number {
  const exhaust = engine.ispSec * STANDARD_G0;
  return ((massKg * exhaust) / engine.thrustN) * (1 - Math.exp(-deltaVMps / exhaust));
}

/** Direction of thrust, either fixed inertially or following the state. */
export type ThrustDirection = Vec3 | ((s: TrajectoryState) => Vec3);

/** Powered flight that adds `deltaVMps` along `direction` (unit vector). */
export function burn(
  start: TrajectoryState,
  engine: BurnEngine,
  massKg: number,
  deltaVMps: number,
  direction: ThrustDirection
): TrajectoryState {
  const mdot = engine.thrustN / (engine.ispSec * STANDARD_G0);
  const accel: Accel = (t, y) => {
    const g = gravity(t, y);
    const a = engine.thrustN / (massKg - mdot * (t - start.tSec));
    const d = typeof direction === "function" ? direction(toState(t, y)) : direction;
    return [g[0] + a * d[0], g[1] + a * d[1], g[2] + a * d[2]];
  };
  const tEnd = start.tSec + burnDurationSec(engine, massKg, deltaVMps);
  return integrate(start, tEnd, accel, undefined, 60).state;
}

/** Height above the mean lunar surface (m). */
export function lunarAltitudeM(s: TrajectoryState): number {
  return vecNorm(relativeToMoon(s).posMciM) - MOON_RADIUS;
}
