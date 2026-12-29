/** When Eagle lifts off, and when the rendezvous burns come, so that she catches Columbia up. */

import {
  DEG_TO_RAD,
  LM_ASCENT_SPEC,
  MOON_MU,
  MOON_RADIUS,
  ZERO_VEC3,
  type AscentPad,
  type ColumbiaUplink,
  type Vec3,
} from "../contracts";
import {
  getMoonStateEci,
  landingSitePlatform,
  mat3MulVec,
  tranquilityEnuToMoonInertial,
  vecAdd,
  vecAddScaled,
  vecCross,
  vecDot,
  vecNorm,
  vecNormalize,
  vecScale,
} from "../physics";
import { FLIGHT_PLAN } from "./flightPlan";
import { coastTo, relativeToMoon, type TrajectoryState } from "./propagation";

/** A standard ascent: its length (s) and the angle it covers around the Moon (rad). */
const ASCENT_SEC = 447;
const ASCENT_ANGLE_RAD = 10.76 * DEG_TO_RAD;
/** CSI comes this long after insertion, and TPI this long after liftoff (s). */
const CSI_AFTER_INSERTION_SEC = 3_300;
const TPI_AFTER_LIFTOFF_SEC = 9_660;
/** Columbia's lead over the site at liftoff that could work (rad). */
const LEAD_RANGE_RAD = [2 * DEG_TO_RAD, 22 * DEG_TO_RAD] as const;
const LUNAR_ORBIT_SEC = 7_200;
const TPI_ELEVATION_RAD = LM_ASCENT_SPEC.tpiElevationDeg * DEG_TO_RAD;

export interface AscentPlan {
  readonly liftoffSec: number;
  readonly csiSec: number;
  readonly tpiSec: number;
}

interface Relative {
  readonly r: Vec3;
  readonly v: Vec3;
}

const lunar = (s: TrajectoryState): Relative => {
  const { posMciM, velMciMps } = relativeToMoon(s);
  return { r: posMciM, v: velMciMps };
};

const orbiting = (tSec: number, { r, v }: Relative): TrajectoryState => {
  const moon = getMoonStateEci(tSec);
  return {
    tSec,
    posEciM: vecAdd(moon.positionEciM, r),
    velEciMps: vecAdd(moon.velocityEciMps, v),
  };
};

const siteAt = (tSec: number): Vec3 =>
  tranquilityEnuToMoonInertial(ZERO_VEC3, ZERO_VEC3, [1, 0, 0, 0], tSec).positionMciM;

/** Columbia's angle ahead of the landing site along her orbit, -180 to 180 degrees (rad). */
function leadRad(columbia: TrajectoryState): number {
  const { r, v } = lunar(columbia);
  const up = vecNormalize(siteAt(columbia.tSec));
  const ahead = vecNormalize(vecCross(vecCross(r, v), up));
  return Math.atan2(vecDot(r, ahead), vecDot(r, up));
}

/** Eagle at the end of a standard ascent, in Columbia's plane. */
function insertion(columbia: TrajectoryState, liftoffSec: number): TrajectoryState {
  const { r, v } = lunar(columbia);
  const normal = vecNormalize(vecCross(r, v));
  const site = siteAt(liftoffSec);
  const up0 = vecNormalize(vecAddScaled(site, normal, -vecDot(site, normal)));
  const ahead0 = vecCross(normal, up0);
  const cos = Math.cos(ASCENT_ANGLE_RAD);
  const sin = Math.sin(ASCENT_ANGLE_RAD);
  const up = vecAdd(vecScale(up0, cos), vecScale(ahead0, sin));
  const ahead = vecCross(normal, up);
  return orbiting(liftoffSec + ASCENT_SEC, {
    r: vecScale(up, MOON_RADIUS + LM_ASCENT_SPEC.targetInsertionAltM),
    v: vecAdd(
      vecScale(ahead, LM_ASCENT_SPEC.targetInsertionHorizVelMps),
      vecScale(up, LM_ASCENT_SPEC.targetInsertionRadialVelMps)
    ),
  });
}

/**
 * After the coelliptic burn at `eagle`: Eagle's state, and how far below Columbia she flies.
 * `columbia` is Columbia's state at some earlier time.
 */
function coelliptic(
  eagle: TrajectoryState,
  columbia: TrajectoryState
): { readonly state: TrajectoryState; readonly belowM: number } {
  const e = lunar(eagle);
  const c = lunar(coastTo(columbia, eagle.tSec));
  const up = vecNormalize(e.r);
  const ahead = vecNormalize(vecCross(vecCross(c.r, c.v), up));
  const angle = Math.atan2(vecDot(c.r, ahead), vecDot(c.r, up));
  const above = lunar(coastTo(columbia, eagle.tSec - (angle * vecNorm(c.r)) / vecNorm(c.v)));
  const belowM = vecNorm(above.r) - vecNorm(e.r);
  const axis = 1 / (2 / vecNorm(above.r) - vecDot(above.v, above.v) / MOON_MU);
  const lower = axis - belowM;
  const radial = vecDot(above.v, up) * (axis / lower) ** 1.5;
  const speedSq = MOON_MU * (2 / vecNorm(e.r) - 1 / lower);
  const level = Math.sqrt(Math.max(0, speedSq - radial * radial));
  const v = vecAdd(vecScale(up, radial), vecScale(ahead, level));
  return { state: orbiting(eagle.tSec, { r: e.r, v }), belowM };
}

/** Eagle's orbits if CSI is sized to bring TPI at its planned time. */
export interface RendezvousOrbits {
  /** At insertion, and just after the coelliptic burn. */
  readonly insertion: TrajectoryState;
  readonly coelliptic: TrajectoryState;
  /** How far below Columbia Eagle then flies (m). */
  readonly belowM: number;
}

export function rendezvousOrbits(columbia: TrajectoryState, liftoffSec: number): RendezvousOrbits {
  const start = insertion(columbia, liftoffSec);
  const csi = coastTo(start, start.tSec + CSI_AFTER_INSERTION_SEC);
  const tpiSec = liftoffSec + TPI_AFTER_LIFTOFF_SEC;
  const { r, v } = lunar(csi);
  const ahead = vecNormalize(vecCross(vecCross(r, v), r));
  const target = lunar(coastTo(columbia, tpiSec)).r;

  const fly = (deltaVMps: number): RendezvousOrbits & { readonly miss: number } => {
    const after = vecAddScaled(v, ahead, deltaVMps);
    const axis = 1 / (2 / vecNorm(r) - vecDot(after, after) / MOON_MU);
    const cdhSec = csi.tSec + Math.PI * Math.sqrt(axis ** 3 / MOON_MU);
    const cdh = coastTo(orbiting(csi.tSec, { r, v: after }), cdhSec);
    const { state, belowM } = coelliptic(cdh, columbia);
    const eagle = lunar(coastTo(state, tpiSec));
    const sight = vecAddScaled(target, eagle.r, -1);
    const up = vecNormalize(eagle.r);
    const forward = vecNormalize(vecCross(vecCross(eagle.r, eagle.v), eagle.r));
    const elevation = Math.atan2(vecDot(sight, up), vecDot(sight, forward));
    return { miss: elevation - TPI_ELEVATION_RAD, insertion: start, coelliptic: state, belowM };
  };

  let x0 = 10;
  let f0 = fly(x0);
  let x1 = 12;
  for (let i = 0; i < 12; i++) {
    const f1 = fly(x1);
    if (Math.abs(f1.miss) < 1e-5 || f1.miss === f0.miss) return f1;
    const step = (f1.miss * (x1 - x0)) / (f1.miss - f0.miss);
    [x0, f0] = [x1, f1];
    x1 -= Math.max(-10, Math.min(10, step));
  }
  return f0;
}

/** The first liftoff after `earliestSec` that leads to the standard rendezvous, or `null`. */
export function planAscent(columbia: TrajectoryState, earliestSec: number): AscentPlan | null {
  const [least, most] = LEAD_RANGE_RAD;
  // Columbia passes over the site once a revolution
  let at = coastTo(columbia, earliestSec);
  const until = earliestSec + 2 * LUNAR_ORBIT_SEC;
  while (leadRad(at) < 0 || leadRad(at) > least) {
    if (at.tSec > until) return null;
    at = coastTo(at, at.tSec + 20);
  }
  const rate = (2 * Math.PI) / LUNAR_ORBIT_SEC;
  let lo = at.tSec;
  let hi = at.tSec + (most - least) / rate;
  const excess = (tSec: number): number =>
    rendezvousOrbits(at, tSec).belowM - LM_ASCENT_SPEC.coellipticDeltaAltM;
  if (excess(lo) > 0 || excess(hi) < 0) return null;
  while (hi - lo > 0.5) {
    const mid = 0.5 * (lo + hi);
    if (excess(mid) > 0) hi = mid;
    else lo = mid;
  }
  const liftoffSec = Math.round(0.5 * (lo + hi));
  return {
    liftoffSec,
    csiSec: liftoffSec + ASCENT_SEC + CSI_AFTER_INSERTION_SEC,
    tpiSec: liftoffSec + TPI_AFTER_LIFTOFF_SEC,
  };
}

/** The PAD for a planned ascent. */
export function ascentPad(plan: AscentPlan): AscentPad {
  return {
    kind: "ASCENT_PAD",
    ...plan,
    horizontalMps: LM_ASCENT_SPEC.targetInsertionHorizVelMps,
    radialMps: LM_ASCENT_SPEC.targetInsertionRadialVelMps,
  };
}

/** Columbia's state vector for the LGC, on the axes of its platform. */
export function columbiaUplink(columbia: TrajectoryState): ColumbiaUplink {
  const tSec = Math.ceil(columbia.tSec);
  const platform = landingSitePlatform(FLIGHT_PLAN.landingSec);
  const { posMciM, velMciMps } = relativeToMoon(coastTo(columbia, tSec));
  return {
    kind: "COLUMBIA_UPLINK",
    stateVector: {
      tSec,
      posM: mat3MulVec(platform, posMciM),
      velMps: mat3MulVec(platform, velMciMps),
    },
  };
}
