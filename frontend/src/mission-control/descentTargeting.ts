/** What Eagle needs before powered descent: ignition time, state vector and landing site. */

import {
  MOON_RADIUS,
  PDI_MAX_ALTITUDE_M,
  PDI_MIN_ALTITUDE_M,
  type DescentPad,
  type LgcUplink,
  type NoDescentMessage,
  type Vec3,
} from "../contracts";
import {
  getTranquilityBasisMci,
  landingSitePlatform,
  mat3MulVec,
  moonInertialToTranquilityEnu,
} from "../physics";
import { FLIGHT_PLAN } from "./flightPlan";
import { coastTo, lunarAltitudeM, relativeToMoon, type TrajectoryState } from "./propagation";

/** Ground distance to the landing site at which powered descent starts (m). */
const PDI_RANGE_M = 480_000;
/** An orbit whose ground track passes the site farther off than this does not come over it (m). */
const MAX_PASSING_DISTANCE_M = 50_000;
/**
 * Least time from the PAD to ignition (s): P63's lead, and two minutes to receive the data and key
 * the time in. With less, descent waits for the next revolution.
 */
export const DESCENT_NOTICE_SEC = 300;
/** Further ahead of ignition than this, Eagle has yet to go behind the Moon once more (s). */
const LAST_PASS_SEC = 2_000;
/** How far ahead to look for the ignition point (s): one revolution and the notice before it. */
const SEARCH_SEC = 7_500;
const SEARCH_STEP_SEC = 60;
/** The crew selects P63 this long before ignition, for the turn to ignition attitude (s). */
const P63_LEAD_SEC = 180;

/** Position and velocity on the landing site's axes: east, north and up. */
function fromSite(s: TrajectoryState) {
  const { posMciM, velMciMps } = relativeToMoon(s);
  return moonInertialToTranquilityEnu(posMciM, velMciMps, [1, 0, 0, 0], s.tSec);
}

/** Distance along the ground to the landing site, positive to its east (m). */
function rangeToSiteM(s: TrajectoryState): number {
  const [east, , up] = fromSite(s).positionEnuM;
  return MOON_RADIUS * Math.atan2(east, up + MOON_RADIUS);
}

/** How far north or south of the site the ground track passes, seen from the ignition point (m). */
function passingDistanceM(s: TrajectoryState): number {
  const { positionEnuM, velocityEnuMps } = fromSite(s);
  return Math.abs(positionEnuM[1] - (positionEnuM[0] * velocityEnuMps[1]) / velocityEnuMps[0]);
}

/**
 * The next time the orbit brings the landing site within the ignition range with enough notice, and
 * the lowest it comes on the way there (m).
 */
function ignitionPoint(
  start: TrajectoryState
): { readonly point: TrajectoryState; readonly lowestM: number } | null {
  let before = start;
  let lowestM = lunarAltitudeM(start);
  let rangeBefore = rangeToSiteM(start);
  for (let t = SEARCH_STEP_SEC; t <= SEARCH_SEC; t += SEARCH_STEP_SEC) {
    const after = coastTo(before, start.tSec + t);
    const range = rangeToSiteM(after);
    // The angle jumps from -180 to 180 degrees behind the Moon; only a real approach counts.
    if (rangeBefore > PDI_RANGE_M && range <= PDI_RANGE_M && range > 0) {
      let lo = before.tSec;
      let hi = after.tSec;
      while (hi - lo > 1e-3) {
        const mid = 0.5 * (lo + hi);
        if (rangeToSiteM(coastTo(before, mid)) > PDI_RANGE_M) lo = mid;
        else hi = mid;
      }
      if (hi >= start.tSec + DESCENT_NOTICE_SEC) {
        const point = coastTo(before, hi);
        return passingDistanceM(point) <= MAX_PASSING_DISTANCE_M ? { point, lowestM } : null;
      }
    }
    lowestM = Math.min(lowestM, lunarAltitudeM(after));
    before = after;
    rangeBefore = range;
  }
  return null;
}

/** The PAD for powered descent, or why this orbit does not lead to one. */
export function descentPad(state: TrajectoryState): DescentPad | NoDescentMessage {
  const found = ignitionPoint(state);
  if (!found) return { kind: "NO_DESCENT", altitudeM: null };
  if (found.lowestM < 0) return { kind: "NO_DESCENT", altitudeM: found.lowestM };
  const start = found.point;
  const altitudeM = lunarAltitudeM(start);
  if (altitudeM > PDI_MAX_ALTITUDE_M || altitudeM < PDI_MIN_ALTITUDE_M)
    return { kind: "NO_DESCENT", altitudeM };
  return {
    kind: "DESCENT_PAD",
    tIgnSec: start.tSec,
    selectP63Sec: start.tSec - P63_LEAD_SEC,
    altitudeM,
    stateVectorLater: start.tSec - state.tSec > LAST_PASS_SEC,
  };
}

/** The digital uplink for the LGC. The computer keeps time in centiseconds, so the tag does too. */
export function lgcUplink(state: TrajectoryState, lmMassKg: number): LgcUplink {
  const alignSec = FLIGHT_PLAN.landingSec;
  const platform = landingSitePlatform(alignSec);
  const tagged = coastTo(state, Math.ceil(state.tSec * 100) / 100);
  const { posMciM, velMciMps } = relativeToMoon(tagged);
  const onPlatform = (v: Vec3): Vec3 => mat3MulVec(platform, v);
  return {
    kind: "LGC_UPLINK",
    stateVector: {
      tSec: Math.ceil(state.tSec * 100) / 100,
      posM: onPlatform(posMciM),
      velMps: onPlatform(velMciMps),
    },
    landingSite: {
      alignSec,
      posM: onPlatform(getTranquilityBasisMci(alignSec).originMciM),
      lmMassKg,
    },
  };
}
