/** What Mission Control sends up before entry: the entry PAD, and the state vector for the CMC. */

import {
  EARTH_RADIUS,
  RAD_TO_DEG,
  type CmcStateUplink,
  type EntryPad,
  type Mat3,
  type Quat,
  type Vec3,
} from "../contracts";
import {
  clamp,
  computeCislunarCmcGimbalAngles,
  platformAxes,
  quatFromBasisEnu,
  torquePlatform,
  torqueToYAxis,
  vecAdd,
  vecAddScaled,
  vecCross,
  vecDot,
  vecNorm,
  vecNormalize,
  vecScale,
} from "../physics";
import { coastTo, type TrajectoryState } from "./propagation";
import { predictEntry, recoveryShipDirection } from "./targeting";

/** Separation before 400,000 ft, as on Apollo 11: 194:49:19 against 195:03:06 (s). */
export const SEPARATION_BEFORE_ENTRY_SEC = 827;
/** The state vector holds this long before separation, so the CMC starts navigating then (s). */
const STATE_BEFORE_SEPARATION_SEC = 40;
/** Out-of-plane angle at separation, which keeps the service module off the capsule's path (rad). */
const SEPARATION_YAW_RAD = Math.PI / 4;

export interface EntryPlan {
  readonly pad: EntryPad;
  readonly uplink: CmcStateUplink;
  /** Attitude the PAD's gimbal angles give, and the platform once torqued. */
  readonly separationAttitude: Quat;
  readonly platform: Mat3;
}

/** Heat shield forward, turned out of the trajectory plane, crew heads up. */
function separationAttitude({ posEciM, velEciMps }: TrajectoryState, normal: Vec3): Quat {
  const ahead = vecNormalize(velEciMps);
  const apex = vecAdd(
    vecScale(ahead, -Math.cos(SEPARATION_YAW_RAD)),
    vecScale(normal, Math.sin(SEPARATION_YAW_RAD))
  );
  const up = vecNormalize(vecAddScaled(posEciM, ahead, -vecDot(posEciM, ahead)));
  const y = vecNormalize(vecCross(apex, up));
  return quatFromBasisEnu(vecCross(y, apex), y, apex);
}

/** A state vector on the axes of `platform`, in the form the CMC takes it. */
export function stateUplink(state: TrajectoryState, platform: Mat3): CmcStateUplink {
  const axes = platformAxes(platform);
  const onPlatform = (v: Vec3): Vec3 => [
    vecDot(axes[0], v),
    vecDot(axes[1], v),
    vecDot(axes[2], v),
  ];
  return {
    kind: "CMC_STATE_UPLINK",
    timeSec: state.tSec,
    positionM: onPlatform(state.posEciM),
    velocityMps: onPlatform(state.velEciMps),
    landingPointUnit: onPlatform(recoveryShipDirection(state.tSec)),
    poleUnit: onPlatform([0, 0, 1]),
  };
}

/** Work out the entry from a tracked return trajectory, or `null` if it misses the atmosphere. */
export function planEntry(tracked: TrajectoryState, platform: Mat3): EntryPlan | null {
  const predicted = predictEntry(tracked);
  if (!predicted) return null;
  const { entry, flightPathDeg } = predicted;
  const tSeparationSec = entry.tSec - SEPARATION_BEFORE_ENTRY_SEC;
  const separation = coastTo(tracked, tSeparationSec);
  const normal = vecNormalize(vecCross(separation.posEciM, separation.velEciMps));

  // With the platform's Y axis square to the trajectory no entry attitude nears gimbal lock.
  const keyed = (deg: number) => Math.round(deg * 1_000) / 1_000;
  const [x, y, z] = torqueToYAxis(platform, normal);
  const gyroTorqueDeg: Vec3 = [keyed(x), keyed(y), keyed(z)];
  const atEntry = torquePlatform(platform, gyroTorqueDeg);

  const attitude = separationAttitude(separation, normal);
  const [yaw, pitch, roll] = computeCislunarCmcGimbalAngles(attitude, atEntry).gimbalAnglesRad;
  const degrees = (rad: number) => (((rad * RAD_TO_DEG) % 360) + 360) % 360;
  const shipAhead = clamp(
    vecDot(vecNormalize(entry.posEciM), recoveryShipDirection(entry.tSec)),
    -1,
    1
  );
  return {
    pad: {
      kind: "ENTRY_PAD",
      tSeparationSec,
      gyroTorqueDeg,
      alignment: atEntry,
      gimbalDeg: [degrees(roll), degrees(pitch), degrees(yaw)],
      tEntryInterfaceSec: entry.tSec,
      speedMps: vecNorm(entry.velEciMps),
      flightPathDeg,
      rangeToGoM: EARTH_RADIUS * Math.acos(shipAhead),
    },
    uplink: stateUplink(coastTo(tracked, tSeparationSec - STATE_BEFORE_SEPARATION_SEC), atEntry),
    separationAttitude: attitude,
    platform: atEntry,
  };
}
