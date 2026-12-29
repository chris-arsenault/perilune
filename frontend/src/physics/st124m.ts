/**
 * The ST-124M stabilized platform and control rate gyros in the Saturn V instrument unit.
 *
 * This is the only source of attitude and velocity the LVDC has. The real motion goes in; out
 * come quantized gimbal angles, accelerometer pulses and body rates.
 */

import {
  ST124M_PULSE_MPS,
  type LaunchTargets,
  type Quat,
  type St124mReading,
  type Vec3,
} from "../contracts";
import { quatNormalize, quatRotateVec, vecCross, vecDot, vecNormalize, vecScale } from "./vecMath";

/** Gimbal resolver readout step (rad): 2^17 counts a turn. */
const GIMBAL_STEP_RAD = (2 * Math.PI) / 2 ** 17;
/** Rate gyro readout step (rad/s). */
const RATE_STEP_RADPS = (0.002 * Math.PI) / 180;

const step = (x: number, size: number): number => Math.round(x / size) * size;

/** Platform axes in `EARTH_INERTIAL`: up at the pad, right of the flight azimuth, along it. */
export function st124mAxes(targets: LaunchTargets): readonly [Vec3, Vec3, Vec3] {
  const { flightAzimuthRad: az, padLatitudeRad: lat, padRightAscensionRad: ra } = targets;
  const up: Vec3 = [Math.cos(lat) * Math.cos(ra), Math.cos(lat) * Math.sin(ra), Math.sin(lat)];
  const east: Vec3 = [-Math.sin(ra), Math.cos(ra), 0];
  const north = vecCross(up, east);
  const downrange = vecNormalize([
    Math.sin(az) * east[0] + Math.cos(az) * north[0],
    Math.sin(az) * east[1] + Math.cos(az) * north[1],
    Math.sin(az) * east[2] + Math.cos(az) * north[2],
  ]);
  return [up, vecCross(downrange, up), downrange];
}

export class St124mPlatform {
  #axes: readonly [Vec3, Vec3, Vec3];
  #attitude: Quat = [1, 0, 0, 0];
  #velocity: Vec3 = [0, 0, 0];
  #rates: Vec3 = [0, 0, 0];

  constructor(targets: LaunchTargets) {
    this.#axes = st124mAxes(targets);
  }

  /**
   * Erect and align the platform for these launch targets, with its accelerometers at zero and
   * the vehicle at this attitude (body to inertial).
   */
  public align(targets: LaunchTargets, attitudeEci: Quat): void {
    this.#axes = st124mAxes(targets);
    this.#attitude = attitudeEci;
    this.#velocity = [0, 0, 0];
    this.#rates = [0, 0, 0];
  }

  /**
   * Sense the motion over `dtSec`, given the attitude (body to inertial) and body rates at its end
   * and the mean specific force on body axes during it.
   */
  public sense(dtSec: number, attitudeEci: Quat, ratesBody: Vec3, specificForceBody: Vec3): void {
    const before = this.#attitude;
    const same = before.reduce((sum, x, i) => sum + x * attitudeEci[i], 0) < 0 ? -1 : 1;
    const mean = quatNormalize(before.map((x, i) => x + same * attitudeEci[i]) as unknown as Quat);
    const force = quatRotateVec(mean, specificForceBody);
    this.#attitude = attitudeEci;
    this.#velocity = this.#velocity.map(
      (v, i) => v + vecDot(force, this.#axes[i]) * dtSec
    ) as unknown as Vec3;
    this.#rates = ratesBody;
  }

  /** What the instruments show now. */
  public read(): St124mReading {
    const attitudeEci = this.#attitude;
    const onPlatform = (v: Vec3): Vec3 =>
      this.#axes.map((axis) => vecDot(axis, v)) as unknown as Vec3;
    const nose = onPlatform(quatRotateVec(attitudeEci, [0, 0, 1]));
    const bodyX = onPlatform(quatRotateVec(attitudeEci, [1, 0, 0]));
    const pitch = Math.atan2(nose[2], nose[0]);
    const yaw = Math.asin(Math.max(-1, Math.min(1, nose[1])));
    const zeroRollX: Vec3 = [-Math.sin(pitch), 0, Math.cos(pitch)];
    const roll = Math.atan2(vecDot(bodyX, vecCross(nose, zeroRollX)), vecDot(bodyX, zeroRollX));
    return {
      gimbalAnglesRad: [
        step(pitch, GIMBAL_STEP_RAD),
        step(yaw, GIMBAL_STEP_RAD),
        step(roll, GIMBAL_STEP_RAD),
      ],
      velocityPulses: vecScale(this.#velocity, 1 / ST124M_PULSE_MPS).map(
        Math.trunc
      ) as unknown as Vec3,
      bodyRatesRadPerSec: this.#rates.map((w) => step(w, RATE_STEP_RADPS)) as unknown as Vec3,
    };
  }
}
