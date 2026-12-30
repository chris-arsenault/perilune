/**
 * Eagle's rendezvous radar: what it measures of Columbia's transponder, with its noise and limits.
 *
 * The antenna turns on two gimbals in front of the cabin. Shaft lifts the beam from body `+X`
 * toward `+Z`, trunnion swings it toward `+Y`.
 */

import { DEG_TO_RAD, MOON_RADIUS, type Quat, type Vec3 } from "../contracts";
import type { DeterministicNoiseRng } from "./sensors";
import {
  clamp,
  quatInvRotateVec,
  vecAddScaled,
  vecDot,
  vecNorm,
  vecScale,
  vecSub,
} from "./vecMath";

/** Transponder range: 400 nautical miles, and 80 ft at the near end (m). */
export const RR_MAX_RANGE_M = 740_800;
export const RR_MIN_RANGE_M = 24.4;
/** Antenna travel (rad). */
export const RR_SHAFT_LIMITS_RAD = [-70 * DEG_TO_RAD, 60 * DEG_TO_RAD] as const;
export const RR_TRUNNION_LIMIT_RAD = 55 * DEG_TO_RAD;

/** One-sigma errors: angle (rad), range (m, and as a fraction), range rate (m/s). */
export const RR_ANGLE_SIGMA_RAD = 1e-3;
export const RR_RANGE_SIGMA_M = 8;
export const RR_RANGE_SIGMA_FRACTION = 8e-4;
export const RR_RATE_SIGMA_MPS = 0.1;

export interface RadarTarget {
  readonly positionM: Vec3;
  readonly velocityMps: Vec3;
}

export interface RendezvousRadarReading {
  readonly rangeM: number;
  readonly rangeRateMps: number;
  readonly shaftRad: number;
  readonly trunnionRad: number;
}

/** Measure the target from Eagle on Moon-centred axes, or `null` when the radar cannot lock on. */
export function measureRendezvousRadar(
  eagle: RadarTarget & { readonly attitude: Quat },
  target: RadarTarget,
  noise: DeterministicNoiseRng | null
): RendezvousRadarReading | null {
  const offset = vecSub(target.positionM, eagle.positionM);
  const range = vecNorm(offset);
  if (range < RR_MIN_RANGE_M || range > RR_MAX_RANGE_M) return null;

  // The Moon in the way
  const along = clamp(-vecDot(eagle.positionM, offset) / (range * range), 0, 1);
  if (vecNorm(vecAddScaled(eagle.positionM, offset, along)) < MOON_RADIUS) return null;

  const [x, y, z] = quatInvRotateVec(eagle.attitude, vecScale(offset, 1 / range));
  const shaft = Math.atan2(z, x);
  const trunnion = Math.asin(clamp(y, -1, 1));
  const [low, high] = RR_SHAFT_LIMITS_RAD;
  if (shaft < low || shaft > high || Math.abs(trunnion) > RR_TRUNNION_LIMIT_RAD) return null;

  const jitter = (sigma: number): number => (noise ? sigma * noise.nextGaussian() : 0);
  return {
    rangeM: range + jitter(RR_RANGE_SIGMA_M + RR_RANGE_SIGMA_FRACTION * range),
    rangeRateMps:
      vecDot(vecSub(target.velocityMps, eagle.velocityMps), offset) / range +
      jitter(RR_RATE_SIGMA_MPS),
    shaftRad: shaft + jitter(RR_ANGLE_SIGMA_RAD),
    trunnionRad: trunnion + jitter(RR_ANGLE_SIGMA_RAD),
  };
}
