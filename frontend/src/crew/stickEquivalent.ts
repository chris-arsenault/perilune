/** Expresses what the autopilot is commanding as a hand controller deflection. */

import type { DapAxisPhasePlane, DapPhasePlaneState, StickDeflection } from "../contracts";

function clampUnit(v: number): number {
  if (!Number.isFinite(v) || v === 0) return 0;
  return Math.max(-1, Math.min(1, v));
}

function axisDeflection(plane: DapAxisPhasePlane): number {
  const { firing, angleErrorDeg, rateErrorDegPerSec } = plane.current;
  const errorTerm = clampUnit(angleErrorDeg / 12) * 0.45;
  const rateTerm = clampUnit(-rateErrorDegPerSec / 10) * 0.2;
  return clampUnit(firing * 0.55 + errorTerm + rateTerm);
}

export function dapEquivalentStick(dap: DapPhasePlaneState): StickDeflection {
  return {
    pitch: axisDeflection(dap.pitch),
    roll: axisDeflection(dap.roll),
    yaw: axisDeflection(dap.yaw),
  };
}

/**
 * Express TVC engine gimbal pitch/yaw deflections and DAP roll axis state as a normalized
 * hand-controller deflection mirror in `[-1, 1]` during `AUTO` powered flight.
 */
export function gimbalEquivalentStick(
  gimbalPitchRad: number,
  gimbalYawRad: number,
  gimbalMaxRad: number,
  dapRoll: DapAxisPhasePlane
): StickDeflection {
  const invMax = Number.isFinite(gimbalMaxRad) && gimbalMaxRad > 1e-9 ? 1 / gimbalMaxRad : 0;
  return {
    pitch: clampUnit(gimbalPitchRad * invMax),
    roll: axisDeflection(dapRoll),
    yaw: clampUnit(gimbalYawRad * invMax),
  };
}
