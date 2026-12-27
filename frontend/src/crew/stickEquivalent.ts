/** Expresses what the autopilot is commanding as a hand controller deflection. */

import type { DapAxisPhasePlane, DapPhasePlaneState, StickDeflection } from "../contracts";

function clampUnit(v: number): number {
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
