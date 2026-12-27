/** Adaptive AUTO time warp policy: cruise through quiet stretches, slow down for events. */

import type { GuidancePhase, VehicleState6Dof } from "../contracts";

/**
 * Compute adaptive AUTO time multiplier:
 * - Cruises at 8x during quiet P63 Braking intervals.
 * - Slows to 3x approaching Radar Acquisition and High Gate, 2x during Radar lock & P64 high approach.
 * - Slows to 1.5x for High Gate Pitchover (495..535 s).
 * - Drops to 1x during active alarms / 1202 / 1201 windows, below 1,000 m altitude, and through
 *   P65/P66 terminal descent, Contact Light, and P68 touchdown.
 */
export function computeAutoTimeScale(
  vehicle: VehicleState6Dof,
  phase: GuidancePhase,
  alarmCode: number | null,
  radarOverloadActive = false
): number {
  const t = vehicle.missionTimeSec;
  const alt = vehicle.altitudeM;

  if (
    alarmCode !== null ||
    radarOverloadActive ||
    vehicle.contactLight ||
    vehicle.touchdownStatus !== "IN_FLIGHT" ||
    phase === "P65_AUTO_LAND" ||
    phase === "P66_TERMINAL" ||
    phase === "P68_LANDED" ||
    phase === "ABORT" ||
    alt <= 1_000
  ) {
    return 1;
  }

  if ((t >= 310 && t <= 338) || (t >= 544 && t <= 566)) {
    return 1;
  }

  if (alt <= 1_200) {
    return Math.round((1 + (alt - 1_000) / 200) * 10) / 10;
  }

  if (t >= 495 && t <= 535) {
    return 1.5;
  }

  if (phase === "P64_APPROACH") {
    return 2;
  }

  if ((t >= 240 && t < 275) || (t >= 475 && t < 495) || (t > 338 && t <= 340)) {
    return 3;
  }

  if (t >= 275 && t < 310) {
    return 2;
  }

  if (t < 240 || (t > 340 && t < 475)) {
    return 8;
  }

  return 2;
}
