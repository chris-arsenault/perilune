/** Adaptive AUTO time warp policy: cruise through quiet stretches, slow down for events. */

import type { GuidancePhase, LaunchVehicleTelemetry, VehicleState6Dof } from "../contracts";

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

/**
 * Compute adaptive AUTO time multiplier for Apollo 11 Saturn V Launch:
 * - 1x at liftoff / tower clearance / roll program (T < 25 s), through Max-Q (T = 65..95 s),
 *   during S-IC IECO & staging (T = 132..172 s), interstage & LES jettison (T = 188..204 s),
 *   S-II CECO (T = 456..468 s), S-II/S-IVB staging (T = 540..560 s), and final SECO-1 orbital
 *   insertion (T >= 675 s or EARTH_ORBIT).
 * - 2x during early S-IC atmospheric ascent and post-staging settling.
 * - 4x..8x during steady vacuum S-II and S-IVB cruise burns.
 */
export function computeLaunchAutoTimeScale(
  vehicle: VehicleState6Dof,
  launch: LaunchVehicleTelemetry,
  phase: GuidancePhase,
  alarmCode: number | null = null
): number {
  const t = vehicle.missionTimeSec;

  if (
    alarmCode !== null ||
    phase === "PRE_LAUNCH" ||
    phase === "EARTH_ORBIT" ||
    launch.activeStage === 4 ||
    t < 25 ||
    (t >= 65 && t <= 95) ||
    (t >= 132 && t <= 172) ||
    (t >= 188 && t <= 204) ||
    (t >= 456 && t <= 468) ||
    (t >= 540 && t <= 560) ||
    t >= 675
  ) {
    return 1;
  }

  // Steady S-II vacuum cruise
  if (t > 215 && t < 448) {
    return 8;
  }

  // Steady late S-II & S-IVB vacuum burns
  if ((t > 475 && t < 532) || (t > 568 && t < 665)) {
    return 4;
  }

  // Atmospheric S-IC boost and transition ramps
  return 2;
}
