/** Adaptive AUTO time warp policy: cruise through quiet stretches, slow down for events. */

import type {
  AscentRendezvousTelemetry,
  CislunarTelemetry,
  GuidancePhase,
  LaunchVehicleTelemetry,
  MissionLegId,
  ReentryTelemetry,
  VehicleState6Dof,
} from "../contracts";
import { computeTimeToLoiIgnitionSec } from "./cislunarInterface";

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

/**
 * Compute adaptive AUTO time multiplier for Apollo 11 Cislunar & LOI (`CISLUNAR_LOI`):
 * - `1x` during alarms, TLI pre-ignition/ignition (`t < 30 s`), TLI cutoff (`vgo < 180 m/s`),
 *   TD&E docking, Lunar Orbit, LOI-1 pre-ignition/ignition (`tLoi <= 35 s`), and LOI cutoff (`vgo < 60 m/s`).
 * - `4x..8x` during mid-burn steady thrust (TLI & LOI-1).
 * - Smoothly ramps `64x -> 512x -> 4096x` across deep Translunar Coast, then decelerates
 *   `512x -> 64x -> 8x -> 1x` approaching Lunar SOI and LOI-1.
 */
export function computeCislunarAutoTimeScale(
  vehicle: VehicleState6Dof,
  cislunar: CislunarTelemetry,
  phase: GuidancePhase,
  alarmCode: number | null = null
): number {
  if (alarmCode !== null || phase === "TDE_DOCKING" || phase === "LUNAR_ORBIT") {
    return 1;
  }

  if (phase === "TLI_BURN") {
    if (!cislunar.engineIgnited || vehicle.missionTimeSec < 30 || cislunar.vgoMps < 180) {
      return 1;
    }
    if (cislunar.vgoMps < 550) {
      return 4;
    }
    return 8;
  }

  if (phase === "LOI_BURN") {
    const tLoi = computeTimeToLoiIgnitionSec(cislunar);
    if (!cislunar.engineIgnited) {
      if (tLoi !== null && tLoi > 120) return 8;
      if (tLoi !== null && tLoi > 40) return 4;
      return 1;
    }
    if (cislunar.burnDurationSec < 15 || cislunar.vgoMps < 60) {
      return 1;
    }
    return 4;
  }

  if (phase === "TRANSLUNAR_COAST") {
    const tLoi = computeTimeToLoiIgnitionSec(cislunar);
    if (tLoi !== null) {
      if (tLoi <= 180) return 1;
      if (tLoi <= 300) return 8;
      if (tLoi <= 7_200) return 64;
      if (tLoi <= 54_000 || cislunar.moonDistanceM <= 90_000_000) return 512;
    }
    if (cislunar.earthDistanceM < 30_000_000) return 64;
    if (cislunar.earthDistanceM < 90_000_000) return 512;
    return 4096;
  }

  return 1;
}

/**
 * Compute adaptive AUTO time multiplier for Apollo 11 Stage 4 Lunar Ascent & Rendezvous:
 * - `SURFACE_STAY`: brief viewing hold at `1x` right after touchdown/load, ramps smoothly up to
 *   `256x` across the lunar stay, and slows cleanly back to `1x` 25 s before the dynamic liftoff window.
 * - `ASCENT_BURN`: `1x` at staging/liftoff and near cutoff, `2x`–`4x` during steady mid-burn climb.
 * - `ASCENT_ORBIT`: ramps smoothly up to `128x`–`256x` between CSI, CDH, TPI, and TPF, slowing
 *   cleanly back to `1x` well ahead of every burn.
 * - Active orbital burns (`CSI_BURN`, `CDH_BURN`, `TPI_BURN`, `TPF_BRAKING`) and `LUNAR_DOCKING` /
 *   `DOCKED_LUNAR_ORBIT`: `1x`.
 */
export function computeAscentAutoTimeScale(
  ascent: AscentRendezvousTelemetry,
  phase: GuidancePhase,
  alarmCode: number | null = null,
  surfaceStayElapsedSec = 0,
  timeToNextEventSec: number | null = null,
  ascentCoastElapsedSec = 0
): number {
  if (
    alarmCode !== null ||
    phase === "CSI_BURN" ||
    phase === "CDH_BURN" ||
    phase === "TPI_BURN" ||
    phase === "TPF_BRAKING" ||
    phase === "LUNAR_DOCKING" ||
    phase === "DOCKED_LUNAR_ORBIT"
  ) {
    return 1;
  }

  const eta = timeToNextEventSec ?? ascent.nextManeuverEtaSec;

  if (phase === "SURFACE_STAY") {
    if (eta === null || eta <= 25) return 1;
    if (surfaceStayElapsedSec < 8) return 1;
    if (eta <= 90) return 32;
    if (eta <= 300) return 64;
    if (eta <= 7_200) return 256;
    return 1_024;
  }

  if (phase === "ASCENT_BURN") {
    if (!ascent.apsIgnited || ascent.burnElapsedSec < 20 || ascent.timeToCutoffSec <= 25) {
      return 1;
    }
    if (ascent.burnElapsedSec >= 35 && ascent.timeToCutoffSec > 45) {
      return 4;
    }
    return 2;
  }

  if (phase === "ASCENT_ORBIT") {
    if (ascent.activeManeuver !== "NONE") return 1;
    if (ascentCoastElapsedSec < 8) return 1;
    if (eta === null || eta <= 30) return 1;
    if (eta <= 120) return 32;
    if (eta <= 400) return 64;
    if (eta <= 1_200) return 128;
    return 256;
  }

  return 1;
}

/**
 * Compute adaptive AUTO time multiplier for Apollo 11 Stage 5: TEI, Reentry & Splashdown (`RETURN`):
 * - Holds `1x` for the first `8 s` of coast legs so `AutomatedCrew` completes `V37E`/`V16` DSKY
 *   keystrokes cleanly before higher warp engages.
 * - `LM_JETTISON`, `TEI_BURN`, `MCC_RETURN_BURN`, `SM_JETTISON`: `1x`–`4x` (ramping up during
 *   long lunar-orbit wait > 300 s after continuous `ASCENT -> RETURN` handoff, then dropping back
 *   to `4x -> 1x` well ahead of TEI ignition).
 * - `TRANSEARTH_COAST`: ramps smoothly up to `4096x`, decelerating well ahead of `MCC_RETURN_BURN`
 *   and `SM_JETTISON`.
 * - `ENTRY_INTERFACE`, `ENTRY_PLASMA`, `DROGUE_DEPLOY`, `MAIN_CHUTES`, `SPLASHDOWN`: clamped to
 *   `<= 16x`, holding `1x` at Entry Interface, peak heating/blackout, drogue deploy, main chutes
 *   inflation, final splashdown approach, and splashdown.
 */
export function computeReentryAutoTimeScale(
  reentry: ReentryTelemetry,
  phase: GuidancePhase,
  alarmCode: number | null = null,
  returnCoastElapsedSec = 0,
  timeToNextEventSec: number | null = null
): number {
  if (alarmCode !== null || phase === "SPLASHDOWN" || reentry.splashedDown) {
    return 1;
  }

  if ((phase === "TEI_BURN" || phase === "MCC_RETURN_BURN") && !reentry.spsIgnited) {
    // The crew keys the burn in, then the ship turns and waits for ignition.
    if (timeToNextEventSec === null || timeToNextEventSec <= 30) return 1;
    return timeToNextEventSec <= 120 ? 4 : 8;
  }

  if (phase === "MCC_RETURN_BURN") {
    return 1;
  }

  if (phase === "TEI_BURN") {
    if (!reentry.spsIgnited || reentry.teiBurnTimeRemSec <= 15 || reentry.teiVgoMps <= 80) {
      return 1;
    }
    return 4;
  }

  if (phase === "LM_JETTISON") {
    if (returnCoastElapsedSec < 8 || timeToNextEventSec === null || timeToNextEventSec <= 30) {
      return 1;
    }
    if (timeToNextEventSec <= 300) return 4;
    if (timeToNextEventSec <= 1_200) return 64;
    if (timeToNextEventSec <= 7_200) return 128;
    return 1_024;
  }

  if (phase === "SM_JETTISON") {
    if (returnCoastElapsedSec < 8 || timeToNextEventSec === null || timeToNextEventSec <= 45) {
      return 1;
    }
    if (timeToNextEventSec <= 180) return 2;
    return 4;
  }

  if (phase === "TRANSEARTH_COAST") {
    if (returnCoastElapsedSec < 8) return 1;
    if (timeToNextEventSec !== null) {
      if (timeToNextEventSec <= 180) return 1;
      if (timeToNextEventSec <= 600) return 8;
      if (timeToNextEventSec <= 3_600) return 64;
      if (timeToNextEventSec <= 18_000) return 512;
    }
    if (reentry.earthDistanceM < 25_000_000) return 64;
    if (reentry.earthDistanceM < 90_000_000) return 512;
    return 4096;
  }

  // Atmospheric Entry & Recovery phases (strictly clamped <= 16x)
  if (phase === "ENTRY_INTERFACE") {
    return 1;
  }

  if (phase === "ENTRY_PLASMA") {
    if (
      returnCoastElapsedSec < 8 ||
      reentry.commBlackout ||
      reentry.gLoad >= 1.5 ||
      reentry.heatFluxWcm2 >= 15 ||
      reentry.earthAltitudeM <= 12_000
    ) {
      return 1;
    }
    return 4;
  }

  if (phase === "DROGUE_DEPLOY") {
    if (reentry.drogueDeployFrac < 0.99 || reentry.earthAltitudeM <= 4_000) {
      return 1;
    }
    return 2;
  }

  if (phase === "MAIN_CHUTES") {
    if (reentry.mainChutesDeployFrac < 0.99 || reentry.earthAltitudeM <= 600) {
      return 1;
    }
    return 4;
  }

  return 1;
}

/** Input parameters for multi-leg continuous Apollo 11 adaptive AUTO time warp. */
export interface ContinuousAutoTimeScaleInput {
  readonly activeLeg: MissionLegId;
  readonly vehicle: VehicleState6Dof;
  readonly phase: GuidancePhase;
  readonly alarmCode: number | null;
  readonly launch?: LaunchVehicleTelemetry;
  readonly cislunar?: CislunarTelemetry;
  readonly ascent?: AscentRendezvousTelemetry;
  readonly reentry?: ReentryTelemetry;
  readonly radarOverloadActive?: boolean;
  /** Elapsed time since PDI during Leg 3 (`DESCENT`, s). */
  readonly descentElapsedSec?: number;
  /** Elapsed time in `SURFACE_STAY` during Leg 4 (`ASCENT`, s). */
  readonly surfaceStayElapsedSec?: number;
  /** Elapsed time in the current orbital coast during Leg 4 (`ASCENT_ORBIT`, s). */
  readonly ascentCoastElapsedSec?: number;
  /** Elapsed time in Earth Parking Orbit (`EARTH_ORBIT` coast) during Leg 2 (`CISLUNAR`, s). */
  readonly epoCoastElapsedSec?: number;
  /** Elapsed time in the current coast/entry leg during Leg 5 (`RETURN`, s). */
  readonly returnCoastElapsedSec?: number;
  /** Remaining time to next upcoming maneuver/event window (TLI, MCC-2, LOI-2, Undocking, DOI, PDI, Liftoff, CSI/CDH/TPI/TPF, s). */
  readonly timeToNextEventSec?: number | null;
  /** True when the DOI DPS engine is actively burning (holds `1x` during burn, ramps up during 59 min transfer coast). */
  readonly doiBurnActive?: boolean;
}

/**
 * Compute adaptive AUTO time multiplier smoothly across the entire ~102-hour continuous
 * Apollo 11 mission (`LAUNCH` -> EPO Coast -> TLI -> TD&E -> Translunar Coast / MCC-2 ->
 * LOI-1/2 -> LM Undocking -> DOI -> Powered Descent -> Statio Tranquillitatis):
 * - Drops to `1x` well ahead of every critical event so no maneuver is ever skipped or overshot.
 * - Cruises smoothly at `64x`–`4096x` across EPO coast, 73h Translunar Coast, Lunar Orbit, and DOI->PDI coast.
 */
export function computeContinuousAutoTimeScale(input: ContinuousAutoTimeScaleInput): number {
  const { activeLeg, vehicle, phase, alarmCode } = input;

  if (alarmCode !== null) {
    return 1;
  }

  if (activeLeg === "LAUNCH" && input.launch) {
    return computeLaunchAutoTimeScale(vehicle, input.launch, phase, alarmCode);
  }

  if (activeLeg === "DESCENT") {
    const descentVeh: VehicleState6Dof =
      input.descentElapsedSec !== undefined
        ? { ...vehicle, missionTimeSec: Math.max(0, input.descentElapsedSec) }
        : vehicle;
    return computeAutoTimeScale(descentVeh, phase, alarmCode, input.radarOverloadActive ?? false);
  }

  if (activeLeg === "ASCENT" && input.ascent) {
    return computeAscentAutoTimeScale(
      input.ascent,
      phase,
      alarmCode,
      input.surfaceStayElapsedSec ?? 0,
      input.timeToNextEventSec ?? null,
      input.ascentCoastElapsedSec ?? 0
    );
  }

  if (activeLeg === "RETURN" && input.reentry) {
    return computeReentryAutoTimeScale(
      input.reentry,
      phase,
      alarmCode,
      input.returnCoastElapsedSec ?? 0,
      input.timeToNextEventSec ?? null
    );
  }

  // Leg 2: CISLUNAR (EPO Coast, TLI, TD&E, Translunar Coast, MCC-2, LOI-1/2, Lunar Orbit, LM Undocking, DOI)
  const tEvent = input.timeToNextEventSec ?? null;
  const c = input.cislunar;

  if (phase === "EARTH_ORBIT") {
    // EPO coast waiting for dynamic TLI ignition window:
    // gentle 1x (8 s hold) -> 8x (8..24 s) -> 32x (24..120 s) -> 64x cap,
    // decelerating 32x -> 8x -> 1x approaching TLI ignition
    if (tEvent === null || tEvent <= 45) return 1;
    const epoElapsed = input.epoCoastElapsedSec ?? vehicle.missionTimeSec;
    if (epoElapsed < 8) return 1;
    if (tEvent <= 180 || epoElapsed < 24) return 8;
    if (tEvent <= 600 || epoElapsed < 120) return 32;
    return 64;
  }

  if (phase === "TDE_DOCKING" || phase === "MCC_BURN") {
    return 1;
  }

  if (phase === "LM_UNDOCKING") {
    return tEvent === null || tEvent <= 20 ? 1 : 8;
  }

  if (phase === "DOI_BURN") {
    if (input.doiBurnActive || tEvent === null) return 1;
    // Post-DOI 59-minute transfer ellipse coast to PDI perilune
    if (tEvent <= 75) return 1;
    if (tEvent <= 240) return 8;
    if (tEvent <= 720) return 32;
    return 128;
  }

  if (phase === "LUNAR_ORBIT") {
    // Coasting in lunar orbit toward LOI-2 perilune or LM Undocking / DOI window
    if (tEvent === null || tEvent <= 60) return 1;
    if (tEvent <= 240) return 8;
    if (tEvent <= 1_200) return 64;
    if (tEvent <= 7_200) return 128;
    return 1_024;
  }

  if (phase === "TRANSLUNAR_COAST" && c) {
    const tLoi = computeTimeToLoiIgnitionSec(c);
    let minHorizon: number | null = tLoi;
    if (tEvent !== null && (minHorizon === null || tEvent < minHorizon)) {
      minHorizon = tEvent;
    }
    if (minHorizon !== null) {
      if (minHorizon <= 180) return 1;
      if (minHorizon <= 360) return 8;
      if (minHorizon <= 3_600) return 64;
      if (minHorizon <= 18_000 || c.moonDistanceM <= 90_000_000) return 512;
    }
    if (c.earthDistanceM < 30_000_000) return 64;
    if (c.earthDistanceM < 90_000_000) return 512;
    return 4096;
  }

  if (c) {
    return computeCislunarAutoTimeScale(vehicle, c, phase, alarmCode);
  }

  return 1;
}
