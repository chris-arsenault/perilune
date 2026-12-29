/**
 * Pure orbital timing & lead-angle geometry engine for Perilune's
 * interactive Launch & TLI Window Explorer.
 *
 * Models Earth's rotation under KSC Pad 39A, Tranquility Base low-Sun lighting,
 * Earth Parking Orbit (~88.2 min) checkout loops, and the 3-day (~39.5 deg)
 * translunar lead-angle intercept into the Moon's 66,183 km Sphere of Influence.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import {
  APOLLO11_PARKING_ORBIT_ALT_M,
  DEG_TO_RAD,
  EARTH_MOON_DISTANCE_M,
  EARTH_MU,
  EARTH_OMEGA,
  EARTH_RADIUS,
  KSC_LC39A_FRAME,
  LUNAR_SOI_RADIUS_M,
  MOON_ORBIT_OMEGA_RAD_S,
  RAD_TO_DEG,
  type ObservatorySnapshot,
} from "../../contracts";
import { formatGet, safeFinite } from "../format";

/** Nominal translunar coast duration from TLI burnout to lunar arrival (~3 days, s). */
export const NOMINAL_TRANSLUNAR_COAST_SEC = 72 * 3600;

/** Keplerian Earth Parking Orbit period at 185.2 km altitude (~5,292 s ≈ 88.2 min). */
export const EPO_ORBITAL_PERIOD_SEC =
  2 * Math.PI * Math.sqrt((EARTH_RADIUS + APOLLO11_PARKING_ORBIT_ALT_M) ** 3 / EARTH_MU);

/** Circular orbital velocity in 185.2 km Earth Parking Orbit (~7,793 m/s). */
export const EPO_CIRCULAR_SPEED_MPS = Math.sqrt(
  EARTH_MU / (EARTH_RADIUS + APOLLO11_PARKING_ORBIT_ALT_M)
);

/** Earth sidereal rotation rate in degrees per hour (~15.041 deg/hr). */
export const EARTH_ROTATION_DEG_PER_HR = EARTH_OMEGA * RAD_TO_DEG * 3600;

/** Lunar orbital motion rate in degrees per day (~13.18 deg/day). */
export const MOON_ORBIT_DEG_PER_DAY = MOON_ORBIT_OMEGA_RAD_S * RAD_TO_DEG * 86_400;

/** Angular distance the Moon travels along its orbit during a 3-day translunar coast (~39.5 deg). */
export const MOON_LEAD_ANGLE_NOMINAL_DEG =
  MOON_ORBIT_OMEGA_RAD_S * RAD_TO_DEG * NOMINAL_TRANSLUNAR_COAST_SEC;

/** Lunar synodic solar elevation drift rate at Tranquility Base (~0.508 deg/hr). */
export const LUNAR_SUN_RATE_DEG_PER_HR = 360 / (29.530588 * 24);

/** Apollo 11 Tranquility Base acceptable landing Sun elevation band (deg). */
export const TRANQUILITY_SUN_MIN_DEG = 5.0;
export const TRANQUILITY_SUN_MAX_DEG = 14.0;
export const TRANQUILITY_SUN_NOMINAL_DEG = 10.0;

/** Lunar Sphere of Influence radius in kilometers (~66,183 km). */
export const LUNAR_SOI_RADIUS_KM = LUNAR_SOI_RADIUS_M / 1000;

/** User slider inputs for the Launch & TLI Window Explorer. */
export interface LaunchWindowLabInput {
  /** Launch delay relative to optimal KSC LC-39A planar/lighting window (hours, e.g. -12..+12). */
  readonly padDelayHours: number;
  /** Number of Earth Parking Orbit revolutions before TLI ignition (e.g. 0.5..4.0; Apollo 11 ≈ 1.5). */
  readonly parkingOrbits: number;
  /**
   * Chosen TLI aim lead angle ahead of the Moon's position at TLI ignition (deg).
   * `0 deg` aims directly at where the Moon is NOW (misses behind!);
   * `~39.5 deg` leads the Moon to where it will be 3 days later (captures into SOI!).
   */
  readonly tliBurnAngleDeg: number;
}

/** Outcome classification for the TLI trajectory intercept. */
export type TliInterceptOutcome = "CAPTURE_NOMINAL" | "CAPTURE_MARGINAL" | "MISS_DEEP_SPACE";

/** Complete geometric, lighting, and intercept solution for the Launch & TLI Window Explorer. */
export interface LaunchWindowLabResult {
  readonly padDelayHours: number;
  readonly parkingOrbits: number;
  readonly tliBurnAngleDeg: number;
  /** Time spent coasting in Earth Parking Orbit before TLI (minutes). */
  readonly epoDurationMin: number;
  /** True when at least 1 full parking orbit was completed for S-IVB/spacecraft checkout. */
  readonly epoCheckoutComplete: boolean;
  /** KSC Pad 39A rotation offset since nominal epoch (deg). */
  readonly kscRotationDeg: number;
  /** Minimum angular offset from the nearest Moon orbital plane crossing (~2 crossings/day, deg). */
  readonly padPlaneOffsetDeg: number;
  /** Extra orbital plane-change delta-V penalty if launching out of plane (m/s). */
  readonly planeChangePenaltyMps: number;
  /** True when pad launch timing is within the ±18° launch-plane window (~±1.2 hr of crossing). */
  readonly inLaunchPlaneWindow: boolean;
  /** Sun elevation angle above Tranquility Base horizon at landing (deg). */
  readonly tranquilitySunElevationDeg: number;
  /** True when Tranquility Base Sun elevation falls inside the 5°–14° shadow-relief band. */
  readonly inSunLightingWindow: boolean;
  /** Moon's inertial orbital angle at TLI ignition (deg in `[0, 360)`). */
  readonly moonAngleAtTliDeg: number;
  /** Moon's future inertial orbital angle 3 days later at arrival (deg in `[0, 360)`). */
  readonly moonAngleAtArrivalDeg: number;
  /** Spacecraft's arrival angle at lunar orbital distance (deg in `[0, 360)`). */
  readonly spacecraftArrivalAngleDeg: number;
  /** Exact required lead angle ahead of the Moon at TLI (~39.5 deg). */
  readonly requiredLeadAngleDeg: number;
  /** Signed angular miss `spacecraftArrival - moonArrival` (deg; negative = arrives behind Moon). */
  readonly angularErrorDeg: number;
  /** Closest-approach miss distance at lunar distance (km). */
  readonly missDistanceKm: number;
  /** True when `missDistanceKm < LUNAR_SOI_RADIUS_KM` (~66,183 km). */
  readonly capturesLunarSoi: boolean;
  readonly outcome: TliInterceptOutcome;
  readonly explanation: string;
}

/** Status of one dynamically solved Apollo 11 maneuver window from live simulation telemetry. */
export type SolvedWindowState = "PENDING" | "UPCOMING" | "OPEN_NOW" | "COMPLETE";

/** Single dynamically solved window entry extracted from `ObservatorySnapshot.mission`. */
export interface LiveWindowEntry {
  readonly id: "tli" | "doi" | "ascent" | "tei";
  readonly label: string;
  readonly targetGetSec: number | null;
  readonly countdownSec: number | null;
  readonly countdownLabel: string;
  readonly state: SolvedWindowState;
  readonly detail: string;
}

/** Aggregate live window readout for the Launch Window Lab and whiteboard panel. */
export interface LiveWindowStatusSummary {
  readonly missionElapsedSec: number;
  readonly missionGetLabel: string;
  readonly continuousMission: boolean;
  readonly nextActiveWindow: LiveWindowEntry | null;
  readonly windows: readonly LiveWindowEntry[];
}

function wrapDeg360(deg: number): number {
  const clean = safeFinite(deg, 0);
  return ((clean % 360) + 360) % 360;
}

function shortestSignedAngleDeg(fromDeg: number, toDeg: number): number {
  const diff = ((fromDeg - toDeg + 540) % 360) - 180;
  return diff;
}

function formatWindowCountdown(countdownSec: number | null, state: SolvedWindowState): string {
  if (state === "PENDING" || countdownSec === null || !Number.isFinite(countdownSec)) {
    return "PENDING";
  }
  if (state === "COMPLETE") {
    return "COMPLETE";
  }
  if (state === "OPEN_NOW") {
    return "OPEN NOW";
  }
  const totalSec = Math.max(0, Math.round(countdownSec));
  const hrs = Math.floor(totalSec / 3600);
  const mins = Math.floor((totalSec % 3600) / 60);
  const secs = totalSec % 60;
  if (hrs > 0) {
    return `T-${hrs}h ${String(mins).padStart(2, "0")}m`;
  }
  return `T-${String(mins).padStart(2, "0")}:${String(secs).padStart(2, "0")}`;
}

/**
 * Evaluate Earth launch-plane timing, Tranquility Base Sun lighting, EPO checkout,
 * and 3-day TLI lead-angle intercept geometry for the Launch & TLI Window Explorer.
 */
export function computeLaunchWindowLab(input: LaunchWindowLabInput): LaunchWindowLabResult {
  const padDelayHours = safeFinite(input.padDelayHours, 0);
  const parkingOrbits = Math.max(0, safeFinite(input.parkingOrbits, 1.5));
  const tliBurnAngleDeg = safeFinite(input.tliBurnAngleDeg, MOON_LEAD_ANGLE_NOMINAL_DEG);

  // 1. Earth rotation & KSC LC-39A orbital-plane crossings (~2 crossings every 24h sidereal day)
  const kscRotationDeg = padDelayHours * EARTH_ROTATION_DEG_PER_HR;
  const mod180 = ((kscRotationDeg % 180) + 180) % 180;
  const rawCrossingErrorDeg = Math.min(mod180, 180 - mod180);
  // Out-of-plane inclination angle scales with KSC latitude (~28.6 deg) * sin(rotational offset)
  const kscLatRad = KSC_LC39A_FRAME.latDeg * DEG_TO_RAD;
  const padPlaneOffsetDeg =
    Math.asin(Math.min(1, Math.sin(kscLatRad) * Math.sin(rawCrossingErrorDeg * DEG_TO_RAD))) *
    RAD_TO_DEG;
  const planeChangePenaltyMps =
    2 * EPO_CIRCULAR_SPEED_MPS * Math.sin((padPlaneOffsetDeg * DEG_TO_RAD) / 2);
  const inLaunchPlaneWindow = rawCrossingErrorDeg <= 18.0;

  // 2. Tranquility Base low-Sun lighting angle at landing
  const tranquilitySunElevationDeg =
    TRANQUILITY_SUN_NOMINAL_DEG + padDelayHours * LUNAR_SUN_RATE_DEG_PER_HR;
  const inSunLightingWindow =
    tranquilitySunElevationDeg >= TRANQUILITY_SUN_MIN_DEG &&
    tranquilitySunElevationDeg <= TRANQUILITY_SUN_MAX_DEG;

  // 3. Earth Parking Orbit & Moon motion over launch delay + EPO + 3-day coast
  const epoDurationSec = parkingOrbits * EPO_ORBITAL_PERIOD_SEC;
  const epoDurationMin = epoDurationSec / 60;
  const epoCheckoutComplete = parkingOrbits >= 1.0;

  const tTliSec = padDelayHours * 3600 + epoDurationSec;
  const moonDegPerSec = MOON_ORBIT_OMEGA_RAD_S * RAD_TO_DEG;
  const moonAngleAtTliDeg = wrapDeg360(moonDegPerSec * tTliSec);
  const requiredLeadAngleDeg = MOON_LEAD_ANGLE_NOMINAL_DEG;
  const moonAngleAtArrivalDeg = wrapDeg360(moonAngleAtTliDeg + requiredLeadAngleDeg);
  const spacecraftArrivalAngleDeg = wrapDeg360(moonAngleAtTliDeg + tliBurnAngleDeg);

  // 4. Closest-approach chord distance at lunar orbital radius (384,400 km)
  const angularErrorDeg = shortestSignedAngleDeg(spacecraftArrivalAngleDeg, moonAngleAtArrivalDeg);
  const earthMoonKm = EARTH_MOON_DISTANCE_M / 1000;
  const missDistanceKm = 2 * earthMoonKm * Math.sin((Math.abs(angularErrorDeg) * DEG_TO_RAD) / 2);
  const capturesLunarSoi = missDistanceKm < LUNAR_SOI_RADIUS_KM;

  let outcome: TliInterceptOutcome;
  if (missDistanceKm <= 15_000) {
    outcome = "CAPTURE_NOMINAL";
  } else if (capturesLunarSoi) {
    outcome = "CAPTURE_MARGINAL";
  } else {
    outcome = "MISS_DEEP_SPACE";
  }

  const reasons: string[] = [];
  if (outcome === "CAPTURE_NOMINAL") {
    reasons.push(
      `Direct lunar intercept! Leading the Moon by ${tliBurnAngleDeg.toFixed(1)}° meets it 3 days later within ${Math.round(missDistanceKm).toLocaleString("en-US")} km (inside the 66,183 km Lunar SOI).`
    );
  } else if (outcome === "CAPTURE_MARGINAL") {
    reasons.push(
      `Marginal SOI entry (${Math.round(missDistanceKm).toLocaleString("en-US")} km miss) — needs a larger MCC-2 midcourse trim to dial in a 110 km perilune.`
    );
  } else {
    const direction = angularErrorDeg < 0 ? "behind" : "ahead of";
    reasons.push(
      `Missed into deep space by ${Math.round(missDistanceKm).toLocaleString("en-US")} km! Spacecraft arrives ${Math.abs(angularErrorDeg).toFixed(1)}° ${direction} the Moon — aim ~${requiredLeadAngleDeg.toFixed(1)}° ahead of its TLI position.`
    );
  }

  if (!inLaunchPlaneWindow) {
    reasons.push(
      `Pad launch is ${rawCrossingErrorDeg.toFixed(0)}° off the lunar plane crossing (+${Math.round(planeChangePenaltyMps)} m/s plane-change penalty).`
    );
  }
  if (!inSunLightingWindow) {
    reasons.push(
      tranquilitySunElevationDeg < TRANQUILITY_SUN_MIN_DEG
        ? `Tranquility Base is too dark (${tranquilitySunElevationDeg.toFixed(1)}° Sun < 5° minimum).`
        : `Tranquility Base Sun is too high (${tranquilitySunElevationDeg.toFixed(1)}° > 14° max) — craters lose shadow relief.`
    );
  }
  if (!epoCheckoutComplete) {
    reasons.push("Under 1 parking orbit leaves too little time for S-IVB restart checkout.");
  }

  return {
    padDelayHours,
    parkingOrbits,
    tliBurnAngleDeg,
    epoDurationMin,
    epoCheckoutComplete,
    kscRotationDeg,
    padPlaneOffsetDeg,
    planeChangePenaltyMps,
    inLaunchPlaneWindow,
    tranquilitySunElevationDeg,
    inSunLightingWindow,
    moonAngleAtTliDeg,
    moonAngleAtArrivalDeg,
    spacecraftArrivalAngleDeg,
    requiredLeadAngleDeg,
    angularErrorDeg,
    missDistanceKm,
    capturesLunarSoi,
    outcome,
    explanation: reasons.join(" "),
  };
}

function finiteOrNull(value: number | null | undefined): number | null {
  return typeof value === "number" && Number.isFinite(value) ? value : null;
}

/**
 * Extract all four dynamically solved Apollo 11 maneuver windows (`TLI`, `DOI`,
 * `Lunar Ascent`, `TEI`) and their live countdowns from an `ObservatorySnapshot`.
 */
export function extractLiveWindowStatus(
  snapshot: ObservatorySnapshot | null
): LiveWindowStatusSummary {
  const mission = snapshot?.mission;
  const nowSec = safeFinite(mission?.missionElapsedSec ?? snapshot?.vehicle.getSec ?? 0, 0);

  const specs: readonly {
    id: LiveWindowEntry["id"];
    label: string;
    targetGetSec: number | null;
    detail: string;
  }[] = [
    {
      id: "tli",
      label: "Trans-Lunar Injection (TLI)",
      targetGetSec: finiteOrNull(mission?.tliWindowSec),
      detail: "S-IVB J-2 restart in Earth Parking Orbit to lead the moving Moon by ~3 days",
    },
    {
      id: "doi",
      label: "Descent Orbit Insertion (DOI)",
      targetGetSec: finiteOrNull(mission?.doiWindowSec),
      detail: "LM-5 DPS retrograde burn on lunar far side to lower perilune to 15.2 km",
    },
    {
      id: "ascent",
      label: "Lunar Surface Ascent Window",
      targetGetSec: finiteOrNull(mission?.ascentWindowSec),
      detail: "Liftoff from Tranquility Base timed to CSM-107 Columbia's overhead pass",
    },
    {
      id: "tei",
      label: "Far-Side Trans-Earth Injection (TEI)",
      targetGetSec: finiteOrNull(mission?.teiWindowSec),
      detail: "CSM-107 SPS lunar escape timed to hit Earth's -6.48° Pacific entry corridor",
    },
  ];

  const windows: LiveWindowEntry[] = specs.map((spec) => {
    if (spec.targetGetSec === null) {
      return {
        id: spec.id,
        label: spec.label,
        targetGetSec: null,
        countdownSec: null,
        countdownLabel: "PENDING",
        state: "PENDING",
        detail: spec.detail,
      };
    }
    const delta = spec.targetGetSec - nowSec;
    const state: SolvedWindowState =
      delta <= -10 ? "COMPLETE" : delta <= 0 ? "OPEN_NOW" : "UPCOMING";
    return {
      id: spec.id,
      label: spec.label,
      targetGetSec: spec.targetGetSec,
      countdownSec: delta,
      countdownLabel: formatWindowCountdown(delta, state),
      state,
      detail: spec.detail,
    };
  });

  const nextActiveWindow =
    windows.find((w) => w.state === "OPEN_NOW" || w.state === "UPCOMING") ?? null;

  return {
    missionElapsedSec: nowSec,
    missionGetLabel: formatGet(nowSec),
    continuousMission: Boolean(mission?.continuousMission),
    nextActiveWindow,
    windows,
  };
}
