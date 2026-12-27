/**
 * Pure orbital mechanics, propulsion, and target-range telemetry computation
 * for Perilune's Kerbal-style Flight Stats HUD.
 *
 * Coordinate & Physical Conventions (strict SI units):
 * - Vehicle position `pos = [x, y, z]` is in Local Statio Tranquillitatis ENU (m),
 *   where Moon center is at `[0, 0, -MOON_RADIUS]`.
 * - Selenocentric radius vector: `r_moon = [x, y, z + MOON_RADIUS]` (m).
 * - Lunar North spin pole in ENU: `k_pole = [0, cos(lat), sin(lat)]`.
 * - Lunar angular velocity vector: `Omega = MOON_OMEGA * k_pole` (rad / s).
 * - Selenocentric inertial velocity: `v_inertial = v_enu + Omega × r_moon` (m / s).
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import {
  DEG_TO_RAD,
  MOON_MU,
  MOON_OMEGA,
  MOON_RADIUS,
  RAD_TO_DEG,
  STANDARD_G0,
  TRANQUILITY_LAT_DEG,
  ZERO_VEC3,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";

/** High-level orbital trajectory regime for HUD display. */
export type OrbitRegime = "ORBITAL" | "SUBORBITAL" | "ESCAPE" | "SURFACE";

/** Computed flight, propulsion, target, and Keplerian orbital telemetry. */
export interface OrbitalFlightStats {
  /** Total surface-relative ENU speed `||v_enu||` (m / s). */
  surfaceSpeedMps: number;
  /** Total Moon-centered inertial speed `||v_enu + Omega × r||` (m / s). */
  inertialSpeedMps: number;
  /** Radial vertical speed (m / s; negative = descending). */
  verticalSpeedMps: number;
  /** Horizontal surface speed (m / s). */
  horizontalSpeedMps: number;
  /** Terrain altitude above local lunar surface (m). */
  altitudeM: number;
  /** Exact horizontal distance from vehicle to target site `hypot(dx, dy)` (m). */
  targetDistanceM: number;
  /** Compass bearing from vehicle to target site (deg clockwise from North, `[0, 360)`). */
  targetBearingDeg: number;
  /** 8-point cardinal direction from vehicle to target (`"N"`, `"NE"`, ..., `"W"`, `"NW"`). */
  targetCardinal: string;
  /** Active DPS thrust magnitude (N). */
  thrustN: number;
  /** Active DPS thrust magnitude (kN). */
  thrustKn: number;
  /** Local lunar gravitational acceleration `MOON_MU / r^2` (m / s^2). */
  localGravityMps2: number;
  /** Live lunar Thrust-to-Weight Ratio `thrustN / (totalMassKg * g_local)`. */
  lunarTwr: number;
  /** Usable DPS propellant remaining percentage (`0..100`). */
  dpsPropellantPct: number;
  /** Remaining usable DPS Tsiolkovsky delta-V `Isp * g0 * ln(m_total / m_burnout)` (m / s). */
  remainingDeltaVMps: number;
  /** Classified orbital regime. */
  orbitRegime: OrbitRegime;
  /** Specific orbital mechanical energy `v^2 / 2 - mu / r` (m^2 / s^2). */
  specificEnergyM2PerS2: number;
  /** Semi-major axis `a = -mu / (2 * eps)` (m), or `null` if parabolic / surface. */
  semiMajorAxisM: number | null;
  /** Orbital eccentricity `e >= 0`, or `null` if surface. */
  eccentricity: number | null;
  /** Apoapsis altitude above `MOON_RADIUS`: `a * (1 + e) - R_moon` (m), or `null` if escape / surface. */
  apoapsisM: number | null;
  /** Periapsis altitude above `MOON_RADIUS`: `a * (1 - e) - R_moon` (m), or `null` if surface. */
  periapsisM: number | null;
  /** Orbital inclination relative to lunar spin pole (deg in `[0, 180]`), or `null` if surface / pure vertical. */
  inclinationDeg: number | null;
  /** True when inclination > 90 deg (retrograde / westward lunar orbit). */
  isRetrograde: boolean;
  /** True when vehicle is landed / resting on the lunar surface. */
  isSurface: boolean;
  /** True when airborne with periapsis below the mean lunar surface. */
  isSuborbital: boolean;
}

const SITE_LAT_RAD = TRANQUILITY_LAT_DEG * DEG_TO_RAD;

/** Unit vector along the Moon's North spin axis in Tranquility Base ENU. */
const POLE_Y = Math.cos(SITE_LAT_RAD);
const POLE_Z = Math.sin(SITE_LAT_RAD);

/** Lunar sidereal angular velocity components `[0, Omega_y, Omega_z]` in ENU (rad / s). */
const OMEGA_Y = MOON_OMEGA * POLE_Y;
const OMEGA_Z = MOON_OMEGA * POLE_Z;

/** Fallback vacuum specific impulse for TRW LMDE when `ispSec` is uninitialized (s). */
const FALLBACK_DPS_ISP_SEC = 311;

/** Minimum specific angular momentum magnitude (m^2 / s) for a well-defined orbital plane. */
const MIN_ANGULAR_MOMENTUM_M2_S = 1e2;

const CARDINALS_8 = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"] as const;

function finiteOr(value: number, fallback = 0): number {
  return Number.isFinite(value) ? value : fallback;
}

function clamp(value: number, min: number, max: number): number {
  return value < min ? min : value > max ? max : value;
}

/** Map compass bearing in `[0, 360)` degrees clockwise from North to an 8-point cardinal cue. */
export function bearingToCardinal(bearingDeg: number): string {
  const norm = ((finiteOr(bearingDeg, 0) % 360) + 360) % 360;
  const idx = Math.round(norm / 45) % 8;
  return CARDINALS_8[idx] ?? "N";
}

/**
 * Compute Kerbal-style flight, propulsion, target, and Keplerian selenocentric orbital
 * telemetry from a 6-DOF vehicle state and landing site ENU coordinates.
 */
export function computeOrbitalFlightStats(
  vehicle: VehicleState6Dof,
  targetSiteEnuM: Vec3 = ZERO_VEC3
): OrbitalFlightStats {
  const px = finiteOr(vehicle.positionEnuM[0], 0);
  const py = finiteOr(vehicle.positionEnuM[1], 0);
  const pz = finiteOr(vehicle.positionEnuM[2], 0);

  const vx = finiteOr(vehicle.velocityEnuMps[0], 0);
  const vy = finiteOr(vehicle.velocityEnuMps[1], 0);
  const vz = finiteOr(vehicle.velocityEnuMps[2], 0);

  const surfaceSpeedMps = Math.hypot(vx, vy, vz);
  const verticalSpeedMps = finiteOr(vehicle.verticalSpeedMps, vz);
  const horizontalSpeedMps = Math.max(0, finiteOr(vehicle.horizontalSpeedMps, Math.hypot(vx, vy)));
  const altitudeM = finiteOr(vehicle.altitudeM, 0);

  // Target horizontal range and bearing from vehicle -> landing site in ENU plane
  const siteX = finiteOr(targetSiteEnuM[0], 0);
  const siteY = finiteOr(targetSiteEnuM[1], 0);
  const toTargetEast = siteX - px;
  const toTargetNorth = siteY - py;
  const targetDistanceM = Math.hypot(toTargetEast, toTargetNorth);
  const targetBearingDeg =
    targetDistanceM > 1e-3
      ? (((Math.atan2(toTargetEast, toTargetNorth) * RAD_TO_DEG) % 360) + 360) % 360
      : 0;
  const targetCardinal = bearingToCardinal(targetBearingDeg);

  // Selenocentric radius vector r_moon = [x, y, z + R_moon] (m)
  const rx = px;
  const ry = py;
  const rz = pz + MOON_RADIUS;
  const rSq = rx * rx + ry * ry + rz * rz;
  const r = Math.sqrt(rSq);

  // Local lunar gravitational acceleration g_local = MOON_MU / r^2 (m / s^2)
  const localGravityMps2 = rSq > 1 ? MOON_MU / rSq : MOON_MU / (MOON_RADIUS * MOON_RADIUS);

  // Active DPS thrust and live lunar TWR
  const thrustN = Math.max(0, finiteOr(vehicle.dps.thrustN, 0));
  const thrustKn = thrustN / 1000;
  const totalMassKg = Math.max(0, finiteOr(vehicle.mass.totalMassKg, 0));
  const dryMassKg = Math.max(0, finiteOr(vehicle.mass.dryMassKg, 0));
  const lunarTwr =
    totalMassKg > 0 && localGravityMps2 > 0 ? thrustN / (totalMassKg * localGravityMps2) : 0;

  // Usable DPS propellant % and exact Tsiolkovsky delta-V: Isp * g0 * ln(m_total / m_burnout)
  // Using burnoutMass = max(dryMass, totalMass - usableDpsProp) equals dryMass when RCS mass is
  // excluded, and cleanly reaches 0 m/s when DPS propellant is exhausted.
  const dpsPropKg = Math.max(0, finiteOr(vehicle.propellant.dpsPropellantTotalKg, 0));
  const dpsPropellantPct = clamp(finiteOr(vehicle.propellant.dpsPropellantPct, 0), 0, 100);
  const rawIsp = finiteOr(vehicle.dps.ispSec, FALLBACK_DPS_ISP_SEC);
  const ispSec = rawIsp > 0 ? rawIsp : FALLBACK_DPS_ISP_SEC;
  const burnoutMassKg = Math.max(dryMassKg, totalMassKg - dpsPropKg);
  const remainingDeltaVMps =
    dpsPropKg > 0 && totalMassKg > burnoutMassKg && burnoutMassKg > 0
      ? ispSec * STANDARD_G0 * Math.log(totalMassKg / burnoutMassKg)
      : 0;

  // Selenocentric inertial velocity v_inertial = v_enu + Omega × r_moon (m / s)
  // Since Omega = [0, OMEGA_Y, OMEGA_Z]:
  //   Omega × r = [OMEGA_Y * rz - OMEGA_Z * ry, OMEGA_Z * rx, -OMEGA_Y * rx]
  const vix = vx + (OMEGA_Y * rz - OMEGA_Z * ry);
  const viy = vy + OMEGA_Z * rx;
  const viz = vz - OMEGA_Y * rx;
  const vInertialSq = vix * vix + viy * viy + viz * viz;
  const inertialSpeedMps = Math.sqrt(vInertialSq);

  // Specific orbital mechanical energy eps = v^2 / 2 - mu / r (m^2 / s^2)
  const specificEnergyM2PerS2 = r > 1 ? 0.5 * vInertialSq - MOON_MU / r : 0;

  const isSurface =
    vehicle.touchdownStatus === "LANDED_NOMINAL" ||
    vehicle.touchdownStatus === "LANDED_HARD" ||
    vehicle.touchdownStatus === "CRASHED" ||
    (altitudeM <= 0.5 && surfaceSpeedMps < 0.25);

  if (isSurface || r <= 1) {
    return {
      surfaceSpeedMps,
      inertialSpeedMps,
      verticalSpeedMps,
      horizontalSpeedMps,
      altitudeM,
      targetDistanceM,
      targetBearingDeg,
      targetCardinal,
      thrustN,
      thrustKn,
      localGravityMps2,
      lunarTwr,
      dpsPropellantPct,
      remainingDeltaVMps,
      orbitRegime: "SURFACE",
      specificEnergyM2PerS2,
      semiMajorAxisM: null,
      eccentricity: null,
      apoapsisM: null,
      periapsisM: null,
      inclinationDeg: null,
      isRetrograde: false,
      isSurface: true,
      isSuborbital: false,
    };
  }

  // Specific angular momentum h = r × v_inertial (m^2 / s)
  const hx = ry * viz - rz * viy;
  const hy = rz * vix - rx * viz;
  const hz = rx * viy - ry * vix;
  const hSq = hx * hx + hy * hy + hz * hz;
  const h = Math.sqrt(hSq);

  // Orbital inclination relative to lunar spin pole k_pole = [0, POLE_Y, POLE_Z] (deg in [0, 180])
  let inclinationDeg: number | null = null;
  let isRetrograde = false;
  if (h >= MIN_ANGULAR_MOMENTUM_M2_S) {
    const cosInc = clamp((hy * POLE_Y + hz * POLE_Z) / h, -1, 1);
    inclinationDeg = Math.acos(cosInc) * RAD_TO_DEG;
    isRetrograde = inclinationDeg > 90;
  }

  // Eccentricity e = sqrt(max(0, 1 + 2 * eps * h^2 / mu^2))
  const eccTerm = 1 + (2 * specificEnergyM2PerS2 * hSq) / (MOON_MU * MOON_MU);
  const eccentricity = Math.sqrt(Math.max(0, eccTerm));

  let semiMajorAxisM: number | null = null;
  let apoapsisM: number | null = null;
  let periapsisM: number | null = null;
  let orbitRegime: OrbitRegime;

  if (specificEnergyM2PerS2 < -1e-6) {
    // Bound elliptical / circular orbit
    const a = -MOON_MU / (2 * specificEnergyM2PerS2);
    semiMajorAxisM = a;
    const rAp = a * (1 + eccentricity);
    const rPe = a * (1 - eccentricity);
    apoapsisM = rAp - MOON_RADIUS;
    periapsisM = rPe - MOON_RADIUS;
    orbitRegime = periapsisM < 0 ? "SUBORBITAL" : "ORBITAL";
  } else {
    // Parabolic or hyperbolic escape trajectory
    if (specificEnergyM2PerS2 > 1e-6) {
      semiMajorAxisM = -MOON_MU / (2 * specificEnergyM2PerS2);
    }
    const semiLatusRectum = hSq / MOON_MU;
    const rPe = semiLatusRectum / (1 + eccentricity);
    periapsisM = rPe - MOON_RADIUS;
    apoapsisM = null;
    orbitRegime = "ESCAPE";
  }

  return {
    surfaceSpeedMps,
    inertialSpeedMps,
    verticalSpeedMps,
    horizontalSpeedMps,
    altitudeM,
    targetDistanceM,
    targetBearingDeg,
    targetCardinal,
    thrustN,
    thrustKn,
    localGravityMps2,
    lunarTwr,
    dpsPropellantPct,
    remainingDeltaVMps,
    orbitRegime,
    specificEnergyM2PerS2,
    semiMajorAxisM,
    eccentricity,
    apoapsisM,
    periapsisM,
    inclinationDeg,
    isRetrograde,
    isSurface: false,
    isSuborbital: orbitRegime === "SUBORBITAL",
  };
}

/** Format an apsis altitude (m above mean lunar radius) cleanly for the Kerbal HUD bar. */
export function formatApsisLabel(
  meters: number | null,
  kind: "Ap" | "Pe",
  regime: OrbitRegime
): string {
  if (regime === "SURFACE") {
    return "SURFACE";
  }
  if (kind === "Ap" && regime === "ESCAPE") {
    return "ESC";
  }
  if (meters === null || !Number.isFinite(meters)) {
    return "---";
  }
  if (kind === "Pe" && meters < 0) {
    return "SUB";
  }
  const abs = Math.abs(meters);
  if (abs >= 100_000) {
    return `${(meters / 1000).toFixed(0)} km`;
  }
  if (abs >= 10_000) {
    return `${(meters / 1000).toFixed(1)} km`;
  }
  if (abs >= 1_000) {
    return `${(meters / 1000).toFixed(2)} km`;
  }
  return `${Math.round(meters)} m`;
}

/** Format compact HUD range/altitude distance (m / km) with high-contrast precision. */
export function formatHudDistance(meters: number): string {
  const m = finiteOr(meters, 0);
  const abs = Math.abs(m);
  if (abs >= 100_000) {
    return `${(m / 1000).toFixed(1)} km`;
  }
  if (abs >= 10_000) {
    return `${(m / 1000).toFixed(2)} km`;
  }
  if (abs >= 1_000) {
    return `${(m / 1000).toFixed(2)} km`;
  }
  if (abs >= 100) {
    return `${m.toFixed(0)} m`;
  }
  return `${m.toFixed(1)} m`;
}

/** Format compact HUD speed value (m / s) with adaptive decimal precision. */
export function formatHudSpeed(mps: number, signed = false): string {
  const v = finiteOr(mps, 0);
  const abs = Math.abs(v);
  const decimals = abs >= 100 ? 1 : abs >= 10 ? 1 : 2;
  const formatted = Math.abs(v).toFixed(decimals);
  if (!signed) {
    return v < 0 ? `-${formatted}` : formatted;
  }
  return `${v >= 0 ? "+" : "-"}${formatted}`;
}
