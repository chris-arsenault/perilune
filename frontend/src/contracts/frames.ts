/**
 * Celestial body constants and coordinate reference frame transforms for multi-stage
 * Apollo 11 flight (Earth KSC launch, ECI/MCI orbital flight, Tranquility Base ENU,
 * and future cislunar / reentry handoffs).
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import {
  DEG_TO_RAD,
  MOON_J2,
  MOON_MU,
  MOON_OMEGA,
  MOON_RADIUS,
  TRANQUILITY_LAT_DEG,
  TRANQUILITY_LON_DEG,
  type Vec3,
} from "./math";

/** Supported primary gravitational bodies across the Apollo 11 mission. */
export type CelestialBodyId = "EARTH" | "MOON";

/** Physical constants of a primary celestial body in strict SI units. */
export interface CelestialBodyConstants {
  readonly id: CelestialBodyId;
  readonly name: string;
  /** Standard gravitational parameter GM (m^3 / s^2). */
  readonly muM3PerS2: number;
  /** Mean spherical reference radius (m). */
  readonly radiusM: number;
  /** Zonal oblateness harmonic J2 (dimensionless). */
  readonly j2: number;
  /** Sidereal rotation angular rate about +North pole (rad / s). */
  readonly omegaRadPerSec: number;
  /** Mean surface gravitational acceleration `mu / R^2` (m / s^2). */
  readonly surfaceGravityMps2: number;
  /** True when the body has a sensible atmosphere requiring aero/heating physics. */
  readonly hasAtmosphere: boolean;
}

/** Canonical lunar physical constants (exact match to Perilune Powered Descent physics). */
export const MOON_BODY: CelestialBodyConstants = {
  id: "MOON",
  name: "Moon",
  muM3PerS2: MOON_MU,
  radiusM: MOON_RADIUS,
  j2: MOON_J2,
  omegaRadPerSec: MOON_OMEGA,
  surfaceGravityMps2: MOON_MU / (MOON_RADIUS * MOON_RADIUS),
  hasAtmosphere: false,
};

/** Canonical WGS-84 / Apollo Earth physical constants for Launch, Orbit, and Reentry. */
export const EARTH_MU = 3.986004418e14;
export const EARTH_RADIUS = 6_371_008.8;
export const EARTH_J2 = 1.08262668e-3;
export const EARTH_OMEGA = 7.2921159e-5;

export const EARTH_BODY: CelestialBodyConstants = {
  id: "EARTH",
  name: "Earth",
  muM3PerS2: EARTH_MU,
  radiusM: EARTH_RADIUS,
  j2: EARTH_J2,
  omegaRadPerSec: EARTH_OMEGA,
  surfaceGravityMps2: EARTH_MU / (EARTH_RADIUS * EARTH_RADIUS),
  hasAtmosphere: true,
};

/** Lookup table of celestial bodies by ID. */
export const CELESTIAL_BODIES: Readonly<Record<CelestialBodyId, CelestialBodyConstants>> = {
  EARTH: EARTH_BODY,
  MOON: MOON_BODY,
};

/** Retrieve physical constants for a celestial body. */
export function getCelestialBody(id: CelestialBodyId): CelestialBodyConstants {
  return CELESTIAL_BODIES[id];
}

/** Named coordinate frames used by simulation stages, orbital math, and renderers. */
export type ReferenceFrameId =
  | "MOON_TRANQUILITY_ENU"
  | "MOON_INERTIAL"
  | "EARTH_KSC_ENU"
  | "EARTH_RECOVERY_ENU"
  | "EARTH_INERTIAL";

/** Local East-North-Up tangent frame anchored to a surface site on a celestial body. */
export interface SurfaceFrameOrigin {
  readonly frameId: ReferenceFrameId;
  readonly bodyId: CelestialBodyId;
  readonly siteName: string;
  /** Planetocentric / selenocentric latitude (deg, positive North). */
  readonly latDeg: number;
  /** Planetocentric / selenocentric longitude (deg, positive East). */
  readonly lonDeg: number;
  /** Surface site elevation relative to mean spherical radius (m). */
  readonly elevationM: number;
}

/** Descriptor attached to telemetry snapshots so HUD and orbital calculators remain body-agnostic. */
export interface ReferenceFrameDescriptor {
  readonly id: ReferenceFrameId;
  readonly bodyId: CelestialBodyId;
  readonly kind: "LOCAL_ENU" | "BODY_INERTIAL";
  /** Origin latitude (deg) for local ENU frames (`0` for equatorial body-centered inertial). */
  readonly originLatDeg: number;
  /** Origin longitude (deg) for local ENU frames (`0` for inertial). */
  readonly originLonDeg: number;
  readonly label: string;
}

/** Apollo 11 Statio Tranquillitatis local ENU surface frame. */
export const TRANQUILITY_BASE_FRAME: SurfaceFrameOrigin = {
  frameId: "MOON_TRANQUILITY_ENU",
  bodyId: "MOON",
  siteName: "Statio Tranquillitatis",
  latDeg: TRANQUILITY_LAT_DEG,
  lonDeg: TRANQUILITY_LON_DEG,
  elevationM: 0,
};

/** Kennedy Space Center Launch Complex 39A local ENU surface frame (for Saturn V Launch). */
export const KSC_LC39A_FRAME: SurfaceFrameOrigin = {
  frameId: "EARTH_KSC_ENU",
  bodyId: "EARTH",
  siteName: "KSC Launch Complex 39A",
  latDeg: 28.608389,
  lonDeg: -80.604333,
  elevationM: 0,
};

/** Apollo 11 Pacific Recovery Zone local ENU surface frame anchored near USS Hornet (CV-12). */
export const PACIFIC_RECOVERY_FRAME: SurfaceFrameOrigin = {
  frameId: "EARTH_RECOVERY_ENU",
  bodyId: "EARTH",
  siteName: "Pacific Recovery Zone (USS Hornet CV-12)",
  latDeg: 13.3167,
  lonDeg: -169.15,
  elevationM: 0,
};

/** Pre-built frame descriptor for Tranquility Base Powered Descent / Lunar Ascent. */
export const MOON_TRANQUILITY_FRAME_DESCRIPTOR: ReferenceFrameDescriptor = {
  id: "MOON_TRANQUILITY_ENU",
  bodyId: "MOON",
  kind: "LOCAL_ENU",
  originLatDeg: TRANQUILITY_BASE_FRAME.latDeg,
  originLonDeg: TRANQUILITY_BASE_FRAME.lonDeg,
  label: "Tranquility Base ENU",
};

/** Pre-built frame descriptor for Kennedy Space Center LC-39A Saturn V Launch. */
export const EARTH_KSC_FRAME_DESCRIPTOR: ReferenceFrameDescriptor = {
  id: "EARTH_KSC_ENU",
  bodyId: "EARTH",
  kind: "LOCAL_ENU",
  originLatDeg: KSC_LC39A_FRAME.latDeg,
  originLonDeg: KSC_LC39A_FRAME.lonDeg,
  label: "KSC LC-39A ENU",
};

/** Pre-built frame descriptor for Apollo 11 Pacific Recovery Zone atmospheric entry & splashdown. */
export const EARTH_RECOVERY_FRAME_DESCRIPTOR: ReferenceFrameDescriptor = {
  id: "EARTH_RECOVERY_ENU",
  bodyId: "EARTH",
  kind: "LOCAL_ENU",
  originLatDeg: PACIFIC_RECOVERY_FRAME.latDeg,
  originLonDeg: PACIFIC_RECOVERY_FRAME.lonDeg,
  label: "Pacific Recovery ENU (USS Hornet)",
};

/** Pre-built frame descriptor for Earth-Centered Inertial (ECI) orbital & cislunar flight. */
export const EARTH_INERTIAL_FRAME_DESCRIPTOR: ReferenceFrameDescriptor = {
  id: "EARTH_INERTIAL",
  bodyId: "EARTH",
  kind: "BODY_INERTIAL",
  originLatDeg: 0,
  originLonDeg: 0,
  label: "Earth Inertial (ECI)",
};

/** Pre-built frame descriptor for Moon-Centered Inertial (MCI) lunar orbital flight. */
export const MOON_INERTIAL_FRAME_DESCRIPTOR: ReferenceFrameDescriptor = {
  id: "MOON_INERTIAL",
  bodyId: "MOON",
  kind: "BODY_INERTIAL",
  originLatDeg: 0,
  originLonDeg: 0,
  label: "Moon Inertial (MCI)",
};

/** Lookup table of pre-built reference frame descriptors keyed by `ReferenceFrameId`. */
export const REFERENCE_FRAME_DESCRIPTORS: Readonly<
  Record<ReferenceFrameId, ReferenceFrameDescriptor>
> = {
  MOON_TRANQUILITY_ENU: MOON_TRANQUILITY_FRAME_DESCRIPTOR,
  MOON_INERTIAL: MOON_INERTIAL_FRAME_DESCRIPTOR,
  EARTH_KSC_ENU: EARTH_KSC_FRAME_DESCRIPTOR,
  EARTH_RECOVERY_ENU: EARTH_RECOVERY_FRAME_DESCRIPTOR,
  EARTH_INERTIAL: EARTH_INERTIAL_FRAME_DESCRIPTOR,
};

/** Apollo 11 SA-506 nominal launch flight azimuth from KSC LC-39A (deg clockwise from North). */
export const APOLLO11_LAUNCH_AZIMUTH_DEG = 72.0;

/** Apollo 11 target Earth parking orbit altitude (~100 nmi circular, m). */
export const APOLLO11_PARKING_ORBIT_ALT_M = 185_200;

/**
 * Convert a position & surface-relative velocity in a local surface ENU frame into
 * body-centered inertial `(r_inertial, v_inertial)` expressed in the instantaneous ENU basis,
 * along with the body's North spin pole unit vector `k_pole` in that same basis.
 *
 * Used by body-agnostic orbital mechanics (`orbitalStats.ts`) and SOI frame handoffs.
 */
export function localEnuToBodyInertial(
  posEnuM: Vec3,
  velEnuMps: Vec3,
  frame: ReferenceFrameDescriptor
): {
  readonly rInertialM: Vec3;
  readonly vInertialMps: Vec3;
  readonly spinPoleUnit: Vec3;
  readonly body: CelestialBodyConstants;
} {
  const body = getCelestialBody(frame.bodyId);
  if (frame.kind === "BODY_INERTIAL") {
    return {
      rInertialM: posEnuM,
      vInertialMps: velEnuMps,
      spinPoleUnit: [0, 0, 1],
      body,
    };
  }

  const latRad = frame.originLatDeg * DEG_TO_RAD;
  const poleY = Math.cos(latRad);
  const poleZ = Math.sin(latRad);
  const omegaY = body.omegaRadPerSec * poleY;
  const omegaZ = body.omegaRadPerSec * poleZ;

  const rx = posEnuM[0];
  const ry = posEnuM[1];
  const rz = posEnuM[2] + body.radiusM;

  // v_inertial = v_enu + Omega × r, with Omega = [0, omegaY, omegaZ]
  const vix = velEnuMps[0] + (omegaY * rz - omegaZ * ry);
  const viy = velEnuMps[1] + omegaZ * rx;
  const viz = velEnuMps[2] - omegaY * rx;

  return {
    rInertialM: [rx, ry, rz],
    vInertialMps: [vix, viy, viz],
    spinPoleUnit: [0, poleY, poleZ],
    body,
  };
}

/**
 * Convert a local surface ENU position into planetocentric/selenocentric body-fixed
 * Cartesian `[X, Y, Z]` (m, `+X` through prime meridian/equator, `+Z` through North pole).
 */
export function surfaceEnuToBodyFixed(posEnuM: Vec3, origin: SurfaceFrameOrigin): Vec3 {
  const body = getCelestialBody(origin.bodyId);
  const lat = origin.latDeg * DEG_TO_RAD;
  const lon = origin.lonDeg * DEG_TO_RAD;
  const sinLat = Math.sin(lat);
  const cosLat = Math.cos(lat);
  const sinLon = Math.sin(lon);
  const cosLon = Math.cos(lon);

  const r0 = body.radiusM + origin.elevationM;
  const ox = r0 * cosLat * cosLon;
  const oy = r0 * cosLat * sinLon;
  const oz = r0 * sinLat;

  const [e, n, u] = posEnuM;
  // Basis vectors in body-fixed frame:
  // East  = [-sinLon, cosLon, 0]
  // North = [-sinLat*cosLon, -sinLat*sinLon, cosLat]
  // Up    = [cosLat*cosLon, cosLat*sinLon, sinLat]
  return [
    ox - sinLon * e - sinLat * cosLon * n + cosLat * cosLon * u,
    oy + cosLon * e - sinLat * sinLon * n + cosLat * sinLon * u,
    oz + cosLat * n + sinLat * u,
  ];
}

/**
 * Inverse of `surfaceEnuToBodyFixed`: convert body-fixed Cartesian `[X, Y, Z]` (m)
 * into a local surface ENU frame centered at `origin`.
 */
export function bodyFixedToSurfaceEnu(posBodyFixedM: Vec3, origin: SurfaceFrameOrigin): Vec3 {
  const body = getCelestialBody(origin.bodyId);
  const lat = origin.latDeg * DEG_TO_RAD;
  const lon = origin.lonDeg * DEG_TO_RAD;
  const sinLat = Math.sin(lat);
  const cosLat = Math.cos(lat);
  const sinLon = Math.sin(lon);
  const cosLon = Math.cos(lon);

  const r0 = body.radiusM + origin.elevationM;
  const dx = posBodyFixedM[0] - r0 * cosLat * cosLon;
  const dy = posBodyFixedM[1] - r0 * cosLat * sinLon;
  const dz = posBodyFixedM[2] - r0 * sinLat;

  return [
    -sinLon * dx + cosLon * dy,
    -sinLat * cosLon * dx - sinLat * sinLon * dy + cosLat * dz,
    cosLat * cosLon * dx + cosLat * sinLon * dy + sinLat * dz,
  ];
}
