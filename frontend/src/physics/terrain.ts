/**
 * Procedural Apollo 11 Tranquility Base (Statio Tranquillitatis) lunar terrain model,
 * spherical lunar curvature mapping, surface normal sampling, and analytical-hybrid
 * ray-terrain intersection for the 4-beam Landing Radar.
 *
 * Coordinate & Curvature Convention:
 * - Local ENU origin `(0, 0, 0)` sits at actual Statio Tranquillitatis
 *   (`0.67408 deg N, 23.47297 deg E`, radius `MOON_RADIUS = 1,737,400 m`).
 * - Moon center is at `(0, 0, -MOON_RADIUS)` in Local ENU.
 * - `sampleTerrainElevation(eastM, northM, boulderFieldEnabled)` returns local terrain
 *   relief `h(x, y)` in meters ABOVE the spherical lunar datum (`MOON_RADIUS`).
 * - `getSurfaceEnuZ(eastM, northM, boulderFieldEnabled)` converts `h(x, y)` into the
 *   curved-sphere Local ENU Z coordinate:
 *     `z_enu = sqrt((MOON_RADIUS + h)^2 - x^2 - y^2) - MOON_RADIUS`
 *   so that `||(x, y, z_enu + MOON_RADIUS)|| === MOON_RADIUS + h` exactly across the entire
 *   480 km PDI approach corridor (where lunar curvature drops the horizon by ~67.6 km).
 */

import {
  MOON_RADIUS,
  TRANQUILITY_LAT_DEG,
  TRANQUILITY_LON_DEG,
  type CraterDef,
  type TerrainPatchMeta,
  type Vec3,
} from "../contracts";
import { clamp, vecAddScaled, vecDot, vecNormalize } from "./vecMath";

/** Result of a ray-terrain intersection test in Local ENU coordinates. */
export interface TerrainRaycastHit {
  /** Surface intersection point in Local ENU frame (m). */
  hitPointEnu: Vec3;
  /** Slant distance from ray origin to hit point (m). */
  slantRangeM: number;
  /** Outward unit surface normal in Local ENU frame at the hit point. */
  normalEnu: Vec3;
  /** Angle between incoming ray direction (`-dir`) and surface normal (rad, `[0, pi/2]`). */
  incidenceAngleRad: number;
}

/** Named historical craters around Statio Tranquillitatis & the Apollo 11 final approach. */
export const TRANQUILITY_CRATERS: readonly CraterDef[] = [
  {
    id: "west-crater",
    name: "West Crater",
    // ~190 m diameter, ~27 m deep, boulder-strewn rim ~390 m East of Tranquility Base
    centerEnuM: [390, -15],
    radiusM: 95,
    depthM: 27,
    rimHeightM: 4.5,
    boulderDensity: 0.95,
  },
  {
    id: "little-west-crater",
    name: "Little West Crater",
    // ~35 m diameter crater ~58 m East of Eagle that Armstrong walked to photograph
    centerEnuM: [58, -12],
    radiusM: 17.5,
    depthM: 4.8,
    rimHeightM: 0.9,
    boulderDensity: 0.55,
  },
  {
    id: "double-crater",
    name: "Double Crater",
    centerEnuM: [-95, -55],
    radiusM: 26,
    depthM: 5.5,
    rimHeightM: 1.0,
    boulderDensity: 0.35,
  },
  {
    id: "double-crater-south",
    name: "Double Crater South",
    centerEnuM: [-120, -82],
    radiusM: 19,
    depthM: 4.0,
    rimHeightM: 0.8,
    boulderDensity: 0.3,
  },
  {
    id: "north-approach-crater",
    name: "Cat Crater",
    centerEnuM: [240, 145],
    radiusM: 55,
    depthM: 12.0,
    rimHeightM: 2.2,
    boulderDensity: 0.45,
  },
  {
    id: "west-plain-crater",
    name: "Tranquility West Crater",
    centerEnuM: [-260, 120],
    radiusM: 45,
    depthM: 9.0,
    rimHeightM: 1.6,
    boulderDensity: 0.3,
  },
  {
    id: "se-approach-crater",
    name: "Mare Approach Crater",
    centerEnuM: [820, -180],
    radiusM: 125,
    depthM: 24.0,
    rimHeightM: 4.0,
    boulderDensity: 0.5,
  },
  {
    id: "maskelyne-w-crater",
    name: "Maskelyne W Approach",
    centerEnuM: [2400, 320],
    radiusM: 260,
    depthM: 42.0,
    rimHeightM: 7.5,
    boulderDensity: 0.4,
  },
];

const BOULDER_CELL_M = 12;
const MAX_TERRAIN_RELIEF_M = 120;
const MIN_TERRAIN_RELIEF_M = -120;

/** Deterministic integer hash in `[0, 1)` for procedural boulder placement. */
function hash2D(ix: number, iy: number, salt: number): number {
  let h = (ix * 374761393 + iy * 668265263 + salt * 1442695041) | 0;
  h = Math.imul(h ^ (h >>> 13), 1274126177);
  h = h ^ (h >>> 16);
  return (h >>> 0) / 4294967296;
}

/** Smooth C1 crater bowl + raised ejecta rim profile (m). */
function evaluateCraterRelief(eastM: number, northM: number, crater: CraterDef): number {
  const dx = eastM - crater.centerEnuM[0];
  const dy = northM - crater.centerEnuM[1];
  const distSq = dx * dx + dy * dy;
  const maxInfluence = crater.radiusM * 2.5;
  if (distSq >= maxInfluence * maxInfluence) {
    return 0;
  }

  const u = Math.sqrt(distSq) / crater.radiusM;
  let h = 0;

  // Smooth C1 bowl depression inside rim (u <= 1): -depth at u=0, 0 with zero slope at u=1
  if (u < 1) {
    const t = 1 - u * u;
    h -= crater.depthM * t * t;
  }

  // Smooth raised ejecta rim peaking near u = 1.02, tapering cleanly to 0 at u = 2.5
  const rimDelta = (u - 1.02) / 0.34;
  const fade = u > 1.8 ? clamp((2.5 - u) / 0.7, 0, 1) : 1;
  const smoothFade = fade * fade * (3 - 2 * fade);
  h += crater.rimHeightM * Math.exp(-rimDelta * rimDelta) * smoothFade;

  return h;
}

/**
 * Multi-octave deterministic Mare Tranquillitatis undulation + Maskelyne approach ridges (m).
 * Gently flattened within ~16 m of actual Statio Tranquillitatis `(0, 0)` so the historical
 * touchdown plain has realistic gentle slope (~1-2 deg).
 */
function evaluateMareUndulation(eastM: number, northM: number): number {
  const ridgeMaskelyne =
    eastM > 1000
      ? 14.0 *
        Math.exp(-Math.pow((eastM - 4800) / 1400, 2)) *
        (0.65 + 0.35 * Math.cos(northM * 0.0011 + 0.4))
      : 0;

  const longWave =
    2.4 * Math.sin(eastM * 0.0021 + 0.5) * Math.cos(northM * 0.0019 - 0.3) +
    1.6 * Math.cos((eastM * 0.6 + northM * 0.8) * 0.0033);
  const midWave =
    0.75 * Math.sin(eastM * 0.014 - northM * 0.011 + 1.2) +
    0.45 * Math.cos(eastM * 0.023 + northM * 0.019 - 0.7);
  const microWave =
    0.16 * Math.sin(eastM * 0.085 + 0.3) * Math.sin(northM * 0.092 - 0.8) +
    0.09 * Math.cos((eastM - northM) * 0.13);

  // Subtle pad attenuation around actual Tranquility Base (0, 0)
  const r0Sq = eastM * eastM + northM * northM;
  const padFactor = 1 - 0.72 * Math.exp(-r0Sq / (22 * 22));

  // Center undulation at 0 m at actual Statio Tranquillitatis (0, 0)
  const rawAtOrigin =
    2.4 * Math.sin(0.5) * Math.cos(-0.3) +
    1.6 +
    0.75 * Math.sin(1.2) +
    0.45 * Math.cos(-0.7) +
    0.16 * Math.sin(0.3) * Math.sin(-0.8) +
    0.09;
  const centered = longWave + midWave + microWave - rawAtOrigin;
  return centered * padFactor + ridgeMaskelyne;
}

/** Local crater ejecta boulder density in `[0, 1]` at `(eastM, northM)`. */
function computeBoulderDensityAt(eastM: number, northM: number): number {
  // Keep actual Tranquility Base landing spot clear of large boulders within 14 m
  const originDistSq = eastM * eastM + northM * northM;
  if (originDistSq < 14 * 14) {
    return 0;
  }

  let density = 0.05; // light sparse mare background rocks
  for (let i = 0; i < TRANQUILITY_CRATERS.length; i++) {
    const c = TRANQUILITY_CRATERS[i];
    const dx = eastM - c.centerEnuM[0];
    const dy = northM - c.centerEnuM[1];
    const d = Math.hypot(dx, dy);
    const u = d / c.radiusM;
    // Ejecta boulder apron peaks along crater rim and extends out to ~2.1 R
    if (u >= 0.7 && u <= 2.2) {
      const apron = Math.exp(-Math.pow((u - 1.18) / 0.45, 2));
      // West Crater historical boulder field was especially dense on its western ejecta apron
      const westApronBoost = c.id === "west-crater" && dx < 0 ? 1.25 : 1.0;
      density = Math.max(density, clamp(c.boulderDensity * apron * westApronBoost, 0, 1));
    }
  }

  return density;
}

/**
 * Deterministic procedural boulder relief (m) over a 12 m grid.
 * Checks only the 3x3 cell neighborhood around `(eastM, northM)` for O(1) performance,
 * evaluating boulder spawn density at each boulder's fixed center `(bx, by)` so rocks
 * never pop in or create vertical normal discontinuities as `(eastM, northM)` crosses zones.
 */
function evaluateBoulderRelief(eastM: number, northM: number): number {
  // Skip detailed boulder sampling far outside the terminal landing zone (> 4 km from origin)
  if (eastM * eastM + northM * northM > 4000 * 4000) {
    return 0;
  }

  const baseCx = Math.floor(eastM / BOULDER_CELL_M);
  const baseCy = Math.floor(northM / BOULDER_CELL_M);
  let maxRockH = 0;

  for (let gx = baseCx - 1; gx <= baseCx + 1; gx++) {
    for (let gy = baseCy - 1; gy <= baseCy + 1; gy++) {
      const bx = (gx + 0.15 + 0.7 * hash2D(gx, gy, 23)) * BOULDER_CELL_M;
      const by = (gy + 0.15 + 0.7 * hash2D(gx, gy, 37)) * BOULDER_CELL_M;

      const cellDensity = computeBoulderDensityAt(bx, by);
      if (cellDensity <= 0.01) continue;

      const spawnRoll = hash2D(gx, gy, 11);
      if (spawnRoll > cellDensity * 0.78) continue;

      const radius = 0.8 + 2.4 * hash2D(gx, gy, 53) * (0.5 + 0.5 * cellDensity);

      // Keep the entire 14 m Tranquility Base clear pad free of boulder edges too
      if (Math.hypot(bx, by) < 14 + radius) continue;

      const dx = eastM - bx;
      const dy = northM - by;
      const rSq = dx * dx + dy * dy;
      if (rSq >= radius * radius) continue;

      const height = 0.45 + 2.35 * hash2D(gx, gy, 71) * (0.4 + 0.6 * cellDensity);
      const t = 1 - rSq / (radius * radius);
      // Smooth C1 rounded boulder dome (value & slope vanish cleanly at r = radius)
      const h = height * t * t;
      if (h > maxRockH) {
        maxRockH = h;
      }
    }
  }

  return maxRockH;
}

/**
 * Sample deterministic terrain elevation `h(eastM, northM)` in meters ABOVE the
 * spherical lunar datum (`MOON_RADIUS = 1,737,400 m`).
 */
export function sampleTerrainElevation(
  eastM: number,
  northM: number,
  boulderFieldEnabled = true
): number {
  let h = evaluateMareUndulation(eastM, northM);

  for (let i = 0; i < TRANQUILITY_CRATERS.length; i++) {
    h += evaluateCraterRelief(eastM, northM, TRANQUILITY_CRATERS[i]);
  }

  if (boulderFieldEnabled) {
    h += evaluateBoulderRelief(eastM, northM);
  }

  return clamp(h, MIN_TERRAIN_RELIEF_M, MAX_TERRAIN_RELIEF_M);
}

/** Alias for `sampleTerrainElevation`: height above spherical lunar datum (m). */
export function getSurfaceHeightAboveDatum(
  eastM: number,
  northM: number,
  boulderFieldEnabled = true
): number {
  return sampleTerrainElevation(eastM, northM, boulderFieldEnabled);
}

/**
 * Compute Local ENU Z coordinate of the lunar surface at horizontal ENU `(eastM, northM)`,
 * accounting for exact spherical lunar curvature:
 *   `z_surface = sqrt((MOON_RADIUS + h)^2 - eastM^2 - northM^2) - MOON_RADIUS`.
 * Safely clamps horizontal radius if queried beyond the limb.
 */
export function getSurfaceEnuZ(eastM: number, northM: number, boulderFieldEnabled = true): number {
  const h = sampleTerrainElevation(eastM, northM, boulderFieldEnabled);
  const rSurface = MOON_RADIUS + h;
  const horizSq = eastM * eastM + northM * northM;
  const maxHorizSq = rSurface * rSurface * 0.9999;
  const clampedHorizSq = Math.min(horizSq, maxHorizSq);
  return Math.sqrt(rSurface * rSurface - clampedHorizSq) - MOON_RADIUS;
}

/**
 * Compute exact radial altitude of an ENU position `posEnu` above the curved lunar terrain
 * directly beneath it (along the Moon-center radial vector).
 */
export function getAltitudeAboveTerrain(posEnu: Vec3, boulderFieldEnabled = true): number {
  const rx = posEnu[0];
  const ry = posEnu[1];
  const rz = posEnu[2] + MOON_RADIUS;
  const r = Math.hypot(rx, ry, rz);
  if (r < 1e-3) return -MOON_RADIUS;

  // Project radial ray onto reference sphere to query terrain relief directly below vehicle
  const scale = MOON_RADIUS / r;
  const subEast = rx * scale;
  const subNorth = ry * scale;
  const h = sampleTerrainElevation(subEast, subNorth, boulderFieldEnabled);
  return r - (MOON_RADIUS + h);
}

/**
 * Sample outward unit surface normal in Local ENU at `(eastM, northM)`.
 * Includes both spherical lunar curvature tilt and local crater/boulder slopes.
 */
export function sampleTerrainNormal(
  eastM: number,
  northM: number,
  boulderFieldEnabled = true
): Vec3 {
  const step = 0.5;
  const zPosX = getSurfaceEnuZ(eastM + step, northM, boulderFieldEnabled);
  const zNegX = getSurfaceEnuZ(eastM - step, northM, boulderFieldEnabled);
  const zPosY = getSurfaceEnuZ(eastM, northM + step, boulderFieldEnabled);
  const zNegY = getSurfaceEnuZ(eastM, northM - step, boulderFieldEnabled);

  const dzdx = (zPosX - zNegX) / (2 * step);
  const dzdy = (zPosY - zNegY) / (2 * step);
  return vecNormalize([-dzdx, -dzdy, 1], [0, 0, 1]);
}

/**
 * Analytical-hybrid ray-terrain intersection in Local ENU coordinates for the 4-beam
 * Landing Radar and LPD surface projection.
 *
 * Uses exact ray-sphere bracketing against `[R_moon + h_min, R_moon + h_max]`,
 * followed by adaptive altitude-guided marching and 14-step bisection refinement.
 */
export function raycastTerrain(
  originEnu: Vec3,
  dirEnu: Vec3,
  maxRangeM: number,
  boulderFieldEnabled = true
): TerrainRaycastHit | null {
  if (maxRangeM <= 0) return null;

  const dir = vecNormalize(dirEnu);
  const ox = originEnu[0];
  const oy = originEnu[1];
  const oz = originEnu[2] + MOON_RADIUS;

  const rOuter = MOON_RADIUS + MAX_TERRAIN_RELIEF_M;
  const b = ox * dir[0] + oy * dir[1] + oz * dir[2];
  const oSq = ox * ox + oy * oy + oz * oz;
  const cOuter = oSq - rOuter * rOuter;
  const discOuter = b * b - cOuter;
  if (discOuter < 0) {
    return null;
  }

  const sqrtOuter = Math.sqrt(discOuter);
  const tEnter = Math.max(0, -b - sqrtOuter);
  const tExitOuter = Math.min(maxRangeM, -b + sqrtOuter);
  if (tEnter > maxRangeM || tExitOuter < tEnter) {
    return null;
  }

  // Tight upper bound from inner bounding sphere (ray guaranteed below terrain once inside it)
  const rInner = MOON_RADIUS + MIN_TERRAIN_RELIEF_M;
  const cInner = oSq - rInner * rInner;
  const discInner = b * b - cInner;
  let tMax = tExitOuter;
  if (discInner >= 0) {
    const tInnerEnter = -b - Math.sqrt(discInner);
    if (tInnerEnter > tEnter) {
      tMax = Math.min(tMax, tInnerEnter + 5);
    }
  }

  let tPrev = tEnter;
  let pPrev = vecAddScaled(originEnu, dir, tPrev);
  let altPrev = getAltitudeAboveTerrain(pPrev, boulderFieldEnabled);

  if (altPrev <= 0) {
    // Ray starts on or below the surface: radially project onto reference sphere for normal query
    const px = pPrev[0];
    const py = pPrev[1];
    const pz = pPrev[2] + MOON_RADIUS;
    const rPrev = Math.hypot(px, py, pz);
    const proj = MOON_RADIUS / Math.max(rPrev, 1);
    const normalEnu = sampleTerrainNormal(px * proj, py * proj, boulderFieldEnabled);
    const cosInc = clamp(-vecDot(dir, normalEnu), 0, 1);
    return {
      hitPointEnu: pPrev,
      slantRangeM: tPrev,
      normalEnu,
      incidenceAngleRad: Math.acos(cosInc),
    };
  }

  let t = tPrev;
  const maxSteps = 2400;
  for (let iter = 0; iter < maxSteps && t < tMax; iter++) {
    // Adaptive step: small near terrain to catch boulders/crater rims, faster high above
    const step = altPrev < 6 ? 0.35 : clamp(altPrev * 0.35, 0.4, 25);
    t = Math.min(tMax, tPrev + step);
    const pCurr = vecAddScaled(originEnu, dir, t);
    const altCurr = getAltitudeAboveTerrain(pCurr, boulderFieldEnabled);

    if (altCurr <= 0) {
      // Refine exact crossing via 14 iterations of bisection (< 1 mm precision)
      let lo = tPrev;
      let hi = t;
      for (let k = 0; k < 14; k++) {
        const mid = 0.5 * (lo + hi);
        const pMid = vecAddScaled(originEnu, dir, mid);
        const altMid = getAltitudeAboveTerrain(pMid, boulderFieldEnabled);
        if (altMid > 0) {
          lo = mid;
        } else {
          hi = mid;
        }
      }

      const tHit = 0.5 * (lo + hi);
      if (tHit > maxRangeM) return null;

      const hitPointEnu = vecAddScaled(originEnu, dir, tHit);
      const rx = hitPointEnu[0];
      const ry = hitPointEnu[1];
      const rz = hitPointEnu[2] + MOON_RADIUS;
      const rHit = Math.hypot(rx, ry, rz);
      const proj = MOON_RADIUS / Math.max(rHit, 1);
      const normalEnu = sampleTerrainNormal(rx * proj, ry * proj, boulderFieldEnabled);
      const cosInc = clamp(-vecDot(dir, normalEnu), 0, 1);

      return {
        hitPointEnu,
        slantRangeM: tHit,
        normalEnu,
        incidenceAngleRad: Math.acos(cosInc),
      };
    }

    tPrev = t;
    pPrev = pCurr;
    altPrev = altCurr;
  }

  return null;
}

/** Return metadata describing the Tranquility Base terrain patch and landmarks. */
export function getTerrainMeta(): TerrainPatchMeta {
  const nominalEast = 315;
  const nominalNorth = -10;
  return {
    originLatDeg: TRANQUILITY_LAT_DEG,
    originLonDeg: TRANQUILITY_LON_DEG,
    boundsMinEnuM: [-800, -600],
    boundsMaxEnuM: [3000, 600],
    craters: TRANQUILITY_CRATERS,
    nominalLandingSiteEnuM: [
      nominalEast,
      nominalNorth,
      getSurfaceEnuZ(nominalEast, nominalNorth, false),
    ],
    actualTranquilityBaseEnuM: [0, 0, getSurfaceEnuZ(0, 0, false)],
  };
}
