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
 *   curved-sphere Local ENU Z coordinate using the canonical shared curvature drop:
 *     `z_enu = h(x, y) + evaluateLunarCurvatureDropM(x, y)`
 *   Relief comes from `contracts/regionalTerrain.ts`, which the renderer evaluates too,
 *   so the physical and rendered ground agree over the whole corridor (boulders aside).
 */

import {
  MOON_RADIUS,
  TRANQUILITY_CRATERS,
  TRANQUILITY_TERRAIN_META,
  evaluateLunarCurvatureDropM,
  evaluatePlanetaryReliefM,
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

const BOULDER_CELL_M = 12;
/** Relief envelope bracketing the raycast; the corridor spans about -780..+510 m. */
const MAX_TERRAIN_RELIEF_M = 800;
const MIN_TERRAIN_RELIEF_M = -1200;

/** Deterministic integer hash in `[0, 1)` for procedural boulder placement. */
function hash2D(ix: number, iy: number, salt: number): number {
  let h = (ix * 374761393 + iy * 668265263 + salt * 1442695041) | 0;
  h = Math.imul(h ^ (h >>> 13), 1274126177);
  h = h ^ (h >>> 16);
  return (h >>> 0) / 4294967296;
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
    const r = c.radiusM;
    const dSq = dx * dx + dy * dy;
    const maxR = 2.2 * r;
    const minR = 0.7 * r;
    if (dSq >= minR * minR && dSq <= maxR * maxR) {
      const u = Math.sqrt(dSq) / r;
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

  const MAX_BOULDER_RADIUS_SQ = 3.2 * 3.2;
  for (let gx = baseCx - 1; gx <= baseCx + 1; gx++) {
    for (let gy = baseCy - 1; gy <= baseCy + 1; gy++) {
      const bx = (gx + 0.15 + 0.7 * hash2D(gx, gy, 23)) * BOULDER_CELL_M;
      const by = (gy + 0.15 + 0.7 * hash2D(gx, gy, 37)) * BOULDER_CELL_M;

      // Radius is at most 0.8 + 2.4 = 3.2 m, so cull distant cells before computing crater density.
      const dx = eastM - bx;
      const dy = northM - by;
      const rSq = dx * dx + dy * dy;
      if (rSq >= MAX_BOULDER_RADIUS_SQ) continue;

      const cellDensity = computeBoulderDensityAt(bx, by);
      if (cellDensity <= 0.01) continue;

      const spawnRoll = hash2D(gx, gy, 11);
      if (spawnRoll > cellDensity * 0.78) continue;

      const radius = 0.8 + 2.4 * hash2D(gx, gy, 53) * (0.5 + 0.5 * cellDensity);
      if (rSq >= radius * radius) continue;

      // Keep the entire 14 m Tranquility Base clear pad free of boulder edges too
      if (bx * bx + by * by < (14 + radius) * (14 + radius)) continue;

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
  let h = evaluatePlanetaryReliefM(eastM, northM, TRANQUILITY_TERRAIN_META);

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
 * combining canonical Tranquility Base relief and spherical lunar curvature drop:
 *   `z_surface = h + evaluateLunarCurvatureDropM(eastM, northM)`.
 */
export function getSurfaceEnuZ(eastM: number, northM: number, boulderFieldEnabled = true): number {
  const h = sampleTerrainElevation(eastM, northM, boulderFieldEnabled);
  return h + evaluateLunarCurvatureDropM(eastM, northM);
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
    // A step of 0.35 x altitude cannot tunnel through terrain with slopes below ~1.8,
    // so it needs no upper cap; near the surface it shrinks to resolve boulders.
    const step = altPrev < 6 ? 0.35 : altPrev * 0.35;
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
  return TRANQUILITY_TERRAIN_META;
}
