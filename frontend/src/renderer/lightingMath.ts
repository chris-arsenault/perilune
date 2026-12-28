/**
 * Pure-TypeScript analytical solar illumination, planetary eclipse umbra/penumbra
 * ray-tracing, and zero-allocation lighting transforms for the Perilune renderer.
 *
 * Zero DOM, WebGL, or React dependencies.
 */

import {
  DEG_TO_RAD,
  EARTH_RADIUS,
  MOON_RADIUS,
  type TerrainPatchMeta,
  type Vec3,
} from "../contracts";
import { clamp, vec3Normalize, type Mat4, type Vec3Mut } from "./math";

/** Maximum number of analytical Tranquility Base craters packed into `OCCLUDER_FS` uniforms. */
export const MAX_SHADER_CRATERS = 8;

/** Mean angular radius of the Sun disk at 1 AU (0.2666 deg = 0.004654 rad). */
export const SOLAR_ANGULAR_RADIUS_RAD = 0.2666 * DEG_TO_RAD;

/**
 * Historical KSC LC-39A liftoff solar direction (`1969-07-16 13:32 UTC`, 09:32 EDT):
 * morning sun in the East-Southeast (~100 deg azimuth, ~47 deg elevation).
 */
export const KSC_LAUNCH_SUN_DIR_ENU: Vec3 = vec3Normalize([
  Math.cos(47 * DEG_TO_RAD) * Math.sin(100 * DEG_TO_RAD),
  Math.cos(47 * DEG_TO_RAD) * Math.cos(100 * DEG_TO_RAD),
  Math.sin(47 * DEG_TO_RAD),
]);

/**
 * Historical Apollo 11 Tranquility Base grazing solar direction
 * (`1969-07-20 20:17 UTC`): low 13.8 deg elevation from the East casting
 * dramatic relief across West Crater and Mare Tranquillitatis.
 */
export const TRANQUILITY_SUN_DIR_ENU: Vec3 = vec3Normalize([
  Math.cos(13.8 * DEG_TO_RAD),
  0.05,
  Math.sin(13.8 * DEG_TO_RAD),
]);

/**
 * Historical July 1969 Apollo 11 inertial Sun direction in `EARTH_INERTIAL` /
 * `MOON_INERTIAL` frames: Northern summer declination (+21 deg Z), illuminating
 * the Moon at First Quarter with grazing morning sun at Tranquility Base (+23.5 deg E)
 * and casting real Earth & Moon shadows for orbital night passages.
 */
export const APOLLO11_SUN_DIR_ECI: Vec3 = vec3Normalize([0.17, -0.92, 0.35]);

/**
 * Historical Apollo 11 Pacific Recovery Zone dawn solar direction
 * (`1969-07-24 16:50 UTC`, ~05:50 local): low golden-cyan morning sun at
 * ~18 deg elevation, ~72 deg ENE azimuth over USS Hornet (CV-12).
 */
export const PACIFIC_DAWN_SUN_DIR_ENU: Vec3 = vec3Normalize([
  Math.cos(18 * DEG_TO_RAD) * Math.sin(72 * DEG_TO_RAD),
  Math.cos(18 * DEG_TO_RAD) * Math.cos(72 * DEG_TO_RAD),
  Math.sin(18 * DEG_TO_RAD),
]);

const EARTH_ORIGIN_ECI: Vec3 = [0, 0, 0];

/**
 * Compute exact analytical solar visibility fraction `[0, 1]` for a spacecraft
 * at `vehPosEci` shadowed by a spherical occulting body at `bodyPosEci` with
 * radius `bodyRadiusM` along unit solar direction `sunDirEci` (pointing TO Sun).
 *
 * Models the true finite solar disk (`0.2666 deg` angular radius) to produce:
 * - `1.0` in full direct sunlight
 * - `0.0` in full geometric umbra
 * - Smooth C1 penumbra transition `(0, 1)` across the solar disk limb
 * - Physically accurate annular minimum if `thetaBody < thetaSun`
 *
 * Pure scalar arithmetic with ZERO heap allocations.
 */
export function computePlanetaryEclipseFactor(
  vehPosEci: Vec3,
  bodyPosEci: Vec3,
  bodyRadiusM: number,
  sunDirEci: Vec3
): number {
  if (!Number.isFinite(bodyRadiusM) || bodyRadiusM <= 0) {
    return 1.0;
  }

  const sunLen = Math.hypot(sunDirEci[0], sunDirEci[1], sunDirEci[2]);
  if (!Number.isFinite(sunLen) || sunLen <= 1e-12) {
    return 1.0;
  }
  const invSun = 1 / sunLen;
  const sx = sunDirEci[0] * invSun;
  const sy = sunDirEci[1] * invSun;
  const sz = sunDirEci[2] * invSun;

  // Vector from spacecraft to occulting body center
  const rx = bodyPosEci[0] - vehPosEci[0];
  const ry = bodyPosEci[1] - vehPosEci[1];
  const rz = bodyPosEci[2] - vehPosEci[2];

  // Projection along direction toward Sun: if <= 0, body is behind vehicle
  const proj = rx * sx + ry * sy + rz * sz;
  if (!Number.isFinite(proj) || proj <= 0) {
    return 1.0;
  }

  const distSq = rx * rx + ry * ry + rz * rz;
  const dist = Math.sqrt(distSq);
  if (dist <= bodyRadiusM) {
    return 0.0;
  }

  // Angular radius of occulting body & angular separation from Sun center
  const thetaBody = Math.asin(clamp(bodyRadiusM / dist, 0, 1));
  const thetaSun = SOLAR_ANGULAR_RADIUS_RAD;
  const perpSq = Math.max(0, distSq - proj * proj);
  const sep = Math.atan2(Math.sqrt(perpSq), proj);

  // Completely outside penumbra cone
  if (sep >= thetaBody + thetaSun) {
    return 1.0;
  }

  // Total eclipse umbra when occulting body subtends >= solar disk
  if (thetaBody >= thetaSun) {
    if (sep <= thetaBody - thetaSun) {
      return 0.0;
    }
    const u = clamp((sep - (thetaBody - thetaSun)) / (2 * thetaSun), 0, 1);
    return u * u * (3 - 2 * u);
  }

  // Annular / partial transit (body appears smaller than solar disk)
  const ratio = thetaBody / thetaSun;
  const minVis = Math.max(0, 1 - ratio * ratio);
  if (sep <= thetaSun - thetaBody) {
    return minVis;
  }
  const u = clamp((sep - (thetaSun - thetaBody)) / (2 * thetaBody), 0, 1);
  const smooth = u * u * (3 - 2 * u);
  return minVis + (1 - minVis) * smooth;
}

/**
 * Compute combined Sun visibility `[0, 1]` in Earth-Moon cislunar space,
 * accounting for both Earth (`[0, 0, 0]`) and Moon (`moonPosEci`) shadows.
 *
 * Zero heap allocations.
 */
export function computeCislunarSunVisibility(
  vehPosEci: Vec3,
  moonPosEci: Vec3,
  sunDirEci: Vec3
): number {
  const earthVis = computePlanetaryEclipseFactor(
    vehPosEci,
    EARTH_ORIGIN_ECI,
    EARTH_RADIUS,
    sunDirEci
  );
  const moonVis = computePlanetaryEclipseFactor(vehPosEci, moonPosEci, MOON_RADIUS, sunDirEci);
  return earthVis < moonVis ? earthVis : moonVis;
}

/**
 * Transform local 3D point `(lx, ly, lz)` by column-major 4x4 matrix `m`
 * into `out` (zero heap allocations).
 */
export function transformPointMat4Into(
  m: Mat4,
  lx: number,
  ly: number,
  lz: number,
  out: Vec3Mut
): void {
  out[0] = m[0] * lx + m[4] * ly + m[8] * lz + m[12];
  out[1] = m[1] * lx + m[5] * ly + m[9] * lz + m[13];
  out[2] = m[2] * lx + m[6] * ly + m[10] * lz + m[14];
}

/**
 * Transform local 3D direction `(dx, dy, dz)` by the upper 3x3 of column-major
 * 4x4 matrix `m` into `out` (zero heap allocations).
 */
export function transformDirMat4Into(
  m: Mat4,
  dx: number,
  dy: number,
  dz: number,
  out: Vec3Mut
): void {
  out[0] = m[0] * dx + m[4] * dy + m[8] * dz;
  out[1] = m[1] * dx + m[5] * dy + m[9] * dz;
  out[2] = m[2] * dx + m[6] * dy + m[10] * dz;
}

/**
 * Pack up to `MAX_SHADER_CRATERS` (8) major lunar craters from `TerrainPatchMeta`
 * into a pre-allocated `Float32Array(32)` formatted as `[x, y, radiusM, depthM]`
 * per crater for GPU heightfield ray-marched crater self-shadowing.
 *
 * Returns the packed crater count in `[0, MAX_SHADER_CRATERS]`. Zero per-frame
 * allocations when called on `setTerrainMeta`.
 */
export function packCraterUniformData(
  meta: TerrainPatchMeta | null | undefined,
  outData: Float32Array
): number {
  outData.fill(0);
  if (!meta || meta.craters.length === 0) {
    return 0;
  }

  const craters = meta.craters;
  const maxSlots = Math.min(MAX_SHADER_CRATERS, Math.floor(outData.length / 4));
  if (maxSlots <= 0) {
    return 0;
  }

  // If all craters fit directly, pack in canonical order (preserves West Crater, Little West, etc.)
  if (craters.length <= maxSlots) {
    let count = 0;
    for (let i = 0; i < craters.length; i++) {
      const c = craters[i];
      if (
        !Number.isFinite(c.centerEnuM[0]) ||
        !Number.isFinite(c.centerEnuM[1]) ||
        !Number.isFinite(c.radiusM) ||
        !Number.isFinite(c.depthM) ||
        c.radiusM <= 0 ||
        c.depthM <= 0
      ) {
        continue;
      }
      const o = count * 4;
      outData[o] = c.centerEnuM[0];
      outData[o + 1] = c.centerEnuM[1];
      outData[o + 2] = c.radiusM;
      outData[o + 3] = c.depthM;
      count++;
    }
    return count;
  }

  // More than 8 craters: select top `maxSlots` by visual prominence (radius * depth)
  const sorted = [...craters].sort((a, b) => b.radiusM * b.depthM - a.radiusM * a.depthM);
  let count = 0;
  for (let i = 0; i < sorted.length && count < maxSlots; i++) {
    const c = sorted[i];
    if (
      !Number.isFinite(c.centerEnuM[0]) ||
      !Number.isFinite(c.centerEnuM[1]) ||
      !Number.isFinite(c.radiusM) ||
      !Number.isFinite(c.depthM) ||
      c.radiusM <= 0 ||
      c.depthM <= 0
    ) {
      continue;
    }
    const o = count * 4;
    outData[o] = c.centerEnuM[0];
    outData[o + 1] = c.centerEnuM[1];
    outData[o + 2] = c.radiusM;
    outData[o + 3] = c.depthM;
    count++;
  }
  return count;
}
