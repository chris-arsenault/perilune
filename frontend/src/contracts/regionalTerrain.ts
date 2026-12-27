/**
 * Regional Mare Tranquillitatis relief along the 480 km approach corridor.
 *
 * The single surface definition for the whole descent: physics (altitude, contact,
 * Landing Radar) and the renderer both evaluate `evaluatePlanetaryReliefM`, so the
 * ground the radar measures is the ground on screen.
 */

import type { TerrainPatchMeta } from "./physics";
import { evaluateCanonicalTranquilityReliefM } from "./terrainMath";

/** Named historical landmark crater along the 480 km Apollo 11 Mare Tranquillitatis corridor. */
export interface RegionalCraterFeature {
  readonly id: string;
  readonly name: string;
  readonly centerEnuM: readonly [number, number];
  readonly radiusM: number;
  readonly depthM: number;
  readonly rimHeightM: number;
  readonly hasCentralPeak?: boolean;
}

/** Named lunar promontory / ridge massif along the Apollo 11 approach corridor. */
export interface RegionalMassifFeature {
  readonly id: string;
  readonly name: string;
  readonly centerEnuM: readonly [number, number];
  readonly radiusXM: number;
  readonly radiusYM: number;
  readonly angleRad: number;
  readonly heightM: number;
}

/**
 * 14 authentic Apollo 11 Mare Tranquillitatis approach landmark craters from
 * PDI (~480 km East) down to the Tranquility Base approach corridor (~6.8 km East),
 * plus downrange Aldrin crater to the West.
 */
export const APOLLO11_REGIONAL_CRATERS: readonly RegionalCraterFeature[] = [
  {
    id: "censorinus-f",
    name: "Censorinus F",
    centerEnuM: [458_000, 14_000],
    radiusM: 6_200,
    depthM: 520,
    rimHeightM: 115,
  },
  {
    id: "censorinus",
    name: "Censorinus",
    centerEnuM: [412_000, -18_000],
    radiusM: 4_600,
    depthM: 680,
    rimHeightM: 155,
  },
  {
    id: "maskelyne",
    name: "Maskelyne",
    centerEnuM: [340_000, 22_000],
    radiusM: 11_400,
    depthM: 790,
    rimHeightM: 195,
    hasCentralPeak: true,
  },
  {
    id: "maskelyne-a",
    name: "Maskelyne A",
    centerEnuM: [298_000, -11_000],
    radiusM: 5_800,
    depthM: 540,
    rimHeightM: 120,
  },
  {
    id: "maskelyne-w",
    name: "Maskelyne W",
    centerEnuM: [246_000, 8_500],
    radiusM: 4_200,
    depthM: 440,
    rimHeightM: 98,
  },
  {
    id: "maskelyne-b",
    name: "Maskelyne B",
    centerEnuM: [205_000, -14_500],
    radiusM: 4_900,
    depthM: 410,
    rimHeightM: 92,
  },
  {
    id: "sabine-east",
    name: "Sabine Approach Rim",
    centerEnuM: [112_000, 14_000],
    radiusM: 8_200,
    depthM: 620,
    rimHeightM: 150,
  },
  {
    id: "ritter-basin",
    name: "Ritter Basin",
    centerEnuM: [94_000, -15_500],
    radiusM: 9_600,
    depthM: 720,
    rimHeightM: 165,
  },
  {
    id: "moltke",
    name: "Moltke",
    centerEnuM: [52_500, -6_800],
    radiusM: 3_300,
    depthM: 480,
    rimHeightM: 112,
  },
  {
    id: "armstrong",
    name: "Armstrong",
    centerEnuM: [38_000, 5_200],
    radiusM: 2_300,
    depthM: 310,
    rimHeightM: 68,
  },
  {
    id: "us-1",
    name: "US-1 Crater",
    centerEnuM: [23_500, 2_400],
    radiusM: 1_450,
    depthM: 195,
    rimHeightM: 44,
  },
  {
    id: "sidewinder",
    name: "Sidewinder",
    centerEnuM: [14_200, -2_800],
    radiusM: 920,
    depthM: 125,
    rimHeightM: 28,
  },
  {
    id: "cat-approach",
    name: "Cat Approach Crater",
    centerEnuM: [6_800, 1_150],
    radiusM: 480,
    depthM: 68,
    rimHeightM: 15,
  },
  {
    id: "aldrin-west",
    name: "Aldrin",
    centerEnuM: [-24_000, 4_200],
    radiusM: 1_750,
    depthM: 230,
    rimHeightM: 52,
  },
];

/** Sculpted lunar promontories & escarpments along the Apollo 11 ground track. */
export const APOLLO11_REGIONAL_MASSIFS: readonly RegionalMassifFeature[] = [
  {
    id: "mount-marilyn",
    name: "Mount Marilyn",
    centerEnuM: [278_000, -10_500],
    radiusXM: 9_500,
    radiusYM: 5_200,
    angleRad: 0.42,
    heightM: 480,
  },
  {
    id: "boot-hill",
    name: "Boot Hill",
    centerEnuM: [236_000, -6_200],
    radiusXM: 6_000,
    radiusYM: 3_400,
    angleRad: -0.28,
    heightM: 290,
  },
  {
    id: "duke-island",
    name: "Duke Island",
    centerEnuM: [186_000, 7_800],
    radiusXM: 7_500,
    radiusYM: 3_800,
    angleRad: 0.18,
    heightM: 240,
  },
  {
    id: "ritter-sabine-ridge",
    name: "Ritter-Sabine Ridge",
    centerEnuM: [96_000, 1_200],
    radiusXM: 4_800,
    radiusYM: 11_500,
    angleRad: 0.14,
    heightM: 210,
  },
];

/** Blend width (m) outside Tranquility Base patch where local relief merges smoothly into regional relief. */
const PATCH_BLEND_MARGIN_M = 800;

/** Spatial cell size (m) for deterministic macro mare craters (radius 1.6..5.2 km). */
export const MACRO_CRATER_CELL_M = 14_000;
/** Spatial cell size (m) for deterministic medium sub-craters (radius 200..940 m). */
export const MEDIUM_CRATER_CELL_M = 2_400;

/** Fast deterministic 2D integer hash in `[0, 1)` (zero heap allocations). */
export function regionalHash2D(ix: number, iy: number, salt: number): number {
  let h =
    (Math.imul(ix | 0, 374761393) +
      Math.imul(iy | 0, 668265263) +
      Math.imul(salt | 0, 1442695041)) |
    0;
  h = Math.imul(h ^ (h >>> 13), 1274126177);
  h = h ^ (h >>> 16);
  return (h >>> 0) / 4294967296;
}

/** Cubic Hermite smoothstep in `[0, 1]`. */
export function smoothstep01(t: number): number {
  const u = t < 0 ? 0 : t > 1 ? 1 : t;
  return u * u * (3 - 2 * u);
}

/**
 * Smooth lunar impact crater profile (m) with flat-ish bowl floor, steep inner
 * wall, raised crest at `u = 1`, decaying ejecta blanket reaching 0 smoothly at
 * `u = 2.1`, and optional central peak (e.g. Maskelyne).
 */
function evaluateRegionalCraterProfile(
  dx: number,
  dy: number,
  radiusM: number,
  depthM: number,
  rimHeightM: number,
  hasCentralPeak = false
): number {
  const maxR = radiusM * 2.1;
  const rSq = dx * dx + dy * dy;
  if (rSq >= maxR * maxR) {
    return 0;
  }
  const r = Math.sqrt(rSq);
  const u = r / radiusM;
  if (u < 1.0) {
    const t = u * u;
    let h = -depthM * (1 - t) * (1 - 0.35 * t) + rimHeightM * t * t;
    if (hasCentralPeak && u < 0.28) {
      const p = 1 - u / 0.28;
      h += depthM * 0.28 * p * p * (3 - 2 * p);
    }
    return h;
  }
  const s = (u - 1.0) / 1.1;
  const w = 1 - s;
  return rimHeightM * w * w * (1 + 2 * s) * Math.exp(-1.1 * s);
}

/** Smooth oriented elongated massif / promontory profile (m). */
function evaluateMassifProfile(x: number, y: number, massif: RegionalMassifFeature): number {
  const dx = x - massif.centerEnuM[0];
  const dy = y - massif.centerEnuM[1];
  const maxBound = Math.max(massif.radiusXM, massif.radiusYM) * 1.45;
  if (Math.abs(dx) > maxBound || Math.abs(dy) > maxBound) {
    return 0;
  }
  const c = Math.cos(massif.angleRad);
  const s = Math.sin(massif.angleRad);
  const lx = (dx * c + dy * s) / massif.radiusXM;
  const ly = (-dx * s + dy * c) / massif.radiusYM;
  const uSq = lx * lx + ly * ly;
  if (uSq >= 1.96) {
    return 0;
  }
  const u = Math.sqrt(uSq) / 1.4;
  const falloff = 1 - u;
  // Crisp sculpted ridge dome with subtle secondary shoulder
  const dome = falloff * falloff * (1 + 1.4 * u);
  const crest = Math.exp(-uSq * 2.8);
  return massif.heightM * (0.45 * dome + 0.55 * crest);
}

/**
 * Evaluate hashed procedural crater contribution from a 3x3 cell neighborhood
 * at either the macro (`14 km`) or medium (`2.4 km`) lunar scale. Zero heap
 * allocations per call.
 */
function evaluateHashedCraterLayer(
  xEastM: number,
  yNorthM: number,
  cellSizeM: number,
  occupancy: number,
  minRadiusM: number,
  maxRadiusM: number,
  depthRatioMin: number,
  depthRatioMax: number,
  salt: number
): number {
  const baseIx = Math.floor(xEastM / cellSizeM);
  const baseIy = Math.floor(yNorthM / cellSizeM);
  let sum = 0;

  for (let oy = -1; oy <= 1; oy++) {
    const iy = baseIy + oy;
    for (let ox = -1; ox <= 1; ox++) {
      const ix = baseIx + ox;
      if (regionalHash2D(ix, iy, salt) > occupancy) {
        continue;
      }
      // Keep center within [0.22, 0.78] of cell so 2.1*maxRadius never escapes 3x3 neighborhood
      const fx = 0.22 + 0.56 * regionalHash2D(ix, iy, salt + 1);
      const fy = 0.22 + 0.56 * regionalHash2D(ix, iy, salt + 2);
      const cx = (ix + fx) * cellSizeM;
      const cy = (iy + fy) * cellSizeM;

      const uSize = regionalHash2D(ix, iy, salt + 3);
      // Skew size distribution toward smaller craters (realistic power-law lunar cratering)
      const radiusM = minRadiusM + (maxRadiusM - minRadiusM) * (uSize * uSize);
      const maxR = radiusM * 2.1;
      const dx = xEastM - cx;
      const dy = yNorthM - cy;
      if (dx * dx + dy * dy >= maxR * maxR) {
        continue;
      }

      const depthRatio =
        depthRatioMin + (depthRatioMax - depthRatioMin) * regionalHash2D(ix, iy, salt + 4);
      const depthM = radiusM * depthRatio;
      const rimHeightM = depthM * (0.2 + 0.06 * regionalHash2D(ix, iy, salt + 5));
      sum += evaluateRegionalCraterProfile(dx, dy, radiusM, depthM, rimHeightM, false);
    }
  }

  return sum;
}

/**
 * Evaluate pure regional Mare Tranquillitatis selenographic relief (m):
 * - 14 Apollo 11 approach landmark craters (Maskelyne, Censorinus, Ritter, Sabine, Moltke, US-1, Sidewinder, Cat, ...)
 * - 4 Apollo 11 landmark massifs (Mount Marilyn, Boot Hill, Duke Island, Ritter-Sabine Ridge)
 * - Two-scale deterministic spatial-hashed procedural lunar craters (macro 1.6-5.2 km, medium 200-940 m)
 * - Crisp-crested sinuous maria wrinkle ridges (dorsa) & broad mare basin undulation
 */
function evaluateRegionalReliefM(xEastM: number, yNorthM: number): number {
  // 1. Sinuous maria wrinkle ridges (dorsa) with smooth crisp crests + broad mare basin relief
  const warp1 = 1850 * Math.sin(yNorthM * 0.000085 + 0.6) + 780 * Math.cos(xEastM * 0.00011 - 0.9);
  const s1 = Math.sin((xEastM * 0.94 + yNorthM * 0.34 + warp1) * 0.00022);
  const ridge1 = Math.pow(Math.max(0, 1 - Math.sqrt(s1 * s1 + 0.004)), 3.2);
  const env1 = 0.55 + 0.45 * Math.sin(yNorthM * 0.000045 + xEastM * 0.000018);

  const warp2 = 920 * Math.cos(yNorthM * 0.00021 - 1.3);
  const s2 = Math.sin((xEastM * 0.78 - yNorthM * 0.62 + warp2) * 0.00048);
  const ridge2 = Math.pow(Math.max(0, 1 - Math.sqrt(s2 * s2 + 0.004)), 3.8);
  const env2 = 0.5 + 0.5 * Math.cos(xEastM * 0.00007 - yNorthM * 0.00009);

  let h =
    118 * ridge1 * env1 +
    52 * ridge2 * env2 +
    32 * Math.sin(xEastM * 0.000055 + 0.3) * Math.cos(yNorthM * 0.000062 - 0.5) +
    14 * Math.sin(xEastM * 0.00023 - yNorthM * 0.00019 + 1.2);

  // 2. Named Apollo 11 landmark craters along the 480 km corridor
  for (let i = 0; i < APOLLO11_REGIONAL_CRATERS.length; i++) {
    const c = APOLLO11_REGIONAL_CRATERS[i];
    h += evaluateRegionalCraterProfile(
      xEastM - c.centerEnuM[0],
      yNorthM - c.centerEnuM[1],
      c.radiusM,
      c.depthM,
      c.rimHeightM,
      c.hasCentralPeak ?? false
    );
  }

  // 3. Named Apollo 11 landmark massifs / promontories
  for (let i = 0; i < APOLLO11_REGIONAL_MASSIFS.length; i++) {
    h += evaluateMassifProfile(xEastM, yNorthM, APOLLO11_REGIONAL_MASSIFS[i]);
  }

  // 4. Two-scale deterministic spatial-hashed lunar craters
  // Macro mare craters: cell 14 km, radius 1.6-5.2 km, bowl depth ~120-480 m
  h += evaluateHashedCraterLayer(
    xEastM,
    yNorthM,
    MACRO_CRATER_CELL_M,
    0.62,
    1_600,
    5_200,
    0.075,
    0.115,
    101
  );
  // Medium sub-craters: cell 2.4 km, radius 200-940 m, bowl depth ~20-125 m
  h += evaluateHashedCraterLayer(
    xEastM,
    yNorthM,
    MEDIUM_CRATER_CELL_M,
    0.58,
    200,
    940,
    0.095,
    0.145,
    709
  );

  return h;
}

/**
 * Evaluate deterministic planetary lunar surface relief (m) relative to the
 * mean lunar sphere anywhere across the 480 km Apollo 11 corridor and beyond.
 *
 * Strictly inside the Tranquility Base patch (`meta.boundsMinEnuM..meta.boundsMaxEnuM`),
 * returns the exact `evaluateCanonicalTranquilityReliefM(xEastM, yNorthM, meta.craters)`. Outside the
 * patch border, blends with C1 cubic-Hermite continuity over `800 m` into the
 * regional Mare Tranquillitatis relief field (zero border discontinuity).
 */
export function evaluatePlanetaryReliefM(
  xEastM: number,
  yNorthM: number,
  meta: TerrainPatchMeta
): number {
  const minX = meta.boundsMinEnuM[0];
  const minY = meta.boundsMinEnuM[1];
  const maxX = meta.boundsMaxEnuM[0];
  const maxY = meta.boundsMaxEnuM[1];

  const dOutX = xEastM < minX ? minX - xEastM : xEastM > maxX ? xEastM - maxX : 0;
  const dOutY = yNorthM < minY ? minY - yNorthM : yNorthM > maxY ? yNorthM - maxY : 0;

  if (dOutX === 0 && dOutY === 0) {
    return evaluateCanonicalTranquilityReliefM(xEastM, yNorthM, meta.craters);
  }

  const dOut = Math.hypot(dOutX, dOutY);
  if (dOut >= PATCH_BLEND_MARGIN_M) {
    return evaluateRegionalReliefM(xEastM, yNorthM);
  }

  const s = smoothstep01(dOut / PATCH_BLEND_MARGIN_M);
  const localH = evaluateCanonicalTranquilityReliefM(xEastM, yNorthM, meta.craters);
  const regionalH = evaluateRegionalReliefM(xEastM, yNorthM);
  return (1 - s) * localH + s * regionalH;
}
