/**
 * Procedural Apollo 11 planetary & Tranquility Base lunar terrain elevation
 * evaluator, marching-squares topographic contour extractor, sculpted regional
 * lunar topography + solid horizon-to-horizon depth-occluder mesh, and crater
 * hazard markers.
 *
 * Pure TypeScript with zero `src/physics/` or WebGL/DOM dependencies.
 * All coordinates are in Local Landing Site ENU meters (`+X` East, `+Y` North,
 * `+Z` Up).
 */

import {
  MOON_RADIUS,
  TRANQUILITY_LAT_DEG,
  TRANQUILITY_LON_DEG,
  type CraterDef,
  type TerrainPatchMeta,
  type Vec3,
} from "../../contracts";
import { LineSegmentBatch, SolidMeshBuilder, type SolidMeshData } from "../lineBuffer";
import { clamp, worldToCameraRelative, type Vec3Mut } from "../math";
import { PALETTE, type Rgba } from "../palette";

/** Single 3D contour line segment extracted by marching squares. */
export interface ContourSegment {
  p0: Vec3Mut;
  p1: Vec3Mut;
  levelM: number;
  isMajor: boolean;
}

/** Static GPU-ready Tranquility Base terrain patch geometry anchored at `originEnuM`. */
export interface TerrainPatchGeometry {
  originEnuM: Vec3;
  contourBatch: LineSegmentBatch;
  craterLabelBatch: LineSegmentBatch;
  occluderMesh: SolidMeshData;
}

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

/** Adaptive altitude LOD band for the cached regional curved lunar surface patch. */
export type RegionalAltitudeBand = "HIGH" | "MID" | "LOW";

/** Snapped lattice cache key identifying a regional lunar patch instance. */
export interface RegionalLunarPatchKey {
  readonly band: RegionalAltitudeBand;
  readonly centerXEnuM: number;
  readonly centerYEnuM: number;
  readonly spanM: number;
  readonly cellStepM: number;
}

/**
 * Cached GPU-ready sculpted regional lunar surface patch anchored at `originEnuM`.
 *
 * All vertex & line coordinates are stored in float32 relative to `originEnuM`
 * (subtracted in float64 at build time) for sub-millimeter precision across the
 * full 480 km approach corridor.
 */
export interface RegionalLunarPatch {
  readonly key: RegionalLunarPatchKey;
  readonly originEnuM: Vec3;
  /** Sculpted E–W / N–S topographic profile lines (no diagonal triangle edges). */
  readonly wireframeBatch: LineSegmentBatch;
  /** Landmark & hashed procedural crater rim rings, inner terraces, and massif contours. */
  readonly craterRimBatch: LineSegmentBatch;
  /** Watertight solid curved lunar occluder + spherical horizon skirt. */
  readonly occluderMesh: SolidMeshData;
}

/** Authentic fallback Tranquility Base metadata used before worker `READY` arrives. */
export const DEFAULT_TERRAIN_META: TerrainPatchMeta = {
  originLatDeg: TRANQUILITY_LAT_DEG,
  originLonDeg: TRANQUILITY_LON_DEG,
  boundsMinEnuM: [-1200, -1000],
  boundsMaxEnuM: [1400, 1000],
  craters: [
    {
      id: "west-crater",
      name: "West Crater",
      centerEnuM: [180, -35],
      radiusM: 95,
      depthM: 22,
      rimHeightM: 5.5,
      boulderDensity: 0.92,
    },
    {
      id: "little-west",
      name: "Little West Crater",
      centerEnuM: [-110, 18],
      radiusM: 18,
      depthM: 4.2,
      rimHeightM: 1.1,
      boulderDensity: 0.35,
    },
    {
      id: "double-crater",
      name: "Double Crater",
      centerEnuM: [-185, -80],
      radiusM: 24,
      depthM: 5.4,
      rimHeightM: 1.4,
      boulderDensity: 0.25,
    },
    {
      id: "north-rim",
      name: "Tranquility North Bowl",
      centerEnuM: [420, 260],
      radiusM: 75,
      depthM: 14.5,
      rimHeightM: 3.4,
      boulderDensity: 0.4,
    },
    {
      id: "south-crater",
      name: "South Mare Crater",
      centerEnuM: [-320, -310],
      radiusM: 64,
      depthM: 11.5,
      rimHeightM: 2.6,
      boulderDensity: 0.2,
    },
  ],
  nominalLandingSiteEnuM: [0, 0, 0],
  actualTranquilityBaseEnuM: [-165, -20, 0],
};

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
const MACRO_CRATER_CELL_M = 14_000;
/** Spatial cell size (m) for deterministic medium sub-craters (radius 200..940 m). */
const MEDIUM_CRATER_CELL_M = 2_400;

/** Fast deterministic 2D integer hash in `[0, 1)` (zero heap allocations). */
function hash2D(ix: number, iy: number, salt: number): number {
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
function smoothstep01(t: number): number {
  const u = clamp(t, 0, 1);
  return u * u * (3 - 2 * u);
}

/** Linear RGBA interpolation helper. */
function lerpRgba(a: Rgba, b: Rgba, t: number, alphaMult = 1): Rgba {
  const u = clamp(t, 0, 1);
  const inv = 1 - u;
  return [
    a[0] * inv + b[0] * u,
    a[1] * inv + b[1] * u,
    a[2] * inv + b[2] * u,
    (a[3] * inv + b[3] * u) * alphaMult,
  ];
}

/**
 * Exact spherical lunar curvature vertical drop (m, `<= 0`) relative to the
 * Local ENU tangent plane at Tranquility Base `(0, 0)`.
 */
export function lunarCurvatureDropM(xEastM: number, yNorthM: number): number {
  const rSq = xEastM * xEastM + yNorthM * yNorthM;
  const maxR = MOON_RADIUS * 0.985;
  const clampedRSq = Math.min(rSq, maxR * maxR);
  return Math.sqrt(MOON_RADIUS * MOON_RADIUS - clampedRSq) - MOON_RADIUS;
}

/**
 * Evaluate local selenographic terrain relief (m) relative to the mean lunar
 * sphere at `(xEastM, yNorthM)` from `TerrainPatchMeta.craters` plus subtle
 * deterministic mare undulation.
 */
export function evaluateLocalReliefM(
  xEastM: number,
  yNorthM: number,
  meta: TerrainPatchMeta
): number {
  // Subtle low-frequency Mare Tranquillitatis undulation (~0.75 m amplitude)
  let h =
    0.42 * Math.sin(xEastM * 0.0065 + 0.4) * Math.cos(yNorthM * 0.0058 - 0.3) +
    0.26 * Math.sin(xEastM * 0.014 - yNorthM * 0.011 + 1.1) +
    0.14 * Math.cos(xEastM * 0.028 + yNorthM * 0.023);

  for (const crater of meta.craters) {
    const dx = xEastM - crater.centerEnuM[0];
    const dy = yNorthM - crater.centerEnuM[1];
    const r = Math.hypot(dx, dy);
    const u = r / Math.max(crater.radiusM, 1);

    if (u <= 1.0) {
      // Smooth C1 parabolic bowl floor (-depthM at center) rising to +rimHeightM at rim (u = 1)
      const t = u * u;
      h += -crater.depthM * (1 - t) + crater.rimHeightM * (t * t);
    } else if (u < 2.4) {
      // Smooth decaying ejecta blanket outside the rim
      const s = (u - 1.0) / 1.4;
      const w = 1 - s;
      h += crater.rimHeightM * w * w * (1 + 2 * s) * Math.exp(-1.15 * s);
    }
  }

  return h;
}

/**
 * Evaluate full Local ENU Z elevation (m) including both local crater/mare
 * relief and spherical lunar curvature drop.
 */
export function evaluateTerrainElevationM(
  xEastM: number,
  yNorthM: number,
  meta: TerrainPatchMeta
): number {
  return evaluateLocalReliefM(xEastM, yNorthM, meta) + lunarCurvatureDropM(xEastM, yNorthM);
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
      if (hash2D(ix, iy, salt) > occupancy) {
        continue;
      }
      // Keep center within [0.22, 0.78] of cell so 2.1*maxRadius never escapes 3x3 neighborhood
      const fx = 0.22 + 0.56 * hash2D(ix, iy, salt + 1);
      const fy = 0.22 + 0.56 * hash2D(ix, iy, salt + 2);
      const cx = (ix + fx) * cellSizeM;
      const cy = (iy + fy) * cellSizeM;

      const uSize = hash2D(ix, iy, salt + 3);
      // Skew size distribution toward smaller craters (realistic power-law lunar cratering)
      const radiusM = minRadiusM + (maxRadiusM - minRadiusM) * (uSize * uSize);
      const maxR = radiusM * 2.1;
      const dx = xEastM - cx;
      const dy = yNorthM - cy;
      if (dx * dx + dy * dy >= maxR * maxR) {
        continue;
      }

      const depthRatio = depthRatioMin + (depthRatioMax - depthRatioMin) * hash2D(ix, iy, salt + 4);
      const depthM = radiusM * depthRatio;
      const rimHeightM = depthM * (0.2 + 0.06 * hash2D(ix, iy, salt + 5));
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
 * returns the exact `evaluateLocalReliefM(xEastM, yNorthM, meta)`. Outside the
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
    return evaluateLocalReliefM(xEastM, yNorthM, meta);
  }

  const dOut = Math.hypot(dOutX, dOutY);
  if (dOut >= PATCH_BLEND_MARGIN_M) {
    return evaluateRegionalReliefM(xEastM, yNorthM);
  }

  const s = smoothstep01(dOut / PATCH_BLEND_MARGIN_M);
  const localH = evaluateLocalReliefM(xEastM, yNorthM, meta);
  const regionalH = evaluateRegionalReliefM(xEastM, yNorthM);
  return (1 - s) * localH + s * regionalH;
}

/**
 * Evaluate full planetary Local ENU Z elevation (m) including both regional/local
 * relief and exact spherical lunar curvature drop.
 */
export function evaluatePlanetaryElevationM(
  xEastM: number,
  yNorthM: number,
  meta: TerrainPatchMeta
): number {
  return evaluatePlanetaryReliefM(xEastM, yNorthM, meta) + lunarCurvatureDropM(xEastM, yNorthM);
}

/**
 * Extract clean iso-elevation contour segments over a regular 2D height grid
 * using exact 16-case marching squares with linear edge interpolation.
 *
 * `reliefGrid` has dimensions `nx * ny` stored in row-major order `iy * nx + ix`,
 * containing local relief heights above the mean lunar sphere (m). Output 3D
 * segment endpoints include spherical lunar curvature drop + `zLiftM`.
 */
export function extractMarchingSquaresContours(
  reliefGrid: Float32Array,
  nx: number,
  ny: number,
  minX: number,
  maxX: number,
  minY: number,
  maxY: number,
  levels: readonly number[],
  majorStepM: number,
  zLiftM = 0.05
): ContourSegment[] {
  const segments: ContourSegment[] = [];
  if (nx < 2 || ny < 2 || levels.length === 0) {
    return segments;
  }

  const dx = (maxX - minX) / (nx - 1);
  const dy = (maxY - minY) / (ny - 1);

  const interpEdge = (
    edge: number,
    x0: number,
    y0: number,
    v00: number,
    v10: number,
    v11: number,
    v01: number,
    level: number
  ): Vec3Mut => {
    let x = x0;
    let y = y0;
    switch (edge) {
      case 0: {
        const denom = v10 - v00;
        const t = Math.abs(denom) > 1e-8 ? clamp((level - v00) / denom, 0, 1) : 0.5;
        x = x0 + t * dx;
        y = y0;
        break;
      }
      case 1: {
        const denom = v11 - v10;
        const t = Math.abs(denom) > 1e-8 ? clamp((level - v10) / denom, 0, 1) : 0.5;
        x = x0 + dx;
        y = y0 + t * dy;
        break;
      }
      case 2: {
        const denom = v11 - v01;
        const t = Math.abs(denom) > 1e-8 ? clamp((level - v01) / denom, 0, 1) : 0.5;
        x = x0 + t * dx;
        y = y0 + dy;
        break;
      }
      default: {
        const denom = v01 - v00;
        const t = Math.abs(denom) > 1e-8 ? clamp((level - v00) / denom, 0, 1) : 0.5;
        x = x0;
        y = y0 + t * dy;
        break;
      }
    }
    const z = level + lunarCurvatureDropM(x, y) + zLiftM;
    return [x, y, z];
  };

  for (const level of levels) {
    const modMajor = Math.abs(level / majorStepM - Math.round(level / majorStepM));
    const isMajor = modMajor < 0.05;

    for (let iy = 0; iy < ny - 1; iy++) {
      const y0 = minY + iy * dy;
      const row0 = iy * nx;
      const row1 = (iy + 1) * nx;

      for (let ix = 0; ix < nx - 1; ix++) {
        const v00 = reliefGrid[row0 + ix];
        const v10 = reliefGrid[row0 + ix + 1];
        const v11 = reliefGrid[row1 + ix + 1];
        const v01 = reliefGrid[row1 + ix];

        const mask =
          (v00 >= level ? 1 : 0) |
          (v10 >= level ? 2 : 0) |
          (v11 >= level ? 4 : 0) |
          (v01 >= level ? 8 : 0);

        if (mask === 0 || mask === 15) {
          continue;
        }

        const x0 = minX + ix * dx;
        let pairs: readonly (readonly [number, number])[];

        switch (mask) {
          case 1:
          case 14:
            pairs = [[3, 0]];
            break;
          case 2:
          case 13:
            pairs = [[0, 1]];
            break;
          case 3:
          case 12:
            pairs = [[3, 1]];
            break;
          case 4:
          case 11:
            pairs = [[1, 2]];
            break;
          case 6:
          case 9:
            pairs = [[0, 2]];
            break;
          case 7:
          case 8:
            pairs = [[3, 2]];
            break;
          case 5: {
            const centerVal = 0.25 * (v00 + v10 + v11 + v01);
            pairs =
              centerVal >= level
                ? [
                    [3, 2],
                    [0, 1],
                  ]
                : [
                    [3, 0],
                    [1, 2],
                  ];
            break;
          }
          case 10: {
            const centerVal = 0.25 * (v00 + v10 + v11 + v01);
            pairs =
              centerVal >= level
                ? [
                    [3, 0],
                    [1, 2],
                  ]
                : [
                    [3, 2],
                    [0, 1],
                  ];
            break;
          }
          default:
            pairs = [];
            break;
        }

        for (const [e0, e1] of pairs) {
          const p0 = interpEdge(e0, x0, y0, v00, v10, v11, v01, level);
          const p1 = interpEdge(e1, x0, y0, v00, v10, v11, v01, level);
          const segLenSq = (p1[0] - p0[0]) * (p1[0] - p0[0]) + (p1[1] - p0[1]) * (p1[1] - p0[1]);
          if (segLenSq > 1e-6) {
            segments.push({ p0, p1, levelM: level, isMajor });
          }
        }
      }
    }
  }

  return segments;
}

/** Helper to check if a point lies close to a crater rim for brighter rim contour highlighting. */
function isNearCraterRim(x: number, y: number, craters: readonly CraterDef[]): boolean {
  for (const c of craters) {
    const r = Math.hypot(x - c.centerEnuM[0], y - c.centerEnuM[1]);
    if (r >= c.radiusM * 0.72 && r <= c.radiusM * 1.28) {
      return true;
    }
  }
  return false;
}

const terrainGeoCache = new Map<string, TerrainPatchGeometry>();

function terrainMetaKey(meta: TerrainPatchMeta): string {
  const cratersSig = meta.craters
    .map((c) => `${c.id}:${c.centerEnuM[0]},${c.centerEnuM[1]},${c.radiusM},${c.depthM}`)
    .join("|");
  return `${meta.boundsMinEnuM[0]},${meta.boundsMinEnuM[1]}:${meta.boundsMaxEnuM[0]},${meta.boundsMaxEnuM[1]}:${cratersSig}`;
}

/** Lightweight 0 ms empty terrain geometry used before worker `READY` delivers `TerrainPatchMeta`. */
export function createEmptyTerrainPatchGeometry(): TerrainPatchGeometry {
  return {
    originEnuM: [0, 0, 0],
    contourBatch: new LineSegmentBatch(16),
    craterLabelBatch: new LineSegmentBatch(16),
    occluderMesh: new SolidMeshBuilder().build(),
  };
}

/**
 * Build the complete static Tranquility Base topographic contour geometry,
 * crater rim & West Crater boulder hazard overlays, landing target reticles,
 * and smoothly border-feathered solid depth-occluder mesh from `TerrainPatchMeta`.
 *
 * Results are cached by metadata signature so React StrictMode double-mounts
 * and scenario resets reuse the geometry in 0 ms without blocking the UI thread.
 */
export function buildTerrainPatchGeometry(meta: TerrainPatchMeta): TerrainPatchGeometry {
  const cacheKey = terrainMetaKey(meta);
  const cached = terrainGeoCache.get(cacheKey);
  if (cached) {
    return cached;
  }

  const contourBatch = new LineSegmentBatch(8192);
  const craterLabelBatch = new LineSegmentBatch(2048);

  const minX = meta.boundsMinEnuM[0];
  const minY = meta.boundsMinEnuM[1];
  const maxX = meta.boundsMaxEnuM[0];
  const maxY = meta.boundsMaxEnuM[1];

  const borderFeatherDistM = Math.min(180, 0.16 * Math.min(maxX - minX, maxY - minY));
  const edgeAlphaFactor = (x: number, y: number): number => {
    const dEdge = Math.min(x - minX, maxX - x, y - minY, maxY - y);
    return smoothstep01(dEdge / Math.max(borderFeatherDistM, 1));
  };

  // =========================================================================
  // 1. SAMPLE ELEVATION FIELD & BUILD SMOOTHLY FEATHERED SOLID OCCLUDER MESH
  // =========================================================================
  const nx = 64;
  const ny = 64;
  const reliefGrid = new Float32Array(nx * ny);
  const occluder = new SolidMeshBuilder();
  const dx = (maxX - minX) / (nx - 1);
  const dy = (maxY - minY) / (ny - 1);

  let minRelief = Infinity;
  let maxRelief = -Infinity;

  for (let iy = 0; iy < ny; iy++) {
    const y = minY + iy * dy;
    for (let ix = 0; ix < nx; ix++) {
      const x = minX + ix * dx;
      const relief = evaluateLocalReliefM(x, y, meta);
      reliefGrid[iy * nx + ix] = relief;
      if (relief < minRelief) minRelief = relief;
      if (relief > maxRelief) maxRelief = relief;

      // Tuck outer rim smoothly from -0.10 m interior to -0.50 m at the border
      // so the detailed patch meets the regional lunar occluder flush with zero cliff edge.
      const dEdge = Math.min(x - minX, maxX - x, y - minY, maxY - y);
      const borderTuck = 1 - smoothstep01(dEdge / 80);
      const zOcc = relief + lunarCurvatureDropM(x, y) - (0.1 + 0.4 * borderTuck);
      occluder.addVertex(x, y, zOcc);
    }
  }

  for (let iy = 0; iy < ny - 1; iy++) {
    for (let ix = 0; ix < nx - 1; ix++) {
      const i00 = iy * nx + ix;
      const i10 = i00 + 1;
      const i01 = i00 + nx;
      const i11 = i01 + 1;
      occluder.addQuad(i00, i10, i11, i01);
    }
  }

  // =========================================================================
  // 2. MARCHING-SQUARES TOPOGRAPHIC CONTOURS (MAJOR & MINOR, BORDER-FEATHERED)
  // =========================================================================
  const minorStepM = 2.0;
  const majorStepM = 6.0;
  const startLevel = Math.ceil(minRelief / minorStepM) * minorStepM;
  const endLevel = Math.floor(maxRelief / minorStepM) * minorStepM;
  const levels: number[] = [];
  for (let lv = startLevel; lv <= endLevel + 1e-4; lv += minorStepM) {
    levels.push(Math.round(lv * 100) / 100);
  }

  const contourSegs = extractMarchingSquaresContours(
    reliefGrid,
    nx,
    ny,
    minX,
    maxX,
    minY,
    maxY,
    levels,
    majorStepM,
    0.05
  );

  for (const seg of contourSegs) {
    const mx = 0.5 * (seg.p0[0] + seg.p1[0]);
    const my = 0.5 * (seg.p0[1] + seg.p1[1]);
    const fade = edgeAlphaFactor(mx, my);
    if (fade < 0.04) {
      continue;
    }
    const rimHighlight = isNearCraterRim(mx, my, meta.craters);
    const baseColor = rimHighlight
      ? PALETTE.terrainCraterRim
      : seg.isMajor
        ? PALETTE.terrainMajorContour
        : PALETTE.terrainMinorContour;
    const color: Rgba = [baseColor[0], baseColor[1], baseColor[2], baseColor[3] * fade];
    const widthPx = rimHighlight ? 1.35 : seg.isMajor ? 1.2 : 0.85;
    contourBatch.pushSegment(seg.p0, seg.p1, color, widthPx, 0);
  }

  // =========================================================================
  // 3. CURVED LUNAR SURFACE COORDINATE GRID OVER PATCH (FEATHERED, ZERO DIAGONALS)
  // =========================================================================
  const gridSpacingM = 200;
  const sampleSubdiv = 48;
  const startGX = Math.ceil(minX / gridSpacingM) * gridSpacingM;
  const startGY = Math.ceil(minY / gridSpacingM) * gridSpacingM;

  for (let gx = startGX; gx <= maxX; gx += gridSpacingM) {
    let prevPt: Vec3 | null = null;
    for (let s = 0; s <= sampleSubdiv; s++) {
      const y = minY + (s / sampleSubdiv) * (maxY - minY);
      const curPt: Vec3 = [gx, y, evaluateTerrainElevationM(gx, y, meta) + 0.04];
      if (prevPt) {
        const fade = edgeAlphaFactor(gx, 0.5 * (prevPt[1] + y));
        if (fade >= 0.04) {
          const col: Rgba = [
            PALETTE.terrainGrid[0],
            PALETTE.terrainGrid[1],
            PALETTE.terrainGrid[2],
            PALETTE.terrainGrid[3] * fade,
          ];
          contourBatch.pushSegment(prevPt, curPt, col, 0.8, 0);
        }
      }
      prevPt = curPt;
    }
  }

  for (let gy = startGY; gy <= maxY; gy += gridSpacingM) {
    let prevPt: Vec3 | null = null;
    for (let s = 0; s <= sampleSubdiv; s++) {
      const x = minX + (s / sampleSubdiv) * (maxX - minX);
      const curPt: Vec3 = [x, gy, evaluateTerrainElevationM(x, gy, meta) + 0.04];
      if (prevPt) {
        const fade = edgeAlphaFactor(0.5 * (prevPt[0] + x), gy);
        if (fade >= 0.04) {
          const col: Rgba = [
            PALETTE.terrainGrid[0],
            PALETTE.terrainGrid[1],
            PALETTE.terrainGrid[2],
            PALETTE.terrainGrid[3] * fade,
          ];
          contourBatch.pushSegment(prevPt, curPt, col, 0.8, 0);
        }
      }
      prevPt = curPt;
    }
  }

  // =========================================================================
  // 4. LANDING SITE TARGET RETICLES (NOMINAL & ACTUAL TRANQUILITY BASE)
  // =========================================================================
  const pushSiteReticle = (site: Vec3, isActual: boolean): void => {
    const zSurf = evaluateTerrainElevationM(site[0], site[1], meta) + 0.09;
    const center: Vec3 = [site[0], site[1], zSurf];
    const color = isActual ? PALETTE.targetActual : PALETTE.targetNominal;
    const glow = isActual ? 0.45 : 0.15;
    contourBatch.pushCircle(center, [1, 0, 0], [0, 1, 0], 8, 24, color, 1.45, glow);
    contourBatch.pushCircle(center, [1, 0, 0], [0, 1, 0], 22, 32, color, 1.1, glow * 0.6);
    contourBatch.pushCircle(center, [1, 0, 0], [0, 1, 0], 50, 40, color, 0.9, 0);
    contourBatch.pushHorizontalCrosshair(center, 11, 32, color, 1.35, glow);
    // Vertical beacon pin for easy distant recognition
    contourBatch.pushSegment(
      center,
      [center[0], center[1], center[2] + (isActual ? 12 : 7)],
      color,
      1.15,
      glow
    );
  };

  pushSiteReticle(meta.nominalLandingSiteEnuM, false);
  pushSiteReticle(meta.actualTranquilityBaseEnuM, true);

  // =========================================================================
  // 5. CRATER RIMS, MARKERS & WEST CRATER BOULDER HAZARD HATCHING
  // =========================================================================
  for (const crater of meta.craters) {
    const [cx, cy] = crater.centerEnuM;
    const r = crater.radiusM;
    const segs = Math.max(24, Math.min(64, Math.round(r * 0.6)));
    const isHazardous = crater.boulderDensity >= 0.55;
    const rimColor = isHazardous ? PALETTE.terrainHazardAmber : PALETTE.terrainCraterRim;
    const rimGlow = isHazardous ? 0.35 : 0.12;

    // Terrain-conforming crater rim crest ring
    const rimPts: Vec3[] = [];
    for (let i = 0; i < segs; i++) {
      const a = (i / segs) * Math.PI * 2;
      const px = cx + Math.cos(a) * r;
      const py = cy + Math.sin(a) * r;
      const pz = evaluateTerrainElevationM(px, py, meta) + 0.12;
      rimPts.push([px, py, pz]);
    }
    craterLabelBatch.pushPolyline(rimPts, rimColor, isHazardous ? 1.55 : 1.2, rimGlow, true);

    // Subtle radial tick marks around rim
    for (let i = 0; i < 8; i++) {
      const a = (i / 8) * Math.PI * 2;
      const pInX = cx + Math.cos(a) * (r * 0.92);
      const pInY = cy + Math.sin(a) * (r * 0.92);
      const pOutX = cx + Math.cos(a) * (r * 1.12);
      const pOutY = cy + Math.sin(a) * (r * 1.12);
      craterLabelBatch.pushSegment(
        [pInX, pInY, evaluateTerrainElevationM(pInX, pInY, meta) + 0.12],
        [pOutX, pOutY, evaluateTerrainElevationM(pOutX, pOutY, meta) + 0.12],
        rimColor,
        1.05,
        rimGlow * 0.5
      );
    }

    // Center floor elevation marker pin
    const floorZ = evaluateTerrainElevationM(cx, cy, meta) + 0.1;
    craterLabelBatch.pushHorizontalCrosshair(
      [cx, cy, floorZ],
      Math.max(2, r * 0.04),
      Math.max(5, r * 0.12),
      rimColor,
      1.05,
      0
    );

    // Vivid amber/crimson warning hatch inside & around high-boulder-density craters (West Crater!)
    if (crater.boulderDensity >= 0.35) {
      const hatchRadius = r * 1.18;
      const hatchStep = Math.max(12, r * 0.24);
      const hazardColor =
        crater.boulderDensity >= 0.7 ? PALETTE.terrainHazardCrimson : PALETTE.terrainHazardAmber;

      // Diagonal 45-deg warning hatch stripes clipped cleanly to circular hazard apron
      for (let offset = -hatchRadius; offset <= hatchRadius; offset += hatchStep) {
        const halfChord = Math.sqrt(Math.max(0, hatchRadius * hatchRadius - offset * offset));
        if (halfChord < 6) {
          continue;
        }
        const sub = 6;
        const pts: Vec3[] = [];
        for (let k = 0; k <= sub; k++) {
          const t = -halfChord + (k / sub) * (2 * halfChord);
          const lx = (t - offset) * Math.SQRT1_2;
          const ly = (t + offset) * Math.SQRT1_2;
          const px = cx + lx;
          const py = cy + ly;
          pts.push([px, py, evaluateTerrainElevationM(px, py, meta) + 0.14]);
        }
        craterLabelBatch.pushPolyline(pts, hazardColor, 1.0, isHazardous ? 0.28 : 0.1, false);
      }

      // Outer dashed hazard caution ring
      const outerPts: Vec3[] = [];
      for (let i = 0; i <= 48; i++) {
        const a = (i / 48) * Math.PI * 2;
        const px = cx + Math.cos(a) * hatchRadius;
        const py = cy + Math.sin(a) * hatchRadius;
        outerPts.push([px, py, evaluateTerrainElevationM(px, py, meta) + 0.14]);
      }
      craterLabelBatch.pushDashedPolyline(
        outerPts,
        hazardColor,
        1.35,
        isHazardous ? 0.38 : 0.15,
        10,
        7
      );
    }
  }

  const built: TerrainPatchGeometry = {
    originEnuM: [0, 0, 0],
    contourBatch,
    craterLabelBatch,
    occluderMesh: occluder.build(),
  };
  if (terrainGeoCache.size > 8) {
    terrainGeoCache.clear();
  }
  terrainGeoCache.set(cacheKey, built);
  return built;
}

// ============================================================================
// REGIONAL SCULPTED LUNAR SURFACE PATCH (SOLID OCCLUDER + 3D TOPOGRAPHY)
// ============================================================================

interface RegionalBandConfig {
  readonly spanM: number;
  readonly gridCells: number;
  readonly cellStepM: number;
  readonly snapMult: number;
  readonly occDropM: number;
  readonly lineLiftM: number;
}

const REGIONAL_BAND_CONFIGS: Record<RegionalAltitudeBand, RegionalBandConfig> = {
  // alt > 6 km: 180 km sculpted span, 3.75 km cells, snapped every 22.5 km (6x cellStep)
  HIGH: {
    spanM: 180_000,
    gridCells: 48,
    cellStepM: 3_750,
    snapMult: 6,
    occDropM: 4.0,
    lineLiftM: 5.5,
  },
  // 1.5 - 6 km: 50 km sculpted span, 1.0 km cells, snapped every 5.0 km (5x cellStep)
  MID: {
    spanM: 50_000,
    gridCells: 50,
    cellStepM: 1_000,
    snapMult: 5,
    occDropM: 1.2,
    lineLiftM: 1.6,
  },
  // < 1.5 km: 14 km sculpted span, 250 m cells, snapped every 1.5 km (6x cellStep)
  LOW: {
    spanM: 14_000,
    gridCells: 56,
    cellStepM: 250,
    snapMult: 6,
    occDropM: 0.5,
    lineLiftM: 0.35,
  },
};

/**
 * Compute the snapped regional lunar patch key from Eagle's world ENU position,
 * with altitude-band and cell-boundary hysteresis so vertices never swim and
 * rebuilds happen only every ~15-60 seconds.
 */
export function computeRegionalLunarPatchKey(
  vehiclePosEnuM: Vec3,
  prevKey: RegionalLunarPatchKey | null = null
): RegionalLunarPatchKey {
  const vx = vehiclePosEnuM[0];
  const vy = vehiclePosEnuM[1];
  const altM = Math.max(0, vehiclePosEnuM[2] - lunarCurvatureDropM(vx, vy));

  let band: RegionalAltitudeBand;
  if (!prevKey) {
    band = altM > 6_000 ? "HIGH" : altM >= 1_500 ? "MID" : "LOW";
  } else if (prevKey.band === "HIGH") {
    band = altM < 5_600 ? (altM < 1_350 ? "LOW" : "MID") : "HIGH";
  } else if (prevKey.band === "MID") {
    band = altM > 6_400 ? "HIGH" : altM < 1_350 ? "LOW" : "MID";
  } else {
    band = altM > 6_400 ? "HIGH" : altM > 1_650 ? "MID" : "LOW";
  }

  const cfg = REGIONAL_BAND_CONFIGS[band];
  const snapStepM = cfg.cellStepM * cfg.snapMult;

  let centerXEnuM = Math.round(vx / snapStepM) * snapStepM;
  let centerYEnuM = Math.round(vy / snapStepM) * snapStepM;

  // Spatial hysteresis when staying in the same band so crossing a snap midpoint doesn't thrash
  if (prevKey && prevKey.band === band) {
    const keepThreshold = snapStepM * 0.68;
    if (Math.abs(vx - prevKey.centerXEnuM) < keepThreshold) {
      centerXEnuM = prevKey.centerXEnuM;
    }
    if (Math.abs(vy - prevKey.centerYEnuM) < keepThreshold) {
      centerYEnuM = prevKey.centerYEnuM;
    }
  }

  // Normalize -0 to +0 for clean key comparisons
  if (centerXEnuM === 0) centerXEnuM = 0;
  if (centerYEnuM === 0) centerYEnuM = 0;

  return {
    band,
    centerXEnuM,
    centerYEnuM,
    spanM: cfg.spanM,
    cellStepM: cfg.cellStepM,
  };
}

/** Exact equality check for two `RegionalLunarPatchKey` instances. */
export function regionalPatchKeysEqual(
  a: RegionalLunarPatchKey,
  b: RegionalLunarPatchKey
): boolean {
  return (
    a.band === b.band &&
    a.centerXEnuM === b.centerXEnuM &&
    a.centerYEnuM === b.centerYEnuM &&
    a.spanM === b.spanM &&
    a.cellStepM === b.cellStepM
  );
}

/** Bilinear lookup into a regular `n x n` relief grid for occluder-safe crater rim lifting. */
function sampleGridBilinear(
  grid: Float32Array,
  n: number,
  minX: number,
  minY: number,
  cellStepM: number,
  wx: number,
  wy: number
): number {
  const fx = clamp((wx - minX) / cellStepM, 0, n - 1.0001);
  const fy = clamp((wy - minY) / cellStepM, 0, n - 1.0001);
  const ix = Math.floor(fx);
  const iy = Math.floor(fy);
  const tx = fx - ix;
  const ty = fy - iy;
  const row0 = iy * n + ix;
  const row1 = row0 + n;
  const h0 = grid[row0] * (1 - tx) + grid[row0 + 1] * tx;
  const h1 = grid[row1] * (1 - tx) + grid[row1 + 1] * tx;
  return h0 * (1 - ty) + h1 * ty;
}

/**
 * Build a cached, snapped regional curved lunar surface patch centered around
 * Eagle's ground track:
 *   1. Watertight solid depth-occluder mesh (sculpted regional grid + 5-ring
 *      curved spherical lunar horizon skirt out to ~405 km so stars and far-side
 *      geometry NEVER shine through the Moon at any altitude).
 *   2. Sculpted E-W / N-S relief-displaced topographic profile lines (ZERO
 *      diagonal triangle edges), distance-faded from bright cyan-slate near
 *      Eagle to subtle indigo-slate toward the horizon.
 *   3. Crisp crater rim rings, inner terrace contours, and massif elevation
 *      loops for all Apollo 11 landmarks & deterministic hashed lunar craters
 *      inside the active regional window.
 */
export function buildRegionalLunarPatch(
  vehiclePosEnuM: Vec3,
  meta: TerrainPatchMeta,
  explicitKey?: RegionalLunarPatchKey
): RegionalLunarPatch {
  const key = explicitKey ?? computeRegionalLunarPatchKey(vehiclePosEnuM, null);
  const cfg = REGIONAL_BAND_CONFIGS[key.band];
  const cells = cfg.gridCells;
  const n = cells + 1;
  const cellStepM = cfg.cellStepM;
  const halfSpanM = cfg.spanM * 0.5;
  const cx = key.centerXEnuM;
  const cy = key.centerYEnuM;
  const originZ = lunarCurvatureDropM(cx, cy);
  const originEnuM: Vec3 = [cx, cy, originZ];

  const minX = cx - halfSpanM;
  const minY = cy - halfSpanM;

  const patchMinX = meta.boundsMinEnuM[0];
  const patchMaxX = meta.boundsMaxEnuM[0];
  const patchMinY = meta.boundsMinEnuM[1];
  const patchMaxY = meta.boundsMaxEnuM[1];

  const depthInsidePatch = (x: number, y: number): number =>
    Math.min(x - patchMinX, patchMaxX - x, y - patchMinY, patchMaxY - y);

  // =========================================================================
  // 1. SAMPLE REGIONAL ELEVATION GRID & BUILD SOLID CURVED OCCLUDER MESH
  // =========================================================================
  const reliefGrid = new Float32Array(n * n);
  const curvGrid = new Float32Array(n * n);
  const insidePatchDepth = new Float32Array(n * n);
  const occluder = new SolidMeshBuilder();
  const fineCutoutMode = cellStepM <= 1_000;

  for (let iy = 0; iy < n; iy++) {
    const wy = minY + iy * cellStepM;
    const ly = wy - cy;
    const row = iy * n;
    for (let ix = 0; ix < n; ix++) {
      const wx = minX + ix * cellStepM;
      const lx = wx - cx;
      const relief = evaluatePlanetaryReliefM(wx, wy, meta);
      const curv = lunarCurvatureDropM(wx, wy);
      const dIn = depthInsidePatch(wx, wy);

      reliefGrid[row + ix] = relief;
      curvGrid[row + ix] = curv;
      insidePatchDepth[row + ix] = dIn;

      // Recess cleanly underneath the high-res Tranquility Base patch so its
      // 64x64 occluder & West Crater -27 m bowl always win without z-fighting.
      let recessM = 0;
      if (dIn > 0) {
        recessM = fineCutoutMode ? 2.0 + 30.0 * smoothstep01(dIn / 220) : 2.0;
      }

      const wzOcc = relief + curv - cfg.occDropM - recessM;
      occluder.addVertex(lx, ly, wzOcc - originZ);
    }
  }

  for (let iy = 0; iy < cells; iy++) {
    const row0 = iy * n;
    const row1 = row0 + n;
    for (let ix = 0; ix < cells; ix++) {
      const i00 = row0 + ix;
      const i10 = i00 + 1;
      const i01 = row1 + ix;
      const i11 = i01 + 1;

      // Clean cutout strictly inside Tranquility Base patch at low/mid altitudes
      if (
        fineCutoutMode &&
        insidePatchDepth[i00] > 80 &&
        insidePatchDepth[i10] > 80 &&
        insidePatchDepth[i01] > 80 &&
        insidePatchDepth[i11] > 80
      ) {
        continue;
      }
      occluder.addQuad(i00, i10, i11, i01);
    }
  }

  // =========================================================================
  // 2. WATERTIGHT 5-RING CURVED SPHERICAL HORIZON SKIRT (NO STAR LEAKS!)
  // =========================================================================
  // Collect exact CCW boundary vertex indices of the sculpted regional grid
  const perimIndices: number[] = [];
  const perimLx: number[] = [];
  const perimLy: number[] = [];
  for (let ix = 0; ix < cells; ix++) {
    perimIndices.push(ix);
    perimLx.push(-halfSpanM + ix * cellStepM);
    perimLy.push(-halfSpanM);
  }
  for (let iy = 0; iy < cells; iy++) {
    perimIndices.push(iy * n + cells);
    perimLx.push(halfSpanM);
    perimLy.push(-halfSpanM + iy * cellStepM);
  }
  for (let ix = cells; ix > 0; ix--) {
    perimIndices.push(cells * n + ix);
    perimLx.push(-halfSpanM + ix * cellStepM);
    perimLy.push(halfSpanM);
  }
  for (let iy = cells; iy > 0; iy--) {
    perimIndices.push(iy * n);
    perimLx.push(-halfSpanM);
    perimLy.push(-halfSpanM + iy * cellStepM);
  }

  const perimLen = perimIndices.length;
  const outerSkirtRadiusM = Math.max(halfSpanM * 2.25, 405_000);
  const skirtFracs = [0.03, 0.1, 0.26, 0.56, 1.0];
  const maxWorldRadiusM = MOON_RADIUS * 0.965;

  let prevRingIndices = perimIndices;
  for (let rIdx = 0; rIdx < skirtFracs.length; rIdx++) {
    const frac = skirtFracs[rIdx];
    const nextRingIndices = new Array<number>(perimLen);
    const ringDropM = cfg.occDropM + 2.5 + rIdx * 1.5;

    for (let k = 0; k < perimLen; k++) {
      const dx = perimLx[k];
      const dy = perimLy[k];
      const r0 = Math.hypot(dx, dy);
      const invR0 = r0 > 1e-3 ? 1 / r0 : 0;
      const targetR = r0 + (outerSkirtRadiusM - r0) * frac;

      let wx = cx + dx * invR0 * targetR;
      let wy = cy + dy * invR0 * targetR;
      const worldR = Math.hypot(wx, wy);
      if (worldR > maxWorldRadiusM) {
        const scale = maxWorldRadiusM / worldR;
        wx *= scale;
        wy *= scale;
      }

      const wz = lunarCurvatureDropM(wx, wy) - ringDropM;
      nextRingIndices[k] = occluder.addVertex(wx - cx, wy - cy, wz - originZ);
    }

    for (let k = 0; k < perimLen; k++) {
      const next = (k + 1) % perimLen;
      occluder.addQuad(
        prevRingIndices[k],
        nextRingIndices[k],
        nextRingIndices[next],
        prevRingIndices[next]
      );
    }
    prevRingIndices = nextRingIndices;
  }

  // =========================================================================
  // 3. SCULPTED TOPOGRAPHIC PROFILE WIREFRAME (E-W & N-S ONLY, ZERO DIAGONALS)
  // =========================================================================
  const wireframeBatch = new LineSegmentBatch(4096);
  const innerDenseHalfIdx = Math.floor(cells * 0.22);
  const midIdx = cells >> 1;

  const shadeTopoSegment = (lx: number, ly: number, reliefM: number): Rgba | null => {
    const dNorm = Math.hypot(lx, ly) / (halfSpanM * 1.04);
    if (dNorm >= 0.98) {
      return null;
    }
    const edgeFade = 1 - smoothstep01((dNorm - 0.72) / 0.26);
    if (edgeFade < 0.03) {
      return null;
    }
    const baseCol =
      dNorm < 0.45
        ? lerpRgba(PALETTE.regionalTopoNear, PALETTE.regionalTopoMid, dNorm / 0.45, edgeFade)
        : lerpRgba(
            PALETTE.regionalTopoMid,
            PALETTE.regionalTopoFar,
            (dNorm - 0.45) / 0.53,
            edgeFade
          );

    // Subtle ridge-crest highlight on elevated dorsa & massif slopes
    if (reliefM > 55) {
      const ridgeMix = clamp((reliefM - 55) / 140, 0, 0.65);
      return lerpRgba(baseCol, PALETTE.regionalRidgeCrest, ridgeMix, 1);
    }
    return baseCol;
  };

  const isInsideDetailedPatchCore = (wx: number, wy: number): boolean =>
    wx > patchMinX + 20 && wx < patchMaxX - 20 && wy > patchMinY + 20 && wy < patchMaxY - 20;

  // North-South sculpted profile lines (constant X)
  for (let ix = 0; ix <= cells; ix++) {
    const isNearCenter = Math.abs(ix - midIdx) <= innerDenseHalfIdx;
    if (!isNearCenter && ix % 2 !== 0) {
      continue;
    }
    const wx = minX + ix * cellStepM;
    const lx = wx - cx;

    for (let iy = 0; iy < cells; iy++) {
      const wy0 = minY + iy * cellStepM;
      const wy1 = wy0 + cellStepM;
      const wyMid = 0.5 * (wy0 + wy1);
      if (isInsideDetailedPatchCore(wx, wyMid)) {
        continue;
      }

      const idx0 = iy * n + ix;
      const idx1 = idx0 + n;
      const r0 = reliefGrid[idx0];
      const r1 = reliefGrid[idx1];
      const col = shadeTopoSegment(lx, wyMid - cy, 0.5 * (r0 + r1));
      if (!col) {
        continue;
      }

      const z0 = r0 + curvGrid[idx0] + cfg.lineLiftM - originZ;
      const z1 = r1 + curvGrid[idx1] + cfg.lineLiftM - originZ;
      const isMajorLine = ix % 4 === 0;
      wireframeBatch.pushSegment(
        [lx, wy0 - cy, z0],
        [lx, wy1 - cy, z1],
        col,
        isMajorLine ? 1.1 : 0.82,
        0
      );
    }
  }

  // East-West sculpted profile lines (constant Y)
  for (let iy = 0; iy <= cells; iy++) {
    const isNearCenter = Math.abs(iy - midIdx) <= innerDenseHalfIdx;
    if (!isNearCenter && iy % 2 !== 0) {
      continue;
    }
    const wy = minY + iy * cellStepM;
    const ly = wy - cy;
    const row = iy * n;

    for (let ix = 0; ix < cells; ix++) {
      const wx0 = minX + ix * cellStepM;
      const wx1 = wx0 + cellStepM;
      const wxMid = 0.5 * (wx0 + wx1);
      if (isInsideDetailedPatchCore(wxMid, wy)) {
        continue;
      }

      const idx0 = row + ix;
      const idx1 = idx0 + 1;
      const r0 = reliefGrid[idx0];
      const r1 = reliefGrid[idx1];
      const col = shadeTopoSegment(wxMid - cx, ly, 0.5 * (r0 + r1));
      if (!col) {
        continue;
      }

      const z0 = r0 + curvGrid[idx0] + cfg.lineLiftM - originZ;
      const z1 = r1 + curvGrid[idx1] + cfg.lineLiftM - originZ;
      const isMajorLine = iy % 4 === 0;
      wireframeBatch.pushSegment(
        [wx0 - cx, ly, z0],
        [wx1 - cx, ly, z1],
        col,
        isMajorLine ? 1.1 : 0.82,
        0
      );
    }
  }

  // =========================================================================
  // 4. CRATER RIM RINGS, INNER TERRACE CONTOURS & MASSIF LOOPS
  // =========================================================================
  const craterRimBatch = new LineSegmentBatch(4096);
  const craterLineLiftM = cfg.lineLiftM * 1.25;

  const sampleCraterPointLocal = (wx: number, wy: number): Vec3 => {
    const exactRelief = evaluatePlanetaryReliefM(wx, wy, meta);
    const gridRelief = sampleGridBilinear(reliefGrid, n, minX, minY, cellStepM, wx, wy);
    // Lift cleanly above both the true relief and coarse occluder triangles so rims never clip
    const safeRelief = Math.max(exactRelief, gridRelief);
    const wz = safeRelief + lunarCurvatureDropM(wx, wy) + craterLineLiftM;
    return [wx - cx, wy - cy, wz - originZ];
  };

  const emitCraterRings = (
    craterX: number,
    craterY: number,
    radiusM: number,
    depthM: number,
    isLandmark: boolean,
    hasCentralPeak: boolean
  ): void => {
    const lx = craterX - cx;
    const ly = craterY - cy;
    const dist = Math.hypot(lx, ly);
    if (dist > halfSpanM * 0.96) {
      return;
    }
    // Keep Tranquility Base high-res patch free of regional crater clutter
    if (
      craterX > patchMinX - 120 &&
      craterX < patchMaxX + 120 &&
      craterY > patchMinY - 120 &&
      craterY < patchMaxY + 120
    ) {
      return;
    }

    const dNorm = clamp(dist / (halfSpanM * 0.96), 0, 1);
    const edgeFade = 1 - smoothstep01((dNorm - 0.72) / 0.28);
    if (edgeFade < 0.04) {
      return;
    }

    const rimColor = lerpRgba(
      PALETTE.regionalCraterRimNear,
      PALETTE.regionalCraterRimFar,
      dNorm,
      edgeFade
    );
    const segs = isLandmark
      ? clamp(Math.round(24 + radiusM / 450), 24, 48)
      : clamp(Math.round(14 + radiusM / 320), 14, 32);
    const rimWidth = isLandmark ? 1.45 - 0.35 * dNorm : 1.15 - 0.3 * dNorm;
    const rimGlow = isLandmark ? (1 - dNorm * 0.75) * 0.22 : (1 - dNorm) * 0.06;

    // Outer raised rim crest ring
    const rimPts: Vec3[] = [];
    for (let i = 0; i < segs; i++) {
      const a = (i / segs) * Math.PI * 2;
      rimPts.push(
        sampleCraterPointLocal(craterX + Math.cos(a) * radiusM, craterY + Math.sin(a) * radiusM)
      );
    }
    craterRimBatch.pushPolyline(rimPts, rimColor, rimWidth, rimGlow, true);

    // Inner crater wall terrace contour ring
    const minTerraceRadiusM = key.band === "HIGH" ? 2_200 : key.band === "MID" ? 750 : 280;
    if (radiusM >= minTerraceRadiusM) {
      const terraceR = radiusM * 0.62;
      const tSegs = Math.max(12, Math.round(segs * 0.75));
      const terraceCol = lerpRgba(
        PALETTE.regionalTerrace,
        PALETTE.regionalTopoFar,
        dNorm * 0.8,
        edgeFade
      );
      const tPts: Vec3[] = [];
      for (let i = 0; i < tSegs; i++) {
        const a = (i / tSegs) * Math.PI * 2;
        tPts.push(
          sampleCraterPointLocal(craterX + Math.cos(a) * terraceR, craterY + Math.sin(a) * terraceR)
        );
      }
      craterRimBatch.pushPolyline(tPts, terraceCol, 0.9, 0, true);
    }

    // Deep floor / central peak contour for major landmark craters (Maskelyne, Ritter, Sabine, Censorinus)
    if (isLandmark && (hasCentralPeak || depthM >= 450)) {
      const floorR = radiusM * (hasCentralPeak ? 0.24 : 0.32);
      const fSegs = 16;
      const floorCol = lerpRgba(
        PALETTE.regionalTerrace,
        PALETTE.regionalCraterRimNear,
        hasCentralPeak ? 0.55 : 0.15,
        edgeFade * 0.8
      );
      const fPts: Vec3[] = [];
      for (let i = 0; i < fSegs; i++) {
        const a = (i / fSegs) * Math.PI * 2;
        fPts.push(
          sampleCraterPointLocal(craterX + Math.cos(a) * floorR, craterY + Math.sin(a) * floorR)
        );
      }
      craterRimBatch.pushPolyline(fPts, floorCol, 0.85, hasCentralPeak ? 0.1 : 0, true);
    }
  };

  // 4a. Apollo 11 landmark craters inside the active regional window
  for (let i = 0; i < APOLLO11_REGIONAL_CRATERS.length; i++) {
    const c = APOLLO11_REGIONAL_CRATERS[i];
    emitCraterRings(
      c.centerEnuM[0],
      c.centerEnuM[1],
      c.radiusM,
      c.depthM,
      true,
      c.hasCentralPeak ?? false
    );
  }

  // 4b. Apollo 11 landmark massifs (Mount Marilyn, Boot Hill, Duke Island, Ritter-Sabine Ridge)
  for (let i = 0; i < APOLLO11_REGIONAL_MASSIFS.length; i++) {
    const m = APOLLO11_REGIONAL_MASSIFS[i];
    const dist = Math.hypot(m.centerEnuM[0] - cx, m.centerEnuM[1] - cy);
    if (dist > halfSpanM * 0.95) {
      continue;
    }
    const dNorm = clamp(dist / (halfSpanM * 0.95), 0, 1);
    const edgeFade = 1 - smoothstep01((dNorm - 0.72) / 0.28);
    if (edgeFade < 0.05) {
      continue;
    }
    const cosA = Math.cos(m.angleRad);
    const sinA = Math.sin(m.angleRad);
    const contourFracs = [0.35, 0.68, 1.0];
    for (let lf = 0; lf < contourFracs.length; lf++) {
      const f = contourFracs[lf];
      const rx = m.radiusXM * f;
      const ry = m.radiusYM * f;
      const segs = 24;
      const pts: Vec3[] = [];
      for (let s = 0; s < segs; s++) {
        const a = (s / segs) * Math.PI * 2;
        const ex = Math.cos(a) * rx;
        const ey = Math.sin(a) * ry;
        const wx = m.centerEnuM[0] + ex * cosA - ey * sinA;
        const wy = m.centerEnuM[1] + ex * sinA + ey * cosA;
        pts.push(sampleCraterPointLocal(wx, wy));
      }
      const col = lerpRgba(
        PALETTE.regionalRidgeCrest,
        PALETTE.regionalTopoFar,
        dNorm * 0.7 + lf * 0.12,
        edgeFade
      );
      craterRimBatch.pushPolyline(pts, col, lf === 0 ? 1.25 : 0.95, lf === 0 ? 0.14 : 0, true);
    }
  }

  // 4c. Hashed macro mare craters overlapping the regional window
  const macroMinIx = Math.floor((cx - halfSpanM) / MACRO_CRATER_CELL_M);
  const macroMaxIx = Math.floor((cx + halfSpanM) / MACRO_CRATER_CELL_M);
  const macroMinIy = Math.floor((cy - halfSpanM) / MACRO_CRATER_CELL_M);
  const macroMaxIy = Math.floor((cy + halfSpanM) / MACRO_CRATER_CELL_M);
  for (let iy = macroMinIy; iy <= macroMaxIy; iy++) {
    for (let ix = macroMinIx; ix <= macroMaxIx; ix++) {
      if (hash2D(ix, iy, 101) > 0.62) {
        continue;
      }
      const fx = 0.22 + 0.56 * hash2D(ix, iy, 102);
      const fy = 0.22 + 0.56 * hash2D(ix, iy, 103);
      const craterX = (ix + fx) * MACRO_CRATER_CELL_M;
      const craterY = (iy + fy) * MACRO_CRATER_CELL_M;
      const uSize = hash2D(ix, iy, 104);
      const radiusM = 1_600 + (5_200 - 1_600) * (uSize * uSize);
      const depthRatio = 0.075 + (0.115 - 0.075) * hash2D(ix, iy, 105);
      emitCraterRings(craterX, craterY, radiusM, radiusM * depthRatio, false, false);
    }
  }

  // 4d. Hashed medium sub-craters (full window in LOW/MID, large near-center ones in HIGH)
  const mediumWindowRadius = key.band === "HIGH" ? 42_000 : halfSpanM;
  const medMinRadiusM = key.band === "HIGH" ? 680 : key.band === "MID" ? 360 : 200;
  const medMinIx = Math.floor((cx - mediumWindowRadius) / MEDIUM_CRATER_CELL_M);
  const medMaxIx = Math.floor((cx + mediumWindowRadius) / MEDIUM_CRATER_CELL_M);
  const medMinIy = Math.floor((cy - mediumWindowRadius) / MEDIUM_CRATER_CELL_M);
  const medMaxIy = Math.floor((cy + mediumWindowRadius) / MEDIUM_CRATER_CELL_M);
  for (let iy = medMinIy; iy <= medMaxIy; iy++) {
    for (let ix = medMinIx; ix <= medMaxIx; ix++) {
      if (hash2D(ix, iy, 709) > 0.58) {
        continue;
      }
      const fx = 0.22 + 0.56 * hash2D(ix, iy, 710);
      const fy = 0.22 + 0.56 * hash2D(ix, iy, 711);
      const craterX = (ix + fx) * MEDIUM_CRATER_CELL_M;
      const craterY = (iy + fy) * MEDIUM_CRATER_CELL_M;
      const uSize = hash2D(ix, iy, 712);
      const radiusM = 200 + (940 - 200) * (uSize * uSize);
      if (radiusM < medMinRadiusM) {
        continue;
      }
      const depthRatio = 0.095 + (0.145 - 0.095) * hash2D(ix, iy, 713);
      emitCraterRings(craterX, craterY, radiusM, radiusM * depthRatio, false, false);
    }
  }

  return {
    key,
    originEnuM,
    wireframeBatch,
    craterRimBatch,
    occluderMesh: occluder.build(),
  };
}

/**
 * Append a crisp curved lunar horizon limb glow arc at the camera's exact
 * geometric horizon distance (computed in float64 -> camera-relative float32).
 */
export function appendLunarHorizonLimb(batch: LineSegmentBatch, cameraPosEnuM: Vec3): void {
  const camAlt = Math.max(
    15,
    cameraPosEnuM[2] - lunarCurvatureDropM(cameraPosEnuM[0], cameraPosEnuM[1])
  );
  const horizonRadiusM = clamp(Math.sqrt(2 * MOON_RADIUS * camAlt), 8_000, 360_000);
  const horizonSegs = 96;
  const hCenterX = cameraPosEnuM[0];
  const hCenterY = cameraPosEnuM[1];
  // Lift slightly above the convex lunar sphere so the horizon limb silhouette
  // stays cleanly visible in front of the solid lunar horizon skirt occluder.
  const limbLiftM = clamp(camAlt * 0.008, 12, 180);

  let prevPt: Vec3Mut | null = null;
  for (let i = 0; i <= horizonSegs; i++) {
    const a = (i / horizonSegs) * Math.PI * 2;
    const wx = hCenterX + Math.cos(a) * horizonRadiusM;
    const wy = hCenterY + Math.sin(a) * horizonRadiusM;
    const wz = lunarCurvatureDropM(wx, wy) + limbLiftM;
    const rel = worldToCameraRelative([wx, wy, wz], cameraPosEnuM);
    if (prevPt) {
      batch.pushSegment(prevPt, rel, PALETTE.horizonLimbGlow, 1.2, 0.34);
    }
    prevPt = rel;
  }
}

/**
 * Backwards-compatible wrapper emitting the curved lunar horizon limb glow.
 * Sculpted regional terrain topography & solid occlusion are now provided by
 * the cached GPU-resident `RegionalLunarPatch` (`buildRegionalLunarPatch`).
 */
export function appendCurvedLunarCorridorGrid(
  batch: LineSegmentBatch,
  _vehiclePosEnuM: Vec3,
  cameraPosEnuM: Vec3,
  _meta: TerrainPatchMeta
): void {
  appendLunarHorizonLimb(batch, cameraPosEnuM);
}
