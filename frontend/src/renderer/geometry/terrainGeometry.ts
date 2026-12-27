/**
 * Procedural Tranquility Base terrain elevation evaluator, marching-squares
 * topographic contour extractor, curved lunar corridor grid, crater hazard
 * markers, and solid depth-occluder mesh.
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
import { PALETTE } from "../palette";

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
 * and solid depth-occluder mesh from `TerrainPatchMeta`.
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

  // =========================================================================
  // 1. SAMPLE ELEVATION FIELD & BUILD SOLID OCCLUDER MESH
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

      const zOcc = relief + lunarCurvatureDropM(x, y) - 0.1;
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
  // 2. MARCHING-SQUARES TOPOGRAPHIC CONTOURS (MAJOR & MINOR)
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
    const rimHighlight = isNearCraterRim(mx, my, meta.craters);
    const color = rimHighlight
      ? PALETTE.terrainCraterRim
      : seg.isMajor
        ? PALETTE.terrainMajorContour
        : PALETTE.terrainMinorContour;
    const widthPx = rimHighlight ? 1.35 : seg.isMajor ? 1.2 : 0.85;
    contourBatch.pushSegment(seg.p0, seg.p1, color, widthPx, 0);
  }

  // =========================================================================
  // 3. CURVED LUNAR SURFACE COORDINATE GRID OVER PATCH (ZERO DIAGONALS)
  // =========================================================================
  const gridSpacingM = 200;
  const sampleSubdiv = 48;
  const startGX = Math.ceil(minX / gridSpacingM) * gridSpacingM;
  const startGY = Math.ceil(minY / gridSpacingM) * gridSpacingM;

  for (let gx = startGX; gx <= maxX; gx += gridSpacingM) {
    const pts: Vec3[] = [];
    for (let s = 0; s <= sampleSubdiv; s++) {
      const y = minY + (s / sampleSubdiv) * (maxY - minY);
      const z = evaluateTerrainElevationM(gx, y, meta) + 0.04;
      pts.push([gx, y, z]);
    }
    contourBatch.pushPolyline(pts, PALETTE.terrainGrid, 0.8, 0, false);
  }

  for (let gy = startGY; gy <= maxY; gy += gridSpacingM) {
    const pts: Vec3[] = [];
    for (let s = 0; s <= sampleSubdiv; s++) {
      const x = minX + (s / sampleSubdiv) * (maxX - minX);
      const z = evaluateTerrainElevationM(x, gy, meta) + 0.04;
      pts.push([x, gy, z]);
    }
    contourBatch.pushPolyline(pts, PALETTE.terrainGrid, 0.8, 0, false);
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
          // Rotated 45 deg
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

/**
 * Append a curved planetary lunar grid & horizon arc centered around the
 * spacecraft's ground track directly in camera-relative float32 coordinates
 * (subtracting `cameraPosEnuM` in float64 first!).
 *
 * Ensures crisp lunar surface scale cues & spherical horizon even at PDI
 * (480 km uprange, 15 km altitude) as well as orbital overview views.
 */
export function appendCurvedLunarCorridorGrid(
  batch: LineSegmentBatch,
  vehiclePosEnuM: Vec3,
  cameraPosEnuM: Vec3,
  meta: TerrainPatchMeta
): void {
  const vx = vehiclePosEnuM[0];
  const vy = vehiclePosEnuM[1];
  const alt = Math.max(50, vehiclePosEnuM[2] - lunarCurvatureDropM(vx, vy));

  // Adaptive grid scale based on altitude & distance from Tranquility Base
  const distFromBase = Math.hypot(vx, vy);
  const showLocalUprange = distFromBase > 1300;
  const gridStep = alt > 6000 ? 10_000 : alt > 1500 ? 2500 : 1000;
  const gridHalfSpan = gridStep * 6;

  // Snap grid origin to multiples of gridStep so lines never swim as the LM flies
  const cx = Math.round(vx / gridStep) * gridStep;
  const cy = Math.round(vy / gridStep) * gridStep;

  const minPatchX = meta.boundsMinEnuM[0];
  const maxPatchX = meta.boundsMaxEnuM[0];
  const minPatchY = meta.boundsMinEnuM[1];
  const maxPatchY = meta.boundsMaxEnuM[1];

  const isInsideDetailedPatch = (x: number, y: number): boolean =>
    x > minPatchX + 40 && x < maxPatchX - 40 && y > minPatchY + 40 && y < maxPatchY - 40;

  if (showLocalUprange || alt > 600) {
    const samples = 14;
    for (let ix = -6; ix <= 6; ix++) {
      const gx = cx + ix * gridStep;
      for (let s = 0; s < samples; s++) {
        const y0 = cy - gridHalfSpan + (s / samples) * (2 * gridHalfSpan);
        const y1 = cy - gridHalfSpan + ((s + 1) / samples) * (2 * gridHalfSpan);
        if (isInsideDetailedPatch(gx, (y0 + y1) * 0.5)) {
          continue;
        }
        const p0 = worldToCameraRelative([gx, y0, lunarCurvatureDropM(gx, y0)], cameraPosEnuM);
        const p1 = worldToCameraRelative([gx, y1, lunarCurvatureDropM(gx, y1)], cameraPosEnuM);
        batch.pushSegment(p0, p1, PALETTE.terrainGrid, 0.85, 0);
      }
    }
    for (let iy = -6; iy <= 6; iy++) {
      const gy = cy + iy * gridStep;
      for (let s = 0; s < samples; s++) {
        const x0 = cx - gridHalfSpan + (s / samples) * (2 * gridHalfSpan);
        const x1 = cx - gridHalfSpan + ((s + 1) / samples) * (2 * gridHalfSpan);
        if (isInsideDetailedPatch((x0 + x1) * 0.5, gy)) {
          continue;
        }
        const p0 = worldToCameraRelative([x0, gy, lunarCurvatureDropM(x0, gy)], cameraPosEnuM);
        const p1 = worldToCameraRelative([x1, gy, lunarCurvatureDropM(x1, gy)], cameraPosEnuM);
        batch.pushSegment(p0, p1, PALETTE.terrainGrid, 0.85, 0);
      }
    }
  }

  // Subtle curved lunar horizon ring at visual horizon distance for camera altitude
  const camAlt = Math.max(
    15,
    cameraPosEnuM[2] - lunarCurvatureDropM(cameraPosEnuM[0], cameraPosEnuM[1])
  );
  const horizonRadiusM = clamp(Math.sqrt(2 * MOON_RADIUS * camAlt), 8000, 360_000);
  const horizonSegs = 72;
  const hCenterX = cameraPosEnuM[0];
  const hCenterY = cameraPosEnuM[1];

  let prevPt: Vec3Mut | null = null;
  for (let i = 0; i <= horizonSegs; i++) {
    const a = (i / horizonSegs) * Math.PI * 2;
    const wx = hCenterX + Math.cos(a) * horizonRadiusM;
    const wy = hCenterY + Math.sin(a) * horizonRadiusM;
    const wz = lunarCurvatureDropM(wx, wy);
    const rel = worldToCameraRelative([wx, wy, wz], cameraPosEnuM);
    if (prevPt) {
      batch.pushSegment(prevPt, rel, PALETTE.horizonArc, 0.9, 0);
    }
    prevPt = rel;
  }
}
