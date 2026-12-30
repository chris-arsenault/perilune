/**
 * Procedural super-HD "Chimera" wireframe environment for Kennedy Space Center
 * Launch Complex 39A, the 120 m Launch Umbilical Tower (LUT), Florida Atlantic
 * coastline & 72° launch azimuth corridor, curved Earth sphere-cap solid
 * occluder + geographic orbital lat/lon grid, and atmospheric boundary bands
 * (12 km Tropopause, 50 km Stratopause, 100 km Kármán Line, 185.2 km Target
 * Parking Orbit).
 *
 * Frame: `EARTH_KSC_ENU` (`+X` East, `+Y` North, `+Z` Up, origin `[0, 0, 0]` at
 * Saturn V launch pad deck `Z = 0`).
 *
 * Pure TypeScript with zero DOM, WebGL, or React dependencies.
 */

import {
  APOLLO11_LAUNCH_AZIMUTH_DEG,
  APOLLO11_PARKING_ORBIT_ALT_M,
  DEG_TO_RAD,
  EARTH_RADIUS,
  KSC_LC39A_FRAME,
  SATURN_V_GEOMETRY,
  bodyFixedToSurfaceEnu,
  surfaceEnuToBodyFixed,
  type Vec3,
} from "../../contracts";
import { LineSegmentBatch, SolidMeshBuilder, type SolidMeshData } from "../lineBuffer";
import {
  clamp,
  vec3Cross,
  vec3Length,
  vec3Normalize,
  worldToCameraRelative,
  type Vec3Mut,
} from "../math";
import { PALETTE, withAlpha, type Rgba } from "../palette";
import { appendKscBuildings } from "./kscBuildingsGeometry";
import { appendKscStaticVehicles } from "./kscVehiclesGeometry";
import { addSolidBox, pushWireBox, sphericalCurvatureDropM } from "./primitives";

/**
 * Surrounding Florida sea-level / concrete ground plane elevation below Mobile Launcher deck (m):
 * `-(7.62 m ML + 6.71 m pedestals + 12.80 m pad hill) = -27.13 m`.
 */
export const KSC_GROUND_LEVEL_Z_M = -(
  SATURN_V_GEOMETRY.pad.mlThicknessM +
  SATURN_V_GEOMETRY.pad.pedestalHeightM +
  SATURN_V_GEOMETRY.pad.padHillHeightM
);

/**
 * Radius of the solid curved Earth sphere-cap depth occluder (m).
 * Inset 48 m beneath `EARTH_RADIUS` so LC-39A trench floor (`-27.13 m`), Florida coastline,
 * 72° azimuth corridor, and geographic orbital lat/lon grid chords (`≤ 15 km` / `≤ 0.2°`,
 * sagitta `≤ 9.7 m`) remain strictly above the occluder sphere at every midpoint.
 */
export const EARTH_OCCLUDER_RADIUS_M = EARTH_RADIUS - 48.0;

/**
 * Radius of the curved Earth geographic latitude/longitude wireframe grid (m).
 * Sits at `-28.5 m` (below the `-27.13 m` LC-39A trench floor so orbital gridlines never
 * cut across the pad hill, while staying `> 9.8 m` strictly above `EARTH_OCCLUDER_RADIUS_M`).
 */
export const EARTH_GRID_RADIUS_M = EARTH_RADIUS - 28.5;

/** Static GPU-ready KSC LC-39A pad, LUT, crawlerway, coastline & corridor geometry. */
export interface KscPadGeometry {
  readonly originEnuM: Vec3;
  readonly padBatch: LineSegmentBatch;
  readonly coastAndCorridorBatch: LineSegmentBatch;
  readonly occluderMesh: SolidMeshData;
}

/** Snapped geographic cache key for the curved Earth orbital sphere-cap shell. */
export interface EarthOrbitalShellKey {
  readonly snapLatDeg: number;
  readonly snapLonDeg: number;
}

/** Cached GPU-ready curved Earth solid occluder & geographic lat/lon wireframe grid. */
export interface EarthOrbitalShell {
  readonly key: EarthOrbitalShellKey;
  readonly originEnuM: Vec3;
  readonly gridBatch: LineSegmentBatch;
  readonly occluderMesh: SolidMeshData;
}

/**
 * Exact spherical Earth curvature vertical drop (m, `<= 0`) relative to the
 * `EARTH_KSC_ENU` tangent plane at LC-39A `(0, 0)`.
 */
export function earthCurvatureDropM(xEastM: number, yNorthM: number): number {
  return sphericalCurvatureDropM(xEastM, yNorthM, EARTH_RADIUS);
}

/**
 * Compute geometric altitude above mean spherical Earth (m) for any point in `EARTH_KSC_ENU`.
 */
export function evaluateEarthAltitudeM(posEnuM: Vec3): number {
  const rx = posEnuM[0];
  const ry = posEnuM[1];
  const rz = posEnuM[2] + EARTH_RADIUS;
  return Math.hypot(rx, ry, rz) - EARTH_RADIUS;
}

/**
 * Compute the local radial outward unit vector ("local up") from Earth's center
 * `[0, 0, -EARTH_RADIUS]` at a given `EARTH_KSC_ENU` position.
 */
export function evaluateEarthLocalUpEnu(posEnuM: Vec3): Vec3Mut {
  return vec3Normalize([posEnuM[0], posEnuM[1], posEnuM[2] + EARTH_RADIUS], [0, 0, 1]);
}

/**
 * Compute a point on a great-circle arc starting at KSC LC-39A along azimuth `azRad`
 * (clockwise from North) at surface arc distance `arcDistM` and radial altitude `altM` (m).
 */
function greatCirclePointEnu(azRad: number, arcDistM: number, altM: number): Vec3Mut {
  const theta = arcDistM / EARTH_RADIUS;
  const r = EARTH_RADIUS + altM;
  const sinT = Math.sin(theta);
  const cosT = Math.cos(theta);
  const dirE = Math.sin(azRad);
  const dirN = Math.cos(azRad);
  return [r * sinT * dirE, r * sinT * dirN, r * cosT - EARTH_RADIUS];
}

/**
 * Compute a point offset laterally from the `azRad` great-circle track on Earth's sphere.
 */
function greatCircleOffsetPointEnu(
  azRad: number,
  arcDistM: number,
  crossRangeM: number,
  altM: number
): Vec3Mut {
  const theta = arcDistM / EARTH_RADIUS;
  const phi = crossRangeM / EARTH_RADIUS;
  const r = EARTH_RADIUS + altM;

  const dirE = Math.sin(azRad);
  const dirN = Math.cos(azRad);
  const latE = -dirN; // Left of launch azimuth
  const latN = dirE;

  // Point on unit sphere: cos(phi)*(cos(theta)*k + sin(theta)*uAz) + sin(phi)*uLat
  const cPhi = Math.cos(phi);
  const sPhi = Math.sin(phi);
  const cT = Math.cos(theta);
  const sT = Math.sin(theta);

  const ux = cPhi * sT * dirE + sPhi * latE;
  const uy = cPhi * sT * dirN + sPhi * latN;
  const uz = cPhi * cT;

  return [r * ux, r * uy, r * uz - EARTH_RADIUS];
}

let cachedKscPadGeo: KscPadGeometry | null = null;

/**
 * Build (and cache) the static Kennedy Space Center Launch Complex 39A
 * super-HD wireframe environment:
 *   - Elevated concrete pad pyramid, flame trench & wedge flame deflector
 *   - Mobile Launcher deck (`Z = 0`) + 4 Saturn V hold-down arms
 *   - Iconic 120 m red/amber Launch Umbilical Tower (LUT) with 17 X-braced
 *     truss bays, 9 swing arms, hammerhead crane, and Apollo White Room (`Z ≈ 97.5 m`)
 *   - Twin crawlerway tracks leading West toward the VAB silhouette
 *   - Florida / Cape Canaveral Atlantic coastline contour & `72°` launch azimuth
 *     corridor ground track curving over the Atlantic Ocean
 */
export function buildKscPadGeometry(): KscPadGeometry {
  if (cachedKscPadGeo) {
    return cachedKscPadGeo;
  }

  const padBatch = new LineSegmentBatch(8192);
  const coastAndCorridorBatch = new LineSegmentBatch(2048);
  const occluder = new SolidMeshBuilder();

  const pad = SATURN_V_GEOMETRY.pad;
  const zDeck = pad.padDeckZ; // 0.00 m (Mobile Launcher top deck)
  const zMlBot = zDeck - pad.mlThicknessM; // -7.62 m (bottom of 25 ft ML steel platform)
  const zHardstand = zMlBot - pad.pedestalHeightM; // -14.33 m (top of concrete Pad A hill, below 22 ft pedestals)
  const zGround = KSC_GROUND_LEVEL_Z_M; // -27.13 m (flame trench floor & Merritt Island grade)

  // =========================================================================
  // 1. LAYER 1: MOBILE LAUNCHER (ML) STEEL PLATFORM (48.8 x 41.1 x 7.62 m)
  // =========================================================================
  const mlMinX = -36.0;
  const mlMaxX = 12.8; // exact 48.8 m (160 ft)
  const mlMinY = -20.55;
  const mlMaxY = 20.55; // exact 41.1 m (135 ft)

  pushWireBox(
    padBatch,
    mlMinX,
    mlMaxX,
    mlMinY,
    mlMaxY,
    zMlBot,
    zDeck,
    PALETTE.kscMobileLauncher,
    1.6
  );
  // 2-story internal ML structural deck level (visible in Chimera Pass 2 X-ray cross-section!)
  const zMlMid = 0.5 * (zMlBot + zDeck);
  padBatch.pushPolyline(
    [
      [mlMinX, mlMinY, zMlMid],
      [mlMaxX, mlMinY, zMlMid],
      [mlMaxX, mlMaxY, zMlMid],
      [mlMinX, mlMaxY, zMlMid],
    ],
    withAlpha(PALETTE.kscMobileLauncher, 0.58),
    1.0,
    0,
    true
  );
  // Deck stiffening cross-girders & perimeter ribs
  for (const gx of [-30, -20, -11, 9]) {
    padBatch.pushSegment([gx, mlMinY, zDeck], [gx, mlMaxY, zDeck], PALETTE.kscConcrete, 1.0);
    padBatch.pushSegment(
      [gx, mlMinY, zMlBot],
      [gx, mlMaxY, zMlBot],
      withAlpha(PALETTE.kscConcrete, 0.72),
      0.9
    );
  }
  for (const gy of [-12, 12]) {
    padBatch.pushSegment([mlMinX, gy, zDeck], [mlMaxX, gy, zDeck], PALETTE.kscConcrete, 1.0);
  }

  // Exact 13.72 x 13.72 m (45 x 45 ft) Exhaust Blast Opening centered beneath 5x F-1 engines
  const holeR = pad.exhaustOpeningM * 0.5; // 6.86 m
  pushWireBox(padBatch, -holeR, holeR, -holeR, holeR, zMlBot, zDeck, PALETTE.kscLutAmber, 1.5, 0.2);
  // Inner exhaust shaft thermal liner ring at mid-depth
  padBatch.pushPolyline(
    [
      [-holeR, -holeR, zMlMid],
      [holeR, -holeR, zMlMid],
      [holeR, holeR, zMlMid],
      [-holeR, holeR, zMlMid],
    ],
    withAlpha(PALETTE.kscLutAmber, 0.65),
    1.05,
    0.1,
    true
  );

  // Solid matte-void occluder for Mobile Launcher platform (split into 4 boxes around blast shaft!)
  addSolidBox(
    occluder,
    mlMinX + 0.15,
    -holeR - 0.15,
    mlMinY + 0.15,
    mlMaxY - 0.15,
    zMlBot + 0.15,
    zDeck - 0.15
  );
  addSolidBox(
    occluder,
    holeR + 0.15,
    mlMaxX - 0.15,
    mlMinY + 0.15,
    mlMaxY - 0.15,
    zMlBot + 0.15,
    zDeck - 0.15
  );
  addSolidBox(
    occluder,
    -holeR - 0.15,
    holeR + 0.15,
    mlMinY + 0.15,
    -holeR - 0.15,
    zMlBot + 0.15,
    zDeck - 0.15
  );
  addSolidBox(
    occluder,
    -holeR - 0.15,
    holeR + 0.15,
    holeR + 0.15,
    mlMaxY - 0.15,
    zMlBot + 0.15,
    zDeck - 0.15
  );

  // =========================================================================
  // 2. LAYER 2: 6x MOBILE LAUNCHER SUPPORT PEDESTALS (6.71 m / 22 ft TALL)
  //    Open gap between Z = -14.33 m and -7.62 m exposes the elevated ML
  //    bridging cleanly across the North-South flame trench in cross-section!
  // =========================================================================
  // 6 mount-mechanism piers: 4 outer corners + 2 trench-flanking piers (clear of X = +/-8.84 m trench)
  const pedestalCoords: readonly [number, number][] = [
    [-33.0, -17.2],
    [-33.0, 17.2],
    [-11.4, -17.2],
    [-11.4, 17.2],
    [10.8, -17.2],
    [10.8, 17.2],
  ];
  for (const [px, py] of pedestalCoords) {
    const hwBot = 2.05;
    const hwTop = 1.42;
    const botRing: Vec3[] = [
      [px - hwBot, py - hwBot, zHardstand],
      [px + hwBot, py - hwBot, zHardstand],
      [px + hwBot, py + hwBot, zHardstand],
      [px - hwBot, py + hwBot, zHardstand],
    ];
    const topRing: Vec3[] = [
      [px - hwTop, py - hwTop, zMlBot],
      [px + hwTop, py - hwTop, zMlBot],
      [px + hwTop, py + hwTop, zMlBot],
      [px - hwTop, py + hwTop, zMlBot],
    ];
    padBatch.pushPolyline(botRing, PALETTE.kscPedestal, 1.35, 0.05, true);
    padBatch.pushPolyline(topRing, PALETTE.kscPedestal, 1.4, 0.08, true);
    for (let i = 0; i < 4; i++) {
      const next = (i + 1) % 4;
      padBatch.pushSegment(botRing[i], topRing[i], PALETTE.kscPedestal, 1.35, 0.05);
      // Cross-bracing on tapered steel mount-mechanism faces
      padBatch.pushSegment(botRing[i], topRing[next], withAlpha(PALETTE.kscPedestal, 0.55), 0.85);
    }
    // Upper hydraulic jacking collar ring right beneath the ML bottom girder
    padBatch.pushPolyline(
      [
        [px - hwTop - 0.35, py - hwTop - 0.35, zMlBot - 0.85],
        [px + hwTop + 0.35, py - hwTop - 0.35, zMlBot - 0.85],
        [px + hwTop + 0.35, py + hwTop + 0.35, zMlBot - 0.85],
        [px - hwTop - 0.35, py + hwTop + 0.35, zMlBot - 0.85],
      ],
      PALETTE.kscLutAmber,
      1.15,
      0.1,
      true
    );
    occluder.addClosedPrism(
      botRing.map(([x, y, z]) => [x * 0.99 + px * 0.01, y * 0.99 + py * 0.01, z + 0.1] as Vec3),
      topRing.map(([x, y, z]) => [x * 0.99 + px * 0.01, y * 0.99 + py * 0.01, z - 0.1] as Vec3)
    );
  }
  // 4 Secondary Extensible Stabilizer Columns beneath ML corners
  for (const [sx, sy] of [
    [-22.0, -18.5],
    [-22.0, 18.5],
    [-11.4, -7.8],
    [-11.4, 7.8],
  ] as const) {
    padBatch.pushSegment(
      [sx, sy, zHardstand],
      [sx, sy, zMlBot],
      withAlpha(PALETTE.kscPedestal, 0.8),
      1.15
    );
  }

  // =========================================================================
  // 3. LAYER 3: ELEVATED CONCRETE PAD 39A ARTIFICIAL HILL, 5% CRAWLERWAY RAMP,
  //    EXACT 17.68 m NORTH-SOUTH FLAME TRENCH & INVERTED-V WEDGE DEFLECTOR
  // =========================================================================
  const padTopRing: Vec3[] = [
    [-62, -55, zHardstand],
    [50, -55, zHardstand],
    [50, 55, zHardstand],
    [-62, 55, zHardstand],
  ];
  const padBotRing: Vec3[] = [
    [-124, -118, zGround],
    [112, -118, zGround],
    [112, 118, zGround],
    [-124, 118, zGround],
  ];
  padBatch.pushPolyline(padTopRing, PALETTE.kscConcrete, 1.55, 0, true);
  padBatch.pushPolyline(padBotRing, PALETTE.kscConcrete, 1.35, 0, true);
  for (let i = 0; i < 4; i++) {
    padBatch.pushSegment(padTopRing[i], padBotRing[i], PALETTE.kscConcrete, 1.35);
    // Intermediate sloped concrete retaining terrace ring
    const next = (i + 1) % 4;
    const mid0: Vec3 = [
      0.5 * (padTopRing[i][0] + padBotRing[i][0]),
      0.5 * (padTopRing[i][1] + padBotRing[i][1]),
      0.5 * (zHardstand + zGround),
    ];
    const mid1: Vec3 = [
      0.5 * (padTopRing[next][0] + padBotRing[next][0]),
      0.5 * (padTopRing[next][1] + padBotRing[next][1]),
      0.5 * (zHardstand + zGround),
    ];
    padBatch.pushSegment(mid0, mid1, withAlpha(PALETTE.kscConcrete, 0.58), 0.95);
  }
  // Authentic 5% Grade West Crawlerway Ramp climbing from grade (-27.13 m) up to hardstand (-14.33 m)
  const rampMinX = -192;
  const rampMaxX = -62;
  for (const ry of [-20.5, -7.6, 7.6, 20.5]) {
    padBatch.pushSegment(
      [rampMinX, ry, zGround + 0.3],
      [rampMaxX, ry, zHardstand + 0.15],
      PALETTE.kscCrawlerway,
      1.3
    );
  }
  for (const f of [0.25, 0.5, 0.75]) {
    const rx = rampMinX + (rampMaxX - rampMinX) * f;
    const rz = zGround + (zHardstand - zGround) * f + 0.2;
    padBatch.pushSegment(
      [rx, -20.5, rz],
      [rx, 20.5, rz],
      withAlpha(PALETTE.kscConcrete, 0.52),
      0.85
    );
  }

  // Exact 17.68 m (58 ft) wide North-South Flame Trench cutting completely through the hill!
  const ftHalfW = pad.flameTrenchWidthM * 0.5; // 8.84 m
  const ftHalfLen = 68.5; // 137 m (450 ft) total trench wall length
  const ftApronLen = 118; // paved flame-trench apron extending out to pad base

  // Solid concrete hill occluders split cleanly on East/West sides of the 17.68 m Flame Trench
  const occWestBot: Vec3[] = [
    [-123, -117, zGround],
    [-ftHalfW - 0.15, -117, zGround],
    [-ftHalfW - 0.15, 117, zGround],
    [-123, 117, zGround],
  ];
  const occWestTop: Vec3[] = [
    [-61.5, -54.5, zHardstand - 0.12],
    [-ftHalfW - 0.15, -54.5, zHardstand - 0.12],
    [-ftHalfW - 0.15, 54.5, zHardstand - 0.12],
    [-61.5, 54.5, zHardstand - 0.12],
  ];
  occluder.addClosedPrism(occWestBot, occWestTop);

  const occEastBot: Vec3[] = [
    [ftHalfW + 0.15, -117, zGround],
    [111, -117, zGround],
    [111, 117, zGround],
    [ftHalfW + 0.15, 117, zGround],
  ];
  const occEastTop: Vec3[] = [
    [ftHalfW + 0.15, -54.5, zHardstand - 0.12],
    [49.5, -54.5, zHardstand - 0.12],
    [49.5, 54.5, zHardstand - 0.12],
    [ftHalfW + 0.15, 54.5, zHardstand - 0.12],
  ];
  occluder.addClosedPrism(occEastBot, occEastTop);

  // Flame Trench concrete walls, floor expansion joints & vertical structural pilasters
  for (const sx of [-ftHalfW, ftHalfW]) {
    padBatch.pushSegment(
      [sx, -ftApronLen, zGround],
      [sx, ftApronLen, zGround],
      PALETTE.kscFlameTrench,
      1.4
    );
    padBatch.pushSegment([sx, -55, zHardstand], [sx, 55, zHardstand], PALETTE.kscConcrete, 1.45);
    // Sloped trench wing-walls descending from +/-55 m to +/-ftHalfLen
    padBatch.pushSegment(
      [sx, -55, zHardstand],
      [sx, -ftHalfLen, zGround],
      PALETTE.kscFlameTrench,
      1.3
    );
    padBatch.pushSegment(
      [sx, 55, zHardstand],
      [sx, ftHalfLen, zGround],
      PALETTE.kscFlameTrench,
      1.3
    );
    for (const fy of [-55, -36, -18, 0, 18, 36, 55]) {
      padBatch.pushSegment([sx, fy, zGround], [sx, fy, zHardstand], PALETTE.kscFlameTrench, 1.05);
    }
  }
  // Trench floor cross-ribs (emphasizes trench depth in cross-section)
  for (const fy of [-68, -44, -22, 22, 44, 68]) {
    padBatch.pushSegment(
      [-ftHalfW, fy, zGround + 0.08],
      [ftHalfW, fy, zGround + 0.08],
      withAlpha(PALETTE.kscFlameTrench, 0.72),
      0.95
    );
  }

  // Rail-Mounted 45-deg Inverted-V Wedge Flame Deflector directly beneath exhaust opening
  const defHalfX = 7.6; // 15.2 m wide
  const defHalfY = 11.45; // 22.9 m long
  const defApexZ = zGround + 11.6; // -15.53 m (1.2 m below hardstand lip, directly splitting F-1 jet!)
  const defApexL: Vec3 = [-defHalfX, 0, defApexZ];
  const defApexR: Vec3 = [defHalfX, 0, defApexZ];
  padBatch.pushSegment(defApexL, defApexR, PALETTE.kscDeflectorRidge, 1.85, 0.3);
  for (const sy of [-defHalfY, defHalfY]) {
    padBatch.pushSegment(
      [-defHalfX, sy, zGround],
      [defHalfX, sy, zGround],
      PALETTE.kscFlameTrench,
      1.35
    );
    padBatch.pushSegment(defApexL, [-defHalfX, sy, zGround], PALETTE.kscDeflectorRidge, 1.35, 0.12);
    padBatch.pushSegment(defApexR, [defHalfX, sy, zGround], PALETTE.kscDeflectorRidge, 1.35, 0.12);
    // Mid-slope horizontal heat-shield plate seam
    padBatch.pushSegment(
      [-defHalfX, sy * 0.5, 0.5 * (defApexZ + zGround)],
      [defHalfX, sy * 0.5, 0.5 * (defApexZ + zGround)],
      withAlpha(PALETTE.kscDeflectorRidge, 0.65),
      1.0
    );
  }
  // 3 Interior transverse refractory deflector truss ribs
  for (const rx of [-3.8, 0, 3.8]) {
    padBatch.pushPolyline(
      [
        [rx, -defHalfY, zGround],
        [rx, 0, defApexZ],
        [rx, defHalfY, zGround],
      ],
      withAlpha(PALETTE.kscDeflectorRidge, 0.8),
      1.15,
      0.1,
      false
    );
  }
  // Twin flame-deflector transport rail tracks running South out of trench
  for (const railX of [-6.2, 6.2]) {
    padBatch.pushSegment(
      [railX, -ftApronLen, zGround + 0.15],
      [railX, defHalfY, zGround + 0.15],
      withAlpha(PALETTE.kscMobileLauncher, 0.62),
      0.95
    );
  }
  // Solid triangular-prism occluder for the inverted-V wedge deflector (occludes back-face fire!)
  const w0 = occluder.addVertex(-defHalfX + 0.15, -defHalfY + 0.2, zGround + 0.1);
  const w1 = occluder.addVertex(defHalfX - 0.15, -defHalfY + 0.2, zGround + 0.1);
  const w2 = occluder.addVertex(defHalfX - 0.15, defHalfY - 0.2, zGround + 0.1);
  const w3 = occluder.addVertex(-defHalfX + 0.15, defHalfY - 0.2, zGround + 0.1);
  const waL = occluder.addVertex(-defHalfX + 0.15, 0, defApexZ - 0.12);
  const waR = occluder.addVertex(defHalfX - 0.15, 0, defApexZ - 0.12);
  occluder.addQuad(w0, w1, waR, waL); // South 45-deg face
  occluder.addQuad(w2, w3, waL, waR); // North 45-deg face
  occluder.addTriangle(w0, waL, w3); // West triangular endcap
  occluder.addTriangle(w1, w2, waR); // East triangular endcap
  occluder.addQuad(w0, w3, w2, w1); // Base resting on trench floor

  // =========================================================================
  // 4. ICONIC 120 m RED/AMBER LAUNCH UMBILICAL TOWER (LUT) AT [-24, 0, 0]
  //    (Moving 9x swing arms, 4x hold-down arms & 3x TSMs live in kscClampsGeometry.ts!)
  // =========================================================================
  const [lutX, lutY, lutZ0] = pad.lutOffsetEnuM;
  const lutH = pad.lutHeightM; // 120 m
  const bays = 17;
  const bayH = lutH / bays;

  const lutHalfWidthAt = (zM: number): number => {
    const t = clamp((zM - 84) / 36, 0, 1);
    return 6.0 - 1.1 * t; // 12 m wide base tapering gently to 9.8 m crane deck
  };

  const lutCornersAt = (zM: number): [Vec3, Vec3, Vec3, Vec3] => {
    const hw = lutHalfWidthAt(zM);
    return [
      [lutX - hw, lutY - hw, zM],
      [lutX + hw, lutY - hw, zM],
      [lutX + hw, lutY + hw, zM],
      [lutX - hw, lutY + hw, zM],
    ];
  };

  let prevLutRing = lutCornersAt(lutZ0);
  padBatch.pushPolyline(prevLutRing, PALETTE.kscLutRed, 1.85, 0.12, true);
  for (let b = 1; b <= bays; b++) {
    const zCur = lutZ0 + b * bayH;
    const curRing = lutCornersAt(zCur);
    padBatch.pushPolyline(curRing, PALETTE.kscLutRed, b === bays ? 1.85 : 1.35, 0.1, true);
    for (let i = 0; i < 4; i++) {
      const next = (i + 1) % 4;
      // Primary red vertical corner columns
      padBatch.pushSegment(prevLutRing[i], curRing[i], PALETTE.kscLutRed, 1.9, 0.12);
      // Iconic open-lattice structural X-bracing on all 4 LUT tower faces
      padBatch.pushSegment(
        prevLutRing[i],
        curRing[next],
        withAlpha(PALETTE.kscLutRed, 0.72),
        1.05,
        0.05
      );
      padBatch.pushSegment(
        prevLutRing[next],
        curRing[i],
        withAlpha(PALETTE.kscLutRed, 0.72),
        1.05,
        0.05
      );
    }
    prevLutRing = curRing;
  }

  // Central dual-elevator shaft inside LUT (wireframe + solid core occluder)
  pushWireBox(
    padBatch,
    lutX - 2.1,
    lutX + 2.1,
    lutY - 2.1,
    lutY + 2.1,
    lutZ0,
    lutZ0 + lutH - 2,
    PALETTE.kscLutAmber,
    0.95
  );
  addSolidBox(
    occluder,
    lutX - 1.9,
    lutX + 1.9,
    lutY - 1.9,
    lutY + 1.9,
    lutZ0 + 0.2,
    lutZ0 + lutH - 2.2
  );

  // Iconic 25-Ton Hammerhead Crane atop the 120 m LUT
  const craneZ0 = lutZ0 + lutH;
  const craneZ1 = craneZ0 + 6.5;
  pushWireBox(
    padBatch,
    lutX - 3.2,
    lutX + 3.2,
    lutY - 2.4,
    lutY + 2.4,
    craneZ0,
    craneZ1,
    PALETTE.kscLutAmber,
    1.5,
    0.15
  );
  // Boom reaching East toward Saturn V + counterweight tail to West + hoist pendant cable
  padBatch.pushSegment(
    [lutX - 10, lutY, craneZ0 + 2.5],
    [lutX + 18, lutY, craneZ0 + 2.5],
    PALETTE.kscLutAmber,
    1.85,
    0.18
  );
  padBatch.pushSegment(
    [lutX - 10, lutY, craneZ0 + 2.5],
    [lutX, lutY, craneZ1 + 3.5],
    PALETTE.kscLutAmber,
    1.35,
    0.12
  );
  padBatch.pushSegment(
    [lutX + 18, lutY, craneZ0 + 2.5],
    [lutX, lutY, craneZ1 + 3.5],
    PALETTE.kscLutAmber,
    1.35,
    0.12
  );
  padBatch.pushSegment(
    [lutX + 14, lutY, craneZ0 + 2.5],
    [lutX + 14, lutY, craneZ0 - 9.0],
    withAlpha(PALETTE.kscLutAmber, 0.72),
    0.9
  );

  // Apollo Crew Emergency High-Speed Slidewire Cables (Level 320 ft -> Slidewire Bunker at [-350, -62])
  const swStartX = lutX - lutHalfWidthAt(97.5);
  const swEndX = -350;
  const swEndZ = earthCurvatureDropM(swEndX, -62) + zGround + 9.2;
  for (const syOff of [-3.5, 0, 3.5]) {
    padBatch.pushSegment(
      [swStartX, lutY + syOff * 0.6, 97.5],
      [swEndX, -62 + syOff, swEndZ],
      withAlpha(PALETTE.kscLutAmber, 0.42),
      0.85
    );
  }

  // =========================================================================
  // 5. 1969 APOLLO 11 KSC BUILDINGS, PROPELLANT FARMS, CRAWLERWAY & VEHICLES
  // =========================================================================
  appendKscBuildings(padBatch, occluder, zGround);
  appendKscStaticVehicles(padBatch, occluder, zGround);

  // =========================================================================
  // 6. CAPE CANAVERAL / FLORIDA ATLANTIC COASTLINE CONTOURS
  // =========================================================================
  const pushEarthLine = (
    target: LineSegmentBatch,
    xyPts: readonly (readonly [number, number])[],
    color: Rgba,
    widthPx: number,
    glowWeight = 0,
    liftM = 0.6,
    maxChordM = 12_000
  ): void => {
    if (xyPts.length < 2) {
      return;
    }
    const pts: Vec3[] = [];
    for (let i = 0; i < xyPts.length - 1; i++) {
      const [x0, y0] = xyPts[i];
      const [x1, y1] = xyPts[i + 1];
      const segLen = Math.hypot(x1 - x0, y1 - y0);
      const sub = Math.max(1, Math.ceil(segLen / maxChordM));
      const startK = i === 0 ? 0 : 1;
      for (let k = startK; k <= sub; k++) {
        const f = k / sub;
        const x = x0 + (x1 - x0) * f;
        const y = y0 + (y1 - y0) * f;
        pts.push([x, y, earthCurvatureDropM(x, y) + zGround + liftM]);
      }
    }
    target.pushPolyline(pts, color, widthPx, glowWeight, false);
  };
  // Atlantic Ocean shoreline (Playalinda Beach just +650 m E of LC-39A, curving
  // around Cape Canaveral to the SE, running down Florida East Coast & North toward Daytona)
  const atlanticCoastKm: readonly (readonly [number, number])[] = [
    [-115, 290], // Jacksonville / Amelia Island
    [-92, 225], // St. Augustine
    [-64, 145], // Daytona Beach
    [-40, 88], // New Smyrna Beach
    [-18, 42], // Mosquito Lagoon barrier
    [-5.5, 16], // Playalinda North
    [0.65, 2.5], // Playalinda Beach right east of LC-39A!
    [2.1, -4.0], // LC-39A -> False Cape
    [6.8, -11.5], // Cape Canaveral Air Force Station
    [11.2, -18.0], // Cape Canaveral easternmost tip
    [5.8, -24.5], // Port Canaveral / Cocoa Beach
    [8.2, -48.0], // Patrick / Satellite Beach
    [16.0, -82.0], // Melbourne
    [26.0, -125.0], // Vero Beach
    [42.0, -185.0], // West Palm Beach
    [44.0, -265.0], // Fort Lauderdale / Miami
    [15.0, -340.0], // Florida Keys curve
  ];
  pushEarthLine(
    coastAndCorridorBatch,
    atlanticCoastKm.map(([xKm, yKm]) => [xKm * 1000, yKm * 1000]),
    PALETTE.earthCoastline,
    1.55,
    0.22,
    4.0
  );

  // Merritt Island / Banana River & Indian River Intracoastal Lagoon inner shoreline
  const lagoonShoreKm: readonly (readonly [number, number])[] = [
    [-26, 52],
    [-13, 24],
    [-6.2, 6.0], // Merritt Island West of LC-39A
    [-8.5, -5.5], // VAB / Turning Basin
    [-7.2, -19.0], // Merritt Island South
    [-2.5, -36.0], // Banana River mouth
    [2.0, -72.0],
    [10.0, -120.0],
  ];
  pushEarthLine(
    coastAndCorridorBatch,
    lagoonShoreKm.map(([xKm, yKm]) => [xKm * 1000, yKm * 1000]),
    PALETTE.earthLagoon,
    1.15,
    0.08,
    3.5
  );

  // Florida Gulf Coast contour (visible from high altitude 80..185 km!)
  const gulfCoastKm: readonly (readonly [number, number])[] = [
    [-220, 220], // Big Bend
    [-210, 120], // Cedar Key
    [-195, 20], // Clearwater
    [-188, -60], // Tampa Bay / Sarasota
    [-162, -145], // Fort Myers
    [-110, -235], // Everglades / Naples
    [-35, -315], // Cape Sable
  ];
  pushEarthLine(
    coastAndCorridorBatch,
    gulfCoastKm.map(([xKm, yKm]) => [xKm * 1000, yKm * 1000]),
    withAlpha(PALETTE.earthCoastline, 0.55),
    1.1,
    0.05,
    8.0
  );

  // =========================================================================
  // 6. LAUNCH AZIMUTH 72° CORRIDOR GROUND TRACK OVER THE CURVED ATLANTIC
  // =========================================================================
  const azRad = APOLLO11_LAUNCH_AZIMUTH_DEG * DEG_TO_RAD;
  const trackPoints: Vec3[] = [];
  const leftCorridor: Vec3[] = [];
  const rightCorridor: Vec3[] = [];
  const maxDownrangeM = 2_400_000;
  const maxCorridorChordM = 12_000;

  // Dense samples near LC-39A, then uniform <= 12 km chords (sagitta <= 2.83 m) out to 2,400 km
  const distStopsM: number[] = [0, 2_000, 6_000];
  for (let d = maxCorridorChordM; d <= maxDownrangeM; d += maxCorridorChordM) {
    distStopsM.push(d);
  }
  for (const distM of distStopsM) {
    const halfW = 1_500 + distM * 0.025;
    trackPoints.push(greatCirclePointEnu(azRad, distM, 12));
    leftCorridor.push(greatCircleOffsetPointEnu(azRad, distM, halfW, 12));
    rightCorridor.push(greatCircleOffsetPointEnu(azRad, distM, -halfW, 12));
  }

  coastAndCorridorBatch.pushDashedPolyline(
    trackPoints,
    PALETTE.earthAzimuthTrack,
    1.45,
    0.28,
    11_000,
    8_000
  );
  coastAndCorridorBatch.pushPolyline(
    leftCorridor,
    withAlpha(PALETTE.earthAzimuthTrack, 0.32),
    1.0,
    0,
    false
  );
  coastAndCorridorBatch.pushPolyline(
    rightCorridor,
    withAlpha(PALETTE.earthAzimuthTrack, 0.32),
    1.0,
    0,
    false
  );

  // Downrange milestone gate bars subdivided to <= 12 km chords across the curved Atlantic
  const gateKmMarks = [10, 25, 50, 100, 200, 400, 700, 1000, 1400, 1800, 2200];
  for (const km of gateKmMarks) {
    const dM = km * 1000;
    const barHalfW = (1_500 + dM * 0.025) * 1.15;
    const sub = Math.max(2, Math.ceil((2 * barHalfW) / maxCorridorChordM));
    const gatePts: Vec3[] = [];
    for (let s = 0; s <= sub; s++) {
      const crossM = -barHalfW + (2 * barHalfW * s) / sub;
      gatePts.push(greatCircleOffsetPointEnu(azRad, dM, crossM, 18));
    }
    coastAndCorridorBatch.pushPolyline(
      gatePts,
      withAlpha(PALETTE.earthAzimuthTrack, 0.65),
      1.3,
      0.22,
      false
    );
  }

  cachedKscPadGeo = {
    originEnuM: [0, 0, 0],
    padBatch,
    coastAndCorridorBatch,
    occluderMesh: occluder.build(),
  };
  return cachedKscPadGeo;
}

// ============================================================================
// CURVED EARTH SPHERE-CAP SOLID OCCLUDER & ORBITAL GEOGRAPHIC LAT/LON GRID
// ============================================================================

/**
 * Compute snapped geographic key `(latDeg, lonDeg)` for the cached curved Earth
 * sphere-cap occluder & orbital lat/lon wireframe grid.
 */
export function computeEarthOrbitalShellKey(
  refPosEnuM: Vec3,
  prevKey: EarthOrbitalShellKey | null = null
): EarthOrbitalShellKey {
  // Snap cleanly to exact LC-39A origin while within 30 km of the pad
  if (Math.hypot(refPosEnuM[0], refPosEnuM[1]) < 30_000) {
    return {
      snapLatDeg: KSC_LC39A_FRAME.latDeg,
      snapLonDeg: KSC_LC39A_FRAME.lonDeg,
    };
  }

  const fixed = surfaceEnuToBodyFixed(refPosEnuM, KSC_LC39A_FRAME);
  const r = Math.max(1, vec3Length(fixed));
  const latDeg = (Math.asin(clamp(fixed[2] / r, -1, 1)) * 180) / Math.PI;
  const lonDeg = (Math.atan2(fixed[1], fixed[0]) * 180) / Math.PI;

  const snapStepDeg = 1.0; // ~111 km hysteresis step -> minimal rebuilds across ascent
  if (
    prevKey &&
    Math.abs(latDeg - prevKey.snapLatDeg) < snapStepDeg * 0.72 &&
    Math.abs(lonDeg - prevKey.snapLonDeg) < snapStepDeg * 0.72
  ) {
    return prevKey;
  }

  return {
    snapLatDeg: Math.round(latDeg / snapStepDeg) * snapStepDeg,
    snapLonDeg: Math.round(lonDeg / snapStepDeg) * snapStepDeg,
  };
}

/** Exact equality check for two `EarthOrbitalShellKey` instances. */
export function earthOrbitalShellKeysEqual(
  a: EarthOrbitalShellKey,
  b: EarthOrbitalShellKey
): boolean {
  return a.snapLatDeg === b.snapLatDeg && a.snapLonDeg === b.snapLonDeg;
}

/**
 * Build the curved Earth sphere-cap solid matte-void occluder (`EARTH_RADIUS = 6,371,008.8 m`)
 * and geographic latitude/longitude wireframe arcs centered around `key` (stored
 * relative to `originEnuM` in float64 -> float32 for zero jitter near LC-39A AND
 * full starfield occlusion behind Earth's curved limb all the way to 185 km orbit!).
 */
export function buildEarthOrbitalShell(
  refPosEnuM: Vec3,
  explicitKey?: EarthOrbitalShellKey
): EarthOrbitalShell {
  const key = explicitKey ?? computeEarthOrbitalShellKey(refPosEnuM, null);

  const lat0 = key.snapLatDeg * DEG_TO_RAD;
  const lon0 = key.snapLonDeg * DEG_TO_RAD;
  const rOcc = EARTH_OCCLUDER_RADIUS_M; // Inset 36 m beneath EARTH_RADIUS
  const rGrid = EARTH_GRID_RADIUS_M; // 26 m above occluder; <= 0.2 deg chords have sagitta <= 9.7 m

  // Anchor origin at snapped sub-vehicle surface point on Earth's sphere
  const anchorFixed: Vec3 = [
    rOcc * Math.cos(lat0) * Math.cos(lon0),
    rOcc * Math.cos(lat0) * Math.sin(lon0),
    rOcc * Math.sin(lat0),
  ];
  const originEnuM = bodyFixedToSurfaceEnu(anchorFixed, KSC_LC39A_FRAME);

  // Build orthonormal local spherical tangent basis around nadir unit vector `n0`
  const n0 = evaluateEarthLocalUpEnu(originEnuM);
  const refAxis: Vec3 = Math.abs(n0[2]) < 0.9 ? [0, 0, 1] : [0, 1, 0];
  const e1 = vec3Normalize(vec3Cross(refAxis, n0));
  const e2 = vec3Cross(n0, e1);

  // =========================================================================
  // 1. WATERTIGHT SOLID CURVED EARTH SPHERE CAP OCCLUDER (0°..93° CENTRAL ANGLE)
  // =========================================================================
  const occluder = new SolidMeshBuilder();
  // Center pole vertex at origin (0, 0, 0) in local shell frame
  const centerIdx = occluder.addVertex(0, 0, 0);

  // Dense near-pad rings + <= 0.05 rad spacing through the entire horizon & outer limb band
  const ringAnglesRad = [
    0.0004, 0.0012, 0.0035, 0.009, 0.02, 0.038, 0.06, 0.1, 0.14, 0.18, 0.22, 0.26, 0.3, 0.34, 0.38,
    0.42, 0.46, 0.5, 0.54, 0.59, 0.64, 0.69, 0.74, 0.79, 0.84, 0.89, 0.94, 0.99, 1.04, 1.09, 1.14,
    1.19, 1.24, 1.29, 1.34, 1.39, 1.44, 1.49, 1.54, 1.59, 1.62,
  ];
  const azSegs = 96; // Exact match to `limbSegs = 96` so stars never peek beneath the limb

  const earthCenterRelX = -originEnuM[0];
  const earthCenterRelY = -originEnuM[1];
  const earthCenterRelZ = -EARTH_RADIUS - originEnuM[2];

  const ringStartIndices: number[] = [];
  for (let rIdx = 0; rIdx < ringAnglesRad.length; rIdx++) {
    const theta = ringAnglesRad[rIdx];
    const sinT = Math.sin(theta);
    const cosT = Math.cos(theta);
    const startIdx = centerIdx + 1 + rIdx * azSegs;
    ringStartIndices.push(startIdx);

    for (let s = 0; s < azSegs; s++) {
      const a = (s / azSegs) * Math.PI * 2;
      const ca = Math.cos(a);
      const sa = Math.sin(a);
      const ux = cosT * n0[0] + sinT * (ca * e1[0] + sa * e2[0]);
      const uy = cosT * n0[1] + sinT * (ca * e1[1] + sa * e2[1]);
      const uz = cosT * n0[2] + sinT * (ca * e1[2] + sa * e2[2]);
      occluder.addVertex(
        earthCenterRelX + rOcc * ux,
        earthCenterRelY + rOcc * uy,
        earthCenterRelZ + rOcc * uz
      );
    }
  }

  // Center fan connecting pole to first ring
  const firstRing = ringStartIndices[0];
  for (let s = 0; s < azSegs; s++) {
    const next = (s + 1) % azSegs;
    occluder.addTriangle(centerIdx, firstRing + s, firstRing + next);
  }
  // Concentric spherical quad strips out past the 90° limb
  for (let rIdx = 0; rIdx < ringAnglesRad.length - 1; rIdx++) {
    const r0 = ringStartIndices[rIdx];
    const r1 = ringStartIndices[rIdx + 1];
    for (let s = 0; s < azSegs; s++) {
      const next = (s + 1) % azSegs;
      occluder.addQuad(r0 + s, r1 + s, r1 + next, r0 + next);
    }
  }

  // =========================================================================
  // 2. GEOGRAPHIC ORBITAL LATITUDE / LONGITUDE WIREFRAME ARCS
  // =========================================================================
  const gridBatch = new LineSegmentBatch(2048);

  const geoToLocal = (latDeg: number, lonDeg: number): Vec3Mut => {
    const la = latDeg * DEG_TO_RAD;
    const lo = lonDeg * DEG_TO_RAD;
    const pf: Vec3 = [
      rGrid * Math.cos(la) * Math.cos(lo),
      rGrid * Math.cos(la) * Math.sin(lo),
      rGrid * Math.sin(la),
    ];
    const enu = bodyFixedToSurfaceEnu(pf, KSC_LC39A_FRAME);
    return [enu[0] - originEnuM[0], enu[1] - originEnuM[1], enu[2] - originEnuM[2]];
  };

  const stepDeg = 3.0;
  const chordStepDeg = 0.2; // <= 0.2 deg chords -> sagitta <= 9.7 m < 26 m radial clearance above rOcc
  const spanLatDeg = 21.0;
  const spanLonDeg = 27.0;
  const minLat = Math.max(-80, Math.floor((key.snapLatDeg - spanLatDeg) / stepDeg) * stepDeg);
  const maxLat = Math.min(80, Math.ceil((key.snapLatDeg + spanLatDeg) / stepDeg) * stepDeg);
  const minLon = Math.floor((key.snapLonDeg - spanLonDeg) / stepDeg) * stepDeg;
  const maxLon = Math.ceil((key.snapLonDeg + spanLonDeg) / stepDeg) * stepDeg;

  const gridColorForDist = (dDeg: number): Rgba => {
    const t = clamp(dDeg / 24, 0, 1);
    const inv = 1 - t;
    return [
      PALETTE.earthGridNear[0] * inv + PALETTE.earthGridFar[0] * t,
      PALETTE.earthGridNear[1] * inv + PALETTE.earthGridFar[1] * t,
      PALETTE.earthGridNear[2] * inv + PALETTE.earthGridFar[2] * t,
      PALETTE.earthGridNear[3] * inv + PALETTE.earthGridFar[3] * t,
    ];
  };

  // Parallels (constant latitude arcs subdivided to <= 0.2 deg chords)
  const lonChordSteps = Math.max(1, Math.round((maxLon - minLon) / chordStepDeg));
  for (let lat = minLat; lat <= maxLat + 1e-4; lat += stepDeg) {
    const isMajor = Math.abs(lat % 9) < 0.01 || Math.abs(lat % 15) < 0.01;
    let prev: Vec3Mut | null = null;
    for (let s = 0; s <= lonChordSteps; s++) {
      const lon = minLon + ((maxLon - minLon) * s) / lonChordSteps;
      const cur = geoToLocal(lat, lon);
      if (prev) {
        const midLon = lon - 0.5 * ((maxLon - minLon) / lonChordSteps);
        const dDeg = Math.hypot(lat - key.snapLatDeg, midLon - key.snapLonDeg);
        const col = gridColorForDist(dDeg);
        gridBatch.pushSegment(prev, cur, col, isMajor ? 1.25 : 0.85, 0);
      }
      prev = cur;
    }
  }

  // Meridians (constant longitude arcs subdivided to <= 0.2 deg chords)
  const latChordSteps = Math.max(1, Math.round((maxLat - minLat) / chordStepDeg));
  for (let lon = minLon; lon <= maxLon + 1e-4; lon += stepDeg) {
    const isMajor = Math.abs(lon % 9) < 0.01 || Math.abs(lon % 15) < 0.01;
    let prev: Vec3Mut | null = null;
    for (let s = 0; s <= latChordSteps; s++) {
      const lat = minLat + ((maxLat - minLat) * s) / latChordSteps;
      const cur = geoToLocal(lat, lon);
      if (prev) {
        const midLat = lat - 0.5 * ((maxLat - minLat) / latChordSteps);
        const dDeg = Math.hypot(midLat - key.snapLatDeg, lon - key.snapLonDeg);
        const col = gridColorForDist(dDeg);
        gridBatch.pushSegment(prev, cur, col, isMajor ? 1.25 : 0.85, 0);
      }
      prev = cur;
    }
  }

  return {
    key,
    originEnuM,
    gridBatch,
    occluderMesh: occluder.build(),
  };
}

/**
 * Append dynamic camera-relative curved Earth atmospheric limb glow AND
 * atmospheric boundary bands (`12 km` Tropopause / Max-Q, `50 km` Stratopause,
 * `100 km` Kármán Line, `185.2 km` Target Earth Parking Orbit arc!) along the
 * `72°` launch plane and curved horizon.
 */
export function appendEarthAtmosphericHorizonAndBands(
  batch: LineSegmentBatch,
  vehiclePosEnuM: Vec3,
  cameraPosEnuM: Vec3
): void {
  // 1. Curved Earth Horizon Limb Glow around camera's exact geometric horizon
  const camR = Math.hypot(cameraPosEnuM[0], cameraPosEnuM[1], cameraPosEnuM[2] + EARTH_RADIUS);
  const camAlt = Math.max(25, camR - EARTH_RADIUS);
  const nCam = evaluateEarthLocalUpEnu(cameraPosEnuM);
  const refAxis: Vec3 = Math.abs(nCam[2]) < 0.9 ? [0, 0, 1] : [0, 1, 0];
  const uCam = vec3Normalize(vec3Cross(refAxis, nCam));
  const vCam = vec3Cross(nCam, uCam);

  const cosH = clamp(EARTH_RADIUS / Math.max(EARTH_RADIUS + 25, camR), 0.2, 0.999999);
  const thetaH = Math.acos(cosH);
  const sinH = Math.sin(thetaH);
  const limbRadius = EARTH_RADIUS + clamp(camAlt * 0.012, 40, 2_500);
  const limbSegs = 96;

  let prevLimb: Vec3Mut | null = null;
  for (let i = 0; i <= limbSegs; i++) {
    const a = (i / limbSegs) * Math.PI * 2;
    const ca = Math.cos(a);
    const sa = Math.sin(a);
    const ux = cosH * nCam[0] + sinH * (ca * uCam[0] + sa * vCam[0]);
    const uy = cosH * nCam[1] + sinH * (ca * uCam[1] + sa * vCam[1]);
    const uz = cosH * nCam[2] + sinH * (ca * uCam[2] + sa * vCam[2]);
    const worldPt: Vec3 = [limbRadius * ux, limbRadius * uy, limbRadius * uz - EARTH_RADIUS];
    const rel = worldToCameraRelative(worldPt, cameraPosEnuM);
    if (prevLimb) {
      batch.pushSegment(prevLimb, rel, PALETTE.earthLimbGlow, 1.45, 0.45);
    }
    prevLimb = rel;
  }

  // 2. Atmospheric Boundary Arcs & 185.2 km Target Parking Orbit Arc along 72° Launch Plane
  const azRad = APOLLO11_LAUNCH_AZIMUTH_DEG * DEG_TO_RAD;
  const vehDownrangeApprox = Math.max(
    0,
    vehiclePosEnuM[0] * Math.sin(azRad) + vehiclePosEnuM[1] * Math.cos(azRad)
  );
  const arcCenterM = Math.max(350_000, vehDownrangeApprox);
  const arcHalfSpanM = clamp(650_000 + camAlt * 6.5, 650_000, 1_800_000);
  const startArcM = Math.max(-180_000, arcCenterM - arcHalfSpanM);
  const endArcM = arcCenterM + arcHalfSpanM;

  const bands: readonly {
    altM: number;
    color: Rgba;
    widthPx: number;
    glow: number;
    dashed: boolean;
  }[] = [
    { altM: 12_000, color: PALETTE.earthAtmoTropo, widthPx: 1.05, glow: 0.16, dashed: false },
    { altM: 50_000, color: PALETTE.earthAtmoStrato, widthPx: 1.1, glow: 0.2, dashed: false },
    { altM: 100_000, color: PALETTE.earthAtmoKarman, widthPx: 1.25, glow: 0.28, dashed: true },
    {
      altM: APOLLO11_PARKING_ORBIT_ALT_M,
      color: PALETTE.earthParkingOrbit,
      widthPx: 1.5,
      glow: 0.42,
      dashed: true,
    },
  ];

  const samples = 56;
  for (const band of bands) {
    const pts: Vec3[] = [];
    for (let i = 0; i <= samples; i++) {
      const dM = startArcM + ((endArcM - startArcM) * i) / samples;
      const wp = greatCirclePointEnu(azRad, dM, band.altM);
      pts.push(worldToCameraRelative(wp, cameraPosEnuM));
    }
    if (band.dashed) {
      batch.pushDashedPolyline(pts, band.color, band.widthPx, band.glow, 32_000, 22_000);
    } else {
      batch.pushPolyline(pts, band.color, band.widthPx, band.glow, false);
    }
  }
}
