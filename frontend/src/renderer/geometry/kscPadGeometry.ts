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

/** Surrounding Florida sea-level / concrete ground plane elevation below Mobile Launcher deck (m). */
export const KSC_GROUND_LEVEL_Z_M = -18.0;

/**
 * Radius of the solid curved Earth sphere-cap depth occluder (m).
 * Inset 36 m beneath `EARTH_RADIUS` so LC-39A ground (`-18 m`), Florida coastline,
 * 72° azimuth corridor, and geographic orbital lat/lon grid chords (`≤ 15 km` / `≤ 0.2°`)
 * remain strictly above the occluder sphere at every midpoint.
 */
export const EARTH_OCCLUDER_RADIUS_M = EARTH_RADIUS - 36.0;

/** Radius of the curved Earth geographic latitude/longitude wireframe grid (m). */
export const EARTH_GRID_RADIUS_M = EARTH_RADIUS - 10.0;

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
  const r2 = xEastM * xEastM + yNorthM * yNorthM;
  const maxR2 = EARTH_RADIUS * EARTH_RADIUS * 0.9999;
  if (r2 >= maxR2) {
    return -EARTH_RADIUS;
  }
  return Math.sqrt(EARTH_RADIUS * EARTH_RADIUS - r2) - EARTH_RADIUS;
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

/** Push a crisp 3D wireframe box (12 edges, zero diagonals). */
function pushBoxWire(
  batch: LineSegmentBatch,
  minX: number,
  maxX: number,
  minY: number,
  maxY: number,
  minZ: number,
  maxZ: number,
  color: Rgba,
  widthPx: number,
  glowWeight = 0
): void {
  const b: Vec3[] = [
    [minX, minY, minZ],
    [maxX, minY, minZ],
    [maxX, maxY, minZ],
    [minX, maxY, minZ],
  ];
  const t: Vec3[] = [
    [minX, minY, maxZ],
    [maxX, minY, maxZ],
    [maxX, maxY, maxZ],
    [minX, maxY, maxZ],
  ];
  batch.pushPolyline(b, color, widthPx, glowWeight, true);
  batch.pushPolyline(t, color, widthPx, glowWeight, true);
  for (let i = 0; i < 4; i++) {
    batch.pushSegment(b[i], t[i], color, widthPx, glowWeight);
  }
}

/** Add a solid axis-aligned box prism to a `SolidMeshBuilder`. */
function addSolidBox(
  builder: SolidMeshBuilder,
  minX: number,
  maxX: number,
  minY: number,
  maxY: number,
  minZ: number,
  maxZ: number
): void {
  const b: Vec3[] = [
    [minX, minY, minZ],
    [maxX, minY, minZ],
    [maxX, maxY, minZ],
    [minX, maxY, minZ],
  ];
  const t: Vec3[] = [
    [minX, minY, maxZ],
    [maxX, minY, maxZ],
    [maxX, maxY, maxZ],
    [minX, maxY, maxZ],
  ];
  builder.addClosedPrism(b, t);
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

  const padBatch = new LineSegmentBatch(4096);
  const coastAndCorridorBatch = new LineSegmentBatch(2048);
  const occluder = new SolidMeshBuilder();

  const zDeck = SATURN_V_GEOMETRY.pad.padDeckZ; // 0.0 m
  const zMlBot = -7.6;
  const zGround = KSC_GROUND_LEVEL_Z_M; // -18.0 m

  // =========================================================================
  // 1. MOBILE LAUNCHER (ML) STEEL DECK & 4 HOLD-DOWN ARMS (Z = -7.6..0.0 m)
  // =========================================================================
  const mlMinX = -38;
  const mlMaxX = 14;
  const mlMinY = -21;
  const mlMaxY = 21;

  pushBoxWire(
    padBatch,
    mlMinX,
    mlMaxX,
    mlMinY,
    mlMaxY,
    zMlBot,
    zDeck,
    PALETTE.kscMobileLauncher,
    1.55
  );
  // Deck perimeter framing & top stiffening beams
  for (const gx of [-30, -18, -8, 8]) {
    padBatch.pushSegment([gx, mlMinY, zDeck], [gx, mlMaxY, zDeck], PALETTE.kscConcrete, 1.0);
  }
  for (const gy of [-12, 12]) {
    padBatch.pushSegment([mlMinX, gy, zDeck], [mlMaxX, gy, zDeck], PALETTE.kscConcrete, 1.0);
  }

  // Exhaust blast cutout centered beneath Saturn V F-1 engines
  const holeR = 7.4;
  pushBoxWire(
    padBatch,
    -holeR,
    holeR,
    -holeR,
    holeR,
    zMlBot,
    zDeck,
    PALETTE.kscLutAmber,
    1.4,
    0.15
  );

  // 4 Saturn V Hold-Down Arms gripping S-IC base skirt
  const holdAngles = [Math.PI * 0.25, Math.PI * 0.75, Math.PI * 1.25, Math.PI * 1.75];
  for (const a of holdAngles) {
    const ca = Math.cos(a);
    const sa = Math.sin(a);
    const basePt: Vec3 = [ca * 8.4, sa * 8.4, zDeck];
    const kneePt: Vec3 = [ca * 7.6, sa * 7.6, zDeck + 3.2];
    const tipPt: Vec3 = [ca * 5.25, sa * 5.25, zDeck + 2.8];
    const innerBase: Vec3 = [ca * 6.8, sa * 6.8, zDeck];
    padBatch.pushPolyline([basePt, kneePt, tipPt], PALETTE.kscLutAmber, 1.7, 0.2, false);
    padBatch.pushSegment(innerBase, kneePt, PALETTE.kscMobileLauncher, 1.2);
    padBatch.pushSegment(innerBase, tipPt, PALETTE.kscMobileLauncher, 1.1);
  }

  // 3 Tail Service Masts (TSMs) on West (-X) edge of exhaust pit
  for (const ty of [-4.6, 0, 4.6]) {
    pushBoxWire(
      padBatch,
      -10.8,
      -8.4,
      ty - 0.85,
      ty + 0.85,
      zDeck,
      zDeck + 6.4,
      PALETTE.kscMobileLauncher,
      1.15
    );
  }

  // Solid matte-void occluder for Mobile Launcher platform (split around exhaust pit!)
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
  // 2. ELEVATED CONCRETE PAD 39A PYRAMID & NORTH-SOUTH FLAME TRENCH
  // =========================================================================
  const padTopRing: Vec3[] = [
    [-54, -48, zMlBot],
    [40, -48, zMlBot],
    [40, 48, zMlBot],
    [-54, 48, zMlBot],
  ];
  const padBotRing: Vec3[] = [
    [-116, -110, zGround],
    [102, -110, zGround],
    [102, 110, zGround],
    [-116, 110, zGround],
  ];
  padBatch.pushPolyline(padTopRing, PALETTE.kscConcrete, 1.5, 0, true);
  padBatch.pushPolyline(padBotRing, PALETTE.kscConcrete, 1.35, 0, true);
  for (let i = 0; i < 4; i++) {
    padBatch.pushSegment(padTopRing[i], padBotRing[i], PALETTE.kscConcrete, 1.35);
    // Clean intermediate slope tier ring
    const next = (i + 1) % 4;
    const mid0: Vec3 = [
      0.5 * (padTopRing[i][0] + padBotRing[i][0]),
      0.5 * (padTopRing[i][1] + padBotRing[i][1]),
      0.5 * (zMlBot + zGround),
    ];
    const mid1: Vec3 = [
      0.5 * (padTopRing[next][0] + padBotRing[next][0]),
      0.5 * (padTopRing[next][1] + padBotRing[next][1]),
      0.5 * (zMlBot + zGround),
    ];
    padBatch.pushSegment(mid0, mid1, withAlpha(PALETTE.kscConcrete, 0.55), 0.95);
  }
  // Solid concrete pyramid occluder split cleanly on East/West sides of the Flame Trench
  const occWestBot: Vec3[] = [
    [-115, -109, zGround],
    [-10, -109, zGround],
    [-10, 109, zGround],
    [-115, 109, zGround],
  ];
  const occWestTop: Vec3[] = [
    [-53.5, -47.5, zMlBot - 0.1],
    [-10, -47.5, zMlBot - 0.1],
    [-10, 47.5, zMlBot - 0.1],
    [-53.5, 47.5, zMlBot - 0.1],
  ];
  occluder.addClosedPrism(occWestBot, occWestTop);

  const occEastBot: Vec3[] = [
    [10, -109, zGround],
    [101, -109, zGround],
    [101, 109, zGround],
    [10, 109, zGround],
  ];
  const occEastTop: Vec3[] = [
    [10, -47.5, zMlBot - 0.1],
    [39.5, -47.5, zMlBot - 0.1],
    [39.5, 47.5, zMlBot - 0.1],
    [10, 47.5, zMlBot - 0.1],
  ];
  occluder.addClosedPrism(occEastBot, occEastTop);

  // Flame Trench concrete walls (North-South channel) + triangular wedge flame deflector
  const ftHalfW = 9.5;
  const ftLen = 104;
  for (const sx of [-ftHalfW, ftHalfW]) {
    padBatch.pushSegment([sx, -ftLen, zGround], [sx, ftLen, zGround], PALETTE.kscFlameTrench, 1.35);
    padBatch.pushSegment([sx, -48, zMlBot], [sx, 48, zMlBot], PALETTE.kscFlameTrench, 1.35);
    for (const fy of [-48, -24, 0, 24, 48]) {
      padBatch.pushSegment([sx, fy, zGround], [sx, fy, zMlBot], PALETTE.kscFlameTrench, 1.0);
    }
  }
  // Wedge flame deflector directly beneath Saturn V F-1 blast pit
  const defApexL: Vec3 = [-7.5, 0, zMlBot + 0.2];
  const defApexR: Vec3 = [7.5, 0, zMlBot + 0.2];
  padBatch.pushSegment(defApexL, defApexR, PALETTE.kscLutAmber, 1.5, 0.18);
  for (const sy of [-15, 15]) {
    padBatch.pushSegment([-7.5, sy, zGround], [7.5, sy, zGround], PALETTE.kscFlameTrench, 1.2);
    padBatch.pushSegment(defApexL, [-7.5, sy, zGround], PALETTE.kscFlameTrench, 1.15);
    padBatch.pushSegment(defApexR, [7.5, sy, zGround], PALETTE.kscFlameTrench, 1.15);
  }

  // 4 Pad perimeter lightning/camera masts
  for (const [mx, my] of [
    [-108, -104],
    [96, -104],
    [96, 104],
    [-108, 104],
  ] as const) {
    padBatch.pushSegment([mx, my, zGround], [mx, my, zGround + 34], PALETTE.kscConcrete, 1.2);
    padBatch.pushCircle(
      [mx, my, zGround + 34],
      [1, 0, 0],
      [0, 1, 0],
      1.2,
      8,
      PALETTE.kscLutAmber,
      1.1,
      0.25
    );
  }

  // =========================================================================
  // 3. ICONIC 120 m RED/AMBER LAUNCH UMBILICAL TOWER (LUT) AT [-24, 0, 0]
  // =========================================================================
  const [lutX, lutY, lutZ0] = SATURN_V_GEOMETRY.pad.lutOffsetEnuM;
  const lutH = SATURN_V_GEOMETRY.pad.lutHeightM; // 120 m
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

  // Central elevator shaft inside LUT (wireframe + subtle solid core occluder)
  pushBoxWire(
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

  // Iconic Hammerhead Crane atop the 120 m LUT
  const craneZ0 = lutZ0 + lutH;
  const craneZ1 = craneZ0 + 6.5;
  pushBoxWire(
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
  // Boom reaching East toward Saturn V + counterweight tail to West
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

  // 9 Umbilical / Service Swing Arms reaching East (+X) from LUT to Saturn V stack
  const swingArms: readonly { z: number; tipX: number; isWhiteRoom?: boolean }[] = [
    { z: 14.0, tipX: -5.4 },
    { z: 24.0, tipX: -5.4 },
    { z: 34.0, tipX: -5.4 },
    { z: 44.5, tipX: -5.4 }, // S-IC / S-II interstage
    { z: 56.0, tipX: -5.4 }, // S-II mid
    { z: 68.0, tipX: -5.2 }, // S-II / S-IVB interstage
    { z: 78.0, tipX: -3.6 }, // S-IVB tank
    { z: 85.2, tipX: -3.5 }, // Instrument Unit umbilical arm!
    { z: 97.5, tipX: -2.25, isWhiteRoom: true }, // Apollo Crew Access White Room Arm #9!
  ];

  for (const arm of swingArms) {
    const startX = lutX + lutHalfWidthAt(arm.z);
    const armCol = arm.isWhiteRoom ? PALETTE.kscWhiteRoom : PALETTE.kscLutAmber;
    const armGlow = arm.isWhiteRoom ? 0.35 : 0.1;
    const armW = arm.isWhiteRoom ? 1.55 : 1.25;
    const halfY = arm.isWhiteRoom ? 1.15 : 0.72;
    const hZ = arm.isWhiteRoom ? 2.4 : 1.35;

    // Truss boom from LUT East face to Saturn V service interface
    padBatch.pushSegment(
      [startX, lutY - halfY, arm.z],
      [arm.tipX, lutY - halfY, arm.z],
      armCol,
      armW,
      armGlow
    );
    padBatch.pushSegment(
      [startX, lutY + halfY, arm.z],
      [arm.tipX, lutY + halfY, arm.z],
      armCol,
      armW,
      armGlow
    );
    padBatch.pushSegment(
      [startX, lutY - halfY, arm.z + hZ],
      [arm.tipX, lutY - halfY, arm.z + hZ],
      armCol,
      armW * 0.85,
      armGlow
    );
    padBatch.pushSegment(
      [startX, lutY + halfY, arm.z + hZ],
      [arm.tipX, lutY + halfY, arm.z + hZ],
      armCol,
      armW * 0.85,
      armGlow
    );
    // End connector collar & mid-span vertical truss stanchions
    const midX = 0.5 * (startX + arm.tipX);
    for (const sx of [midX, arm.tipX]) {
      padBatch.pushSegment(
        [sx, lutY - halfY, arm.z],
        [sx, lutY - halfY, arm.z + hZ],
        armCol,
        armW * 0.8,
        armGlow
      );
      padBatch.pushSegment(
        [sx, lutY + halfY, arm.z],
        [sx, lutY + halfY, arm.z + hZ],
        armCol,
        armW * 0.8,
        armGlow
      );
      padBatch.pushSegment(
        [sx, lutY - halfY, arm.z],
        [sx, lutY + halfY, arm.z],
        armCol,
        armW * 0.8,
        armGlow
      );
      padBatch.pushSegment(
        [sx, lutY - halfY, arm.z + hZ],
        [sx, lutY + halfY, arm.z + hZ],
        armCol,
        armW * 0.8,
        armGlow
      );
    }

    // Apollo White Room enclosed crew cabin box right beside the Command Module hatch
    if (arm.isWhiteRoom) {
      pushBoxWire(
        padBatch,
        arm.tipX - 3.6,
        arm.tipX + 0.15,
        lutY - 1.45,
        lutY + 1.45,
        arm.z - 0.15,
        arm.z + 2.85,
        PALETTE.kscWhiteRoom,
        1.65,
        0.42
      );
    }
  }

  // =========================================================================
  // 4. CRAWLERWAY LEADING WEST + VAB DISTANT SILHOUETTE + VIEWING STAND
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

  // Twin crawlerway gravel lanes heading West from pad ramp toward VAB
  const cwXStops = [-116, -240, -500, -900, -1500, -2400, -3600, -4900];
  for (const laneY of [-19, -7, 7, 19]) {
    const lanePts = cwXStops.map((x) => {
      // Authentic gentle curve southward near the VAB turn
      const bendY = x < -2400 ? ((x + 2400) / -2500) * -950 : 0;
      return [x, laneY + bendY] as const;
    });
    pushEarthLine(padBatch, lanePts, PALETTE.kscCrawlerway, 1.2, 0, 0.35);
  }
  // Distant iconic Vehicle Assembly Building (VAB) wireframe block (~5 km WSW of LC-39A)
  const vabX = -5150;
  const vabY = -1020;
  const vabZ0 = earthCurvatureDropM(vabX, vabY) + zGround;
  pushBoxWire(
    padBatch,
    vabX - 80,
    vabX + 80,
    vabY - 79,
    vabY + 79,
    vabZ0,
    vabZ0 + 160,
    PALETTE.kscConcrete,
    1.35
  );

  // LC-39A Press / Spectator Viewing Berm marker (~340 m SW of pad)
  const viewX = -240;
  const viewY = -240;
  const viewZ = earthCurvatureDropM(viewX, viewY) + zGround;
  padBatch.pushCircle(
    [viewX, viewY, viewZ + 0.5],
    [1, 0, 0],
    [0, 1, 0],
    14,
    16,
    PALETTE.kscConcrete,
    1.0
  );

  // =========================================================================
  // 5. CAPE CANAVERAL / FLORIDA ATLANTIC COASTLINE CONTOURS
  // =========================================================================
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
