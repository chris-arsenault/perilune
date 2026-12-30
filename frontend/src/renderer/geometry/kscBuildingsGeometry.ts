/**
 * Authentic July 16, 1969 Apollo 11 Kennedy Space Center Launch Complex 39
 * buildings, propellant farms & industrial landmarks in "Chimera" super-HD wireframe:
 *
 *   Ring 1 — Pad 39A Immediate Perimeter (100 – 450 m):
 *     - LOX Storage Sphere (18.3 m dia geodesic sphere on 8 legs + cryo pipe)
 *     - LH2 Storage Sphere (18.3 m dia) + 28 m Burn-Off Flare Stack
 *     - RP-1 Kerosene Fuel Farm (3 horizontal tanks + containment berm)
 *     - High-Pressure GN2/GHe Gas Battery
 *     - Pad Terminal Connection Room (PTCR) & Environmental Control System (ECS) bunkers
 *     - 1969 Apollo Ground-Level Deluge Water Storage Tank & Pump House (NO 1979 Shuttle tower)
 *     - Slidewire Emergency Bunker & Cable Anchor Pylons
 *     - 4x Lattice Xenon Searchlight / Camera Towers + Perimeter Fence & Gatehouse + Viewing Stand
 *
 *   Ring 2 — Crawlerway & Neighboring Pad (450 m – 3 km):
 *     - Twin 12.2 m River-Rock Crawlerway lanes with Turnaround Spur & Pad 39B North Fork
 *     - Launch Complex 39B (~2.62 km NNW, Apollo 10 launch site)
 *
 *   Ring 3 — KSC Industrial Area (~4.8 – 5.2 km WSW):
 *     - Vehicle Assembly Building (VAB: 160 m High Bay + 64 m Low Bay + 4x 139 m inverted-T doors)
 *     - Launch Control Center (LCC: sloped Firing Rooms 1–4 + enclosed VAB walkway bridge)
 *     - Press Site Grandstand, Countdown Clock & VAB Turning Basin / Barge Canal
 *
 * Pure TypeScript with zero DOM, WebGL, or React dependencies.
 */

import { EARTH_RADIUS, SATURN_V_GEOMETRY, type Vec3 } from "../../contracts";
import { LineSegmentBatch, SolidMeshBuilder } from "../lineBuffer";
import { PALETTE, withAlpha, type Rgba } from "../palette";
import {
  addSolidBox,
  addSolidFrustum,
  pushWireBox,
  pushWireFrustumZ,
  sphericalCurvatureDropM,
} from "./primitives";
import { KSC_VEHICLE_LANDMARKS } from "./kscVehiclesGeometry";

function groundZAt(x: number, y: number, zGround: number): number {
  return sphericalCurvatureDropM(x, y, EARTH_RADIUS) + zGround;
}

/** Subdivide a ground-hugging polyline along Earth's curvature so chords stay strictly above occluder. */
function pushCurvedGroundPolyline(
  batch: LineSegmentBatch,
  xyPts: readonly (readonly [number, number])[],
  zGround: number,
  color: Rgba,
  widthPx: number,
  glowWeight = 0,
  liftM = 0.35,
  maxChordM = 600
): void {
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
      pts.push([x, y, groundZAt(x, y, zGround) + liftM]);
    }
  }
  batch.pushPolyline(pts, color, widthPx, glowWeight, false);
}

/** Build an authentic 18.3 m (60 ft) diameter Apollo cryogenic storage sphere on 8 braced legs. */
function pushCryoStorageSphere(
  batch: LineSegmentBatch,
  occluder: SolidMeshBuilder,
  cx: number,
  cy: number,
  zBase: number,
  radiusM: number,
  accentColor: Rgba
): void {
  const cz = zBase + radiusM + 3.4;

  // Geodesic latitude rings
  for (const latDeg of [-60, -30, 0, 30, 60]) {
    const latRad = (latDeg * Math.PI) / 180;
    const r = radiusM * Math.cos(latRad);
    const z = cz + radiusM * Math.sin(latRad);
    batch.pushCircle(
      [cx, cy, z],
      [1, 0, 0],
      [0, 1, 0],
      r,
      20,
      latDeg === 0 ? accentColor : withAlpha(accentColor, 0.78),
      latDeg === 0 ? 1.45 : 1.05,
      latDeg === 0 ? 0.16 : 0.05
    );
  }
  // 8 meridional ribs (pole-to-pole) + 8 equatorial steel support legs
  const legCount = 8;
  for (let i = 0; i < legCount; i++) {
    const a = (i / legCount) * Math.PI * 2;
    const ca = Math.cos(a);
    const sa = Math.sin(a);
    const meridPts: Vec3[] = [];
    for (let s = 0; s <= 10; s++) {
      const phi = -Math.PI * 0.5 + (s / 10) * Math.PI;
      const r = radiusM * Math.cos(phi);
      const z = cz + radiusM * Math.sin(phi);
      meridPts.push([cx + ca * r, cy + sa * r, z]);
    }
    batch.pushPolyline(meridPts, withAlpha(accentColor, 0.76), 1.0, 0.04, false);

    // Equator support leg down to concrete ring pad
    const legTop: Vec3 = [cx + ca * (radiusM + 0.3), cy + sa * (radiusM + 0.3), cz];
    const legBot: Vec3 = [cx + ca * (radiusM + 1.1), cy + sa * (radiusM + 1.1), zBase];
    batch.pushSegment(legTop, legBot, PALETTE.kscMobileLauncher, 1.3);
    // Diagonal sway brace between adjacent legs
    const aNext = ((i + 1) / legCount) * Math.PI * 2;
    const nextBot: Vec3 = [
      cx + Math.cos(aNext) * (radiusM + 1.1),
      cy + Math.sin(aNext) * (radiusM + 1.1),
      zBase + 1.2,
    ];
    batch.pushSegment(
      [cx + ca * (radiusM + 0.6), cy + sa * (radiusM + 0.6), cz - 4.0],
      nextBot,
      withAlpha(PALETTE.kscMobileLauncher, 0.6),
      0.85
    );
  }
  // Concrete foundation ring & solid spherical-approx occluder
  batch.pushCircle(
    [cx, cy, zBase + 0.2],
    [1, 0, 0],
    [0, 1, 0],
    radiusM + 2.4,
    20,
    PALETTE.kscConcrete,
    1.15
  );
  addSolidFrustum(
    occluder,
    cz - radiusM * 0.88,
    cz - radiusM * 0.35,
    radiusM * 0.42,
    radiusM * 0.9,
    12,
    cx,
    cy
  );
  addSolidFrustum(
    occluder,
    cz - radiusM * 0.35,
    cz + radiusM * 0.35,
    radiusM * 0.9,
    radiusM * 0.9,
    12,
    cx,
    cy
  );
  addSolidFrustum(
    occluder,
    cz + radiusM * 0.35,
    cz + radiusM * 0.88,
    radiusM * 0.9,
    radiusM * 0.42,
    12,
    cx,
    cy
  );
}

/** Build a horizontal cylindrical storage tank aligned along X (for RP-1 kerosene farm). */
function pushHorizontalTankX(
  batch: LineSegmentBatch,
  occluder: SolidMeshBuilder,
  cx: number,
  cy: number,
  zBase: number,
  lenM: number,
  radiusM: number,
  color: Rgba
): void {
  const cz = zBase + radiusM + 1.2;
  const halfL = lenM * 0.5;
  for (const fx of [-1, -0.5, 0, 0.5, 1]) {
    batch.pushCircle(
      [cx + fx * halfL, cy, cz],
      [0, 1, 0],
      [0, 0, 1],
      radiusM,
      14,
      color,
      Math.abs(fx) === 1 ? 1.3 : 0.95
    );
  }
  for (let k = 0; k < 6; k++) {
    const a = (k / 6) * Math.PI * 2;
    const dy = Math.cos(a) * radiusM;
    const dz = Math.sin(a) * radiusM;
    batch.pushSegment(
      [cx - halfL, cy + dy, cz + dz],
      [cx + halfL, cy + dy, cz + dz],
      withAlpha(color, 0.82),
      1.0
    );
  }
  // 2 Concrete cradle piers
  for (const px of [cx - halfL * 0.65, cx + halfL * 0.65]) {
    pushWireBox(
      batch,
      px - 0.6,
      px + 0.6,
      cy - radiusM,
      cy + radiusM,
      zBase,
      cz - radiusM * 0.5,
      PALETTE.kscConcrete,
      1.0
    );
  }
  addSolidBox(
    occluder,
    cx - halfL + 0.2,
    cx + halfL - 0.2,
    cy - radiusM * 0.82,
    cy + radiusM * 0.82,
    cz - radiusM * 0.82,
    cz + radiusM * 0.82
  );
}

/**
 * Append all 1969 Apollo 11 KSC Launch Complex 39 buildings, propellant farms,
 * crawlerway branches, LC-39B, VAB, Launch Control Center & Press Site into
 * `batch` and `occluder`.
 */
export function appendKscBuildings(
  batch: LineSegmentBatch,
  occluder: SolidMeshBuilder,
  zGround: number
): void {
  const pad = SATURN_V_GEOMETRY.pad;
  const zHardstand = pad.padDeckZ - pad.mlThicknessM - pad.pedestalHeightM; // -14.33 m

  // =========================================================================
  // RING 1: PAD 39A IMMEDIATE PERIMETER (100 – 450 m)
  // =========================================================================

  // 1. LOX Storage Sphere (~300 m NE, 18.3 m dia) + cryo transfer trestle up pad slope
  const loxX = 245;
  const loxY = 195;
  const loxZ = groundZAt(loxX, loxY, zGround);
  pushCryoStorageSphere(batch, occluder, loxX, loxY, loxZ, 9.15, PALETTE.kscCryoSphere);
  batch.pushPolyline(
    [
      [loxX - 8, loxY - 7, loxZ + 3.2],
      [110, 92, groundZAt(110, 92, zGround) + 3.2],
      [54, 48, zHardstand + 2.0],
    ],
    withAlpha(PALETTE.kscCryoSphere, 0.72),
    1.2,
    0.1,
    false
  );

  // 2. LH2 Storage Sphere (~300 m NW, 18.3 m dia) + 28 m Burn-Off Flare Stack
  const lh2X = -245;
  const lh2Y = 205;
  const lh2Z = groundZAt(lh2X, lh2Y, zGround);
  pushCryoStorageSphere(batch, occluder, lh2X, lh2Y, lh2Z, 9.15, PALETTE.kscCryoSphere);
  // Cryo feed line to pad
  batch.pushPolyline(
    [
      [lh2X + 8, lh2Y - 7, lh2Z + 3.2],
      [-115, 92, groundZAt(-115, 92, zGround) + 3.2],
      [-56, 48, zHardstand + 2.0],
    ],
    withAlpha(PALETTE.kscCryoSphere, 0.72),
    1.2,
    0.1,
    false
  );
  // 28 m LH2 Flare Stack with guy wires & elevated boil-off header pipe
  const [flX, flY] = KSC_VEHICLE_LANDMARKS.lh2FlareXY;
  const flZ = groundZAt(flX, flY, zGround);
  const flH = KSC_VEHICLE_LANDMARKS.lh2FlareHeightM;
  batch.pushSegment(
    [lh2X - 9, lh2Y + 8, lh2Z + 4.5],
    [flX, flY, flZ + 4.5],
    PALETTE.kscMobileLauncher,
    1.1
  );
  pushWireFrustumZ(batch, {
    cx: flX,
    cy: flY,
    zBottom: flZ,
    zTop: flZ + flH,
    rBottom: 1.1,
    rTop: 0.42,
    ringSegments: 8,
    ribCount: 4,
    hoopFracs: [0, 0.5, 1],
    ringColor: PALETTE.kscLutAmber,
    ringWidthPx: 1.2,
    glowWeight: 0.12,
  });
  for (let g = 0; g < 3; g++) {
    const a = (g / 3) * Math.PI * 2 + 0.35;
    batch.pushSegment(
      [flX, flY, flZ + flH * 0.78],
      [flX + Math.cos(a) * 18, flY + Math.sin(a) * 18, flZ],
      withAlpha(PALETTE.kscConcrete, 0.65),
      0.85
    );
  }

  // 3. RP-1 Kerosene Fuel Farm (3 horizontal cylindrical tanks + containment berm, ~285 m SE)
  const rpX = 205;
  const rpY = -195;
  const rpZ = groundZAt(rpX, rpY, zGround);
  pushWireBox(
    batch,
    rpX - 18,
    rpX + 18,
    rpY - 16,
    rpY + 16,
    rpZ,
    rpZ + 2.2,
    PALETTE.kscConcrete,
    1.15
  );
  for (const dy of [-8.5, 0, 8.5]) {
    pushHorizontalTankX(batch, occluder, rpX, rpY + dy, rpZ, 18.0, 2.35, PALETTE.kscFuelTank);
  }

  // 4. High-Pressure Gas (GN2 / GHe) Storage Battery (~215 m WNW)
  const gasX = -178;
  const gasY = 122;
  const gasZ = groundZAt(gasX, gasY, zGround);
  pushWireBox(
    batch,
    gasX - 16,
    gasX + 16,
    gasY - 8,
    gasY + 8,
    gasZ,
    gasZ + 3.4,
    PALETTE.kscConcrete,
    1.05
  );
  for (const dy of [-4.5, -1.5, 1.5, 4.5]) {
    batch.pushSegment(
      [gasX - 13, gasY + dy, gasZ + 2.2],
      [gasX + 13, gasY + dy, gasZ + 2.2],
      PALETTE.kscFuelTank,
      1.2
    );
  }

  // 5. Pad Terminal Connection Room (PTCR) & Environmental Control System (ECS) Blast Bunkers
  // Reinforced concrete bunkers nestled into the West pad perimeter beneath the hardstand
  const bunkers: readonly { x: number; y: number; dx: number; dy: number; h: number }[] = [
    { x: -118, y: -38, dx: 26, dy: 16, h: 7.2 }, // PTCR (telemetry & launch control relay bunker)
    { x: -118, y: 38, dx: 22, dy: 14, h: 6.4 }, // ECS (conditioned air & purge bunker)
  ];
  for (const b of bunkers) {
    const bz = groundZAt(b.x, b.y, zGround);
    pushWireBox(
      batch,
      b.x - b.dx * 0.5,
      b.x + b.dx * 0.5,
      b.y - b.dy * 0.5,
      b.y + b.dy * 0.5,
      bz,
      bz + b.h,
      PALETTE.kscConcrete,
      1.3
    );
    addSolidBox(
      occluder,
      b.x - b.dx * 0.5 + 0.2,
      b.x + b.dx * 0.5 - 0.2,
      b.y - b.dy * 0.5 + 0.2,
      b.y + b.dy * 0.5 - 0.2,
      bz + 0.15,
      bz + b.h - 0.15
    );
    // Roof blast hood lip & air-handling louver frame
    pushWireBox(
      batch,
      b.x - b.dx * 0.35,
      b.x + b.dx * 0.35,
      b.y - b.dy * 0.32,
      b.y + b.dy * 0.32,
      bz + b.h,
      bz + b.h + 1.4,
      PALETTE.kscMobileLauncher,
      1.0
    );
  }

  // 6. 1969 Apollo Ground-Level Deluge Water Storage Tank & Pump House (NO 1979 Shuttle water tower!)
  const delX = 165;
  const delY = 72;
  const delZ = groundZAt(delX, delY, zGround);
  pushWireFrustumZ(batch, {
    cx: delX,
    cy: delY,
    zBottom: delZ,
    zTop: delZ + 11.2,
    rBottom: 9.2,
    rTop: 9.2,
    ringSegments: 20,
    ribCount: 10,
    hoopFracs: [0, 0.35, 0.7, 1],
    ringColor: PALETTE.kscMobileLauncher,
    ringWidthPx: 1.25,
  });
  addSolidFrustum(occluder, delZ + 0.15, delZ + 11.0, 9.0, 9.0, 14, delX, delY);
  // Adjacent Deluge Pump House + twin high-pressure deluge mains running to pad hill
  pushWireBox(
    batch,
    delX - 24,
    delX - 11,
    delY - 7,
    delY + 7,
    delZ,
    delZ + 5.8,
    PALETTE.kscConcrete,
    1.2
  );
  addSolidBox(occluder, delX - 23.7, delX - 11.3, delY - 6.7, delY + 6.7, delZ + 0.15, delZ + 5.6);
  for (const pyOff of [-1.6, 1.6]) {
    batch.pushPolyline(
      [
        [delX - 24, delY + pyOff, delZ + 2.2],
        [98, 22 + pyOff, groundZAt(98, 22, zGround) + 2.2],
        [52, 8 + pyOff, zHardstand + 1.2],
      ],
      PALETTE.kscDelugeMist,
      1.1,
      0.08,
      false
    );
  }

  // 7. Slidewire Emergency Bunker & Cable Anchor Pylons (~360 m WSW)
  const bunX = -362;
  const bunY = -62;
  const bunZ = groundZAt(bunX, bunY, zGround);
  pushWireBox(
    batch,
    bunX - 11,
    bunX + 11,
    bunY - 8.5,
    bunY + 8.5,
    bunZ,
    bunZ + 4.8,
    PALETTE.kscConcrete,
    1.35
  );
  addSolidBox(occluder, bunX - 10.7, bunX + 10.7, bunY - 8.2, bunY + 8.2, bunZ + 0.15, bunZ + 4.6);
  // A-frame steel slidewire cable anchor pylons
  for (const py of [-5.5, 5.5]) {
    batch.pushPolyline(
      [
        [bunX + 8, bunY + py, bunZ + 4.8],
        [bunX + 12, bunY + py, bunZ + 9.2],
        [bunX + 16, bunY + py, bunZ],
      ],
      PALETTE.kscLutAmber,
      1.25,
      0.08,
      false
    );
  }
  batch.pushSegment(
    [bunX + 12, bunY - 5.5, bunZ + 9.2],
    [bunX + 12, bunY + 5.5, bunZ + 9.2],
    PALETTE.kscLutAmber,
    1.35
  );

  // 8. 4x Lattice Pad Xenon Searchlight / Camera Towers + Subtle Xenon Light Beams
  const searchTowers: readonly [number, number][] = [
    [-124, -118],
    [112, -118],
    [112, 118],
    [-124, 118],
  ];
  for (const [mx, my] of searchTowers) {
    const mz = groundZAt(mx, my, zGround);
    const mh = 36;
    pushWireFrustumZ(batch, {
      cx: mx,
      cy: my,
      zBottom: mz,
      zTop: mz + mh,
      rBottom: 2.2,
      rTop: 0.9,
      ringSegments: 4,
      ribCount: 4,
      hoopFracs: [0, 0.33, 0.66, 1],
      ringColor: PALETTE.kscConcrete,
      ringWidthPx: 1.15,
    });
    // Top xenon searchlight crossbar + subtle upward beam toward Saturn V
    batch.pushCircle(
      [mx, my, mz + mh],
      [1, 0, 0],
      [0, 1, 0],
      1.6,
      8,
      PALETTE.kscLutAmber,
      1.2,
      0.3
    );
    batch.pushSegment([mx, my, mz + mh], [0, 0, 56], PALETTE.kscSearchlight, 1.0, 0.14);
  }

  // Octagonal Pad 39A Security Perimeter Fence (~315 m radius) + West Gatehouse
  const fencePts: [number, number][] = [];
  for (let i = 0; i <= 8; i++) {
    const a = (i / 8) * Math.PI * 2 + Math.PI / 8;
    fencePts.push([Math.cos(a) * 320, Math.sin(a) * 310]);
  }
  pushCurvedGroundPolyline(
    batch,
    fencePts,
    zGround,
    withAlpha(PALETTE.kscConcrete, 0.58),
    1.0,
    0,
    2.4,
    180
  );
  // Gatehouse building at SW perimeter entrance
  const [ghX, ghY] = KSC_VEHICLE_LANDMARKS.gatehouseXY;
  const ghZ = groundZAt(ghX, ghY, zGround);
  pushWireBox(
    batch,
    ghX - 7,
    ghX + 7,
    ghY - 4.5,
    ghY + 4.5,
    ghZ,
    ghZ + 4.2,
    PALETTE.kscConcrete,
    1.2
  );
  addSolidBox(occluder, ghX - 6.8, ghX + 6.8, ghY - 4.3, ghY + 4.3, ghZ + 0.15, ghZ + 4.0);

  // LC-39A Camera / Press Viewing Mound (~340 m SW of pad — SURFACE_TRACK camera location)
  const viewX = -240;
  const viewY = -240;
  const viewZ = groundZAt(viewX, viewY, zGround);
  batch.pushCircle(
    [viewX, viewY, viewZ + 0.4],
    [1, 0, 0],
    [0, 1, 0],
    18,
    16,
    PALETTE.kscConcrete,
    1.05
  );
  pushWireBox(
    batch,
    viewX - 9,
    viewX + 9,
    viewY - 5,
    viewY + 5,
    viewZ,
    viewZ + 3.2,
    PALETTE.kscMobileLauncher,
    1.1
  );

  // =========================================================================
  // RING 2: TWIN CRAWLERWAY, PAD 39B FORK & LAUNCH COMPLEX 39B (~2.62 km NNW)
  // =========================================================================
  // Twin 12.2 m river-rock crawlerway lanes (outer edges ±19.8 m, inner median ±7.6 m)
  const cwXStops = [-192, -320, -460, -700, -1100, -1600, -2100, -2700, -3500, -4300, -4950];
  for (const laneY of [-19.8, -7.6, 7.6, 19.8]) {
    const lanePts = cwXStops.map((x) => {
      const bendY = x < -2400 ? ((x + 2400) / -2550) * -980 : 0;
      return [x, laneY + bendY] as const;
    });
    pushCurvedGroundPolyline(batch, lanePts, zGround, PALETTE.kscCrawlerway, 1.2, 0, 0.35, 450);
  }
  // North Crawlerway Fork splitting at X = -1150 toward Launch Complex 39B
  const padBX = -1_150;
  const padBY = 2_350;
  for (const laneX of [-16, 16]) {
    pushCurvedGroundPolyline(
      batch,
      [
        [padBX + laneX, 20],
        [padBX + laneX, 900],
        [padBX + laneX, 1700],
        [padBX + laneX, padBY - 115],
      ],
      zGround,
      withAlpha(PALETTE.kscCrawlerway, 0.78),
      1.05,
      0,
      0.35,
      450
    );
  }

  // Launch Complex 39B (Apollo 10 pad, ~2.62 km NNW of 39A)
  const padBZ = groundZAt(padBX, padBY, zGround);
  const padBTopZ = padBZ + pad.padHillHeightM;
  const padBTop: Vec3[] = [
    [padBX - 56, padBY - 50, padBTopZ],
    [padBX + 44, padBY - 50, padBTopZ],
    [padBX + 44, padBY + 50, padBTopZ],
    [padBX - 56, padBY + 50, padBTopZ],
  ];
  const padBBot: Vec3[] = [
    [padBX - 112, padBY - 105, padBZ],
    [padBX + 100, padBY - 105, padBZ],
    [padBX + 100, padBY + 105, padBZ],
    [padBX - 112, padBY + 105, padBZ],
  ];
  batch.pushPolyline(padBTop, PALETTE.kscConcrete, 1.25, 0, true);
  batch.pushPolyline(padBBot, withAlpha(PALETTE.kscConcrete, 0.72), 1.05, 0, true);
  for (let i = 0; i < 4; i++) {
    batch.pushSegment(padBTop[i], padBBot[i], PALETTE.kscConcrete, 1.05);
  }
  // Pad 39B North-South Flame Trench cut
  for (const sx of [-9, 9]) {
    batch.pushSegment(
      [padBX + sx, padBY - 65, padBZ],
      [padBX + sx, padBY + 65, padBZ],
      PALETTE.kscFlameTrench,
      1.0
    );
    batch.pushSegment(
      [padBX + sx, padBY - 50, padBTopZ],
      [padBX + sx, padBY + 50, padBTopZ],
      PALETTE.kscFlameTrench,
      1.0
    );
  }
  occluder.addClosedPrism(padBBot, padBTop);

  // =========================================================================
  // RING 3: KSC INDUSTRIAL AREA (~4.8 – 5.2 km WSW): VAB, LCC & PRESS SITE
  // =========================================================================

  // 11. Vehicle Assembly Building (VAB: 160 m High Bay + 64 m Low Bay + 4x 139 m Inverted-T Doors)
  const vabX = -5_150;
  const vabY = -1_020;
  const vabZ = groundZAt(vabX, vabY, zGround);
  const vabH = 160.0;
  const hbMinX = vabX - 68;
  const hbMaxX = vabX + 68;
  const hbMinY = vabY - 79;
  const hbMaxY = vabY + 79;

  // High Bay main volume (136 x 158 x 160 m)
  pushWireBox(batch, hbMinX, hbMaxX, hbMinY, hbMaxY, vabZ, vabZ + vabH, PALETTE.kscVabAccent, 1.55);
  addSolidBox(
    occluder,
    hbMinX + 0.5,
    hbMaxX - 0.5,
    hbMinY + 0.5,
    hbMaxY - 0.5,
    vabZ + 0.5,
    vabZ + vabH - 0.5
  );
  // Roof exhaust penthouse & structural bays
  pushWireBox(
    batch,
    hbMinX + 18,
    hbMaxX - 18,
    hbMinY + 22,
    hbMaxY - 22,
    vabZ + vabH,
    vabZ + vabH + 7,
    PALETTE.kscConcrete,
    1.15
  );
  // Structural vertical wall ribs on East face (facing Pad 39A)
  for (const ry of [-52, -26, 0, 26, 52]) {
    batch.pushSegment(
      [hbMaxX, vabY + ry, vabZ],
      [hbMaxX, vabY + ry, vabZ + vabH],
      withAlpha(PALETTE.kscConcrete, 0.72),
      1.0
    );
  }
  // Iconic East-facing 139 m Inverted-T High-Bay Roll-Out Doors (Bays 1 & 3)
  for (const doorY of [vabY - 38, vabY + 38]) {
    // Wide bottom bay door (46 m wide x 36 m tall) + tall narrow vertical slot (23 m wide x 139 m tall)
    batch.pushPolyline(
      [
        [hbMaxX + 0.4, doorY - 23, vabZ],
        [hbMaxX + 0.4, doorY - 23, vabZ + 36],
        [hbMaxX + 0.4, doorY - 11.5, vabZ + 36],
        [hbMaxX + 0.4, doorY - 11.5, vabZ + 139],
        [hbMaxX + 0.4, doorY + 11.5, vabZ + 139],
        [hbMaxX + 0.4, doorY + 11.5, vabZ + 36],
        [hbMaxX + 0.4, doorY + 23, vabZ + 36],
        [hbMaxX + 0.4, doorY + 23, vabZ],
      ],
      PALETTE.kscLutAmber,
      1.35,
      0.16,
      false
    );
  }
  // Iconic South/East-facing US Flag / NASA panel frame on upper High Bay facade
  pushWireBox(
    batch,
    hbMaxX - 0.5,
    hbMaxX + 0.6,
    vabY - 24,
    vabY + 24,
    vabZ + 82,
    vabZ + 146,
    PALETTE.kscLutRed,
    1.25,
    0.18
  );

  // VAB Low Bay (64 m tall x 84 m x 135 m attached to West/South side)
  const lbMinX = hbMinX - 84;
  const lbMaxX = hbMinX;
  const lbMinY = vabY - 68;
  const lbMaxY = vabY + 68;
  pushWireBox(batch, lbMinX, lbMaxX, lbMinY, lbMaxY, vabZ, vabZ + 64, PALETTE.kscConcrete, 1.3);
  addSolidBox(
    occluder,
    lbMinX + 0.5,
    lbMaxX - 0.5,
    lbMinY + 0.5,
    lbMaxY - 0.5,
    vabZ + 0.5,
    vabZ + 63.5
  );

  // 12. Launch Control Center (LCC: 4-story canted Firing Rooms 1-4 + enclosed VAB bridge)
  const lccX = -4_830;
  const lccY = -1_195;
  const lccZ = groundZAt(lccX, lccY, zGround);
  const lccH = 38.0;
  // Sloped/cantilevered upper firing-room prism facing East toward Pad 39A
  const lccBot: Vec3[] = [
    [lccX - 42, lccY - 58, lccZ],
    [lccX + 36, lccY - 58, lccZ],
    [lccX + 36, lccY + 58, lccZ],
    [lccX - 42, lccY + 58, lccZ],
  ];
  const lccTop: Vec3[] = [
    [lccX - 42, lccY - 58, lccZ + lccH],
    [lccX + 46, lccY - 58, lccZ + lccH],
    [lccX + 46, lccY + 58, lccZ + lccH],
    [lccX - 42, lccY + 58, lccZ + lccH],
  ];
  batch.pushPolyline(lccBot, PALETTE.kscMobileLauncher, 1.35, 0, true);
  batch.pushPolyline(lccTop, PALETTE.kscVabAccent, 1.45, 0.1, true);
  for (let i = 0; i < 4; i++) {
    batch.pushSegment(lccBot[i], lccTop[i], PALETTE.kscMobileLauncher, 1.3);
  }
  occluder.addClosedPrism(lccBot, lccTop);
  // Illuminated Firing Rooms 1–4 panoramic sloped glass window band facing East (+X)
  for (const zWin of [lccZ + 22, lccZ + 33]) {
    const f = (zWin - lccZ) / lccH;
    const xWin = lccX + 36 + 10 * f + 0.3;
    batch.pushSegment(
      [xWin, lccY - 54, zWin],
      [xWin, lccY + 54, zWin],
      PALETTE.kscLccWindow,
      1.55,
      0.35
    );
  }
  for (const wy of [-54, -27, 0, 27, 54]) {
    batch.pushSegment(
      [lccX + 36 + 10 * (22 / lccH) + 0.3, lccY + wy, lccZ + 22],
      [lccX + 36 + 10 * (33 / lccH) + 0.3, lccY + wy, lccZ + 33],
      PALETTE.kscLccWindow,
      1.2,
      0.28
    );
  }
  // Elevated enclosed VAB-to-LCC walkway bridge
  batch.pushPolyline(
    [
      [hbMaxX, vabY - 62, vabZ + 14],
      [lccX - 42, lccY + 42, lccZ + 14],
      [lccX - 42, lccY + 42, lccZ + 21],
      [hbMaxX, vabY - 62, vabZ + 21],
    ],
    PALETTE.kscMobileLauncher,
    1.15,
    0,
    true
  );

  // 13. Apollo 11 Press Site Grandstand, Iconic Countdown Clock & VAB Turning Basin
  const pressX = -4_690;
  const pressY = -980;
  const pressZ = groundZAt(pressX, pressY, zGround);
  pushWireBox(
    batch,
    pressX - 18,
    pressX + 18,
    pressY - 42,
    pressY + 42,
    pressZ,
    pressZ + 12,
    PALETTE.kscConcrete,
    1.15
  );
  // Iconic Press Site Countdown Clock billboard facing West toward grandstand (visible glowing amber frame)
  pushWireBox(
    batch,
    pressX + 34,
    pressX + 38,
    pressY - 11,
    pressY + 11,
    pressZ + 5,
    pressZ + 17,
    PALETTE.kscLutAmber,
    1.4,
    0.3
  );
  // VAB Turning Basin & Barge Canal waterline outline
  pushCurvedGroundPolyline(
    batch,
    [
      [-4820, -860],
      [-4420, -860],
      [-4420, -520],
      [-4820, -520],
      [-4820, -860],
    ],
    zGround,
    PALETTE.earthLagoon,
    1.25,
    0.1,
    0.4,
    300
  );
}
