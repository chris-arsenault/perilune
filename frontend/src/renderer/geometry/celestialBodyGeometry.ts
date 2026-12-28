/**
 * Dual-body Earth & Moon unit-sphere Chimera wireframe graticules, watertight
 * solid matte-void occluders, lunar landmark crater rings, view-aligned horizon
 * rim halos, and angular-size-preserving distance proxy math for cislunar flight.
 *
 * Pure TypeScript with zero DOM, WebGL, or React dependencies.
 */

import { DEG_TO_RAD, type Vec3 } from "../../contracts";
import { LineSegmentBatch, SolidMeshBuilder, type SolidMeshData } from "../lineBuffer";
import { clamp, vec3Cross, vec3Dot, vec3Lerp, vec3Normalize, type Vec3Mut } from "../math";
import { PALETTE, withAlpha, type Rgba } from "../palette";

/** Unit-sphere wireframe + watertight solid depth occluder pair for a celestial body. */
export interface CelestialBodyGeometry {
  readonly wireframe: LineSegmentBatch;
  readonly occluder: SolidMeshData;
}

/** Convert geodetic/selenographic `(latDeg, lonDeg)` to a point on sphere of radius `r`. */
function sphericalPoint(latDeg: number, lonDeg: number, r = 1.0): Vec3 {
  const lat = latDeg * DEG_TO_RAD;
  const lon = lonDeg * DEG_TO_RAD;
  const cl = Math.cos(lat);
  return [cl * Math.cos(lon) * r, cl * Math.sin(lon) * r, Math.sin(lat) * r];
}

/**
 * Push a smooth circular crater or mare landmark ring onto the unit sphere at
 * `(latDeg, lonDeg)` with angular radius `angularRadiusDeg`.
 */
function pushSphereRing(
  batch: LineSegmentBatch,
  latDeg: number,
  lonDeg: number,
  angularRadiusDeg: number,
  segments: number,
  color: Rgba,
  widthPx: number,
  glowWeight: number,
  radius = 1.001
): void {
  const n = sphericalPoint(latDeg, lonDeg, 1.0);
  const ref: Vec3 = Math.abs(n[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0];
  const u = vec3Normalize(vec3Cross(ref, n));
  const v = vec3Cross(n, u);

  const angRad = angularRadiusDeg * DEG_TO_RAD;
  const cosA = Math.cos(angRad) * radius;
  const sinA = Math.sin(angRad) * radius;
  const center: Vec3 = [n[0] * cosA, n[1] * cosA, n[2] * cosA];

  batch.pushCircle(center, u, v, sinA, segments, color, widthPx, glowWeight);
}

/**
 * Push a spherical-surface polyline defined by `(latDeg, lonDeg)` pairs (e.g.
 * stylized continental coastlines on Earth), subdividing long great-circle arcs
 * to `<= 5 deg` per segment so chords stay strictly above the `0.997` solid
 * depth occluder (`1.0005 * cos(2.5 deg) = 0.99955 > 0.997`).
 */
function pushSphericalCoastPolyline(
  batch: LineSegmentBatch,
  coords: readonly (readonly [number, number])[],
  color: Rgba,
  widthPx: number,
  glowWeight: number,
  closed = true
): void {
  const n = coords.length;
  if (n < 2) {
    return;
  }
  const coastRadius = 1.0005;
  const maxStepRad = 5 * DEG_TO_RAD;
  const unitPts: Vec3[] = coords.map(([lat, lon]) => sphericalPoint(lat, lon, 1.0));
  const edgeCount = closed && n >= 3 ? n : n - 1;

  for (let i = 0; i < edgeCount; i++) {
    const a = unitPts[i];
    const b = unitPts[(i + 1) % n];
    const cosAng = clamp(vec3Dot(a, b), -1, 1);
    const omega = Math.acos(cosAng);
    const steps = Math.max(1, Math.ceil(omega / maxStepRad));

    let prev: Vec3 = [a[0] * coastRadius, a[1] * coastRadius, a[2] * coastRadius];
    for (let s = 1; s <= steps; s++) {
      const t = s / steps;
      const dir = vec3Normalize(vec3Lerp(a, b, t), b);
      const next: Vec3 = [dir[0] * coastRadius, dir[1] * coastRadius, dir[2] * coastRadius];
      batch.pushSegment(prev, next, color, widthPx, glowWeight);
      prev = next;
    }
  }
}

/**
 * Build a watertight unit-sphere UV triangle mesh (`radius = 0.997`) for Pass 1
 * matte-void / lit-surface hidden-line occlusion of real-scale Earth and Moon.
 */
export function buildCelestialSphereOccluder(
  latBands = 32,
  lonSegments = 56,
  insetRadius = 0.997
): SolidMeshData {
  const builder = new SolidMeshBuilder();

  const northPole = builder.addVertex(0, 0, insetRadius);
  const southPole = builder.addVertex(0, 0, -insetRadius);

  const ringStarts: number[] = [];
  for (let lat = 1; lat < latBands; lat++) {
    const phi = (lat / latBands) * Math.PI; // 0 = +Z north pole, PI = -Z south pole
    const sinP = Math.sin(phi);
    const cosP = Math.cos(phi);
    const startIdx = builder.addVertex(sinP * insetRadius, 0, cosP * insetRadius);
    ringStarts.push(startIdx);
    for (let lon = 1; lon < lonSegments; lon++) {
      const theta = (lon / lonSegments) * Math.PI * 2;
      builder.addVertex(
        sinP * Math.cos(theta) * insetRadius,
        sinP * Math.sin(theta) * insetRadius,
        cosP * insetRadius
      );
    }
  }

  // North polar cap fan
  const topRing = ringStarts[0];
  for (let lon = 0; lon < lonSegments; lon++) {
    const next = (lon + 1) % lonSegments;
    builder.addTriangle(northPole, topRing + lon, topRing + next);
  }

  // Mid-latitude quad bands
  for (let r = 0; r < ringStarts.length - 1; r++) {
    const cur = ringStarts[r];
    const nxt = ringStarts[r + 1];
    for (let lon = 0; lon < lonSegments; lon++) {
      const nextLon = (lon + 1) % lonSegments;
      builder.addQuad(cur + lon, nxt + lon, nxt + nextLon, cur + nextLon);
    }
  }

  // South polar cap fan
  const botRing = ringStarts[ringStarts.length - 1];
  for (let lon = 0; lon < lonSegments; lon++) {
    const next = (lon + 1) % lonSegments;
    builder.addTriangle(southPole, botRing + next, botRing + lon);
  }

  return builder.build();
}

/**
 * Build the unit-sphere Chimera wireframe + solid occluder for **Earth**:
 * - Cobalt/cyan latitude-longitude graticule (`15 deg` spacing)
 * - Highlighted Equator, Prime Meridian, Tropics & Polar Circles
 * - Stylized schematic continental outlines (including Florida / Cape Canaveral!)
 * - Glowing atmospheric horizon shell rings
 */
export function buildEarthGlobeGeometry(): CelestialBodyGeometry {
  const batch = new LineSegmentBatch(2048);

  // Meridians every 15 deg (24 total) at r = 1.0005 so chords stay strictly above 0.997 occluder
  const graticuleRadius = 1.0005;
  const merSteps = 36;
  for (let m = 0; m < 24; m++) {
    const lonDeg = m * 15;
    const isPrime = m === 0 || m === 12;
    const isMajor = m % 3 === 0;
    const col = isPrime
      ? PALETTE.earthGlobeEquator
      : isMajor
        ? PALETTE.earthGlobeMeridian
        : withAlpha(PALETTE.earthGlobeMeridian, 0.44);
    const width = isPrime ? 1.4 : isMajor ? 1.1 : 0.85;
    const glow = isPrime ? 0.35 : 0;

    const pts: Vec3[] = [];
    for (let s = 0; s <= merSteps; s++) {
      const latDeg = -84 + (168 * s) / merSteps;
      pts.push(sphericalPoint(latDeg, lonDeg, graticuleRadius));
    }
    batch.pushPolyline(pts, col, width, glow, false);
  }

  // Latitude parallels every 15 deg (-75..+75)
  const parSegs = 64;
  for (let latDeg = -75; latDeg <= 75; latDeg += 15) {
    const isEquator = latDeg === 0;
    const isMajor = latDeg % 30 === 0;
    const col = isEquator
      ? PALETTE.earthGlobeEquator
      : isMajor
        ? PALETTE.earthGlobeMeridian
        : withAlpha(PALETTE.earthGlobeMeridian, 0.46);
    const latRad = latDeg * DEG_TO_RAD;
    batch.pushCircle(
      [0, 0, Math.sin(latRad) * graticuleRadius],
      [1, 0, 0],
      [0, 1, 0],
      Math.cos(latRad) * graticuleRadius,
      parSegs,
      col,
      isEquator ? 1.55 : isMajor ? 1.1 : 0.85,
      isEquator ? 0.42 : 0
    );
  }

  // Stylized schematic continental silhouettes for instant planetary recognition
  const continents: readonly (readonly (readonly [number, number])[])[] = [
    // North America (with Florida / Cape Canaveral peninsula!)
    [
      [62, -162],
      [70, -140],
      [60, -95],
      [52, -56],
      [42, -70],
      [28.5, -80.6],
      [25, -81],
      [30, -88],
      [20, -97],
      [14, -88],
      [23, -106],
      [33, -118],
      [49, -126],
    ],
    // South America
    [
      [11, -75],
      [6, -53],
      [-6, -35],
      [-23, -43],
      [-53, -68],
      [-40, -74],
      [-15, -76],
      [2, -80],
    ],
    // Africa
    [
      [35, -6],
      [32, 32],
      [12, 44],
      [11, 51],
      [-10, 40],
      [-34, 20],
      [-18, 12],
      [5, 8],
      [14, -17],
    ],
    // Europe + Eurasia schematic
    [
      [36, -9],
      [44, 0],
      [54, 8],
      [70, 28],
      [70, 100],
      [64, 170],
      [42, 138],
      [22, 114],
      [10, 105],
      [22, 88],
      [8, 77],
      [25, 62],
      [30, 36],
      [40, 26],
      [41, 14],
    ],
    // Australia
    [
      [-12, 130],
      [-18, 146],
      [-36, 150],
      [-35, 117],
      [-22, 114],
    ],
  ];
  for (const poly of continents) {
    pushSphericalCoastPolyline(batch, poly, PALETTE.earthGlobeCoast, 1.25, 0.22, true);
  }

  // Cape Canaveral LC-39A launch beacon ring (28.6 deg N, 80.6 deg W)
  pushSphereRing(batch, 28.608, -80.604, 1.8, 12, PALETTE.earthParkingOrbit, 1.3, 0.55);

  // Subtle atmospheric halo great circles (r = 1.018)
  batch.pushCircle([0, 0, 0], [1, 0, 0], [0, 1, 0], 1.018, 56, PALETTE.earthGlobeLimb, 1.15, 0.45);
  batch.pushCircle(
    [0, 0, 0],
    [1, 0, 0],
    [0, 0, 1],
    1.018,
    56,
    withAlpha(PALETTE.earthGlobeLimb, 0.5),
    1.0,
    0.3
  );
  batch.pushCircle(
    [0, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
    1.018,
    56,
    withAlpha(PALETTE.earthGlobeLimb, 0.5),
    1.0,
    0.3
  );

  return {
    wireframe: batch,
    occluder: buildCelestialSphereOccluder(32, 56, 0.997),
  };
}

/**
 * Build the unit-sphere Chimera wireframe + solid occluder for the **Moon**:
 * - Silver/amber selenographic graticule (`20 deg` meridians, `15 deg` parallels)
 * - Highlighted selenographic Equator & Prime Meridian
 * - Named lunar mare & crater landmark rings (Mare Tranquillitatis, Apollo 11
 *   Tranquility Base beacon, Tycho, Copernicus, Mare Crisium, Mare Serenitatis,
 *   Mare Imbrium, Oceanus Procellarum)
 * - Soft lunar horizon rim
 */
export function buildMoonGlobeGeometry(): CelestialBodyGeometry {
  const batch = new LineSegmentBatch(2048);

  // Selenographic meridians every 20 deg (18 total) at r = 1.0005 above 0.997 occluder
  const graticuleRadius = 1.0005;
  const merSteps = 36;
  for (let m = 0; m < 18; m++) {
    const lonDeg = m * 20;
    const isPrime = m === 0 || m === 9;
    const isMajor = m % 3 === 0;
    const col = isPrime
      ? PALETTE.moonGlobeEquator
      : isMajor
        ? PALETTE.moonGlobeMeridian
        : withAlpha(PALETTE.moonGlobeMeridian, 0.42);
    const pts: Vec3[] = [];
    for (let s = 0; s <= merSteps; s++) {
      const latDeg = -84 + (168 * s) / merSteps;
      pts.push(sphericalPoint(latDeg, lonDeg, graticuleRadius));
    }
    batch.pushPolyline(pts, col, isPrime ? 1.35 : isMajor ? 1.05 : 0.8, isPrime ? 0.28 : 0, false);
  }

  // Selenographic parallels every 15 deg (-75..+75)
  const parSegs = 56;
  for (let latDeg = -75; latDeg <= 75; latDeg += 15) {
    const isEquator = latDeg === 0;
    const isMajor = latDeg % 30 === 0;
    const col = isEquator
      ? PALETTE.moonGlobeEquator
      : isMajor
        ? PALETTE.moonGlobeMeridian
        : withAlpha(PALETTE.moonGlobeMeridian, 0.44);
    const latRad = latDeg * DEG_TO_RAD;
    batch.pushCircle(
      [0, 0, Math.sin(latRad) * graticuleRadius],
      [1, 0, 0],
      [0, 1, 0],
      Math.cos(latRad) * graticuleRadius,
      parSegs,
      col,
      isEquator ? 1.45 : isMajor ? 1.05 : 0.8,
      isEquator ? 0.34 : 0
    );
  }

  // Landmark lunar maria & iconic impact craters (selenographic lat/lon, near side around lon = 0)
  const lunarLandmarks: readonly {
    readonly latDeg: number;
    readonly lonDeg: number;
    readonly radiusDeg: number;
    readonly segs: number;
    readonly glow: number;
  }[] = [
    { latDeg: 8.5, lonDeg: 31.4, radiusDeg: 12.5, segs: 24, glow: 0.48 }, // Mare Tranquillitatis
    { latDeg: -43.3, lonDeg: -11.2, radiusDeg: 4.8, segs: 16, glow: 0.55 }, // Tycho
    { latDeg: 9.6, lonDeg: -20.1, radiusDeg: 4.4, segs: 16, glow: 0.42 }, // Copernicus
    { latDeg: 17.0, lonDeg: 59.1, radiusDeg: 8.2, segs: 20, glow: 0.35 }, // Mare Crisium
    { latDeg: 28.0, lonDeg: 17.5, radiusDeg: 10.5, segs: 22, glow: 0.32 }, // Mare Serenitatis
    { latDeg: 32.8, lonDeg: -15.6, radiusDeg: 16.0, segs: 26, glow: 0.32 }, // Mare Imbrium
    { latDeg: 18.4, lonDeg: -57.4, radiusDeg: 18.5, segs: 26, glow: 0.28 }, // Oceanus Procellarum
    { latDeg: -15.0, lonDeg: 33.5, radiusDeg: 7.5, segs: 18, glow: 0.28 }, // Mare Nectaris
    { latDeg: -25.0, lonDeg: -135.0, radiusDeg: 14.0, segs: 22, glow: 0.25 }, // Far-side South Pole-Aitken
  ];
  for (const lm of lunarLandmarks) {
    pushSphereRing(
      batch,
      lm.latDeg,
      lm.lonDeg,
      lm.radiusDeg,
      lm.segs,
      PALETTE.moonGlobeCrater,
      1.35,
      lm.glow
    );
  }

  // Apollo 11 Tranquility Base landing-site emerald marker (+0.674 N, +23.473 E)
  pushSphereRing(batch, 0.674, 23.473, 2.2, 14, PALETTE.targetActual, 1.55, 0.72);
  pushSphereRing(batch, 0.674, 23.473, 0.75, 10, PALETTE.targetActual, 1.3, 0.85);

  // Soft lunar rim circles (r = 1.008)
  batch.pushCircle([0, 0, 0], [1, 0, 0], [0, 1, 0], 1.008, 48, PALETTE.moonGlobeLimb, 1.05, 0.28);

  return {
    wireframe: batch,
    occluder: buildCelestialSphereOccluder(32, 56, 0.997),
  };
}

/**
 * Compute an angular-size-preserving proxy center & radius for a celestial body
 * in camera-relative coordinates so that Earth & Moon ALWAYS render crisply with
 * **physically accurate apparent angular size** (optionally bounded by
 * `[minAngularRadiusRad, maxAngularRadiusRad]`), **crisp 24-bit Float32 depth
 * separation** between front hemisphere, `0.996` solid occluder, and back
 * hemisphere, and ZERO far-plane clipping across `6 m -> 2,500,000 km` camera zoom!
 *
 * - Caps `dProxy` to a `nearPlaneM`-safe depth ceiling (`nearPlaneM * 800`) unless
 *   `minSurfaceClearanceM` requires a larger center distance (for nearby planets
 *   or wide cislunar zooms where `dTrue` stays completely unscaled!).
 * - When `maxAngularRadiusRad` / `minAngularRadiusRad` are omitted, preserves
 *   `arcsin(rProxy / dProxy) === arcsin(trueRadiusM / dTrue)` identically.
 * - When `maxAngularRadiusRad` is provided, clamps `effectiveAlpha <= sin(maxAngularRadiusRad)`
 *   so Earth & Moon remain crisp, contained globes even from 185 km LEO or 110 km LLO.
 * - When `minAngularRadiusRad` is provided, clamps `effectiveAlpha >= sin(minAngularRadiusRad)`
 *   so both bodies stay legible in wide 2-body Earth-Moon overview views.
 *
 * Writes directly into `outCenter` (zero per-frame heap allocations) and returns `proxyRadiusM`.
 */
export function computeAngularPreservingBodyProxy(
  bodyCamRelM: Vec3,
  trueRadiusM: number,
  farPlaneM: number,
  outCenter: Vec3Mut,
  nearPlaneM = 0.36,
  minSurfaceClearanceM = 120,
  maxAngularRadiusRad?: number,
  minAngularRadiusRad?: number
): number {
  const dx = bodyCamRelM[0];
  const dy = bodyCamRelM[1];
  const dz = bodyCamRelM[2];
  const dTrue = Math.hypot(dx, dy, dz);

  const hasMax =
    maxAngularRadiusRad !== undefined &&
    Number.isFinite(maxAngularRadiusRad) &&
    maxAngularRadiusRad > 0;
  const hasMin =
    minAngularRadiusRad !== undefined &&
    Number.isFinite(minAngularRadiusRad) &&
    minAngularRadiusRad > 0;

  if (!Number.isFinite(dTrue) || dTrue <= 1e-3 || (!hasMax && dTrue <= trueRadiusM * 1.001)) {
    outCenter[0] = dx;
    outCenter[1] = dy;
    outCenter[2] = dz;
    return trueRadiusM;
  }

  const rawAlpha = Math.min(0.9995, trueRadiusM / dTrue);
  let effectiveAlpha = rawAlpha;
  if (hasMax) {
    const maxSin = Math.sin(clamp(maxAngularRadiusRad, 1e-4, Math.PI * 0.49));
    effectiveAlpha = Math.min(effectiveAlpha, maxSin);
  }
  if (hasMin) {
    const minSin = Math.sin(clamp(minAngularRadiusRad, 1e-4, Math.PI * 0.49));
    effectiveAlpha = Math.max(effectiveAlpha, minSin);
  }
  const angularClamped = effectiveAlpha !== rawAlpha;

  if (effectiveAlpha > rawAlpha + 1e-9) {
    // Body is visually inflated by `minAngularRadiusRad` (schematic 2-body Earth-Moon overview):
    // push the proxy center behind the true orbital plane along the exact same camera-to-body ray
    // so the inflated front hemisphere clears the entire visual disk around the true body center,
    // preserving exact screen-space center & angular radius without depth-culling spacecraft,
    // tactical beacons, or near-planet trajectory arcs!
    const inflatedAtTrue = dTrue * effectiveAlpha;
    const requiredFrontM = dTrue + Math.max(trueRadiusM * 2.0, inflatedAtTrue * 1.15);
    const pushedCenterM = Math.min(
      farPlaneM * 0.72,
      requiredFrontM / Math.max(1e-4, 1 - effectiveAlpha)
    );
    const dProxy = Math.max(dTrue, pushedCenterM);
    const ratio = dProxy / dTrue;
    outCenter[0] = dx * ratio;
    outCenter[1] = dy * ratio;
    outCenter[2] = dz * ratio;
    return dProxy * effectiveAlpha;
  }

  const nearSafeMaxM = Math.max(nearPlaneM, 0.05) * 800;
  const clearanceCenterM = Math.max(0, minSurfaceClearanceM) / Math.max(1e-4, 1 - effectiveAlpha);
  const maxProxyM = Math.min(farPlaneM * 0.72, Math.max(nearSafeMaxM, clearanceCenterM));
  const triggerM = maxProxyM * 0.72;

  if (dTrue <= triggerM) {
    outCenter[0] = dx;
    outCenter[1] = dy;
    outCenter[2] = dz;
    return angularClamped ? dTrue * effectiveAlpha : trueRadiusM;
  }

  const excess = dTrue - triggerM;
  let dProxy = triggerM + (maxProxyM - triggerM) * (excess / (excess + triggerM * 2.5));
  const minClearCenterM = Math.min(dTrue, Math.min(farPlaneM * 0.72, clearanceCenterM));
  if (dProxy < minClearCenterM) {
    dProxy = minClearCenterM;
  }
  const ratio = dProxy / dTrue;

  outCenter[0] = dx * ratio;
  outCenter[1] = dy * ratio;
  outCenter[2] = dz * ratio;
  return angularClamped ? dProxy * effectiveAlpha : trueRadiusM * ratio;
}

/**
 * Push a view-aligned glowing atmospheric/horizon silhouette rim circle around
 * a celestial body at camera-relative `centerCamRelM` of radius `radiusM`.
 */
export function pushCelestialLimbRing(
  batch: LineSegmentBatch,
  centerCamRelM: Vec3,
  radiusM: number,
  color: Rgba,
  widthPx = 1.65,
  glowWeight = 0.72,
  segments = 56
): void {
  const d = Math.hypot(centerCamRelM[0], centerCamRelM[1], centerCamRelM[2]);
  if (!Number.isFinite(d) || d <= radiusM * 1.002) {
    return;
  }
  // Exact tangent horizon circle as seen from camera eye at [0, 0, 0]
  const invD = 1 / d;
  const toCamX = -centerCamRelM[0] * invD;
  const toCamY = -centerCamRelM[1] * invD;
  const toCamZ = -centerCamRelM[2] * invD;
  const rOverD = radiusM * invD;
  const horizonOffset = radiusM * rOverD;
  const horizonRadius = radiusM * Math.sqrt(Math.max(1e-6, 1 - rOverD * rOverD)) * 1.004;

  const normal: Vec3 = [toCamX, toCamY, toCamZ];
  const ref: Vec3 = Math.abs(toCamZ) < 0.9 ? [0, 0, 1] : [1, 0, 0];
  const u = vec3Normalize(vec3Cross(normal, ref));
  const v = vec3Cross(normal, u);

  const ringCenter: Vec3 = [
    centerCamRelM[0] + toCamX * horizonOffset,
    centerCamRelM[1] + toCamY * horizonOffset,
    centerCamRelM[2] + toCamZ * horizonOffset,
  ];
  batch.pushCircle(ringCenter, u, v, horizonRadius, segments, color, widthPx, glowWeight);
}
