import { describe, expect, it } from "vitest";
import {
  DEG_TO_RAD,
  MOON_RADIUS,
  RAD_TO_DEG,
  TRANQUILITY_CRATERS,
  TRANQUILITY_TERRAIN_META,
  evaluateCanonicalTranquilityReliefM,
  evaluateLunarCurvatureDropM,
  evaluatePlanetaryReliefM,
  type Vec3,
} from "../contracts";
import { getLocalUpUnitEnu } from "./gravity";
import { createPresetInitialState } from "./lmPhysics";
import {
  getAltitudeAboveTerrain,
  getSurfaceEnuZ,
  getTerrainMeta,
  raycastTerrain,
  sampleTerrainElevation,
  sampleTerrainNormal,
} from "./terrain";
import { vecNorm, vecScale } from "./vecMath";

describe("terrain — Tranquility Base elevation, West Crater, curvature & raycast", () => {
  it("models West Crater ~27 m deep with raised rim and Little West Crater near Tranquility Base", () => {
    const meta = getTerrainMeta();
    const westCrater = meta.craters.find((c) => c.id === "west-crater");
    const littleWest = meta.craters.find((c) => c.id === "little-west-crater");

    expect(westCrater).toBeDefined();
    expect(littleWest).toBeDefined();

    // West Crater floor is ~25-30 m below datum
    const hFloor = sampleTerrainElevation(390, -15, false);
    expect(hFloor).toBeLessThan(-20);
    expect(hFloor).toBeGreaterThan(-34);

    // West Crater rim crest is elevated above surrounding mare
    const hRim = sampleTerrainElevation(390 - 95, -15, false);
    expect(hRim).toBeGreaterThan(hFloor + 24);

    // Little West Crater bowl near [58, -12] is depressed
    const hLittle = sampleTerrainElevation(58, -12, false);
    expect(hLittle).toBeLessThan(-2.5);
  });

  it("keeps actual Tranquility Base (0, 0) gently sloped and free of landing-pad boulders", () => {
    const hNoBoulders = sampleTerrainElevation(0, 0, false);
    const hWithBoulders = sampleTerrainElevation(0, 0, true);
    expect(Math.abs(hNoBoulders)).toBeLessThan(1.5);
    expect(hWithBoulders).toBeCloseTo(hNoBoulders, 10);

    const n = sampleTerrainNormal(0, 0, true);
    expect(vecNorm(n)).toBeCloseTo(1, 10);
    const slopeDeg = Math.acos(n[2]) * RAD_TO_DEG;
    expect(slopeDeg).toBeLessThan(3);

    // Verify boulder field actually adds relief on West Crater's western boulder apron
    let maxBoulderDiff = 0;
    for (let x = 220; x <= 330; x += 2) {
      for (let y = -70; y <= 40; y += 2) {
        const diff = sampleTerrainElevation(x, y, true) - sampleTerrainElevation(x, y, false);
        if (diff > maxBoulderDiff) maxBoulderDiff = diff;
      }
    }
    expect(maxBoulderDiff).toBeGreaterThan(0.8);
  });

  it("applies exact spherical lunar curvature across the 480 km PDI corridor", () => {
    const zSurfaceFar = getSurfaceEnuZ(480_000, 0, false);
    // Expected curvature drop: sqrt(R^2 - 480000^2) - R ~= -67,620 m
    expect(zSurfaceFar).toBeLessThan(-65_000);
    expect(zSurfaceFar).toBeGreaterThan(-70_000);

    // Relief is stacked along +Z but altitude is radial. 16 degrees around the Moon the two
    // differ by the relief times the local slope: a few meters.
    const altAtSurface = getAltitudeAboveTerrain([480_000, 0, zSurfaceFar], false);
    expect(Math.abs(altAtSurface)).toBeLessThan(10);

    // Point 1,000 m above Tranquility Base has altitude ~1,000 m
    const z0 = getSurfaceEnuZ(0, 0, false);
    expect(getAltitudeAboveTerrain([0, 0, z0 + 1_000], false)).toBeCloseTo(1_000, 4);
  });

  it("raycasts terrain accurately over Tranquility Base, West Crater, and rejects skyward rays", () => {
    // Vertical ray straight down from 500 m above Tranquility Base
    const z0 = getSurfaceEnuZ(0, 0, false);
    const hit0 = raycastTerrain([0, 0, z0 + 500], [0, 0, -1], 5_000, false);
    expect(hit0).not.toBeNull();
    expect(hit0!.slantRangeM).toBeCloseTo(500, 2);
    expect(hit0!.hitPointEnu[2]).toBeCloseTo(z0, 2);

    // Vertical ray straight down into West Crater bowl
    const zWest = getSurfaceEnuZ(390, -15, false);
    const hitWest = raycastTerrain([390, -15, 200], [0, 0, -1], 5_000, false);
    expect(hitWest).not.toBeNull();
    expect(hitWest!.slantRangeM).toBeCloseTo(200 - zWest, 2);
    expect(hitWest!.hitPointEnu[2]).toBeCloseTo(zWest, 2);

    // Ray pointing upward into deep space returns null
    const missSky = raycastTerrain([0, 0, 500], [0, 0, 1], 15_000, false);
    expect(missSky).toBeNull();

    // Ray truncated below maxRange returns null
    const missShort = raycastTerrain([0, 0, z0 + 500], [0, 0, -1], 200, false);
    expect(missShort).toBeNull();

    // High-altitude ray from 12 km down to curved lunar surface
    const hitHigh = raycastTerrain([0, 0, z0 + 12_000], [0, 0, -1], 15_000, false);
    expect(hitHigh).not.toBeNull();
    expect(hitHigh!.slantRangeM).toBeCloseTo(12_000, 1);

    // Curved surface normal far uprange tilts toward +X as expected on a sphere
    // (allowing small ~1 deg local mare undulation slope on top of ~6.6 deg sphere curvature)
    const nFar = sampleTerrainNormal(200_000, 0, false);
    expect(Math.abs(nFar[0] - 200_000 / MOON_RADIUS)).toBeLessThan(0.025);
  });

  it("raycasts accurately at 480 km uprange (PDI_FULL) and at ~70 deg grazing incidence", () => {
    // 1. Raycast radially nadir from PDI_FULL (480 km uprange, 15,240 m above curved terrain)
    const pdiInit = createPresetInitialState("PDI_FULL");
    const nadirDir = vecScale(getLocalUpUnitEnu(pdiInit.positionEnuM), -1);
    const hitPdi = raycastTerrain(pdiInit.positionEnuM, nadirDir, 20_000, false);
    expect(hitPdi).not.toBeNull();
    expect(hitPdi!.slantRangeM).toBeCloseTo(15_240, 0);
    expect(hitPdi!.incidenceAngleRad * RAD_TO_DEG).toBeLessThan(5);

    // 2. Grazing angle (~70 deg from local vertical) from 500 m above Tranquility Base
    const z0 = getSurfaceEnuZ(0, 0, false);
    const grazeAngleRad = 70 * DEG_TO_RAD;
    const grazeDir: readonly [number, number, number] = [
      Math.sin(grazeAngleRad),
      0,
      -Math.cos(grazeAngleRad),
    ];
    const hitGraze = raycastTerrain([0, 0, z0 + 500], grazeDir, 5_000, false);
    expect(hitGraze).not.toBeNull();
    // Flat-ground approximation 500 / cos(70 deg) ~= 1,461.9 m (within local mare undulation)
    expect(hitGraze!.slantRangeM).toBeGreaterThan(1_400);
    expect(hitGraze!.slantRangeM).toBeLessThan(1_530);
    expect(hitGraze!.incidenceAngleRad * RAD_TO_DEG).toBeGreaterThan(65);
    expect(hitGraze!.incidenceAngleRad * RAD_TO_DEG).toBeLessThan(75);
  });

  it("matches canonical contracts Tranquility Base relief and curvature to < 1e-6 m", () => {
    const testPoints: readonly (readonly [number, number])[] = [
      [-406.25, 21.08],
      [0, 0],
      [315, -10],
    ];
    for (const [x, y] of testPoints) {
      const canonicalRelief = evaluateCanonicalTranquilityReliefM(x, y, TRANQUILITY_CRATERS);
      const canonicalEnuZ = canonicalRelief + evaluateLunarCurvatureDropM(x, y);

      expect(Math.abs(sampleTerrainElevation(x, y, false) - canonicalRelief)).toBeLessThan(1e-6);
      expect(Math.abs(getSurfaceEnuZ(x, y, false) - canonicalEnuZ)).toBeLessThan(1e-6);
    }
  });

  it("uses the same regional relief as the renderer along the approach corridor", () => {
    let maxAbsM = 0;
    for (let east = 4_000; east <= 480_000; east += 1_700) {
      const relief = evaluatePlanetaryReliefM(east, 0, TRANQUILITY_TERRAIN_META);
      expect(sampleTerrainElevation(east, 0, false)).toBeCloseTo(relief, 9);
      maxAbsM = Math.max(maxAbsM, Math.abs(relief));

      const z = getSurfaceEnuZ(east, 0, false);
      const down = vecScale(getLocalUpUnitEnu([east, 0, z]), -1);
      const origin: Vec3 = [east - down[0] * 9_000, 0, z - down[2] * 9_000];
      const rangeM = raycastTerrain(origin, down, 15_000, false)?.slantRangeM ?? 0;
      expect(Math.abs(rangeM - 9_000)).toBeLessThan(10);
    }
    expect(maxAbsM).toBeGreaterThan(100);
  });
});
