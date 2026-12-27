/** Tranquility Base site definition shared by physics and the renderer. */

import { TRANQUILITY_LAT_DEG, TRANQUILITY_LON_DEG } from "./math";
import type { CraterDef, TerrainPatchMeta } from "./physics";
import { evaluateCanonicalTranquilityReliefM, evaluateLunarCurvatureDropM } from "./terrainMath";

/** Named historical craters around Statio Tranquillitatis & the Apollo 11 final approach. */
export const TRANQUILITY_CRATERS: readonly CraterDef[] = [
  {
    id: "west-crater",
    name: "West Crater",
    // ~190 m diameter, ~27 m deep, boulder-strewn rim ~390 m East of Tranquility Base
    centerEnuM: [390, -15],
    radiusM: 95,
    depthM: 27,
    rimHeightM: 4.5,
    boulderDensity: 0.95,
  },
  {
    id: "little-west-crater",
    name: "Little West Crater",
    // ~35 m diameter crater ~58 m East of Eagle that Armstrong walked to photograph
    centerEnuM: [58, -12],
    radiusM: 17.5,
    depthM: 4.8,
    rimHeightM: 0.9,
    boulderDensity: 0.55,
  },
  {
    id: "double-crater",
    name: "Double Crater",
    centerEnuM: [-95, -55],
    radiusM: 26,
    depthM: 5.5,
    rimHeightM: 1.0,
    boulderDensity: 0.35,
  },
  {
    id: "double-crater-south",
    name: "Double Crater South",
    centerEnuM: [-120, -82],
    radiusM: 19,
    depthM: 4.0,
    rimHeightM: 0.8,
    boulderDensity: 0.3,
  },
  {
    id: "north-approach-crater",
    name: "Cat Crater",
    centerEnuM: [240, 145],
    radiusM: 55,
    depthM: 12.0,
    rimHeightM: 2.2,
    boulderDensity: 0.45,
  },
  {
    id: "west-plain-crater",
    name: "Tranquility West Crater",
    centerEnuM: [-260, 120],
    radiusM: 45,
    depthM: 9.0,
    rimHeightM: 1.6,
    boulderDensity: 0.3,
  },
  {
    id: "se-approach-crater",
    name: "Mare Approach Crater",
    centerEnuM: [820, -180],
    radiusM: 125,
    depthM: 24.0,
    rimHeightM: 4.0,
    boulderDensity: 0.5,
  },
  {
    id: "maskelyne-w-crater",
    name: "Maskelyne W Approach",
    centerEnuM: [2400, 320],
    radiusM: 260,
    depthM: 42.0,
    rimHeightM: 7.5,
    boulderDensity: 0.4,
  },
];

function surfacePoint(eastM: number, northM: number): readonly [number, number, number] {
  return [
    eastM,
    northM,
    evaluateCanonicalTranquilityReliefM(eastM, northM, TRANQUILITY_CRATERS) +
      evaluateLunarCurvatureDropM(eastM, northM),
  ];
}

/** Patch bounds, craters and landing sites of the Tranquility Base terrain. */
export const TRANQUILITY_TERRAIN_META: TerrainPatchMeta = {
  originLatDeg: TRANQUILITY_LAT_DEG,
  originLonDeg: TRANQUILITY_LON_DEG,
  boundsMinEnuM: [-800, -600],
  boundsMaxEnuM: [3000, 600],
  craters: TRANQUILITY_CRATERS,
  nominalLandingSiteEnuM: surfacePoint(315, -10),
  actualTranquilityBaseEnuM: surfacePoint(0, 0),
};
