/**
 * Canonical Tranquility Base selenographic surface elevation math shared
 * between 6-DOF physics (`src/physics/terrain.ts`) and the WebGL2 wireframe
 * renderer (`src/renderer/geometry/terrainGeometry.ts`).
 *
 * Sharing this exact pure function guarantees sub-millimeter agreement between
 * physical footpad contact height and rendered terrain occluder / contours.
 */

import { MOON_RADIUS } from "./math";
import type { CraterDef } from "./physics";

function clamp01(v: number): number {
  return v < 0 ? 0 : v > 1 ? 1 : v;
}

/** Exact spherical lunar curvature vertical drop (m, `<= 0`) relative to Tranquility Base ENU tangent plane. */
export function evaluateLunarCurvatureDropM(eastM: number, northM: number): number {
  const rSq = eastM * eastM + northM * northM;
  const maxR = MOON_RADIUS * 0.985;
  const clampedRSq = Math.min(rSq, maxR * maxR);
  return Math.sqrt(MOON_RADIUS * MOON_RADIUS - clampedRSq) - MOON_RADIUS;
}

/** Smooth C1 crater bowl + raised ejecta rim profile (m). */
export function evaluateCanonicalCraterReliefM(
  eastM: number,
  northM: number,
  crater: CraterDef
): number {
  const dx = eastM - crater.centerEnuM[0];
  const dy = northM - crater.centerEnuM[1];
  const distSq = dx * dx + dy * dy;
  const maxInfluence = crater.radiusM * 2.5;
  if (distSq >= maxInfluence * maxInfluence) {
    return 0;
  }

  const u = Math.sqrt(distSq) / Math.max(crater.radiusM, 1);
  let h = 0;

  // Smooth C1 bowl depression inside rim (u <= 1): -depth at u=0, 0 with zero slope at u=1
  if (u < 1) {
    const t = 1 - u * u;
    h -= crater.depthM * t * t;
  }

  // Smooth raised ejecta rim peaking near u = 1.02, tapering cleanly to 0 at u = 2.5
  const rimDelta = (u - 1.02) / 0.34;
  const fade = u > 1.8 ? clamp01((2.5 - u) / 0.7) : 1;
  const smoothFade = fade * fade * (3 - 2 * fade);
  h += crater.rimHeightM * Math.exp(-rimDelta * rimDelta) * smoothFade;

  return h;
}

const RAW_ORIGIN_UNDULATION =
  2.4 * Math.sin(0.5) * Math.cos(-0.3) +
  1.6 +
  0.75 * Math.sin(1.2) +
  0.45 * Math.cos(-0.7) +
  0.16 * Math.sin(0.3) * Math.sin(-0.8) +
  0.09;

/**
 * Multi-octave deterministic Mare Tranquillitatis undulation + Maskelyne approach ridges (m).
 * Gently flattened within ~22 m of actual Statio Tranquillitatis `(0, 0)` and centered to 0 m at `(0, 0)`.
 */
export function evaluateCanonicalMareUndulationM(eastM: number, northM: number): number {
  const ridgeMaskelyne =
    eastM > 1000
      ? 14.0 *
        Math.exp(-Math.pow((eastM - 4800) / 1400, 2)) *
        (0.65 + 0.35 * Math.cos(northM * 0.0011 + 0.4))
      : 0;

  const longWave =
    2.4 * Math.sin(eastM * 0.0021 + 0.5) * Math.cos(northM * 0.0019 - 0.3) +
    1.6 * Math.cos((eastM * 0.6 + northM * 0.8) * 0.0033);
  const midWave =
    0.75 * Math.sin(eastM * 0.014 - northM * 0.011 + 1.2) +
    0.45 * Math.cos(eastM * 0.023 + northM * 0.019 - 0.7);
  const microWave =
    0.16 * Math.sin(eastM * 0.085 + 0.3) * Math.sin(northM * 0.092 - 0.8) +
    0.09 * Math.cos((eastM - northM) * 0.13);

  const r0Sq = eastM * eastM + northM * northM;
  const padFactor = 1 - 0.72 * Math.exp(-r0Sq / (22 * 22));
  const centered = longWave + midWave + microWave - RAW_ORIGIN_UNDULATION;
  return centered * padFactor + ridgeMaskelyne;
}

/**
 * Canonical Tranquility Base terrain relief (m above curved lunar datum, excluding
 * discrete meter-scale boulders) shared identically by physics and WebGL2 renderer.
 */
export function evaluateCanonicalTranquilityReliefM(
  eastM: number,
  northM: number,
  craters: readonly CraterDef[]
): number {
  let h = evaluateCanonicalMareUndulationM(eastM, northM);
  for (let i = 0; i < craters.length; i++) {
    h += evaluateCanonicalCraterReliefM(eastM, northM, craters[i]);
  }
  return h < -120 ? -120 : h > 120 ? 120 : h;
}
