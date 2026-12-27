/**
 * Pure zoom-aware perspective map scale bar math for Perilune.
 *
 * Computes exact ground-plane meters-per-pixel at the active camera focus plane
 * and selects crisp "1–2–5" round metric intervals landing cleanly in ~64–148 px.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import type { CameraMode } from "../contracts";
import { safeFinite } from "./format";

/** Crisp "1–2–5" round metric scale steps from 0.5 m close-up to 200 km orbital view (m). */
export const SCALE_STEPS_M: readonly number[] = [
  0.5, 1, 2, 5, 10, 20, 50, 100, 200, 500, 1_000, 2_000, 5_000, 10_000, 20_000, 50_000, 100_000,
  200_000,
];

const MIN_BAR_PX = 64;
const MAX_BAR_PX = 148;
const TARGET_BAR_PX = Math.sqrt(MIN_BAR_PX * MAX_BAR_PX); // ~97.3 px geometric midpoint
const CLAMP_MIN_PX = 32;
const CLAMP_MAX_PX = 200;

/** Computed map scale bar dimensions and labels at the active camera focus plane. */
export interface ScaleBarMetrics {
  /** Selected 1–2–5 metric step length (m). */
  stepMeters: number;
  /** Rendered horizontal scale bar width in CSS pixels (px). */
  widthPx: number;
  /** Ground-plane scale at camera focus distance (m / CSS px). */
  metersPerPixel: number;
  /** Formatted full-bar step label (e.g., `"0.5 m"`, `"10 m"`, `"500 m"`, `"5 km"`). */
  label: string;
  /** Formatted half-bar midpoint label (e.g., `"0.25 m"`, `"5 m"`, `"250 m"`, `"2.5 km"`). */
  halfLabel: string;
}

/** Format a round metric step distance into crisp SI label (`"0.5 m"`, `"10 m"`, `"5 km"`). */
export function formatScaleStep(meters: number): string {
  const m = Math.max(0, safeFinite(meters, 0));
  if (m >= 1_000) {
    const km = m / 1_000;
    const text = Number.isInteger(km) ? String(km) : String(Number(km.toFixed(2)));
    return `${text} km`;
  }
  const text = Number.isInteger(m) ? String(m) : String(Number(m.toFixed(2)));
  return `${text} m`;
}

/** Format camera focus distance for the scale bar caption (`"18.5 m"`, `"380 m"`, `"12.4 km"`). */
export function formatCameraDistance(distanceM: number): string {
  const d = Math.max(0, safeFinite(distanceM, 0));
  if (d >= 100_000) {
    return `${Math.round(d / 1_000)} km`;
  }
  if (d >= 10_000) {
    return `${(d / 1_000).toFixed(1)} km`;
  }
  if (d >= 1_000) {
    return `${(d / 1_000).toFixed(2)} km`;
  }
  if (d >= 100) {
    return `${Math.round(d)} m`;
  }
  return `${d.toFixed(1)} m`;
}

/** Format short camera mode caption for the scale bar footer. */
export function formatCameraModeCaption(mode: CameraMode): string {
  switch (mode) {
    case "CHASE_ORBIT":
      return "CHASE";
    case "COCKPIT_LPD":
      return "LPD";
    case "SURFACE_TRACK":
      return "SURF";
    case "RADAR_BEAM":
      return "RADAR";
    case "FREE_ORBIT":
      return "ORBIT";
  }
}

/**
 * Compute live ground-plane scale bar step and pixel width from active perspective
 * camera distance `distanceM` (m), vertical field of view `fovDeg` (deg), and
 * viewport container CSS height `viewportHeightPx` (px).
 */
export function computeScaleBar(
  distanceM: number,
  fovDeg: number,
  viewportHeightPx: number
): ScaleBarMetrics {
  const safeDistM = Math.max(0.01, safeFinite(distanceM, 18.5));
  const safeFovDeg = Math.min(160, Math.max(1, safeFinite(fovDeg, 46)));
  const safeHeightPx = Math.max(1, safeFinite(viewportHeightPx, 900));

  const metersPerPixel =
    (2 * safeDistM * Math.tan((safeFovDeg * Math.PI) / 360)) / Math.max(safeHeightPx, 1);

  let bestInRangeStep: number | null = null;
  let bestInRangeErr = Infinity;
  let bestFallbackStep = SCALE_STEPS_M[0] ?? 1;
  let bestFallbackErr = Infinity;

  for (const step of SCALE_STEPS_M) {
    const px = step / metersPerPixel;
    const logErr = Math.abs(Math.log(Math.max(px, 1e-6) / TARGET_BAR_PX));
    if (px >= MIN_BAR_PX && px <= MAX_BAR_PX && logErr < bestInRangeErr) {
      bestInRangeErr = logErr;
      bestInRangeStep = step;
    }
    if (logErr < bestFallbackErr) {
      bestFallbackErr = logErr;
      bestFallbackStep = step;
    }
  }

  const stepMeters = bestInRangeStep ?? bestFallbackStep;
  const rawWidthPx = stepMeters / metersPerPixel;
  const widthPx = Math.max(CLAMP_MIN_PX, Math.min(CLAMP_MAX_PX, rawWidthPx));

  return {
    stepMeters,
    widthPx,
    metersPerPixel,
    label: formatScaleStep(stepMeters),
    halfLabel: formatScaleStep(stepMeters * 0.5),
  };
}
