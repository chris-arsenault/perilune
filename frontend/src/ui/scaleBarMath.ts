/**
 * Pure zoom-aware perspective map scale bar math for Perilune.
 *
 * Computes exact ground-plane meters-per-pixel at the active camera focus plane
 * and selects crisp "1–2–5" round metric intervals landing cleanly in ~64–148 px.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import type { CameraMode, MissionStageId, ReferenceFrameDescriptor } from "../contracts";
import { safeFinite } from "./format";
import { getStageUiMeta } from "./stageRegistry";

/** Crisp "1–2–5" round metric scale steps from 0.5 m close-up to 100,000 km cislunar view (m). */
export const SCALE_STEPS_M: readonly number[] = [
  0.5, 1, 2, 5, 10, 20, 50, 100, 200, 500, 1_000, 2_000, 5_000, 10_000, 20_000, 50_000, 100_000,
  200_000, 500_000, 1_000_000, 2_000_000, 5_000_000, 10_000_000, 20_000_000, 50_000_000,
  100_000_000,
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

/** Format a round metric step distance into crisp SI label (`"0.5 m"`, `"10 m"`, `"5 km"`, `"50 Mm"`). */
export function formatScaleStep(meters: number): string {
  const m = Math.max(0, safeFinite(meters, 0));
  if (m >= 10_000_000) {
    const mm = m / 1_000_000;
    const text = Number.isInteger(mm) ? String(mm) : String(Number(mm.toFixed(1)));
    return `${text} Mm`;
  }
  if (m >= 1_000) {
    const km = m / 1_000;
    const text = Number.isInteger(km) ? String(km) : String(Number(km.toFixed(2)));
    return `${text} km`;
  }
  const text = Number.isInteger(m) ? String(m) : String(Number(m.toFixed(2)));
  return `${text} m`;
}

/** Format camera focus distance for the scale bar caption (`"18.5 m"`, `"380 m"`, `"12.4 km"`, `"384 Mm"`). */
export function formatCameraDistance(distanceM: number): string {
  const d = Math.max(0, safeFinite(distanceM, 0));
  if (d >= 10_000_000) {
    const mm = d / 1_000_000;
    return `${mm >= 100 ? Math.round(mm) : mm.toFixed(1)} Mm`;
  }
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
export function formatCameraModeCaption(
  mode: CameraMode,
  stageId: MissionStageId = "POWERED_DESCENT"
): string {
  const cam = getStageUiMeta(stageId).cameras.find((c) => c.mode === mode);
  if (cam) {
    return cam.label === "SURFACE" ? "SURF" : cam.label;
  }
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
 * Human-readable reference plane label explaining *where* in 3D space the scale
 * bar's metric span is measured (`AT LM`, `LUNAR SURF`, `AT SATURN V`, `EARTH SURF`, or `AT FOCUS`).
 */
export function formatScaleReferencePlane(
  mode: CameraMode,
  altitudeM?: number | null,
  stageId: MissionStageId = "POWERED_DESCENT",
  frame?: ReferenceFrameDescriptor
): string {
  const meta = getStageUiMeta(stageId);
  const alt = altitudeM !== undefined && altitudeM !== null ? safeFinite(altitudeM, 0) : null;
  const isBodyInertial = (frame ?? meta.descriptor.frame).kind === "BODY_INERTIAL";
  if (mode === "COCKPIT_LPD") {
    return isBodyInertial ? "AT FOCUS" : meta.surfaceLabel;
  }
  if (!isBodyInertial && alt !== null && alt <= 30) {
    return meta.surfaceLabel;
  }
  if (mode === "FREE_ORBIT") {
    return "AT FOCUS";
  }
  return `AT ${meta.vehicleShortName}`;
}

/**
 * Project the exact same rendered bracket width down onto the lunar terrain directly
 * beneath the focus target (when Eagle is airborne above the Moon), returning the
 * equivalent lunar-surface span in meters — or `null` when already at surface plane.
 */
export function computeProjectedSurfaceSpanM(
  cameraPosEnuM: readonly [number, number, number],
  targetEnuM: readonly [number, number, number],
  focusDistanceM: number,
  stepMeters: number,
  altitudeM?: number | null
): number | null {
  if (altitudeM === undefined || altitudeM === null || !Number.isFinite(altitudeM)) {
    return null;
  }
  const safeAlt = Math.max(0, altitudeM);
  if (safeAlt <= 30) {
    return null;
  }
  const safeFocus = Math.max(0.01, safeFinite(focusDistanceM, 1));
  const groundZ = safeFinite(targetEnuM[2], 0) - safeAlt;
  const dx = safeFinite(cameraPosEnuM[0], 0) - safeFinite(targetEnuM[0], 0);
  const dy = safeFinite(cameraPosEnuM[1], 0) - safeFinite(targetEnuM[1], 0);
  const dz = safeFinite(cameraPosEnuM[2], 0) - groundZ;
  const camToGroundM = Math.hypot(dx, dy, dz);
  if (!Number.isFinite(camToGroundM) || camToGroundM <= safeFocus * 1.15) {
    return null;
  }
  return stepMeters * (camToGroundM / safeFocus);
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
