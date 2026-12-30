/**
 * Pure Keplerian Coelliptic Phasing & 26.6° TPI Intercept Math for Perilune's
 * Module 03 Interactive Mini-Lab.
 *
 * Models concentric retrograde lunar orbits around the Moon using Perilune's
 * exact lunar constants (`MOON_MU`, `MOON_RADIUS`, `LM_ASCENT_SPEC`) and
 * Clohessy-Wiltshire 130° Lambert transfer impulses.
 *
 * 100% pure TypeScript with zero React or DOM dependencies.
 */

import {
  DEG_TO_RAD,
  LM_ASCENT_SPEC,
  MOON_MU,
  MOON_RADIUS,
  RAD_TO_DEG,
  type ObservatorySnapshot,
} from "../../contracts";
import { formatPhaseLabel, safeFinite } from "../format";

/** Nominal CSM-107 Columbia circular lunar orbit altitude (km). */
export const CSM_NOMINAL_ALT_KM = LM_ASCENT_SPEC.nominalCsmOrbitAltM / 1000;

/** Nominal Apollo 11 coelliptic altitude separation below Columbia (km, ~15 nmi). */
export const COELLIPTIC_NOMINAL_DELTA_H_KM = LM_ASCENT_SPEC.coellipticDeltaAltM / 1000;

/** Classic Apollo Terminal Phase Initiation (TPI) LOS elevation angle above local horizontal (deg). */
export const TPI_TARGET_ELEVATION_DEG = LM_ASCENT_SPEC.tpiElevationDeg;

/** Acceptance band around 26.6° where the TPI optical/radar window is considered OPEN (deg). */
export const TPI_WINDOW_TOLERANCE_DEG = 1.5;

/** Nominal Apollo 11 orbital transfer arc from P34 TPI to TPF braking (deg). */
export const TPI_TRANSFER_ARC_DEG = 130;

/** Slider bounds & step sizes for the Coelliptic Phasing Lab. */
export const DELTA_H_MIN_KM = 5;
export const DELTA_H_MAX_KM = 60;
export const DELTA_H_STEP_KM = 0.2;

export const PHASE_MIN_DEG = -20;
export const PHASE_MAX_DEG = 45;
export const PHASE_STEP_DEG = 0.1;

/** User-adjustable inputs for the Coelliptic Rendezvous & Phasing Lab. */
export interface RendezvousPhasingLabInput {
  /** Coelliptic altitude separation `h_CSM - h_LM` below Columbia (km, clamped to `[5, 60]`). */
  readonly deltaAltKm: number;
  /** Angular phase of CSM-107 Columbia ahead of LM-5 Eagle in orbital plane (deg, clamped to `[-20, 45]`). */
  readonly csmPhaseAheadDeg: number;
  /** Optional override for Columbia circular altitude (km, defaults to `110 km`). */
  readonly csmAltKm?: number;
}

/** High-level TPI trigger window state. */
export type TpiWindowStatus = "OPEN" | "APPROACHING" | "PASSED";

/** Full Keplerian phasing, LOS geometry, and 130° Lambert transfer telemetry. */
export interface RendezvousPhasingLabResult {
  readonly csmAltKm: number;
  readonly eagleAltKm: number;
  readonly deltaAltKm: number;
  readonly csmPhaseAheadDeg: number;
  /** Columbia circular orbital speed (m / s). */
  readonly csmSpeedMps: number;
  /** Columbia circular orbital period (min). */
  readonly csmPeriodMin: number;
  /** Columbia orbital angular rate (deg / min). */
  readonly csmAngularRateDegPerMin: number;
  /** Eagle lower circular orbital speed (m / s). */
  readonly eagleSpeedMps: number;
  /** Eagle lower circular orbital period (min). */
  readonly eaglePeriodMin: number;
  /** Eagle orbital angular rate (deg / min). */
  readonly eagleAngularRateDegPerMin: number;
  /** Period advantage `T_CSM - T_LM` per revolution (min). */
  readonly periodAdvantageMin: number;
  /** Net catch-up angular rate `omega_LM - omega_CSM` (deg / min). */
  readonly catchUpRateDegPerMin: number;
  /** Angular phase gained by Eagle over Columbia per Eagle revolution (deg / orbit). */
  readonly catchUpDegPerOrbit: number;
  /** Linear along-track closing speed `r_LM * (omega_LM - omega_CSM)` (m / s). */
  readonly closingSpeedMps: number;
  /** Exact LOS elevation angle of Columbia above Eagle's local horizontal (deg). */
  readonly losElevationDeg: number;
  /** 2D orbital-plane slant range from Eagle to Columbia (km). */
  readonly slantRangeKm: number;
  /** True when the Moon's sphere does not occlude the Eagle–Columbia line of sight. */
  readonly csmAboveHorizon: boolean;
  /** Exact phase angle ahead of Eagle where Columbia crosses 26.6° elevation (deg). */
  readonly tpiPhaseAngleDeg: number;
  /** True when LOS elevation is within `26.6° ± 1.5°` ahead of Eagle with clear LOS. */
  readonly tpiWindowOpen: boolean;
  /** High-level TPI window state (`OPEN`, `APPROACHING`, or `PASSED`). */
  readonly tpiStatus: TpiWindowStatus;
  /** Estimated coast time until TPI window opens (min), `0` when OPEN, or `null` when PASSED. */
  readonly timeToTpiMin: number | null;
  /** Estimated transfer time across the 130° TPI→TPF intercept arc (min). */
  readonly transferTimeMin: number;
  /** P34 TPI initial intercept burn magnitude across 130° arc (m / s). */
  readonly tpiBurnDeltaVMps: number;
  /** Crew-flown Terminal Phase Finalization (TPF) braking burn magnitude at intercept (m / s). */
  readonly tpfBurnDeltaVMps: number;
  /** Combined 130° Lambert transfer Δv (`tpiBurnDeltaVMps + tpfBurnDeltaVMps`, m / s). */
  readonly transferDeltaVMps: number;
  /** Reference 180° minimum-energy Hohmann transfer total Δv (m / s). */
  readonly hohmannDeltaVMps: number;
  /** Plain-English orbital mechanics explanation for the current geometry. */
  readonly explanation: string;
}

/** Live simulation parameters extracted and clamped for the Phasing Lab sliders. */
export interface LiveRendezvousSyncParams {
  readonly deltaAltKm: number;
  readonly csmPhaseAheadDeg: number;
  readonly isLiveAscent: boolean;
  readonly sourceLabel: string;
}

/** Clamp and quantize a numeric value cleanly onto a slider grid. */
export function snapToSlider(value: number, min: number, max: number, step: number): number {
  const safe = Number.isFinite(value) ? value : min;
  const clamped = Math.min(max, Math.max(min, safe));
  const snapped = min + Math.round((clamped - min) / step) * step;
  const bounded = Math.min(max, Math.max(min, snapped));
  const decimals = step < 1 ? 1 : 0;
  return Number(bounded.toFixed(decimals));
}

function clamp(value: number, min: number, max: number): number {
  return value < min ? min : value > max ? max : value;
}

/**
 * Exact closed-form phase angle (deg) where Columbia in circular radius `rC` crosses
 * `targetElevationDeg` above Eagle's local horizontal at circular radius `rE`.
 *
 * Derivation:
 *   (rC cos φ - rE) / (rC sin φ) = tan(el)
 *   => cos(φ + el) = (rE / rC) * cos(el)
 *   => φ = arccos((rE / rC) * cos(el)) - el
 */
export function computeTpiPhaseAngleDeg(
  deltaAltKm: number,
  csmAltKm = CSM_NOMINAL_ALT_KM,
  targetElevationDeg = TPI_TARGET_ELEVATION_DEG
): number {
  const safeDeltaKm = clamp(safeFinite(deltaAltKm, COELLIPTIC_NOMINAL_DELTA_H_KM), 0.5, 95);
  const safeCsmAltKm = Math.max(safeDeltaKm + 5, safeFinite(csmAltKm, CSM_NOMINAL_ALT_KM));
  const rC = MOON_RADIUS + safeCsmAltKm * 1000;
  const rE = rC - safeDeltaKm * 1000;
  const elRad = targetElevationDeg * DEG_TO_RAD;
  const cosArg = clamp((rE / rC) * Math.cos(elRad), -1, 1);
  const phiRad = Math.max(0, Math.acos(cosArg) - elRad);
  return phiRad * RAD_TO_DEG;
}

/**
 * Check whether the straight-line segment between Eagle `(rE, 0)` and Columbia
 * `(rC cos φ, rC sin φ)` clears the lunar sphere of radius `MOON_RADIUS`.
 */
function hasClearLunarLos(rE: number, rC: number, phiRad: number): boolean {
  const x1 = rE;
  const y1 = 0;
  const x2 = rC * Math.cos(phiRad);
  const y2 = rC * Math.sin(phiRad);
  const dx = x2 - x1;
  const dy = y2 - y1;
  const lenSq = dx * dx + dy * dy;
  if (lenSq <= 1e-6) {
    return true;
  }
  // Closest point parameter t in [0, 1] from origin (Moon center) to segment P1->P2
  const t = clamp(-(x1 * dx + y1 * dy) / lenSq, 0, 1);
  const cx = x1 + t * dx;
  const cy = y1 + t * dy;
  const minDistSq = cx * cx + cy * cy;
  return minDistSq > MOON_RADIUS * MOON_RADIUS;
}

/**
 * Compute exact Clohessy-Wiltshire 2-impulse transfer Δv (TPI burn + TPF braking)
 * across a `130°` lunar orbital arc from the coelliptic `26.6°` TPI trigger point.
 */
function computeCwLambertTransferDv(
  deltaAltM: number,
  nCsmRadPerSec: number,
  transferArcDeg = TPI_TRANSFER_ARC_DEG
): { readonly tpiDvMps: number; readonly tpfDvMps: number } {
  const alpha = transferArcDeg * DEG_TO_RAD;
  const sinA = Math.sin(alpha);
  const cosA = Math.cos(alpha);
  const oneMinusCos = 1 - cosA;

  // Initial CW state relative to Columbia at 26.6 deg elevation:
  // x0 = -DeltaH (radially below), y0 = -DeltaH / tan(26.6 deg) (trailing behind)
  const x0 = -deltaAltM;
  const y0 = -deltaAltM / Math.tan(TPI_TARGET_ELEVATION_DEG * DEG_TO_RAD);

  // Phi_rr * r0
  const rrX = (4 - 3 * cosA) * x0;
  const rrY = 6 * (sinA - alpha) * x0 + y0;

  // det(n * Phi_rv) = 8(1 - cosA) - 3*alpha*sinA
  const det = 8 * oneMinusCos - 3 * alpha * sinA;
  if (Math.abs(det) < 1e-6) {
    return { tpiDvMps: 0, tpfDvMps: 0 };
  }

  // Inverse of n*Phi_rv applied to -(Phi_rr * r0) gives required post-TPI velocity v0+
  const m00 = 4 * sinA - 3 * alpha;
  const m01 = -2 * oneMinusCos;
  const m10 = 2 * oneMinusCos;
  const m11 = sinA;

  const vx0Plus = -(nCsmRadPerSec / det) * (m00 * rrX + m01 * rrY);
  const vy0Plus = -(nCsmRadPerSec / det) * (m10 * rrX + m11 * rrY);

  // Pre-TPI coelliptic relative velocity: vx0- = 0, vy0- = 1.5 * n * DeltaH
  const vy0Minus = 1.5 * nCsmRadPerSec * deltaAltM;
  const dvTpiX = vx0Plus;
  const dvTpiY = vy0Plus - vy0Minus;
  const tpiDvMps = Math.hypot(dvTpiX, dvTpiY);

  // Arrival relative velocity v_f- = Phi_vr * r0 + Phi_vv * v0+
  const vxfMinus = nCsmRadPerSec * (3 * sinA * x0) + cosA * vx0Plus + 2 * sinA * vy0Plus;
  const vyfMinus =
    nCsmRadPerSec * (-6 * oneMinusCos * x0) - 2 * sinA * vx0Plus + (4 * cosA - 3) * vy0Plus;
  const tpfDvMps = Math.hypot(vxfMinus, vyfMinus);

  return { tpiDvMps, tpfDvMps };
}

/**
 * Compute full Keplerian coelliptic phasing, LOS elevation, TPI window status,
 * and 130° Lambert transfer Δv for the interactive Module 03 Phasing Lab.
 */
export function computeRendezvousPhasingLab(
  input: RendezvousPhasingLabInput
): RendezvousPhasingLabResult {
  const deltaAltKm = clamp(
    safeFinite(input.deltaAltKm, COELLIPTIC_NOMINAL_DELTA_H_KM),
    DELTA_H_MIN_KM,
    DELTA_H_MAX_KM
  );
  const csmPhaseAheadDeg = clamp(
    safeFinite(input.csmPhaseAheadDeg, 1.7),
    PHASE_MIN_DEG,
    PHASE_MAX_DEG
  );
  const csmAltKm = clamp(
    safeFinite(input.csmAltKm ?? CSM_NOMINAL_ALT_KM, CSM_NOMINAL_ALT_KM),
    80,
    200
  );
  const eagleAltKm = csmAltKm - deltaAltKm;

  const rC = MOON_RADIUS + csmAltKm * 1000;
  const rE = MOON_RADIUS + eagleAltKm * 1000;
  const deltaAltM = deltaAltKm * 1000;

  // Circular Keplerian speeds, periods, and mean motions
  const csmSpeedMps = Math.sqrt(MOON_MU / rC);
  const eagleSpeedMps = Math.sqrt(MOON_MU / rE);

  const csmPeriodSec = 2 * Math.PI * Math.sqrt((rC * rC * rC) / MOON_MU);
  const eaglePeriodSec = 2 * Math.PI * Math.sqrt((rE * rE * rE) / MOON_MU);

  const csmPeriodMin = csmPeriodSec / 60;
  const eaglePeriodMin = eaglePeriodSec / 60;
  const periodAdvantageMin = csmPeriodMin - eaglePeriodMin;

  const omegaC = Math.sqrt(MOON_MU / (rC * rC * rC));
  const omegaE = Math.sqrt(MOON_MU / (rE * rE * rE));
  const deltaOmega = omegaE - omegaC;

  const csmAngularRateDegPerMin = omegaC * RAD_TO_DEG * 60;
  const eagleAngularRateDegPerMin = omegaE * RAD_TO_DEG * 60;
  const catchUpRateDegPerMin = deltaOmega * RAD_TO_DEG * 60;
  const catchUpDegPerOrbit = catchUpRateDegPerMin * eaglePeriodMin;
  const closingSpeedMps = rE * deltaOmega;

  // Exact orbital-plane LOS geometry from Eagle (rE, 0) to Columbia (rC cos φ, rC sin φ)
  const phiRad = csmPhaseAheadDeg * DEG_TO_RAD;
  const deltaUpM = rC * Math.cos(phiRad) - rE;
  const deltaForwardM = rC * Math.sin(phiRad);
  const slantRangeKm = Math.hypot(deltaUpM, deltaForwardM) / 1000;
  const losElevationDeg = Math.atan2(deltaUpM, deltaForwardM) * RAD_TO_DEG;
  const csmAboveHorizon = hasClearLunarLos(rE, rC, phiRad);

  // TPI trigger angle & window classification
  const tpiPhaseAngleDeg = computeTpiPhaseAngleDeg(deltaAltKm, csmAltKm, TPI_TARGET_ELEVATION_DEG);
  const elevErrorDeg = Math.abs(losElevationDeg - TPI_TARGET_ELEVATION_DEG);
  const tpiWindowOpen =
    csmPhaseAheadDeg > 0 && csmAboveHorizon && elevErrorDeg <= TPI_WINDOW_TOLERANCE_DEG;

  let tpiStatus: TpiWindowStatus;
  let timeToTpiMin: number | null;
  if (tpiWindowOpen) {
    tpiStatus = "OPEN";
    timeToTpiMin = 0;
  } else if (csmPhaseAheadDeg > tpiPhaseAngleDeg) {
    tpiStatus = "APPROACHING";
    timeToTpiMin =
      catchUpRateDegPerMin > 1e-6
        ? (csmPhaseAheadDeg - tpiPhaseAngleDeg) / catchUpRateDegPerMin
        : null;
  } else {
    tpiStatus = "PASSED";
    timeToTpiMin = null;
  }

  // Reference 180° Hohmann transfer Δv
  const aHohmann = 0.5 * (rE + rC);
  const vHohmannPerilune = Math.sqrt(MOON_MU * (2 / rE - 1 / aHohmann));
  const vHohmannApolune = Math.sqrt(MOON_MU * (2 / rC - 1 / aHohmann));
  const hohmannDeltaVMps =
    Math.abs(vHohmannPerilune - eagleSpeedMps) + Math.abs(csmSpeedMps - vHohmannApolune);

  // 130° CW Lambert intercept Δv (TPI + TPF)
  const { tpiDvMps, tpfDvMps } = computeCwLambertTransferDv(
    deltaAltM,
    omegaC,
    TPI_TRANSFER_ARC_DEG
  );
  const transferDeltaVMps = tpiDvMps + tpfDvMps;
  const transferTimeMin = (TPI_TRANSFER_ARC_DEG / 360) * csmPeriodMin;

  // Plain-English explanation
  let explanation: string;
  if (tpiWindowOpen) {
    explanation = `TPI WINDOW OPEN! Columbia sits at ${losElevationDeg.toFixed(1)}° above Eagle's local horizontal (${slantRangeKm.toFixed(1)} km slant range). Fire P34 TPI via P41 RCS (${tpiDvMps.toFixed(1)} m/s) to intercept Columbia 130° (~${transferTimeMin.toFixed(0)} min) downrange, trim with P35 midcourse corrections (TPM), then hand-fly ${tpfDvMps.toFixed(1)} m/s TPF braking.`;
  } else if (tpiStatus === "PASSED") {
    explanation =
      csmPhaseAheadDeg < 0
        ? `Eagle has already overtaken Columbia below (${Math.abs(csmPhaseAheadDeg).toFixed(1)}° ahead of CSM)! Because Eagle's lower ${eagleAltKm.toFixed(1)} km orbit is ${periodAdvantageMin.toFixed(1)} min faster per revolution, Eagle is now pulling away beneath Columbia.`
        : `TPI trigger (${tpiPhaseAngleDeg.toFixed(2)}° phase) has just passed — Columbia is already high overhead at ${losElevationDeg.toFixed(1)}° elevation. Back phase up slightly or raise Δh to inspect the 26.6° optical cue.`;
  } else if (!csmAboveHorizon) {
    explanation = `Columbia is ${csmPhaseAheadDeg.toFixed(1)}° ahead and occluded behind the curved lunar limb (EL ${losElevationDeg.toFixed(1)}°). Hold coelliptic Δh = ${deltaAltKm.toFixed(1)} km — Eagle catches up at ${catchUpRateDegPerMin.toFixed(3)}°/min (${closingSpeedMps.toFixed(1)} m/s) and hits 26.6° TPI in ${Math.round(timeToTpiMin ?? 0)} min.`;
  } else if (losElevationDeg < 0) {
    explanation = `Columbia is ${csmPhaseAheadDeg.toFixed(1)}° ahead, dipped below Eagle's local horizontal (EL ${losElevationDeg.toFixed(1)}°, ${slantRangeKm.toFixed(0)} km range). Stay lower at Δh = ${deltaAltKm.toFixed(1)} km to overtake at ${catchUpDegPerOrbit.toFixed(1)}°/orbit — TPI opens in ${Math.round(timeToTpiMin ?? 0)} min.`;
  } else {
    explanation = `Columbia is visible ahead at ${losElevationDeg.toFixed(1)}° elevation (${slantRangeKm.toFixed(1)} km range). Eagle's lower ${eagleAltKm.toFixed(1)} km orbit gains ${catchUpDegPerOrbit.toFixed(1)}°/orbit, reaching the 26.6° TPI trigger in ${(timeToTpiMin ?? 0).toFixed(1)} min.`;
  }

  return {
    csmAltKm,
    eagleAltKm,
    deltaAltKm,
    csmPhaseAheadDeg,
    csmSpeedMps,
    csmPeriodMin,
    csmAngularRateDegPerMin,
    eagleSpeedMps,
    eaglePeriodMin,
    eagleAngularRateDegPerMin,
    periodAdvantageMin,
    catchUpRateDegPerMin,
    catchUpDegPerOrbit,
    closingSpeedMps,
    losElevationDeg,
    slantRangeKm,
    csmAboveHorizon,
    tpiPhaseAngleDeg,
    tpiWindowOpen,
    tpiStatus,
    timeToTpiMin,
    transferTimeMin,
    tpiBurnDeltaVMps: tpiDvMps,
    tpfBurnDeltaVMps: tpfDvMps,
    transferDeltaVMps,
    hohmannDeltaVMps,
    explanation,
  };
}

/**
 * Extract live coelliptic Δh and CSM phase angle from `ObservatorySnapshot`
 * for the Phasing Lab's "Sync from Live Sim" button, safely clamped to slider bounds.
 */
export function extractLiveRendezvousParams(
  snapshot: ObservatorySnapshot | null
): LiveRendezvousSyncParams {
  if (!snapshot || !snapshot.ascent) {
    const nominalTpiPhase = snapToSlider(
      computeTpiPhaseAngleDeg(COELLIPTIC_NOMINAL_DELTA_H_KM),
      PHASE_MIN_DEG,
      PHASE_MAX_DEG,
      PHASE_STEP_DEG
    );
    return {
      deltaAltKm: COELLIPTIC_NOMINAL_DELTA_H_KM,
      csmPhaseAheadDeg: nominalTpiPhase,
      isLiveAscent: false,
      sourceLabel: snapshot
        ? `Apollo 11 Coelliptic Nominal (${formatPhaseLabel(snapshot.phase)})`
        : "Apollo 11 Coelliptic Nominal (27.8 km · 26.6° TPI)",
    };
  }

  const rawDeltaKm =
    safeFinite(snapshot.ascent.deltaAltitudeM, LM_ASCENT_SPEC.coellipticDeltaAltM) / 1000;
  const rawPhaseDeg = safeFinite(snapshot.ascent.csmPhaseAngleDeg, 1.7);

  return {
    deltaAltKm: snapToSlider(rawDeltaKm, DELTA_H_MIN_KM, DELTA_H_MAX_KM, DELTA_H_STEP_KM),
    csmPhaseAheadDeg: snapToSlider(rawPhaseDeg, PHASE_MIN_DEG, PHASE_MAX_DEG, PHASE_STEP_DEG),
    isLiveAscent: true,
    sourceLabel: `LIVE ${formatPhaseLabel(snapshot.phase)} · Δh ${rawDeltaKm.toFixed(1)} km · Phase ${rawPhaseDeg.toFixed(1)}°`,
  };
}
