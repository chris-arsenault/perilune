import { describe, expect, it } from "vitest";
import { createStageController } from "../../sim/stageDirector";
import {
  LM_ASCENT_SPEC,
  LUNAR_SOI_RADIUS_M,
  type AscentRendezvousTelemetry,
} from "../../contracts";
import {
  COELLIPTIC_NOMINAL_DELTA_H_KM,
  DELTA_H_MAX_KM,
  DELTA_H_MIN_KM,
  PHASE_MAX_DEG,
  PHASE_MIN_DEG,
  TPI_TARGET_ELEVATION_DEG,
  computeRendezvousPhasingLab,
  computeTpiPhaseAngleDeg,
  extractLiveRendezvousParams,
  snapToSlider,
} from "./rendezvousPhasingLab";
function makeAscentSnapshot(overrides: Partial<AscentRendezvousTelemetry>) {
  const s = createStageController("LUNAR_ASCENT_RENDEZVOUS").getSnapshot();
  return { ...s, phase: "ASCENT_ORBIT" as const, ascent: { ...s.ascent!, ...overrides } };
}
describe("Module 03 — Pure Keplerian Coelliptic Phasing & 26.6° TPI Lab Math", () => {
  it("computes authentic Columbia 110 km circular speed and period (~1,629 m/s, ~118.8 min)", () => {
    const res = computeRendezvousPhasingLab({
      deltaAltKm: COELLIPTIC_NOMINAL_DELTA_H_KM,
      csmPhaseAheadDeg: 1.7,
    });
    expect(res.csmSpeedMps).toBeCloseTo(1629.1, 0);
    expect(res.csmPeriodMin).toBeCloseTo(118.75, 1);
    expect(res.eagleAltKm).toBeCloseTo(82.2, 2);
    expect(res.eagleSpeedMps).toBeGreaterThan(res.csmSpeedMps);
    expect(res.eaglePeriodMin).toBeLessThan(res.csmPeriodMin);
    expect(res.periodAdvantageMin).toBeGreaterThan(2.5);
  });

  it("demonstrates the Phasing Paradox: larger Δh gives shorter period and faster catch-up", () => {
    const smallGap = computeRendezvousPhasingLab({ deltaAltKm: 10, csmPhaseAheadDeg: 15 });
    const nomGap = computeRendezvousPhasingLab({ deltaAltKm: 27.8, csmPhaseAheadDeg: 15 });
    const bigGap = computeRendezvousPhasingLab({ deltaAltKm: 50, csmPhaseAheadDeg: 15 });

    expect(bigGap.eaglePeriodMin).toBeLessThan(nomGap.eaglePeriodMin);
    expect(nomGap.eaglePeriodMin).toBeLessThan(smallGap.eaglePeriodMin);

    expect(bigGap.catchUpRateDegPerMin).toBeGreaterThan(nomGap.catchUpRateDegPerMin);
    expect(nomGap.catchUpRateDegPerMin).toBeGreaterThan(smallGap.catchUpRateDegPerMin);

    expect(bigGap.catchUpDegPerOrbit).toBeGreaterThan(nomGap.catchUpDegPerOrbit);
    expect(bigGap.closingSpeedMps).toBeGreaterThan(nomGap.closingSpeedMps);
  });

  it("hits ~26.6° TPI elevation at the closed-form phase angle for Δh = 27.8 km and opens TPI window", () => {
    const tpiPhase = computeTpiPhaseAngleDeg(COELLIPTIC_NOMINAL_DELTA_H_KM);
    expect(tpiPhase).toBeGreaterThan(1.5);
    expect(tpiPhase).toBeLessThan(1.9);

    const exact = computeRendezvousPhasingLab({
      deltaAltKm: COELLIPTIC_NOMINAL_DELTA_H_KM,
      csmPhaseAheadDeg: tpiPhase,
    });
    expect(exact.losElevationDeg).toBeCloseTo(TPI_TARGET_ELEVATION_DEG, 2);
    expect(exact.tpiWindowOpen).toBe(true);
    expect(exact.tpiStatus).toBe("OPEN");
    expect(exact.timeToTpiMin).toBe(0);
    expect(exact.csmAboveHorizon).toBe(true);

    // Snapped 0.1-deg slider value (1.7°) also cleanly opens the 26.6° ± 1.5° TPI window
    const snapped = computeRendezvousPhasingLab({
      deltaAltKm: COELLIPTIC_NOMINAL_DELTA_H_KM,
      csmPhaseAheadDeg: snapToSlider(tpiPhase, PHASE_MIN_DEG, PHASE_MAX_DEG, 0.1),
    });
    expect(snapped.tpiWindowOpen).toBe(true);
    expect(Math.abs(snapped.losElevationDeg - TPI_TARGET_ELEVATION_DEG)).toBeLessThanOrEqual(1.5);
  });

  it("computes realistic Apollo 11 130° Lambert & Hohmann transfer Δv (~6–25 m/s)", () => {
    const nominal = computeRendezvousPhasingLab({
      deltaAltKm: COELLIPTIC_NOMINAL_DELTA_H_KM,
      csmPhaseAheadDeg: 1.7,
    });
    expect(nominal.tpiBurnDeltaVMps).toBeGreaterThan(6);
    expect(nominal.tpiBurnDeltaVMps).toBeLessThan(10);
    expect(nominal.tpfBurnDeltaVMps).toBeGreaterThan(8);
    expect(nominal.tpfBurnDeltaVMps).toBeLessThan(14);
    expect(nominal.transferDeltaVMps).toBeGreaterThan(14);
    expect(nominal.transferDeltaVMps).toBeLessThan(22);
    expect(nominal.hohmannDeltaVMps).toBeGreaterThan(10);
    expect(nominal.hohmannDeltaVMps).toBeLessThan(15);
    expect(nominal.transferDeltaVMps).toBeGreaterThan(nominal.hohmannDeltaVMps);
    expect(nominal.transferTimeMin).toBeCloseTo(42.9, 0);
  });

  it("distinguishes trailing far behind (+30°), limb-occluded (+42°), and passed (-10°) phases", () => {
    const far = computeRendezvousPhasingLab({ deltaAltKm: 27.8, csmPhaseAheadDeg: 30 });
    expect(far.tpiStatus).toBe("APPROACHING");
    expect(far.tpiWindowOpen).toBe(false);
    expect(far.losElevationDeg).toBeLessThan(0);
    expect(far.csmAboveHorizon).toBe(true);
    expect(far.timeToTpiMin).not.toBeNull();
    expect(far.timeToTpiMin ?? 0).toBeGreaterThan(350);

    const occluded = computeRendezvousPhasingLab({ deltaAltKm: 27.8, csmPhaseAheadDeg: 42 });
    expect(occluded.tpiStatus).toBe("APPROACHING");
    expect(occluded.csmAboveHorizon).toBe(false);
    expect(occluded.tpiWindowOpen).toBe(false);

    const passed = computeRendezvousPhasingLab({ deltaAltKm: 27.8, csmPhaseAheadDeg: -10 });
    expect(passed.tpiStatus).toBe("PASSED");
    expect(passed.tpiWindowOpen).toBe(false);
    expect(passed.timeToTpiMin).toBeNull();
  });

  it("clamps live simulation sync safely onto slider bounds", () => {
    const nullSync = extractLiveRendezvousParams(null);
    expect(nullSync.isLiveAscent).toBe(false);
    expect(nullSync.deltaAltKm).toBe(COELLIPTIC_NOMINAL_DELTA_H_KM);

    const extremeHigh = extractLiveRendezvousParams(
      makeAscentSnapshot({
        deltaAltitudeM: 180_000,
        csmPhaseAngleDeg: 135,
      })
    );
    expect(extremeHigh.isLiveAscent).toBe(true);
    expect(extremeHigh.deltaAltKm).toBe(DELTA_H_MAX_KM);
    expect(extremeHigh.csmPhaseAheadDeg).toBe(PHASE_MAX_DEG);

    const extremeLow = extractLiveRendezvousParams(
      makeAscentSnapshot({
        deltaAltitudeM: -20_000,
        csmPhaseAngleDeg: -95,
      })
    );
    expect(extremeLow.deltaAltKm).toBe(DELTA_H_MIN_KM);
    expect(extremeLow.csmPhaseAheadDeg).toBe(PHASE_MIN_DEG);

    const nanSync = extractLiveRendezvousParams(
      makeAscentSnapshot({
        deltaAltitudeM: Number.NaN,
        csmPhaseAngleDeg: Number.NaN,
      })
    );
    expect(Number.isFinite(nanSync.deltaAltKm)).toBe(true);
    expect(Number.isFinite(nanSync.csmPhaseAheadDeg)).toBe(true);
  });
});

// Sanity check constant availability for SOI coverage
describe("Module 03 — Lunar SOI Boundary Constant Consistency", () => {
  it("uses canonical 66,183 km Laplace Lunar SOI radius", () => {
    expect(LUNAR_SOI_RADIUS_M).toBe(66_183_000);
    expect(LM_ASCENT_SPEC.coellipticDeltaAltM).toBe(27_800);
    expect(LM_ASCENT_SPEC.tpiElevationDeg).toBe(26.6);
  });
});
