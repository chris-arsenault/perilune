import { describe, expect, it } from "vitest";
import { createStageController } from "../../sim/stageDirector";
import { CM_REENTRY_SPEC, type ReentryTelemetry } from "../../contracts";
import {
  APOLLO11_NOMINAL_BANK_DEG,
  APOLLO11_NOMINAL_SPEED_KMS,
  LEO_ENTRY_SPEED_KMS,
  REENTRY_LAB_BOUNDS,
  STEEP_GLOAD_LIMIT_G,
  USS_HORNET_TARGET_RANGE_KM,
  computeReentryCorridorLab,
  extractLiveReentryLabParams,
} from "./reentryCorridorLab";
function makeReentrySnapshot(overrides: Partial<ReentryTelemetry>) {
  const s = createStageController("TEI_REENTRY_SPLASHDOWN").getSnapshot();
  return { ...s, phase: "ENTRY_INTERFACE" as const, reentry: { ...s.reentry!, ...overrides } };
}
describe("Module 04 — Reentry Corridor & Lifting Bank Lab Physics", () => {
  it("classifies skip-out (-4.5°), nominal (-6.48°), and steep G-overload (-9.2°) accurately", () => {
    const skip = computeReentryCorridorLab({
      entryGammaDeg: -4.5,
      bankAngleDeg: APOLLO11_NOMINAL_BANK_DEG,
      entrySpeedKms: APOLLO11_NOMINAL_SPEED_KMS,
    });
    expect(skip.verdict).toBe("SKIP_OUT");
    expect(skip.trajectory.length).toBeGreaterThan(5);

    const nominal = computeReentryCorridorLab({
      entryGammaDeg: CM_REENTRY_SPEC.targetEntryGammaDeg,
      bankAngleDeg: APOLLO11_NOMINAL_BANK_DEG,
      entrySpeedKms: APOLLO11_NOMINAL_SPEED_KMS,
    });
    expect(nominal.verdict).toBe("NOMINAL_CAPTURE");
    expect(nominal.peakGLoad).toBeGreaterThan(4.0);
    expect(nominal.peakGLoad).toBeLessThan(10.0);
    expect(nominal.blackoutDurationSec).toBeGreaterThan(60);
    expect(Math.abs(nominal.hornetMissKm)).toBeLessThan(20);
    expect(USS_HORNET_TARGET_RANGE_KM).toBeGreaterThan(1_000);

    const steep = computeReentryCorridorLab({
      entryGammaDeg: -9.2,
      bankAngleDeg: APOLLO11_NOMINAL_BANK_DEG,
      entrySpeedKms: APOLLO11_NOMINAL_SPEED_KMS,
    });
    expect(steep.verdict).toBe("STEEP_G_OVERLOAD");
    expect(steep.peakGLoad).toBeGreaterThan(12.0);
  });

  it("shows ~2× kinetic energy and dramatically higher peak heat flux at 11.0 km/s vs 7.8 km/s LEO", () => {
    const lunar = computeReentryCorridorLab({
      entryGammaDeg: -6.48,
      bankAngleDeg: APOLLO11_NOMINAL_BANK_DEG,
      entrySpeedKms: APOLLO11_NOMINAL_SPEED_KMS,
    });
    const leo = computeReentryCorridorLab({
      entryGammaDeg: -6.48,
      bankAngleDeg: APOLLO11_NOMINAL_BANK_DEG,
      entrySpeedKms: LEO_ENTRY_SPEED_KMS,
    });

    expect(lunar.specificKineticEnergyMjKg).toBeCloseTo(60.5, 1);
    expect(leo.specificKineticEnergyMjKg).toBeCloseTo(30.42, 1);
    expect(lunar.leoEnergyMultiple).toBeCloseTo(1.99, 1);
    expect(lunar.peakHeatFluxWcm2).toBeGreaterThan(leo.peakHeatFluxWcm2 * 3.0);
    expect(lunar.peakAvcoatTempK).toBeGreaterThan(leo.peakAvcoatTempK + 500);
  });

  it("extends downrange at 0° full lift-up vs 180° full lift-down and adjusts corridor margins", () => {
    const liftUp = computeReentryCorridorLab({
      entryGammaDeg: -6.8,
      bankAngleDeg: 0,
      entrySpeedKms: APOLLO11_NOMINAL_SPEED_KMS,
    });
    const liftDown = computeReentryCorridorLab({
      entryGammaDeg: -6.8,
      bankAngleDeg: 180,
      entrySpeedKms: APOLLO11_NOMINAL_SPEED_KMS,
    });

    expect(liftUp.downrangeKm).toBeGreaterThan(liftDown.downrangeKm + 800);
    expect(liftUp.peakGLoad).toBeLessThan(liftDown.peakGLoad);
    // 0° lift-up widens steep margin; 180° lift-down lowers shallow skip threshold
    expect(liftUp.effectiveSteepLimitDeg).toBeLessThan(liftDown.effectiveSteepLimitDeg);
    expect(liftDown.effectiveShallowLimitDeg).toBeGreaterThan(liftUp.effectiveShallowLimitDeg);
  });

  it("clamps extractLiveReentryLabParams safely within slider bounds", () => {
    const nullSync = extractLiveReentryLabParams(null);
    expect(nullSync.entryGammaDeg).toBe(CM_REENTRY_SPEC.targetEntryGammaDeg);
    expect(nullSync.entrySpeedKms).toBe(APOLLO11_NOMINAL_SPEED_KMS);

    const outOfRangeSnap = makeReentrySnapshot({
      predictedEntryGammaDeg: -1.5, // way too shallow -> clamp to -4.0
      bankAngleDeg: -215, // abs = 215 -> clamp to 180
      earthSpeedMps: 13_500, // 13.5 km/s -> clamp to 11.2
    });
    const clamped = extractLiveReentryLabParams(outOfRangeSnap);
    expect(clamped.entryGammaDeg).toBe(REENTRY_LAB_BOUNDS.gammaMaxDeg);
    expect(clamped.bankAngleDeg).toBe(REENTRY_LAB_BOUNDS.bankMaxDeg);
    expect(clamped.entrySpeedKms).toBe(REENTRY_LAB_BOUNDS.speedMaxKms);
  });

  it("keeps RK4 verdict strictly consistent with plotted trajectory across a coarse (γ, bank, v) slider grid", () => {
    const gammas = [-10.0, -8.5, -7.0, -6.48, -5.5, -4.5, -4.0];
    const banks = [0, 60, 120, 180];
    const speeds = [7.8, 9.5, 11.0, 11.2];

    let skipCount = 0;
    let nominalCount = 0;
    let steepCount = 0;

    for (const entryGammaDeg of gammas) {
      for (const bankAngleDeg of banks) {
        for (const entrySpeedKms of speeds) {
          const res = computeReentryCorridorLab({
            entryGammaDeg,
            bankAngleDeg,
            entrySpeedKms,
          });
          const endPt = res.trajectory[res.trajectory.length - 1];
          expect(
            endPt,
            `empty trajectory at γ=${entryGammaDeg}, b=${bankAngleDeg}, v=${entrySpeedKms}`
          ).toBeDefined();
          expect(Number.isFinite(res.downrangeKm)).toBe(true);
          expect(Number.isFinite(res.peakGLoad)).toBe(true);

          if (res.verdict === "SKIP_OUT") {
            skipCount++;
            // A SKIP_OUT verdict must NEVER be emitted on a trajectory that splashed down
            expect(
              endPt.altitudeKm,
              `SKIP_OUT contradicted splashdown at γ=${entryGammaDeg}, b=${bankAngleDeg}, v=${entrySpeedKms}`
            ).toBeGreaterThan(50);
          } else {
            // Every non-skipping trajectory must complete cleanly to Earth's surface (alt <= 1 km)
            expect(
              endPt.altitudeKm,
              `non-skipping trajectory ended mid-air at ${endPt.altitudeKm} km (γ=${entryGammaDeg}, b=${bankAngleDeg}, v=${entrySpeedKms})`
            ).toBeLessThanOrEqual(1.0);
            if (res.peakGLoad > STEEP_GLOAD_LIMIT_G) {
              steepCount++;
              expect(res.verdict).toBe("STEEP_G_OVERLOAD");
            } else {
              nominalCount++;
              expect(res.verdict).toBe("NOMINAL_CAPTURE");
            }
          }
        }
      }
    }

    expect(skipCount).toBeGreaterThan(0);
    expect(nominalCount).toBeGreaterThan(0);
    expect(steepCount).toBeGreaterThan(0);
  });
});
