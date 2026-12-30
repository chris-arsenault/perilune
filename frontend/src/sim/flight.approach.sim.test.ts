import { describe, expect, it } from "vitest";
import { flyScenarioToLanding } from "./flight.test-helper";

describe("Closed-loop landings from the approach presets", () => {
  it("flies FINAL_HOVER autonomously under AGC opcodes to LANDED_NOMINAL with DPS cutoff", async () => {
    const { finalSnap } = await flyScenarioToLanding("FINAL_HOVER", 90);
    const v = finalSnap.vehicle;

    expect(v.touchdownStatus).toBe("LANDED_NOMINAL");
    expect(Math.abs(v.touchdownVerticalSpeedMps ?? 99)).toBeLessThanOrEqual(3.0);
    expect(v.touchdownHorizontalSpeedMps ?? 99).toBeLessThanOrEqual(1.2);
    expect(v.touchdownTiltDeg ?? 99).toBeLessThanOrEqual(12.0);
    expect(v.dps.ignited).toBe(false);
    expect(v.dps.throttleCmd).toBe(0);
    expect(finalSnap.phase).toBe("P68_LANDED");
    expect(finalSnap.agc.registers.cycles).toBeGreaterThan(500_000);
  }, 20_000);

  it("flies LOW_GATE_P66 past West Crater to LANDED_NOMINAL", async () => {
    const { finalSnap } = await flyScenarioToLanding("LOW_GATE_P66", 150);
    const v = finalSnap.vehicle;

    expect(v.touchdownStatus).toBe("LANDED_NOMINAL");
    expect(Math.abs(v.touchdownVerticalSpeedMps ?? 99)).toBeLessThanOrEqual(3.0);
    expect(v.touchdownHorizontalSpeedMps ?? 99).toBeLessThanOrEqual(1.2);
    expect(v.touchdownTiltDeg ?? 99).toBeLessThanOrEqual(12.0);
    // Past West Crater (West Crater is at +390 m East; Tranquility Base is near 0 m)
    expect(v.positionEnuM[0]).toBeLessThan(260);
    expect(v.dps.ignited).toBe(false);
  }, 20_000);

  it("flies HIGH_GATE_P64 through P64_APPROACH -> P65_AUTO_LAND -> LANDED_NOMINAL", async () => {
    const { finalSnap, phasesSeen } = await flyScenarioToLanding("HIGH_GATE_P64", 260);
    const v = finalSnap.vehicle;

    expect(phasesSeen.has("P64_APPROACH")).toBe(true);
    expect(phasesSeen.has("P65_AUTO_LAND")).toBe(true);
    expect(v.touchdownStatus).toBe("LANDED_NOMINAL");
    expect(Math.abs(v.touchdownVerticalSpeedMps ?? 99)).toBeLessThanOrEqual(3.0);
    expect(v.touchdownHorizontalSpeedMps ?? 99).toBeLessThanOrEqual(1.2);
    expect(v.touchdownTiltDeg ?? 99).toBeLessThanOrEqual(12.0);
    expect(v.propellant.dpsPropellantTotalKg).toBeGreaterThan(0);
  }, 30_000);
});
