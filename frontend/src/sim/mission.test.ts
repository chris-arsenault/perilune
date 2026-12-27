import { describe, expect, it } from "vitest";
import type { ObservatorySnapshot, SimScenarioPreset } from "../contracts";
import { MissionSimulation } from "./missionSimulation";

/**
 * Fly a scenario closed-loop strictly under Block II AGC opcode control until
 * settled touchdown or timeout, returning the final snapshot and peak telemetry.
 */
function flyScenarioToLanding(
  preset: SimScenarioPreset,
  maxFlightSec: number,
  stepSec = 0.05
): {
  sim: MissionSimulation;
  finalSnap: ObservatorySnapshot;
  phasesSeen: Set<string>;
  elapsedFlightSec: number;
} {
  const sim = new MissionSimulation(preset);
  const phasesSeen = new Set<string>();
  let snap = sim.getSnapshot();
  phasesSeen.add(snap.phase);

  const startTime = snap.simTimeSec;
  let settledExtraSec = 0;

  while (snap.simTimeSec - startTime < maxFlightSec) {
    snap = sim.step(stepSec);
    phasesSeen.add(snap.phase);

    if (snap.vehicle.touchdownStatus === "CRASHED" || snap.vehicle.touchdownStatus === "ABORTED") {
      break;
    }
    if (
      snap.vehicle.touchdownStatus === "LANDED_NOMINAL" ||
      snap.vehicle.touchdownStatus === "LANDED_HARD"
    ) {
      settledExtraSec += stepSec;
      if (settledExtraSec >= 0.5) {
        break;
      }
    }
  }

  return {
    sim,
    finalSnap: snap,
    phasesSeen,
    elapsedFlightSec: snap.simTimeSec - startTime,
  };
}

describe("Closed-loop Block II AGC <-> 6-DOF Eagle Flight Proofs", () => {
  it("flies FINAL_HOVER autonomously under AGC opcodes to LANDED_NOMINAL with DPS cutoff", () => {
    const { finalSnap } = flyScenarioToLanding("FINAL_HOVER", 90);
    const v = finalSnap.vehicle;

    expect(v.touchdownStatus).toBe("LANDED_NOMINAL");
    expect(Math.abs(v.touchdownVerticalSpeedMps ?? 99)).toBeLessThanOrEqual(3.0);
    expect(v.touchdownHorizontalSpeedMps ?? 99).toBeLessThanOrEqual(1.2);
    expect(v.touchdownTiltDeg ?? 99).toBeLessThanOrEqual(12.0);
    expect(v.dps.ignited).toBe(false);
    expect(v.dps.throttleCmd).toBe(0);
    expect(finalSnap.phase).toBe("P68_LANDED");
    expect(finalSnap.agc.registers.cycles).toBeGreaterThan(500_000);
  });

  it("flies LOW_GATE_P66 past West Crater to LANDED_NOMINAL", () => {
    const { finalSnap } = flyScenarioToLanding("LOW_GATE_P66", 150);
    const v = finalSnap.vehicle;

    expect(v.touchdownStatus).toBe("LANDED_NOMINAL");
    expect(Math.abs(v.touchdownVerticalSpeedMps ?? 99)).toBeLessThanOrEqual(3.0);
    expect(v.touchdownHorizontalSpeedMps ?? 99).toBeLessThanOrEqual(1.2);
    expect(v.touchdownTiltDeg ?? 99).toBeLessThanOrEqual(12.0);
    // Past West Crater (West Crater is at +390 m East; Tranquility Base is near 0 m)
    expect(v.positionEnuM[0]).toBeLessThan(260);
    expect(v.dps.ignited).toBe(false);
  });

  it("flies HIGH_GATE_P64 through P64_APPROACH -> P65_AUTO_LAND -> LANDED_NOMINAL", () => {
    const { finalSnap, phasesSeen } = flyScenarioToLanding("HIGH_GATE_P64", 260);
    const v = finalSnap.vehicle;

    expect(phasesSeen.has("P64_APPROACH")).toBe(true);
    expect(phasesSeen.has("P65_AUTO_LAND")).toBe(true);
    expect(v.touchdownStatus).toBe("LANDED_NOMINAL");
    expect(Math.abs(v.touchdownVerticalSpeedMps ?? 99)).toBeLessThanOrEqual(3.0);
    expect(v.touchdownHorizontalSpeedMps ?? 99).toBeLessThanOrEqual(1.2);
    expect(v.touchdownTiltDeg ?? 99).toBeLessThanOrEqual(12.0);
    expect(v.propellant.dpsPropellantTotalKg).toBeGreaterThan(0);
  }, 30_000);

  it("handles genuine AGC 0o1202 Executive Overflow in ALARM_1202, clears via KEY_REL, and lands cleanly", () => {
    const sim = new MissionSimulation("ALARM_1202");

    // Step 5 seconds (t = 317 -> 322 s) to hit historical 1202 RR SLEW window at t = 320 s
    let snap = sim.getSnapshot();
    for (let i = 0; i < 100; i++) {
      snap = sim.step(0.05);
    }

    expect(snap.agc.lastAlarmCode).toBe(0o1202);
    expect(snap.agc.restartCount).toBeGreaterThanOrEqual(1);
    expect(snap.agc.dsky.lamps.prog).toBe(true);
    expect(snap.agc.dsky.lamps.restart).toBe(true);

    // Clear alarm via crew KEY_REL press on DSKY
    snap = sim.handleCommand({ type: "DSKY_KEY", key: "KEY_REL" });
    expect(snap.agc.lastAlarmCode).toBeNull();
    expect(snap.agc.dsky.lamps.prog).toBe(false);
    expect(snap.agc.dsky.lamps.restart).toBe(false);

    // Verify vehicle remains attitude-stable after restart (pitch error < 5 deg)
    snap = sim.step(2.0);
    expect(Math.abs(snap.klumpp.attitudeErrorDeg[1])).toBeLessThan(5.0);

    // Also inject 0o1202 + 0o1201 mid-flight during FINAL_HOVER, clear via RSET, and prove nominal landing
    const recoverySim = new MissionSimulation("FINAL_HOVER");
    recoverySim.step(2.0);
    recoverySim.handleCommand({ type: "INJECT_ALARM", code: 0o1202 });
    let rSnap = recoverySim.step(0.2);
    expect(rSnap.agc.lastAlarmCode).toBe(0o1202);
    expect(rSnap.agc.restartCount).toBeGreaterThanOrEqual(1);
    rSnap = recoverySim.handleCommand({ type: "DSKY_KEY", key: "RSET" });
    expect(rSnap.agc.lastAlarmCode).toBeNull();
    expect(rSnap.agc.dsky.lamps.prog).toBe(false);

    // Verify recurring same-code 0o1202 alarm increments alarmCount & restarts
    const countBefore = rSnap.agc.dsky.alarmCount;
    recoverySim.handleCommand({ type: "INJECT_ALARM", code: 0o1202 });
    rSnap = recoverySim.step(0.2);
    expect(rSnap.agc.lastAlarmCode).toBe(0o1202);
    expect(rSnap.agc.dsky.alarmCount).toBe(countBefore + 1);
    rSnap = recoverySim.handleCommand({ type: "DSKY_KEY", key: "RSET" });
    expect(rSnap.agc.lastAlarmCode).toBeNull();
    expect(rSnap.agc.dsky.lamps.prog).toBe(false);

    // Continue flying autonomously to LANDED_NOMINAL after 1202 restart!
    for (let i = 0; i < 1200; i++) {
      rSnap = recoverySim.step(0.05);
      if (rSnap.vehicle.touchdownStatus === "LANDED_NOMINAL") break;
      if (rSnap.vehicle.touchdownStatus === "CRASHED") break;
    }
    expect(rSnap.vehicle.touchdownStatus).toBe("LANDED_NOMINAL");
    expect(rSnap.vehicle.dps.ignited).toBe(false);
  }, 20_000);

  it("supports STEP_SINGLE_CYCLE, DSKY V37E 66E, PRO, 3-digit OPR ERR, HANDRUPT LPD/ROD, and ENGINE_STOP", () => {
    const sim = new MissionSimulation("HIGH_GATE_P64");
    const before = sim.getSnapshot();
    const cyclesBefore = before.agc.registers.cycles;

    const afterSingle = sim.handleCommand({ type: "STEP_SINGLE_CYCLE" });
    expect(afterSingle.agc.registers.cycles).toBeGreaterThan(cyclesBefore);
    expect(afterSingle.agc.registers.cycles - cyclesBefore).toBeLessThanOrEqual(8);
    expect(afterSingle.agc.trace.length).toBeGreaterThan(0);

    // LPD redesignation via HANDRUPT + Channel 0o31 shifts target West (negative East) and North
    const afterLpd = sim.handleCommand({
      type: "REDESIGNATE_LPD",
      downrangeClicks: 2,
      crossrangeClicks: 1,
    });
    expect(afterLpd.klumpp.redesignationOffsetEnuM[0]).toBe(-50);
    expect(afterLpd.klumpp.redesignationOffsetEnuM[1]).toBe(20);

    // 3-digit DSKY entry lights OPR ERR without corrupting VERB; PRO acknowledges/clears it
    for (const key of ["VERB", "1", "6", "9"] as const) {
      sim.handleCommand({ type: "DSKY_KEY", key });
    }
    expect(sim.getSnapshot().agc.dsky.verb).toBe("16");
    expect(sim.getSnapshot().agc.dsky.lamps.oprErr).toBe(true);
    const afterPro = sim.handleCommand({ type: "DSKY_KEY", key: "PRO" });
    expect(afterPro.agc.dsky.lamps.oprErr).toBe(false);

    // V37E flashes VERB/NOUN awaiting program; PRO acknowledges flash
    for (const key of ["VERB", "3", "7", "ENTR"] as const) {
      sim.handleCommand({ type: "DSKY_KEY", key });
    }
    expect(sim.getSnapshot().agc.dsky.verbNounFlash).toBe(true);
    expect(sim.handleCommand({ type: "DSKY_KEY", key: "PRO" }).agc.dsky.verbNounFlash).toBe(false);

    // DSKY V37E 66E switches active program from 64 -> 66
    for (const key of ["VERB", "3", "7", "ENTR", "6", "6", "ENTR"] as const) {
      sim.handleCommand({ type: "DSKY_KEY", key });
    }
    const afterV37 = sim.getSnapshot();
    expect(afterV37.phase).toBe("P66_TERMINAL");
    expect(afterV37.klumpp.program).toBe(66);
    expect(afterV37.agc.dsky.prog).toBe("66");

    // Switch to P66_ROD strictly via Channel 0o30: SERVICER seeds ROD_VR_CMD from onboard NAV_VR,
    // and HANDRUPT ROD_CLICK shifts klumpp.targetVelEnuMps[2] cleanly!
    sim.handleCommand({ type: "SET_CONTROL_MODE", mode: "P66_ROD" });
    const afterModeTick = sim.step(0.25);
    expect(afterModeTick.controlMode).toBe("P66_ROD");
    const vrBefore = afterModeTick.klumpp.targetVelEnuMps[2];
    sim.handleCommand({ type: "ROD_CLICK", deltaClicks: -2 });
    const afterRodTick = sim.step(0.25);
    expect(afterRodTick.klumpp.targetVelEnuMps[2]).toBeLessThan(vrBefore - 0.5);

    // ENGINE_STOP cuts DPS throttle & ignition cleanly via Channel 0o30 -> P68_LANDED
    sim.handleCommand({ type: "ENGINE_STOP" });
    const afterStop = sim.step(0.3);
    expect(afterStop.phase).toBe("P68_LANDED");
    expect(afterStop.vehicle.dps.ignited).toBe(false);
    expect(afterStop.vehicle.dps.throttleCmd).toBe(0);
  });

  it("flies full PDI_FULL (15.24 km alt, 480 km uprange, 1,695 m/s) autonomously to LANDED_NOMINAL", () => {
    const { finalSnap, phasesSeen } = flyScenarioToLanding("PDI_FULL", 850, 0.05);
    const v = finalSnap.vehicle;

    expect(phasesSeen.has("P63_BRAKING")).toBe(true);
    expect(phasesSeen.has("P64_APPROACH")).toBe(true);
    expect(phasesSeen.has("P65_AUTO_LAND")).toBe(true);
    expect(v.touchdownStatus).toBe("LANDED_NOMINAL");
    expect(Math.abs(v.touchdownVerticalSpeedMps ?? 99)).toBeLessThanOrEqual(3.0);
    expect(v.touchdownHorizontalSpeedMps ?? 99).toBeLessThanOrEqual(1.2);
    expect(v.touchdownTiltDeg ?? 99).toBeLessThanOrEqual(12.0);
    expect(v.propellant.dpsPropellantTotalKg).toBeGreaterThan(0);
    expect(v.dps.ignited).toBe(false);
    // Survived historical 1202 & 1201 alarms autonomously during full PDI descent!
    expect(finalSnap.agc.restartCount).toBeGreaterThanOrEqual(2);
    // Landed near Tranquility Base
    expect(Math.hypot(v.positionEnuM[0], v.positionEnuM[1])).toBeLessThan(1_000);
  }, 60_000);
});
