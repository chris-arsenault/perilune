import { describe, expect, it } from "vitest";
import { flyScenarioToLanding } from "./flight.test-helper";
import { MissionSimulation } from "./missionSimulation";

describe("Executive overflow in flight", () => {
  it("overflows under radar load in ALARM_1202, clears via KEY_REL or RSET, and still lands", async () => {
    const sim = new MissionSimulation("ALARM_1202");

    // Step 3.5 seconds (t = 317 -> 320.5 s) into the radar burst that starts at t = 318.8 s
    let snap = sim.getSnapshot();
    for (let i = 0; i < 70; i++) {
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

    // Overload the AGC twice during FINAL_HOVER, clear via RSET, and prove nominal landing
    const recoverySim = new MissionSimulation("FINAL_HOVER");
    recoverySim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" }); // no scripted crew
    recoverySim.handleCommand({ type: "SET_CONTROL_MODE", mode: "PGNS_AUTO" });
    recoverySim.step(2.0);
    recoverySim.handleCommand({ type: "INJECT_RR_OVERLOAD" });
    let rSnap = recoverySim.step(3);
    expect(rSnap.agc.lastAlarmCode).toBe(0o1202);
    expect(rSnap.agc.restartCount).toBeGreaterThanOrEqual(1);
    rSnap = recoverySim.handleCommand({ type: "DSKY_KEY", key: "RSET" });
    expect(rSnap.agc.lastAlarmCode).toBeNull();
    expect(rSnap.agc.dsky.lamps.prog).toBe(false);

    // Verify recurring same-code 0o1202 alarm increments alarmCount & restarts
    const countBefore = rSnap.agc.dsky.alarmCount;
    recoverySim.handleCommand({ type: "INJECT_RR_OVERLOAD" });
    rSnap = recoverySim.step(3);
    expect(rSnap.agc.lastAlarmCode).toBe(0o1202);
    expect(rSnap.agc.dsky.alarmCount).toBeGreaterThan(countBefore);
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
  }, 45_000);

  it("flies ALARM_1202 all the way to LANDED_NOMINAL", async () => {
    const alarmFull = await flyScenarioToLanding("ALARM_1202", 520, 0.128);
    expect(alarmFull.finalSnap.vehicle.touchdownStatus).toBe("LANDED_NOMINAL");
    expect(alarmFull.finalSnap.agc.restartCount).toBeGreaterThanOrEqual(2);
    expect(alarmFull.minEastM).toBeGreaterThan(-600);
    expect(alarmFull.finalSnap.vehicle.propellant.dpsPropellantTotalKg).toBeGreaterThan(0);
  }, 60_000);
});
