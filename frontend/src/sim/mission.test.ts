import { describe, expect, it } from "vitest";
import type { ObservatorySnapshot, SimScenarioPreset } from "../contracts";
import { FIXED_TICK_SEC, MissionSimulation } from "./missionSimulation";

/**
 * Fly a scenario closed-loop strictly under Block II AGC opcode control until
 * settled touchdown or timeout, returning the final snapshot and peak telemetry.
 */
async function flyScenarioToLanding(
  preset: SimScenarioPreset,
  maxFlightSec: number,
  stepSec = 0.05
): Promise<{
  sim: MissionSimulation;
  finalSnap: ObservatorySnapshot;
  phasesSeen: Set<string>;
  elapsedFlightSec: number;
  touchdownTimeSec: number | null;
  touchdownPosEnuM: readonly [number, number, number] | null;
  minEastM: number;
  maxPitchDuringPitchoverDeg: number;
  maxPredictedBackwardStepM: number;
}> {
  const sim = new MissionSimulation(preset);
  const phasesSeen = new Set<string>();
  let snap = sim.getSnapshot();
  phasesSeen.add(snap.phase);

  const startTime = snap.simTimeSec;
  let settledExtraSec = 0;
  let touchdownTimeSec: number | null = null;
  let touchdownPosEnuM: readonly [number, number, number] | null = null;
  let minEastM = snap.vehicle.positionEnuM[0];
  let maxPitchDuringPitchoverDeg = -Infinity;
  let maxPredictedBackwardStepM = 0;
  const yieldStride = Math.max(20, Math.round(15 / stepSec));
  let iter = 0;

  while (snap.simTimeSec - startTime < maxFlightSec) {
    snap = sim.step(stepSec);
    phasesSeen.add(snap.phase);

    const v = snap.vehicle;
    if (v.positionEnuM[0] < minEastM) {
      minEastM = v.positionEnuM[0];
    }
    if (v.missionTimeSec >= 490 && v.missionTimeSec <= 550) {
      const pitchDeg = sim.getAgcNavStateDebug().pitchDeg;
      if (pitchDeg > maxPitchDuringPitchoverDeg) {
        maxPitchDuringPitchoverDeg = pitchDeg;
      }
    }
    if (
      (snap.phase === "P63_BRAKING" || snap.phase === "P64_APPROACH") &&
      v.positionEnuM[0] > snap.klumpp.targetPosEnuM[0] + 10
    ) {
      const pts = snap.predictedTrajectoryEnuM;
      for (let k = 1; k < pts.length; k++) {
        const back = pts[k][0] - pts[k - 1][0];
        if (back > maxPredictedBackwardStepM) {
          maxPredictedBackwardStepM = back;
        }
      }
    }

    if (v.touchdownStatus === "CRASHED" || v.touchdownStatus === "ABORTED") {
      break;
    }
    if (v.touchdownStatus === "LANDED_NOMINAL" || v.touchdownStatus === "LANDED_HARD") {
      if (touchdownTimeSec === null) {
        touchdownTimeSec = v.missionTimeSec;
        touchdownPosEnuM = v.positionEnuM;
      }
      settledExtraSec += stepSec;
      if (settledExtraSec >= 0.5) {
        break;
      }
    }

    iter += 1;
    if (iter % yieldStride === 0) {
      await new Promise((resolve) => {
        setTimeout(resolve, 0);
      });
    }
  }

  return {
    sim,
    finalSnap: snap,
    phasesSeen,
    elapsedFlightSec: snap.simTimeSec - startTime,
    touchdownTimeSec,
    touchdownPosEnuM,
    minEastM,
    maxPitchDuringPitchoverDeg,
    maxPredictedBackwardStepM,
  };
}

describe("Closed-loop Block II AGC <-> 6-DOF Eagle Flight Proofs", () => {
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

  it("handles genuine AGC 0o1202 Executive Overflow in ALARM_1202, clears via KEY_REL, and lands cleanly", async () => {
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

    // Also prove ALARM_1202 preset itself flies autonomously all the way to LANDED_NOMINAL
    const alarmFull = await flyScenarioToLanding("ALARM_1202", 520, 0.128);
    expect(alarmFull.finalSnap.vehicle.touchdownStatus).toBe("LANDED_NOMINAL");
    expect(alarmFull.finalSnap.agc.restartCount).toBeGreaterThanOrEqual(2);
    expect(alarmFull.minEastM).toBeGreaterThan(-600);
    expect(alarmFull.finalSnap.vehicle.propellant.dpsPropellantTotalKg).toBeGreaterThan(0);
  }, 45_000);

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

  it("implements adaptive AUTO time warp across mission phases and switches cleanly to manual scale", () => {
    const sim = new MissionSimulation("PDI_FULL");
    const initSnap = sim.getSnapshot();
    expect(initSnap.autoTimeScale).toBe(true);
    expect(initSnap.timeScale).toBe(8); // Quiet P63 Braking cruise at PDI

    // Evaluate computeAutoTimeScale across all key Apollo 11 mission windows
    const baseVeh = initSnap.vehicle;
    expect(
      sim.computeAutoTimeScale(
        { ...baseVeh, missionTimeSec: 120, altitudeM: 14_500 },
        "P63_BRAKING",
        null
      )
    ).toBe(8);
    expect(
      sim.computeAutoTimeScale(
        { ...baseVeh, missionTimeSec: 255, altitudeM: 12_000 },
        "P63_BRAKING",
        null
      )
    ).toBe(3);
    expect(
      sim.computeAutoTimeScale(
        { ...baseVeh, missionTimeSec: 320, altitudeM: 10_200 },
        "P63_BRAKING",
        null
      )
    ).toBe(1);
    expect(
      sim.computeAutoTimeScale(
        { ...baseVeh, missionTimeSec: 100, altitudeM: 14_500 },
        "P63_BRAKING",
        0o1202
      )
    ).toBe(1);
    expect(
      sim.computeAutoTimeScale(
        { ...baseVeh, missionTimeSec: 400, altitudeM: 7_100 },
        "P63_BRAKING",
        null
      )
    ).toBe(8);
    expect(
      sim.computeAutoTimeScale(
        { ...baseVeh, missionTimeSec: 485, altitudeM: 3_400 },
        "P63_BRAKING",
        null
      )
    ).toBe(3);
    expect(
      sim.computeAutoTimeScale(
        { ...baseVeh, missionTimeSec: 510, altitudeM: 2_500 },
        "P64_APPROACH",
        null
      )
    ).toBe(1.5);
    expect(
      sim.computeAutoTimeScale(
        { ...baseVeh, missionTimeSec: 540, altitudeM: 1_800 },
        "P64_APPROACH",
        null
      )
    ).toBe(2);
    expect(
      sim.computeAutoTimeScale(
        { ...baseVeh, missionTimeSec: 552, altitudeM: 1_500 },
        "P64_APPROACH",
        null
      )
    ).toBe(1);
    expect(
      sim.computeAutoTimeScale(
        { ...baseVeh, missionTimeSec: 585, altitudeM: 950 },
        "P64_APPROACH",
        null
      )
    ).toBe(1);
    expect(
      sim.computeAutoTimeScale(
        { ...baseVeh, missionTimeSec: 630, altitudeM: 220 },
        "P65_AUTO_LAND",
        null
      )
    ).toBe(1);
    expect(
      sim.computeAutoTimeScale(
        { ...baseVeh, missionTimeSec: 700, altitudeM: 3 },
        "P68_LANDED",
        null
      )
    ).toBe(1);

    // Near-ground & alarm presets naturally start at 1x under AUTO
    expect(new MissionSimulation("ALARM_1202").getSnapshot().timeScale).toBe(1);
    expect(new MissionSimulation("LOW_GATE_P66").getSnapshot().timeScale).toBe(1);
    expect(new MissionSimulation("FINAL_HOVER").getSnapshot().timeScale).toBe(1);

    // Active injected alarm immediately drops AUTO scale to 1x
    const afterAlarm = sim.handleCommand({ type: "INJECT_ALARM", code: 0o1202 });
    expect(afterAlarm.autoTimeScale).toBe(true);
    expect(afterAlarm.timeScale).toBe(1);

    // Manual SET_TIME_SCALE disables AUTO and locks manual multiplier across steps
    const manualSnap = sim.handleCommand({ type: "SET_TIME_SCALE", timeScale: 4 });
    expect(manualSnap.autoTimeScale).toBe(false);
    expect(manualSnap.timeScale).toBe(4);
    expect(sim.step(0.1).timeScale).toBe(4);

    // SET_AUTO_TIME_SCALE(true) re-enables AUTO and immediately recomputes scale
    sim.handleCommand({ type: "LOAD_PRESET", preset: "PDI_FULL" });
    expect(sim.getSnapshot().autoTimeScale).toBe(false);
    const reAuto = sim.handleCommand({ type: "SET_AUTO_TIME_SCALE", enabled: true });
    expect(reAuto.autoTimeScale).toBe(true);
    expect(reAuto.timeScale).toBe(8);

    // INIT always restores autoTimeScale = true
    sim.handleCommand({ type: "SET_TIME_SCALE", timeScale: 2 });
    const reInit = sim.handleCommand({ type: "INIT", preset: "PDI_FULL" });
    expect(reInit.autoTimeScale).toBe(true);
    expect(reInit.timeScale).toBe(8);

    // STEP_FRAME with dtSec < FIXED_TICK_SEC still advances at least 1 exact fixed tick
    const tBefore = reInit.simTimeSec;
    const afterFrame = sim.handleCommand({ type: "STEP_FRAME", dtSec: 0.016 });
    expect(afterFrame.simTimeSec - tBefore).toBeCloseTo(FIXED_TICK_SEC, 6);
  });

  it("flies full PDI_FULL identically at 1x (0.016 s), 8x (0.128 s), and 16x (0.256 s) to LANDED_NOMINAL with zero boomerang", async () => {
    const run1x = await flyScenarioToLanding("PDI_FULL", 800, 0.016);
    const run8x = await flyScenarioToLanding("PDI_FULL", 800, 0.128);
    const run16x = await flyScenarioToLanding("PDI_FULL", 800, 0.256);

    for (const run of [run1x, run8x, run16x]) {
      const v = run.finalSnap.vehicle;
      expect(run.phasesSeen.has("P63_BRAKING")).toBe(true);
      expect(run.phasesSeen.has("P64_APPROACH")).toBe(true);
      expect(run.phasesSeen.has("P65_AUTO_LAND")).toBe(true);
      expect(v.touchdownStatus).toBe("LANDED_NOMINAL");
      expect(Math.abs(v.touchdownVerticalSpeedMps ?? 99)).toBeLessThanOrEqual(3.0);
      expect(v.touchdownHorizontalSpeedMps ?? 99).toBeLessThanOrEqual(1.2);
      expect(v.touchdownTiltDeg ?? 99).toBeLessThanOrEqual(12.0);
      expect(v.propellant.dpsPropellantTotalKg).toBeGreaterThan(750);
      expect(v.dps.ignited).toBe(false);
      // Survived historical 1202 & 1201 alarms autonomously during full PDI descent!
      expect(run.finalSnap.agc.restartCount).toBeGreaterThanOrEqual(2);
      // No boomerang overshoot & no High Gate pitchover tumble past vertical!
      expect(run.minEastM).toBeGreaterThan(-600);
      expect(run.maxPitchDuringPitchoverDeg).toBeLessThan(0);
      expect(run.maxPredictedBackwardStepM).toBeLessThan(1.0);
      // Tight inertial + radar navigation accuracy: landed within < 75 m of Tranquility Base (0, 0)
      expect(Math.hypot(v.positionEnuM[0], v.positionEnuM[1])).toBeLessThan(75);
      const nav = run.sim.getAgcNavStateDebug();
      expect(
        Math.hypot(nav.posEnuM[0] - v.positionEnuM[0], nav.posEnuM[1] - v.positionEnuM[1])
      ).toBeLessThan(50);
    }

    // Strict fixed-timestep determinism proof across 1x, 8x, and 16x:
    expect(run1x.touchdownTimeSec).not.toBeNull();
    expect(run8x.touchdownTimeSec).not.toBeNull();
    expect(run16x.touchdownTimeSec).not.toBeNull();
    expect(run1x.touchdownPosEnuM).not.toBeNull();
    expect(run8x.touchdownPosEnuM).not.toBeNull();
    expect(run16x.touchdownPosEnuM).not.toBeNull();

    expect(Math.abs((run1x.touchdownTimeSec ?? 0) - (run8x.touchdownTimeSec ?? 0))).toBeLessThan(
      0.2
    );
    expect(Math.abs((run1x.touchdownTimeSec ?? 0) - (run16x.touchdownTimeSec ?? 0))).toBeLessThan(
      0.3
    );

    const pos1 = run1x.touchdownPosEnuM!;
    const pos8 = run8x.touchdownPosEnuM!;
    const pos16 = run16x.touchdownPosEnuM!;
    expect(Math.hypot(pos1[0] - pos8[0], pos1[1] - pos8[1])).toBeLessThan(2.0);
    expect(Math.hypot(pos1[0] - pos16[0], pos1[1] - pos16[1])).toBeLessThan(2.0);
    expect(
      Math.abs(
        (run1x.finalSnap.vehicle.touchdownVerticalSpeedMps ?? 0) -
          (run8x.finalSnap.vehicle.touchdownVerticalSpeedMps ?? 0)
      )
    ).toBeLessThan(0.05);
    expect(
      Math.abs(
        run1x.finalSnap.vehicle.propellant.dpsPropellantTotalKg -
          run8x.finalSnap.vehicle.propellant.dpsPropellantTotalKg
      )
    ).toBeLessThan(1.0);
  }, 120_000);
});
