import { describe, expect, it } from "vitest";
import { decodeSigned7, encodeControlModeBits } from "./agcInterfaceBase";
import { FlightRecorder } from "./flightRecorder";
import { FIXED_TICK_SEC, MissionSimulation } from "./missionSimulation";
import { createStageController, listRegisteredStages } from "./stageDirector";
import { computeAutoTimeScale, computeContinuousAutoTimeScale } from "./timeWarp";

describe("MissionSimulation commands and time warp", () => {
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
      computeAutoTimeScale(
        { ...baseVeh, missionTimeSec: 120, altitudeM: 14_500 },
        "P63_BRAKING",
        null
      )
    ).toBe(8);
    expect(
      computeAutoTimeScale(
        { ...baseVeh, missionTimeSec: 255, altitudeM: 12_000 },
        "P63_BRAKING",
        null
      )
    ).toBe(3);
    expect(
      computeAutoTimeScale(
        { ...baseVeh, missionTimeSec: 320, altitudeM: 10_200 },
        "P63_BRAKING",
        null
      )
    ).toBe(1);
    expect(
      computeAutoTimeScale(
        { ...baseVeh, missionTimeSec: 100, altitudeM: 14_500 },
        "P63_BRAKING",
        0o1202
      )
    ).toBe(1);
    expect(
      computeAutoTimeScale(
        { ...baseVeh, missionTimeSec: 400, altitudeM: 7_100 },
        "P63_BRAKING",
        null
      )
    ).toBe(8);
    expect(
      computeAutoTimeScale(
        { ...baseVeh, missionTimeSec: 485, altitudeM: 3_400 },
        "P63_BRAKING",
        null
      )
    ).toBe(3);
    expect(
      computeAutoTimeScale(
        { ...baseVeh, missionTimeSec: 510, altitudeM: 2_500 },
        "P64_APPROACH",
        null
      )
    ).toBe(1.5);
    expect(
      computeAutoTimeScale(
        { ...baseVeh, missionTimeSec: 540, altitudeM: 1_800 },
        "P64_APPROACH",
        null
      )
    ).toBe(2);
    expect(
      computeAutoTimeScale(
        { ...baseVeh, missionTimeSec: 552, altitudeM: 1_500 },
        "P64_APPROACH",
        null
      )
    ).toBe(1);
    expect(
      computeAutoTimeScale(
        { ...baseVeh, missionTimeSec: 585, altitudeM: 950 },
        "P64_APPROACH",
        null
      )
    ).toBe(1);
    expect(
      computeAutoTimeScale(
        { ...baseVeh, missionTimeSec: 630, altitudeM: 220 },
        "P65_AUTO_LAND",
        null
      )
    ).toBe(1);
    expect(
      computeAutoTimeScale({ ...baseVeh, missionTimeSec: 700, altitudeM: 3 }, "P68_LANDED", null)
    ).toBe(1);

    // Near-ground & alarm presets naturally start at 1x under AUTO
    expect(new MissionSimulation("ALARM_1202").getSnapshot().timeScale).toBe(1);
    expect(new MissionSimulation("LOW_GATE_P66").getSnapshot().timeScale).toBe(1);
    expect(new MissionSimulation("FINAL_HOVER").getSnapshot().timeScale).toBe(1);

    // A radar overload immediately drops AUTO scale to 1x
    const afterAlarm = sim.handleCommand({ type: "INJECT_RR_OVERLOAD" });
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

  it("lets the scripted crew clear a real 1202 in AUTO and leaves it to the user in MANUAL", () => {
    const fly = (mode: "AUTO" | "MANUAL") => {
      const sim = new MissionSimulation("ALARM_1202");
      if (mode === "MANUAL") {
        for (const key of ["VERB", "1", "6", "NOUN", "6", "8", "ENTR"] as const) {
          sim.handleCommand({ type: "DSKY_KEY", key });
        }
        sim.handleCommand({ type: "SET_OPERATION_MODE", mode });
        sim.handleCommand({ type: "SET_CONTROL_MODE", mode: "PGNS_AUTO" });
      }
      return sim.step(8);
    };

    const auto = fly("AUTO");
    expect(auto.agc.restartCount).toBeGreaterThanOrEqual(1);
    expect(auto.agc.lastAlarmCode).toBeNull();
    expect(auto.crew.lastKeypress).toMatchObject({ key: "KEY_REL", by: "CREW" });

    const manual = fly("MANUAL");
    expect(manual.agc.restartCount).toBeGreaterThanOrEqual(1);
    expect(manual.agc.lastAlarmCode).toBe(0o1202);
    expect(manual.crew.lastKeypress).toMatchObject({ key: "ENTR", by: "USER" });
  }, 20_000);

  it("reports the switching law the flight software runs", () => {
    const { dap } = new MissionSimulation("HIGH_GATE_P64").step(0.5);
    expect(dap.pitch.deadbandDeg).toBeCloseTo(0.4, 1);
    expect(dap.pitch.rateLimitDegPerSec).toBeCloseTo(8, 0);
    expect(dap.pitch.switchLinearSec).toBeCloseTo(0.5, 2);
    expect(dap.pitch.switchQuadSec2PerDeg).toBeCloseTo(0.303, 2);
  });

  it("keeps the person at the controls when a preset is loaded in MANUAL", () => {
    const sim = new MissionSimulation("FINAL_HOVER");
    sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    const snap = sim.handleCommand({ type: "LOAD_PRESET", preset: "LOW_GATE_P66" });
    expect(snap.crew.operationMode).toBe("MANUAL");
    expect(snap.controlMode).toBe("P66_ROD");

    const held = sim.handleCommand({ type: "SET_MANUAL_INPUT", input: { pitchRateCmd: 0.5 } });
    expect(held.crew.stick.pitch).toBe(0.5);
  });

  it("instantiates all 5 Apollo 11 stages via StageDirector with populated stage metadata", () => {
    const stages = listRegisteredStages();
    expect(stages.map((s) => s.id)).toContain("POWERED_DESCENT");
    expect(stages.map((s) => s.id)).toContain("LAUNCH_TLI");
    expect(stages.map((s) => s.id)).toContain("CISLUNAR_LOI");
    expect(stages.map((s) => s.id)).toContain("LUNAR_ASCENT_RENDEZVOUS");
    expect(stages.map((s) => s.id)).toContain("TEI_REENTRY_SPLASHDOWN");
    expect(stages).toHaveLength(5);

    const controller = createStageController("POWERED_DESCENT", "FINAL_HOVER");
    expect(controller.stage.id).toBe("POWERED_DESCENT");
    expect(controller.stage.primaryBody).toBe("MOON");
    expect(controller.stage.flightComputer).toBe("LGC_LUMINARY");
    expect(controller.terrainMeta).not.toBeNull();

    const snap = controller.getSnapshot();
    expect(snap.stage.id).toBe("POWERED_DESCENT");
    expect(snap.companionBodies).toEqual([]);

    const launchCtrl = createStageController("LAUNCH_TLI", "LAUNCH_FULL");
    expect(launchCtrl.stage.id).toBe("LAUNCH_TLI");
    expect(launchCtrl.stage.primaryBody).toBe("EARTH");
    expect(launchCtrl.stage.flightComputer).toBe("LVDC");
    expect(launchCtrl.terrainMeta).not.toBeNull();
    expect(launchCtrl.getSnapshot().launch?.activeStage).toBe(1);
    expect(launchCtrl.getSnapshot().mission?.continuousMission).toBe(true);

    const cislunarCtrl = createStageController("CISLUNAR_LOI", "TLI_FULL");
    expect(cislunarCtrl.stage.id).toBe("CISLUNAR_LOI");
    expect(cislunarCtrl.stage.primaryBody).toBe("EARTH");
    expect(cislunarCtrl.stage.flightComputer).toBe("CMC_COLOSSUS");
    expect(cislunarCtrl.stage.maxTimeScale).toBe(4096);
    expect(cislunarCtrl.terrainMeta).not.toBeNull();
    expect(cislunarCtrl.getSnapshot().cislunar?.stackConfig).toBe("SIVB_STACK");

    // Default arguments align with DEFAULT_STAGE_ID ("LAUNCH_TLI") and its default FULL_MISSION preset
    const defaultCtrl = createStageController();
    expect(defaultCtrl.stage.id).toBe("LAUNCH_TLI");
    expect(defaultCtrl.terrainMeta).not.toBeNull();
    expect(defaultCtrl.getSnapshot().launch?.activeStage).toBe(1);
    expect(defaultCtrl.getSnapshot().mission?.activeLeg).toBe("LAUNCH");

    const ascentCtrl = createStageController("LUNAR_ASCENT_RENDEZVOUS", "ASCENT_FULL");
    expect(ascentCtrl.stage.id).toBe("LUNAR_ASCENT_RENDEZVOUS");
    expect(ascentCtrl.stage.primaryBody).toBe("MOON");
    expect(ascentCtrl.stage.flightComputer).toBe("LGC_LUMINARY");
    expect(ascentCtrl.stage.maxTimeScale).toBe(1_024);
    expect(ascentCtrl.terrainMeta).not.toBeNull();
    expect(ascentCtrl.getSnapshot().ascent).toBeDefined();
    expect(ascentCtrl.getSnapshot().vehicle.dps.ignited).toBe(false);
    expect(ascentCtrl.getSnapshot().mission?.activeLeg).toBe("ASCENT");

    const reentryCtrl = createStageController("TEI_REENTRY_SPLASHDOWN", "TEI_FULL");
    expect(reentryCtrl.stage.id).toBe("TEI_REENTRY_SPLASHDOWN");
    expect(reentryCtrl.stage.primaryBody).toBe("EARTH");
    expect(reentryCtrl.stage.flightComputer).toBe("CMC_COLOSSUS");
    expect(reentryCtrl.stage.maxTimeScale).toBe(4096);
    expect(reentryCtrl.terrainMeta).not.toBeNull();
    const teiSnap = reentryCtrl.getSnapshot();
    expect(teiSnap.reentry).toBeDefined();
    expect(teiSnap.cislunar).toBeDefined();
    expect(teiSnap.vehicle.dps.ignited).toBe(false);
    expect(teiSnap.mission?.activeLeg).toBe("RETURN");
    // Stage 5 ECI populates 16-jet SM-RCS before SM jettison and 12-jet CM-RCS after SM jettison
    expect(teiSnap.vehicle.rcsJets).toHaveLength(16);
    expect(teiSnap.vehicle.rcsJets[0]?.id).toMatch(/^SM-Q1-/);

    const smJettCtrl = createStageController("TEI_REENTRY_SPLASHDOWN", "SM_JETTISON");
    smJettCtrl.handleCommand({ type: "SET_PAUSED", paused: false });
    let smJettSnap = smJettCtrl.getSnapshot();
    // The crew separates at the time on the PAD, a little over a minute from here.
    for (let i = 0; i < 200 && !smJettSnap.reentry?.smJettisoned; i++) {
      smJettSnap = smJettCtrl.step(0.5);
    }
    expect(smJettSnap.reentry?.smJettisoned).toBe(true);
    expect(smJettSnap.vehicle.rcsJets).toHaveLength(12);
    expect(smJettSnap.vehicle.rcsJets[0]?.id).toMatch(/^CM-/);
  });

  it("drops old keystrokes before milestones when the event log is full", () => {
    const rec = new FlightRecorder({ maxEvents: 4 });
    rec.addEvent(1, "PHASE", "info", "SECO-2", "");
    for (let i = 0; i < 20; i++) rec.addEvent(2 + i, "DSKY", "info", `Key ${i}`, "");
    expect(rec.getEvents().map((e) => e.title)).toEqual(["SECO-2", "Key 17", "Key 18", "Key 19"]);
  });

  it("enforces bounded event ring buffer and 2x trajectory compaction in FlightRecorder", () => {
    const rec = new FlightRecorder({
      idPrefix: "test-evt",
      maxEvents: 3,
      maxHistoryPoints: 4,
      minSpacingFn: (pos) => (pos[2] < 100 ? 5 : 50),
    });
    rec.reset([0, 0, 0]);
    for (let i = 1; i <= 5; i++) {
      rec.addEvent(i * 10, "PHASE", "info", `Event ${i}`, `Detail ${i}`);
    }
    const events = rec.getEvents();
    expect(events).toHaveLength(3);
    expect(events.map((e) => e.id)).toEqual(["test-evt-3", "test-evt-4", "test-evt-5"]);

    // Below minSpacing (5 m at z < 100) is ignored; >= 5 m is appended and triggers 2x compaction past 4
    rec.recordPosition([2, 0, 0]);
    expect(rec.getTrajectoryHistory()).toHaveLength(1);
    rec.recordPosition([10, 0, 0]);
    rec.recordPosition([20, 0, 0]);
    rec.recordPosition([30, 0, 0]);
    expect(rec.getTrajectoryHistory()).toHaveLength(4);
    rec.recordPosition([40, 0, 0]);
    // 5 points compacted by stride 2 (indices 0, 2, 4) + latest point -> 4 points
    const history = rec.getTrajectoryHistory();
    expect(history.length).toBeLessThanOrEqual(4);
    expect(history[0]).toEqual([0, 0, 0]);
    expect(history[history.length - 1]).toEqual([40, 0, 0]);
  });

  it("decodes 7-bit signed hardware channel fields and encodes 2-bit control mode codes", () => {
    expect(decodeSigned7(0)).toBe(0);
    expect(decodeSigned7(63)).toBe(63);
    expect(decodeSigned7(64)).toBe(-64);
    expect(decodeSigned7(127)).toBe(-1);
    expect(decodeSigned7(0x1ff)).toBe(-1);

    expect(encodeControlModeBits("PGNS_AUTO")).toBe(0);
    expect(encodeControlModeBits("PGNS_ATT_HOLD")).toBe(1);
    expect(encodeControlModeBits("P66_ROD")).toBe(2);
    expect(encodeControlModeBits("MANUAL_DIRECT")).toBe(3);
  });

  it("ramps EPO coast auto time warp smoothly 1x (8 s hold) -> 8x -> 32x -> 64x cap after Handoff 1", () => {
    // 1. Direct policy verification across epoCoastElapsedSec even when missionTimeSec ~ 720 s
    const baseVeh = new MissionSimulation("FINAL_HOVER").getSnapshot().vehicle;
    const epoVeh = { ...baseVeh, missionTimeSec: 720 };
    const evalWarp = (epoCoastElapsedSec: number, timeToNextEventSec = 4_800): number =>
      computeContinuousAutoTimeScale({
        activeLeg: "CISLUNAR",
        vehicle: epoVeh,
        phase: "EARTH_ORBIT",
        alarmCode: null,
        epoCoastElapsedSec,
        timeToNextEventSec,
      });

    expect(evalWarp(0)).toBe(1);
    expect(evalWarp(7.5)).toBe(1);
    expect(evalWarp(8.5)).toBe(8);
    expect(evalWarp(23.5)).toBe(8);
    expect(evalWarp(24.5)).toBe(32);
    expect(evalWarp(119.5)).toBe(32);
    expect(evalWarp(125)).toBe(64);
    // Deceleration approaching TLI ignition
    expect(evalWarp(2_000, 500)).toBe(32);
    expect(evalWarp(2_000, 150)).toBe(8);
    expect(evalWarp(2_000, 40)).toBe(1);

    // 2. End-to-end UnifiedMissionSimulation Handoff 1 (ORBIT_INSERT -> EPO_COAST) verification:
    //    must start EPO coast at 1x (NEVER jumping to 64x or 256x on frame 1!) and ramp cleanly.
    const ctrl = createStageController("LAUNCH_TLI", "ORBIT_INSERT");
    ctrl.handleCommand({ type: "SET_PAUSED", paused: false });
    let snap = ctrl.getSnapshot();
    for (let i = 0; i < 600 && snap.mission?.activeLeg !== "CISLUNAR"; i++) {
      snap = ctrl.step(0.5);
    }
    expect(snap.mission?.activeLeg).toBe("CISLUNAR");
    expect(snap.phase).toBe("EARTH_ORBIT");
    // Frame 1 right after Handoff 1 holds 1x (never 64x or 256x!)
    expect(snap.timeScale).toBe(1);

    // Still 1x at ~5 s into EPO coast
    for (let i = 0; i < 10; i++) {
      snap = ctrl.step(0.5);
    }
    expect(snap.phase).toBe("EARTH_ORBIT");
    expect(snap.timeScale).toBe(1);

    // Past 8 s hold -> ramps to 8x
    for (let i = 0; i < 10; i++) {
      snap = ctrl.step(0.5);
    }
    expect(snap.timeScale).toBe(8);

    // Past 24 s -> ramps to 32x
    for (let i = 0; i < 32; i++) {
      snap = ctrl.step(0.5);
    }
    expect(snap.timeScale).toBe(32);

    // Past 120 s -> caps cleanly at 64x (never 256x!)
    for (let i = 0; i < 10; i++) {
      snap = ctrl.step(12);
    }
    expect(snap.timeScale).toBe(64);
  }, 30_000);
});
