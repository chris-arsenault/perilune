import { describe, expect, it } from "vitest";
import type { ReentryScenarioPreset } from "../contracts";
import { createStageController } from "./stageDirector";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

describe("Apollo 11 Stage 5: Trans-Earth Injection (TEI), Atmospheric Reentry & Pacific Splashdown", () => {
  it("flies TEI_FULL completely hands-off in AUTO from lunar orbit through LM_JETTISON, real finite-thrust TEI_BURN, 60h TRANSEARTH_COAST, MCC_RETURN_BURN, SM_JETTISON, Entry Interface Handoff, ENTRY_PLASMA (G-load, AVCOAT > 2200 K, S-band blackout), DROGUE_DEPLOY, MAIN_CHUTES, and Pacific SPLASHDOWN with live CMC P40->P61->P62->P63->P64->P67 DSKY", async () => {
    const sim = new UnifiedMissionSimulation("TEI_FULL");
    let snap = sim.getSnapshot();

    expect(snap.stage.id).toBe("TEI_REENTRY_SPLASHDOWN");
    expect(snap.stage.frame.id).toBe("EARTH_INERTIAL");
    expect(snap.stage.maxTimeScale).toBe(4096);
    expect(snap.phase).toBe("LM_JETTISON");
    expect(snap.reentry).toBeDefined();
    expect(snap.cislunar).toBeDefined();
    expect(snap.vehicle.dps.ignited).toBe(false);
    expect(snap.mission!.activeLeg).toBe("RETURN");
    expect(snap.mission!.handoffCount).toBe(0);
    expect(snap.mission!.teiWindowSec).not.toBeNull();
    expect(snap.mission!.teiWindowSec!).toBeGreaterThan(480_000);
    expect(snap.companionBodies?.some((b) => b.id === "lm-ascent-jettisoned")).toBe(true);

    const initialSpsKg = snap.mission!.propellants.spsPropKg;
    const plannedTeiDvMps = snap.reentry!.teiVgoMps;
    let prevSpsKg = initialSpsKg;
    let prevGetSec = snap.mission!.missionElapsedSec;
    let prevPhase = snap.phase;
    let cmcTeiDvAtCutoffMps: number | null = null;
    let sawPostTeiP00N62 = false;

    let sawLmJettisoned = false;
    let sawTeiBurn = false;
    let sawTransearthCoast = false;
    let sawHighWarpCoast = false;
    let sawMccCheck = false;
    let sawSmJettison = false;
    let sawSmCompanion = false;
    let sawEiHandoff = false;
    let sawEntryPlasma = false;
    let sawBlackout = false;
    let sawBlackoutExit = false;
    let sawDrogue = false;
    let sawMainChutes = false;
    let sawCrewKeypress = false;
    let peakHeatShieldTempK = 0;
    let peakGLoad = 0;
    const seenDskyProgs = new Set<string>([snap.agc.dsky.prog]);
    const seenDskyNouns = new Set<string>([snap.agc.dsky.noun]);

    const maxIterations = 25_000;
    for (let iter = 0; iter < maxIterations; iter++) {
      const dt =
        snap.stage.frame.id === "EARTH_INERTIAL" && snap.timeScale > 16
          ? Math.min(snap.timeScale * 0.05, 120)
          : 1.0;

      snap = sim.step(dt);

      const r = snap.reentry!;
      const m = snap.mission!;

      // Shared Stage 5 contracts: DPS always idle; monotonic GET; zero SPS propellant refills!
      expect(snap.vehicle.dps.ignited).toBe(false);
      expect(m.activeLeg).toBe("RETURN");
      expect(m.missionElapsedSec).toBeGreaterThanOrEqual(prevGetSec - 1e-6);
      prevGetSec = m.missionElapsedSec;
      expect(m.propellants.spsPropKg).toBeLessThanOrEqual(prevSpsKg + 1e-6);
      prevSpsKg = m.propellants.spsPropKg;

      seenDskyProgs.add(snap.agc.dsky.prog);
      seenDskyNouns.add(snap.agc.dsky.noun);
      if (snap.crew.lastKeypress?.by === "CREW") {
        sawCrewKeypress = true;
      }

      if (r.lmJettisoned) sawLmJettisoned = true;
      if (snap.phase === "TEI_BURN" && r.spsIgnited && r.spsThrustN > 80_000) {
        sawTeiBurn = true;
      }
      if (prevPhase === "TEI_BURN" && snap.phase === "TRANSEARTH_COAST") {
        // Capture CMC PIPA-integrated delta-V on DSKY N40 R3 right at TEI cutoff
        expect(snap.agc.dsky.noun).toBe("40");
        cmcTeiDvAtCutoffMps = Number(snap.agc.dsky.r3.digits);
      }
      if (snap.phase === "TRANSEARTH_COAST") {
        sawTransearthCoast = true;
        expect(snap.cislunar).toBeDefined();
        if (snap.timeScale >= 512) sawHighWarpCoast = true;
        if (snap.agc.dsky.prog === "00" && snap.agc.dsky.noun === "62") {
          sawPostTeiP00N62 = true;
        }
      }
      prevPhase = snap.phase;
      if (snap.phase === "MCC_RETURN_BURN" || m.mccReturnDeltaVMps !== null) {
        sawMccCheck = true;
      }
      if (snap.phase === "SM_JETTISON") {
        sawSmJettison = true;
        if (r.smJettisoned && snap.companionBodies?.some((b) => b.id === "sm-jettisoned")) {
          sawSmCompanion = true;
        }
      }

      if (m.handoffCount === 1 && !sawEiHandoff) {
        sawEiHandoff = true;
        expect(snap.stage.frame.id).toBe("EARTH_RECOVERY_ENU");
        expect(snap.stage.maxTimeScale).toBe(16);
        expect(snap.timeScale).toBeLessThanOrEqual(16);
        expect(snap.cislunar).toBeUndefined();
        expect(r.smJettisoned).toBe(true);
      }

      if (sawEiHandoff) {
        expect(snap.stage.frame.id).toBe("EARTH_RECOVERY_ENU");
        expect(snap.cislunar).toBeUndefined();
        expect(snap.timeScale).toBeLessThanOrEqual(16);
      }

      if (snap.phase === "ENTRY_PLASMA") sawEntryPlasma = true;
      if (r.commBlackout) sawBlackout = true;
      if (sawBlackout && !r.commBlackout) sawBlackoutExit = true;
      if (r.heatShieldTempK > peakHeatShieldTempK) peakHeatShieldTempK = r.heatShieldTempK;
      if (r.gLoad > peakGLoad) peakGLoad = r.gLoad;
      if (r.drogueDeployed) sawDrogue = true;
      if (r.mainChutesDeployed) sawMainChutes = true;

      if (snap.phase === "SPLASHDOWN" && r.splashedDown) {
        // Hold 5 s floating in the Pacific Ocean
        snap = sim.step(5.0);
        break;
      }

      if ((iter + 1) % 30 === 0) {
        await new Promise<void>((resolve) => setTimeout(resolve, 0));
      }
    }

    const finalR = snap.reentry!;
    const finalM = snap.mission!;

    // Complete Stage 5 mission milestones
    expect(sawLmJettisoned).toBe(true);
    expect(sawTeiBurn).toBe(true);
    expect(sawTransearthCoast).toBe(true);
    expect(sawHighWarpCoast).toBe(true);
    expect(sawMccCheck).toBe(true);
    expect(sawSmJettison).toBe(true);
    expect(sawSmCompanion).toBe(true);
    expect(sawEiHandoff).toBe(true);
    expect(sawEntryPlasma).toBe(true);
    expect(sawBlackout).toBe(true);
    expect(sawBlackoutExit).toBe(true);
    expect(sawDrogue).toBe(true);
    expect(sawMainChutes).toBe(true);
    expect(sawCrewKeypress).toBe(true);

    // Real AJ10-137 SPS propellant burned during TEI (~3,500-4,800 kg) & exact PIPA DV integration
    expect(finalM.propellants.spsPropKg).toBeLessThan(initialSpsKg - 3_200);
    expect(finalM.propellants.spsPropKg).toBeGreaterThan(200);
    expect(cmcTeiDvAtCutoffMps).not.toBeNull();
    expect(Math.abs(cmcTeiDvAtCutoffMps! - plannedTeiDvMps)).toBeLessThanOrEqual(2);
    expect(sawPostTeiP00N62).toBe(true);
    expect(finalM.propellants.smJettisoned).toBe(true);
    expect(finalM.handoffCount).toBe(1);

    // Authentic Block II CMC DSKY program & monitor noun progression via AutomatedCrew
    expect(seenDskyProgs.has("40")).toBe(true);
    expect(seenDskyProgs.has("61")).toBe(true);
    expect(seenDskyProgs.has("62")).toBe(true);
    expect(seenDskyProgs.has("63")).toBe(true);
    expect(seenDskyProgs.has("64")).toBe(true);
    expect(seenDskyProgs.has("67")).toBe(true);
    expect(seenDskyNouns.has("40")).toBe(true);
    expect(seenDskyNouns.has("64")).toBe(true);
    expect(seenDskyNouns.has("67")).toBe(true);

    // Entry heating, peak G, AVCOAT ablation & safe Pacific Ocean splashdown near USS Hornet
    expect(peakHeatShieldTempK).toBeGreaterThan(2_200);
    expect(peakGLoad).toBeGreaterThan(3.5);
    expect(peakGLoad).toBeLessThan(12.0);
    expect(finalR.avcoatAblatedKg).toBeGreaterThan(1.0);
    expect(snap.phase).toBe("SPLASHDOWN");
    expect(finalR.splashedDown).toBe(true);
    expect(finalR.splashdownSpeedMps).not.toBeNull();
    expect(finalR.splashdownSpeedMps!).toBeLessThan(11.0);
    // Entry guidance does not reliably reach the ship yet: the log must tell which it was.
    const missKm = Math.round(finalR.rangeToHornetM / 1_000);
    const landing = snap.events.find((e) => e.title.startsWith("SPLASHDOWN"));
    expect(landing?.title).toBe(
      finalR.rangeToHornetM <= 25_000
        ? "SPLASHDOWN — USS HORNET RECOVERY ZONE"
        : `SPLASHDOWN — ${missKm} KM FROM USS HORNET`
    );
    expect(snap.vehicle.dps.ignited).toBe(false);

    // Verify MANUAL & ENGINE_STOP safety during TEI_BURN and ENTRY_INTERFACE
    const stopSim = new UnifiedMissionSimulation("TEI_FULL");
    let stopSnap = stopSim.getSnapshot();
    for (let s = 0; s < 400; s++) {
      stopSnap = stopSim.step(1.0);
      if (stopSnap.phase === "TEI_BURN" && stopSnap.reentry!.spsIgnited) break;
    }
    expect(stopSnap.phase).toBe("TEI_BURN");
    expect(stopSnap.reentry!.spsIgnited).toBe(true);
    stopSim.handleCommand({ type: "ENGINE_STOP" });
    const afterStop = stopSim.step(0.5);
    expect(afterStop.reentry!.spsIgnited).toBe(false);
    expect(afterStop.reentry!.spsThrustN).toBe(0);

    const manualEntrySim = new UnifiedMissionSimulation("ENTRY_INTERFACE");
    manualEntrySim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    manualEntrySim.handleCommand({
      type: "SET_MANUAL_INPUT",
      input: { rollRateCmd: 0.75, pitchRateCmd: 0, yawRateCmd: 0 },
    });
    const manualSnap = manualEntrySim.step(2.0);
    expect(manualSnap.crew.operationMode).toBe("MANUAL");
    expect(manualSnap.crew.stick.roll).toBe(0.75);
    expect(Math.abs(manualSnap.vehicle.angularVelocityBodyRadPerSec[2])).toBeGreaterThan(0.05);
  }, 240_000);

  it("instantiates all 5 Stage 5 presets via StageDirector and flies ENTRY_INTERFACE & CHUTES_SPLASHDOWN cleanly to SPLASHDOWN", async () => {
    const presets: readonly ReentryScenarioPreset[] = [
      "TEI_FULL",
      "TRANSEARTH_COAST",
      "SM_JETTISON",
      "ENTRY_INTERFACE",
      "CHUTES_SPLASHDOWN",
    ];
    for (const preset of presets) {
      const ctrl = createStageController("TEI_REENTRY_SPLASHDOWN", preset);
      const snap = ctrl.getSnapshot();
      expect(snap.stage.id).toBe("TEI_REENTRY_SPLASHDOWN");
      expect(snap.reentry).toBeDefined();
      expect(snap.vehicle.dps.ignited).toBe(false);
      expect(snap.mission!.activeLeg).toBe("RETURN");
      const isEntry = preset === "ENTRY_INTERFACE" || preset === "CHUTES_SPLASHDOWN";
      expect(snap.stage.frame.id).toBe(isEntry ? "EARTH_RECOVERY_ENU" : "EARTH_INERTIAL");
      expect(snap.stage.maxTimeScale).toBe(isEntry ? 16 : 4096);
      if (isEntry) {
        expect(snap.cislunar).toBeUndefined();
      } else {
        expect(snap.cislunar).toBeDefined();
      }
    }

    // Fly ENTRY_INTERFACE hands-off to Pacific SPLASHDOWN
    const entrySim = new UnifiedMissionSimulation("ENTRY_INTERFACE");
    let snap = entrySim.getSnapshot();
    expect(snap.phase).toBe("ENTRY_INTERFACE");
    expect(snap.agc.dsky.prog).toBe("63");
    expect(snap.agc.dsky.noun).toBe("64");

    const seenProgs = new Set<string>([snap.agc.dsky.prog]);
    const seenNouns = new Set<string>([snap.agc.dsky.noun]);
    let maxTempK = 0;
    let sawBlackout = false;

    for (let iter = 0; iter < 1_800; iter++) {
      snap = entrySim.step(1.0);
      const r = snap.reentry!;
      seenProgs.add(snap.agc.dsky.prog);
      seenNouns.add(snap.agc.dsky.noun);
      if (r.heatShieldTempK > maxTempK) maxTempK = r.heatShieldTempK;
      if (r.commBlackout) sawBlackout = true;
      if (snap.phase === "SPLASHDOWN" && r.splashedDown) break;
      if ((iter + 1) % 30 === 0) {
        await new Promise<void>((resolve) => setTimeout(resolve, 0));
      }
    }

    expect(snap.phase).toBe("SPLASHDOWN");
    expect(snap.reentry!.splashedDown).toBe(true);
    expect(snap.reentry!.splashdownSpeedMps!).toBeLessThan(11.0);
    expect(snap.events.some((e) => /KM FROM USS HORNET/.test(e.title))).toBe(true);
    expect(maxTempK).toBeGreaterThan(2_200);
    expect(sawBlackout).toBe(true);
    expect(seenProgs.has("63")).toBe(true);
    expect(seenProgs.has("64")).toBe(true);
    expect(seenProgs.has("67")).toBe(true);
    expect(seenNouns.has("64")).toBe(true);
    expect(seenNouns.has("67")).toBe(true);

    // Fly CHUTES_SPLASHDOWN hands-off to Pacific SPLASHDOWN
    const chuteSim = new UnifiedMissionSimulation("CHUTES_SPLASHDOWN");
    let cSnap = chuteSim.getSnapshot();
    expect(cSnap.agc.dsky.prog).toBe("67");
    expect(cSnap.agc.dsky.noun).toBe("67");
    for (let iter = 0; iter < 600; iter++) {
      cSnap = chuteSim.step(1.0);
      if (cSnap.phase === "SPLASHDOWN" && cSnap.reentry!.splashedDown) break;
      if ((iter + 1) % 30 === 0) {
        await new Promise<void>((resolve) => setTimeout(resolve, 0));
      }
    }
    expect(cSnap.phase).toBe("SPLASHDOWN");
    expect(cSnap.reentry!.drogueDeployed).toBe(true);
    expect(cSnap.reentry!.mainChutesDeployed).toBe(true);
    expect(cSnap.reentry!.splashedDown).toBe(true);
    expect(cSnap.reentry!.splashdownSpeedMps!).toBeLessThan(11.0);
  }, 120_000);

  it("enforces MANUAL no-auto-ignite, AUTO->MANUAL->AUTO DSKY resumeDynamic, and manual 4096x Entry Interface break safety", async () => {
    // 1. Switching TEI_FULL to MANUAL before TEI window must NOT auto-ignite SPS when throttleOverride === null
    const manualTeiSim = new UnifiedMissionSimulation("TEI_FULL");
    const initManual = manualTeiSim.getSnapshot();
    const spsBeforeManual = initManual.mission!.propellants.spsPropKg;
    const tToIgnSec = Math.max(
      0,
      initManual.mission!.teiWindowSec! - initManual.mission!.missionElapsedSec
    );
    manualTeiSim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    manualTeiSim.handleCommand({ type: "SET_TIME_SCALE", timeScale: 64 });
    // Coast past the solved TEI ignition window in MANUAL
    const manSnap = manualTeiSim.step(tToIgnSec + 15);
    expect(manSnap.phase).toBe("LM_JETTISON");
    expect(manSnap.reentry!.spsIgnited).toBe(false);
    expect(manSnap.reentry!.spsThrustN).toBe(0);
    expect(manSnap.mission!.propellants.spsPropKg).toBeCloseTo(spsBeforeManual, 6);

    // 2. AUTO -> MANUAL -> AUTO preserves upcoming Stage 5 DSKY procedures via resumeDynamic
    const resumeSim = new UnifiedMissionSimulation("TEI_FULL");
    resumeSim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    resumeSim.step(0.5);
    resumeSim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });
    // The crew starts keying the TEI PAD five minutes before ignition
    const afterResume = resumeSim.step(75.0);
    expect(afterResume.crew.lastKeypress?.by).toBe("CREW");
    expect(afterResume.agc.dsky.prog).toBe("40");
    expect(afterResume.agc.dsky.noun).toBe("40");

    // 3. Manual 4096x warp crossing Entry Interface in a large step(120) clamps timeScale <= 16
    //    and breaks immediately at Entry Interface (altitude > 110 km) without skipping plasma!
    const warpSim = new UnifiedMissionSimulation("TRANSEARTH_COAST");
    let wSnap = warpSim.getSnapshot();
    // Let the CMC fly MCC-5 in AUTO
    for (let s = 0; s < 400; s++) {
      wSnap = warpSim.step(1.0);
      if (wSnap.mission!.mccReturnDeltaVMps !== null && wSnap.phase === "TRANSEARTH_COAST") {
        break;
      }
    }
    // Let the coast hold settle (9 s), then engage manual 4096x warp all the way into Entry Interface!
    warpSim.step(9.0);
    warpSim.handleCommand({ type: "SET_TIME_SCALE", timeScale: 4096 });
    expect(warpSim.getSnapshot().autoTimeScale).toBe(false);
    expect(warpSim.getSnapshot().timeScale).toBe(4096);

    for (let iter = 0; iter < 3_000; iter++) {
      wSnap = warpSim.step(120);
      if (wSnap.stage.frame.id === "EARTH_RECOVERY_ENU") {
        break;
      }
      if ((iter + 1) % 30 === 0) {
        await new Promise<void>((resolve) => setTimeout(resolve, 0));
      }
    }

    expect(wSnap.stage.frame.id).toBe("EARTH_RECOVERY_ENU");
    expect(wSnap.timeScale).toBeLessThanOrEqual(16);
    expect(wSnap.reentry!.earthAltitudeM).toBeGreaterThan(110_000);
    expect(wSnap.reentry!.earthAltitudeM).toBeLessThanOrEqual(122_500);
  }, 90_000);
});
