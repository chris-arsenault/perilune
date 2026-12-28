import { describe, expect, it } from "vitest";
import type { CislunarScenarioPreset, ObservatorySnapshot } from "../contracts";
import { computeLunarOrbitElements } from "../physics";
import { CislunarSimulation } from "./cislunarSimulation";
import { createStageController } from "./stageDirector";

describe("Apollo 11 Cislunar & LOI Closed-Loop Autonomous Flight (IBM LVDC TLI -> Block II AGC TD&E / LOI-1)", () => {
  it("flies TLI_FULL under LVDC_PRIMARY -> DETACHED handoff -> Block II AGC TD&E, 3-body Coast, Far-Side LOS & SPS LOI-1 into stable Lunar Orbit with AutomatedCrew", async () => {
    const sim = new CislunarSimulation("TLI_FULL");
    let snap = sim.getSnapshot();

    // Clean GOJAM + DSKYMON bootstrap & LVDC_PRIMARY pre-TLI state
    expect(snap.agc.registers.inhint).toBe(false);
    expect(snap.agc.dsky.prog).toBe("15");
    expect(snap.agc.dsky.verb).toBe("06");
    expect(snap.agc.dsky.noun).toBe("40");
    expect(snap.cislunar?.stackConfig).toBe("SIVB_STACK");
    expect(snap.cislunar?.earthAltitudeM).toBeCloseTo(185_200, -1);
    expect(snap.lvdc).toBeDefined();
    expect(snap.lvdc!.authority).toBe("LVDC_PRIMARY");
    expect(snap.lvdc!.mode).toBe("ORBIT_HOLD");

    let sawTliBurn = false;
    let sawLvdcTliIgm = false;
    let sawCrewTliV16N40 = false;
    let sawCrewTdeV16N62 = false;
    let sawCrewLoiV16N40 = false;
    let sawLvdcDetached = false;
    let tliCutoffSpeedMps = 0;
    let tliDvAgcMps = 0;
    let sawTdeDocking = false;
    let sawSlaDeploy = false;
    let sawLmDock = false;
    let sawCoast = false;
    let sawHighWarp4096 = false;
    let maxHighWarpFrameMs = 0;
    let totalHighWarpFrameMs = 0;
    let highWarpFrameCount = 0;
    let sawLunarSoi = false;
    let sawFarSideLos = false;
    let sawLoiBurn = false;
    let periluneBeforeLoiKm: number | null = null;

    for (let iter = 0; iter < 50_000; iter++) {
      const isHighWarp = snap.phase === "TRANSLUNAR_COAST" && snap.timeScale > 16;
      const dt = isHighWarp ? snap.timeScale * 0.016 : 1.0;

      const tFrame0 = performance.now();
      snap = sim.step(dt);
      const frameMs = performance.now() - tFrame0;
      if (isHighWarp) {
        totalHighWarpFrameMs += frameMs;
        highWarpFrameCount += 1;
        if (frameMs > maxHighWarpFrameMs) {
          maxHighWarpFrameMs = frameMs;
        }
      }

      const c = snap.cislunar!;
      if (snap.phase === "TLI_BURN" && c.engineIgnited && c.activeEngine === "J2_TLI") {
        sawTliBurn = true;
        if (snap.lvdc!.authority === "LVDC_PRIMARY" && snap.lvdc!.mode === "TLI_IGM") {
          sawLvdcTliIgm = true;
        }
      }
      if (
        snap.simTimeSec >= 4 &&
        snap.simTimeSec <= 15 &&
        snap.agc.dsky.verb === "16" &&
        snap.agc.dsky.noun === "40" &&
        snap.crew.lastKeypress?.by === "CREW"
      ) {
        sawCrewTliV16N40 = true;
      }
      if (snap.phase === "TDE_DOCKING") {
        if (!sawTdeDocking) {
          sawTdeDocking = true;
          tliCutoffSpeedMps = c.earthSpeedMps;
          tliDvAgcMps = sim.getAgcGuidanceDebug().dvAccumMps;
        }
        if (c.stackConfig !== "SIVB_STACK") {
          expect(snap.lvdc!.authority).toBe("DETACHED");
          expect(snap.lvdc!.mode).toBe("DETACHED");
          sawLvdcDetached = true;
        }
        if (
          snap.simTimeSec >= 298 &&
          snap.agc.dsky.verb === "16" &&
          snap.agc.dsky.noun === "62" &&
          snap.crew.lastKeypress?.by === "CREW"
        ) {
          sawCrewTdeV16N62 = true;
        }
        if (c.slaPanelsDeployed) sawSlaDeploy = true;
        if (c.lmDocked) sawLmDock = true;
      }
      if (snap.phase === "TRANSLUNAR_COAST") {
        sawCoast = true;
        expect(snap.lvdc!.authority).toBe("DETACHED");
        if (snap.timeScale >= 4096) sawHighWarp4096 = true;
        if (c.lunarPeriluneAltM !== null && periluneBeforeLoiKm === null) {
          periluneBeforeLoiKm = c.lunarPeriluneAltM / 1000;
        }
      }
      if (c.dominantBody === "MOON") sawLunarSoi = true;
      if (c.losBehindMoon) sawFarSideLos = true;
      if (snap.phase === "LOI_BURN") {
        expect(snap.lvdc!.authority).toBe("DETACHED");
        if (
          snap.agc.dsky.verb === "16" &&
          snap.agc.dsky.noun === "40" &&
          snap.crew.lastKeypress?.by === "CREW" &&
          snap.crew.lastKeypress.missionTimeSec >= 267_560
        ) {
          sawCrewLoiV16N40 = true;
        }
        if (c.engineIgnited && c.activeEngine === "SPS") {
          sawLoiBurn = true;
        }
      }

      if (snap.phase === "LUNAR_ORBIT") {
        // Coast 30 s in lunar orbit to confirm SPS stays off & orbit holds
        snap = sim.step(30.0);
        break;
      }
      if ((iter + 1) % 50 === 0) {
        await new Promise<void>((resolve) => setTimeout(resolve, 0));
      }
      if (snap.simTimeSec > 85 * 3600) break;
    }

    const orbit = computeLunarOrbitElements(
      snap.vehicle.positionEnuM,
      snap.vehicle.velocityEnuMps,
      snap.simTimeSec
    );

    // 1. TLI burn under LVDC_PRIMARY & closed-loop ST-124M / PIPA VG cutoff
    expect(sawTliBurn).toBe(true);
    expect(sawLvdcTliIgm).toBe(true);
    expect(tliDvAgcMps).toBeGreaterThan(3_150);
    expect(tliCutoffSpeedMps).toBeGreaterThan(10_800);

    // 2. Clean SECO-2 handoff to DETACHED & Block II AGC TD&E docking + spent S-IVB companion
    expect(sawTdeDocking).toBe(true);
    expect(sawLvdcDetached).toBe(true);
    expect(sawSlaDeploy).toBe(true);
    expect(sawLmDock).toBe(true);
    expect(snap.lvdc!.authority).toBe("DETACHED");
    expect(snap.lvdc!.mode).toBe("DETACHED");
    expect(snap.cislunar!.stackConfig).toBe("CSM_LM_DOCKED");
    expect((snap.companionBodies ?? []).map((b) => b.id)).toContain("s4b-spent");

    // 3. AutomatedCrew typed V16 N40 E (TLI), V16 N62 E (TD&E), and V16 N40 E (LOI-1) cleanly
    expect(sawCrewTliV16N40).toBe(true);
    expect(sawCrewTdeV16N62).toBe(true);
    expect(sawCrewLoiV16N40).toBe(true);
    expect(snap.crew.lastKeypress).toMatchObject({ by: "CREW", key: "ENTR" });
    expect(snap.agc.dsky.lamps.oprErr).toBe(false);

    // 4. 3-body Translunar Coast at 4096x warp (average < 50 ms/frame, peak < 250 ms under CI load)
    expect(sawCoast).toBe(true);
    expect(sawHighWarp4096).toBe(true);
    expect(highWarpFrameCount).toBeGreaterThan(0);
    expect(totalHighWarpFrameMs / highWarpFrameCount).toBeLessThan(50);
    expect(maxHighWarpFrameMs).toBeLessThan(250);
    expect(sawLunarSoi).toBe(true);
    expect(sawFarSideLos).toBe(true);
    expect(periluneBeforeLoiKm).not.toBeNull();
    expect(periluneBeforeLoiKm!).toBeGreaterThan(75);
    expect(periluneBeforeLoiKm!).toBeLessThan(180);

    // 5. Autonomous Block II AGC P40 SPS retrograde LOI-1 capture into stable closed lunar orbit
    expect(sawLoiBurn).toBe(true);
    expect(snap.phase).toBe("LUNAR_ORBIT");
    expect(snap.cislunar!.engineIgnited).toBe(false);
    expect(orbit.isClosedOrbit).toBe(true);
    expect(orbit.isRetrograde).toBe(true);
    expect(orbit.periluneAltM / 1000).toBeGreaterThanOrEqual(75);
    expect(orbit.periluneAltM / 1000).toBeLessThanOrEqual(180);
    expect(orbit.apoluneAltM / 1000).toBeGreaterThanOrEqual(90);
    expect(orbit.apoluneAltM / 1000).toBeLessThanOrEqual(450);
    expect(orbit.eccentricity).toBeLessThan(0.2);
    expect(snap.cislunar!.spsPropellantKg).toBeGreaterThan(6_000);
    expect(snap.agc.restartCount).toBe(0);
    expect(snap.predictedTrajectoryEnuM.length).toBe(80);
    expect(snap.trajectoryHistoryEnuM.length).toBeGreaterThan(10);

    // 6. Mission event log accurately distinguishes J-2 SECO-2 from SPS LOI-1 SECO
    const eventTitles = snap.events.map((e) => e.title);
    expect(eventTitles).toContain("SECO-2 — TRANSLUNAR INJECTION COMPLETE");
    expect(eventTitles).toContain("SPS SECO — LUNAR ORBIT CAPTURE");
    expect(snap.events.filter((e) => e.title === "SPS SECO — LUNAR ORBIT CAPTURE")).toHaveLength(1);
  }, 180_000);

  it("captures cleanly into stable Lunar Orbit from the LOI_BURN preset under closed-loop P40 SPS guidance", async () => {
    const sim = new CislunarSimulation("LOI_BURN");
    let snap = sim.getSnapshot();
    expect(snap.phase).toBe("LOI_BURN");
    expect(snap.agc.dsky.prog).toBe("40");

    let sawSpsIgn = false;
    let sawLos = false;
    for (let s = 0; s < 1_000; s++) {
      snap = sim.step(1.0);
      if (snap.cislunar!.engineIgnited && snap.cislunar!.activeEngine === "SPS") {
        sawSpsIgn = true;
      }
      if (snap.cislunar!.losBehindMoon) sawLos = true;
      if (snap.phase === "LUNAR_ORBIT") break;
      if ((s + 1) % 25 === 0) {
        await new Promise<void>((resolve) => setTimeout(resolve, 0));
      }
    }

    const orbit = computeLunarOrbitElements(
      snap.vehicle.positionEnuM,
      snap.vehicle.velocityEnuMps,
      snap.simTimeSec
    );
    expect(sawSpsIgn).toBe(true);
    expect(sawLos).toBe(true);
    expect(snap.phase).toBe("LUNAR_ORBIT");
    expect(orbit.isClosedOrbit).toBe(true);
    expect(orbit.isRetrograde).toBe(true);
    expect(orbit.periluneAltM / 1000).toBeGreaterThanOrEqual(75);
    expect(orbit.periluneAltM / 1000).toBeLessThanOrEqual(180);
    expect(orbit.apoluneAltM / 1000).toBeGreaterThanOrEqual(90);
    expect(orbit.apoluneAltM / 1000).toBeLessThanOrEqual(450);
    expect(orbit.eccentricity).toBeLessThan(0.2);
    expect(snap.cislunar!.spsPropellantKg).toBeGreaterThan(6_000);
    expect(snap.agc.restartCount).toBe(0);
  }, 30_000);

  it("is bit-deterministic: LOI_BURN flown at 1x (0.016 s) vs 8x (0.128 s) produces bit-identical lunar capture orbit", async () => {
    const flyLoi = async (callerDt: number): Promise<ObservatorySnapshot> => {
      const sim = new CislunarSimulation("LOI_BURN");
      const totalSteps = Math.round(800 / callerDt);
      const yieldEvery = Math.max(1, Math.round(25 / callerDt));
      let snap = sim.getSnapshot();
      for (let i = 0; i < totalSteps; i++) {
        snap = sim.step(callerDt);
        if ((i + 1) % yieldEvery === 0) {
          await new Promise<void>((resolve) => setTimeout(resolve, 0));
        }
      }
      return snap;
    };

    const snap1x = await flyLoi(0.016);
    const snap8x = await flyLoi(0.128);

    expect(snap1x.phase).toBe("LUNAR_ORBIT");
    expect(snap8x.phase).toBe("LUNAR_ORBIT");
    expect(snap1x.lvdc!.authority).toBe("DETACHED");
    expect(snap1x.lvdc!.mode).toBe("DETACHED");
    expect(snap8x.lvdc!.authority).toBe("DETACHED");
    expect(snap8x.lvdc!.mode).toBe("DETACHED");

    // Bit-exact position, velocity, propellant & AGC cycle count across 1x vs 8x!
    expect(snap8x.vehicle.positionEnuM).toEqual(snap1x.vehicle.positionEnuM);
    expect(snap8x.vehicle.velocityEnuMps).toEqual(snap1x.vehicle.velocityEnuMps);
    expect(snap8x.cislunar!.spsPropellantKg).toBe(snap1x.cislunar!.spsPropellantKg);
    expect(snap8x.agc.registers.cycles).toBe(snap1x.agc.registers.cycles);
  }, 180_000);

  it("instantiates all 5 cislunar presets cleanly via StageDirector with finite telemetry and DSKY output", () => {
    const presets: readonly CislunarScenarioPreset[] = [
      "TLI_FULL",
      "TLI_BURN",
      "TDE_DOCKING",
      "TRANSLUNAR_COAST",
      "LOI_BURN",
    ];
    const expectedProg: Record<CislunarScenarioPreset, string> = {
      TLI_FULL: "15",
      TLI_BURN: "15",
      TDE_DOCKING: "20",
      TRANSLUNAR_COAST: "00",
      LOI_BURN: "40",
    };

    for (const preset of presets) {
      const ctrl = createStageController("CISLUNAR_LOI", preset);
      expect(ctrl.stage.id).toBe("CISLUNAR_LOI");
      const after2s = ctrl.step(2.0);
      expect(after2s.cislunar).toBeDefined();
      expect(Number.isFinite(after2s.vehicle.altitudeM)).toBe(true);
      expect(Number.isFinite(after2s.cislunar!.earthDistanceM)).toBe(true);
      expect(Number.isFinite(after2s.cislunar!.moonDistanceM)).toBe(true);
      expect(after2s.agc.dsky.prog).toBe(expectedProg[preset]);
      expect(after2s.agc.dsky.lamps.oprErr).toBe(false);
      expect(after2s.predictedTrajectoryEnuM.length).toBe(80);
    }

    // Verify TDE_DOCKING preset autonomously docks LM-5 Eagle and transitions to TRANSLUNAR_COAST
    const tdeCtrl = createStageController("CISLUNAR_LOI", "TDE_DOCKING");
    let tdeSnap = tdeCtrl.getSnapshot();
    for (let s = 0; s < 150; s++) {
      tdeSnap = tdeCtrl.step(1.0);
      if (tdeSnap.phase === "TRANSLUNAR_COAST") break;
    }
    expect(tdeSnap.phase).toBe("TRANSLUNAR_COAST");
    expect(tdeSnap.cislunar!.lmDocked).toBe(true);
    expect(tdeSnap.cislunar!.stackConfig).toBe("CSM_LM_DOCKED");
  }, 30_000);

  it("supports interactive DSKY V06 N40 / N62 / N81 / V37E, MANUAL_DIRECT stick override, and ENGINE_STOP with zero OPR ERR", () => {
    const sim = new CislunarSimulation("TLI_BURN");
    const init = sim.getSnapshot();
    expect(init.agc.dsky.prog).toBe("15");
    expect(init.agc.dsky.verb).toBe("06");
    expect(init.agc.dsky.noun).toBe("40");
    expect(init.agc.dsky.lamps.oprErr).toBe(false);

    // Switch DSKY to V06 N62 E (Velocity/Altitude Monitor)
    for (const key of ["VERB", "0", "6", "NOUN", "6", "2", "ENTR"] as const) {
      sim.handleCommand({ type: "DSKY_KEY", key });
    }
    const n62 = sim.step(0.3);
    expect(n62.agc.dsky.verb).toBe("06");
    expect(n62.agc.dsky.noun).toBe("62");
    expect(n62.agc.dsky.lamps.oprErr).toBe(false);
    expect(Number(n62.agc.dsky.r1.digits)).toBeGreaterThan(7_000);

    // Switch DSKY to V06 N81 E (dV / Range Monitor)
    for (const key of ["VERB", "0", "6", "NOUN", "8", "1", "ENTR"] as const) {
      sim.handleCommand({ type: "DSKY_KEY", key });
    }
    const n81 = sim.step(0.3);
    expect(n81.agc.dsky.noun).toBe("81");
    expect(n81.agc.dsky.lamps.oprErr).toBe(false);

    // Switch back to V06 N40 E (Burn Monitor)
    for (const key of ["VERB", "0", "6", "NOUN", "4", "0", "ENTR"] as const) {
      sim.handleCommand({ type: "DSKY_KEY", key });
    }
    const n40 = sim.step(0.3);
    expect(n40.agc.dsky.noun).toBe("40");
    expect(n40.agc.dsky.lamps.oprErr).toBe(false);

    // MANUAL flips LVDC authority to CMC_BACKUP and routes stick through RHC -> CDAP -> CH12
    expect(n40.lvdc!.authority).toBe("LVDC_PRIMARY");
    const afterManual = sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    expect(afterManual.lvdc!.authority).toBe("CMC_BACKUP");
    sim.handleCommand({ type: "SET_MANUAL_INPUT", input: { pitchRateCmd: 0.75 } });
    const afterStick = sim.step(0.25);
    expect(afterStick.controlMode).toBe("MANUAL_DIRECT");
    expect(afterStick.lvdc!.authority).toBe("CMC_BACKUP");
    expect(afterStick.cislunar!.gimbalPitchRad).toBeGreaterThan(0.02);

    // ENGINE_STOP cuts J-2 strictly via CH30 -> CGUID -> CH12
    sim.handleCommand({ type: "ENGINE_STOP" });
    const afterStop = sim.step(0.3);
    expect(afterStop.cislunar!.engineIgnited).toBe(false);
    expect(afterStop.cislunar!.engineThrustN).toBe(0);

    // V37 E 40 E switches program to P40 with zero OPR ERR
    for (const key of ["VERB", "3", "7", "ENTR", "4", "0", "ENTR"] as const) {
      sim.handleCommand({ type: "DSKY_KEY", key });
    }
    const afterV37 = sim.getSnapshot();
    expect(afterV37.agc.dsky.prog).toBe("40");
    expect(afterV37.agc.dsky.lamps.oprErr).toBe(false);
  });
});
