import { describe, expect, it } from "vitest";
import type { AscentScenarioPreset } from "../contracts";
import { createStageController } from "./stageDirector";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

describe("Apollo 11 Stage 4: Lunar Ascent, Coelliptic Rendezvous & Lunar Orbit Docking", () => {
  it("flies ASCENT_FULL completely hands-off in AUTO from Tranquility Base SURFACE_STAY through pyrotechnic staging, 6-DOF P12 ASCENT_BURN, Handoff 3, CSI, CDH, TPI (~26.6 deg), TPF_BRAKING, and LUNAR_DOCKING to DOCKED_LUNAR_ORBIT", async () => {
    const sim = new UnifiedMissionSimulation("ASCENT_FULL");
    let snap = sim.getSnapshot();

    expect(snap.stage.id).toBe("LUNAR_ASCENT_RENDEZVOUS");
    expect(snap.stage.frame.id).toBe("MOON_TRANQUILITY_ENU");
    expect(snap.phase).toBe("SURFACE_STAY");
    expect(snap.ascent).toBeDefined();
    expect(snap.ascent!.staged).toBe(false);
    expect(snap.ascent!.apsIgnited).toBe(false);
    expect(snap.ascent!.apsIspSec).toBe(311);
    expect(snap.vehicle.dps.ignited).toBe(false);
    expect(snap.mission!.activeLeg).toBe("ASCENT");
    expect(snap.mission!.ascentWindowSec).not.toBeNull();
    // ascentWindowSec must be emitted in GET (~124:22:00 GET = 447,720 s), not missionTimeSec
    expect(snap.mission!.ascentWindowSec!).toBeGreaterThan(447_600);
    expect(snap.mission!.ascentWindowSec!).toBeLessThan(447_900);

    const initialApsKg = snap.ascent!.apsPropellantKg;
    const initialRcsKg = snap.mission!.propellants.lmRcsPropKg;
    let prevApsKg = initialApsKg;
    let prevRcsKg = initialRcsKg;

    let sawStagingAndDescentLeftBehind = false;
    let sawAscentBurn = false;
    let sawHandoff3Mci = false;
    let sawCsiBurn = false;
    let sawCdhBurn = false;
    let sawTpiBurn = false;
    let tpiTriggerElevDeg: number | null = null;
    let sawTpfBraking = false;
    let sawLunarDocking = false;
    let sawCrewKeypress = false;
    const seenDskyProgs = new Set<string>([snap.agc.dsky.prog]);
    const seenDskyNouns = new Set<string>([snap.agc.dsky.noun]);

    const maxIterations = 25_000;
    for (let iter = 0; iter < maxIterations; iter++) {
      const dt = snap.timeScale > 16 ? Math.min(snap.timeScale * 0.05, 40) : 1.0;
      snap = sim.step(dt);

      const a = snap.ascent!;
      const m = snap.mission!;

      // Shared Stage 4 contract: DPS is ALWAYS idle; APS Isp constant; no propellant refills!
      expect(snap.vehicle.dps.ignited).toBe(false);
      expect(a.apsIspSec).toBe(311);
      expect(a.apsPropellantKg).toBeLessThanOrEqual(prevApsKg + 1e-6);
      expect(m.propellants.lmRcsPropKg).toBeLessThanOrEqual(prevRcsKg + 1e-6);
      prevApsKg = a.apsPropellantKg;
      prevRcsKg = m.propellants.lmRcsPropKg;

      seenDskyProgs.add(snap.agc.dsky.prog);
      seenDskyNouns.add(snap.agc.dsky.noun);

      if (snap.crew.lastKeypress?.by === "CREW") {
        sawCrewKeypress = true;
      }

      if (snap.phase === "ASCENT_BURN") {
        expect(snap.stage.frame.id).toBe("MOON_TRANQUILITY_ENU");
        if (a.apsIgnited && a.apsThrustN > 10_000) {
          sawAscentBurn = true;
        }
        if (
          a.staged &&
          snap.companionBodies?.some((b) => b.id === "lm-descent-stage") &&
          snap.companionBodies?.some((b) => b.id === "csm-columbia")
        ) {
          sawStagingAndDescentLeftBehind = true;
        }
      }

      if (m.handoffCount === 1 && !sawHandoff3Mci) {
        sawHandoff3Mci = true;
        expect(snap.stage.frame.id).toBe("MOON_INERTIAL");
        expect(a.descentStagePosEnuM).toBeNull();
        expect(snap.vehicle.radar.powered).toBe(false);
        expect(snap.vehicle.radar.rangeLock).toBe(false);
        expect(snap.companionBodies?.some((b) => b.id === "csm-columbia")).toBe(true);
      }

      if (snap.phase === "CSI_BURN") sawCsiBurn = true;
      if (snap.phase === "CDH_BURN") sawCdhBurn = true;
      if (snap.phase === "TPI_BURN") {
        if (!sawTpiBurn) {
          tpiTriggerElevDeg = a.csmElevationDeg;
        }
        sawTpiBurn = true;
      }
      if (snap.phase === "TPF_BRAKING") sawTpfBraking = true;
      if (snap.phase === "LUNAR_DOCKING") sawLunarDocking = true;

      if (snap.phase === "DOCKED_LUNAR_ORBIT" && a.docked) {
        // Hold 5 s docked in lunar orbit to verify steady mated co-orbit
        snap = sim.step(5.0);
        break;
      }

      if ((iter + 1) % 30 === 0) {
        await new Promise<void>((resolve) => setTimeout(resolve, 0));
      }
    }

    const finalA = snap.ascent!;
    const finalM = snap.mission!;

    expect(sawStagingAndDescentLeftBehind).toBe(true);
    expect(sawAscentBurn).toBe(true);
    expect(sawHandoff3Mci).toBe(true);
    expect(sawCsiBurn).toBe(true);
    expect(sawCdhBurn).toBe(true);
    expect(sawTpiBurn).toBe(true);
    expect(tpiTriggerElevDeg).not.toBeNull();
    expect(tpiTriggerElevDeg!).toBeGreaterThan(24.0);
    expect(tpiTriggerElevDeg!).toBeLessThan(31.0);
    expect(sawTpfBraking).toBe(true);
    expect(sawLunarDocking).toBe(true);
    expect(sawCrewKeypress).toBe(true);

    // Authentic LGC DSKY major-mode & monitor noun transitions keyed by AutomatedCrew
    expect(seenDskyProgs.has("12")).toBe(true);
    expect(seenDskyProgs.has("32")).toBe(true);
    expect(seenDskyProgs.has("33")).toBe(true);
    expect(seenDskyProgs.has("34")).toBe(true);
    expect(seenDskyProgs.has("35")).toBe(true);
    expect(seenDskyNouns.has("76")).toBe(true);
    expect(seenDskyNouns.has("81")).toBe(true);

    // Final hard-dock verification
    expect(snap.stage.id).toBe("LUNAR_ASCENT_RENDEZVOUS");
    expect(snap.stage.frame.id).toBe("MOON_INERTIAL");
    expect(snap.phase).toBe("DOCKED_LUNAR_ORBIT");
    expect(finalA.staged).toBe(true);
    expect(finalA.docked).toBe(true);
    expect(finalA.csmRangeM).toBeLessThan(2.0);
    expect(Math.abs(finalA.csmRangeRateMps)).toBeLessThan(0.25);
    expect(finalA.apsPropellantKg).toBeLessThan(initialApsKg - 1_800);
    expect(finalA.apsPropellantKg).toBeGreaterThan(75);
    expect(finalM.propellants.lmRcsPropKg).toBeLessThan(initialRcsKg - 20);
    expect(finalM.propellants.lmRcsPropKg).toBeGreaterThan(50);
    expect(snap.companionBodies?.find((b) => b.id === "csm-columbia")?.docked).toBe(true);
    expect(snap.vehicle.dps.ignited).toBe(false);

    // Verify ENGINE_STOP & MANUAL safety during ASCENT_LIFTOFF (plus frame-0 P12 VGO/TGO)
    const liftoffSim = new UnifiedMissionSimulation("ASCENT_LIFTOFF");
    const liftoffInit = liftoffSim.getSnapshot();
    expect(liftoffInit.ascent!.velocityToGoMps).toBeGreaterThan(1_500);
    expect(liftoffInit.ascent!.timeToCutoffSec).toBeGreaterThan(350);
    const burnSnap = liftoffSim.step(2.0);
    expect(burnSnap.phase).toBe("ASCENT_BURN");
    expect(burnSnap.ascent!.apsIgnited).toBe(true);
    expect(burnSnap.ascent!.apsThrustN).toBeGreaterThan(14_000);
    expect(burnSnap.vehicle.dps.ignited).toBe(false);

    liftoffSim.handleCommand({ type: "ENGINE_STOP" });
    const stoppedSnap = liftoffSim.step(0.5);
    expect(stoppedSnap.ascent!.apsIgnited).toBe(false);
    expect(stoppedSnap.ascent!.apsThrustN).toBeLessThan(100);

    const manualSim = new UnifiedMissionSimulation("ASCENT_LIFTOFF");
    manualSim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    manualSim.handleCommand({
      type: "SET_MANUAL_INPUT",
      input: { pitchRateCmd: 0.6, throttleOverride: 0 },
    });
    const manualSnap = manualSim.step(0.5);
    expect(manualSnap.crew.operationMode).toBe("MANUAL");
    expect(manualSnap.crew.stick.pitch).toBe(0.6);
    expect(manualSnap.ascent!.apsIgnited).toBe(false);

    // Verify orbital MANUAL ACA attitude integration, ENGINE_STOP, and AUTO -> MANUAL -> AUTO resumeDynamic
    const csiSim = new UnifiedMissionSimulation("CSI_BURN");
    const csiBefore = csiSim.step(1.0);
    expect(csiBefore.phase).toBe("CSI_BURN");
    expect(csiBefore.vehicle.rcsJets.some((j) => j.firing)).toBe(true);
    csiSim.handleCommand({ type: "ENGINE_STOP" });
    const csiStopped = csiSim.step(0.5);
    expect(csiStopped.phase).toBe("ASCENT_ORBIT");
    expect(csiStopped.vehicle.rcsJets.every((j) => !j.firing)).toBe(true);

    const dockManualSim = new UnifiedMissionSimulation("LUNAR_DOCKING");
    dockManualSim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    const attBefore = dockManualSim.getSnapshot().vehicle.attitude;
    dockManualSim.handleCommand({
      type: "SET_MANUAL_INPUT",
      input: { pitchRateCmd: 1.0, rollRateCmd: 0, yawRateCmd: 0, throttleOverride: 0 },
    });
    const dockManualSnap = dockManualSim.step(2.0);
    expect(dockManualSnap.vehicle.rcsJets.every((j) => !j.firing)).toBe(true);
    const dotBeforeAfter = Math.abs(
      attBefore[0] * dockManualSnap.vehicle.attitude[0] +
        attBefore[1] * dockManualSnap.vehicle.attitude[1] +
        attBefore[2] * dockManualSnap.vehicle.attitude[2] +
        attBefore[3] * dockManualSnap.vehicle.attitude[3]
    );
    expect(dotBeforeAfter).toBeLessThan(0.995);

    // AUTO -> MANUAL -> AUTO resumeDynamic preserves upcoming Stage 4 DSKY procedures
    const resumeSim = new UnifiedMissionSimulation("ASCENT_FULL");
    resumeSim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    resumeSim.step(0.5);
    resumeSim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });
    const afterResume = resumeSim.step(5.0);
    expect(afterResume.crew.lastKeypress?.by).toBe("CREW");
    expect(afterResume.agc.dsky.prog).toBe("12");
    expect(afterResume.agc.dsky.noun).toBe("76");
  }, 120_000);

  it("flies LUNAR_DOCKING preset cleanly to DOCKED_LUNAR_ORBIT and instantiates all 5 Stage 4 presets via StageDirector", async () => {
    const presets: readonly AscentScenarioPreset[] = [
      "ASCENT_FULL",
      "ASCENT_LIFTOFF",
      "CSI_BURN",
      "TPI_RENDEZVOUS",
      "LUNAR_DOCKING",
    ];
    for (const preset of presets) {
      const ctrl = createStageController("LUNAR_ASCENT_RENDEZVOUS", preset);
      const snap = ctrl.getSnapshot();
      expect(snap.stage.id).toBe("LUNAR_ASCENT_RENDEZVOUS");
      expect(snap.ascent).toBeDefined();
      expect(snap.vehicle.dps.ignited).toBe(false);
      expect(snap.mission!.activeLeg).toBe("ASCENT");
      const expectedFrame =
        preset === "ASCENT_FULL" || preset === "ASCENT_LIFTOFF"
          ? "MOON_TRANQUILITY_ENU"
          : "MOON_INERTIAL";
      expect(snap.stage.frame.id).toBe(expectedFrame);
    }

    const dockSim = new UnifiedMissionSimulation("LUNAR_DOCKING");
    let snap = dockSim.getSnapshot();
    expect(snap.phase).toBe("LUNAR_DOCKING");
    expect(snap.ascent!.csmRangeM).toBeGreaterThan(80);
    expect(snap.ascent!.csmRangeM).toBeLessThan(160);

    for (let iter = 0; iter < 600; iter++) {
      snap = dockSim.step(1.0);
      if (snap.phase === "DOCKED_LUNAR_ORBIT" && snap.ascent!.docked) {
        break;
      }
      if ((iter + 1) % 30 === 0) {
        await new Promise<void>((resolve) => setTimeout(resolve, 0));
      }
    }

    expect(snap.phase).toBe("DOCKED_LUNAR_ORBIT");
    expect(snap.ascent!.docked).toBe(true);
    expect(snap.ascent!.csmRangeM).toBeLessThan(2.0);
    expect(Math.abs(snap.ascent!.csmRangeRateMps)).toBeLessThan(0.25);
    expect(snap.companionBodies?.find((b) => b.id === "csm-columbia")?.docked).toBe(true);
    expect(snap.vehicle.dps.ignited).toBe(false);
  }, 30_000);
});
