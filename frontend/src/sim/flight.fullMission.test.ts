import { describe, expect, it } from "vitest";
import { LM5_DPS_FUEL_INITIAL_KG, LM5_DPS_OXIDIZER_INITIAL_KG } from "../physics";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

describe("Apollo 11 Seamless Continuous End-to-End Flight (LC-39A T+0 -> Statio Tranquillitatis Touchdown)", () => {
  it("flies FULL_MISSION completely hands-off in AUTO from LC-39A T+0 through Launch, EPO, LVDC TLI, TD&E, Translunar Coast, MCC-2, LOI-1/2, LM Undocking, DOI, and LGC Powered Descent to LANDED_NOMINAL with ZERO resets", async () => {
    const sim = new UnifiedMissionSimulation("FULL_MISSION");
    let snap = sim.getSnapshot();

    // 1. Initial pad state on LC-39A T+0
    expect(snap.stage.id).toBe("LAUNCH_TLI");
    expect(snap.mission).toBeDefined();
    expect(snap.mission!.continuousMission).toBe(true);
    expect(snap.mission!.activeLeg).toBe("LAUNCH");
    expect(snap.mission!.handoffCount).toBe(0);
    expect(snap.mission!.propellants.lmGearDeployFrac).toBe(0);
    expect(snap.mission!.propellants.lmUndocked).toBe(false);
    expect(snap.lvdc?.authority).toBe("LVDC_PRIMARY");
    expect(sim.terrainMeta).not.toBeNull();

    let prevGetSec = snap.mission!.missionElapsedSec;
    let sawS1c = false;
    let sawS2 = false;
    let sawS4b = false;
    let sawHandoff1 = false;
    let s4bPropAtHandoff1 = 0;
    let lmDpsAtHandoff1 = 0;
    let getAtHandoff1 = 0;
    let sawLvdcTliBurn = false;
    let sawLvdcDetached = false;
    let sawTde = false;
    let sawTranslunarCoast = false;
    let sawMcc2 = false;
    let sawLoi1 = false;
    let sawLoi2 = false;
    let sawLmUndocking = false;
    let sawGearAnimating = false;
    let sawGearDeployed = false;
    let sawDoiBurn = false;
    let lmDpsBeforeDoi = 0;
    let sawHandoff2 = false;
    let getAtHandoff2 = 0;
    let lmDpsAtHandoff2 = 0;
    let sawCsmCompanionInDescent = false;
    let sawP63 = false;
    let sawP64 = false;
    let sawP65 = false;
    let sawCrewDskyLaunch = false;
    let sawCrewDskyCislunar = false;
    let sawCrewDskyDescent = false;

    const maxIterations = 80_000;
    for (let iter = 0; iter < maxIterations; iter++) {
      // Use AUTO time warp naturally (fast during coasts, 1.0 s/step during active phases)
      const dt =
        snap.mission!.activeLeg === "CISLUNAR" && snap.timeScale > 16
          ? Math.min(snap.timeScale * 0.025, 100)
          : 1.0;

      snap = sim.step(dt);

      const m = snap.mission!;
      // Strict monotonic Ground Elapsed Time across the entire ~102h continuous mission
      expect(m.missionElapsedSec).toBeGreaterThanOrEqual(prevGetSec - 1e-6);
      prevGetSec = m.missionElapsedSec;

      if (m.activeLeg === "LAUNCH") {
        if (snap.launch?.activeStage === 1) sawS1c = true;
        if (snap.launch?.activeStage === 2) sawS2 = true;
        if (snap.launch?.activeStage === 3) sawS4b = true;
        if (snap.crew.lastKeypress?.by === "CREW") sawCrewDskyLaunch = true;
      }

      if (m.handoffCount === 1 && !sawHandoff1) {
        sawHandoff1 = true;
        s4bPropAtHandoff1 = m.propellants.s4bPropKg;
        lmDpsAtHandoff1 = m.propellants.lmDpsFuelKg + m.propellants.lmDpsOxKg;
        getAtHandoff1 = m.missionElapsedSec;
        expect(m.activeLeg).toBe("CISLUNAR");
        expect(snap.stage.id).toBe("CISLUNAR_LOI");
        expect(s4bPropAtHandoff1).toBeGreaterThan(60_000);
        expect(lmDpsAtHandoff1).toBeCloseTo(
          LM5_DPS_FUEL_INITIAL_KG + LM5_DPS_OXIDIZER_INITIAL_KG,
          3
        );
        expect(m.tliWindowSec).not.toBeNull();
        expect(m.propellants.lmGearDeployFrac).toBe(0);
        expect(m.propellants.lmUndocked).toBe(false);
      }

      if (m.activeLeg === "CISLUNAR") {
        if (
          snap.phase === "TLI_BURN" &&
          snap.cislunar?.activeEngine === "J2_TLI" &&
          snap.cislunar.engineIgnited
        ) {
          sawLvdcTliBurn = true;
        }
        if (snap.lvdc?.mode === "DETACHED") {
          sawLvdcDetached = true;
        }
        if (snap.phase === "TDE_DOCKING") sawTde = true;
        if (snap.phase === "TRANSLUNAR_COAST") sawTranslunarCoast = true;
        if (snap.phase === "MCC_BURN" && m.mcc2DeltaVMps !== null) sawMcc2 = true;
        if (snap.phase === "LOI_BURN" && !sawLoi1 && snap.cislunar?.engineIgnited) {
          sawLoi1 = true;
        }
        if (
          snap.phase === "LOI_BURN" &&
          sawLoi1 &&
          snap.events.some((e) => e.title.includes("LOI-2 CIRCULARIZATION"))
        ) {
          sawLoi2 = true;
        }
        if (snap.phase === "LM_UNDOCKING") {
          if (!sawLmUndocking) {
            sawLmUndocking = true;
            lmDpsBeforeDoi = m.propellants.lmDpsFuelKg + m.propellants.lmDpsOxKg;
          }
          if (m.propellants.lmGearDeployFrac > 0.05 && m.propellants.lmGearDeployFrac < 0.99) {
            sawGearAnimating = true;
          }
          if (m.propellants.lmGearDeployFrac >= 1.0) {
            sawGearDeployed = true;
          }
        }
        if (snap.phase === "DOI_BURN" && snap.vehicle.dps.ignited) {
          sawDoiBurn = true;
        }
        if (
          snap.crew.lastKeypress?.by === "CREW" &&
          snap.crew.lastKeypress.missionTimeSec > getAtHandoff1
        ) {
          sawCrewDskyCislunar = true;
        }
      }

      if (m.handoffCount === 2 && !sawHandoff2) {
        sawHandoff2 = true;
        getAtHandoff2 = m.missionElapsedSec;
        lmDpsAtHandoff2 = m.propellants.lmDpsFuelKg + m.propellants.lmDpsOxKg;
        expect(m.activeLeg).toBe("DESCENT");
        expect(snap.stage.id).toBe("POWERED_DESCENT");
        expect(m.propellants.lmUndocked).toBe(true);
        expect(m.propellants.lmGearDeployFrac).toBe(1);
        // Real LM DPS fuel burned during DOI (~80-150 kg) and conserved into PDI!
        expect(lmDpsBeforeDoi - lmDpsAtHandoff2).toBeGreaterThan(75);
        expect(lmDpsBeforeDoi - lmDpsAtHandoff2).toBeLessThan(160);
        expect(snap.vehicle.propellant.dpsPropellantTotalKg).toBeCloseTo(lmDpsAtHandoff2, 2);
        expect(snap.companionBodies?.some((b) => b.id === "csm-columbia")).toBe(true);
      }

      if (m.activeLeg === "DESCENT") {
        if (snap.companionBodies?.some((b) => b.id === "csm-columbia")) {
          sawCsmCompanionInDescent = true;
        }
        if (snap.phase === "P63_BRAKING") sawP63 = true;
        if (snap.phase === "P64_APPROACH") sawP64 = true;
        if (snap.phase === "P65_AUTO_LAND") sawP65 = true;
        if (
          snap.crew.lastKeypress?.by === "CREW" &&
          snap.crew.lastKeypress.missionTimeSec >= getAtHandoff2
        ) {
          sawCrewDskyDescent = true;
        }

        if (snap.phase === "P68_LANDED" && snap.vehicle.touchdownStatus !== "IN_FLIGHT") {
          // Settle 5 s on lunar surface
          snap = sim.step(5.0);
          break;
        }
      }

      if ((iter + 1) % 40 === 0) {
        await new Promise<void>((resolve) => setTimeout(resolve, 0));
      }
    }

    const finalMission = snap.mission!;
    const finalLmDpsKg = finalMission.propellants.lmDpsFuelKg + finalMission.propellants.lmDpsOxKg;

    // Full continuous mission milestones
    expect(sawS1c).toBe(true);
    expect(sawS2).toBe(true);
    expect(sawS4b).toBe(true);
    expect(sawHandoff1).toBe(true);
    expect(sawLvdcTliBurn).toBe(true);
    expect(sawLvdcDetached).toBe(true);
    expect(sawTde).toBe(true);
    expect(sawTranslunarCoast).toBe(true);
    expect(sawMcc2).toBe(true);
    expect(sawLoi1).toBe(true);
    expect(sawLoi2).toBe(true);
    expect(sawLmUndocking).toBe(true);
    expect(sawGearAnimating).toBe(true);
    expect(sawGearDeployed).toBe(true);
    expect(sawDoiBurn).toBe(true);
    expect(sawHandoff2).toBe(true);
    expect(sawCsmCompanionInDescent).toBe(true);
    expect(sawP63).toBe(true);
    expect(sawP64).toBe(true);
    expect(sawP65).toBe(true);
    expect(sawCrewDskyLaunch).toBe(true);
    expect(sawCrewDskyCislunar).toBe(true);
    expect(sawCrewDskyDescent).toBe(true);

    // Final touchdown verification on Statio Tranquillitatis
    expect(finalMission.handoffCount).toBe(2);
    expect(finalMission.activeLeg).toBe("DESCENT");
    expect(finalMission.propellants.lmGearDeployFrac).toBe(1);
    expect(finalMission.propellants.lmUndocked).toBe(true);
    expect(finalMission.missionElapsedSec).toBeGreaterThan(270_000);
    expect(snap.phase).toBe("P68_LANDED");
    expect(snap.vehicle.touchdownStatus).toBe("LANDED_NOMINAL");
    expect(Math.abs(snap.vehicle.touchdownVerticalSpeedMps ?? 99)).toBeLessThan(3.0);
    expect(snap.vehicle.touchdownHorizontalSpeedMps ?? 99).toBeLessThan(1.5);
    expect(finalLmDpsKg).toBeGreaterThan(100);
    expect(getAtHandoff2).toBeGreaterThan(getAtHandoff1);
  }, 180_000);

  it("flies LUNAR_ORBIT_DOI preset seamlessly from 110 km lunar orbit through LM_UNDOCKING, gear deploy, DOI_BURN, Handoff 2, and Powered Descent to LANDED_NOMINAL", async () => {
    const sim = new UnifiedMissionSimulation("LUNAR_ORBIT_DOI");
    let snap = sim.getSnapshot();

    expect(snap.stage.id).toBe("CISLUNAR_LOI");
    expect(snap.phase).toBe("LM_UNDOCKING");
    expect(snap.mission!.continuousMission).toBe(false);
    expect(snap.mission!.activeLeg).toBe("CISLUNAR");
    expect(snap.mission!.propellants.lmUndocked).toBe(true);
    expect(snap.mission!.propellants.lmGearDeployFrac).toBe(0);
    expect(snap.companionBodies?.some((b) => b.id === "csm-columbia")).toBe(true);

    const dpsInitialKg =
      snap.mission!.propellants.lmDpsFuelKg + snap.mission!.propellants.lmDpsOxKg;
    let sawGearFull = false;
    let sawDoiBurn = false;
    let sawDoiPropulsionContract = false;
    let sawHandoff = false;

    for (let iter = 0; iter < 10_000; iter++) {
      const dt =
        snap.mission!.activeLeg === "CISLUNAR" && snap.timeScale > 16
          ? Math.min(snap.timeScale * 0.05, 30)
          : 1.0;
      snap = sim.step(dt);

      if (snap.mission!.propellants.lmGearDeployFrac >= 1) sawGearFull = true;
      if (snap.phase === "DOI_BURN" && snap.vehicle.dps.ignited) {
        sawDoiBurn = true;
        // Cross-phase contract: CSM propulsion reports idle while LM DPS carries live thrust
        expect(snap.cislunar!.engineIgnited).toBe(false);
        expect(snap.cislunar!.activeEngine).toBe("NONE");
        expect(snap.cislunar!.engineThrustN).toBe(0);
        expect(snap.cislunar!.engineIspSec).toBe(0);
        expect(snap.vehicle.dps.thrustN).toBeGreaterThan(0);
        expect(snap.cislunar!.dockingRangeM).toBeGreaterThan(0);
        expect(snap.vehicle.rcsJets.every((j) => !j.firing)).toBe(true);
        sawDoiPropulsionContract = true;
      }
      if (snap.mission!.handoffCount === 1) sawHandoff = true;

      if (snap.phase === "P68_LANDED" && snap.vehicle.touchdownStatus !== "IN_FLIGHT") {
        snap = sim.step(5.0);
        break;
      }
      if ((iter + 1) % 30 === 0) {
        await new Promise<void>((resolve) => setTimeout(resolve, 0));
      }
    }

    const dpsFinalKg = snap.mission!.propellants.lmDpsFuelKg + snap.mission!.propellants.lmDpsOxKg;
    expect(sawGearFull).toBe(true);
    expect(sawDoiBurn).toBe(true);
    expect(sawDoiPropulsionContract).toBe(true);
    expect(sawHandoff).toBe(true);
    expect(snap.stage.id).toBe("POWERED_DESCENT");
    expect(snap.phase).toBe("P68_LANDED");
    expect(snap.vehicle.touchdownStatus).toBe("LANDED_NOMINAL");
    expect(snap.companionBodies?.some((b) => b.id === "csm-columbia")).toBe(true);
    expect(dpsFinalKg).toBeGreaterThan(100);
    expect(dpsFinalKg).toBeLessThan(dpsInitialKg - 5_000);
  }, 90_000);

  it("honors ENGINE_STOP during DOI_BURN, enforces cross-phase propulsion & continuity flags, guards NaN dt, and clamps manual timeScale across stage presets", () => {
    const sim = new UnifiedMissionSimulation("LUNAR_ORBIT_DOI");
    let snap = sim.getSnapshot();
    expect(snap.mission!.continuousMission).toBe(false);

    // Non-finite dt guard
    const afterNan = sim.step(Number.NaN);
    expect(Number.isFinite(afterNan.simTimeSec)).toBe(true);

    // Step through LM_UNDOCKING (~35 s) until active DOI_BURN ignites LM DPS
    for (let s = 0; s < 50; s++) {
      snap = sim.step(1.0);
      if (snap.phase === "DOI_BURN" && snap.vehicle.dps.ignited) {
        break;
      }
    }
    expect(snap.phase).toBe("DOI_BURN");
    expect(snap.vehicle.dps.ignited).toBe(true);
    expect(snap.cislunar!.engineIgnited).toBe(false);
    expect(snap.cislunar!.activeEngine).toBe("NONE");

    // Crew ENGINE_STOP immediately terminates DOI DPS burn cleanly
    sim.handleCommand({ type: "ENGINE_STOP" });
    const afterStop = sim.step(0.1);
    expect(afterStop.vehicle.dps.ignited).toBe(false);
    expect(afterStop.vehicle.dps.thrustN).toBe(0);
    expect(afterStop.cislunar!.vgoMps).toBe(0);
    expect(afterStop.events.some((e) => e.title.includes("DOI ABORTED"))).toBe(true);

    // Manual 4096x time warp in CISLUNAR clamps to 16x upon loading a DESCENT preset
    sim.handleCommand({ type: "SET_TIME_SCALE", timeScale: 4096 });
    expect(sim.getSnapshot().timeScale).toBe(4096);
    const descentSnap = sim.loadPreset("PDI_FULL");
    expect(descentSnap.stage.id).toBe("POWERED_DESCENT");
    expect(descentSnap.timeScale).toBeLessThanOrEqual(16);
    expect(descentSnap.mission!.continuousMission).toBe(false);

    // LC-39A full-mission presets report continuousMission === true
    expect(sim.loadPreset("FULL_MISSION").mission!.continuousMission).toBe(true);
    expect(sim.loadPreset("LAUNCH_FULL").mission!.continuousMission).toBe(true);
  });
});
