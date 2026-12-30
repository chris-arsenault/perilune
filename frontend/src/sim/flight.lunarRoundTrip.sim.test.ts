import { describe, expect, it, onTestFinished } from "vitest";
import { guardCmcMemory } from "./memoryGuard.test-helper";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

describe("lunar orbit to the surface, back to Columbia and home", () => {
  it("flies LUNAR_ORBIT_DOI preset seamlessly from 110 km lunar orbit through LM_UNDOCKING, DOI_BURN, Powered Descent touchdown, Surface Stay, P12 Ascent, CSI/CDH/TPI/TPF, DOCKED_LUNAR_ORBIT, LM_JETTISON, TEI_BURN, TRANSEARTH_COAST, SM_JETTISON, ENTRY_PLASMA, CHUTES, and Pacific SPLASHDOWN with ZERO resets", async () => {
    const cmc = guardCmcMemory();
    onTestFinished(cmc.remove);
    const sim = new UnifiedMissionSimulation("LUNAR_ORBIT_DOI");
    cmc.startOver(); // The checkpoint is in: hands off from here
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
        expect(snap.klumpp.program).toBe(40);
        expect(sim.rom.name).toContain("LUMINARY");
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
    const spsAtLandingKg = snap.mission!.propellants.spsPropKg;
    const apsAtLandingKg = snap.mission!.propellants.lmApsPropKg;
    const rcsAtLandingKg = snap.mission!.propellants.lmRcsPropKg;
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

    // Continue seamlessly right past P68_LANDED -> Stage 4 SURFACE_STAY -> P12 ASCENT_BURN ->
    // Handoff 3 -> CSI -> CDH -> TPI -> TPF -> DOCKED_LUNAR_ORBIT with ZERO resets and the
    // exact same live CSM-107 Columbia carried unbroken across ALL legs!
    let sawSurfaceStay = false;
    let sawAscentBurn = false;
    let sawCsi = false;
    let sawCdh = false;
    let sawTpi = false;
    let sawTpf = false;
    let sawDocking = false;
    let prevGetSec = snap.mission!.missionElapsedSec;

    for (let iter = 0; iter < 25_000; iter++) {
      const dt =
        snap.mission!.activeLeg === "ASCENT" && snap.timeScale > 16
          ? Math.min(snap.timeScale * 0.05, 40)
          : 1.0;
      snap = sim.step(dt);

      expect(snap.mission!.missionElapsedSec).toBeGreaterThanOrEqual(prevGetSec - 1e-6);
      prevGetSec = snap.mission!.missionElapsedSec;

      if (snap.mission!.activeLeg === "ASCENT") {
        expect(snap.vehicle.dps.ignited).toBe(false);
        if (snap.phase === "SURFACE_STAY") sawSurfaceStay = true;
        if (snap.phase === "ASCENT_BURN") sawAscentBurn = true;
        if (snap.phase === "CSI_BURN") sawCsi = true;
        if (snap.phase === "CDH_BURN") sawCdh = true;
        if (snap.phase === "TPI_BURN") sawTpi = true;
        if (snap.phase === "TPF_BRAKING") sawTpf = true;
        if (snap.phase === "LUNAR_DOCKING") sawDocking = true;
        if (snap.phase === "DOCKED_LUNAR_ORBIT" && snap.ascent?.docked) {
          break;
        }
      }

      if ((iter + 1) % 30 === 0) {
        await new Promise<void>((resolve) => setTimeout(resolve, 0));
      }
    }

    expect(sawSurfaceStay).toBe(true);
    expect(sawAscentBurn).toBe(true);
    expect(sawCsi).toBe(true);
    expect(sawCdh).toBe(true);
    expect(sawTpi).toBe(true);
    expect(sawTpf).toBe(true);
    expect(sawDocking).toBe(true);
    expect(snap.stage.id).toBe("LUNAR_ASCENT_RENDEZVOUS");
    expect(snap.stage.frame.id).toBe("MOON_INERTIAL");
    expect(snap.phase).toBe("DOCKED_LUNAR_ORBIT");
    expect(snap.ascent!.docked).toBe(true);
    // From one ship's centre of mass to the other's
    expect(snap.ascent!.csmRangeM).toBeLessThan(12);
    expect(Math.abs(snap.ascent!.csmRangeRateMps)).toBeLessThan(0.01);
    expect(snap.mission!.handoffCount).toBe(2); // Handoff 2 (DOI->PDI) + Handoff 3 (Ascent->MCI)
    expect(snap.mission!.propellants.spsPropKg).toBeCloseTo(spsAtLandingKg, 4);
    expect(snap.mission!.propellants.lmApsPropKg).toBeLessThan(apsAtLandingKg - 1_800);
    expect(snap.mission!.propellants.lmApsPropKg).toBeGreaterThan(75);
    expect(snap.mission!.propellants.lmRcsPropKg).toBeLessThan(rcsAtLandingKg - 20);
    expect(snap.mission!.propellants.lmRcsPropKg).toBeGreaterThan(65);
    expect(snap.companionBodies?.find((b) => b.id === "csm-columbia")?.docked).toBe(true);

    // Continue seamlessly right past DOCKED_LUNAR_ORBIT -> Stage 5 LM_JETTISON -> TEI_BURN ->
    // TRANSEARTH_COAST -> SM_JETTISON -> Entry Interface Handoff -> ENTRY_PLASMA -> CHUTES ->
    // SPLASHDOWN carrying exact spsPropKg from LOI-2 unbroken to splashdown!
    let sawReturnLmJettison = false;
    let sawReturnTeiBurn = false;
    let sawReturnTransearthCoast = false;
    let sawReturnSmJettison = false;
    let sawReturnEntryPlasma = false;
    let sawReturnDrogue = false;
    let sawReturnMains = false;

    for (let iter = 0; iter < 30_000; iter++) {
      const dt =
        snap.mission!.activeLeg === "RETURN" &&
        snap.stage.frame.id === "EARTH_INERTIAL" &&
        snap.timeScale > 16
          ? Math.min(snap.timeScale * 0.05, 120)
          : 1.0;
      snap = sim.step(dt);

      expect(snap.mission!.missionElapsedSec).toBeGreaterThanOrEqual(prevGetSec - 1e-6);
      prevGetSec = snap.mission!.missionElapsedSec;

      if (snap.mission!.activeLeg === "RETURN") {
        const r = snap.reentry!;
        expect(snap.vehicle.dps.ignited).toBe(false);
        if (snap.phase === "LM_JETTISON" && r.lmJettisoned) sawReturnLmJettison = true;
        if (snap.phase === "TEI_BURN" && r.spsIgnited) sawReturnTeiBurn = true;
        if (snap.phase === "TRANSEARTH_COAST") sawReturnTransearthCoast = true;
        if (snap.phase === "SM_JETTISON" && r.smJettisoned) sawReturnSmJettison = true;
        if (snap.phase === "ENTRY_PLASMA") sawReturnEntryPlasma = true;
        if (r.drogueDeployed) sawReturnDrogue = true;
        if (r.mainChutesDeployed) sawReturnMains = true;
        if (snap.phase === "SPLASHDOWN" && r.splashedDown) {
          break;
        }
      }

      if ((iter + 1) % 30 === 0) {
        await new Promise<void>((resolve) => setTimeout(resolve, 0));
      }
    }

    expect(sawReturnLmJettison).toBe(true);
    expect(sawReturnTeiBurn).toBe(true);
    expect(sawReturnTransearthCoast).toBe(true);
    expect(sawReturnSmJettison).toBe(true);
    expect(sawReturnEntryPlasma).toBe(true);
    expect(sawReturnDrogue).toBe(true);
    expect(sawReturnMains).toBe(true);
    expect(snap.stage.id).toBe("TEI_REENTRY_SPLASHDOWN");
    expect(snap.stage.frame.id).toBe("EARTH_RECOVERY_ENU");
    expect(snap.phase).toBe("SPLASHDOWN");
    expect(snap.reentry!.splashedDown).toBe(true);
    expect([...cmc.outsideWrites]).toEqual([]);
    expect(cmc.powerUps).toBe(0);
    expect(snap.reentry!.splashdownSpeedMps!).toBeLessThan(11.0);
    expect(snap.reentry!.rangeToHornetM).toBeLessThan(5_000);
    // Exact 4 frame handoffs: DOI->PDI, Ascent->MCI, MCI->ECI Return, ECI->Recovery ENU Entry Interface!
    expect(snap.mission!.handoffCount).toBe(4);
    expect(snap.mission!.propellants.spsPropKg).toBeLessThan(spsAtLandingKg - 3_200);
    expect(snap.mission!.propellants.spsPropKg).toBeGreaterThan(200);
    expect(snap.mission!.propellants.smJettisoned).toBe(true);
  }, 900_000);
});
