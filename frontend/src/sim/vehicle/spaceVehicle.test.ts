import { describe, expect, it } from "vitest";
import { DEFAULT_PERTURBATIONS, ZERO_VEC3 } from "../../contracts";
import { lunarOrbitCheckpoint } from "../../mission-control";
import { createInitialFullPropellantTree } from "../../physics";
import { SpaceVehicle } from "./spaceVehicle";

describe("SpaceVehicle (AS-506 Assembly)", () => {
  it("composes saturnV, columbia, and eagle with synchronized initial propellants", () => {
    const vehicle = new SpaceVehicle(DEFAULT_PERTURBATIONS);
    const initial = createInitialFullPropellantTree();

    expect(vehicle.saturnV).toBeDefined();
    expect(vehicle.columbia).toBeDefined();
    expect(vehicle.eagle).toBeDefined();
    expect(vehicle.handoffCount).toBe(0);
    expect(vehicle.propTree).toEqual(initial);
    expect(vehicle.saturnV.s1cPropKg).toBe(initial.s1cPropKg);
    expect(vehicle.saturnV.s2PropKg).toBe(initial.s2PropKg);
    expect(vehicle.saturnV.s4bPropKg).toBe(initial.s4bPropKg);
  });

  it("preserves exact Block II CMC CPU continuity between columbia.launchCmc and columbia.cmc", () => {
    const vehicle = new SpaceVehicle(DEFAULT_PERTURBATIONS);
    expect(vehicle.columbia.launchCmc.cpu).toBe(vehicle.columbia.cmc.cpu);
    // Eagle's LGC is a physically separate Block II AGC computer
    expect(vehicle.eagle.lgc.cpu).not.toBe(vehicle.columbia.cmc.cpu);
  });

  it("keeps Saturn V stage propellant mirrors synchronized when propTree is updated", () => {
    const vehicle = new SpaceVehicle(DEFAULT_PERTURBATIONS);
    vehicle.setPropTree({
      ...createInitialFullPropellantTree(),
      s1cPropKg: 0,
      s2PropKg: 0,
      s4bPropKg: 74_250,
    });

    expect(vehicle.saturnV.s1cPropKg).toBe(0);
    expect(vehicle.saturnV.s2PropKg).toBe(0);
    expect(vehicle.saturnV.s4bPropKg).toBe(74_250);

    vehicle.propTree.s4bPropKg = 12_345;
    vehicle.syncSaturnVStagePropellants();
    expect(vehicle.saturnV.s4bPropKg).toBe(12_345);
  });

  it("resets handoffs, propellants, Columbia caches, and Eagle state cleanly across presets", () => {
    const vehicle = new SpaceVehicle(DEFAULT_PERTURBATIONS);
    const init = lunarOrbitCheckpoint();
    vehicle.columbia.cislunarStep = vehicle.columbia.cislunarPhysics.resetFromExactEciState(init);
    vehicle.columbia.cachedPredictedArc = [
      [1, 2, 3],
      [4, 5, 6],
    ];
    vehicle.columbia.simTimeSincePredictSec = 42;
    vehicle.columbia.coastAgcAccumSec = 19;
    vehicle.handoffCount = 3;

    vehicle.undockEagle({
      resolveEagleControlMode: () => "PGNS_AUTO",
      onUndocked: () => {},
      triggerCallout: () => {},
      recordEvent: () => {},
    });

    expect(vehicle.eagle.orbitPhysics).not.toBeNull();
    expect(vehicle.columbia.csmOrbital).not.toBeNull();
    expect(vehicle.eagle.cachedPredictedArc.length).toBeGreaterThan(1);
    expect(vehicle.eagle.hasLiveCsmCompanion).toBe(true);

    vehicle.resetForPreset();

    const initial = createInitialFullPropellantTree();
    expect(vehicle.handoffCount).toBe(0);
    expect(vehicle.propTree).toEqual(initial);
    expect(vehicle.saturnV.s1cPropKg).toBe(initial.s1cPropKg);
    expect(vehicle.saturnV.s2PropKg).toBe(initial.s2PropKg);
    expect(vehicle.saturnV.s4bPropKg).toBe(initial.s4bPropKg);

    // Columbia caches & undocked state cleared
    expect(vehicle.columbia.cachedPredictedArc).toEqual([]);
    expect(vehicle.columbia.simTimeSincePredictSec).toBe(0);
    expect(vehicle.columbia.coastAgcAccumSec).toBe(0);
    expect(vehicle.columbia.csmOrbital).toBeNull();
    expect(vehicle.columbia.columbiaRanToSec).toBeNull();

    // Eagle caches & flight state cleared
    expect(vehicle.eagle.orbitPhysics).toBeNull();
    expect(vehicle.eagle.ascentLeg).toBeNull();
    expect(vehicle.eagle.cachedPredictedArc).toEqual([]);
    expect(vehicle.eagle.simTimeSincePredictSec).toBe(0);
    expect(vehicle.eagle.coastAgcAccumSec).toBe(0);
    expect(vehicle.eagle.hasLiveCsmCompanion).toBe(false);
    expect(vehicle.eagle.cachedCsmCompanionEnu).toBeNull();
    expect(vehicle.eagle.gearDeployElapsedSec).toBe(0);
    expect(vehicle.eagle.gearLockedLogged).toBe(false);
    expect(vehicle.eagle.pdiEstimatedTimeSec).toBeNull();
  });

  it("isolates Eagle orbital coast accumulators and predicted arc from Columbia", () => {
    const vehicle = new SpaceVehicle(DEFAULT_PERTURBATIONS);
    const init = lunarOrbitCheckpoint();
    vehicle.columbia.cislunarStep = vehicle.columbia.cislunarPhysics.resetFromExactEciState(init);

    // Seed distinctive Columbia caches prior to undocking
    const columbiaArc = [[10, 20, 30] as const, [40, 50, 60] as const];
    vehicle.columbia.cachedPredictedArc = columbiaArc;
    vehicle.columbia.coastAgcAccumSec = 17.5;
    vehicle.columbia.simTimeSincePredictSec = 33.0;

    vehicle.undockEagle({
      resolveEagleControlMode: () => "PGNS_AUTO",
      onUndocked: () => {},
      triggerCallout: () => {},
      recordEvent: () => {},
    });

    // Undocking populates Eagle's own arc without touching Columbia's caches
    expect(vehicle.eagle.cachedPredictedArc.length).toBeGreaterThan(1);
    expect(vehicle.eagle.coastAgcAccumSec).toBe(0);
    expect(vehicle.eagle.simTimeSincePredictSec).toBe(0);
    expect(vehicle.columbia.cachedPredictedArc).toBe(columbiaArc);
    expect(vehicle.columbia.coastAgcAccumSec).toBe(17.5);
    expect(vehicle.columbia.simTimeSincePredictSec).toBe(33.0);

    // High-warp coast on Eagle updates only Eagle's accumulators and arc
    vehicle.eagle.stepHighWarpOrbitCoast({
      hSec: 2.0,
      cislunarStepState: vehicle.columbia.cislunarStep.state,
      propTree: vehicle.propTree,
      coastColumbia: (hSec) =>
        vehicle.columbia.coastInLunarOrbit(vehicle.eagle.orbitalTimeSec - hSec, hSec),
      recordEvent: () => {},
      recordPosition: () => {},
      onOrbitWatch: () => {},
    });

    expect(vehicle.eagle.coastAgcAccumSec).toBeCloseTo(2.0, 9);
    expect(vehicle.columbia.coastAgcAccumSec).toBe(17.5);

    vehicle.eagle.refreshOrbitalArc();
    expect(vehicle.eagle.simTimeSincePredictSec).toBe(0);
    expect(vehicle.columbia.simTimeSincePredictSec).toBe(33.0);
    expect(vehicle.columbia.cachedPredictedArc).toBe(columbiaArc);
    expect(vehicle.eagle.cachedPredictedArc).not.toBe(columbiaArc);
    expect(vehicle.eagle.orbitalState).not.toBeNull();
    expect(vehicle.eagle.orbitalState!.posEci).not.toEqual(ZERO_VEC3);
  });
});
