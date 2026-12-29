import { afterEach, describe, expect, it, onTestFinished, vi } from "vitest";
import { MOON_OMEGA, type DskyKey, type GroundMessage, type Vec3 } from "../contracts";
import { ignitionTimeKeys, SELECT_P00_KEYS, SELECT_P63_KEYS } from "../crew";
import { FSW_ERASABLE } from "../fsw";
import {
  getMoonStateEci,
  LUNAR_EQUATOR_FRAME,
  quatRotateVec,
  tranquilityEnuToMoonInertial,
  vecAdd,
  vecDistance,
  vecScale,
  type LmOrbitPhysicsEngine,
} from "../physics";
import { RadioLink } from "../radio";
import { guardLgcMemory } from "./lgcMemoryGuard.test-helper";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

/** Change or drop (`null`) messages on their way to Eagle. */
function interfere(change: (message: GroundMessage) => GroundMessage | null): void {
  const real = RadioLink.prototype.receive;
  vi.spyOn(RadioLink.prototype, "receive").mockImplementation(function (this: RadioLink, t, pos) {
    return real.call(this, t, pos).flatMap((received) => {
      const message = change(received.message);
      return message ? [{ ...received, message }] : [];
    });
  });
}

/**
 * Fly from undocking to the surface, or until powered descent has been given up. The scripted
 * crew and the autopilot go off after the event titled `manualAfter`.
 */
function flyDown(manualAfter?: string, sim = new UnifiedMissionSimulation("LUNAR_ORBIT_DOI")) {
  const seen = new Map<string, string>();
  let snap = sim.getSnapshot();
  const endSec = snap.vehicle.missionTimeSec + 7_500;
  while (snap.vehicle.missionTimeSec < endSec) {
    snap = sim.step(snap.timeScale > 16 ? snap.timeScale * 0.05 : 0.5);
    for (const e of snap.events) seen.set(e.title, e.detail);
    if (manualAfter && seen.has(manualAfter)) {
      sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
    }
    if (snap.phase === "P68_LANDED" && snap.vehicle.touchdownStatus.startsWith("LANDED")) break;
    if (seen.has("NO POWERED DESCENT")) break;
  }
  return { sim, seen, snap, positionM: snap.vehicle.positionEnuM };
}

/** Shift the state vector in the uplink. The platform's axes are west, south and up at the site. */
function shiftUplink(offsetM: Vec3): void {
  interfere((message) => {
    if (message.kind !== "LGC_UPLINK") return message;
    const { posM, ...rest } = message.stateVector;
    const shifted: Vec3 = [posM[0] + offsetM[0], posM[1] + offsetM[1], posM[2] + offsetM[2]];
    return { ...message, stateVector: { ...rest, posM: shifted } };
  });
}

describe("powered descent is flown by the LGC from Mission Control's uplink and the crew's keys", () => {
  afterEach(() => vi.restoreAllMocks());

  it("lands near the site, and only the LGC writes its memory", () => {
    const guard = guardLgcMemory();
    onTestFinished(() => guard.remove());
    const { seen, snap, positionM } = flyDown();
    expect(seen.has("PDI — POWERED DESCENT IGNITION")).toBe(true);
    expect(snap.vehicle.touchdownStatus).toBe("LANDED_NOMINAL");
    expect(Math.hypot(positionM[0], positionM[1])).toBeLessThan(150);
    expect([...guard.outsideWrites]).toEqual([]);
    expect(guard.powerUps).toBe(1);
  }, 180_000);

  // An error in the uplink changes by the time of landing, because the LGC carries it along an
  // orbit: 3,000 m across the track shrinks to about 530 m, and 600 m along it grows to 940 m.
  it.each<[string, Vec3, Vec3]>([
    ["3,000 m south", [0, 3_000, 0], [290, 533, 0]],
    ["600 m east", [-600, 0, 0], [-945, -45, 0]],
  ])(
    "misses the site by an uplink error: %s",
    (_, errorM, missM) => {
      shiftUplink(errorM);
      const { sim, snap, positionM } = flyDown();
      expect(snap.phase).toBe("P68_LANDED");
      expect(Math.abs(positionM[0] - missM[0])).toBeLessThan(150);
      expect(Math.abs(positionM[1] - missM[1])).toBeLessThan(150);
      // The LGC does not know: by its own reckoning it is at the site.
      const believedM = sim["descentComputer"].readNavigation().posEnuM;
      expect(Math.hypot(believedM[0], believedM[1])).toBeLessThan(150);
    },
    180_000
  );

  it("lands softly with a state vector 300 m too high: the landing radar corrects height", () => {
    shiftUplink([0, 0, 300]);
    const { snap } = flyDown();
    expect(snap.vehicle.touchdownStatus).toBe("LANDED_NOMINAL");
    expect(Math.abs(snap.vehicle.touchdownVerticalSpeedMps!)).toBeLessThan(3);
  }, 180_000);

  it("stays in orbit when the uplink is lost, though the crew has the PAD", () => {
    interfere((message) => (message.kind === "LGC_UPLINK" ? null : message));
    const { seen, snap } = flyDown();
    expect(seen.has("PDI PAD RECEIVED")).toBe(true);
    expect(seen.get("NO POWERED DESCENT")).toMatch(/no state vector/);
    expect(snap.mission!.activeLeg).toBe("CISLUNAR");
  }, 120_000);

  it("stays in orbit when no message arrives", () => {
    interfere(() => null);
    const { seen, snap } = flyDown();
    expect(seen.get("NO POWERED DESCENT")).toMatch(/No descent PAD/);
    expect(snap.mission!.activeLeg).toBe("CISLUNAR");
  }, 120_000);

  it("stays in orbit when nobody selects P63", () => {
    const { seen, snap } = flyDown("PDI PAD RECEIVED");
    expect(seen.has("LGC UPLINK — STATE VECTOR & LANDING SITE")).toBe(true);
    expect(seen.get("NO POWERED DESCENT")).toMatch(/P63 was not running/);
    expect(snap.mission!.activeLeg).toBe("CISLUNAR");
  }, 120_000);

  it("does not light the engine with the autopilot off", () => {
    const { seen, snap } = flyDown("HANDOFF 2 — P63 AVERAGE-G");
    expect(seen.get("NO POWERED DESCENT")).toMatch(/alarm 1703/);
    expect(seen.has("PDI — POWERED DESCENT IGNITION")).toBe(false);
    expect(snap.vehicle.dps.thrustN).toBe(0);
  }, 120_000);

  it("changes only the axes when it hands over from orbit to descent", () => {
    const sim = new UnifiedMissionSimulation("LUNAR_ORBIT_DOI");
    const handOff = sim["performHandoff2CislunarToDescent"].bind(sim);
    let compared = false;
    sim["performHandoff2CislunarToDescent"] = (orbiting: LmOrbitPhysicsEngine) => {
      const before = structuredClone(orbiting.state);
      const carried = structuredClone(orbiting.carried);
      const { cpu } = sim["descentComputer"];
      const memory = cpu.memory.erasable.slice();
      handOff(orbiting);
      const after = sim["lmVehicle"];
      const back = tranquilityEnuToMoonInertial(
        after.positionEnuM,
        after.velocityEnuMps,
        after.attitude,
        after.missionTimeSec
      );
      const moon = getMoonStateEci(before.missionTimeSec);
      expect(after.missionTimeSec).toBe(before.missionTimeSec);
      expect(
        vecDistance(vecAdd(back.positionMciM, moon.positionEciM), before.positionEciM)
      ).toBeLessThan(1e-3);
      expect(
        vecDistance(vecAdd(back.velocityMciMps, moon.velocityEciMps), before.velocityEciMps)
      ).toBeLessThan(1e-6);
      const cosHalfTurn = back.attitudeMci.reduce((sum, q, i) => sum + q * before.attitude[i], 0);
      expect(Math.abs(cosHalfTurn)).toBeGreaterThan(1 - 1e-12);
      // The site's axes turn with the Moon, so the same spin differs by the Moon's own.
      const inertial = (rates: Vec3) => quatRotateVec(before.attitude, rates);
      const moonSpin = vecScale(LUNAR_EQUATOR_FRAME.basisZ, MOON_OMEGA);
      const spinBefore = inertial(before.angularVelocityBodyRadPerSec);
      const spinAfter = vecAdd(inertial(after.angularVelocityBodyRadPerSec), moonSpin);
      expect(Math.hypot(...spinBefore)).toBeGreaterThan(1e-5);
      expect(vecDistance(spinAfter, spinBefore)).toBeLessThan(1e-12);
      expect(after.mass.totalMassKg).toBeCloseTo(before.mass.totalMassKg, 6);
      expect(after.propellant).toMatchObject({
        dpsFuelKg: before.dpsFuelKg,
        dpsOxidizerKg: before.dpsOxidizerKg,
        rcsPropellantKg: before.rcsPropellantKg,
      });
      expect(sim["lmPhysics"]["slosh"]).toEqual(carried.slosh);
      expect(after.dps).toEqual(carried.dps);
      expect(after.rcsJets).toEqual(carried.rcsJets);
      expect(after.imu).toEqual(carried.imu);
      expect(sim["lmPhysics"]["rcsMinImpulseCreditSec"]).toEqual(carried.rcsMinImpulseCreditSec);
      expect(cpu.memory.erasable).toEqual(memory);
      compared = true;
    };
    let snap = sim.getSnapshot();
    const endSec = snap.vehicle.missionTimeSec + 7_500;
    while (!compared && snap.vehicle.missionTimeSec < endSec) {
      snap = sim.step(snap.timeScale > 16 ? snap.timeScale * 0.05 : 0.5);
    }
    expect(compared).toBe(true);
  }, 120_000);

  it("follows the LGC, not the PAD, when the ignition time is keyed 40 s late", () => {
    const sim = new UnifiedMissionSimulation("LUNAR_ORBIT_DOI");
    const crew = sim["cislunarCrew"];
    const schedule = crew.scheduleProcedure.bind(crew);
    let keyedSec = 0;
    crew.scheduleProcedure = (procedure) => {
      let keys: readonly DskyKey[] = procedure.keys;
      if (procedure.id === "cont-PDI-tig") {
        keyedSec = sim["crewPads"].descent!.tIgnSec + 40;
        keys = ignitionTimeKeys(keyedSec);
      }
      schedule({ ...procedure, keys });
    };
    const { seen, snap } = flyDown(undefined, sim);
    expect(seen.has("NO POWERED DESCENT")).toBe(false);
    const litSec = Number(/T\+([\d.]+) s/.exec(seen.get("PDI — POWERED DESCENT IGNITION")!)![1]);
    expect(Math.abs(litSec - keyedSec)).toBeLessThan(2);
    expect(snap.vehicle.touchdownStatus).toBe("LANDED_NOMINAL");
  }, 180_000);

  it("logs the alarm and gives it as the reason when the LGC refuses P63", () => {
    // A state vector on the far side of the Moon
    interfere((message) => {
      if (message.kind !== "LGC_UPLINK") return message;
      const { tSec, posM, velMps } = message.stateVector;
      const flip = (v: Vec3): Vec3 => [-v[0], -v[1], -v[2]];
      return { ...message, stateVector: { tSec, posM: flip(posM), velMps: flip(velMps) } };
    });
    const { seen, snap } = flyDown();
    expect(seen.get("PROGRAM ALARM 1410")).toMatch(/did not restart/);
    expect(seen.get("NO POWERED DESCENT")).toMatch(/alarm 1410/);
    expect(snap.mission!.activeLeg).toBe("CISLUNAR");
  }, 120_000);

  it("types the ignition time again when MANUAL interrupted the keys", () => {
    const sim = new UnifiedMissionSimulation("LUNAR_ORBIT_DOI");
    let interruptedKeys = 0;
    const step = sim.step.bind(sim);
    sim.step = (dtSec: number) => {
      const crew = sim["cislunarCrew"];
      if (sim["descentPadKeyedSec"] !== null && crew["keyQueue"].length > 0 && !interruptedKeys) {
        interruptedKeys = crew["keyQueue"].length;
        sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
        step(2);
        sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "AUTO" });
      }
      return step(dtSec);
    };
    const { seen, snap } = flyDown(undefined, sim);
    expect(interruptedKeys).toBeGreaterThan(5);
    expect(seen.has("PDI — POWERED DESCENT IGNITION")).toBe(true);
    expect(snap.vehicle.touchdownStatus).toBe("LANDED_NOMINAL");
  }, 180_000);

  /** Fly down, and leave P63 `beforeSec` before ignition. With `again`, select it once more. */
  function flyLeavingP63(beforeSec: number, again: boolean, alarm = 0) {
    const sim = new UnifiedMissionSimulation("LUNAR_ORBIT_DOI");
    const step = sim.step.bind(sim);
    const type = (keys: readonly DskyKey[]) => {
      for (const key of keys) {
        sim.handleCommand({ type: "DSKY_KEY", key });
        step(0.2);
      }
    };
    let left = false;
    sim.step = (dtSec: number) => {
      const { inP63, tIgnSec } = sim["descentComputer"].readDescentPreparation();
      const nowSec = sim.getSnapshot().vehicle.missionTimeSec;
      if (!left && inP63 && nowSec > tIgnSec - beforeSec) {
        left = true;
        const { erasable } = sim["descentComputer"].cpu.memory;
        if (alarm) erasable[FSW_ERASABLE.LAST_ALARM] = alarm;
        type(SELECT_P00_KEYS);
        step(1);
        if (again) type(SELECT_P63_KEYS);
      }
      return step(dtSec);
    };
    return flyDown(undefined, sim);
  }

  it("does not say the descent is off when the crew leaves P63 and selects it again", () => {
    const { seen, snap } = flyLeavingP63(120, true);
    expect(seen.get("P63 ENDED BEFORE IGNITION")).toMatch(/crew left P63/);
    expect(seen.has("NO POWERED DESCENT")).toBe(false);
    expect(snap.vehicle.touchdownStatus).toBe("LANDED_NOMINAL");
  }, 180_000);

  it.each([
    ["in orbit", 120],
    ["after the handoff", 6],
  ])(
    "does not blame an alarm that happens to be up when the crew leaves P63: %s",
    (_, beforeSec) => {
      const { seen, snap } = flyLeavingP63(beforeSec, false, 0o1202);
      expect(seen.get("P63 ENDED BEFORE IGNITION")).toMatch(/crew left P63/);
      expect(seen.get("NO POWERED DESCENT")).toMatch(/crew left P63/);
      expect(snap.vehicle.dps.thrustN).toBe(0);
    },
    180_000
  );
});
