import { describe, expect, it } from "vitest";
import type { Vec3 } from "../contracts";
import { cislunarCheckpoint } from "../mission-control";
import {
  CislunarPhysicsEngine,
  IDLE_CISLUNAR_ACTUATOR_COMMAND,
  type CislunarInitialCondition,
} from "./cislunarPhysics";
import { dockingGeometry } from "./docking";
import { join, momentumOf, velocityAt, without, type RigidBody } from "./rigidBody";
import { quatInvRotateVec, quatRotateVec, vecAdd, vecNorm, vecScale, vecSub } from "./vecMath";

const TICK = 0.025;
const IDLE = IDLE_CISLUNAR_ACTUATOR_COMMAND;

/** Momentum of some bodies about their own center of mass, and the velocity of that center. */
function account(bodies: readonly RigidBody[]) {
  const kg = bodies.reduce((sum, b) => sum + b.massKg, 0);
  const cg = bodies.reduce<Vec3>(
    (sum, b) => vecAdd(sum, vecScale(b.posM, b.massKg / kg)),
    [0, 0, 0]
  );
  const { linear, angular } = momentumOf(bodies, cg);
  return { kg, velocity: vecScale(linear, 1 / kg), angular };
}

const geometry = (engine: CislunarPhysicsEngine) => dockingGeometry(...engine.dockingBodies()!);

/** Columbia closing on Eagle from the docking checkpoint, a little off in every way. */
function approach(closingMps: number, sidewaysMps: number, rate: Vec3): CislunarPhysicsEngine {
  const init: CislunarInitialCondition = cislunarCheckpoint("TDE_DOCKING");
  const shove = quatRotateVec(init.attitude, [sidewaysMps, 0, closingMps]);
  return new CislunarPhysicsEngine({
    ...init,
    velocityEciMps: vecAdd(init.velocityEciMps, shove),
    angularVelocityBodyRadPerSec: rate,
  });
}

/** Coast to contact. Returns the accounts and the motion just before it and just after. */
function meet(engine: CislunarPhysicsEngine) {
  for (let i = 0; i < 8_000; i++) {
    const before = {
      ...account(engine.dockingPair()),
      gravity: engine.getSnapshot(false).state.accelerationEnuMps2,
      closingMps: geometry(engine).closingMps,
    };
    const { cislunar } = engine.step(TICK, IDLE);
    if (cislunar.dockingContact) {
      return { before, after: account(engine.dockingPair()), contact: cislunar.dockingContact };
    }
  }
  throw new Error("never reached the drogue");
}

function expectConserved({ before, after }: ReturnType<typeof meet>): void {
  const fell = vecScale(before.gravity, TICK);
  expect(vecNorm(vecSub(vecSub(after.velocity, before.velocity), fell))).toBeLessThan(2e-4);
  // The S-IVB's thrusters work through the tick too: 10 kN*m at the most
  expect(vecNorm(vecSub(after.angular, before.angular))).toBeLessThan(10_000 * 1.8 * TICK);
}

describe("momentum through transposition, docking and extraction", () => {
  it("is shared by the two when the probe captures", () => {
    const engine = approach(0.2, 0.004, [0, 0.0003, 0.0002]);
    const met = meet(engine);
    expect(met.contact.captured).toBe(true);
    expect(vecNorm(met.before.angular)).toBeGreaterThan(1_000);
    expectConserved(met);
    const [csm, target] = engine.dockingPair();
    expect(vecNorm(csm.omegaBody)).toBeGreaterThan(1e-5);
    expect(vecNorm(vecSub(velocityAt(csm, target.posM), target.velMps))).toBeLessThan(1e-6);
    // The S-IVB then steadies the pair, and no part of it drifts from the other.
    const apart = vecNorm(vecSub(csm.posM, target.posM));
    for (let i = 0; i < 60 / TICK; i++) engine.step(TICK, IDLE);
    const [held, holder] = engine.dockingPair();
    expect(vecNorm(held.omegaBody)).toBeLessThan(1e-4);
    expect(vecNorm(vecSub(held.posM, holder.posM))).toBeCloseTo(apart, 3);
  });

  it("is shared by the two when the probe bounces", () => {
    const engine = approach(0.7, 0.004, [0, 0.0003, 0]);
    const met = meet(engine);
    expect(met.contact.captured).toBe(false);
    expectConserved(met);
    const { closingMps } = geometry(engine);
    expect(closingMps).toBeCloseTo(-0.4 * met.before.closingMps, 2);
  });

  it("is kept when the springs part Eagle from the S-IVB", () => {
    const engine = approach(0.2, 0, [0, 0, 0]);
    meet(engine);
    for (let i = 0; i < 30 / TICK; i++) engine.step(TICK, IDLE);
    const before = account(engine.dockingPair());
    const [, target] = engine.dockingPair();
    const { state, companionBodies } = engine.step(TICK, { ...IDLE, extractLm: true });
    const s4b = companionBodies.find((c) => c.id === "s4b-spent")!;
    const [docked] = engine.dockingPair();
    const s4bKg = before.kg - docked.massKg;
    const parting = vecSub(state.velocityEnuMps, s4b.velocityMps);
    const alongAxis = quatInvRotateVec(target.attitude, parting);
    expect(alongAxis[2]).toBeCloseTo(0.25, 2);
    const common = vecScale(
      vecAdd(vecScale(state.velocityEnuMps, docked.massKg), vecScale(s4b.velocityMps, s4bKg)),
      1 / before.kg
    );
    const fell = vecScale(state.accelerationEnuMps2, TICK);
    expect(vecNorm(vecSub(vecSub(common, before.velocity), fell))).toBeLessThan(1e-3);
    expect(vecNorm(docked.omegaBody)).toBeLessThan(5e-4);
  });

  it("is divided by the parts of a turning stack when Columbia leaves", () => {
    const init = cislunarCheckpoint("TLI_FULL");
    const engine = new CislunarPhysicsEngine({
      ...init,
      angularVelocityBodyRadPerSec: [0.01, 0.02, 0.005],
    });
    const before = account(engine.dockingPair());
    const { state } = engine.step(TICK, { ...IDLE, separateLv: true });
    const [csm, target] = engine.dockingPair();
    const after = account([csm, target]);
    expect(after.kg).toBeCloseTo(before.kg, 6);
    const fell = vecScale(state.accelerationEnuMps2, TICK);
    expect(vecNorm(vecSub(vecSub(after.velocity, before.velocity), fell))).toBeLessThan(2e-4);
    const change = vecNorm(vecSub(after.angular, before.angular));
    expect(change).toBeLessThan(10_000 * 1.8 * TICK);
    expect(vecNorm(before.angular)).toBeGreaterThan(100 * change);
    // Both go on turning, so their centers of mass part.
    expect(vecNorm(vecSub(csm.velMps, target.velMps))).toBeGreaterThan(0.2);
    expect(vecNorm(target.omegaBody)).toBeGreaterThan(0.02);
  });

  it("comes out the same for a body taken apart and put together again", () => {
    const whole = {
      massKg: 10,
      cgBodyM: [0, 0, 1] as Vec3,
      inertia: [90, 0, 0, 0, 80, 0, 0, 0, 20] as const,
    };
    const part = {
      massKg: 4,
      cgBodyM: [0.2, 0, 2] as Vec3,
      inertia: [5, 0, 0, 0, 5, 0, 0, 0, 3] as const,
    };
    const rest = without(whole, part);
    const still = { velMps: [0, 0, 0], omegaBody: [0, 0, 0], attitude: [1, 0, 0, 0] } as const;
    const again = join(
      { ...part, ...still, posM: part.cgBodyM },
      { ...rest, ...still, posM: rest.cgBodyM }
    );
    expect(again.massKg).toBeCloseTo(10, 9);
    again.posM.forEach((x, i) => expect(x).toBeCloseTo(whole.cgBodyM[i], 9));
    again.inertia.forEach((x, i) => expect(x).toBeCloseTo(whole.inertia[i], 9));
  });
});
