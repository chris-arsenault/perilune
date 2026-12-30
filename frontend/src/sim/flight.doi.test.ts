import { afterEach, describe, expect, it, vi } from "vitest";
import type { ManeuverPad, Quat, Vec3, VehicleState6Dof } from "../contracts";
import { PadBook } from "../crew";
import {
  LM_DOCKED_TO_CSM,
  quatConj,
  quatInvRotateVec,
  quatMul,
  quatRotateVec,
  SEPARATION_MPS,
  vecSub,
} from "../physics";
import { ALSO_TUMBLED, ONCE_TUMBLED } from "./lgcAttitude.test-helper";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

const CUTOFF = "DOI CUTOFF — DESCENT TRANSFER ORBIT";

/** Fly from undocking until powered descent starts or `endSec` after undocking. */
function flyDoi(endSec: number, manual = false) {
  const sim = new UnifiedMissionSimulation("LUNAR_ORBIT_DOI");
  if (manual) sim.handleCommand({ type: "SET_OPERATION_MODE", mode: "MANUAL" });
  const seen = new Map<string, string>();
  let snap = sim.getSnapshot();
  const startSec = snap.vehicle.missionTimeSec;
  let lit = false;
  let peakRateRadPerSec = 0;
  while (snap.vehicle.missionTimeSec < startSec + endSec) {
    snap = sim.step(snap.timeScale > 16 ? snap.timeScale * 0.05 : 0.25);
    lit ||= snap.vehicle.dps.ignited;
    peakRateRadPerSec = Math.max(
      peakRateRadPerSec,
      Math.hypot(...snap.vehicle.angularVelocityBodyRadPerSec)
    );
    for (const e of snap.events) seen.set(e.title, e.detail);
    if (snap.mission!.activeLeg !== "CISLUNAR") break;
  }
  return { seen, lit, snap, peakRateDegPerSec: (peakRateRadPerSec * 180) / Math.PI };
}

function alterDoiPad(change: Partial<ManeuverPad>): void {
  const real = PadBook.prototype.pad;
  vi.spyOn(PadBook.prototype, "pad").mockImplementation(function (this: PadBook, burn) {
    const pad = real.call(this, burn);
    return burn === "DOI" && pad ? { ...pad, ...change } : pad;
  });
}

/** Hold Columbia so that Eagle leaves it in this attitude. */
function undockAt(eagle: Quat): void {
  interface Undocking {
    cislunarStep: { state: VehicleState6Dof };
    beginLmUndocking(): void;
  }
  const proto = UnifiedMissionSimulation.prototype as unknown as Undocking;
  const real = proto.beginLmUndocking;
  vi.spyOn(proto, "beginLmUndocking").mockImplementation(function (this: Undocking) {
    const attitude = quatMul(eagle, quatConj(LM_DOCKED_TO_CSM));
    const { state } = this.cislunarStep;
    this.cislunarStep = { ...this.cislunarStep, state: { ...state, attitude } };
    real.call(this);
  });
}

describe("DOI is flown by the LGC from what the crew keys in", () => {
  afterEach(() => vi.restoreAllMocks());

  it("reaches a 15 km perilune with the right PAD", () => {
    const { seen, snap } = flyDoi(5_000);
    expect(seen.get(CUTOFF)).toMatch(/LGC P40 cut off after 2\d\.\d/);
    const periluneKm = Number(/Perilune ([\d.]+) km/.exec(seen.get(CUTOFF) ?? "")?.[1]);
    expect(Math.abs(periluneKm - 15.24)).toBeLessThan(0.15);
    expect(snap.mission!.activeLeg).toBe("DESCENT");
    expect(snap.vehicle.altitudeM).toBeGreaterThan(14_500);
    expect(snap.vehicle.altitudeM).toBeLessThan(16_000);
  }, 120_000);

  it("parts the two where they are, and Columbia backs away", () => {
    interface Insides {
      cislunarStep: { state: VehicleState6Dof };
      csmOrbital: { posEci: Vec3; velEci: Vec3; attitude: Quat };
    }
    const sim = new UnifiedMissionSimulation("LUNAR_ORBIT_DOI");
    const { cislunarStep, csmOrbital: csm } = sim as unknown as Insides;
    const { state } = cislunarStep;
    const { vehicle } = sim.getSnapshot();
    expect(csm.attitude).toEqual(state.attitude);
    // Her hull stays put while the centre of mass goes from the stack's to her own
    const moved = quatInvRotateVec(state.attitude, vecSub(csm.posEci, state.positionEnuM));
    expect(Math.hypot(moved[0], moved[1])).toBeLessThan(0.1);
    expect(moved[2]).toBeLessThan(0);
    const apart = vecSub(vehicle.positionEnuM, csm.posEci);
    expect(Math.hypot(...apart)).toBeLessThan(10);
    const push = vecSub(vehicle.velocityEnuMps, csm.velEci);
    expect(Math.hypot(...push)).toBeCloseTo(SEPARATION_MPS, 2);
    // She keeps that attitude through the descent
    for (let i = 0; i < 20; i++) sim.step(20);
    expect(csm.attitude).toEqual(state.attitude);
  }, 30_000);

  it("starts from the attitude Eagle has when docked, as docking and the 3D view have it", () => {
    undockAt(ONCE_TUMBLED);
    const { attitude } = new UnifiedMissionSimulation("LUNAR_ORBIT_DOI").getSnapshot().vehicle;
    const [w] = quatMul(quatConj(ONCE_TUMBLED), attitude);
    expect(Math.abs(w)).toBeGreaterThan(0.99999);
    // `cislunarScene` draws the docked Eagle with X and Z reversed
    expect(quatRotateVec(LM_DOCKED_TO_CSM, [1, 2, 3])).toEqual([-1, 2, -3]);
  });

  it.each([
    ["one", ONCE_TUMBLED],
    ["another", ALSO_TUMBLED],
  ])(
    "lights the engine from %s attitude that once made Eagle tumble",
    (_, attitude) => {
      undockAt(attitude);
      const { seen, lit, peakRateDegPerSec } = flyDoi(700);
      expect(peakRateDegPerSec).toBeLessThan(6);
      expect(lit).toBe(true);
      expect(seen.get(CUTOFF)).toMatch(/LGC P40 cut off after 2\d\.\d/);
    },
    120_000
  );

  it("does not start down after a burn that is too small", () => {
    alterDoiPad({ deltaVMps: 5 });
    const { seen, snap } = flyDoi(5_000);
    const cutoff = seen.get(CUTOFF) ?? "";
    expect(Math.abs(Number(/after ([\d.]+) m\/s/.exec(cutoff)?.[1]) - 5)).toBeLessThan(0.15);
    expect(seen.has("NO POWERED DESCENT")).toBe(true);
    expect(snap.mission!.activeLeg).toBe("CISLUNAR");
  }, 300_000);

  it("does not burn when nobody keys the PAD in", () => {
    const { seen, lit, snap } = flyDoi(660, true);
    expect(lit).toBe(false);
    expect(seen.has("DOI NOT FLOWN")).toBe(true);
    expect(snap.phase).toBe("LUNAR_ORBIT");
  }, 120_000);
});
