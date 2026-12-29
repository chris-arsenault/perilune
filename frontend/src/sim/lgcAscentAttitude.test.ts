import { describe, expect, it } from "vitest";
import { AgcAddr } from "../agc";
import { RAD_TO_DEG, type ObservatorySnapshot, type Quat } from "../contracts";
import { ASCENT_ERASABLE, FSW_ERASABLE, FSW_SCALES } from "../fsw";
import { vecNorm } from "../physics";
import { randomAttitudes } from "./lgcAttitude.test-helper";
import { UnifiedMissionSimulation } from "./unifiedMissionSimulation";

/** Outer, inner and middle gimbal to turn to (CDU units): the usual way Eagle faces Columbia. */
const GOAL_CDU = [320, 4_000, 0] as const;

const signedDeg = (cdu: number): number =>
  (((cdu + 49_152) % 32_768) - 16_384) / FSW_SCALES.CDU_LSB_PER_DEG;

function inOrbit(preset: "CSI_BURN" | "TPI_RENDEZVOUS") {
  const sim = new UnifiedMissionSimulation(preset);
  sim.step(5);
  const { flight } = sim["ascentLeg"]!;
  const { erasable } = sim["descentComputer"].cpu.memory;
  /** Put Eagle in another attitude, at rest, with an autopilot that has just started there. */
  const turnTo = (attitude: Quat): void => {
    const { positionEciM, velocityEciMps } = flight.eagle.state;
    flight.eagle.carry(positionEciM, velocityEciMps, attitude);
    flight.coast(0.01);
    erasable[FSW_ERASABLE.BA_NEXT] = 0; // Work out all the sines afresh: it keeps the old attitude's
    for (let i = 0; i < 3; i++) {
      erasable[FSW_ERASABLE.CDUX_PREV + i] = erasable[AgcAddr.CDUX + i];
      erasable[ASCENT_ERASABLE.WHX + i] = 0;
      erasable[ASCENT_ERASABLE.DHX + i] = 0;
      erasable[ASCENT_ERASABLE.APX + i] = 0;
    }
  };
  return { sim, flight, erasable, turnTo };
}

describe("the ascent stage's autopilot from any attitude", () => {
  it("turns Eagle to where she is told from 40 random attitudes", () => {
    const { flight, erasable, turnTo } = inOrbit("CSI_BURN");
    erasable[FSW_ERASABLE.PROG_ID] = 0; // Only the test commands angles now
    const middleDeg = () => Math.abs(signedDeg(erasable[AgcAddr.CDUZ]));
    for (const attitude of randomAttitudes(40, 7)) {
      turnTo(attitude);
      const startMiddleDeg = middleDeg();
      let peakMiddleDeg = startMiddleDeg;
      let peakRateDeg = 0;
      let steadySince = 0;
      for (let t = 0; t < 300 && t - steadySince < 5; t += 0.5) {
        GOAL_CDU.forEach((angle, i) => (erasable[FSW_ERASABLE.CDUX_CMD + i] = angle));
        flight.step(0.5);
        const rateDeg = vecNorm(flight.eagle.state.angularVelocityBodyRadPerSec) * RAD_TO_DEG;
        const offDeg = GOAL_CDU.map((goal, i) =>
          Math.abs(signedDeg((erasable[AgcAddr.CDUX + i] - goal + 32_768) % 32_768))
        );
        peakRateDeg = Math.max(peakRateDeg, rateDeg);
        peakMiddleDeg = Math.max(peakMiddleDeg, middleDeg());
        if (Math.max(...offDeg) > 2.6 || rateDeg > 0.5) steadySince = t;
      }
      expect(steadySince).toBeLessThan(220);
      expect(peakRateDeg).toBeLessThan(6);
      expect(peakMiddleDeg - startMiddleDeg).toBeLessThan(2);
    }
  }, 240_000);

  it("makes the TPI burn from random attitudes", async () => {
    for (const attitude of randomAttitudes(4, 11)) {
      const { sim, turnTo } = inOrbit("TPI_RENDEZVOUS");
      turnTo(attitude);
      let done = false;
      let snap: ObservatorySnapshot = sim.getSnapshot();
      const endSec = snap.simTimeSec + 1_300;
      let peakRateDeg = 0;
      for (let i = 1; !done && snap.simTimeSec < endSec; i++) {
        const beforeSec = snap.simTimeSec;
        snap = sim.step(snap.timeScale > 16 ? Math.min(snap.timeScale * 0.05, 40) : 1);
        const { angularVelocityBodyRadPerSec } = snap.vehicle;
        peakRateDeg = Math.max(peakRateDeg, vecNorm(angularVelocityBodyRadPerSec) * RAD_TO_DEG);
        done = snap.events.some((e) => e.title === "TPI COMPLETE");
        if (snap.simTimeSec === beforeSec) break; // Eagle has hit the Moon
        if (i % 30 === 0) await new Promise<void>((resolve) => setTimeout(resolve, 0));
      }
      expect(done).toBe(true);
      expect(sim["descentComputer"].readRendezvous().toGainMps).toBeLessThan(0.2);
      expect(peakRateDeg).toBeLessThan(6);
    }
  }, 400_000);
});
