import { expect } from "vitest";
import type { ObservatorySnapshot, SimScenarioPreset } from "../contracts";
import { MissionSimulation } from "./missionSimulation";

/**
 * Fly a scenario closed-loop strictly under Block II AGC opcode control until
 * settled touchdown or timeout, returning the final snapshot and peak telemetry.
 */
export async function flyScenarioToLanding(
  preset: SimScenarioPreset,
  maxFlightSec: number,
  stepSec = 0.05
): Promise<{
  sim: MissionSimulation;
  finalSnap: ObservatorySnapshot;
  phasesSeen: Set<string>;
  elapsedFlightSec: number;
  touchdownTimeSec: number | null;
  touchdownPosEnuM: readonly [number, number, number] | null;
  minEastM: number;
  maxPitchDuringPitchoverDeg: number;
  maxPredictedBackwardStepM: number;
}> {
  const sim = new MissionSimulation(preset);
  const phasesSeen = new Set<string>();
  let snap = sim.getSnapshot();
  phasesSeen.add(snap.phase);

  const startTime = snap.simTimeSec;
  let settledExtraSec = 0;
  let touchdownTimeSec: number | null = null;
  let touchdownPosEnuM: readonly [number, number, number] | null = null;
  let minEastM = snap.vehicle.positionEnuM[0];
  let maxPitchDuringPitchoverDeg = -Infinity;
  let maxPredictedBackwardStepM = 0;
  const yieldStride = Math.max(20, Math.round(15 / stepSec));
  let iter = 0;

  while (snap.simTimeSec - startTime < maxFlightSec) {
    snap = sim.step(stepSec);
    phasesSeen.add(snap.phase);

    const v = snap.vehicle;
    if (v.positionEnuM[0] < minEastM) {
      minEastM = v.positionEnuM[0];
    }
    if (v.missionTimeSec >= 490 && v.missionTimeSec <= 550) {
      const pitchDeg = sim.getAgcNavStateDebug().pitchDeg;
      if (pitchDeg > maxPitchDuringPitchoverDeg) {
        maxPitchDuringPitchoverDeg = pitchDeg;
      }
    }
    if (
      (snap.phase === "P63_BRAKING" || snap.phase === "P64_APPROACH") &&
      v.positionEnuM[0] > snap.klumpp.targetPosEnuM[0] + 10
    ) {
      const pts = snap.predictedTrajectoryEnuM;
      for (let k = 1; k < pts.length; k++) {
        const back = pts[k][0] - pts[k - 1][0];
        if (back > maxPredictedBackwardStepM) {
          maxPredictedBackwardStepM = back;
        }
      }
    }

    if (v.touchdownStatus === "CRASHED" || v.touchdownStatus === "ABORTED") {
      break;
    }
    if (v.touchdownStatus === "LANDED_NOMINAL" || v.touchdownStatus === "LANDED_HARD") {
      if (touchdownTimeSec === null) {
        touchdownTimeSec = v.missionTimeSec;
        touchdownPosEnuM = v.positionEnuM;
      }
      settledExtraSec += stepSec;
      if (settledExtraSec >= 0.5) {
        break;
      }
    }

    iter += 1;
    if (iter % yieldStride === 0) {
      await new Promise((resolve) => {
        setTimeout(resolve, 0);
      });
    }
  }

  return {
    sim,
    finalSnap: snap,
    phasesSeen,
    elapsedFlightSec: snap.simTimeSec - startTime,
    touchdownTimeSec,
    touchdownPosEnuM,
    minEastM,
    maxPitchDuringPitchoverDeg,
    maxPredictedBackwardStepM,
  };
}

type FlightResult = Awaited<ReturnType<typeof flyScenarioToLanding>>;

export function expectNominalDescent(run: FlightResult): void {
  const v = run.finalSnap.vehicle;
  expect(run.phasesSeen.has("P63_BRAKING")).toBe(true);
  expect(run.phasesSeen.has("P64_APPROACH")).toBe(true);
  expect(run.phasesSeen.has("P65_AUTO_LAND")).toBe(true);
  expect(v.touchdownStatus).toBe("LANDED_NOMINAL");
  expect(Math.abs(v.touchdownVerticalSpeedMps ?? 99)).toBeLessThanOrEqual(3.0);
  expect(v.touchdownHorizontalSpeedMps ?? 99).toBeLessThanOrEqual(1.2);
  expect(v.touchdownTiltDeg ?? 99).toBeLessThanOrEqual(12.0);
  expect(v.propellant.dpsPropellantTotalKg).toBeGreaterThan(750);
  expect(v.dps.ignited).toBe(false);
  // Survived historical 1202 & 1201 alarms autonomously during full PDI descent!
  expect(run.finalSnap.agc.restartCount).toBeGreaterThanOrEqual(2);
  // No boomerang overshoot & no High Gate pitchover tumble past vertical!
  expect(run.minEastM).toBeGreaterThan(-600);
  expect(run.maxPitchDuringPitchoverDeg).toBeLessThan(0);
  expect(run.maxPredictedBackwardStepM).toBeLessThan(1.0);
  // Tight inertial + radar navigation accuracy: landed within < 75 m of Tranquility Base (0, 0)
  expect(Math.hypot(v.positionEnuM[0], v.positionEnuM[1])).toBeLessThan(75);
  const nav = run.sim.getAgcNavStateDebug();
  expect(
    Math.hypot(nav.posEnuM[0] - v.positionEnuM[0], nav.posEnuM[1] - v.positionEnuM[1])
  ).toBeLessThan(50);
}
