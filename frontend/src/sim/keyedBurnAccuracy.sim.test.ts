import { describe, expect, it } from "vitest";
import { AGC_MCT_SEC, CSM_SPEC, type ManeuverPad } from "../contracts";
import { maneuverPadKeys } from "../crew";
import { cislunarCheckpoint } from "../mission-control";
import {
  CISLUNAR_CMC_REFSMMAT,
  CislunarPhysicsEngine,
  computeCislunarCmcGimbalAngles,
} from "../physics";
import { FIXED_TICK_SEC } from "./baseSimulation";
import { CislunarComputerHarness } from "./cislunarComputerHarness";

const DEG = 180 / Math.PI;

/** One burn keyed in on the way to the Moon: what it gained, and the thrust in every step (N). */
function fly(
  deltaVMps: number,
  spsPropellantKg: number,
  docked: boolean,
  rollOffDeg = 0,
  waitSec = 60
) {
  const init = cislunarCheckpoint("LOI_BURN");
  const physics = new CislunarPhysicsEngine({
    ...init,
    spsPropellantKg,
    ...(docked ? {} : { stackConfig: "CSM_FREE_TDE" as const }),
  });
  let step = physics.getSnapshot();
  const cmc = new CislunarComputerHarness();
  cmc.resetPlatform(CISLUNAR_CMC_REFSMMAT);
  cmc.resetSwitches("PGNS_AUTO");
  cmc.loadCheckpoint("LOI_BURN", step.state, step.cislunar);
  const [inner, middle, outer] = computeCislunarCmcGimbalAngles(
    step.state.attitude,
    CISLUNAR_CMC_REFSMMAT
  ).gimbalAnglesRad.map((a) => (a * DEG + 360) % 360);
  const pad: ManeuverPad = {
    kind: "MANEUVER_PAD",
    burn: "MCC2",
    tIgnSec: step.state.missionTimeSec + waitSec,
    deltaVMps,
    gimbalDeg: [(outer + rollOffDeg) % 360, middle, inner],
    directionEci: [0, 0, 1],
    burnSec: 0,
    onTarget: true,
  };
  const keys = [...maneuverPadKeys(pad)];
  const { totalMassKg } = step.state.mass;
  const thrustN: number[] = [];
  let gained = 0;
  let lit = false;
  let after = 0;
  for (let i = 0; after < 80 && i < 40 * (75 + 25 * deltaVMps); i++) {
    if (keys.length > 0 && i % 6 === 0) cmc.pressDskyKey(keys.shift()!);
    step = physics.step(FIXED_TICK_SEC, cmc.readActuators());
    gained += step.state.imu.sensedAccelBodyMps2[2] * FIXED_TICK_SEC;
    if (step.cislunar.engineIgnited) thrustN.push(step.cislunar.engineThrustN);
    if (step.cislunar.engineIgnited) lit = true;
    else if (lit) after++;
    cmc.pushSensors(step.state, step.pipaDeltaPulses, step.cislunar);
    cmc.advanceMcts(FIXED_TICK_SEC / AGC_MCT_SEC);
  }
  expect(lit).toBe(rollOffDeg === 0);
  const accelMps2 = CSM_SPEC.spsThrustVacN / totalMassKg;
  return { errorMps: gained - deltaVMps, thrustN, accelMps2 };
}

/**
 * How far off one burn may be (m/s). The accelerometers count whole pulses, so up to one is lost at
 * each end. The computer times the cutoff to 10 ms, from a count that reaches it every 25 ms.
 */
const PULSE_MPS = 0.0585;
const CUTOFF_TIMING_SEC = 0.01 + FIXED_TICK_SEC;
const allowedMps = (accelMps2: number) => 2 * PULSE_MPS + CUTOFF_TIMING_SEC * accelMps2;

describe("a burn keyed into P40 gives the velocity on its PAD", () => {
  it.each([
    { spsKg: 18_000, docked: true },
    { spsKg: 4_500, docked: false },
    { spsKg: 1_500, docked: false },
  ])(
    "to the grain of its pulses and timer, with $spsKg kg aboard, docked: $docked",
    ({ spsKg, docked }) => {
      for (const mps of [1.5, 2.37, 4.4, 10.2, 43.4]) {
        const { errorMps, accelMps2 } = fly(mps, spsKg, docked);
        expect(Math.abs(errorMps), `${mps} m/s`).toBeLessThan(allowedMps(accelMps2));
      }
    },
    60_000
  );

  it.each([
    { spsKg: 18_000, docked: true },
    { spsKg: 1_500, docked: false },
  ])(
    "neither long nor short on average, with $spsKg kg aboard, docked: $docked",
    ({ spsKg, docked }) => {
      // Sizes that fall evenly between 2 and 4 m/s. How long P40 has held the ship before ignition
      // moves the mean by 15 ms, so that varies too.
      const burns = Array.from({ length: 24 }, (_, i) =>
        fly(2 + 2 * ((0.618 * i) % 1), spsKg, docked, 0, 30 + 15 * (i % 3) + 0.01 * (i % 10))
      );
      const meanMps = burns.reduce((sum, { errorMps }) => sum + errorMps, 0) / burns.length;
      // The means are 12 ms late docked and 6 ms late alone. Without the computer's allowance they
      // would be 29 and 23 ms.
      expect(Math.abs(meanMps / burns[0].accelMps2)).toBeLessThan(0.017);
    },
    120_000
  );

  it("on the scale of a lunar orbit insertion", () => {
    const { errorMps, accelMps2 } = fly(203, 18_000, true);
    expect(Math.abs(errorMps)).toBeLessThan(allowedMps(accelMps2));
  }, 60_000);

  it("with an engine that is only ever on or off", () => {
    const { thrustN } = fly(2.37, 1_500, false);
    // The first and last steps hold the instants the valves moved
    const between = thrustN.slice(1, -1);
    expect(between.length).toBeGreaterThan(5);
    for (const n of between) expect(n).toBe(CSM_SPEC.spsThrustVacN);
  });

  it("stopping it between two looks at the accelerometers", () => {
    // Whole 0.1 s passes could only give steps of 0.68 m/s here
    const burnSec = [2.0, 2.2, 2.4, 2.6].map(
      (mps) =>
        (fly(mps, 1_500, false).thrustN.reduce((sum, n) => sum + n, 0) * FIXED_TICK_SEC) /
        CSM_SPEC.spsThrustVacN
    );
    for (let i = 1; i < burnSec.length; i++) {
      expect(burnSec[i] - burnSec[i - 1]).toBeGreaterThan(0.01);
      expect(burnSec[i] - burnSec[i - 1]).toBeLessThan(0.06);
    }
  }, 60_000);

  it("only once every gimbal is at its keyed angle, roll too", () => {
    // 120 degrees takes over 90 s, and ignition is 60 s away
    expect(fly(2.37, 18_000, true, 120).thrustN).toHaveLength(0);
  }, 30_000);
});
