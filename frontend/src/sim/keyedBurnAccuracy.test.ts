import { describe, expect, it } from "vitest";
import { AGC_MCT_SEC, type ManeuverPad } from "../contracts";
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

/** True velocity gained (m/s) beyond what the crew keyed, for one burn from lunar approach. */
function burnError(deltaVMps: number, spsPropellantKg: number, docked: boolean): number {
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
    tIgnSec: step.state.missionTimeSec + 60,
    deltaVMps,
    gimbalDeg: [outer, middle, inner],
    directionEci: [0, 0, 1],
    burnSec: 0,
    onTarget: true,
  };
  const keys = [...maneuverPadKeys(pad)];
  let gained = 0;
  let lit = false;
  let after = 0;
  for (let i = 0; after < 80 && i < 40 * (75 + 25 * deltaVMps); i++) {
    if (keys.length > 0 && i % 6 === 0) cmc.pressDskyKey(keys.shift()!);
    step = physics.step(FIXED_TICK_SEC, cmc.readActuators());
    gained += step.state.imu.sensedAccelBodyMps2[2] * FIXED_TICK_SEC;
    if (step.cislunar.engineIgnited) lit = true;
    else if (lit) after++;
    cmc.pushSensors(step.state, step.pipaDeltaPulses, step.cislunar);
    cmc.advanceMcts(FIXED_TICK_SEC / AGC_MCT_SEC);
  }
  expect(lit).toBe(true);
  return gained - deltaVMps;
}

describe("a burn keyed into P40 gives the velocity on its PAD", () => {
  it.each([
    { spsKg: 18_000, docked: true },
    { spsKg: 1_500, docked: false },
  ])(
    "whatever its size, with $spsKg kg aboard, docked: $docked",
    ({ spsKg, docked }) => {
      const errors = [0.1, 0.3, 1.05, 2.37, 10.2, 43.4].map((mps) => burnError(mps, spsKg, docked));
      // The computer looks at its pulses (0.0585 m/s each) every 0.1 s, so single burns scatter by
      // a couple of them. The scatter has to centre on nothing.
      for (const e of errors) expect(Math.abs(e)).toBeLessThan(0.15);
      const mean = errors.reduce((sum, e) => sum + e, 0) / errors.length;
      expect(Math.abs(mean)).toBeLessThan(0.05);
    },
    60_000
  );

  it("on the scale of a lunar orbit insertion", () => {
    expect(Math.abs(burnError(203, 18_000, true))).toBeLessThan(0.08);
  }, 60_000);
});
