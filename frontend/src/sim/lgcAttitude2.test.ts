import { expect, it } from "vitest";
import {
  ALSO_TUMBLED,
  attitudesAround,
  randomAttitudes,
  worstTurn,
} from "./lgcAttitude.test-helper";

it("the LGC turns Eagle to the DOI attitude from 100 more random attitudes and 12 near another that tumbled", () => {
  const worst = worstTurn([
    ...randomAttitudes(100, 1_234_567),
    ...attitudesAround(ALSO_TUMBLED, 12, 1),
  ]);
  // The crew has about 600 s before ignition
  expect(worst.settledSec).toBeLessThan(150);
  expect(worst.peakRate).toBeLessThan(6);
  // Never closer to gimbal lock than where it started
  expect(worst.middleGrowth).toBeLessThan(2);
}, 120_000);
