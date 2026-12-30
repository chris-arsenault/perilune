import { expect, it } from "vitest";
import { ONCE_TUMBLED, randomAttitudes, worstTurn } from "./lgcAttitude.test-helper";

it("the LGC turns Eagle to the DOI attitude from where it once tumbled and 100 random attitudes", () => {
  const worst = worstTurn([ONCE_TUMBLED, ...randomAttitudes(100, 7)]);
  // The crew has about 600 s before ignition
  expect(worst.settledSec).toBeLessThan(150);
  expect(worst.peakRate).toBeLessThan(6);
  // Never closer to gimbal lock than where it started
  expect(worst.middleGrowth).toBeLessThan(2);
}, 120_000);
