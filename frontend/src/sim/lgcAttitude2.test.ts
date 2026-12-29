import { expect, it } from "vitest";
import { randomAttitudes, worstTurn } from "./lgcAttitude.test-helper";

it("the LGC turns Eagle to the DOI attitude from 100 more random attitudes", () => {
  const worst = worstTurn(randomAttitudes(100, 1_234_567));
  // The crew has about 600 s before ignition
  expect(worst.settledSec).toBeLessThan(150);
  expect(worst.peakRate).toBeLessThan(6);
  // Never closer to gimbal lock than where it started
  expect(worst.middleGrowth).toBeLessThan(2);
}, 120_000);
