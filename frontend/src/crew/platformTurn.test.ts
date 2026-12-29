import { expect, it } from "vitest";
import { PlatformTurn, type PlatformTurnStep } from "./platformTurn";

/** Run from `fromSec` to `toSec` and list what the crew does. */
function run(turn: PlatformTurn, fromSec: number, toSec: number, steady: (t: number) => boolean) {
  const did: [number, PlatformTurnStep][] = [];
  for (let t = fromSec; t <= toSec; t++) {
    const step = turn.step(t, steady(t), false);
    if (step) did.push([t, step]);
  }
  return did;
}

it("marks two stars once the ship has been steady for a while", () => {
  expect(run(new PlatformTurn(), 0, 35, (t) => t >= 10)).toEqual([
    [0, "HOLD"],
    [15, "FIRST_MARK"],
    [30, "SECOND_MARK"],
  ]);
});

it("starts over when the ship moves between the marks", () => {
  const did = run(new PlatformTurn(), 0, 35, (t) => t !== 12);
  expect(did.map(([, step]) => step)).toEqual(["HOLD", "FIRST_MARK", "FIRST_MARK", "SECOND_MARK"]);
});

it("marks nothing from a ship that never steadies, and keeps asking the CMC to hold it", () => {
  const did = run(new PlatformTurn(), 0, 200, () => false).map(([, step]) => step);
  expect(did).toEqual(["HOLD", "HOLD", "HOLD", "HOLD"]);
});

it("sights again only when the turn is over", () => {
  const turn = new PlatformTurn();
  run(turn, 0, 25, () => true);
  expect(turn.isFirstSighting).toBe(true);
  turn.turnKeyed(25, 200);
  expect(turn.isFirstSighting).toBe(false);
  expect(run(turn, 26, 224, () => true)).toEqual([]);
  expect(run(turn, 225, 250, () => true).map(([, step]) => step)).toEqual([
    "FIRST_MARK",
    "SECOND_MARK",
  ]);
});
