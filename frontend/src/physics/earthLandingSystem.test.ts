import { describe, expect, it } from "vitest";
import { evaluateUs76Atmosphere } from "./atmosphere";
import { landingSystemLogic } from "./earthLandingSystem";

const packed = { drogues: false, mains: false };
const at = (altitudeM: number) => evaluateUs76Atmosphere(altitudeM).pressurePa;

describe("Earth Landing System", () => {
  it("fires the drogues at 24,000 ft and the mains at 10,000 ft", () => {
    expect(landingSystemLogic(packed, at(7_400))).toEqual(packed);
    const drogues = landingSystemLogic(packed, at(7_300));
    expect(drogues).toEqual({ drogues: true, mains: false });
    expect(landingSystemLogic(drogues, at(3_100)).mains).toBe(false);
    expect(landingSystemLogic(drogues, at(3_000)).mains).toBe(true);
  });

  it("does not pull the mains before the drogues, and never repacks a parachute", () => {
    expect(landingSystemLogic(packed, at(2_000))).toEqual({ drogues: true, mains: false });
    const out = { drogues: true, mains: true };
    expect(landingSystemLogic(out, at(50_000))).toEqual(out);
  });

  it("lets the crew fire them by hand", () => {
    expect(landingSystemLogic(packed, at(20_000), { deployDrogue: true }).drogues).toBe(true);
    expect(landingSystemLogic(packed, at(20_000), { deployMains: true }).mains).toBe(true);
  });
});
