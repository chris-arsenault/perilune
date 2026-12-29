import { describe, expect, it } from "vitest";
import type { Vec3 } from "../contracts";
import { CISLUNAR_CMC_REFSMMAT, torquePlatform } from "./cmcPlatform";
import {
  alignmentErrorDeg,
  alignmentFromMarks,
  chooseStars,
  markStar,
  torqueToAlignment,
} from "./sextant";
import { vecDot } from "./vecMath";

const FAR: Vec3 = [3e8, 1e8, 5e7];

describe("sighting on stars", () => {
  it.each([
    [0, 0, 0],
    [16.187, 0, -30.929],
    [-95, 40, 12],
    [170, -160, 80],
  ])("finds the platform turned by %f, %f, %f degrees, and the way back", (...deg) => {
    const actual = torquePlatform(CISLUNAR_CMC_REFSMMAT, deg as Vec3);
    const stars = chooseStars(FAR);
    const found = alignmentFromMarks(stars, [
      markStar(stars[0], actual),
      markStar(stars[1], actual),
    ])!;
    expect(alignmentErrorDeg(found, actual)).toBeLessThan(1e-4);
    const back = torquePlatform(found, torqueToAlignment(found, CISLUNAR_CMC_REFSMMAT));
    expect(alignmentErrorDeg(back, CISLUNAR_CMC_REFSMMAT)).toBeLessThan(1e-4);
  });

  it.each([
    [[0, 0, 91], 91],
    [[10, -5, 130], 145],
    [[-16, 0, -170], 186],
    [[16, 0, -31], 47],
  ] as [Vec3, number][])("turns by %j the short way, %f degrees in all", (deg, totalDeg) => {
    const wanted = torquePlatform(CISLUNAR_CMC_REFSMMAT, deg);
    const torque = torqueToAlignment(CISLUNAR_CMC_REFSMMAT, wanted);
    torque.forEach((angle, i) => expect(angle).toBeCloseTo(deg[i], 4));
    expect(torque.reduce((sum, angle) => sum + Math.abs(angle), 0)).toBeCloseTo(totalDeg, 3);
  });

  it.each([
    [0, 0, 90],
    [30, 15, 90],
    [-20, 45, -90],
    [100, -60, 90.001],
  ])("leaves no error with Z square: %f, %f, %f", (...deg) => {
    const wanted = torquePlatform(CISLUNAR_CMC_REFSMMAT, deg as Vec3);
    const torque = torqueToAlignment(CISLUNAR_CMC_REFSMMAT, wanted);
    expect(torque[1]).toBe(0);
    const reached = torquePlatform(CISLUNAR_CMC_REFSMMAT, torque);
    expect(alignmentErrorDeg(reached, wanted)).toBeLessThan(0.01);
  });

  it("is no use if the platform turned between the marks", () => {
    const stars = chooseStars(FAR);
    const later = torquePlatform(CISLUNAR_CMC_REFSMMAT, [0, 0, 8]);
    const marks = [markStar(stars[0], CISLUNAR_CMC_REFSMMAT), markStar(stars[1], later)] as const;
    expect(alignmentFromMarks(stars, marks)).toBeNull();
  });

  it("does not use a star behind the Earth", () => {
    const [first] = chooseStars(FAR);
    const behind = first.directionEci.map((x) => -x * 7e6) as unknown as Vec3;
    for (const { directionEci } of chooseStars(behind)) {
      expect(vecDot(directionEci, first.directionEci)).toBeLessThan(0.5);
    }
  });
});
