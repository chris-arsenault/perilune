import { describe, expect, it } from "vitest";
import {
  DEG_TO_RAD,
  MOON_RADIUS,
  RAD_TO_DEG,
  TRANQUILITY_LAT_DEG,
  TRANQUILITY_LON_DEG,
  type Vec3,
} from "../contracts";
import { cislunarCheckpoint } from "../mission-control";
import { CislunarPhysicsEngine } from "./cislunarPhysics";
import {
  getKscEnuBasisEci,
  getMoonStateEci,
  getTranquilityBasisMci,
  GREENWICH_SIDEREAL_ANGLE_AT_LIFTOFF_RAD,
  LUNAR_EQUATOR_FRAME,
} from "./ephemeris";
import { vecCross, vecDistance, vecDot, vecNorm, vecNormalize, vecScale, vecSub } from "./vecMath";

const HOUR = 3_600;

describe("the fixed world: Earth and Moon as functions of mission time", () => {
  it("keeps the Moon within 870 km of the JPL DE441 ephemeris for the whole mission", () => {
    // DE441 geocentric Moon from JPL Horizons, precessed to the equator and equinox of July 1969 (km).
    const jpl: readonly (readonly [number, Vec3])[] = [
      [0, [-287_198, 251_192, 132_541]],
      [76, [-392_182, 39_055, 15_999]],
      [132, [-350_726, -133_708, -77_332]],
      [196, [-182_547, -280_391, -154_814]],
    ];
    for (const [hours, km] of jpl) {
      // The tabulated times are dynamical time, 40 s ahead of the universal time of liftoff.
      const model = getMoonStateEci(hours * HOUR - 40).positionEciM;
      expect(vecDistance(model, vecScale(km, 1_000))).toBeLessThan(870_000);
    }
  });

  it("gives the Moon a velocity that matches its motion", () => {
    for (const t of [0, 76 * HOUR, 196 * HOUR]) {
      const before = getMoonStateEci(t - 10).positionEciM;
      const after = getMoonStateEci(t + 10).positionEciM;
      const measured = vecScale(vecSub(after, before), 1 / 20);
      expect(vecDistance(measured, getMoonStateEci(t).velocityEciMps)).toBeLessThan(1e-3);
    }
  });

  it("is the same world whatever path the spacecraft flies", () => {
    const start = cislunarCheckpoint("TRANSLUNAR_COAST");
    const planned = new CislunarPhysicsEngine(start);
    const strayed = new CislunarPhysicsEngine({
      ...start,
      velocityEciMps: vecScale(start.velocityEciMps, 0.9),
    });
    for (let i = 0; i < 2_000; i++) {
      planned.stepCoast(10);
      strayed.stepCoast(10);
    }
    const a = planned.getSnapshot(false);
    const b = strayed.getSnapshot(false);
    expect(vecDistance(a.state.positionEnuM, b.state.positionEnuM)).toBeGreaterThan(1e6);
    expect(b.cislunar.moonPositionEciM).toEqual(a.cislunar.moonPositionEciM);
    expect(b.cislunar.moonVelocityEciMps).toEqual(a.cislunar.moonVelocityEciMps);
  });

  it("turns the Earth once per sidereal day under a pad fixed at its longitude", () => {
    const pad = getKscEnuBasisEci(0).originEciM;
    const lon = Math.atan2(pad[1], pad[0]) - GREENWICH_SIDEREAL_ANGLE_AT_LIFTOFF_RAD;
    const wrapped = Math.atan2(Math.sin(lon), Math.cos(lon)) * RAD_TO_DEG;
    expect(wrapped).toBeCloseTo(-80.6, 1);
    const dayLater = getKscEnuBasisEci(86_164.1).originEciM;
    expect(vecDistance(pad, dayLater)).toBeLessThan(100);
    expect(vecDistance(pad, getKscEnuBasisEci(43_082).originEciM)).toBeGreaterThan(1e7);
  });

  it("carries the landing site with the Moon's rotation, on the side that faces the Earth", () => {
    const { basisX, basisY, basisZ } = LUNAR_EQUATOR_FRAME;
    expect(vecDistance(vecCross(basisX, basisY), basisZ)).toBeLessThan(1e-12);
    for (const t of [0, 102.75 * HOUR, 196 * HOUR]) {
      const site = getTranquilityBasisMci(t).originMciM;
      expect(vecNorm(site)).toBeCloseTo(MOON_RADIUS, 3);
      expect(vecDot(vecNormalize(site), basisZ)).toBeCloseTo(
        Math.sin(TRANQUILITY_LAT_DEG * DEG_TO_RAD),
        9
      );
      // The Earth stays near the site's longitude away from the zenith, within libration.
      const toEarth = vecNormalize(vecScale(getMoonStateEci(t).positionEciM, -1));
      const angle = Math.acos(vecDot(vecNormalize(site), toEarth)) * RAD_TO_DEG;
      expect(Math.abs(angle - TRANQUILITY_LON_DEG)).toBeLessThan(9);
    }
  });
});
