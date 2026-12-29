/** Finding out where the platform points: star sightings, and the turn that puts it right. */

import { DEG_TO_RAD, EARTH_RADIUS, RAD_TO_DEG, type Mat3, type Vec3 } from "../contracts";
import { platformAxes } from "./cmcPlatform";
import { clamp, mat3Mul, vecCross, vecDot, vecNorm, vecNormalize } from "./vecMath";

export interface Star {
  readonly name: string;
  readonly directionEci: Vec3;
}

const star = (name: string, raDeg: number, decDeg: number): Star => {
  const [ra, dec] = [raDeg * DEG_TO_RAD, decDeg * DEG_TO_RAD];
  return {
    name,
    directionEci: [Math.cos(dec) * Math.cos(ra), Math.cos(dec) * Math.sin(ra), Math.sin(dec)],
  };
};

/** Some of the navigation stars Apollo used. */
const STARS: readonly Star[] = [
  star("Sirius", 101.29, -16.72),
  star("Canopus", 95.99, -52.7),
  star("Capella", 79.17, 46.0),
  star("Spica", 201.3, -11.16),
  star("Antares", 247.35, -26.43),
  star("Vega", 279.23, 38.78),
  star("Altair", 297.7, 8.87),
];

const angleDeg = (a: Vec3, b: Vec3) => Math.acos(clamp(vecDot(a, b), -1, 1)) * RAD_TO_DEG;

/** The two stars nearest to a right angle apart that the Earth does not hide. */
export function chooseStars(posEciM: Vec3): readonly [Star, Star] {
  const earthward = vecNormalize(posEciM.map((x) => -x) as unknown as Vec3);
  const earthDeg = Math.asin(Math.min(1, EARTH_RADIUS / vecNorm(posEciM))) * RAD_TO_DEG + 2;
  const seen = STARS.filter((s) => angleDeg(s.directionEci, earthward) > earthDeg);
  const pairs = seen.flatMap((a, i) => seen.slice(i + 1).map((b) => [a, b] as const));
  const offSquare = ([a, b]: readonly [Star, Star]) =>
    Math.abs(angleDeg(a.directionEci, b.directionEci) - 90);
  return pairs.reduce((best, pair) => (offSquare(pair) < offSquare(best) ? pair : best));
}

/**
 * A mark on a star: its direction on the platform's axes, which the CMC gets from the sextant's
 * angles and the gimbal angles at that moment. Without error for now.
 */
export function markStar({ directionEci }: Star, platform: Mat3): Vec3 {
  const [x, y, z] = platformAxes(platform);
  return [vecDot(x, directionEci), vecDot(y, directionEci), vecDot(z, directionEci)];
}

const transpose = (m: Mat3): Mat3 => [m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]];

/** Axes fixed to two directions, as the columns of a matrix. */
function axesOn(first: Vec3, second: Vec3): Mat3 {
  const normal = vecNormalize(vecCross(first, second));
  return transpose([...first, ...normal, ...vecCross(first, normal)]);
}

/** How far the angle between two marks may be from that between the stars (deg). */
const STAR_ANGLE_LIMIT_DEG = 0.05;

/**
 * The platform's alignment (REF -> ECI) from a mark on each star. `null` if the marks are not as
 * far apart as the stars, because the platform moved between them.
 */
export function alignmentFromMarks(
  [first, second]: readonly [Star, Star],
  [firstMark, secondMark]: readonly [Vec3, Vec3]
): Mat3 | null {
  const apartDeg = angleDeg(first.directionEci, second.directionEci);
  if (Math.abs(angleDeg(firstMark, secondMark) - apartDeg) > STAR_ANGLE_LIMIT_DEG) return null;
  return mat3Mul(
    axesOn(first.directionEci, second.directionEci),
    transpose(axesOn(firstMark, secondMark))
  );
}

/** With Z this near to 90 degrees, X and Y turn about the same axis and X can do it all (rad). */
const SAME_AXIS_RAD = 1e-4;

const halfTurnFrom = (rad: number) => (rad > 0 ? rad - Math.PI : rad + Math.PI);

/**
 * Torquing angles (deg about X, Y, Z) that take the platform from one alignment to another. Two
 * sets of angles do it, one with Z beyond 90 degrees: these are the ones that turn less in all.
 */
export function torqueToAlignment(from: Mat3, to: Mat3): Vec3 {
  // The CMC torques about Y, then Z, then X
  const turn = mat3Mul(transpose(from), to);
  const cosZ = Math.hypot(turn[0], turn[6]);
  const z = Math.atan2(turn[3], cosZ);
  const inDeg = (angles: Vec3) => angles.map((rad) => rad * RAD_TO_DEG) as unknown as Vec3;
  if (cosZ < SAME_AXIS_RAD) return inDeg([Math.atan2(turn[7], turn[8]), 0, z]);
  const x = Math.atan2(-turn[5], turn[4]);
  const y = Math.atan2(-turn[6], turn[0]);
  const near: Vec3 = [x, y, z];
  const far: Vec3 = [halfTurnFrom(x), halfTurnFrom(y), (z < 0 ? -Math.PI : Math.PI) - z];
  const total = (angles: Vec3) => angles.reduce((sum, rad) => sum + Math.abs(rad), 0);
  return inDeg(total(far) < total(near) ? far : near);
}

/** The angle between two alignments (deg). */
export function alignmentErrorDeg(a: Mat3, b: Mat3): number {
  const turn = mat3Mul(transpose(a), b);
  return Math.acos(clamp((turn[0] + turn[4] + turn[8] - 1) / 2, -1, 1)) * RAD_TO_DEG;
}
