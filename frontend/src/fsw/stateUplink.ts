/** Mission Control's state-vector uplink to the CMC, as the characters its receiver takes. */

import type { AgcWord, CmcStateUplink, Vec3 } from "../contracts";

/** Time tag, position, velocity, landing point and Earth's pole, each number in two words. */
export const UPLINK_STATE_WORDS = 26;

const KEY = { verb: 0o21, enter: 0o34, zero: 0o20 } as const;

function doublePrecision(value: number, scale: number): [AgcWord, AgcWord] {
  const counts = Math.round((Math.abs(value) / 2 ** scale) * 2 ** 28);
  if (counts >= 2 ** 28) throw new Error(`${value} does not fit the uplink scale ${scale}`);
  const signed = (word: number) => (value < 0 ? ~word & 0o77777 : word);
  return [signed(Math.floor(counts / 2 ** 14)), signed(counts % 2 ** 14)];
}

/** A key code, its complement and the code again. */
const character = (code: number): AgcWord => (code << 10) | ((~code & 0o37) << 5) | code;

const octal = (word: AgcWord): number[] =>
  [...word.toString(8).padStart(5, "0")].map((digit) => Number(digit) || KEY.zero);

/** The words that go into `INLINK` one after another, each with an uplink interrupt. */
export function encodeStateUplink(uplink: CmcStateUplink): AgcWord[] {
  const vector = (v: Vec3, scale: number) => v.flatMap((x) => doublePrecision(x, scale));
  const words = [
    ...doublePrecision(uplink.timeSec * 100, 28),
    ...vector(uplink.positionM, 24),
    ...vector(uplink.velocityMps, 14),
    ...vector(uplink.landingPointUnit, 1),
    ...vector(uplink.poleUnit, 1),
  ];
  return [
    ...[KEY.verb, 7, 1, KEY.enter],
    ...words.flatMap((word) => [...octal(word), KEY.enter]),
    ...[KEY.verb, 3, 3, KEY.enter],
  ].map(character);
}
