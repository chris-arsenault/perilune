/** Turns a DSKY key sequence into lines that a person can type from. */

import type { DskyKey } from "../contracts";

export interface KeyLine {
  /** What is printed on each key, in order. */
  readonly keys: readonly string[];
  /** Index of the line's first key in the whole sequence. */
  readonly start: number;
  readonly meaning: string;
}

const KEY_LABELS: Partial<Record<DskyKey, string>> = {
  PLUS: "+",
  MINUS: "−",
  KEY_REL: "KEY REL",
};

export const keyLabel = (key: DskyKey): string => KEY_LABELS[key] ?? key;

const PROGRAMS: Readonly<Record<string, string>> = {
  "00": "only waits, so that data can come in",
  "15": "watches the injection burn",
  "30": "takes the numbers for a burn",
  "40": "turns the ship and burns the engine",
  "61": "prepares the entry",
  "62": "gets ready to drop the Service Module",
  "63": "flies the powered descent",
};

const angle = (n: number, decimals: number) =>
  `${(n / 10 ** decimals).toFixed(decimals).replace("-", "−")}°`;

/** What the three registers of each noun hold. */
const REGISTERS: Readonly<Record<string, readonly ((n: number) => string)[]>> = {
  "22": [(n) => `roll ${angle(n, 2)}`, (n) => `pitch ${angle(n, 2)}`, (n) => `yaw ${angle(n, 2)}`],
  "33": [(n) => `hours: ${n}`, (n) => `minutes: ${n}`, (n) => `seconds: ${(n / 100).toFixed(2)}`],
  "81": [
    (n) => `speed to gain: ${(n / 10).toFixed(1)} ft/s`,
    () => "sideways: none",
    () => "up or down: none",
  ],
  "93": [
    (n) => `about X ${angle(n, 3)}`,
    (n) => `about Y ${angle(n, 3)}`,
    (n) => `about Z ${angle(n, 3)}`,
  ],
  "95": [() => "not used", (n) => `speed to gain: ${n} ft/s`, () => "not used"],
};

const NOUNS: Readonly<Record<string, string>> = {
  "22": "the angles to point the ship at",
  "33": "the ignition time",
  "81": "the speed to gain",
  "93": "the angles to turn the platform by",
  "95": "the speed to gain",
};

function describeEntry(text: string): string {
  if (text === "KEY_REL") return "free the keyboard";
  const program = /^V37E(\d\d)E$/.exec(text)?.[1];
  if (program) {
    const does = PROGRAMS[program];
    return `start program ${program}${does ? `, which ${does}` : ""}`;
  }
  const noun = /^V25N(\d\d)E$/.exec(text)?.[1];
  if (noun) return `load ${NOUNS[noun] ?? "three numbers"}`;
  if (text === "V16N40E") return "show the countdown to the burn";
  if (text === "V42E") return "turn the platform";
  return "";
}

/** One line per `VERB` entry and one per number typed into a register. */
export function keyLines(keys: readonly DskyKey[]): readonly KeyLine[] {
  const lines: KeyLine[] = [];
  let noun = "";
  let register = 0;
  for (let start = 0, end = 0; start < keys.length; start = end) {
    end = start + 1;
    while (end < keys.length && !isLineStart(keys, end)) end++;
    const line = keys.slice(start, end);
    const text = line.map((key) => ({ VERB: "V", NOUN: "N", ENTR: "E" })[key as string] ?? key);
    let meaning: string;
    if (line[0] === "PLUS" || line[0] === "MINUS") {
      const size = Number(line.filter((key) => /^\d$/.test(key)).join(""));
      const value = line[0] === "MINUS" ? -size : size;
      meaning = REGISTERS[noun]?.[register]?.(value) ?? "";
      register++;
    } else {
      meaning = describeEntry(text.join(""));
      noun = /^V25N(\d\d)/.exec(text.join(""))?.[1] ?? "";
      register = 0;
    }
    lines.push({ keys: line.map(keyLabel), start, meaning });
  }
  return lines;
}

const isLineStart = (keys: readonly DskyKey[], index: number): boolean =>
  keys[index] === "VERB" || keys[index] === "PLUS" || keys[index] === "MINUS";
