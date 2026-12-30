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
  "12": "flies the powered ascent from the Moon",
  "15": "watches the injection burn",
  "20": "tracks Columbia with the rendezvous radar",
  "30": "takes the numbers for a burn",
  "32": "computes the first rendezvous burn (CSI)",
  "33": "computes the coelliptic burn (CDH)",
  "34": "computes the transfer burn to Columbia (TPI)",
  "35": "computes a midcourse rendezvous correction",
  "40": "turns the ship and burns the engine",
  "41": "fires the RCS thrusters for a rendezvous burn",
  "61": "prepares the entry",
  "62": "gets ready to drop the Service Module",
  "63": "flies the powered descent",
  "68": "confirms touchdown on the Moon",
};

const angle = (n: number, decimals: number) =>
  `${(n / 10 ** decimals).toFixed(decimals).replace("-", "−")}°`;

const timeRegisters = [
  (n: number) => `hours: ${n}`,
  (n: number) => `minutes: ${n}`,
  (n: number) => `seconds: ${(n / 100).toFixed(2)}`,
] as const;

/** What the three registers of each noun hold. */
const REGISTERS: Readonly<Record<string, readonly ((n: number) => string)[]>> = {
  "11": timeRegisters,
  "22": [(n) => `roll ${angle(n, 2)}`, (n) => `pitch ${angle(n, 2)}`, (n) => `yaw ${angle(n, 2)}`],
  "33": timeRegisters,
  "37": timeRegisters,
  "76": [
    (n) => `horizontal speed: ${(n / 10).toFixed(1)} m/s`,
    (n) => `vertical speed: ${(n / 10).toFixed(1)} m/s`,
    () => "not used",
  ],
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
  "11": "the CSI burn time",
  "22": "the angles to point the ship at",
  "33": "the ignition time",
  "37": "the TPI burn time",
  "76": "the target ascent speeds",
  "81": "the speed to gain",
  "93": "the angles to turn the platform by",
  "95": "the speed to gain",
};

function describeEntry(text: string): string {
  const program = /^V37E(\d\d)E$/.exec(text)?.[1];
  if (program) {
    const does = PROGRAMS[program];
    return `start program ${program}${does ? `, which ${does}` : ""}`;
  }
  const noun = /^V25N(\d\d)E$/.exec(text)?.[1];
  if (noun) return `load ${NOUNS[noun] ?? "three numbers"}`;
  if (text === "V16N40E") return "show the countdown to the burn";
  if (text === "V16N74E") return "show the countdown and speed to gain";
  if (text === "V16N76E") return "show the ascent velocity and altitude";
  if (text === "V16N54E") return "show range and elevation to Columbia";
  if (text === "V16N81E") return "show the computed rendezvous burn";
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
