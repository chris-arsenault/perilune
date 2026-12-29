import { describe, expect, it } from "vitest";
import { AgcCpu, assembleAgc } from "../agc";
import type { AgcRomImage } from "../contracts";
import {
  EQUATION_CELLS,
  EQUATION_ROUTINES_SOURCE,
  EquationBank,
  cell,
  cross,
  dot,
  minus,
  num,
  over,
  root,
  sum,
  times,
  vector,
  type Expr,
} from "./dpEquations";

const FULL = 2 ** 28;

function erasable(names: readonly (readonly [string, number])[]): string {
  return names.map(([label, words]) => `${label.padEnd(8)}ERASE   ${words}`).join("\n");
}

/** Run one bank's equations on a bare computer and return the named results. */
function run(
  inputs: Readonly<Record<string, readonly [number, number]>>,
  results: Readonly<Record<string, number>>,
  write: (bank: EquationBank) => void
): Record<string, number> {
  const bank = new EquationBank("T");
  write(bank);
  const cells = [...Object.keys(inputs), ...Object.keys(results)];
  const rom: AgcRomImage = assembleAgc(`
        SETLOC  1000
${erasable([...EQUATION_CELLS, ...cells.map((name) => [name, 2] as const)])}
        BANK    2
        SETLOC  4000
        TCF     START
START:
${bank.raw("DONE:\n        TCF     DONE").source()}
${EQUATION_ROUTINES_SOURCE}
`);
  const cpu = new AgcCpu();
  cpu.loadRom(rom);
  const base = 0o1000 + EQUATION_CELLS.reduce((words, [, n]) => words + n, 0);
  const address = (name: string) => base + 2 * cells.indexOf(name);
  const ebank2 = (name: string) => address(name);
  for (const [name, [value, scale]] of Object.entries(inputs)) {
    const word = Math.round((Math.abs(value) / 2 ** scale) * FULL);
    const sign = (w: number) => (value < 0 ? ~w & 0o77777 : w);
    cpu.memory.erasable[ebank2(name)] = sign(Math.floor(word / 16_384));
    cpu.memory.erasable[ebank2(name) + 1] = sign(word % 16_384);
  }
  cpu.advanceMcts(60_000);
  const signed = (w: number) => (w & 0o40000 ? -(~w & 0o37777) : w);
  return Object.fromEntries(
    Object.entries(results).map(([name, scale]) => {
      const at = ebank2(name);
      const hi = signed(cpu.memory.erasable[at]);
      const lo = signed(cpu.memory.erasable[at + 1]);
      return [name, ((hi * 16_384 + lo) / FULL) * 2 ** scale];
    })
  );
}

const one = (expr: Expr, scale: number, inputs: Parameters<typeof run>[0]) =>
  run(inputs, { OUT: scale }, (bank) => bank.set(cell("OUT", scale), expr)).OUT;

describe("double-precision equations as AGC code", () => {
  const A = cell("A1", 4);
  const B = cell("B1", 4);
  it.each([
    [3.25, 7.125],
    [-11.3, 0.0123],
    [-15.99, -15.9],
    [0, 5],
  ])("adds, multiplies and divides %d and %d", (a, b) => {
    const inputs = { A1: [a, 4], B1: [b, 4] } as const;
    expect(one(sum(5, A, minus(B)), 5, inputs)).toBeCloseTo(a - b, 6);
    expect(one(times(A, B), 8, inputs)).toBeCloseTo(a * b, 5);
    if (b <= 0) return;
    // The dividend is held to 2^-12 here, so a small divisor costs precision
    expect(Math.abs(one(over(A, B, 12), 12, inputs) - a / b)).toBeLessThan(2 ** -11 / b);
  });

  it.each([15.8, 9, 2, 0.3, 0.0004])("takes the square root of %d", (a) => {
    expect(one(root(A), 4, { A1: [a, 4] })).toBeCloseTo(Math.sqrt(a), 4);
  });

  it("works on vectors, with nested terms", () => {
    const u = [6_400_000, -1_234_567, 20_003] as const;
    const v = [-7_000.5, 3_000.25, 900.125] as const;
    const inputs = Object.fromEntries(
      ["X", "Y", "Z"].flatMap((axis, i) => [
        [`U${axis}`, [u[i], 24] as const],
        [`V${axis}`, [v[i], 14] as const],
      ])
    );
    const U = vector("U", 24);
    const V = vector("V", 14);
    const out = run(inputs, { D1: 38, C1X: 38, C1Y: 38, C1Z: 38, RM: 24 }, (bank) =>
      bank
        .set(cell("D1", 38), dot(38, U, V))
        .setVector(vector("C1", 38), cross(38, U, V))
        .set(cell("RM", 24), root(dot(48, U, U)))
    );
    const near = (value: number, want: number, scale: number) =>
      expect(Math.abs(value - want)).toBeLessThan(2 ** (scale - 24));
    near(out.D1, u[0] * v[0] + u[1] * v[1] + u[2] * v[2], 38);
    near(out.C1Z, u[0] * v[1] - u[1] * v[0], 38);
    near(out.C1X, u[1] * v[2] - u[2] * v[1], 38);
    near(out.RM, Math.hypot(...u), 24);
  });

  it("branches on the sign of an expression", () => {
    const sign = (a: number) =>
      run({ A1: [a, 4] }, { OUT: 1 }, (bank) =>
        bank
          .set(cell("OUT", 1), num(0.5))
          .ifNotPositive(cell("A1", 4), "DONE")
          .set(cell("OUT", 1), num(1, 1.5))
      ).OUT;
    expect(sign(-1)).toBeCloseTo(0.5, 6);
    expect(sign(0)).toBeCloseTo(0.5, 6);
  });
});
