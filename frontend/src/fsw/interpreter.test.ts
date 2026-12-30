import { beforeEach, describe, expect, it } from "vitest";
import { AgcCpu, fromAgc15, fromAgcDP, toAgc15, toAgcDP } from "../agc";
import { FSW_ERASABLE } from "./index";
import { buildLuminaryRom } from "./luminarySource";
import { INTERPRETER_ERASABLE as I, INTERPRETER_STACK_FRAMES } from "./interpreterSource";
import { decodeFloat, encodeFloat, INTERPRETIVE_OPS, type InterpretiveOp } from "./interpretive";

// One instruction at a time, run from erasable on the assembled rope
const [PROGRAM, A, B, D] = [0o1200, 0o1500, 0o1530, 0o1560];
const YIELD = INTERPRETIVE_OPS.indexOf("YIELD");
const ERASABLE_BB = 0o4;
/** The mantissa has 28 bits. */
const LAST_PLACE = 2 ** -27;

const rom = buildLuminaryRom();
let cpu: AgcCpu;
let e: AgcCpu["memory"]["erasable"];

beforeEach(() => {
  cpu = new AgcCpu();
  cpu.loadRom(rom);
  e = cpu.memory.erasable;
  cpu.advanceMcts(30_000);
});

/** Run `words` as a listing until it yields. */
function runWords(words: readonly number[]): void {
  words.forEach((word, i) => (e[PROGRAM + i] = word));
  e[I.IP_PC] = PROGRAM;
  e[I.IP_BB] = ERASABLE_BB;
  e[I.IT_SP] = 0;
  e[I.IP_ON] = 1;
  for (let i = 0; i < 400 && e[I.IP_ON] === 1; i++) cpu.advanceMcts(60);
  if (e[I.IP_ON] === 1) throw new Error("The listing does not end");
}

const put = (at: number, words: readonly number[]): void =>
  words.forEach((word, i) => (e[at + i] = word));
const run = (op: InterpretiveOp, a = A, b = B, d = D): void =>
  runWords([INTERPRETIVE_OPS.indexOf(op), d, a, b, YIELD, 0, 0, 0]);
const numberAt = (at: number): number => decodeFloat([e[at], e[at + 1], e[at + 2]]);
/** What the interpreter can hold of a number. */
const held = (value: number): number => decodeFloat(encodeFloat(value));

function scalar(op: InterpretiveOp, a: number, b = 0): number {
  put(A, encodeFloat(a));
  put(B, encodeFloat(b));
  run(op);
  return numberAt(D);
}
function vector(op: InterpretiveOp, a: readonly number[], b: readonly number[]): number[] {
  a.forEach((x, i) => put(A + 3 * i, encodeFloat(x)));
  b.forEach((x, i) => put(B + 3 * i, encodeFloat(x)));
  run(op);
  return [0, 3, 6].map((i) => numberAt(D + i));
}

const JUST_BELOW = [1, 2, 3, 40].map((n) => 1 - n * 2 ** -28);
/** Full mantissas, powers of two, tiny and huge numbers, both signs, and zero. */
const VALUES = [
  0,
  ...[1, 2, 4, 2 ** -30, 2 ** 40].flatMap((size) => JUST_BELOW.map((x) => x * size)),
  ...[1, 2, 3, 0.1, 1 + 2 ** -27, 1.7e6, 4.9e12, 3e-9, 2 ** -60, 2 ** 13, 16_383.4],
].flatMap((x) => (x === 0 ? [0] : [x, -x]));
const PAIRS = VALUES.flatMap((a, i) =>
  VALUES.filter((_, j) => (i + j) % 3 === 0).map((b) => [a, b])
);

/** The largest error over all pairs, against the size of what went in or came out. */
function worst(
  op: InterpretiveOp,
  exact: (a: number, b: number) => number,
  size: (a: number, b: number, x: number) => number = (_a, _b, x) => Math.abs(x),
  pairs: readonly (readonly number[])[] = PAIRS
): number {
  let most = 0;
  for (const [a, b] of pairs) {
    const [x, y] = [held(a), held(b)];
    const want = exact(x, y);
    const error = Math.abs(scalar(op, a, b) - want);
    if (error > 0) most = Math.max(most, error / (size(x, y, want) || Number.MIN_VALUE));
  }
  return most;
}

describe("the interpreter's arithmetic", () => {
  const larger = (a: number, b: number): number => Math.max(Math.abs(a), Math.abs(b));

  it.each([
    ["ADD", (a: number, b: number) => a + b],
    ["SUB", (a: number, b: number) => a - b],
  ] as const)("%s", (op, exact) => {
    expect(worst(op, exact, larger)).toBeLessThan(2 * LAST_PLACE);
  });

  it("MUL and DIV", () => {
    expect(worst("MUL", (a, b) => a * b)).toBeLessThan(4 * LAST_PLACE);
    const divisible = PAIRS.filter(([, b]) => b !== 0);
    expect(worst("DIV", (a, b) => a / b, undefined, divisible)).toBeLessThan(12 * LAST_PLACE);
  });

  it("MOV, ABS, MAX and MIN lose nothing", () => {
    expect(worst("MOV", (a) => a)).toBe(0);
    expect(worst("ABS", (a) => Math.abs(a))).toBe(0);
    expect(worst("MAX", Math.max)).toBe(0);
    expect(worst("MIN", Math.min)).toBe(0);
  });

  it("SQRT, also just below a power of four, where the last place rounds up", () => {
    const below = [-2, -1, 0, 1, 2, 10].flatMap((n) =>
      Array.from({ length: 64 }, (_, i) => (1 - i * 2 ** -28) * 2 ** n)
    );
    const numbers = [...VALUES.filter((x) => x >= 0), ...below].map((x) => [x, 0]);
    expect(worst("SQRT", (a) => Math.sqrt(a), undefined, numbers)).toBeLessThan(8 * LAST_PLACE);
    expect(scalar("SQRT", -4)).toBe(0);
  });

  it("lights PROG on a division by zero and goes on with zero", () => {
    for (const a of [1, -3.5, 0]) {
      e[FSW_ERASABLE.LAST_ALARM] = 0;
      expect(scalar("DIV", a, 0)).toBe(0);
      expect(e[FSW_ERASABLE.LAST_ALARM]).toBe(0o1302);
    }
    e[FSW_ERASABLE.LAST_ALARM] = 0;
    expect(scalar("DIV", 0, 3)).toBe(0);
    expect(e[FSW_ERASABLE.LAST_ALARM]).toBe(0);
  });

  it("ARCTAN in every quadrant, on the axes, and with tiny or very unequal numbers", () => {
    const sizes = [2 ** -60, 3e-9, 1 - 2 ** -28, 1, 1.7e6];
    for (const y of [0, ...sizes, ...sizes.map((x) => -x)]) {
      for (const x of [0, ...sizes, ...sizes.map((s) => -s)]) {
        if (x === 0 && y === 0) continue;
        const off = scalar("ARCTAN", y, x) - Math.atan2(y, x) / (2 * Math.PI);
        // A turn more or less is the same direction
        expect(Math.abs(off - Math.round(off)), `arctan(${y}, ${x})`).toBeLessThan(2e-4);
      }
    }
  });
});

describe("the interpreter's vectors", () => {
  const U = [1 - 2 ** -28, -1.7e6, 0];
  const V = [2 ** -30, 3.25, -4e5];
  const close = (got: readonly number[], want: readonly number[], size = 0): void =>
    want.forEach((x, i) =>
      expect(Math.abs(got[i] - x)).toBeLessThanOrEqual(8 * LAST_PLACE * Math.max(Math.abs(x), size))
    );

  it("VMOV, VADD, VSUB and VSCL", () => {
    expect(vector("VMOV", U, V)).toEqual(U.map(held));
    const sizes = U.map((x, i) => Math.max(Math.abs(x), Math.abs(V[i])));
    vector("VADD", U, V).forEach((x, i) => close([x], [U[i] + V[i]], sizes[i]));
    vector("VSUB", U, V).forEach((x, i) => close([x], [U[i] - V[i]], sizes[i]));
    close(
      vector("VSCL", [-2.5], V),
      V.map((x) => -2.5 * x)
    );
    expect(vector("VSCL", [0], V)).toEqual([0, 0, 0]);
  });

  it("DOT and CROSS", () => {
    const dot = (a: readonly number[], b: readonly number[]): number =>
      a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    close([vector("DOT", U, V)[0]], [dot(U, V)]);
    close([vector("DOT", U, U)[0]], [dot(U, U)]);
    const cross = [U[1] * V[2] - U[2] * V[1], U[2] * V[0] - U[0] * V[2], U[0] * V[1] - U[1] * V[0]];
    close(vector("CROSS", U, V), cross);
    close(vector("CROSS", U, U), [0, 0, 0], 1.7e6 ** 2);
  });
});

describe("the interpreter's fixed point", () => {
  const MAX = 16_383;

  it("FIXSP and FIXDP round, and stop at full scale", () => {
    for (const x of [0, 0.4, 0.6, -0.6, 1, -1, 8_191.5, 16_382.6, 16_383.4, -16_383.4, 2e4, -9e9]) {
      put(A, encodeFloat(x));
      run("FIXSP", A, 14);
      const want = Math.max(-MAX, Math.min(MAX, x));
      expect(Math.abs(fromAgc15(e[D]) - want), `fix ${x}`).toBeLessThanOrEqual(0.5001);
      run("FIXDP", A, 14);
      const dp = fromAgcDP(e[D], e[D + 1]) / 2 ** 14;
      expect(Math.abs(dp - Math.max(-16_384, Math.min(16_384, x))), `dp ${x}`).toBeLessThan(2e-4);
    }
  });

  it("FLTSP and FLTDP take any word exactly", () => {
    for (const x of [0, 1, -1, 77, 8_192, -8_192, MAX, -MAX]) {
      put(A, [toAgc15(x)]);
      run("FLTSP", A, 14);
      expect(numberAt(D)).toBeCloseTo(x, 9);
      expect(e[D + 1] === 0 || Math.abs(fromAgc15(e[D + 1])) >= 8_192).toBe(true);
    }
    for (const x of [0, 1, -1, 16_384, -16_385, 2 ** 28 - 1, 1 - 2 ** 28]) {
      put(A, toAgcDP(x));
      run("FLTDP", A, 28);
      expect(numberAt(D)).toBeCloseTo(x, 6);
    }
  });

  it("FIXCDU gives a gimbal angle for any turn, and SINCDU and COSCDU read it back", () => {
    for (const turns of [0, 1e-9, 0.1, 0.25, -0.25, 0.4999, -0.4999, 0.5, -0.5]) {
      put(A, encodeFloat(turns));
      run("FIXCDU", A, 0);
      const word = e[D];
      const off = word / 2 ** 15 - turns;
      expect(Math.abs(off - Math.round(off)), `cdu ${turns}`).toBeLessThan(1e-4);
      put(A, [word]);
      run("SINCDU");
      expect(Math.abs(numberAt(D) - Math.sin(2 * Math.PI * turns))).toBeLessThan(1e-3);
      run("COSCDU");
      expect(Math.abs(numberAt(D) - Math.cos(2 * Math.PI * turns))).toBeLessThan(1e-3);
    }
  });
});

describe("the interpreter's control", () => {
  /** Whether a branch is taken: the next instruction changes a word unless it is jumped over. */
  function jumps(op: InterpretiveOp, a = A, b = B): boolean {
    e[D] = 0;
    const [branch, set] = [op, "SETI" as const].map((name) => INTERPRETIVE_OPS.indexOf(name));
    runWords([branch, PROGRAM + 8, a, b, set, D, 7, 0, YIELD, 0, 0, 0]);
    return e[D] === 0;
  }

  it("IFLT, IFIS, GOTO and SETI", () => {
    const ordered = [-(2 ** 40), -1, -(1 - 2 ** -28), -(2 ** -60), 0, 2 ** -60, 1 - 2 ** -28, 1];
    for (const a of ordered) {
      for (const b of ordered) {
        put(A, encodeFloat(a));
        put(B, encodeFloat(b));
        expect(jumps("IFLT"), `${a} < ${b}`).toBe(a < b);
      }
    }
    put(A, [toAgc15(3)]);
    expect(jumps("IFIS", A, toAgc15(3))).toBe(true);
    expect(jumps("IFIS", A, toAgc15(4))).toBe(false);
    expect(jumps("GOTO")).toBe(true);
  });

  it("CALL, RET, YIELD and COPY", () => {
    const [call, copy, ret] = (["CALL", "COPY", "RET"] as const).map((name) =>
      INTERPRETIVE_OPS.indexOf(name)
    );
    put(A, [11, 12, 13, 14, 15]);
    put(D, [0, 0, 0, 0, 0, 99]);
    const sub = PROGRAM + 8;
    runWords([call, sub, ERASABLE_BB, 0, YIELD, 0, 0, 0, copy, D, A, 5, ret, 0, 0, 0]);
    expect([...e.slice(D, D + 6)]).toEqual([11, 12, 13, 14, 15, 99]);
    expect(Math.abs(fromAgc15(e[I.IT_SP]))).toBe(0);
  });

  it("supports deep nested CALLs up to capacity and guards stack overflow with PROG 01302", () => {
    const [call, seti, ret] = (["CALL", "SETI", "RET"] as const).map((name) =>
      INTERPRETIVE_OPS.indexOf(name)
    );

    /** Build a listing that nests `depth` CALLs, executes SETI D = 42 at the leaf, then RETs all the way back. */
    const nestedCalls = (depth: number): number[] => {
      const words: number[] = [];
      // Level 0..depth-1: CALL nextLevel; then YIELD (at level 0) or RET (at levels 1..depth-1)
      for (let level = 0; level < depth; level++) {
        const nextAddr = PROGRAM + (level + 1) * 8;
        words.push(call, nextAddr, ERASABLE_BB, 0);
        words.push(level === 0 ? YIELD : ret, 0, 0, 0);
      }
      // Leaf (level === depth): SETI D = 42; RET
      words.push(seti, D, toAgc15(42), 0, ret, 0, 0, 0);
      return words;
    };

    // Depth 8 and full capacity (10 frames) must succeed cleanly with zero alarm
    for (const depth of [8, INTERPRETER_STACK_FRAMES]) {
      e[D] = 0;
      e[FSW_ERASABLE.LAST_ALARM] = 0;
      runWords(nestedCalls(depth));
      expect(fromAgc15(e[D]), `depth ${depth}`).toBe(42);
      expect(e[FSW_ERASABLE.LAST_ALARM], `depth ${depth}`).toBe(0);
      expect(Math.abs(fromAgc15(e[I.IT_SP])), `depth ${depth}`).toBe(0);
    }

    // Overflowing past capacity must raise PROG 01302, yield safely, and not corrupt memory past IT_STK
    const afterStack = I.IT_STK + INTERPRETER_STACK_FRAMES * 2;
    e[D] = 0;
    e[FSW_ERASABLE.LAST_ALARM] = 0;
    e[afterStack] = toAgc15(777);
    e[afterStack + 1] = toAgc15(888);
    e[I.IT_V] = toAgc15(999);
    runWords(nestedCalls(INTERPRETER_STACK_FRAMES + 1));
    expect(e[FSW_ERASABLE.LAST_ALARM]).toBe(0o1302);
    expect(e[I.IP_ON]).toBe(0);
    expect(fromAgc15(e[D])).toBe(0);
    expect(fromAgc15(e[afterStack])).toBe(777);
    expect(fromAgc15(e[afterStack + 1])).toBe(888);
    expect(fromAgc15(e[I.IT_V])).toBe(999);
  });
});
