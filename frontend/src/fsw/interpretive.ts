/**
 * Compiler for the LGC's interpretive language.
 *
 * As on the real computer, rendezvous mathematics is written for an interpreter that itself runs
 * as AGC opcodes (`interpreterSource.ts`). One interpretive instruction is four rope words: the
 * operation, the destination and two operands. Numbers are floating point: an exponent word and a
 * double-precision mantissa. This module only turns listings into those rope words.
 *
 * A listing line is one of:
 *
 *     LABEL:
 *     X = A * (B + 2.5) - dot(U, V)     scalars and vectors, + - * / and the functions below
 *     if A < B goto LABEL               also `if CELL is 3 goto LABEL` for one-word integers
 *     goto LABEL / call LABEL / return
 *     native ROUTINE                    basic opcodes elsewhere in the rope
 *     CELL := 3                         set a one-word integer
 *     yield                             the job is done until the next request
 *     # comment
 *
 * `V.X` names one component of a vector.
 */

import { fromAgc15, fromAgcDP, toAgc15, toAgcDP } from "../agc";

/** Operation numbers, in the order of the interpreter's dispatch table. */
export const INTERPRETIVE_OPS = [
  "MOV",
  "ADD",
  "SUB",
  "MUL",
  "DIV",
  "ABS",
  "SQRT",
  "MAX",
  "MIN",
  "VMOV",
  "VADD",
  "VSUB",
  "VSCL",
  "DOT",
  "CROSS",
  "GOTO",
  "IFLT",
  "IFIS",
  "SETI",
  "CALL",
  "RET",
  "YIELD",
  "NATIVE",
  "FLTDP",
  "FLTSP",
  "FIXDP",
  "FIXSP",
  "SINCDU",
  "COSCDU",
  "ARCTAN",
  "FIXCDU",
  "COPY",
] as const;

export type InterpretiveOp = (typeof INTERPRETIVE_OPS)[number];

/** Marks an operand that names rope in the listing's own bank rather than erasable. */
export const FIXED_OPERAND_FLAG = 0o20000;

export type CellType = "scalar" | "vector" | "word" | "double";

export interface InterpretiveCell {
  /** Flat erasable address. */
  readonly addr: number;
  readonly type: CellType;
}

export type InterpretiveCells = Readonly<Record<string, InterpretiveCell>>;

/** Words a cell of each type takes. */
export const CELL_WORDS: Readonly<Record<CellType, number>> = {
  scalar: 3,
  vector: 9,
  word: 1,
  double: 2,
};

const ERASABLE_BANK_WORDS = 0o400;

/** Lay cells out from `start`. Nothing may straddle an erasable bank, for the interpreter's sake. */
export function layOutCells(
  start: number,
  end: number,
  names: Readonly<Partial<Record<CellType, string>>>
): Record<string, InterpretiveCell> {
  const cells: Record<string, InterpretiveCell> = {};
  let next = start;
  for (const type of ["vector", "scalar", "double", "word"] as const) {
    const words = CELL_WORDS[type];
    for (const name of (names[type] ?? "").split(/\s+/).filter(Boolean)) {
      const roomInBank = ERASABLE_BANK_WORDS - (next % ERASABLE_BANK_WORDS);
      if (words > roomInBank) next += roomInBank;
      if (cells[name]) throw new Error(`Cell ${name} is declared twice`);
      cells[name] = { addr: next, type };
      next += words;
    }
  }
  if (next > end) {
    throw new Error(`Interpretive cells end at 0o${next.toString(8)}, past 0o${end.toString(8)}`);
  }
  return cells;
}

/** Find a cell, or one component of a vector as `NAME.X`. */
export function findCell(cells: InterpretiveCells, name: string): InterpretiveCell | undefined {
  const [base, axis] = name.split(".");
  const cell = cells[base];
  if (!axis || !cell) return cell;
  const index = ["X", "Y", "Z"].indexOf(axis);
  if (cell.type !== "vector" || index < 0) return undefined;
  return { addr: cell.addr + index * CELL_WORDS.scalar, type: "scalar" };
}

/** An operand: a cell, a number in rope, or an assembler expression. */
export type Operand =
  | { readonly kind: "cell"; readonly addr: number; readonly name: string }
  | { readonly kind: "number"; readonly value: number }
  | { readonly kind: "symbol"; readonly text: string }
  | { readonly kind: "bank"; readonly label: string }
  | { readonly kind: "none" };

export interface InterpretiveInstruction {
  readonly label: string | null;
  readonly op: InterpretiveOp;
  readonly dst: Operand;
  readonly a: Operand;
  readonly b: Operand;
  readonly source: string;
}

const NONE: Operand = { kind: "none" };

interface Value {
  readonly operand: Operand;
  readonly vector: boolean;
}

const SCALAR_TEMPS = 6;
const VECTOR_TEMPS = 4;

/** Cells the compiler itself needs, to be laid out with the program's. */
export const COMPILER_TEMPS: Readonly<Partial<Record<CellType, string>>> = {
  scalar: Array.from({ length: SCALAR_TEMPS }, (_, i) => `TMPS${i}`).join(" "),
  vector: Array.from({ length: VECTOR_TEMPS }, (_, i) => `TMPV${i}`).join(" "),
};

class StatementCompiler {
  readonly out: InterpretiveInstruction[] = [];
  #label: string | null = null;
  #tokens: string[] = [];
  #pos = 0;
  #source = "";
  #freeScalars: string[] = [];
  #freeVectors: string[] = [];

  constructor(private readonly cells: InterpretiveCells) {}

  public compile(line: string): void {
    const text = line.replace(/#.*$/, "").trim();
    if (!text) return;
    const label = /^([A-Z][A-Z0-9_]*):$/.exec(text);
    if (label) {
      if (this.#label) this.#emit("GOTO", { kind: "symbol", text: label[1] });
      this.#label = label[1];
      return;
    }
    this.#source = text;
    this.#freeScalars = Array.from({ length: SCALAR_TEMPS }, (_, i) => `TMPS${i}`);
    this.#freeVectors = Array.from({ length: VECTOR_TEMPS }, (_, i) => `TMPV${i}`);
    this.#statement(text);
  }

  public finish(): void {
    if (this.#label) throw new Error(`Label ${this.#label} has no instruction after it`);
  }

  #statement(text: string): void {
    const goto = /^goto (\w+)$/.exec(text);
    if (goto) return this.#emit("GOTO", { kind: "symbol", text: goto[1] });
    if (text === "return") return this.#emit("RET", NONE);
    if (text === "yield") return this.#emit("YIELD", NONE);
    const call = /^(call|native) (\w+)$/.exec(text);
    if (call) {
      const op = call[1] === "call" ? "CALL" : "NATIVE";
      return this.#emit(op, { kind: "symbol", text: call[2] }, { kind: "bank", label: call[2] });
    }
    const is = /^if (\w+) is (-?\d+) goto (\w+)$/.exec(text);
    if (is) {
      return this.#emit("IFIS", { kind: "symbol", text: is[3] }, this.#cell(is[1], "word"), {
        kind: "symbol",
        text: word(toAgc15(Number(is[2]))),
      });
    }
    const set = /^(\w+) := (-?\d+)$/.exec(text);
    if (set) {
      return this.#emit("SETI", this.#cell(set[1], "word"), {
        kind: "symbol",
        text: word(toAgc15(Number(set[2]))),
      });
    }
    const branch = /^if (.+) goto (\w+)$/.exec(text);
    if (branch) {
      this.#open(branch[1]);
      const left = this.#sum();
      const relation = this.#next();
      const right = this.#sum();
      this.#close();
      const [a, b] = relation === "<" ? [left, right] : [right, left];
      if (relation !== "<" && relation !== ">") this.#fail("expected < or >");
      if (a.vector || b.vector) this.#fail("cannot compare vectors");
      return this.#emit("IFLT", { kind: "symbol", text: branch[2] }, a.operand, b.operand);
    }
    const assign = /^(\w+(?:\.[XYZ])?) = (.+)$/.exec(text);
    if (!assign) return this.#fail("not a statement");
    this.#assign(assign[1], assign[2]);
  }

  #assign(name: string, expression: string): void {
    const target = findCell(this.cells, name);
    if (!target) return this.#fail(`unknown cell ${name}`);
    const dst: Operand = { kind: "cell", addr: target.addr, name };
    const scaled = /^(fix|cdu|copy)\((.+?)(?:, (-?\d+))?\)$/.exec(expression);
    if (scaled?.[1] === "copy") {
      const from = this.cells[scaled[2]];
      if (!from || !scaled[3]) return this.#fail("copy needs a cell and a word count");
      return this.#emit(
        "COPY",
        dst,
        { kind: "cell", addr: from.addr, name: scaled[2] },
        { kind: "symbol", text: word(Number(scaled[3])) }
      );
    }
    if (scaled) {
      // fix(expression, n): fixed point, with 2^n as full scale. cdu(turns): a gimbal-angle word
      this.#open(scaled[2]);
      const value = this.#sum();
      this.#close();
      const op = scaled[1] === "cdu" ? "FIXCDU" : target.type === "word" ? "FIXSP" : "FIXDP";
      if (target.type !== "word" && target.type !== "double") this.#fail("fix needs a fixed cell");
      return this.#emit(op, dst, value.operand, {
        kind: "symbol",
        text: word(toAgc15(Number(scaled[3] ?? 0))),
      });
    }
    this.#open(expression);
    const value = this.#sum();
    this.#close();
    const vector = target.type === "vector";
    if (value.vector !== vector) this.#fail("mixes a vector and a scalar");
    // The last instruction can write the target itself instead of a temporary
    const last = this.out.at(-1);
    if (
      last &&
      last.source === this.#source &&
      last.dst === value.operand &&
      value.operand.kind === "cell"
    ) {
      this.out[this.out.length - 1] = { ...last, dst };
      return;
    }
    this.#emit(vector ? "VMOV" : "MOV", dst, value.operand);
  }

  #sum(): Value {
    let left = this.#product();
    while (this.#peek() === "+" || this.#peek() === "-") {
      const op = this.#next() === "+" ? "ADD" : "SUB";
      const right = this.#product();
      if (left.vector !== right.vector) this.#fail("adds a vector and a scalar");
      left = this.#combine(left.vector ? `V${op}` : op, left, right, left.vector);
    }
    return left;
  }

  #product(): Value {
    let left = this.#factor();
    while (this.#peek() === "*" || this.#peek() === "/") {
      const op = this.#next();
      const right = this.#factor();
      if (op === "/") {
        if (right.vector || left.vector) this.#fail("divides with a vector");
        left = this.#combine("DIV", left, right, false);
      } else if (left.vector && right.vector) {
        this.#fail("multiplies two vectors: use dot or cross");
      } else if (left.vector || right.vector) {
        const [s, v] = left.vector ? [right, left] : [left, right];
        left = this.#combine("VSCL", s, v, true);
      } else {
        left = this.#combine("MUL", left, right, false);
      }
    }
    return left;
  }

  #factor(): Value {
    const token = this.#next();
    if (token === "(") {
      const value = this.#sum();
      this.#expect(")");
      return value;
    }
    if (token === "-") {
      if (/^[\d.]/.test(this.#peek())) {
        return { operand: { kind: "number", value: -Number(this.#next()) }, vector: false };
      }
      const value = this.#factor();
      return this.#combine(
        value.vector ? "VSCL" : "MUL",
        { operand: { kind: "number", value: -1 }, vector: false },
        value,
        value.vector
      );
    }
    if (/^[\d.]/.test(token)) {
      return { operand: { kind: "number", value: Number(token) }, vector: false };
    }
    if (this.#peek() === "(") return this.#call(token);
    const cell = findCell(this.cells, token);
    if (!cell || (cell.type !== "scalar" && cell.type !== "vector")) {
      return this.#fail(`${token} is not a number`);
    }
    return {
      operand: { kind: "cell", addr: cell.addr, name: token },
      vector: cell.type === "vector",
    };
  }

  #call(name: string): Value {
    this.#expect("(");
    if (name === "float") {
      // float(CELL, n): from fixed point, with 2^n as full scale
      const cell = this.#next();
      this.#expect(",");
      const sign = this.#peek() === "-" ? (this.#next(), -1) : 1;
      const scale = toAgc15(sign * Number(this.#next()));
      this.#expect(")");
      const single = this.cells[cell]?.type === "word";
      return this.#result(
        single ? "FLTSP" : "FLTDP",
        this.#cell(cell, single ? "word" : "double"),
        { kind: "symbol", text: word(scale) }
      );
    }
    if (name === "sincdu" || name === "coscdu") {
      const cell = this.#next();
      this.#expect(")");
      return this.#result(name === "sincdu" ? "SINCDU" : "COSCDU", this.#cell(cell, "word"), NONE);
    }
    const args = [this.#sum()];
    while (this.#peek() === ",") {
      this.#next();
      args.push(this.#sum());
    }
    this.#expect(")");
    const vectors = args.filter((a) => a.vector).length;
    const need = (count: number, vectorCount: number): void => {
      if (args.length !== count || vectors !== vectorCount) this.#fail(`misuses ${name}`);
    };
    switch (name) {
      case "sqrt":
      case "abs":
        need(1, 0);
        return this.#combine(name === "sqrt" ? "SQRT" : "ABS", args[0], null, false);
      case "max":
      case "min":
        need(2, 0);
        return this.#combine(name === "max" ? "MAX" : "MIN", args[0], args[1], false);
      case "arctan": // arctan(y, x), in turns
        need(2, 0);
        return this.#combine("ARCTAN", args[0], args[1], false);
      case "dot":
        need(2, 2);
        return this.#combine("DOT", args[0], args[1], false);
      case "cross":
        need(2, 2);
        return this.#combine("CROSS", args[0], args[1], true);
      case "mag": {
        need(1, 1);
        const square = this.#combine("DOT", args[0], args[0], false);
        return this.#combine("SQRT", square, null, false);
      }
      case "unit": {
        need(1, 1);
        const square = this.#result("DOT", args[0].operand, args[0].operand);
        const length = this.#combine("SQRT", square, null, false);
        const inverse = this.#combine(
          "DIV",
          { operand: { kind: "number", value: 1 }, vector: false },
          length,
          false
        );
        return this.#combine("VSCL", inverse, args[0], true);
      }
      default:
        return this.#fail(`unknown function ${name}`);
    }
  }

  #result(op: InterpretiveOp, a: Operand, b: Operand): Value {
    const value = { operand: this.#temp(false), vector: false };
    this.#emit(op, value.operand, a, b);
    return value;
  }

  /** Emit an operation on finished values, giving their temporaries back first. */
  #combine(op: string, a: Value, b: Value | null, vector: boolean): Value {
    this.#release(a);
    if (b && b.operand !== a.operand) this.#release(b);
    const operand = this.#temp(vector);
    this.#emit(op as InterpretiveOp, operand, a.operand, b?.operand ?? NONE);
    return { operand, vector };
  }

  #temp(vector: boolean): Operand {
    const name = (vector ? this.#freeVectors : this.#freeScalars).shift();
    if (!name) return this.#fail("needs more temporaries: split the statement");
    return { kind: "cell", addr: this.cells[name].addr, name };
  }

  #release({ operand, vector }: Value): void {
    if (operand.kind !== "cell" || !operand.name.startsWith("TMP")) return;
    const free = vector ? this.#freeVectors : this.#freeScalars;
    if (!free.includes(operand.name)) free.unshift(operand.name);
  }

  #cell(name: string, type: CellType): Operand {
    const cell = this.cells[name];
    if (!cell || cell.type !== type) return this.#fail(`${name} is not a ${type} cell`);
    return { kind: "cell", addr: cell.addr, name };
  }

  #emit(op: InterpretiveOp, dst: Operand, a: Operand = NONE, b: Operand = NONE): void {
    this.out.push({ label: this.#label, op, dst, a, b, source: this.#source });
    this.#label = null;
  }

  #open(expression: string): void {
    this.#tokens =
      expression.match(/\d+\.?\d*(?:e-?\d+)?|\.\d+|\w+(?:\.[XYZ])?|[-+*/(),<>]/g) ?? [];
    this.#pos = 0;
  }

  #close(): void {
    if (this.#pos < this.#tokens.length) this.#fail(`unexpected ${this.#peek()}`);
  }

  #peek(): string {
    return this.#tokens[this.#pos] ?? "";
  }

  #next(): string {
    return this.#tokens[this.#pos++] ?? "";
  }

  #expect(token: string): void {
    if (this.#next() !== token) this.#fail(`expected ${token}`);
  }

  #fail(reason: string): never {
    throw new Error(`Interpretive listing: ${reason} in "${this.#source}"`);
  }
}

const word = (value: number): string => `0o${value.toString(8)}`;

/** Compile a listing to instructions. */
export function compileInterpretive(
  listing: string,
  cells: InterpretiveCells
): InterpretiveInstruction[] {
  const compiler = new StatementCompiler(cells);
  for (const line of listing.split("\n")) compiler.compile(line);
  compiler.finish();
  return compiler.out;
}

/** A number as the interpreter holds it: exponent, then a mantissa of at least one half. */
export function encodeFloat(value: number): [number, number, number] {
  if (value === 0) return [0, 0, 0];
  let exponent = Math.floor(Math.log2(Math.abs(value))) + 1;
  let mantissa = Math.round((value / 2 ** exponent) * 2 ** 28);
  if (Math.abs(mantissa) >= 2 ** 28) {
    exponent += 1;
    mantissa = Math.round((value / 2 ** exponent) * 2 ** 28);
  }
  return [toAgc15(exponent), ...toAgcDP(mantissa)];
}

export function decodeFloat([exponent, hi, lo]: readonly [number, number, number]): number {
  return (fromAgcDP(hi, lo) / 2 ** 28) * 2 ** fromAgc15(exponent);
}

/** Rope words for one listing, to be placed in a single switched bank with its own constants. */
export function assembleInterpretive(
  routine: string,
  listing: string,
  cells: InterpretiveCells
): string {
  const constants = new Map<number, string>();
  const operand = (o: Operand): string => {
    switch (o.kind) {
      case "cell":
        return `OCT     ${word(o.addr)}`;
      case "number": {
        const name = constants.get(o.value) ?? `${routine}_K${constants.size}`;
        constants.set(o.value, name);
        return `OCT     ${name} + ${word(FIXED_OPERAND_FLAG)}`;
      }
      case "symbol":
        return `OCT     ${o.text}`;
      case "bank":
        return `BBCON   ${o.label}`;
      case "none":
        return "OCT     0";
    }
  };
  const lines = [`        ROUTINE ${routine}`];
  for (const i of compileInterpretive(listing, cells)) {
    if (i.label) lines.push(`${i.label}:`);
    lines.push(
      `        OCT     ${word(INTERPRETIVE_OPS.indexOf(i.op))}    # ${i.op}: ${i.source}`,
      `        ${operand(i.dst)}`,
      `        ${operand(i.a)}`,
      `        ${operand(i.b)}`
    );
  }
  for (const [value, name] of constants) {
    lines.push(
      `${name}:`,
      ...encodeFloat(value).map((w) => `        OCT     ${word(w)}    # ${value}`)
    );
  }
  return lines.join("\n");
}
