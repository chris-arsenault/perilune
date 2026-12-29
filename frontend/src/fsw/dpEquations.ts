/**
 * Writes double-precision fixed-point equations as Block II assembly.
 *
 * Apollo's own programs used the Interpreter for this: a compact pseudo-code whose routines did
 * the DP multiply, divide and square root. Here each equation becomes direct calls on the same
 * kind of routines, which sit in fixed-fixed memory. Every number is a
 * fraction of a power of two (its scale): a cell of scale 24 holds values up to 2^24. Operands are
 * shifted to match, and nothing checks for overflow, so scales must cover every value that occurs.
 */

export type Expr =
  | { readonly op: "cell" | "constant"; readonly label: string; readonly scale: number }
  | { readonly op: "number"; readonly value: number; readonly scale: number }
  | { readonly op: "sum"; readonly terms: readonly Expr[]; readonly scale: number }
  | { readonly op: "times" | "over"; readonly a: Expr; readonly b: Expr; readonly scale: number }
  | { readonly op: "minus" | "root" | "at"; readonly a: Expr; readonly scale: number };

export const cell = (label: string, scale: number): Expr => ({ op: "cell", label, scale });
/** A constant, by default at the tightest scale that holds it. */
export const num = (value: number, scale = Math.floor(Math.log2(Math.abs(value))) + 1): Expr => ({
  op: "number",
  value,
  scale,
});
/** Sum at a stated scale, which must hold every partial sum. */
export const sum = (scale: number, ...terms: readonly Expr[]): Expr => ({
  op: "sum",
  terms,
  scale,
});
export const times = (a: Expr, b: Expr): Expr => ({
  op: "times",
  a,
  b,
  scale: a.scale + b.scale,
});
/** Quotient at a stated scale. The divisor is positive, the result at most half of full scale. */
export const over = (a: Expr, b: Expr, scale: number): Expr => ({ op: "over", a, b, scale });
export const minus = (a: Expr): Expr => ({ op: "minus", a, scale: a.scale });
/** Square root of an expression of even scale. */
export const root = (a: Expr): Expr => ({ op: "root", a, scale: a.scale / 2 });
/** The same value at another scale. */
export const at = (a: Expr, scale: number): Expr => ({ op: "at", a, scale });

export type Vec = readonly [Expr, Expr, Expr];
export const vector = (name: string, scale: number): Vec => [
  cell(`${name}X`, scale),
  cell(`${name}Y`, scale),
  cell(`${name}Z`, scale),
];
export const dot = (scale: number, a: Vec, b: Vec): Expr =>
  sum(scale, times(a[0], b[0]), times(a[1], b[1]), times(a[2], b[2]));
export const cross = (scale: number, a: Vec, b: Vec): Vec => {
  const part = (i: number, j: number) => sum(scale, times(a[i], b[j]), minus(times(a[j], b[i])));
  return [part(1, 2), part(2, 0), part(0, 1)];
};

/** Erasable the routines work in, shared by every bank that runs on the main thread. */
export const EQUATION_CELLS = [
  ["EQ_ACC", 2],
  ["EQ_OPD", 2],
  ["EQ_RES", 2],
  ["EQ_CNT", 1],
  ["EQ_TMP", 1],
  ["EQ_RET", 1],
  ["EQ_S0", 2],
  ["EQ_S1", 2],
  ["EQ_S2", 2],
  ["EQ_S3", 2],
  ["EQ_S4", 2],
  ["EQ_S5", 2],
] as const;
const STACK_DEPTH = 6;
const MAX_LEFT_SHIFT = 16;

const isLeaf = (e: Expr): boolean => e.op === "cell" || e.op === "constant" || e.op === "number";

/** Collects one bank's code and its constants. */
export class EquationBank {
  readonly #lines: string[] = [];
  readonly #constants = new Map<string, string>();
  #depth = 0;

  /** `prefix` keeps this bank's labels apart from the others'. */
  constructor(private readonly prefix: string) {}

  public raw(source: string): this {
    this.#lines.push(source);
    return this;
  }

  /** `label = expr`, at the scale of the cell. */
  public set(target: Expr, expr: Expr): this {
    if (target.op !== "cell") throw new Error("Only a cell can be set");
    this.#eval(at(expr, target.scale));
    return this.#emit("DCA     EQ_ACC", `DXCH    ${target.label}`);
  }

  public setVector(target: Vec, value: Vec): this {
    target.forEach((component, i) => this.set(component, value[i]));
    return this;
  }

  /** Jump if the expression is zero or negative. */
  public ifNotPositive(expr: Expr, label: string): this {
    this.#eval(expr);
    return this.#emit(`TC      EQ_SGN`, `BZMF    ${label}`);
  }

  /** Leave the high word of the expression, at this scale, in A. */
  public single(expr: Expr, scale: number): this {
    this.#eval(at(expr, scale));
    return this.#emit("CA      EQ_ACC");
  }

  /** The bank's code, followed by its constants. */
  public source(): string {
    const constants = [...this.#constants].map(([label, data]) => `${label}:\n        ${data}`);
    return `${this.#lines.join("\n")}\n${constants.join("\n")}\n`;
  }

  #emit(...lines: readonly string[]): this {
    for (const line of lines) this.#lines.push(`        ${line}`);
    return this;
  }

  #constant(value: number, scale: number): string {
    const word = Math.round((value / 2 ** scale) * 2 ** 28);
    if (Math.abs(word) >= 2 ** 28) throw new Error(`${value} does not fit scale ${scale}`);
    const label = `${this.prefix}K${word < 0 ? "M" : ""}${Math.abs(word)}`;
    this.#constants.set(label, `2DEC    ${word}`);
    return label;
  }

  #address(leaf: Expr): string {
    if (leaf.op === "number") return this.#constant(leaf.value, leaf.scale);
    if (leaf.op === "cell" || leaf.op === "constant") return leaf.label;
    throw new Error("Not an operand");
  }

  #withStack(use: (label: string) => void): void {
    if (this.#depth >= STACK_DEPTH) throw new Error("Equation too deep");
    const label = `EQ_S${this.#depth}`;
    this.#depth += 1;
    use(label);
    this.#depth -= 1;
  }

  /** Multiply the fraction in EQ_ACC by 2^bits. */
  #shift(bits: number): void {
    for (let left = bits; left > 0; left -= MAX_LEFT_SHIFT) {
      this.#emit(`TC      EQ_SL${Math.min(left, MAX_LEFT_SHIFT)}`);
    }
    let right = -bits;
    while (right > 0) {
      const step = Math.min(right, 13);
      const label = `${this.prefix}R${step}`;
      this.#constants.set(label, `DEC     ${2 ** (14 - step)}`);
      this.#emit(`CA      ${label}`, `TC      EQ_SR`);
      right -= step;
    }
  }

  /** Put the expression in EQ_ACC, at its own scale. */
  #eval(e: Expr): void {
    switch (e.op) {
      case "cell":
      case "constant":
      case "number":
        this.#emit(`DCA     ${this.#address(e)}`, "DXCH    EQ_ACC");
        return;
      case "at":
        if (e.a.op === "number") return this.#eval({ ...e.a, scale: e.scale });
        this.#eval(e.a);
        return this.#shift(e.a.scale - e.scale);
      case "minus":
        this.#eval(e.a);
        this.#emit("DCS     EQ_ACC", "DXCH    EQ_ACC");
        return;
      case "root":
        this.#eval(e.a);
        this.#emit(`TC      EQ_SQR`);
        return;
      case "times": {
        const [a, b] = isLeaf(e.a) ? [e.b, e.a] : [e.a, e.b];
        this.#binary(a, b, "MUL");
        return;
      }
      case "over":
        this.#binary(at(e.a, e.b.scale + e.scale), e.b, "DIV");
        return;
      case "sum":
        return this.#evalSum(e.terms, e.scale);
    }
  }

  #binary(a: Expr, b: Expr, routine: string): void {
    const call = (operand: string) =>
      this.#emit(`DCA     ${operand}`, "DXCH    EQ_OPD", `TC      EQ_${routine}`);
    if (isLeaf(b)) {
      this.#eval(a);
      call(this.#address(b));
      return;
    }
    this.#eval(b);
    this.#withStack((label) => {
      this.#emit("DCA     EQ_ACC", `DXCH    ${label}`);
      this.#eval(a);
      call(label);
    });
  }

  #evalSum(terms: readonly Expr[], scale: number): void {
    const [first, ...rest] = terms.map((term) =>
      term.op === "number" ? { ...term, scale } : term.scale === scale ? term : at(term, scale)
    );
    const plain = rest.every((term) => isLeaf(term) || (term.op === "minus" && isLeaf(term.a)));
    this.#eval(first);
    const add = (term: Expr, into: string) => {
      const negative = term.op === "minus" && isLeaf(term.a);
      const operand = negative ? (term as { a: Expr }).a : term;
      if (isLeaf(operand)) this.#emit(`${negative ? "DCS" : "DCA"}     ${this.#address(operand)}`);
      else {
        this.#eval(term);
        this.#emit("DCA     EQ_ACC");
      }
      this.#emit(`DAS     ${into}`);
    };
    if (plain) {
      for (const term of rest) add(term, "EQ_ACC");
      return;
    }
    this.#withStack((label) => {
      this.#emit("DCA     EQ_ACC", `DXCH    ${label}`);
      for (const term of rest) add(term, label);
      this.#emit(`DCA     ${label}`, "DXCH    EQ_ACC");
    });
  }
}

/** The arithmetic routines, for a bank that is always in reach. */
export const EQUATION_ROUTINES_SOURCE = ((): string => {
  const doublings = Array.from({ length: MAX_LEFT_SHIFT }, (_, i) => {
    const label = `EQ_SL${MAX_LEFT_SHIFT - i}:`;
    return `${label}\n        DCA     EQ_ACC\n        DAS     EQ_ACC`;
  }).join("\n");
  return `# ---- EQ_MUL: EQ_ACC = EQ_ACC x EQ_OPD ----
EQ_MUL:
        CA      EQ_ACC
        MP      EQ_OPD
        DXCH    EQ_RES
        CA      EQ_ACC + 1
        MP      EQ_OPD
        TS      L
        CA      ZERO
        DAS     EQ_RES
        CA      EQ_ACC
        MP      EQ_OPD + 1
        TS      L
        CA      ZERO
        DAS     EQ_RES
        DCA     EQ_RES
        DXCH    EQ_ACC
        RETURN
# ---- EQ_SLn: EQ_ACC doubled n times ----
${doublings}
        RETURN
# ---- EQ_SR: EQ_ACC times the fraction in A ----
EQ_SR:
        TS      EQ_OPD
        CA      EQ_ACC + 1
        MP      EQ_OPD
        TS      EQ_TMP
        CA      EQ_ACC
        MP      EQ_OPD
        DXCH    EQ_ACC
        CA      EQ_TMP
        TS      L
        CA      ZERO
        DAS     EQ_ACC
        RETURN
# ---- EQ_SGN: A = a word with the sign of EQ_ACC, zero for zero ----
EQ_SGN:
        CA      EQ_ACC
        BZF     EQ_SGNL
        RETURN
EQ_SGNL:
        CA      EQ_ACC + 1
        RETURN
# ---- EQ_DIV: EQ_ACC = EQ_ACC / EQ_OPD, for EQ_OPD > 0 and a result up to one half ----
EQ_DIV:
        CA      EQ_D28
        TS      EQ_CNT
EQ_DV1:
        CA      EQ_OPD                  # Bring the divisor above one half
        AD      EQ_DM81
        BZMF    EQ_DV2
        TCF     EQ_DV3
EQ_DV2:
        CCS     EQ_CNT
        TCF     EQ_DV2A
        TCF     EQ_DV3
EQ_DV2A:
        TS      EQ_CNT
        DCA     EQ_OPD
        DAS     EQ_OPD
        DCA     EQ_ACC
        DAS     EQ_ACC
        TCF     EQ_DV1
EQ_DV3:
        DCA     EQ_ACC
        DV      EQ_OPD
        DXCH    EQ_RES
        CA      ZERO
        TS      L
        CA      EQ_RES + 1
        DV      EQ_OPD
        TS      EQ_RES + 1
        CA      EQ_RES                  # Allow for the low word of the divisor
        MP      EQ_OPD + 1
        DV      EQ_OPD
        COM
        TS      L
        CA      ZERO
        DAS     EQ_RES
        DCA     EQ_RES
        DXCH    EQ_ACC
        RETURN
# ---- EQ_SQR: EQ_ACC = square root of EQ_ACC, by Newton's method ----
EQ_SQR:
        QXCH    EQ_RET
        CA      ZERO
        TS      EQ_CNT
        TC      EQ_SGN
        BZMF    EQ_SQ0
EQ_SQ1:
        CA      EQ_ACC                  # Bring it above one quarter, two bits at a time
        AD      EQ_DM40
        BZMF    EQ_SQ2
        TCF     EQ_SQ3
EQ_SQ2:
        DCA     EQ_ACC
        DAS     EQ_ACC
        DCA     EQ_ACC
        DAS     EQ_ACC
        INCR    EQ_CNT
        TCF     EQ_SQ1
EQ_SQ3:
        CA      EQ_ACC
        MP      EQ_HALF
        AD      EQ_D8191
        TS      EQ_OPD
        TC      EQ_SQN
        TC      EQ_SQN
        TC      EQ_SQN
        DCA     EQ_ACC
        DV      EQ_OPD
        DXCH    EQ_RES
        CA      ZERO
        TS      L
        CA      EQ_RES + 1
        DV      EQ_OPD
        TS      EQ_RES + 1
        CA      EQ_OPD
        MP      EQ_HALF
        DXCH    EQ_ACC
        CA      EQ_RES
        MP      EQ_HALF
        DAS     EQ_ACC
        CA      EQ_RES + 1
        MP      EQ_HALF
        TS      L
        CA      ZERO
        DAS     EQ_ACC
        CA      EQ_CNT
        BZF     EQ_SQ4
        INDEX   EQ_CNT
        CA      EQ_PWR
        TC      EQ_SR
EQ_SQ4:
        QXCH    EQ_RET
        RETURN
EQ_SQ0:
        CA      ZERO
        TS      EQ_ACC
        TS      EQ_ACC + 1
        TCF     EQ_SQ4
EQ_SQN:
        DCA     EQ_ACC
        DV      EQ_OPD
        MP      EQ_HALF
        TS      EQ_TMP
        CA      EQ_OPD
        MP      EQ_HALF
        AD      EQ_TMP
        TS      EQ_OPD
        RETURN
EQ_HALF:
        DEC     8192
EQ_D8191:
        DEC     8191
EQ_D28:
        DEC     28
EQ_DM81:
        DEC     -8191
EQ_DM40:
        DEC     -4095
EQ_PWR:
${Array.from({ length: 15 }, (_, i) => `        DEC     ${Math.min(16_383, 2 ** (14 - i))}`).join("\n")}`;
})();
