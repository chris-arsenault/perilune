/**
 * Clean-room two-pass Block II Apollo Guidance Computer (`.agc`) assembler.
 *
 * Supports:
 * - Directives: `SETLOC`, `BANK`, `EBANK=`, `EQUALS` (and `=`), `ERASE`, `OCT`, `DEC`,
 *   `2DEC`, `ROUTINE`, `ENTRY`, `BBCON`, `GENADR`, `2CADR`, `NAME`, `VERSION`.
 * - Labels (column-1 or `LABEL:`), comments (`#` or `;`), octal/decimal/hex literals,
 *   expressions (`LABEL + 1`, `TABLE - 2`, unary `-`), pre-defined hardware registers
 *   & I/O channel symbols.
 * - Full Block II basic & extracode instruction sets with automatic `EXTEND` emission
 *   (or explicit `EXTEND` without duplication) plus standard YUL pseudo-ops
 *   (`RETURN`, `RELINT`, `INHINT`, `RESUME`, `NOOP`, `COM`, `DOUBLE`, `DDOUBL`,
 *   `SQUARE`, `ZL`, `ZQ`, `OVSK`, `TCAA`, `DTCB`, `DTCF`, `XLQ`, `XXALQ`, `CAF`, `TCR`).
 * - Produces an `AgcRomImage` with full `AgcSourceMap` (`byAddress`, `byLabel`, `routines`)
 *   and clear line-numbered `AgcAssemblerError` diagnostics on syntax/range/symbol errors.
 */

import {
  AGC_BANK_WORDS,
  AGC_FIXED_BANKS,
  AGC_FIXED_WORDS,
  AgcChannelIds,
  type AgcRomImage,
  type AgcSourceLocation,
  type AgcWord,
} from "../contracts";
import { AgcAddr, bankOffsetToCpuAddress } from "./memory";
import {
  AGC_MASK_15,
  AGC_MAX_DP_INT,
  AGC_MAX_INT_15,
  AGC_MIN_DP_INT,
  AGC_MIN_INT_15,
  AGC_NEG_ZERO_15,
  toAgc15,
  toAgc15Frac,
  toAgcDP,
  toAgcDPFrac,
} from "./onesComplement";

/** Options for `assembleAgc()`. */
export interface AssembleOptions {
  name?: string;
  version?: string;
}

/** Diagnostic error thrown by `assembleAgc()` with exact 1-based line number. */
export class AgcAssemblerError extends Error {
  public readonly line: number;
  public readonly sourceLine: string;
  public readonly reason: string;

  constructor(line: number, reason: string, sourceLine = "") {
    super(`Line ${line}: ${reason}`);
    this.name = "AgcAssemblerError";
    this.line = line;
    this.sourceLine = sourceLine;
    this.reason = reason;
  }
}

interface SymbolEntry {
  value: number;
  kind: "constant" | "erasable" | "fixed";
  bank?: number;
  flatAddress?: number;
}

interface ParsedLine {
  lineNo: number;
  raw: string;
  label: string | null;
  op: string | null;
  operand: string;
  comment: string;
}

const DIRECTIVES = new Set([
  "SETLOC",
  "BANK",
  "EBANK=",
  "EQUALS",
  "=",
  "ERASE",
  "OCT",
  "DEC",
  "2DEC",
  "ROUTINE",
  "ENTRY",
  "BBCON",
  "GENADR",
  "2CADR",
  "NAME",
  "VERSION",
]);

const NO_OPERAND_PSEUDOS: Readonly<Record<string, { word: AgcWord; extended: boolean }>> = {
  XXALQ: { word: 0o00000, extended: false },
  XLQ: { word: 0o00001, extended: false },
  RETURN: { word: 0o00002, extended: false },
  RELINT: { word: 0o00003, extended: false },
  INHINT: { word: 0o00004, extended: false },
  EXTEND: { word: 0o00006, extended: false },
  RESUME: { word: 0o50017, extended: false },
  NOOP: { word: 0o30000, extended: false },
  COM: { word: 0o40000, extended: false },
  DOUBLE: { word: 0o60000, extended: false },
  DDOUBL: { word: 0o20001, extended: false },
  SQUARE: { word: 0o70000, extended: true },
  ZL: { word: 0o22007, extended: false },
  ZQ: { word: 0o22007, extended: true },
  OVSK: { word: 0o54000, extended: false },
  TCAA: { word: 0o54005, extended: false },
  DTCB: { word: 0o52006, extended: false },
  DTCF: { word: 0o52005, extended: false },
};

type OperandKind =
  | "k12" // 0o0000..0o7777
  | "k12_dp" // double-precision: encodes (val + 1) in 0o0001..0o7777
  | "k10" // erasable 0o0000..0o1777
  | "k10_dp" // erasable DP: encodes (val + 1) in 0o0001..0o1777
  | "fixed12" // fixed-only 0o2000..0o7777 (TCF, BZF, BZMF)
  | "chan"; // channel 0o000..0o777

interface InstructionSpec {
  prefix: number;
  extended: boolean;
  operandKind: OperandKind;
}

const BASIC_INSTRUCTIONS: Readonly<Record<string, InstructionSpec>> = {
  TC: { prefix: 0o00000, extended: false, operandKind: "k12" },
  TCR: { prefix: 0o00000, extended: false, operandKind: "k12" },
  CCS: { prefix: 0o10000, extended: false, operandKind: "k10" },
  TCF: { prefix: 0o10000, extended: false, operandKind: "fixed12" },
  DAS: { prefix: 0o20000, extended: false, operandKind: "k10_dp" },
  LXCH: { prefix: 0o22000, extended: false, operandKind: "k10" },
  INCR: { prefix: 0o24000, extended: false, operandKind: "k10" },
  ADS: { prefix: 0o26000, extended: false, operandKind: "k10" },
  CA: { prefix: 0o30000, extended: false, operandKind: "k12" },
  CAF: { prefix: 0o30000, extended: false, operandKind: "k12" },
  CS: { prefix: 0o40000, extended: false, operandKind: "k12" },
  DXCH: { prefix: 0o52000, extended: false, operandKind: "k10_dp" },
  TS: { prefix: 0o54000, extended: false, operandKind: "k10" },
  XCH: { prefix: 0o56000, extended: false, operandKind: "k10" },
  AD: { prefix: 0o60000, extended: false, operandKind: "k12" },
  MASK: { prefix: 0o70000, extended: false, operandKind: "k12" },
};

const EXTRACODE_INSTRUCTIONS: Readonly<Record<string, InstructionSpec>> = {
  READ: { prefix: 0o00000, extended: true, operandKind: "chan" },
  WRITE: { prefix: 0o01000, extended: true, operandKind: "chan" },
  RAND: { prefix: 0o02000, extended: true, operandKind: "chan" },
  WAND: { prefix: 0o03000, extended: true, operandKind: "chan" },
  ROR: { prefix: 0o04000, extended: true, operandKind: "chan" },
  WOR: { prefix: 0o05000, extended: true, operandKind: "chan" },
  RXOR: { prefix: 0o06000, extended: true, operandKind: "chan" },
  EDRUPT: { prefix: 0o07000, extended: true, operandKind: "chan" },
  DV: { prefix: 0o10000, extended: true, operandKind: "k10" },
  BZF: { prefix: 0o10000, extended: true, operandKind: "fixed12" },
  MSU: { prefix: 0o20000, extended: true, operandKind: "k10" },
  QXCH: { prefix: 0o22000, extended: true, operandKind: "k10" },
  AUG: { prefix: 0o24000, extended: true, operandKind: "k10" },
  DIM: { prefix: 0o26000, extended: true, operandKind: "k10" },
  DCA: { prefix: 0o30000, extended: true, operandKind: "k12_dp" },
  DCS: { prefix: 0o40000, extended: true, operandKind: "k12_dp" },
  SU: { prefix: 0o60000, extended: true, operandKind: "k10" },
  BZMF: { prefix: 0o60000, extended: true, operandKind: "fixed12" },
  MP: { prefix: 0o70000, extended: true, operandKind: "k12" },
};

function isKnownKeyword(token: string): boolean {
  const up = token.toUpperCase();
  return (
    up === "INDEX" ||
    DIRECTIVES.has(up) ||
    up in NO_OPERAND_PSEUDOS ||
    up in BASIC_INSTRUCTIONS ||
    up in EXTRACODE_INSTRUCTIONS
  );
}

/** Build the pre-populated hardware register and channel symbol table. */
function createBuiltinSymbols(): Map<string, SymbolEntry> {
  const map = new Map<string, SymbolEntry>();
  for (const [name, addr] of Object.entries(AgcAddr)) {
    map.set(name, { value: addr, kind: "erasable" });
  }
  for (const [name, ch] of Object.entries(AgcChannelIds)) {
    map.set(name, { value: ch, kind: "constant" });
  }
  for (let ch = 1; ch <= 0o77; ch++) {
    const oct = ch.toString(8);
    map.set(`CHAN${oct}`, { value: ch, kind: "constant" });
    if (oct.length === 1) {
      map.set(`CHAN0${oct}`, { value: ch, kind: "constant" });
    }
  }
  return map;
}

/** Parse a single source line into label, mnemonic/directive, operand, and comment. */
function parseLine(raw: string, lineNo: number): ParsedLine {
  let code = raw;
  let comment = "";

  // Find earliest comment delimiter (# or ;)
  const hashIdx = raw.indexOf("#");
  const semiIdx = raw.indexOf(";");
  let commentIdx = -1;
  if (hashIdx >= 0 && semiIdx >= 0) {
    commentIdx = Math.min(hashIdx, semiIdx);
  } else {
    commentIdx = Math.max(hashIdx, semiIdx);
  }

  if (commentIdx >= 0) {
    code = raw.slice(0, commentIdx);
    comment = raw.slice(commentIdx + 1).trim();
  }

  const trimmedRight = code.trimEnd();
  if (trimmedRight.trim().length === 0) {
    return { lineNo, raw, label: null, op: null, operand: "", comment };
  }

  let label: string | null = null;
  let rest = trimmedRight;

  // Check for explicit `LABEL:` anywhere at start of code
  const colonMatch = rest.match(/^\s*([A-Za-z_.$][A-Za-z0-9_.$]*):\s*(.*)$/);
  if (colonMatch) {
    label = colonMatch[1];
    rest = colonMatch[2].trim();
  } else {
    const startsAtCol1 = !/^\s/.test(rest);
    rest = rest.trim();
    const parts = rest.split(/\s+/);
    const first = parts[0];

    if (
      parts.length >= 2 &&
      !isKnownKeyword(first) &&
      (isKnownKeyword(parts[1]) || parts[1].toUpperCase() === "EQUALS" || parts[1] === "=")
    ) {
      // `LABEL OP ...` works both at column 1 and inside indented template strings
      label = first;
      rest = rest.slice(first.length).trim();
    } else if (startsAtCol1 && !isKnownKeyword(first)) {
      label = first;
      rest = rest.slice(first.length).trim();
    }
  }

  if (rest.length === 0) {
    return { lineNo, raw, label, op: null, operand: "", comment };
  }

  const opMatch = rest.match(/^(\S+)(?:\s+(.*))?$/);
  if (!opMatch) {
    return { lineNo, raw, label, op: null, operand: "", comment };
  }

  const op = opMatch[1].toUpperCase();
  const operand = (opMatch[2] ?? "").trim();

  return { lineNo, raw, label, op, operand, comment };
}

/** Parse an integer literal in octal-default AGC expression syntax. */
function parseOctalDefaultLiteral(token: string, lineNo: number, rawLine: string): number {
  if (/^0[oO][0-7]+$/.test(token)) {
    return parseInt(token.slice(2), 8);
  }
  if (/^0[xX][0-9a-fA-F]+$/.test(token)) {
    return parseInt(token.slice(2), 16);
  }
  if (/^[0-9]+[dD]$/.test(token)) {
    return parseInt(token.slice(0, -1), 10);
  }
  if (/^[0-7]+$/.test(token)) {
    return parseInt(token, 8);
  }
  if (/^[0-9]+$/.test(token)) {
    throw new AgcAssemblerError(
      lineNo,
      `Invalid octal literal "${token}" (append 'D' for decimal)`,
      rawLine
    );
  }
  throw new AgcAssemblerError(lineNo, `Invalid numeric token "${token}"`, rawLine);
}

/**
 * Evaluate a simple arithmetic expression (`+`, `-`, `*`, parentheses, unary `+/-`,
 * symbols, and octal/decimal literals).
 */
function evalExpression(
  expr: string,
  symbols: Map<string, SymbolEntry>,
  lineNo: number,
  rawLine: string
): number {
  const tokens: string[] = [];
  let i = 0;
  while (i < expr.length) {
    const ch = expr[i];
    if (/\s/.test(ch)) {
      i++;
      continue;
    }
    if (ch === "+" || ch === "-" || ch === "*" || ch === "(" || ch === ")") {
      tokens.push(ch);
      i++;
      continue;
    }
    const start = i;
    while (i < expr.length && !/[\s+\-*()]/.test(expr[i])) {
      i++;
    }
    tokens.push(expr.slice(start, i));
  }

  if (tokens.length === 0) {
    throw new AgcAssemblerError(lineNo, "Expected expression", rawLine);
  }

  let pos = 0;

  function parseAddSub(): number {
    let left = parseMul();
    while (pos < tokens.length && (tokens[pos] === "+" || tokens[pos] === "-")) {
      const op = tokens[pos++];
      const right = parseMul();
      left = op === "+" ? left + right : left - right;
    }
    return left;
  }

  function parseMul(): number {
    let left = parseUnary();
    while (pos < tokens.length && tokens[pos] === "*") {
      pos++;
      const right = parseUnary();
      left = left * right;
    }
    return left;
  }

  function parseUnary(): number {
    if (tokens[pos] === "+") {
      pos++;
      return parseUnary();
    }
    if (tokens[pos] === "-") {
      pos++;
      return -parseUnary();
    }
    return parsePrimary();
  }

  function parsePrimary(): number {
    if (pos >= tokens.length) {
      throw new AgcAssemblerError(lineNo, `Unexpected end of expression "${expr}"`, rawLine);
    }
    const tok = tokens[pos++];
    if (tok === "(") {
      const val = parseAddSub();
      if (tokens[pos] !== ")") {
        throw new AgcAssemblerError(lineNo, `Missing closing ')' in "${expr}"`, rawLine);
      }
      pos++;
      return val;
    }

    if (/^[0-9]/.test(tok)) {
      return parseOctalDefaultLiteral(tok, lineNo, rawLine);
    }

    const sym = symbols.get(tok) ?? symbols.get(tok.toUpperCase());
    if (!sym) {
      throw new AgcAssemblerError(lineNo, `Undefined symbol "${tok}"`, rawLine);
    }
    return sym.value;
  }

  const result = parseAddSub();
  if (pos < tokens.length) {
    throw new AgcAssemblerError(
      lineNo,
      `Unexpected token "${tokens[pos]}" in expression "${expr}"`,
      rawLine
    );
  }
  return result;
}

/** Parse a `DEC` / `2DEC` numeric literal (integer or fractional float), preserving `-0`. */
function parseDecimalLiteral(
  operand: string,
  lineNo: number,
  rawLine: string
): { value: number; isFraction: boolean; isNegZero: boolean } {
  const cleaned = operand.trim();
  if (cleaned.length === 0) {
    throw new AgcAssemblerError(lineNo, "DEC/2DEC requires a numeric operand", rawLine);
  }
  const num = Number(cleaned);
  if (!Number.isFinite(num)) {
    throw new AgcAssemblerError(lineNo, `Invalid decimal number "${cleaned}"`, rawLine);
  }
  const isNegZero = Object.is(num, -0) || (num === 0 && cleaned.startsWith("-"));
  const isFraction = cleaned.includes(".") && Math.abs(num) < 1;
  return { value: num, isFraction, isNegZero };
}

/**
 * Encode a physical fixed-memory bank (`0o00`..`0o43`) into the 5-bit `FB` field (`0o00`..`0o37`)
 * used in `BBCON` and `2CADR`. Superbanks `0o40`..`0o43` map to `FB = 0o30`..`0o33` (paired with
 * Channel `0o07` `SUPERBNK = 0o100`).
 */
function encodeFbBankBits(bank: number, lineNo: number, rawLine: string): number {
  if (bank < 0 || bank >= AGC_FIXED_BANKS) {
    throw new AgcAssemblerError(
      lineNo,
      `Fixed bank 0o${bank.toString(8)} out of range (0o00..0o43)`,
      rawLine
    );
  }
  return bank >= 0o40 ? (bank - 0o10) & 0o37 : bank & 0o37;
}

/** Location counter state shared across Pass 1 and Pass 2. */
interface LocationState {
  space: "fixed" | "erasable";
  bank: number;
  bankCursors: number[];
  ebank: number;
  erasableAddr: number;
  pendingExtend: boolean;
  afterExtendedIndex: boolean;
}

function createLocationState(): LocationState {
  return {
    space: "fixed",
    bank: 0o02,
    bankCursors: new Array<number>(AGC_FIXED_BANKS).fill(0),
    ebank: 0,
    erasableAddr: 0o0061,
    pendingExtend: false,
    afterExtendedIndex: false,
  };
}

function applySetloc(loc: LocationState, target: number, lineNo: number, rawLine: string): void {
  loc.pendingExtend = false;
  loc.afterExtendedIndex = false;

  if (target < 0) {
    throw new AgcAssemblerError(lineNo, `SETLOC address cannot be negative (${target})`, rawLine);
  }
  if (target < 0o2000) {
    loc.space = "erasable";
    loc.erasableAddr = target;
    return;
  }
  if (target < 0o4000) {
    loc.space = "fixed";
    loc.bankCursors[loc.bank] = target - 0o2000;
    return;
  }
  if (target < 0o6000) {
    loc.space = "fixed";
    loc.bank = 0o02;
    loc.bankCursors[0o02] = target - 0o4000;
    return;
  }
  if (target < 0o10000) {
    loc.space = "fixed";
    loc.bank = 0o03;
    loc.bankCursors[0o03] = target - 0o6000;
    return;
  }
  if (target < AGC_FIXED_WORDS) {
    loc.space = "fixed";
    loc.bank = Math.floor(target / AGC_BANK_WORDS);
    loc.bankCursors[loc.bank] = target % AGC_BANK_WORDS;
    return;
  }
  throw new AgcAssemblerError(
    lineNo,
    `SETLOC address 0o${target.toString(8)} exceeds fixed ROM size`,
    rawLine
  );
}

function applyBank(loc: LocationState, bankNum: number, lineNo: number, rawLine: string): void {
  if (bankNum < 0 || bankNum >= AGC_FIXED_BANKS) {
    throw new AgcAssemblerError(
      lineNo,
      `BANK 0o${bankNum.toString(8)} out of range (0o00..0o43)`,
      rawLine
    );
  }
  loc.space = "fixed";
  loc.bank = bankNum;
  loc.pendingExtend = false;
  loc.afterExtendedIndex = false;
}

function advanceFixedWords(
  loc: LocationState,
  count: number,
  lineNo: number,
  rawLine: string
): { bank: number; offset: number; flat: number; cpuAddress: number } {
  if (loc.space !== "fixed") {
    throw new AgcAssemblerError(
      lineNo,
      "Cannot emit fixed-memory instructions/constants while in erasable SETLOC",
      rawLine
    );
  }
  const offset = loc.bankCursors[loc.bank];
  if (offset + count > AGC_BANK_WORDS) {
    throw new AgcAssemblerError(
      lineNo,
      `Fixed bank 0o${loc.bank.toString(8)} overflow at offset 0o${offset.toString(8)}`,
      rawLine
    );
  }
  const flat = loc.bank * AGC_BANK_WORDS + offset;
  const cpuAddress = bankOffsetToCpuAddress(loc.bank, offset);
  loc.bankCursors[loc.bank] = offset + count;
  return { bank: loc.bank, offset, flat, cpuAddress };
}

function encodeOperandWord(
  spec: InstructionSpec,
  val: number,
  op: string,
  lineNo: number,
  rawLine: string
): AgcWord {
  switch (spec.operandKind) {
    case "k12":
      if (val < 0 || val > 0o7777) {
        throw new AgcAssemblerError(
          lineNo,
          `${op} operand 0o${val.toString(8)} out of 12-bit range (0o0000..0o7777)`,
          rawLine
        );
      }
      return (spec.prefix | val) & AGC_MASK_15;

    case "k12_dp": {
      const encoded = val + 1;
      if (val < 0 || encoded > 0o7777) {
        throw new AgcAssemblerError(
          lineNo,
          `${op} double-precision operand 0o${val.toString(8)} out of range (0o0000..0o7776)`,
          rawLine
        );
      }
      return (spec.prefix | encoded) & AGC_MASK_15;
    }

    case "k10":
      if (val < 0 || val > 0o1777) {
        throw new AgcAssemblerError(
          lineNo,
          `${op} requires 10-bit erasable address (0o0000..0o1777), got 0o${val.toString(8)}`,
          rawLine
        );
      }
      return (spec.prefix | val) & AGC_MASK_15;

    case "k10_dp": {
      const encoded = val + 1;
      if (val < 0 || encoded > 0o1777) {
        throw new AgcAssemblerError(
          lineNo,
          `${op} double-precision erasable address 0o${val.toString(8)} out of range (0o0000..0o1776)`,
          rawLine
        );
      }
      return (spec.prefix | encoded) & AGC_MASK_15;
    }

    case "fixed12":
      if (val < 0o2000 || val > 0o7777) {
        throw new AgcAssemblerError(
          lineNo,
          `${op} requires fixed-memory target (0o2000..0o7777), got 0o${val.toString(8)}`,
          rawLine
        );
      }
      return (spec.prefix | val) & AGC_MASK_15;

    case "chan":
      if (val < 0 || val > 0o777) {
        throw new AgcAssemblerError(
          lineNo,
          `${op} channel 0o${val.toString(8)} out of range (0o000..0o777)`,
          rawLine
        );
      }
      return (spec.prefix | val) & AGC_MASK_15;
  }
}

/**
 * Assemble clean-room Block II `.agc` assembly source into an `AgcRomImage`
 * complete with `words` (`Uint16Array(36864)`), `entryAddress`, and `sourceMap`.
 */
export function assembleAgc(source: string, options: AssembleOptions = {}): AgcRomImage {
  const rawLines = source.split(/\r?\n/);
  const parsedLines: ParsedLine[] = rawLines.map((raw, idx) => parseLine(raw, idx + 1));

  const symbols = createBuiltinSymbols();
  const userDefinedLabels = new Set<string>();
  const deferredEquals: { label: string; expr: string; lineNo: number; raw: string }[] = [];

  let romName = options.name ?? "PERILUNE-AGC";
  let romVersion = options.version ?? "1.0.0";
  let entryExpr: { expr: string; lineNo: number; raw: string } | null = null;

  const byLabel: Record<string, number> = {};

  const defineLabel = (name: string, entry: SymbolEntry, lineNo: number, rawLine: string): void => {
    if (userDefinedLabels.has(name)) {
      throw new AgcAssemblerError(lineNo, `Duplicate symbol "${name}"`, rawLine);
    }
    userDefinedLabels.add(name);
    symbols.set(name, entry);
    if (entry.kind === "fixed" && entry.flatAddress !== undefined) {
      byLabel[name] = entry.flatAddress;
    }
  };

  // ==================== PASS 1: Symbol & Address Collection ====================
  const loc1 = createLocationState();

  for (const pl of parsedLines) {
    const { lineNo, raw, label, op, operand } = pl;

    // Handle `LABEL EQUALS expr` / `LABEL = expr`
    if (op === "EQUALS" || op === "=") {
      if (!label) {
        throw new AgcAssemblerError(lineNo, `${op} requires a preceding symbol name`, raw);
      }
      try {
        const val = evalExpression(operand, symbols, lineNo, raw);
        defineLabel(label, { value: val, kind: "constant" }, lineNo, raw);
      } catch {
        // Defer forward-referenced EQUALS until all labels are collected
        if (userDefinedLabels.has(label)) {
          throw new AgcAssemblerError(lineNo, `Duplicate symbol "${label}"`, raw);
        }
        userDefinedLabels.add(label);
        deferredEquals.push({ label, expr: operand, lineNo, raw });
      }
      continue;
    }

    // Directives that change location counter BEFORE any label?
    // SETLOC/BANK/EBANK=/ROUTINE/ENTRY/NAME/VERSION don't take a label on the same line,
    // except if someone writes `LBL SETLOC ...` (rare). Handle location directives first.
    if (op === "SETLOC") {
      const target = evalExpression(operand, symbols, lineNo, raw);
      applySetloc(loc1, target, lineNo, raw);
      continue;
    }
    if (op === "BANK") {
      const bankNum = evalExpression(operand, symbols, lineNo, raw);
      applyBank(loc1, bankNum, lineNo, raw);
      continue;
    }
    if (op === "EBANK=") {
      const eb = evalExpression(operand, symbols, lineNo, raw);
      if (eb < 0 || eb > 7) {
        throw new AgcAssemblerError(lineNo, `EBANK= ${eb} out of range (0..7)`, raw);
      }
      loc1.ebank = eb;
      continue;
    }
    if (op === "ROUTINE") {
      continue;
    }
    if (op === "ENTRY") {
      entryExpr = { expr: operand, lineNo, raw };
      continue;
    }
    if (op === "NAME") {
      if (operand.length > 0) romName = operand;
      continue;
    }
    if (op === "VERSION") {
      if (operand.length > 0) romVersion = operand;
      continue;
    }

    // Handle `ERASE` (allocates erasable words)
    if (op === "ERASE") {
      const count = operand.length > 0 ? evalExpression(operand, symbols, lineNo, raw) : 1;
      if (count < 1) {
        throw new AgcAssemblerError(lineNo, `ERASE count must be >= 1`, raw);
      }
      if (loc1.erasableAddr + count > 0o2000) {
        throw new AgcAssemblerError(
          lineNo,
          `ERASE exceeds 10-bit erasable window at 0o${loc1.erasableAddr.toString(8)}`,
          raw
        );
      }
      if (label) {
        defineLabel(label, { value: loc1.erasableAddr, kind: "erasable" }, lineNo, raw);
      }
      loc1.erasableAddr += count;
      continue;
    }

    // Define label at current location counter
    if (label) {
      if (loc1.space === "erasable") {
        defineLabel(label, { value: loc1.erasableAddr, kind: "erasable" }, lineNo, raw);
      } else {
        const offset = loc1.bankCursors[loc1.bank];
        const flat = loc1.bank * AGC_BANK_WORDS + offset;
        const cpuAddress = bankOffsetToCpuAddress(loc1.bank, offset);
        defineLabel(
          label,
          { value: cpuAddress, kind: "fixed", bank: loc1.bank, flatAddress: flat },
          lineNo,
          raw
        );
      }
    }

    if (!op) {
      continue;
    }

    // Count emitted words in Pass 1 (must match Pass 2 identically!)
    const extActive1 = loc1.pendingExtend || loc1.afterExtendedIndex;
    if (op === "OCT" || op === "DEC" || op === "BBCON" || op === "GENADR") {
      advanceFixedWords(loc1, 1, lineNo, raw);
      loc1.pendingExtend = false;
      loc1.afterExtendedIndex = false;
    } else if (op === "2DEC" || op === "2CADR") {
      advanceFixedWords(loc1, 2, lineNo, raw);
      loc1.pendingExtend = false;
      loc1.afterExtendedIndex = false;
    } else if (op === "EXTEND") {
      if (extActive1) {
        throw new AgcAssemblerError(lineNo, "Duplicate EXTEND (EXTEND is already active)", raw);
      }
      advanceFixedWords(loc1, 1, lineNo, raw);
      loc1.pendingExtend = true;
      loc1.afterExtendedIndex = false;
    } else if (op === "INDEX") {
      advanceFixedWords(loc1, 1, lineNo, raw);
      if (extActive1) {
        loc1.pendingExtend = false;
        loc1.afterExtendedIndex = true;
      } else {
        loc1.pendingExtend = false;
        loc1.afterExtendedIndex = false;
      }
    } else if (op in NO_OPERAND_PSEUDOS) {
      const pseudo = NO_OPERAND_PSEUDOS[op];
      if (pseudo.extended) {
        const wordsNeeded = extActive1 ? 1 : 2;
        advanceFixedWords(loc1, wordsNeeded, lineNo, raw);
      } else {
        if (extActive1) {
          throw new AgcAssemblerError(
            lineNo,
            `EXTEND cannot precede basic instruction "${op}"`,
            raw
          );
        }
        advanceFixedWords(loc1, 1, lineNo, raw);
      }
      loc1.pendingExtend = false;
      loc1.afterExtendedIndex = false;
    } else if (op in BASIC_INSTRUCTIONS) {
      if (extActive1) {
        throw new AgcAssemblerError(lineNo, `EXTEND cannot precede basic instruction "${op}"`, raw);
      }
      advanceFixedWords(loc1, 1, lineNo, raw);
      loc1.pendingExtend = false;
      loc1.afterExtendedIndex = false;
    } else if (op in EXTRACODE_INSTRUCTIONS) {
      const wordsNeeded = extActive1 ? 1 : 2;
      advanceFixedWords(loc1, wordsNeeded, lineNo, raw);
      loc1.pendingExtend = false;
      loc1.afterExtendedIndex = false;
    } else {
      throw new AgcAssemblerError(lineNo, `Unknown mnemonic or directive "${op}"`, raw);
    }
  }

  // Resolve any deferred forward-referenced EQUALS via fixpoint iteration
  let remaining = deferredEquals;
  while (remaining.length > 0) {
    const nextRemaining: typeof deferredEquals = [];
    let progress = false;
    for (const item of remaining) {
      try {
        const val = evalExpression(item.expr, symbols, item.lineNo, item.raw);
        symbols.set(item.label, { value: val, kind: "constant" });
        progress = true;
      } catch {
        nextRemaining.push(item);
      }
    }
    if (!progress) {
      // Trigger the exact diagnostic on the first unresolved symbol
      const first = nextRemaining[0];
      evalExpression(first.expr, symbols, first.lineNo, first.raw);
    }
    remaining = nextRemaining;
  }

  // ==================== PASS 2: Code Generation & Source Map ====================
  const words = new Uint16Array(AGC_FIXED_WORDS);
  const byAddress: Record<number, AgcSourceLocation> = {};
  const routines: string[] = [];
  const routineSet = new Set<string>();

  const loc2 = createLocationState();
  let currentRoutine = "MAIN";
  let pendingLabel: string | null = null;

  const ensureRoutineRegistered = (name: string): void => {
    if (!routineSet.has(name)) {
      routineSet.add(name);
      routines.push(name);
    }
  };

  const emitWord = (
    word: AgcWord,
    mnemonic: string,
    operandText: string,
    comment: string,
    lineLabel: string | null,
    lineNo: number,
    raw: string
  ): void => {
    ensureRoutineRegistered(currentRoutine);
    const pos = advanceFixedWords(loc2, 1, lineNo, raw);
    words[pos.flat] = word & AGC_MASK_15;
    const effectiveLabel = lineLabel ?? pendingLabel;
    pendingLabel = null;
    byAddress[pos.flat] = {
      address: pos.flat,
      bank: pos.bank,
      offset: pos.offset,
      cpuAddress: pos.cpuAddress,
      label: effectiveLabel,
      routine: currentRoutine,
      mnemonic,
      operand: operandText,
      comment,
    };
  };

  for (const pl of parsedLines) {
    const { lineNo, raw, label, op, operand, comment } = pl;

    if (op === "EQUALS" || op === "=" || op === "NAME" || op === "VERSION" || op === "ENTRY") {
      continue;
    }
    if (op === "ROUTINE") {
      if (operand.length === 0) {
        throw new AgcAssemblerError(lineNo, "ROUTINE directive requires a name", raw);
      }
      currentRoutine = operand.split(/\s+/)[0];
      ensureRoutineRegistered(currentRoutine);
      continue;
    }
    if (op === "SETLOC") {
      pendingLabel = null;
      const target = evalExpression(operand, symbols, lineNo, raw);
      applySetloc(loc2, target, lineNo, raw);
      continue;
    }
    if (op === "BANK") {
      pendingLabel = null;
      const bankNum = evalExpression(operand, symbols, lineNo, raw);
      applyBank(loc2, bankNum, lineNo, raw);
      continue;
    }
    if (op === "EBANK=") {
      loc2.ebank = evalExpression(operand, symbols, lineNo, raw);
      continue;
    }
    if (op === "ERASE") {
      const count = operand.length > 0 ? evalExpression(operand, symbols, lineNo, raw) : 1;
      loc2.erasableAddr += count;
      continue;
    }

    if (!op) {
      if (label && loc2.space === "fixed") {
        pendingLabel = label;
      }
      continue;
    }

    if (op === "OCT") {
      const val = evalExpression(operand, symbols, lineNo, raw);
      if (val < 0 || val > AGC_MASK_15) {
        throw new AgcAssemblerError(
          lineNo,
          `OCT value 0o${val.toString(8)} out of 15-bit range (0o00000..0o77777)`,
          raw
        );
      }
      emitWord(val, "OCT", operand, comment, label, lineNo, raw);
      loc2.pendingExtend = false;
      loc2.afterExtendedIndex = false;
      continue;
    }

    if (op === "DEC") {
      const { value, isFraction, isNegZero } = parseDecimalLiteral(operand, lineNo, raw);
      let word: AgcWord;
      if (isNegZero) {
        word = AGC_NEG_ZERO_15;
      } else if (isFraction) {
        word = toAgc15Frac(value);
      } else {
        if (!Number.isInteger(value) || value < AGC_MIN_INT_15 || value > AGC_MAX_INT_15) {
          throw new AgcAssemblerError(
            lineNo,
            `DEC value ${value} out of 15-bit signed range (${AGC_MIN_INT_15}..${AGC_MAX_INT_15})`,
            raw
          );
        }
        word = toAgc15(value);
      }
      emitWord(word, "DEC", operand, comment, label, lineNo, raw);
      loc2.pendingExtend = false;
      loc2.afterExtendedIndex = false;
      continue;
    }

    if (op === "2DEC") {
      const { value, isFraction, isNegZero } = parseDecimalLiteral(operand, lineNo, raw);
      let hi: AgcWord;
      let lo: AgcWord;
      if (isNegZero) {
        hi = AGC_NEG_ZERO_15;
        lo = AGC_NEG_ZERO_15;
      } else if (isFraction) {
        [hi, lo] = toAgcDPFrac(value);
      } else {
        if (!Number.isInteger(value) || value < AGC_MIN_DP_INT || value > AGC_MAX_DP_INT) {
          throw new AgcAssemblerError(
            lineNo,
            `2DEC value ${value} out of 28-bit signed range (${AGC_MIN_DP_INT}..${AGC_MAX_DP_INT})`,
            raw
          );
        }
        [hi, lo] = toAgcDP(value);
      }
      emitWord(hi, "2DEC", operand, comment, label, lineNo, raw);
      emitWord(lo, "2DEC", `${operand} (LO)`, comment, null, lineNo, raw);
      loc2.pendingExtend = false;
      loc2.afterExtendedIndex = false;
      continue;
    }

    if (op === "GENADR") {
      const val = evalExpression(operand, symbols, lineNo, raw);
      if (val < 0 || val > 0o7777) {
        throw new AgcAssemblerError(lineNo, `GENADR out of 12-bit range`, raw);
      }
      emitWord(val, "GENADR", operand, comment, label, lineNo, raw);
      loc2.pendingExtend = false;
      loc2.afterExtendedIndex = false;
      continue;
    }

    if (op === "BBCON") {
      const sym = symbols.get(operand) ?? symbols.get(operand.toUpperCase());
      const rawBank =
        sym && sym.kind === "fixed" && sym.bank !== undefined
          ? sym.bank
          : evalExpression(operand, symbols, lineNo, raw);
      const fbBank = encodeFbBankBits(rawBank, lineNo, raw);
      const bbWord = ((fbBank << 10) | (loc2.ebank & 0o7)) & AGC_MASK_15;
      emitWord(bbWord, "BBCON", operand, comment, label, lineNo, raw);
      loc2.pendingExtend = false;
      loc2.afterExtendedIndex = false;
      continue;
    }

    if (op === "2CADR") {
      const sym = symbols.get(operand) ?? symbols.get(operand.toUpperCase());
      if (!sym || sym.kind !== "fixed" || sym.bank === undefined) {
        throw new AgcAssemblerError(
          lineNo,
          `2CADR requires a fixed-memory label, got "${operand}"`,
          raw
        );
      }
      const fbBank = encodeFbBankBits(sym.bank, lineNo, raw);
      const bbWord = ((fbBank << 10) | (loc2.ebank & 0o7)) & AGC_MASK_15;
      emitWord(sym.value & 0o7777, "2CADR", operand, comment, label, lineNo, raw);
      emitWord(bbWord, "2CADR", `${operand} (BB)`, comment, null, lineNo, raw);
      loc2.pendingExtend = false;
      loc2.afterExtendedIndex = false;
      continue;
    }

    const extActive2 = loc2.pendingExtend || loc2.afterExtendedIndex;

    if (op === "EXTEND") {
      if (extActive2) {
        throw new AgcAssemblerError(lineNo, "Duplicate EXTEND (EXTEND is already active)", raw);
      }
      emitWord(0o00006, "EXTEND", "", comment, label, lineNo, raw);
      loc2.pendingExtend = true;
      loc2.afterExtendedIndex = false;
      continue;
    }

    if (op === "INDEX") {
      const val = evalExpression(operand, symbols, lineNo, raw);
      if (extActive2) {
        if (val < 0 || val > 0o7777) {
          throw new AgcAssemblerError(
            lineNo,
            `Extended INDEX operand 0o${val.toString(8)} out of 12-bit range`,
            raw
          );
        }
        emitWord(0o50000 | val, "INDEX", operand, comment, label, lineNo, raw);
        loc2.pendingExtend = false;
        loc2.afterExtendedIndex = true;
      } else {
        if (val < 0 || val > 0o1777) {
          throw new AgcAssemblerError(
            lineNo,
            `Basic INDEX requires 10-bit erasable address (0o0000..0o1777); precede with EXTEND for fixed-memory INDEX`,
            raw
          );
        }
        emitWord(0o50000 | val, "INDEX", operand, comment, label, lineNo, raw);
        loc2.pendingExtend = false;
        loc2.afterExtendedIndex = false;
      }
      continue;
    }

    if (op in NO_OPERAND_PSEUDOS) {
      const pseudo = NO_OPERAND_PSEUDOS[op];
      if (pseudo.extended) {
        if (!extActive2) {
          emitWord(0o00006, "EXTEND", "", comment, label, lineNo, raw);
          emitWord(pseudo.word, op, "", comment, null, lineNo, raw);
        } else {
          emitWord(pseudo.word, op, "", comment, label, lineNo, raw);
        }
      } else {
        if (extActive2) {
          throw new AgcAssemblerError(
            lineNo,
            `EXTEND cannot precede basic instruction "${op}"`,
            raw
          );
        }
        emitWord(pseudo.word, op, "", comment, label, lineNo, raw);
      }
      loc2.pendingExtend = false;
      loc2.afterExtendedIndex = false;
      continue;
    }

    if (op in BASIC_INSTRUCTIONS) {
      if (extActive2) {
        throw new AgcAssemblerError(lineNo, `EXTEND cannot precede basic instruction "${op}"`, raw);
      }
      const spec = BASIC_INSTRUCTIONS[op];
      const val = evalExpression(operand, symbols, lineNo, raw);
      const word = encodeOperandWord(spec, val, op, lineNo, raw);
      emitWord(word, op, operand, comment, label, lineNo, raw);
      loc2.pendingExtend = false;
      loc2.afterExtendedIndex = false;
      continue;
    }

    if (op in EXTRACODE_INSTRUCTIONS) {
      const spec = EXTRACODE_INSTRUCTIONS[op];
      const val = evalExpression(operand, symbols, lineNo, raw);
      const word = encodeOperandWord(spec, val, op, lineNo, raw);
      if (!extActive2) {
        emitWord(0o00006, "EXTEND", "", comment, label, lineNo, raw);
        emitWord(word, op, operand, comment, null, lineNo, raw);
      } else {
        emitWord(word, op, operand, comment, label, lineNo, raw);
      }
      loc2.pendingExtend = false;
      loc2.afterExtendedIndex = false;
      continue;
    }
  }

  let entryAddress = 0o4000;
  if (entryExpr) {
    entryAddress =
      evalExpression(entryExpr.expr, symbols, entryExpr.lineNo, entryExpr.raw) & 0o7777;
  }

  return {
    name: romName,
    version: romVersion,
    words,
    entryAddress,
    sourceMap: {
      byAddress,
      byLabel,
      routines,
    },
  };
}
