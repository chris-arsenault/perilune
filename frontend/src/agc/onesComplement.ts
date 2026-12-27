/**
 * Authentic Block II Apollo Guidance Computer (AGC) 15-bit & 16-bit ones'-complement arithmetic.
 *
 * Block II word conventions (bit numbering 1..16, LSB = bit 1):
 * - Memory words: 15-bit ones'-complement (`0o00000`..`0o77777`).
 *   - Bit 15 (`0o40000`) is the sign bit.
 *   - `+0 = 0o00000`, `-0 = 0o77777`.
 *   - Signed integer range: `-16383` (`0o40000`) .. `+16383` (`0o37777`).
 *   - Fractional interpretation: `value / 2^14` in `(-1, +1)`.
 * - Internal accumulator `A` and return register `Q`: 16-bit ones'-complement (`0o000000`..`0o177777`).
 *   - Bit 16 (`0o100000`) is the true sign bit.
 *   - Bit 15 (`0o040000`) is the overflow sign bit.
 *   - Overflow exists iff `bit16 !== bit15`:
 *     - Positive overflow: `bit16 = 0, bit15 = 1` (`0o040000`..`0o077777`, `+16384`..`+32767`).
 *     - Negative overflow: `bit16 = 1, bit15 = 0` (`0o100000`..`0o137777`, `-32767`..`-16384`).
 * - Double-precision (DP) values `(hi, lo)` use two 15-bit words:
 *   `value = fromAgc15(hi) * 2^14 + fromAgc15(lo)`, range `±(2^28 - 1) = ±268,435,455`.
 */

import type { AgcWord } from "../contracts";

export const AGC_MASK_15 = 0o77777;
export const AGC_MASK_16 = 0o177777;
export const AGC_SIGN_15 = 0o40000;
export const AGC_SIGN_16 = 0o100000;
export const AGC_MAG_MASK_14 = 0o37777;

export const AGC_POS_ZERO_15: AgcWord = 0o00000;
export const AGC_NEG_ZERO_15: AgcWord = 0o77777;
export const AGC_POS_ZERO_16 = 0o000000;
export const AGC_NEG_ZERO_16 = 0o177777;

export const AGC_POS_ONE_15: AgcWord = 0o00001;
export const AGC_NEG_ONE_15: AgcWord = 0o77776;
export const AGC_POS_ONE_16 = 0o000001;
export const AGC_NEG_ONE_16 = 0o177776;

export const AGC_MAX_INT_15 = 0o37777; // +16383
export const AGC_MIN_INT_15 = -0o37777; // -16383
export const AGC_MAX_INT_16 = 0o77777; // +32767
export const AGC_MIN_INT_16 = -0o77777; // -32767
export const AGC_DP_RADIX = 16384; // 2^14
export const AGC_MAX_DP_INT = 268_435_455; // 2^28 - 1
export const AGC_MIN_DP_INT = -268_435_455; // -(2^28 - 1)

/** Sign-extend a 15-bit AGC word (`0o00000`..`0o77777`) to 16 bits (`0o000000`..`0o177777`). */
export function signExtend15To16(word15: AgcWord): number {
  const w = word15 & AGC_MASK_15;
  return (w & AGC_SIGN_15) !== 0 ? w | AGC_SIGN_16 : w;
}

/**
 * Inspect 16-bit overflow state (`A` / `Q` registers).
 * Returns `+1` on positive overflow, `-1` on negative overflow, or `0` if no overflow.
 */
export function overflowState16(word16: number): -1 | 0 | 1 {
  const w = word16 & AGC_MASK_16;
  const bit16 = (w & AGC_SIGN_16) !== 0;
  const bit15 = (w & AGC_SIGN_15) !== 0;
  if (!bit16 && bit15) return 1;
  if (bit16 && !bit15) return -1;
  return 0;
}

/** True when a 16-bit register has positive or negative overflow (`bit16 !== bit15`). */
export function hasOverflow16(word16: number): boolean {
  return overflowState16(word16) !== 0;
}

/**
 * Overflow-correct a 16-bit register into a 15-bit memory word:
 * replaces bit 15 with bit 16 (the true sign) while keeping magnitude bits 14..1.
 */
export function overflowCorrect16To15(word16: number): AgcWord {
  const w = word16 & AGC_MASK_16;
  return ((w & AGC_SIGN_16) >>> 1) | (w & AGC_MAG_MASK_14);
}

/** Convert an overflow indicator (`-1 | 0 | 1`) into its 16-bit ones'-complement word. */
export function overflowToWord16(ov: -1 | 0 | 1): number {
  if (ov > 0) return AGC_POS_ONE_16;
  if (ov < 0) return AGC_NEG_ONE_16;
  return AGC_POS_ZERO_16;
}

/** 15-bit ones'-complement negation (bitwise inversion of bits 15..1). */
export function neg15(word15: AgcWord): AgcWord {
  return (~word15 & AGC_MASK_15) >>> 0;
}

/** 16-bit ones'-complement negation (bitwise inversion of bits 16..1). */
export function neg16(word16: number): number {
  return (~word16 & AGC_MASK_16) >>> 0;
}

/** 15-bit ones'-complement addition with end-around carry (EAC). */
export function add15(a: AgcWord, b: AgcWord): AgcWord {
  let sum = (a & AGC_MASK_15) + (b & AGC_MASK_15);
  if ((sum & 0o100000) !== 0) {
    sum = (sum + 1) & AGC_MASK_15;
  }
  return sum;
}

/** 16-bit ones'-complement addition with end-around carry (EAC). */
export function add16(a: number, b: number): number {
  let sum = (a & AGC_MASK_16) + (b & AGC_MASK_16);
  if ((sum & 0o200000) !== 0) {
    sum = (sum + 1) & AGC_MASK_16;
  }
  return sum;
}

/** True when a 15-bit AGC word is either `+0` (`0o00000`) or `-0` (`0o77777`). */
export function isZero15(word15: AgcWord): boolean {
  const w = word15 & AGC_MASK_15;
  return w === AGC_POS_ZERO_15 || w === AGC_NEG_ZERO_15;
}

/** True when a 16-bit AGC register is either `+0` (`0o000000`) or `-0` (`0o177777`). */
export function isZero16(word16: number): boolean {
  const w = word16 & AGC_MASK_16;
  return w === AGC_POS_ZERO_16 || w === AGC_NEG_ZERO_16;
}

/**
 * Convert a signed JS integer (`-16383`..`+16383`) into a 15-bit ones'-complement AGC word.
 * Clamps out-of-range values to `±16383`.
 */
export function toAgc15(value: number): AgcWord {
  const rounded = Math.trunc(value);
  if (rounded >= AGC_MAX_INT_15) return AGC_MAX_INT_15;
  if (rounded <= AGC_MIN_INT_15) return AGC_SIGN_15; // -16383 = 0o40000
  if (rounded < 0) {
    return (-rounded ^ AGC_MASK_15) & AGC_MASK_15;
  }
  return rounded & AGC_MAG_MASK_14;
}

/**
 * Convert a 15-bit ones'-complement AGC word into a signed JS integer (`-16383`..`+16383`).
 * Both `+0` (`0o00000`) and `-0` (`0o77777`) decode to `0`.
 */
export function fromAgc15(word15: AgcWord): number {
  const w = word15 & AGC_MASK_15;
  if (w === AGC_POS_ZERO_15 || w === AGC_NEG_ZERO_15) return 0;
  return (w & AGC_SIGN_15) !== 0 ? -(w ^ AGC_MASK_15) : w;
}

/**
 * Convert a signed JS integer (`-32767`..`+32767`) into a 16-bit ones'-complement AGC word.
 */
export function toAgc16(value: number): number {
  const rounded = Math.trunc(value);
  if (rounded >= AGC_MAX_INT_16) return AGC_MAX_INT_16;
  if (rounded <= AGC_MIN_INT_16) return AGC_SIGN_16;
  if (rounded < 0) {
    return (-rounded ^ AGC_MASK_16) & AGC_MASK_16;
  }
  return rounded & AGC_MASK_15;
}

/**
 * Convert a 16-bit ones'-complement AGC word into a signed JS integer (`-32767`..`+32767`).
 * Both `+0` (`0o000000`) and `-0` (`0o177777`) decode to `0`.
 */
export function fromAgc16(word16: number): number {
  const w = word16 & AGC_MASK_16;
  if (w === AGC_POS_ZERO_16 || w === AGC_NEG_ZERO_16) return 0;
  return (w & AGC_SIGN_16) !== 0 ? -(w ^ AGC_MASK_16) : w;
}

/**
 * Convert a signed JS integer (`±268,435,455`) into an AGC double-precision pair `[hi, lo]`.
 */
export function toAgcDP(value: number): [AgcWord, AgcWord] {
  let clamped = Math.trunc(value);
  if (clamped > AGC_MAX_DP_INT) clamped = AGC_MAX_DP_INT;
  if (clamped < AGC_MIN_DP_INT) clamped = AGC_MIN_DP_INT;

  const mag = Math.abs(clamped);
  const hiMag = Math.floor(mag / AGC_DP_RADIX);
  const loMag = mag % AGC_DP_RADIX;

  if (clamped < 0) {
    return [neg15(hiMag), neg15(loMag)];
  }
  return [hiMag & AGC_MAG_MASK_14, loMag & AGC_MAG_MASK_14];
}

/**
 * Convert an AGC double-precision pair `(hi, lo)` into a signed JS integer.
 * Supports both canonical same-sign and intermediate mixed-sign DP pairs.
 */
export function fromAgcDP(hi: AgcWord, lo: AgcWord): number {
  const val = fromAgc15(hi) * AGC_DP_RADIX + fromAgc15(lo);
  return val === 0 ? 0 : val;
}

/** Convert a normalized fixed-point fraction in `(-1, +1)` to a 15-bit AGC word (`× 2^14`). */
export function toAgc15Frac(fraction: number): AgcWord {
  return toAgc15(Math.round(fraction * AGC_DP_RADIX));
}

/** Convert a 15-bit AGC word to a normalized fixed-point fraction (`÷ 2^14`). */
export function fromAgc15Frac(word15: AgcWord): number {
  return fromAgc15(word15) / AGC_DP_RADIX;
}

/** Convert a normalized fixed-point fraction in `(-1, +1)` to an AGC DP pair (`× 2^28`). */
export function toAgcDPFrac(fraction: number): [AgcWord, AgcWord] {
  return toAgcDP(Math.round(fraction * (AGC_DP_RADIX * AGC_DP_RADIX)));
}

/** Convert an AGC DP pair `(hi, lo)` to a normalized fixed-point fraction (`÷ 2^28`). */
export function fromAgcDPFrac(hi: AgcWord, lo: AgcWord): number {
  return fromAgcDP(hi, lo) / (AGC_DP_RADIX * AGC_DP_RADIX);
}

/** Result of double-precision addition (`DAS`). */
export interface DasResult {
  /** Overflow-corrected 15-bit high word to store at `K - 1`. */
  hi15: AgcWord;
  /** Full 16-bit high sum (used directly for `DDOUBL` / `DAS A`). */
  hi16: number;
  /** Overflow-corrected 15-bit low word to store at `K`. */
  lo15: AgcWord;
  /** High-word overflow indicator (`+1`, `-1`, or `0`) loaded into `A` by `DAS`. */
  hiOverflow: -1 | 0 | 1;
}

/**
 * Double-precision ones'-complement addition (`DAS`): `(a16, l15) + (memHi16, memLo15)`.
 * Propagates low-word overflow (`+1` or `-1`) into the high-word sum.
 */
export function dasAdd(a16: number, l15: AgcWord, memHi16: number, memLo15: AgcWord): DasResult {
  const loSum16 = add16(signExtend15To16(l15), signExtend15To16(memLo15));
  const loOv = overflowState16(loSum16);
  const lo15 = overflowCorrect16To15(loSum16);

  let hiSum16 = add16(a16, memHi16);
  if (loOv !== 0) {
    hiSum16 = add16(hiSum16, overflowToWord16(loOv));
  }

  const hiOverflow = overflowState16(hiSum16);
  const hi15 = overflowCorrect16To15(hiSum16);

  return { hi15, hi16: hiSum16, lo15, hiOverflow };
}

/** Result of signed 15-bit × 15-bit ones'-complement multiplication (`MP`). */
export interface MpResult {
  /** High-order 16-bit (sign-extended 15-bit) product word placed in `A`. */
  a16: number;
  /** Low-order 15-bit product word placed in `L`. */
  l15: AgcWord;
}

/**
 * Block II signed 15-bit × 15-bit ones'-complement multiply (`MP`).
 * Produces a 28-bit magnitude + sign double-precision product in `(A, L)`.
 *
 * Authentic Block II zero-product sign rule:
 * - Returns `(-0, -0)` only when `A` is `±0` and `mem[K]` is nonzero of opposite sign;
 *   all other zero products return `(+0, +0)`.
 */
export function mpMul(a16: number, mem15: AgcWord): MpResult {
  const a15 = overflowCorrect16To15(a16);
  const m15 = mem15 & AGC_MASK_15;

  const aNeg = (a15 & AGC_SIGN_15) !== 0;
  const mNeg = (m15 & AGC_SIGN_15) !== 0;
  const prodNeg = aNeg !== mNeg;

  const aMag = aNeg ? a15 ^ AGC_MASK_15 : a15;
  const mMag = mNeg ? m15 ^ AGC_MASK_15 : m15;
  const prodMag = aMag * mMag;

  if (prodMag === 0) {
    if (aMag === 0 && mMag !== 0 && prodNeg) {
      return {
        a16: AGC_NEG_ZERO_16,
        l15: AGC_NEG_ZERO_15,
      };
    }
    return {
      a16: AGC_POS_ZERO_16,
      l15: AGC_POS_ZERO_15,
    };
  }

  const hiMag = Math.floor(prodMag / AGC_DP_RADIX);
  const loMag = prodMag % AGC_DP_RADIX;

  if (prodNeg) {
    return {
      a16: signExtend15To16(neg15(hiMag)),
      l15: neg15(loMag),
    };
  }
  return {
    a16: hiMag & AGC_MAG_MASK_14,
    l15: loMag & AGC_MAG_MASK_14,
  };
}

/** Result of double-precision by single-precision signed ones'-complement divide (`DV`). */
export interface DvResult {
  /** 16-bit (sign-extended 15-bit) quotient placed in `A`. */
  a16: number;
  /** 15-bit remainder placed in `L` (shares sign of dividend). */
  l15: AgcWord;
}

/**
 * Block II signed ones'-complement divide (`DV`): `(A, L) / mem[K]`.
 * Quotient -> `A`, Remainder -> `L` (with dividend sign).
 * Gracefully saturates quotient magnitude to `0o37777` on divide-by-zero or quotient overflow.
 */
export function dvDiv(a16: number, l15: AgcWord, divisor15: AgcWord): DvResult {
  const d15 = divisor15 & AGC_MASK_15;
  const aNeg = (a16 & AGC_SIGN_16) !== 0;
  const dNeg = (d15 & AGC_SIGN_15) !== 0;
  const dMag = dNeg ? d15 ^ AGC_MASK_15 : d15;

  const dividendVal = fromAgc16(a16) * AGC_DP_RADIX + fromAgc15(l15);
  const dividendNeg = dividendVal < 0 || (dividendVal === 0 && aNeg);
  const dividendMag = Math.abs(dividendVal);

  if (dMag === 0) {
    const qNeg = dividendNeg !== dNeg;
    return {
      a16: signExtend15To16(qNeg ? neg15(AGC_MAX_INT_15) : AGC_MAX_INT_15),
      l15: dividendNeg ? AGC_NEG_ZERO_15 : AGC_POS_ZERO_15,
    };
  }

  let qMag = Math.floor(dividendMag / dMag);
  const rMag = dividendMag % dMag;
  if (qMag > AGC_MAX_INT_15) {
    qMag = AGC_MAX_INT_15;
  }

  const qNeg = dividendNeg !== dNeg;
  return {
    a16: signExtend15To16(qNeg ? neg15(qMag) : qMag),
    l15: dividendNeg ? neg15(rMag) : rMag & AGC_MAG_MASK_14,
  };
}

/**
 * Block II modular subtraction (`MSU`): treats `overflowCorrect(A)` and `mem[K]` as
 * 15-bit two's-complement modular numbers (such as CDU gimbal angles), computes
 * `(A - mem[K]) mod 2^15`, and returns the signed difference in 16-bit ones'-complement.
 */
export function msuSub(a16: number, mem15: AgcWord): number {
  const a15 = overflowCorrect16To15(a16);
  const m15 = mem15 & AGC_MASK_15;
  const diff2s = (a15 - m15) & AGC_MASK_15;
  if ((diff2s & AGC_SIGN_15) === 0) {
    return diff2s;
  }
  // Convert 15-bit negative two's-complement (-16384..-1) to 16-bit ones'-complement.
  return (diff2s | AGC_SIGN_16) - 1;
}

/**
 * Hardware editing registers (`0o0020`..`0o0023`): automatically applied on write.
 */
/** `CYR` (`0o0020`): 15-bit circular rotate right by 1 bit. */
export function editCyr(word15: AgcWord): AgcWord {
  const w = word15 & AGC_MASK_15;
  return (((w & 1) << 14) | (w >>> 1)) & AGC_MASK_15;
}

/** `SR` (`0o0021`): 15-bit arithmetic shift right by 1 bit (sign bit 15 preserved). */
export function editSr(word15: AgcWord): AgcWord {
  const w = word15 & AGC_MASK_15;
  return ((w & AGC_SIGN_15) | (w >>> 1)) & AGC_MASK_15;
}

/** `CYL` (`0o0022`): 15-bit circular rotate left by 1 bit. */
export function editCyl(word15: AgcWord): AgcWord {
  const w = word15 & AGC_MASK_15;
  return (((w & AGC_MAG_MASK_14) << 1) | ((w & AGC_SIGN_15) >>> 14)) & AGC_MASK_15;
}

/** `EDOP` (`0o0023`): extract interpretive opcode bits 14..8 into bits 7..1 (zero-filled). */
export function editEdop(word15: AgcWord): AgcWord {
  const w = word15 & AGC_MASK_15;
  return (w & 0o37600) >>> 7;
}
