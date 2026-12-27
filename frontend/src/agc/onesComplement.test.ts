import { describe, expect, it } from "vitest";
import {
  AGC_MAX_DP_INT,
  AGC_MAX_INT_15,
  AGC_MIN_DP_INT,
  AGC_MIN_INT_15,
  AGC_NEG_ONE_15,
  AGC_NEG_ONE_16,
  AGC_NEG_ZERO_15,
  AGC_NEG_ZERO_16,
  AGC_POS_ONE_15,
  AGC_POS_ONE_16,
  AGC_POS_ZERO_15,
  AGC_POS_ZERO_16,
  add15,
  add16,
  dasAdd,
  dvDiv,
  editCyl,
  editCyr,
  editEdop,
  editSr,
  fromAgc15,
  fromAgc15Frac,
  fromAgc16,
  fromAgcDP,
  fromAgcDPFrac,
  hasOverflow16,
  mpMul,
  msuSub,
  neg15,
  neg16,
  overflowCorrect16To15,
  overflowState16,
  signExtend15To16,
  toAgc15,
  toAgc15Frac,
  toAgc16,
  toAgcDP,
  toAgcDPFrac,
} from "./onesComplement";

describe("Block II AGC ones'-complement arithmetic", () => {
  it("handles +0, -0, sign extension, and integer conversions accurately", () => {
    expect(fromAgc15(AGC_POS_ZERO_15)).toBe(0);
    expect(fromAgc15(AGC_NEG_ZERO_15)).toBe(0);
    expect(Object.is(fromAgc15(AGC_NEG_ZERO_15), -0)).toBe(false);

    expect(signExtend15To16(AGC_POS_ZERO_15)).toBe(AGC_POS_ZERO_16);
    expect(signExtend15To16(AGC_NEG_ZERO_15)).toBe(AGC_NEG_ZERO_16);
    expect(signExtend15To16(0o37777)).toBe(0o037777);
    expect(signExtend15To16(0o40000)).toBe(0o140000);

    expect(toAgc15(0)).toBe(0o00000);
    expect(toAgc15(1)).toBe(AGC_POS_ONE_15);
    expect(toAgc15(-1)).toBe(AGC_NEG_ONE_15);
    expect(toAgc15(AGC_MAX_INT_15)).toBe(0o37777);
    expect(toAgc15(AGC_MIN_INT_15)).toBe(0o40000);
    expect(fromAgc15(0o37777)).toBe(16383);
    expect(fromAgc15(0o40000)).toBe(-16383);

    expect(fromAgc16(toAgc16(25000))).toBe(25000);
    expect(fromAgc16(toAgc16(-25000))).toBe(-25000);
    expect(neg15(0o00000)).toBe(0o77777);
    expect(neg15(0o77777)).toBe(0o00000);
    expect(neg16(0o000000)).toBe(0o177777);
  });

  it("performs end-around carry addition and detects positive & negative overflow", () => {
    // +1 + -1 = -0 in ones'-complement
    expect(add16(AGC_POS_ONE_16, AGC_NEG_ONE_16)).toBe(AGC_NEG_ZERO_16);
    // +5 + -3 = +2 (EAC wraps carry out)
    expect(fromAgc16(add16(toAgc16(5), toAgc16(-3)))).toBe(2);
    // -5 + +3 = -2
    expect(fromAgc16(add16(toAgc16(-5), toAgc16(3)))).toBe(-2);
    // 15-bit EAC
    expect(add15(0o30100, 0o77776)).toBe(0o30077); // -1 indexing

    // Positive overflow: +16383 + +2 = +16385 (0o040001)
    const posOv = add16(signExtend15To16(0o37777), signExtend15To16(0o00002));
    expect(posOv).toBe(0o040001);
    expect(overflowState16(posOv)).toBe(1);
    expect(hasOverflow16(posOv)).toBe(true);
    expect(overflowCorrect16To15(posOv)).toBe(0o00001); // +1 (+1 * 16384 + 1 = 16385)

    // Negative overflow: -16383 + -2 = -16385 (0o137776)
    const negOv = add16(signExtend15To16(0o40000), signExtend15To16(0o77775));
    expect(negOv).toBe(0o137776);
    expect(overflowState16(negOv)).toBe(-1);
    expect(overflowCorrect16To15(negOv)).toBe(0o77776); // -1 (-1 * 16384 + -1 = -16385)

    // No overflow
    expect(overflowState16(signExtend15To16(0o37777))).toBe(0);
    expect(overflowState16(signExtend15To16(0o40000))).toBe(0);
  });

  it("converts double-precision integers and normalized fractions round-trip", () => {
    for (const v of [
      0,
      1,
      -1,
      16383,
      16384,
      -16384,
      123_456_789,
      -200_000_000,
      AGC_MAX_DP_INT,
      AGC_MIN_DP_INT,
    ]) {
      const [hi, lo] = toAgcDP(v);
      expect(fromAgcDP(hi, lo)).toBe(v);
    }

    expect(fromAgc15Frac(toAgc15Frac(0.5))).toBeCloseTo(0.5, 4);
    expect(fromAgc15Frac(toAgc15Frac(-0.375))).toBeCloseTo(-0.375, 4);

    const [fHi, fLo] = toAgcDPFrac(-0.78539816);
    expect(fromAgcDPFrac(fHi, fLo)).toBeCloseTo(-0.78539816, 7);
  });

  it("computes DAS double-precision addition with carry and overflow propagation", () => {
    // (1, 10000) + (2, 10000) = (4, 3616) — low word overflows +1 into high word
    const r1 = dasAdd(
      signExtend15To16(toAgc15(1)),
      toAgc15(10000),
      signExtend15To16(toAgc15(2)),
      toAgc15(10000)
    );
    expect(r1.hiOverflow).toBe(0);
    expect(fromAgcDP(r1.hi15, r1.lo15)).toBe(1 * 16384 + 10000 + (2 * 16384 + 10000));

    // Max positive DP doubled: high overflows +1
    const rMax = dasAdd(signExtend15To16(0o37777), 0o37777, signExtend15To16(0o37777), 0o37777);
    expect(rMax.hiOverflow).toBe(1);
    expect(fromAgc15(rMax.hi15)).toBe(16383);
    expect(fromAgc15(rMax.lo15)).toBe(16382);
  });

  it("computes MP signed 15x15->28-bit product and DV 28/15 quotient+remainder", () => {
    // 1000 * 500 = 500,000
    const p1 = mpMul(signExtend15To16(toAgc15(1000)), toAgc15(500));
    expect(fromAgcDP(overflowCorrect16To15(p1.a16), p1.l15)).toBe(500_000);

    // -16383 * +16383 = -268,402,689
    const p2 = mpMul(signExtend15To16(0o40000), 0o37777);
    expect(fromAgcDP(overflowCorrect16To15(p2.a16), p2.l15)).toBe(-268_402_689);

    // Authentic Block II zero-product sign rule:
    // (-0, -0) ONLY when A is ±0 and mem[K] is nonzero of opposite sign; otherwise (+0, +0).
    expect(mpMul(AGC_POS_ZERO_16, toAgc15(-42))).toEqual({
      a16: AGC_NEG_ZERO_16,
      l15: AGC_NEG_ZERO_15,
    });
    expect(mpMul(AGC_NEG_ZERO_16, toAgc15(42))).toEqual({
      a16: AGC_NEG_ZERO_16,
      l15: AGC_NEG_ZERO_15,
    });
    expect(mpMul(AGC_POS_ZERO_16, toAgc15(42))).toEqual({
      a16: AGC_POS_ZERO_16,
      l15: AGC_POS_ZERO_15,
    });
    expect(mpMul(AGC_NEG_ZERO_16, toAgc15(-42))).toEqual({
      a16: AGC_POS_ZERO_16,
      l15: AGC_POS_ZERO_15,
    });
    expect(mpMul(signExtend15To16(toAgc15(42)), AGC_NEG_ZERO_15)).toEqual({
      a16: AGC_POS_ZERO_16,
      l15: AGC_POS_ZERO_15,
    });
    expect(mpMul(signExtend15To16(toAgc15(-42)), AGC_POS_ZERO_15)).toEqual({
      a16: AGC_POS_ZERO_16,
      l15: AGC_POS_ZERO_15,
    });
    expect(mpMul(AGC_POS_ZERO_16, AGC_NEG_ZERO_15)).toEqual({
      a16: AGC_POS_ZERO_16,
      l15: AGC_POS_ZERO_15,
    });

    // DV: (-1 * 16384 + -3) / -4 => quotient +4096, remainder -3
    const d1 = dvDiv(signExtend15To16(toAgc15(-1)), toAgc15(-3), toAgc15(-4));
    expect(fromAgc16(d1.a16)).toBe(4096);
    expect(fromAgc15(d1.l15)).toBe(-3);

    // DV fractional: (0.5) / (0.75) = 0.6666...
    const d2 = dvDiv(signExtend15To16(toAgc15(8192)), 0, toAgc15(12288));
    expect(fromAgc16(d2.a16)).toBe(10922);
    expect(fromAgc15(d2.l15)).toBe(8192);
  });

  it("computes MSU modular 2's-complement difference (CDU wraparound)", () => {
    expect(fromAgc16(msuSub(5, 3))).toBe(2);
    expect(fromAgc16(msuSub(3, 5))).toBe(-2);
    // Across 0° / 360° boundary: (+1) - (-1 mod 2^15 = 0o77777) = +2
    expect(fromAgc16(msuSub(signExtend15To16(0o00001), 0o77777))).toBe(2);
    expect(fromAgc16(msuSub(signExtend15To16(0o77777), 0o00001))).toBe(-2);
  });

  it("applies CYR, SR, CYL, EDOP hardware editing transforms", () => {
    expect(editCyr(0o00001)).toBe(0o40000);
    expect(editCyr(0o40002)).toBe(0o20001);
    expect(editSr(0o40004)).toBe(0o60002); // sign bit preserved
    expect(editSr(0o00004)).toBe(0o00002);
    expect(editCyl(0o40001)).toBe(0o00003);
    expect(editEdop(0o77600)).toBe(0o00177); // extracts bits 14..8 into bits 7..1
    expect(editEdop(0o40000)).toBe(0o00000); // bit 15 excluded
  });
});
