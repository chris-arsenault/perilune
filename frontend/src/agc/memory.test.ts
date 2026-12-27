import { describe, expect, it } from "vitest";
import { AGC_BANK_WORDS, AGC_FIXED_WORDS } from "../contracts";
import { AgcAddr, AgcMemory, resolveFixedBank } from "./memory";

describe("Block II AGC banked memory & hardware counters", () => {
  it("synchronizes EB, FB, and BB registers on every write", () => {
    const mem = new AgcMemory();

    // Write EB = bank 5 (bits 11..9 => 5 << 8 = 0o2400)
    mem.write15(AgcAddr.EB, 5 << 8);
    expect(mem.read15(AgcAddr.EB)).toBe(0o2400);
    expect(mem.read15(AgcAddr.BB)).toBe(0o0005);

    // Write FB = bank 0o23 (bits 15..11 => 0o23 << 10 = 0o46000)
    mem.write15(AgcAddr.FB, 0o23 << 10);
    expect(mem.read15(AgcAddr.FB)).toBe(0o46000);
    expect(mem.read15(AgcAddr.BB)).toBe(0o46005);

    // Write BB directly -> updates both FB and EB
    mem.write15(AgcAddr.BB, (0o31 << 10) | 0o0003);
    expect(mem.read15(AgcAddr.FB)).toBe(0o31 << 10);
    expect(mem.read15(AgcAddr.EB)).toBe(0o03 << 8);
    expect(mem.read15(AgcAddr.BB)).toBe((0o31 << 10) | 0o0003);
  });

  it("maps unswitched (E0-E2) and switched (E0-E7) erasable memory correctly", () => {
    const mem = new AgcMemory();

    // Unswitched E1 (`0o0400`..`0o0777`)
    mem.write15(0o0500, 0o12345);
    expect(mem.erasable[0o0500]).toBe(0o12345);

    // Switch EB to E5, write `0o1410` -> flat `5 * 256 + 0o10 = 0o2410`
    mem.write15(AgcAddr.EB, 5 << 8);
    mem.write15(0o1410, 0o54321);
    expect(mem.erasable[(5 << 8) | 0o10]).toBe(0o54321);

    // Switch EB to E6 -> `0o1410` reads 0 (distinct bank), back to E5 reads 0o54321
    mem.write15(AgcAddr.EB, 6 << 8);
    expect(mem.read15(0o1410)).toBe(0);
    mem.write15(AgcAddr.EB, 5 << 8);
    expect(mem.read15(0o1410)).toBe(0o54321);

    // ZERO register is hardwired to +0
    mem.write15(AgcAddr.ZERO, 0o77777);
    expect(mem.read15(AgcAddr.ZERO)).toBe(0);
  });

  it("maps fixed-fixed (banks 02-03), switched fixed (00..37), and superbank (40..43)", () => {
    const mem = new AgcMemory();
    const rom = new Uint16Array(AGC_FIXED_WORDS);

    // Bank 02 offset 0o010 -> CPU `0o4010`
    rom[0o02 * AGC_BANK_WORDS + 0o010] = 0o11111;
    // Bank 03 offset 0o020 -> CPU `0o6020`
    rom[0o03 * AGC_BANK_WORDS + 0o020] = 0o22222;
    // Bank 0o30 offset 0o005 -> switched CPU `0o2005` under superbank 0/3
    rom[0o30 * AGC_BANK_WORDS + 0o005] = 0o33333;
    // Bank 0o40 offset 0o005 -> switched CPU `0o2005` under FB=0o30 + superbank 4 (`0o100`)
    rom[0o40 * AGC_BANK_WORDS + 0o005] = 0o44444;
    // Bank 0o43 offset 0o007 -> switched CPU `0o2007` under FB=0o33 + superbank 4 (`0o100`)
    rom[0o43 * AGC_BANK_WORDS + 0o007] = 0o55555;

    mem.loadFixedRom(rom);

    expect(mem.read15(0o4010)).toBe(0o11111);
    expect(mem.read15(0o6020)).toBe(0o22222);

    // Normal bank 0o30
    mem.setFB(0o30 << 10);
    mem.setSuperbank(0o060); // superbank 3 -> 0o30..0o37
    expect(resolveFixedBank(mem.fb, mem.superbank)).toBe(0o30);
    expect(mem.read15(0o2005)).toBe(0o33333);

    // Superbank 4 (`0o100`) -> banks 0o40..0o43
    mem.setSuperbank(0o100);
    expect(resolveFixedBank(mem.fb, mem.superbank)).toBe(0o40);
    expect(mem.read15(0o2005)).toBe(0o44444);

    mem.setFB(0o33 << 10);
    expect(resolveFixedBank(mem.fb, mem.superbank)).toBe(0o43);
    expect(mem.read15(0o2007)).toBe(0o55555);

    // Writes to fixed ROM are ignored
    mem.write15(0o4010, 0o77777);
    expect(mem.read15(0o4010)).toBe(0o11111);
  });

  it("applies automatic hardware editing shifts on write to CYR, SR, CYL, EDOP", () => {
    const mem = new AgcMemory();
    mem.write15(AgcAddr.CYR, 0o00001);
    expect(mem.read15(AgcAddr.CYR)).toBe(0o40000);

    mem.write15(AgcAddr.SR, 0o40010);
    expect(mem.read15(AgcAddr.SR)).toBe(0o60004);

    mem.write15(AgcAddr.CYL, 0o40001);
    expect(mem.read15(AgcAddr.CYL)).toBe(0o00003);

    mem.write15(AgcAddr.EDOP, 0o25200);
    expect(mem.read15(AgcAddr.EDOP)).toBe(0o00125);
  });

  it("implements PINC, MINC, and DINC hardware counter stepping with overflow flags", () => {
    const mem = new AgcMemory();

    // TIME3 positive overflow 0o37777 -> 0o40000 and -1 -> +0 zero crossing
    mem.write15(AgcAddr.TIME3, 0o37776);
    expect(mem.pinc(AgcAddr.TIME3)).toMatchObject({ value: 0o37777, positiveOverflow: false });
    expect(mem.pinc(AgcAddr.TIME3)).toMatchObject({ value: 0o40000, positiveOverflow: true });
    mem.write15(AgcAddr.TIME3, 0o77776); // -1 -> +0 (skipping -0)
    expect(mem.pinc(AgcAddr.TIME3)).toMatchObject({
      value: 0o00000,
      positiveOverflow: false,
      zeroCrossing: true,
    });

    // TIME1 positive overflow 0o37777 -> 0o00000
    mem.write15(AgcAddr.TIME1, 0o37777);
    expect(mem.pinc(AgcAddr.TIME1)).toMatchObject({ value: 0o00000, positiveOverflow: true });

    // PIPAX MINC negative overflow 0o40000 -> 0o77777
    mem.write15(AgcAddr.PIPAX, 0o40000);
    expect(mem.minc(AgcAddr.PIPAX)).toMatchObject({ value: 0o77777, negativeOverflow: true });

    // TIME6 DINC zero crossing (positive and negative)
    mem.write15(AgcAddr.TIME6, 0o00002);
    expect(mem.dinc(AgcAddr.TIME6)).toMatchObject({ value: 0o00001, zeroCrossing: false });
    expect(mem.dinc(AgcAddr.TIME6)).toMatchObject({ value: 0o00000, zeroCrossing: true });

    mem.write15(AgcAddr.TIME6, 0o77776); // -1
    expect(mem.dinc(AgcAddr.TIME6)).toMatchObject({ value: 0o77777, zeroCrossing: true });

    // CDUX 2's-complement wraparound
    mem.write15(AgcAddr.CDUX, 0o77777);
    expect(mem.pinc(AgcAddr.CDUX)).toMatchObject({ value: 0o00000, zeroCrossing: true });
    expect(mem.minc(AgcAddr.CDUX)).toMatchObject({ value: 0o77777, zeroCrossing: false });
  });
});
