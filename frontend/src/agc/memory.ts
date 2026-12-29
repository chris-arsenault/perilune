/**
 * Block II AGC banked memory subsystem, central register file mapping, and
 * cycle-stealing hardware counter cells.
 *
 * Address Space (12-bit CPU address `0o0000`..`0o7777`):
 * - `0o0000`..`0o1377`: Unswitched Erasable core (banks E0, E1, E2; 768 words).
 *   - `0o0000`..`0o0023`: Central & editing registers (`A`, `L`, `Q`, `EB`, `FB`, `Z`, `BB`, `ZERO`,
 *     `ARUPT`, `LRUPT`, `QRUPT`, `ZRUPT`, `BBRUPT`, `BRUPT`, `CYR`, `SR`, `CYL`, `EDOP`).
 *   - `0o0024`..`0o0060`: Hardware counter cells (`TIME2`, `TIME1`, `TIME3`..`TIME6`,
 *     `CDUX/Y/Z`, `PIPAX/Y/Z`, `RNRAD`, `THRUST`).
 * - `0o1400`..`0o1777`: Switched Erasable core (256 words selected by `EB` bits 11..9, banks E0..E7).
 * - `0o2000`..`0o3777`: Switched Fixed rope (1,024 words selected by `FB` bits 15..11 + `SUPERBNK`
 *   channel `0o07` bits 7..5 for superbanks `0o40`..`0o43`).
 * - `0o4000`..`0o5777`: Fixed-Fixed bank `0o02` (1,024 words).
 * - `0o6000`..`0o7777`: Fixed-Fixed bank `0o03` (1,024 words).
 */

import {
  AGC_BANK_WORDS,
  AGC_ERASABLE_WORDS,
  AGC_FIXED_BANKS,
  AGC_FIXED_WORDS,
  type AgcHardwareCounters,
  type AgcWord,
} from "../contracts";
import {
  AGC_MASK_15,
  AGC_MASK_16,
  AGC_NEG_ZERO_15,
  AGC_POS_ZERO_15,
  AGC_SIGN_15,
  editCyl,
  editCyr,
  editEdop,
  editSr,
  overflowCorrect16To15,
  signExtend15To16,
} from "./onesComplement";

/** Block II AGC central register & hardware counter erasable addresses (octal). */
export const AgcAddr = {
  A: 0o0000,
  L: 0o0001,
  Q: 0o0002,
  EB: 0o0003,
  FB: 0o0004,
  Z: 0o0005,
  BB: 0o0006,
  ZERO: 0o0007,
  ARUPT: 0o0010,
  LRUPT: 0o0011,
  QRUPT: 0o0012,
  SAMPTIME1: 0o0013,
  SAMPTIME2: 0o0014,
  ZRUPT: 0o0015,
  BBRUPT: 0o0016,
  BRUPT: 0o0017,
  CYR: 0o0020,
  SR: 0o0021,
  CYL: 0o0022,
  EDOP: 0o0023,
  TIME2: 0o0024,
  TIME1: 0o0025,
  TIME3: 0o0026,
  TIME4: 0o0027,
  TIME5: 0o0030,
  TIME6: 0o0031,
  CDUX: 0o0032,
  CDUY: 0o0033,
  CDUZ: 0o0034,
  OPTY: 0o0035,
  OPTX: 0o0036,
  PIPAX: 0o0037,
  PIPAY: 0o0040,
  PIPAZ: 0o0041,
  Q_RHC: 0o0042,
  P_RHC: 0o0043,
  R_RHC: 0o0044,
  INLINK: 0o0045,
  RNRAD: 0o0046,
  /** Landing Radar Doppler velocity counter cell (adjacent to RNRAD). */
  RADARVEL: 0o0047,
  GYROCMD: 0o0050,
  CDUXCMD: 0o0051,
  CDUYCMD: 0o0052,
  CDUZCMD: 0o0053,
  OPTYCMD: 0o0054,
  THRUST: 0o0055,
  LEMONM: 0o0056,
  OUTLINK: 0o0057,
  ALTM: 0o0060,
} as const;

/** Result of a hardware counter cycle-stealing increment/decrement (`PINC`/`MINC`/`DINC`). */
export interface CounterStepResult {
  /** New 15-bit counter word stored in erasable core. */
  value: AgcWord;
  /** True on positive overflow (e.g. `0o37777 -> 0o40000` for TIME3/4/5 or `0o37777 -> 0o00000` for TIME1). */
  positiveOverflow: boolean;
  /** True on negative overflow (`0o40000 -> 0o77777` for 1's-comp or `0o40000 -> 0o37777` for CDU). */
  negativeOverflow: boolean;
  /** True on zero crossing (notably `0o00001 -> 0o00000` or `0o77776 -> 0o77777` for `TIME6` `DINC`). */
  zeroCrossing: boolean;
}

/**
 * Resolve a fixed-bank + superbank combination into a physical 0..35 bank index.
 *
 * In Block II hardware, Channel `0o07` (`SUPERBNK`) bits 7..5 select superbanks when `FB`
 * selects banks `0o30`..`0o37` (bits 15 & 14 both set):
 * - `superbank = 0o000` or `0o060` (bit 7 = 0): banks `0o30`..`0o37` (24..31).
 * - `superbank = 0o100` (bit 7 = 1, superbank 4): banks `0o40`..`0o43` (32..35) for `FB = 0o30..0o33`.
 */
export function resolveFixedBank(fbReg: AgcWord, superbankReg: AgcWord): number {
  const fbBank = (fbReg >>> 10) & 0o37;
  if (fbBank >= 0o30 && (superbankReg & 0o100) !== 0) {
    const superBits = (superbankReg >>> 4) & 0o7;
    const bankOffset = (superBits - 3) * 0o10;
    return fbBank + bankOffset;
  }
  return fbBank;
}

/**
 * Convert a physical fixed-memory bank (`0o00`..`0o43`) and in-bank offset (`0o0000`..`0o1777`)
 * into its 12-bit CPU address:
 * - Bank `0o02` -> `0o4000`..`0o5777` (fixed-fixed)
 * - Bank `0o03` -> `0o6000`..`0o7777` (fixed-fixed)
 * - All other banks -> `0o2000`..`0o3777` (switched fixed)
 */
export function bankOffsetToCpuAddress(bank: number, offset: number): number {
  const off = offset & 0o1777;
  if (bank === 0o02) return 0o4000 | off;
  if (bank === 0o03) return 0o6000 | off;
  return 0o2000 | off;
}

/** Coupling data units count angles, which wrap around. */
const isCduCounter = (addr: number): boolean =>
  (addr >= AgcAddr.CDUX && addr <= AgcAddr.CDUZ) || addr === AgcAddr.OPTX || addr === AgcAddr.OPTY;

/**
 * Block II AGC banked memory & register store.
 * Keeps `EB`, `FB`, and `BB` hardware-synchronized at all times and enforces
 * automatic editing transforms on `CYR`, `SR`, `CYL`, and `EDOP`.
 */
export class AgcMemory {
  /** 2,048-word flat erasable core RAM (`0o0000`..`0o3777`). */
  public readonly erasable = new Uint16Array(AGC_ERASABLE_WORDS);
  /** 36,864-word flat fixed rope ROM (`36 × 1024` words). */
  public readonly fixed = new Uint16Array(AGC_FIXED_WORDS);

  /** Full 16-bit accumulator `A` (bit 16 = sign, bit 15 = overflow sign). */
  public a = 0;
  /** 15-bit lower accumulator `L`. */
  public l: AgcWord = 0;
  /** Full 16-bit return address register `Q`. */
  public q = 0;
  /** Erasable bank register (`EB`, 3-bit bank in bits 11..9, mask `0o03400`). */
  public eb: AgcWord = 0;
  /** Fixed bank register (`FB`, 5-bit bank in bits 15..11, mask `0o76000`). */
  public fb: AgcWord = 0;
  /** 12-bit program counter `Z` (`0o0000`..`0o7777`). */
  public z = 0o4000;
  /** Both-banks register (`BB`: `FB` in bits 15..11, `EB` in bits 3..1). */
  public bb: AgcWord = 0;
  /** Latched superbank select bits from Channel `0o07` (bits 7..5, mask `0o160`). */
  public superbank: AgcWord = 0;

  /** Reset all erasable memory and central registers to GOJAM defaults (preserving loaded ROM). */
  public reset(entryAddress = 0o4000): void {
    this.erasable.fill(0);
    this.a = 0;
    this.l = 0;
    this.q = 0;
    this.eb = 0;
    this.fb = 0;
    this.bb = 0;
    this.superbank = 0;
    this.z = entryAddress & 0o7777;
    this.syncRegisterMirrors();
  }

  /** Load a 36,864-word fixed-memory rope image into ROM. */
  public loadFixedRom(words: Uint16Array): void {
    this.fixed.fill(0);
    const len = Math.min(words.length, AGC_FIXED_WORDS);
    for (let i = 0; i < len; i++) {
      this.fixed[i] = words[i] & AGC_MASK_15;
    }
  }

  /** Set `EB` (bits 11..9) and synchronize `BB` (bits 3..1). */
  public setEB(value: AgcWord): void {
    const ebBank = (value >>> 8) & 0o7;
    this.eb = ebBank << 8;
    this.bb = (this.bb & 0o76000) | ebBank;
    this.erasable[AgcAddr.EB] = this.eb;
    this.erasable[AgcAddr.BB] = this.bb;
  }

  /** Set `FB` (bits 15..11) and synchronize `BB` (bits 15..11). */
  public setFB(value: AgcWord): void {
    const fbBank = (value >>> 10) & 0o37;
    this.fb = fbBank << 10;
    this.bb = (fbBank << 10) | (this.bb & 0o7);
    this.erasable[AgcAddr.FB] = this.fb;
    this.erasable[AgcAddr.BB] = this.bb;
  }

  /** Set `BB` (FB in bits 15..11, EB in bits 3..1) and synchronize both `FB` and `EB`. */
  public setBB(value: AgcWord): void {
    const fbBank = (value >>> 10) & 0o37;
    const ebBank = value & 0o7;
    this.fb = fbBank << 10;
    this.eb = ebBank << 8;
    this.bb = (fbBank << 10) | ebBank;
    this.erasable[AgcAddr.EB] = this.eb;
    this.erasable[AgcAddr.FB] = this.fb;
    this.erasable[AgcAddr.BB] = this.bb;
  }

  /** Latch superbank select bits (bits 7..5, mask `0o160`) from Channel `0o07`. */
  public setSuperbank(value: AgcWord): void {
    this.superbank = value & 0o160;
  }

  /** Resolve a 10-bit erasable CPU address (`0o0000`..`0o1777`) to flat erasable index (`0..2047`). */
  public resolveErasableAddress(cpuAddr: number): number {
    const addr = cpuAddr & 0o1777;
    if (addr < 0o1400) {
      return addr;
    }
    const ebBank = (this.eb >>> 8) & 0o7;
    return (ebBank << 8) | (addr & 0o377);
  }

  /**
   * Resolve a 12-bit fixed CPU address (`0o2000`..`0o7777`) to flat fixed ROM index (`0..36863`),
   * or `-1` if the selected superbank bank exceeds the 36-bank rope.
   */
  public resolveFixedAddress(cpuAddr: number): number {
    const addr = cpuAddr & 0o7777;
    if (addr >= 0o4000) {
      // Bank 02 (`0o4000..0o5777`) and Bank 03 (`0o6000..0o7777`) map 1:1 to flat address.
      return addr;
    }
    const bank = resolveFixedBank(this.fb, this.superbank);
    if (bank < 0 || bank >= AGC_FIXED_BANKS) {
      return -1;
    }
    return bank * AGC_BANK_WORDS + (addr & 0o1777);
  }

  /**
   * Resolve any 12-bit CPU address to a flat address in its space (erasable if `< 0o2000`,
   * fixed rope if `>= 0o2000`).
   */
  public resolveCpuAddress(cpuAddr: number): { space: "erasable" | "fixed"; flat: number } {
    const addr = cpuAddr & 0o7777;
    if (addr < 0o2000) {
      return { space: "erasable", flat: this.resolveErasableAddress(addr) };
    }
    return { space: "fixed", flat: this.resolveFixedAddress(addr) };
  }

  /** Read a 15-bit word from any 12-bit CPU address (`0o0000`..`0o7777`). */
  public read15(cpuAddr: number): AgcWord {
    const addr = cpuAddr & 0o7777;
    if (addr >= 0o2000) {
      const flat = this.resolveFixedAddress(addr);
      return flat >= 0 ? this.fixed[flat] & AGC_MASK_15 : 0;
    }
    const flat = this.resolveErasableAddress(addr);
    switch (flat) {
      case AgcAddr.A:
        return overflowCorrect16To15(this.a);
      case AgcAddr.L:
        return this.l & AGC_MASK_15;
      case AgcAddr.Q:
        return overflowCorrect16To15(this.q);
      case AgcAddr.EB:
        return this.eb;
      case AgcAddr.FB:
        return this.fb;
      case AgcAddr.Z:
        return this.z & 0o7777;
      case AgcAddr.BB:
        return this.bb;
      case AgcAddr.ZERO:
        return AGC_POS_ZERO_15;
      default:
        return this.erasable[flat] & AGC_MASK_15;
    }
  }

  /**
   * Read a 16-bit value from any 12-bit CPU address (`0o0000`..`0o7777`).
   * Preserves full 16-bit overflow bits for `A` (`0o0000`) and `Q` (`0o0002`),
   * and sign-extends all 15-bit memory cells and registers.
   */
  public read16(cpuAddr: number): number {
    const addr = cpuAddr & 0o7777;
    if (addr < 0o2000) {
      const flat = this.resolveErasableAddress(addr);
      if (flat === AgcAddr.A) return this.a & AGC_MASK_16;
      if (flat === AgcAddr.Q) return this.q & AGC_MASK_16;
    }
    return signExtend15To16(this.read15(addr));
  }

  /** Write a 15-bit word to a 12-bit CPU address (writes to fixed ROM are ignored). */
  public write15(cpuAddr: number, word15: AgcWord): void {
    const addr = cpuAddr & 0o7777;
    if (addr >= 0o2000) {
      return; // Fixed rope memory is read-only.
    }
    const w = word15 & AGC_MASK_15;
    const flat = this.resolveErasableAddress(addr);
    switch (flat) {
      case AgcAddr.A:
        this.a = signExtend15To16(w);
        this.erasable[AgcAddr.A] = w;
        break;
      case AgcAddr.L:
        this.l = w;
        this.erasable[AgcAddr.L] = w;
        break;
      case AgcAddr.Q:
        this.q = signExtend15To16(w);
        this.erasable[AgcAddr.Q] = w;
        break;
      case AgcAddr.EB:
        this.setEB(w);
        break;
      case AgcAddr.FB:
        this.setFB(w);
        break;
      case AgcAddr.Z:
        this.z = w & 0o7777;
        this.erasable[AgcAddr.Z] = this.z;
        break;
      case AgcAddr.BB:
        this.setBB(w);
        break;
      case AgcAddr.ZERO:
        // Hardware ZERO register is hardwired to +0.
        this.erasable[AgcAddr.ZERO] = 0;
        break;
      case AgcAddr.CYR:
        this.erasable[AgcAddr.CYR] = editCyr(w);
        break;
      case AgcAddr.SR:
        this.erasable[AgcAddr.SR] = editSr(w);
        break;
      case AgcAddr.CYL:
        this.erasable[AgcAddr.CYL] = editCyl(w);
        break;
      case AgcAddr.EDOP:
        this.erasable[AgcAddr.EDOP] = editEdop(w);
        break;
      default:
        this.erasable[flat] = w;
        break;
    }
  }

  /**
   * Write a 16-bit value to a 12-bit CPU address:
   * preserves full 16 bits for `A` (`0o0000`) and `Q` (`0o0002`),
   * and overflow-corrects to 15 bits for all other erasable locations.
   */
  public write16(cpuAddr: number, word16: number): void {
    const addr = cpuAddr & 0o7777;
    if (addr >= 0o2000) {
      return;
    }
    const flat = this.resolveErasableAddress(addr);
    if (flat === AgcAddr.A) {
      this.a = word16 & AGC_MASK_16;
      this.erasable[AgcAddr.A] = overflowCorrect16To15(this.a);
      return;
    }
    if (flat === AgcAddr.Q) {
      this.q = word16 & AGC_MASK_16;
      this.erasable[AgcAddr.Q] = overflowCorrect16To15(this.q);
      return;
    }
    this.write15(addr, overflowCorrect16To15(word16));
  }

  /** Keep erasable mirror cells `0o0000`..`0o0007` synchronized with live registers. */
  public syncRegisterMirrors(): void {
    this.erasable[AgcAddr.A] = overflowCorrect16To15(this.a);
    this.erasable[AgcAddr.L] = this.l & AGC_MASK_15;
    this.erasable[AgcAddr.Q] = overflowCorrect16To15(this.q);
    this.erasable[AgcAddr.EB] = this.eb;
    this.erasable[AgcAddr.FB] = this.fb;
    this.erasable[AgcAddr.Z] = this.z & 0o7777;
    this.erasable[AgcAddr.BB] = this.bb;
    this.erasable[AgcAddr.ZERO] = 0;
  }

  /**
   * Hardware counter Positive Increment (`PINC`).
   * - `TIME3`..`TIME5`: `0o37777 -> 0o40000` sets `positiveOverflow = true` (triggers T3/T4/T5RUPT).
   * - `TIME1`/`TIME2`: `0o37777 -> 0o00000` sets `positiveOverflow = true` (`TIME1` cascades to `TIME2`).
   * - `CDUX/Y/Z`, `OPTX/Y`: 15-bit two's-complement modular wrap (`0o77777 -> 0o00000`).
   * - General 1's-complement counters (`PIPAX/Y/Z`, `RNRAD`, `THRUST`): `0o37777 -> 0o00000` with `positiveOverflow`.
   */
  public pinc(counterAddr: number): CounterStepResult {
    const addr = counterAddr & 0o1777;
    const cur = this.erasable[addr] & AGC_MASK_15;
    let next: AgcWord;
    let positiveOverflow = false;
    let zeroCrossing = false;

    if (addr === AgcAddr.TIME3 || addr === AgcAddr.TIME4 || addr === AgcAddr.TIME5) {
      if (cur === 0o37777) {
        next = 0o40000;
        positiveOverflow = true;
      } else if (cur === 0o77776) {
        next = AGC_POS_ZERO_15;
        zeroCrossing = true;
      } else if (cur === AGC_NEG_ZERO_15) {
        next = 0o00001;
      } else {
        next = (cur + 1) & AGC_MASK_15;
      }
    } else if (isCduCounter(addr)) {
      next = (cur + 1) & AGC_MASK_15;
      positiveOverflow = cur === 0o37777;
      zeroCrossing = next === 0;
    } else {
      // TIME1, TIME2, PIPAX/Y/Z, RNRAD, THRUST, etc. (15-bit ones'-complement)
      if (cur === 0o37777) {
        next = AGC_POS_ZERO_15;
        positiveOverflow = true;
      } else if (cur === 0o77776) {
        next = AGC_POS_ZERO_15;
        zeroCrossing = true;
      } else if (cur === AGC_NEG_ZERO_15) {
        next = 0o00001;
      } else {
        next = (cur + 1) & AGC_MASK_15;
      }
    }

    this.erasable[addr] = next;
    return { value: next, positiveOverflow, negativeOverflow: false, zeroCrossing };
  }

  /**
   * Hardware counter Minus Increment (`MINC`).
   * - `CDUX/Y/Z`, `OPTX/Y`: 15-bit two's-complement modular wrap (`0o00000 -> 0o77777`).
   * - General 1's-complement counters (`PIPAX/Y/Z`, etc.): `0o40000 -> 0o77777` with `negativeOverflow`.
   */
  public minc(counterAddr: number): CounterStepResult {
    const addr = counterAddr & 0o1777;
    const cur = this.erasable[addr] & AGC_MASK_15;
    let next: AgcWord;
    let negativeOverflow = false;
    let zeroCrossing = false;

    if (isCduCounter(addr)) {
      next = (cur - 1) & AGC_MASK_15;
      negativeOverflow = cur === 0o40000;
      zeroCrossing = next === 0;
    } else {
      if (cur === 0o40000) {
        next = AGC_NEG_ZERO_15;
        negativeOverflow = true;
      } else if (cur === 0o00001) {
        next = AGC_NEG_ZERO_15;
        zeroCrossing = true;
      } else if (cur === AGC_POS_ZERO_15) {
        next = 0o77776;
      } else {
        next = (cur - 1) & AGC_MASK_15;
      }
    }

    this.erasable[addr] = next;
    return { value: next, positiveOverflow: false, negativeOverflow, zeroCrossing };
  }

  /**
   * Hardware counter Diminish Increment (`DINC`, used by `TIME6`).
   * Moves the counter magnitude 1 step toward zero; signals `zeroCrossing = true`
   * when stepping `0o00001 -> 0o00000` (`+0`) or `0o77776 -> 0o77777` (`-0`).
   */
  public dinc(counterAddr: number): CounterStepResult {
    const addr = counterAddr & 0o1777;
    const cur = this.erasable[addr] & AGC_MASK_15;
    let next = cur;
    let zeroCrossing = false;

    if (cur !== AGC_POS_ZERO_15 && cur !== AGC_NEG_ZERO_15) {
      if ((cur & AGC_SIGN_15) === 0) {
        next = cur - 1;
        zeroCrossing = next === AGC_POS_ZERO_15;
      } else {
        next = cur + 1;
        zeroCrossing = next === AGC_NEG_ZERO_15;
      }
    }

    this.erasable[addr] = next;
    return { value: next, positiveOverflow: false, negativeOverflow: false, zeroCrossing };
  }

  /** Snapshot the hardware counter cells (`0o0024`..`0o0060`) matching `AgcHardwareCounters`. */
  public getHardwareCounters(): AgcHardwareCounters {
    return {
      time1: this.erasable[AgcAddr.TIME1],
      time2: this.erasable[AgcAddr.TIME2],
      time3: this.erasable[AgcAddr.TIME3],
      time4: this.erasable[AgcAddr.TIME4],
      time5: this.erasable[AgcAddr.TIME5],
      time6: this.erasable[AgcAddr.TIME6],
      pipax: this.erasable[AgcAddr.PIPAX],
      pipay: this.erasable[AgcAddr.PIPAY],
      pipaz: this.erasable[AgcAddr.PIPAZ],
      cdux: this.erasable[AgcAddr.CDUX],
      cduy: this.erasable[AgcAddr.CDUY],
      cduz: this.erasable[AgcAddr.CDUZ],
      radarRng: this.erasable[AgcAddr.RNRAD],
      radarVel: this.erasable[AgcAddr.RADARVEL],
    };
  }

  /** Return a copy of the first `count` erasable core words for telemetry inspection. */
  public sampleErasable(count = 256): AgcWord[] {
    this.syncRegisterMirrors();
    const len = Math.min(count, AGC_ERASABLE_WORDS);
    const out: AgcWord[] = new Array(len);
    for (let i = 0; i < len; i++) {
      out[i] = this.erasable[i];
    }
    return out;
  }
}
