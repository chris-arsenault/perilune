/**
 * Block II Apollo Display & Keyboard (DSKY) Hardware Interface.
 *
 * Implements authentic Block II relay word decoding on Channel `0o10`,
 * caution/status lamp decoding on Channel `0o11` (`DSALMOUT`) and Relay 12,
 * and 19-key keypad encoding onto Channel `0o15` + `KEYRUPT1` (and Channel `0o32`
 * bit 14 active-low for `PRO`).
 */

import {
  AgcChannelIds,
  type AgcInterruptId,
  type AgcWord,
  type DskyKey,
  type DskyLamps,
  type DskyRegisterDisplay,
  type DskyState,
} from "../contracts";

/** Minimal hardware bus interface used by `DskyHardware` to inject key presses into `AgcCpu`. */
export interface DskyCpuBus {
  getChannel(channel: number): AgcWord;
  setExternalChannel(channel: number, value: AgcWord): void;
  requestInterrupt(interrupt: AgcInterruptId): void;
}

/** Authentic 5-bit Block II DSKY relay digit codes -> display character. */
export const DSKY_DIGIT_DECODE: Readonly<Record<number, string>> = {
  0o00: " ",
  0o25: "0",
  0o03: "1",
  0o31: "2",
  0o33: "3",
  0o17: "4",
  0o36: "5",
  0o34: "6",
  0o23: "7",
  0o35: "8",
  0o37: "9",
};

/** Reverse lookup: display character (`" "` or `"0"`..`"9"`) -> 5-bit DSKY relay code. */
export const DSKY_DIGIT_ENCODE: Readonly<Record<string, number>> = {
  " ": 0o00,
  "0": 0o25,
  "1": 0o03,
  "2": 0o31,
  "3": 0o33,
  "4": 0o17,
  "5": 0o36,
  "6": 0o34,
  "7": 0o23,
  "8": 0o35,
  "9": 0o37,
};

/** Authentic Block II DSKY 5-bit keypad codes written to Channel `0o15` (`CHAN_DSKY_IN`). */
export const DSKY_KEYCODES: Readonly<Record<Exclude<DskyKey, "PRO">, number>> = {
  "1": 0o01,
  "2": 0o02,
  "3": 0o03,
  "4": 0o04,
  "5": 0o05,
  "6": 0o06,
  "7": 0o07,
  "8": 0o10,
  "9": 0o11,
  "0": 0o20,
  VERB: 0o21,
  RSET: 0o22,
  KEY_REL: 0o31,
  PLUS: 0o32,
  MINUS: 0o33,
  ENTR: 0o34,
  CLR: 0o36,
  NOUN: 0o37,
};

/** Channel `0o32` (`CHAN_PROCEED`) bit 14 (`0o20000`): active-low `PRO` key discrete. */
export const DSKY_PROCEED_BIT = 0o20000;

/**
 * Channel `0o11` (`CHAN_DSALMOUT`) status & flash lamp bit masks.
 * Owns the authentic Block II `DSALMOUT` indicators without clobbering
 * Channel `0o10` Relay 12 caution lamps or hardware-latched `PROG`/`RESTART` indicators.
 */
export const DSALMOUT_BITS = {
  COMP_ACTY: 0o00002, // Bit 2 (authentic Block II DSALMOUT)
  UPLINK_ACTY: 0o00004, // Bit 3 (authentic Block II DSALMOUT)
  TEMP: 0o00010, // Bit 4 (authentic Block II DSALMOUT)
  KEY_REL: 0o00020, // Bit 5 (authentic Block II DSALMOUT)
  VN_FLASH: 0o00040, // Bit 6 (authentic Block II DSALMOUT)
  OPR_ERR: 0o00100, // Bit 7 (authentic Block II DSALMOUT)
  RESTART: 0o00200, // Bit 8
  STBY: 0o00400, // Bit 9
} as const;

/**
 * Channel `0o10` Relay 12 (`0o14`) caution/indicator panel bit masks (bits 11..1).
 * Owns the caution/warning indicator panel lamps (`VEL`, `ALT`, `NO_ATT`, `GIMBAL_LOCK`,
 * `PROG`, `TRACKER`, plus Relay 12 `UPLINK_ACTY`, `STBY`, `TEMP`, `RESTART`).
 */
export const DSKY_RELAY12_BITS = {
  VEL: 0o00001, // Bit 1
  ALT: 0o00002, // Bit 2
  UPLINK_ACTY: 0o00004, // Bit 3
  NO_ATT: 0o00010, // Bit 4
  STBY: 0o00020, // Bit 5
  TRACKER: 0o00040, // Bit 6
  TEMP: 0o00100, // Bit 7
  GIMBAL_LOCK: 0o00200, // Bit 8
  PROG: 0o00400, // Bit 9
  RESTART: 0o01000, // Bit 10
} as const;

/** Decode a 5-bit DSKY relay code into its single display character (`" "` or `"0"`..`"9"`). */
export function decodeDskyDigit(code5: number): string {
  return DSKY_DIGIT_DECODE[code5 & 0o37] ?? " ";
}

/** Encode a single display character (`" "` or `"0"`..`"9"`) into its 5-bit DSKY relay code. */
export function encodeDskyDigit(ch: string): number {
  return DSKY_DIGIT_ENCODE[ch] ?? 0o00;
}

/**
 * Construct a 15-bit Channel `0o10` DSKY relay word:
 * - bits 15..12: 4-bit relay address (`1..12`)
 * - bit 11: sign bit (`0` or `1`)
 * - bits 10..6: left 5-bit digit code
 * - bits 5..1: right 5-bit digit code
 */
export function encodeDskyRelayWord(
  relayAddress: number,
  signBit: boolean,
  leftChar: string,
  rightChar: string
): AgcWord {
  const relay = (relayAddress & 0o17) << 11;
  const sign = signBit ? 0o02000 : 0;
  const left = (encodeDskyDigit(leftChar) & 0o37) << 5;
  const right = encodeDskyDigit(rightChar) & 0o37;
  return (relay | sign | left | right) & 0o77777;
}

/**
 * Stateful Block II DSKY hardware decoder attached to AGC channels `0o10`, `0o11`, `0o15`, `0o32`.
 */
export class DskyHardware {
  private progChars: [string, string] = [" ", " "];
  private verbChars: [string, string] = [" ", " "];
  private nounChars: [string, string] = [" ", " "];

  private r1Digits: [string, string, string, string, string] = [" ", " ", " ", " ", " "];
  private r2Digits: [string, string, string, string, string] = [" ", " ", " ", " ", " "];
  private r3Digits: [string, string, string, string, string] = [" ", " ", " ", " ", " "];

  private r1Plus = false;
  private r1Minus = false;
  private r2Plus = false;
  private r2Minus = false;
  private r3Plus = false;
  private r3Minus = false;

  private verbNounFlash = false;

  /** Lamps driven by Channel `0o11` (`CHAN_DSALMOUT`). */
  private dsalmoutLamps = {
    compActy: false,
    uplinkActy: false,
    temp: false,
    keyRel: false,
    oprErr: false,
    stby: false,
    restart: false,
  };

  /** Caution/warning panel lamps driven by Channel `0o10` Relay 12 (`0o14`). */
  private relay12Lamps = {
    vel: false,
    alt: false,
    uplinkActy: false,
    noAtt: false,
    stby: false,
    tracker: false,
    temp: false,
    gimbalLock: false,
    prog: false,
    restart: false,
  };

  /** Hardware-latched RESTART indicator (illuminated on GOJAM / BAILOUT restart). */
  private hardwareRestartLamp = false;

  private alarmCode: number | null = null;
  private alarmCount = 0;

  /** Reset all electroluminescent relays, lamps, and alarm latches to blank/off. */
  public reset(): void {
    this.progChars = [" ", " "];
    this.verbChars = [" ", " "];
    this.nounChars = [" ", " "];
    this.r1Digits = [" ", " ", " ", " ", " "];
    this.r2Digits = [" ", " ", " ", " ", " "];
    this.r3Digits = [" ", " ", " ", " ", " "];
    this.r1Plus = false;
    this.r1Minus = false;
    this.r2Plus = false;
    this.r2Minus = false;
    this.r3Plus = false;
    this.r3Minus = false;
    this.verbNounFlash = false;
    this.dsalmoutLamps = {
      compActy: false,
      uplinkActy: false,
      temp: false,
      keyRel: false,
      oprErr: false,
      stby: false,
      restart: false,
    };
    this.relay12Lamps = {
      vel: false,
      alt: false,
      uplinkActy: false,
      noAtt: false,
      stby: false,
      tracker: false,
      temp: false,
      gimbalLock: false,
      prog: false,
      restart: false,
    };
    this.hardwareRestartLamp = false;
    this.alarmCode = null;
    this.alarmCount = 0;
  }

  /** Process an AGC I/O channel write (handles Channel `0o10` and Channel `0o11`). */
  public handleChannelWrite(channel: number, value: AgcWord): void {
    if (channel === AgcChannelIds.CHAN_DSKY_OUT) {
      this.decodeChannel10(value);
    } else if (channel === AgcChannelIds.CHAN_DSALMOUT) {
      this.decodeChannel11(value);
    }
  }

  /** Decode a 15-bit Channel `0o10` relay word (relays `1..12`). */
  public decodeChannel10(word: AgcWord): void {
    const w = word & 0o77777;
    const relay = (w >>> 11) & 0o17;
    const signBit = (w & 0o02000) !== 0;
    const leftChar = decodeDskyDigit((w >>> 5) & 0o37);
    const rightChar = decodeDskyDigit(w & 0o37);

    switch (relay) {
      case 1: // R3 digits 4, 5
        this.r3Digits[3] = leftChar;
        this.r3Digits[4] = rightChar;
        break;
      case 2: // R3 digits 2, 3 + R3 minus sign
        this.r3Minus = signBit;
        this.r3Digits[1] = leftChar;
        this.r3Digits[2] = rightChar;
        break;
      case 3: // R2 digit 5, R3 digit 1 + R3 plus sign
        this.r3Plus = signBit;
        this.r2Digits[4] = leftChar;
        this.r3Digits[0] = rightChar;
        break;
      case 4: // R2 digits 3, 4 + R2 minus sign
        this.r2Minus = signBit;
        this.r2Digits[2] = leftChar;
        this.r2Digits[3] = rightChar;
        break;
      case 5: // R2 digits 1, 2 + R2 plus sign
        this.r2Plus = signBit;
        this.r2Digits[0] = leftChar;
        this.r2Digits[1] = rightChar;
        break;
      case 6: // R1 digits 4, 5 + R1 minus sign
        this.r1Minus = signBit;
        this.r1Digits[3] = leftChar;
        this.r1Digits[4] = rightChar;
        break;
      case 7: // R1 digits 2, 3 + R1 plus sign
        this.r1Plus = signBit;
        this.r1Digits[1] = leftChar;
        this.r1Digits[2] = rightChar;
        break;
      case 8: // R1 digit 1 (right 5-bit field)
        this.r1Digits[0] = rightChar;
        break;
      case 9: // NOUN digits 1, 2
        this.nounChars[0] = leftChar;
        this.nounChars[1] = rightChar;
        break;
      case 10: // VERB digits 1, 2
        this.verbChars[0] = leftChar;
        this.verbChars[1] = rightChar;
        break;
      case 11: // PROG digits 1, 2
        this.progChars[0] = leftChar;
        this.progChars[1] = rightChar;
        break;
      case 12: // Indicator panel lamps relay (Channel 0o10 Relay 12)
        this.relay12Lamps.vel = (w & DSKY_RELAY12_BITS.VEL) !== 0;
        this.relay12Lamps.alt = (w & DSKY_RELAY12_BITS.ALT) !== 0;
        this.relay12Lamps.uplinkActy = (w & DSKY_RELAY12_BITS.UPLINK_ACTY) !== 0;
        this.relay12Lamps.noAtt = (w & DSKY_RELAY12_BITS.NO_ATT) !== 0;
        this.relay12Lamps.stby = (w & DSKY_RELAY12_BITS.STBY) !== 0;
        this.relay12Lamps.tracker = (w & DSKY_RELAY12_BITS.TRACKER) !== 0;
        this.relay12Lamps.temp = (w & DSKY_RELAY12_BITS.TEMP) !== 0;
        this.relay12Lamps.gimbalLock = (w & DSKY_RELAY12_BITS.GIMBAL_LOCK) !== 0;
        this.relay12Lamps.prog = (w & DSKY_RELAY12_BITS.PROG) !== 0;
        this.relay12Lamps.restart = (w & DSKY_RELAY12_BITS.RESTART) !== 0;
        break;
      default:
        break;
    }
  }

  /**
   * Decode a 15-bit Channel `0o11` (`DSALMOUT`) status & flash lamp word.
   * Updates only `DSALMOUT`-owned indicators without clobbering Relay 12 caution lamps
   * or hardware-latched `PROG` / `RESTART` indicators.
   */
  public decodeChannel11(word: AgcWord): void {
    const w = word & 0o77777;
    this.dsalmoutLamps.compActy = (w & DSALMOUT_BITS.COMP_ACTY) !== 0;
    this.dsalmoutLamps.uplinkActy = (w & DSALMOUT_BITS.UPLINK_ACTY) !== 0;
    this.dsalmoutLamps.temp = (w & DSALMOUT_BITS.TEMP) !== 0;
    this.dsalmoutLamps.keyRel = (w & DSALMOUT_BITS.KEY_REL) !== 0;
    this.verbNounFlash = (w & DSALMOUT_BITS.VN_FLASH) !== 0;
    this.dsalmoutLamps.oprErr = (w & DSALMOUT_BITS.OPR_ERR) !== 0;
    this.dsalmoutLamps.restart = (w & DSALMOUT_BITS.RESTART) !== 0;
    this.dsalmoutLamps.stby = (w & DSALMOUT_BITS.STBY) !== 0;
  }

  /**
   * Inject a crew keypad press into the AGC I/O bus:
   * - `"PRO"` asserts Channel `0o32` (`CHAN_PROCEED`) bit 14 (`0o20000`) active-low (0).
   * - All other keys place their 5-bit keycode onto Channel `0o15` (`CHAN_DSKY_IN`)
   *   and assert `KEYRUPT1`.
   */
  public pressKey(key: DskyKey, bus: DskyCpuBus): void {
    if (key === "PRO") {
      const cur = bus.getChannel(AgcChannelIds.CHAN_PROCEED);
      bus.setExternalChannel(AgcChannelIds.CHAN_PROCEED, cur & ~DSKY_PROCEED_BIT & 0o77777);
      return;
    }
    const code = DSKY_KEYCODES[key];
    bus.setExternalChannel(AgcChannelIds.CHAN_DSKY_IN, code & 0o37);
    bus.requestInterrupt("KEYRUPT1");
  }

  /** Release the `PRO` key discrete on Channel `0o32` bit 14 (restores inactive high = 1). */
  public releaseProceed(bus: DskyCpuBus): void {
    const cur = bus.getChannel(AgcChannelIds.CHAN_PROCEED);
    bus.setExternalChannel(AgcChannelIds.CHAN_PROCEED, (cur | DSKY_PROCEED_BIT) & 0o77777);
  }

  /** Control the hardware-latched RESTART caution lamp (asserted by GOJAM / BAILOUT restart). */
  public setRestartLamp(active: boolean): void {
    this.hardwareRestartLamp = active;
  }

  /** Latch an octal program alarm code (e.g. `0o1202`) on the DSKY state. */
  public latchAlarm(code: number): void {
    this.alarmCode = code & 0o77777;
    this.alarmCount += 1;
  }

  /** Clear the currently latched program alarm code. */
  public clearAlarm(): void {
    this.alarmCode = null;
  }

  /** Produce an immutable `DskyState` snapshot for telemetry. */
  public getState(): DskyState {
    const formatReg = (
      plus: boolean,
      minus: boolean,
      digits: [string, string, string, string, string]
    ): DskyRegisterDisplay => ({
      sign: plus ? "+" : minus ? "-" : " ",
      digits: digits.join(""),
    });

    const lamps: DskyLamps = {
      compActy: this.dsalmoutLamps.compActy,
      uplinkActy: this.dsalmoutLamps.uplinkActy || this.relay12Lamps.uplinkActy,
      noAtt: this.relay12Lamps.noAtt,
      stby: this.dsalmoutLamps.stby || this.relay12Lamps.stby,
      keyRel: this.dsalmoutLamps.keyRel,
      oprErr: this.dsalmoutLamps.oprErr,
      temp: this.dsalmoutLamps.temp || this.relay12Lamps.temp,
      gimbalLock: this.relay12Lamps.gimbalLock,
      prog: this.relay12Lamps.prog || this.alarmCode !== null,
      restart: this.hardwareRestartLamp || this.dsalmoutLamps.restart || this.relay12Lamps.restart,
      tracker: this.relay12Lamps.tracker,
      alt: this.relay12Lamps.alt,
      vel: this.relay12Lamps.vel,
    };

    return {
      prog: this.progChars.join(""),
      verb: this.verbChars.join(""),
      noun: this.nounChars.join(""),
      r1: formatReg(this.r1Plus, this.r1Minus, this.r1Digits),
      r2: formatReg(this.r2Plus, this.r2Minus, this.r2Digits),
      r3: formatReg(this.r3Plus, this.r3Minus, this.r3Digits),
      verbNounFlash: this.verbNounFlash,
      lamps,
      alarmCode: this.alarmCode,
      alarmCount: this.alarmCount,
    };
  }
}
