import { describe, expect, it } from "vitest";
import { AGC_FIXED_WORDS } from "../contracts";
import { AgcAssemblerError, assembleAgc } from "./assembler";
import { AgcCpu } from "./cpu";
import { DSALMOUT_BITS, encodeDskyRelayWord } from "./dsky";
import { AgcAddr } from "./memory";
import { fromAgc15, fromAgcDP } from "./onesComplement";

describe("Block II .agc clean-room two-pass assembler", () => {
  it("assembles and executes a multi-bank flight program with interrupts, DP math, and DSKY I/O", () => {
    const relayProg63 = encodeDskyRelayWord(11, false, "6", "3");
    const relayVerb06 = encodeDskyRelayWord(10, false, "0", "6");
    const relayNoun68 = encodeDskyRelayWord(9, false, "6", "8");
    const lampsWord = DSALMOUT_BITS.COMP_ACTY | DSALMOUT_BITS.VN_FLASH;

    const source = `
      NAME LUMINARY-TEST-ROM
      VERSION 0.99.0

      # Erasable core allocation (E0 unswitched + E4 switched)
      SETLOC 0100
      DP_ACC    ERASE 2
      QUOT      ERASE 1
      REM       ERASE 1
      T3_TICKS  ERASE 1
      BANK_OK   ERASE 1
      DIV_E     ERASE 1

      OFFSET_C  EQUALS 2

      # Fixed-fixed Bank 02: vectors + bootstrap
      SETLOC 4014
      ROUTINE T3_SERVICE
      T3_ISR:
        TS    ARUPT
        LXCH  LRUPT
        INCR  T3_TICKS
        LXCH  LRUPT
        CA    ARUPT
        RESUME

      SETLOC 4060
      ROUTINE BOOTSTRAP
      ENTRY GOJAM
      GOJAM:
        # 1. Double-precision arithmetic: DP_ACC = VAL_A + VAL_B (50000 + 25000 = 75000)
        DCA   VAL_A
        DXCH  DP_ACC
        DCA   VAL_B
        DAS   DP_ACC          # DP_ACC now = 75000

        # 2. Signed divide: (A=1, L=100) / 10 => 16484 / 10 = 1648 rem 4
        CA    DIVISOR
        TS    DIV_E           # Block II DV requires 10-bit erasable divisor
        DCA   DIVIDEND
        DV    DIV_E
        TS    QUOT
        LXCH  REM

        # 3. Call routine in Switched Bank 05 via 2CADR + DTCB!
        DCA   BANK5_CADR
        DTCB                  # Switches FB=05, EB=04, jumps to SUB_BANK5; saves return in (A, L)
      AFTER_B5:
        # 4. Output PROG 63, VERB 06, NOUN 68 + COMP ACTY + VN FLASH to DSKY channels
        CA    W_PROG63
        WRITE CHAN10
        CA    W_VERB06
        WRITE CHAN10
        CA    W_NOUN68
        WRITE CHAN10
        CA    W_LAMPS
        WRITE CHAN11
      IDLE:
        TCF   IDLE

      VAL_A       2DEC  50000
      VAL_B       2DEC  25000
      DIVIDEND    DEC   1
                  DEC   100
      DIVISOR     DEC   10
      W_PROG63    OCT   0o${relayProg63.toString(8)}
      W_VERB06    OCT   0o${relayVerb06.toString(8)}
      W_NOUN68    OCT   0o${relayNoun68.toString(8)}
      W_LAMPS     OCT   0o${lampsWord.toString(8)}

      EBANK= 4
      BANK5_CADR  2CADR SUB_BANK5
      RET_CADR    2CADR AFTER_B5

      # Switched Fixed Bank 05
      BANK 05
      ROUTINE GUIDANCE_B5
      SUB_BANK5:
        CA    MAGIC_B5
        TS    BANK_OK
        # Store into switched erasable E4 (0o1405)
        CA    MAGIC_B5
        TS    1405
        # Return to Bank 02 AFTER_B5 via DTCB
        DCA   RET_CADR
        DTCB

      MAGIC_B5    DEC   1969
    `;

    const rom = assembleAgc(source);

    expect(rom.name).toBe("LUMINARY-TEST-ROM");
    expect(rom.version).toBe("0.99.0");
    expect(rom.words.length).toBe(AGC_FIXED_WORDS);
    expect(rom.entryAddress).toBe(0o4060);
    expect(rom.sourceMap.routines).toEqual(["T3_SERVICE", "BOOTSTRAP", "GUIDANCE_B5"]);

    // Verify sourceMap label -> address lookup
    const subB5Flat = rom.sourceMap.byLabel["SUB_BANK5"];
    expect(subB5Flat).toBe(0o05 * 0o2000);
    expect(rom.sourceMap.byAddress[subB5Flat]).toMatchObject({
      bank: 0o05,
      offset: 0,
      cpuAddress: 0o2000,
      label: "SUB_BANK5",
      routine: "GUIDANCE_B5",
      mnemonic: "CA",
      operand: "MAGIC_B5",
    });

    // Execute assembled ROM on AgcCpu with a live T3RUPT firing mid-run!
    const cpu = new AgcCpu();
    cpu.loadRom(rom);
    cpu.memory.write15(AgcAddr.TIME3, 0o37777); // T3RUPT will fire at 10 ms (~853 MCTs)

    cpu.advanceMcts(1200);

    // Verify DP addition result (75,000)
    expect(fromAgcDP(cpu.memory.read15(0o100), cpu.memory.read15(0o101))).toBe(75_000);
    // Verify DV quotient & remainder (1648 rem 4)
    expect(fromAgc15(cpu.memory.read15(0o102))).toBe(1648);
    expect(fromAgc15(cpu.memory.read15(0o103))).toBe(4);
    // Verify T3RUPT fired once
    expect(fromAgc15(cpu.memory.read15(0o104))).toBe(1);
    // Verify Bank 05 subroutine ran and wrote both unswitched and E4 switched erasable!
    expect(fromAgc15(cpu.memory.read15(0o105))).toBe(1969);
    expect(fromAgc15(cpu.memory.erasable[(4 << 8) | 0o05])).toBe(1969);

    // Verify decoded DSKY display & lamps
    const dsky = cpu.dsky.getState();
    expect(dsky.prog).toBe("63");
    expect(dsky.verb).toBe("06");
    expect(dsky.noun).toBe("68");
    expect(dsky.verbNounFlash).toBe(true);
    expect(dsky.lamps.compActy).toBe(true);
  });

  it("supports forward-referenced EQUALS, expressions, and all convenience pseudo-ops", () => {
    const rom = assembleAgc(`
      DERIVED EQUALS BASE + 4
      BASE    EQUALS 100

      SETLOC 4000
      ENTRY START
      START:
        CA    CONST_A
        COM
        DOUBLE
        DDOUBL
        SQUARE
        ZL
        ZQ
        OVSK
        NOOP
        INHINT
        RELINT
        RETURN
        RESUME
        TCAA
      CONST_A DEC 12
      REF_DER OCT DERIVED
    `);

    expect(rom.words[rom.sourceMap.byLabel["REF_DER"]]).toBe(0o104);
  });

  it("throws informative line-numbered AgcAssemblerError on invalid syntax or operands", () => {
    // Undefined symbol
    expect(() =>
      assembleAgc(`
        SETLOC 4000
        CA DOES_NOT_EXIST
      `)
    ).toThrowError(AgcAssemblerError);

    try {
      assembleAgc("SETLOC 4000\nCA NOPE\n");
    } catch (err) {
      expect(err).toBeInstanceOf(AgcAssemblerError);
      expect((err as AgcAssemblerError).line).toBe(2);
      expect((err as AgcAssemblerError).message).toContain("Undefined symbol");
    }

    // Duplicate label
    expect(() =>
      assembleAgc(`
        SETLOC 4000
        DUP: NOOP
        DUP: NOOP
      `)
    ).toThrowError(/Duplicate symbol/);

    // Out-of-range erasable operand on TS
    expect(() =>
      assembleAgc(`
        SETLOC 4000
        TS 4000
      `)
    ).toThrowError(/10-bit erasable/);

    // Fixed-only TCF targeting erasable
    expect(() =>
      assembleAgc(`
        SETLOC 4000
        TCF 0100
      `)
    ).toThrowError(/fixed-memory target/);

    // Invalid octal literal (contains 8 or 9 without D suffix)
    expect(() =>
      assembleAgc(`
        SETLOC 4000
        OCT 19
      `)
    ).toThrowError(/Invalid octal literal/);

    // Unknown mnemonic
    expect(() =>
      assembleAgc(`
        SETLOC 4000
        FOOBAR 0100
      `)
    ).toThrowError(/Unknown mnemonic/);
  });
});
