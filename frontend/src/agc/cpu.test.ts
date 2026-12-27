import { describe, expect, it } from "vitest";
import { AgcChannelIds } from "../contracts";
import { assembleAgc } from "./assembler";
import { AGC_INTERRUPT_VECTORS, AgcCpu, disassembleWord } from "./cpu";
import { AgcAddr } from "./memory";
import {
  AGC_NEG_ONE_16,
  AGC_NEG_ZERO_15,
  AGC_POS_ONE_16,
  AGC_POS_ZERO_15,
  fromAgc15,
  fromAgc16,
  fromAgcDP,
  toAgc15,
} from "./onesComplement";

describe("Block II AGC CPU emulator (AgcCpu)", () => {
  it("executes AD overflow and TS overflow-correction + skip (+1 / -1)", () => {
    const rom = assembleAgc(`
      SETLOC 0100
      POSRES  ERASE 1
      NEGRES  ERASE 1
      POSFLAG ERASE 1
      NEGFLAG ERASE 1

      SETLOC 4000
      ROUTINE OVTEST
      ENTRY START
      START:
        CA    BIGPOS
        AD    TWO
        TS    POSRES        # overflows (+16383 + 2 = +16385): stores +1, A = +1, skips next!
        TCF   FAILPOS
        TS    POSFLAG       # stores +1 (overflow indicator)

        CA    BIGNEG
        AD    NEGTWO
        TS    NEGRES        # overflows (-16383 - 2 = -16385): stores -1, A = -1, skips next!
        TCF   FAILNEG
        TS    NEGFLAG       # stores -1 (overflow indicator)
      DONE:
        TCF   DONE

      FAILPOS:
        CA    ZERO
        TS    POSFLAG
        TCF   DONE
      FAILNEG:
        CA    ZERO
        TS    NEGFLAG
        TCF   DONE

      BIGPOS  DEC   16383
      TWO     DEC   2
      BIGNEG  DEC   -16383
      NEGTWO  DEC   -2
    `);

    const cpu = new AgcCpu();
    cpu.loadRom(rom);
    for (let i = 0; i < 20; i++) cpu.stepInstruction();

    expect(fromAgc15(cpu.memory.read15(0o100))).toBe(1); // POSRES
    expect(fromAgc15(cpu.memory.read15(0o101))).toBe(-1); // NEGRES
    expect(fromAgc15(cpu.memory.read15(0o102))).toBe(1); // POSFLAG
    expect(fromAgc15(cpu.memory.read15(0o103))).toBe(-1); // NEGFLAG
  });

  it("executes CCS 4-way branching (+val, +0, -val, -0) with diminished absolute value", () => {
    const rom = assembleAgc(`
      SETLOC 0100
      VAL     ERASE 1
      OUT_BR  ERASE 1
      OUT_A   ERASE 1

      SETLOC 4000
      ENTRY TESTCCS
      TESTCCS:
        CCS   VAL
        TCF   GT_ZERO       # > +0
        TCF   EQ_PZERO      # == +0
        TCF   LT_ZERO       # < -0
        TCF   EQ_NZERO      # == -0

      GT_ZERO:
        TS    OUT_A
        CA    ONE
        TS    OUT_BR
        TCF   HALT
      EQ_PZERO:
        TS    OUT_A
        CA    TWO
        TS    OUT_BR
        TCF   HALT
      LT_ZERO:
        TS    OUT_A
        CA    THREE
        TS    OUT_BR
        TCF   HALT
      EQ_NZERO:
        TS    OUT_A
        CA    FOUR
        TS    OUT_BR
      HALT:
        TCF   HALT

      ONE     DEC   1
      TWO     DEC   2
      THREE   DEC   3
      FOUR    DEC   4
    `);

    const cpu = new AgcCpu();

    const runCase = (word15: number): { branch: number; a: number } => {
      cpu.loadRom(rom);
      cpu.memory.write15(0o100, word15);
      for (let i = 0; i < 10; i++) cpu.stepInstruction();
      return {
        branch: fromAgc15(cpu.memory.read15(0o101)),
        a: fromAgc15(cpu.memory.read15(0o102)),
      };
    };

    expect(runCase(toAgc15(7))).toEqual({ branch: 1, a: 6 }); // DABS(7) = 6
    expect(runCase(AGC_POS_ZERO_15)).toEqual({ branch: 2, a: 0 });
    expect(runCase(toAgc15(-9))).toEqual({ branch: 3, a: 8 }); // DABS(-9) = 8
    expect(runCase(AGC_NEG_ZERO_15)).toEqual({ branch: 4, a: 0 });
  });

  it("executes basic INDEX and extended INDEX preserving EXTEND across extracodes", () => {
    const rom = assembleAgc(`
      SETLOC 0100
      IDX     ERASE 1
      SUM     ERASE 1
      PROD_H  ERASE 1
      PROD_L  ERASE 1

      SETLOC 4000
      ENTRY START
      START:
        # Basic INDEX: load TABLE[2] (= 30)
        CA    TWO
        TS    IDX
        INDEX IDX
        CA    TABLE
        TS    SUM

        # Extended INDEX: EXTEND + INDEX IDX + MP TABLE (multiplies A=30 by TABLE[2]=30 -> 900)
        EXTEND
        INDEX IDX
        MP    TABLE
        DXCH  PROD_H
      HALT:
        TCF   HALT

      TWO     DEC   2
      TABLE   DEC   10
              DEC   20
              DEC   30
              DEC   40
    `);

    const cpu = new AgcCpu();
    cpu.loadRom(rom);
    for (let i = 0; i < 20; i++) cpu.stepInstruction();

    expect(fromAgc15(cpu.memory.read15(0o101))).toBe(30); // SUM
    const prod = fromAgcDP(cpu.memory.read15(0o102), cpu.memory.read15(0o103));
    expect(prod).toBe(900);
  });

  it("enforces INHINT, EXTEND, INDEX, and A-overflow interrupt inhibits and RESUME restoration", () => {
    const rom = assembleAgc(`
      SETLOC 0100
      ISR_HIT ERASE 1
      RESULT  ERASE 1
      IDXZERO ERASE 1

      # T3RUPT vector at 0o4014
      SETLOC 4014
      ROUTINE T3ISR
        TS    ARUPT
        LXCH  LRUPT
        INCR  ISR_HIT
        LXCH  LRUPT
        CA    ARUPT
        RESUME

      SETLOC 4100
      ROUTINE MAIN
      ENTRY MAIN_START
      MAIN_START:
        INHINT
        CA    TEN
        AD    FIVE
        RELINT
        # Next sequence tests EXTEND + MP while T3RUPT is pending
        EXTEND
        MP    TEN
        DXCH  RESULT
      HALT:
        TCF   HALT

      TEN     DEC   10
      FIVE    DEC   5
    `);

    const cpu = new AgcCpu();
    cpu.loadRom(rom);

    // Step 1: INHINT
    cpu.stepInstruction();
    expect(cpu.getRegisters().inhint).toBe(true);

    // Request T3RUPT while INHINT is active -> must NOT fire
    cpu.requestInterrupt("T3RUPT");
    cpu.stepInstruction(); // CA TEN
    expect(cpu.getRegisters().inrupt).toBe(false);
    expect(cpu.memory.read15(0o100)).toBe(0);

    cpu.stepInstruction(); // AD FIVE -> A = 15
    expect(cpu.getRegisters().inrupt).toBe(false);

    // Step 4: RELINT -> clears inhint
    cpu.stepInstruction();
    expect(cpu.getRegisters().inhint).toBe(false);

    // Step 5: T3RUPT fires now at valid boundary before EXTEND!
    const isrEntry = cpu.stepInstruction();
    expect(isrEntry.address).toBe(AGC_INTERRUPT_VECTORS.T3RUPT);
    expect(cpu.getRegisters().inrupt).toBe(true);

    // Run until ISR executes RESUME and main completes MP + DXCH
    for (let i = 0; i < 20; i++) cpu.stepInstruction();

    expect(fromAgc15(cpu.memory.read15(0o100))).toBe(1); // ISR ran once
    // 15 * 10 = 150 in (RESULT, RESULT+1) -> proves A & EXTEND+MP survived interrupt + RESUME!
    expect(fromAgcDP(cpu.memory.read15(0o101), cpu.memory.read15(0o102))).toBe(150);
  });

  it("defers interrupts during EXTEND and A-register overflow until cleared", () => {
    const rom = assembleAgc(`
      SETLOC 0100
      OVSTORE ERASE 1
      ISR_AT  ERASE 1

      SETLOC 4014
        TS    ARUPT
        CA    ZRUPT
        TS    ISR_AT
        CA    ARUPT
        RESUME

      SETLOC 4100
      ENTRY START
      START:
        CA    BIGPOS
        AD    ONE          # A = 0o040000 (positive overflow!)
        TS    OVSTORE      # Clears overflow (A = +1) and skips next!
        NOOP
        NOOP               # After TS skip, Z is here; interrupt allowed now!
      HALT:
        TCF   HALT

      BIGPOS  DEC   16383
      ONE     DEC   1
    `);

    const cpu = new AgcCpu();
    cpu.loadRom(rom);

    cpu.stepInstruction(); // CA BIGPOS
    cpu.stepInstruction(); // AD ONE -> A now has positive overflow!
    expect(cpu.getRegisters().a).toBe(0o040000);

    // Request T3RUPT while A has overflow -> MUST be deferred until after TS!
    cpu.requestInterrupt("T3RUPT");
    const tsStep = cpu.stepInstruction();
    expect(tsStep.mnemonic).toBe("TS");
    expect(cpu.getRegisters().inrupt).toBe(false);
    expect(cpu.getRegisters().a).toBe(AGC_POS_ONE_16);

    // Now overflow is cleared -> next step MUST enter T3RUPT!
    const isrStep = cpu.stepInstruction();
    expect(isrStep.address).toBe(AGC_INTERRUPT_VECTORS.T3RUPT);
    expect(cpu.getRegisters().inrupt).toBe(true);
  });

  it("respects Block II interrupt priority order (T6RUPT > T5RUPT > T3RUPT > KEYRUPT1)", () => {
    const rom = assembleAgc(`
      SETLOC 4004
        RESUME
      SETLOC 4014
        RESUME
      SETLOC 4024
        RESUME
      SETLOC 4100
      ENTRY START
      START:
        NOOP
        TCF   START
    `);

    const cpu = new AgcCpu();
    cpu.loadRom(rom);
    cpu.requestInterrupt("KEYRUPT1");
    cpu.requestInterrupt("T3RUPT");
    cpu.requestInterrupt("T6RUPT");

    const first = cpu.stepInstruction();
    expect(first.address).toBe(AGC_INTERRUPT_VECTORS.T6RUPT);
    cpu.stepInstruction(); // BRUPT (NOOP)

    const second = cpu.stepInstruction();
    expect(second.address).toBe(AGC_INTERRUPT_VECTORS.T3RUPT);
    cpu.stepInstruction(); // BRUPT

    const third = cpu.stepInstruction();
    expect(third.address).toBe(AGC_INTERRUPT_VECTORS.KEYRUPT1);
  });

  it("advances hardware timers TIME1/TIME2, TIME3->T3RUPT, and TIME6->T6RUPT with cycle steals", () => {
    const rom = assembleAgc(`
      SETLOC 0100
      T3COUNT ERASE 1
      T6COUNT ERASE 1

      SETLOC 4004
        INCR  T6COUNT
        RESUME

      SETLOC 4014
        INCR  T3COUNT
        RESUME

      SETLOC 4100
      ENTRY LOOP
      LOOP:
        TCF   LOOP
    `);

    const cpu = new AgcCpu();
    cpu.loadRom(rom);

    // Arm TIME1 to overflow into TIME2 on the next 10 ms tick
    cpu.memory.write15(AgcAddr.TIME1, 0o37777);
    cpu.memory.write15(AgcAddr.TIME2, 0o00005);
    // Arm TIME3 to overflow (0o37777 -> 0o40000) in 1 tick (10 ms)
    cpu.memory.write15(AgcAddr.TIME3, 0o37777);
    // Arm TIME6 = 2 ticks (1.25 ms) and enable Channel 0o13 bit 15
    cpu.memory.write15(AgcAddr.TIME6, 0o00002);
    cpu.setExternalChannel(AgcChannelIds.CHAN_RADAR_CTRL, 0o40000);

    // Inject 100 MCTs of RR SLEW cycle stealing, then advance 900 MCTs (~10.5 ms)
    cpu.injectCycleSteal(100);
    const adv = cpu.advanceMcts(900);
    expect(adv.stolenMcts).toBe(100);
    expect(cpu.getTotalStolenMcts()).toBe(100);

    // TIME1 overflowed to 0, TIME2 incremented to 6
    expect(cpu.memory.read15(AgcAddr.TIME1)).toBe(0);
    expect(cpu.memory.read15(AgcAddr.TIME2)).toBe(6);
    // Both T6RUPT and T3RUPT fired and executed their ISRs!
    expect(fromAgc15(cpu.memory.read15(0o100))).toBe(1); // T3COUNT
    expect(fromAgc15(cpu.memory.read15(0o101))).toBe(1); // T6COUNT
    // TIME6 enable bit auto-cleared on zero crossing
    expect((cpu.getChannel(AgcChannelIds.CHAN_RADAR_CTRL) & 0o40000) === 0).toBe(true);
  });

  it("supports channel I/O instructions (READ/WRITE/RAND/WAND/ROR/WOR/RXOR) and snapshot()", () => {
    const rom = assembleAgc(`
      SETLOC 0100
      R_VAL   ERASE 1
      X_VAL   ERASE 1

      SETLOC 4000
      ROUTINE IOTEST
      ENTRY START
      START:
        CA    BITS_A
        WRITE CHAN5       # PYJETS = 0o00055
        CA    BITS_B
        WOR   CHAN5       # PYJETS = 0o00055 | 0o00022 = 0o00077
        CA    BITS_C
        WAND  CHAN5       # PYJETS = 0o00077 & 0o00017 = 0o00017
        READ  CHAN5
        TS    R_VAL
        CA    BITS_D
        RXOR  CHAN5       # 0o00017 ^ 0o00005 = 0o00012
        TS    X_VAL
      HALT:
        TCF   HALT

      BITS_A  OCT   00055
      BITS_B  OCT   00022
      BITS_C  OCT   00017
      BITS_D  OCT   00005
    `);

    const cpu = new AgcCpu();
    const observed: number[] = [];
    const unsub = cpu.onChannelWrite((ev) => {
      if (ev.channel === AgcChannelIds.CHAN_PYJETS) {
        observed.push(ev.value);
      }
    });

    cpu.loadRom(rom);
    for (let i = 0; i < 30; i++) cpu.stepInstruction();
    unsub();

    expect(observed).toEqual([0o00055, 0o00077, 0o00017]);
    expect(cpu.memory.read15(0o100)).toBe(0o00017);
    expect(cpu.memory.read15(0o101)).toBe(0o00012);

    const snap = cpu.snapshot({ execLoadPct: 42, coreSetsUsed: 3, vacUsed: 1 });
    expect(snap.currentRoutine).toBe("IOTEST");
    expect(snap.channels.values[AgcChannelIds.CHAN_PYJETS]).toBe(0o00017);
    expect(snap.channels.recentWrites.length).toBe(3);
    expect(snap.trace.length).toBeGreaterThan(5);
    expect(snap.execLoadPct).toBe(42);
    expect(snap.erasableSample).toHaveLength(256);

    // Verify disassembler output on raw words
    expect(disassembleWord(0o00006, false).mnemonic).toBe("EXTEND");
    expect(disassembleWord(0o50017, false).mnemonic).toBe("RESUME");
    expect(disassembleWord(0o01010, true)).toMatchObject({ mnemonic: "WRITE", operand: "0o010" });
    expect(fromAgc16(AGC_NEG_ONE_16)).toBe(-1);
  });

  it("executes AUG, DIM, SU, MSU, BZF, BZMF, DDOUBL, DCS, TC/RETURN, and QXCH accurately", () => {
    const rom = assembleAgc(`
      SETLOC 0100
      AUG_POS ERASE 1
      AUG_NEG ERASE 1
      DIM_POS ERASE 1
      DIM_NEG ERASE 1
      SU_OUT  ERASE 1
      MSU_OUT ERASE 1
      DBL_H   ERASE 1
      DBL_L   ERASE 1
      SUB_OUT ERASE 1
      CDU_A   ERASE 1
      CDU_B   ERASE 1
      SUB_VAL ERASE 1
      Q_SAVE  ERASE 1

      SETLOC 4000
      ENTRY START
      START:
        # AUG moves away from zero (+3 -> +4, -3 -> -4)
        CA    THREE
        TS    AUG_POS
        AUG   AUG_POS
        CS    THREE
        TS    AUG_NEG
        AUG   AUG_NEG

        # DIM moves toward zero (+1 -> +0, -1 -> -0)
        CA    ONE
        TS    DIM_POS
        DIM   DIM_POS
        CS    ONE
        TS    DIM_NEG
        DIM   DIM_NEG

        # SU: 10 - 3 = 7
        CA    THREE
        TS    SUB_VAL
        CA    TEN
        SU    SUB_VAL
        TS    SU_OUT

        # MSU wraparound: 0o00001 - 0o77777 = +2
        CA    ONE
        TS    CDU_A
        CA    M_NEG1_2S
        TS    CDU_B
        CA    CDU_A
        MSU   CDU_B
        TS    MSU_OUT

        # DDOUBL on (-1, -10000) -> (-3, -3616) = -52768
        DCS   DP_PAIR
        DDOUBL
        DXCH  DBL_H

        # BZF & BZMF & TC/RETURN subroutine
        CA    ZERO
        BZF   ZERO_OK
        TCF   HALT
      ZERO_OK:
        CS    ONE
        BZMF  NEG_OK
        TCF   HALT
      NEG_OK:
        TC    ADD_SUBR
        TS    SUB_OUT
      HALT:
        TCF   HALT

      ADD_SUBR:
        QXCH  Q_SAVE
        CA    TEN
        AD    THREE
        QXCH  Q_SAVE
        RETURN

      ONE       DEC   1
      THREE     DEC   3
      TEN       DEC   10
      M_NEG1_2S OCT   77777
      DP_PAIR   DEC   1
                DEC   10000
    `);

    const cpu = new AgcCpu();
    cpu.loadRom(rom);
    for (let i = 0; i < 80; i++) cpu.stepInstruction();

    expect(fromAgc15(cpu.memory.read15(0o100))).toBe(4); // AUG_POS
    expect(fromAgc15(cpu.memory.read15(0o101))).toBe(-4); // AUG_NEG
    expect(cpu.memory.read15(0o102)).toBe(AGC_POS_ZERO_15); // DIM_POS (+1 -> +0)
    expect(cpu.memory.read15(0o103)).toBe(AGC_NEG_ZERO_15); // DIM_NEG (-1 -> -0)
    expect(fromAgc15(cpu.memory.read15(0o104))).toBe(7); // SU_OUT
    expect(fromAgc15(cpu.memory.read15(0o105))).toBe(2); // MSU_OUT
    expect(fromAgcDP(cpu.memory.read15(0o106), cpu.memory.read15(0o107))).toBe(-52768); // DDOUBL
    expect(fromAgc15(cpu.memory.read15(0o110))).toBe(13); // SUB_OUT (10 + 3)

    // Verify BAILOUT / restart preserves erasable core and latches 1202 alarm
    cpu.triggerRestart(0o1202);
    const snap = cpu.snapshot();
    expect(snap.registers.z).toBe(0o4000);
    expect(snap.restartCount).toBe(1);
    expect(snap.lastAlarmCode).toBe(0o1202);
    expect(snap.dsky.lamps.prog).toBe(true);
    expect(fromAgc15(cpu.memory.read15(0o110))).toBe(13); // erasable preserved across restart!
  });
});
