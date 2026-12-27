import { describe, expect, it } from "vitest";
import { AgcCpu, fromAgc15, fromAgc15Frac, toAgc15, toAgc15Frac } from "../agc";
import { AGC_FIXED_WORDS, AgcChannelIds } from "../contracts";
import {
  buildLuminaryRom,
  cduWordToRad,
  CREW_TAPE,
  FSW_ERASABLE,
  getActiveCrewCallout,
  MODE_FLAG_BITS,
  RADAR_CTRL_BITS,
  radToCduWord,
} from "./index";

describe("LUMINARY-099-PERILUNE Block II Flight Software", () => {
  it("assembles cleanly with zero errors and populates AgcSourceMap across all routines", () => {
    const rom = buildLuminaryRom();
    expect(rom.name).toBe("LUMINARY-099-PERILUNE");
    expect(rom.words.length).toBe(AGC_FIXED_WORDS);
    expect(rom.entryAddress).toBe(0o4000);

    const expectedRoutines = [
      "GOJAM",
      "RUPTVEC",
      "EXEC",
      "DUMMYJOB",
      "BAILOUT",
      "T6RUPT",
      "T5RUPT",
      "T3RUPT",
      "T4RUPT",
      "KEYRUPT1",
      "HANDRUPT",
      "MATHLIB",
      "NAVINT",
      "RADARBLD",
      "KLUMPP",
      "P63BRAK",
      "P64APPR",
      "P65LAND",
      "P66TERM",
      "P68LAND",
      "DAPEXEC",
      "DAPGIMB",
      "HANDPROC",
      "DSKYMON",
      "KEYPROC",
    ];
    for (const r of expectedRoutines) {
      expect(rom.sourceMap.routines).toContain(r);
    }

    // Verify key labels exist in sourceMap
    expect(rom.sourceMap.byLabel["GOJAM"]).toBe(0o4000);
    expect(rom.sourceMap.byLabel["SINCOS"]).toBeDefined();
    expect(rom.sourceMap.byLabel["SQRT15"]).toBeDefined();
    expect(rom.sourceMap.byLabel["ATAN2"]).toBeDefined();
    expect(rom.sourceMap.byLabel["NAVINT_ENTRY"]).toBeDefined();
    expect(rom.sourceMap.byLabel["KLUMPP_ENTRY"]).toBeDefined();
    expect(rom.sourceMap.byLabel["DAPEXEC_ENTRY"]).toBeDefined();
    expect(rom.sourceMap.byLabel["DSKYMON_ENTRY"]).toBeDefined();
    expect(rom.sourceMap.byLabel["KEYPROC_ENTRY"]).toBeDefined();
  });

  it("executes MATHLIB SINCOS, SQRT15, ATAN2, and ASIN15 accurately on AgcCpu", () => {
    const rom = buildLuminaryRom();
    const cpu = new AgcCpu();
    cpu.loadRom(rom);

    const runSubroutine = (label: string, setup: () => void): void => {
      const addr = rom.sourceMap.byLabel[label];
      expect(addr).toBeDefined();
      const cpuAddr = addr >= 0o4000 && addr < 0o10000 ? addr : 0o2000 | (addr & 0o1777);
      cpu.reset(0o4000);
      setup();
      // Place return sentinel at Q = 0o7770 (unused fixed address) and jump to subroutine
      cpu.memory.z = cpuAddr;
      cpu.memory.q = 0o7770;
      for (let i = 0; i < 400; i++) {
        if (cpu.memory.z === 0o7770) break;
        cpu.stepInstruction();
      }
      expect(cpu.memory.z).toBe(0o7770);
    };

    // Test SINCOS across all 4 quadrants
    for (const deg of [0, 30, 45, 90, 135, 180, -103.83, -45, -12.5]) {
      const rad = (deg * Math.PI) / 180;
      runSubroutine("SINCOS", () => {
        cpu.memory.erasable[FSW_ERASABLE.M_ARG0] = radToCduWord(rad);
      });
      const s = fromAgc15Frac(cpu.memory.erasable[FSW_ERASABLE.M_SIN]);
      const c = fromAgc15Frac(cpu.memory.erasable[FSW_ERASABLE.M_COS]);
      expect(s).toBeCloseTo(Math.sin(rad), 2);
      expect(c).toBeCloseTo(Math.cos(rad), 2);
    }

    // Test SQRT15
    for (const x of [0.01, 0.25, 0.5, 0.69, 0.95]) {
      runSubroutine("SQRT15", () => {
        cpu.memory.a = toAgc15Frac(x);
      });
      const res = fromAgc15Frac(cpu.memory.read15(0));
      expect(res).toBeCloseTo(Math.sqrt(x), 2);
    }

    // Test ATAN2 across all 4 quadrants
    const cases: [number, number][] = [
      [1000, 1000], // +45 deg
      [1732, 1000], // +60 deg
      [1000, -1000], // +135 deg
      [-1000, -1000], // -135 deg
      [-1000, 1000], // -45 deg
      [0, 2000], // 0 deg
      [2000, 0], // +90 deg
    ];
    for (const [y, x] of cases) {
      runSubroutine("ATAN2", () => {
        cpu.memory.erasable[FSW_ERASABLE.M_ARG0] = toAgc15(y);
        cpu.memory.erasable[FSW_ERASABLE.M_ARG1] = toAgc15(x);
      });
      const gotRad = cduWordToRad(cpu.memory.read15(0));
      const expectedRad = Math.atan2(y, x);
      const diff = Math.atan2(Math.sin(gotRad - expectedRad), Math.cos(gotRad - expectedRad));
      expect(Math.abs(diff)).toBeLessThan(0.01); // < 0.6 deg
    }

    // Test ASIN15 across [-60 deg, +60 deg]
    for (const s of [-0.866, -0.5, 0, 0.5, 0.866]) {
      runSubroutine("ASIN15", () => {
        cpu.memory.erasable[FSW_ERASABLE.M_ARG0] = toAgc15Frac(s);
      });
      const gotRad = cduWordToRad(cpu.memory.read15(0));
      const expectedRad = Math.asin(s);
      expect(Math.abs(gotRad - expectedRad)).toBeLessThan(0.015);
    }
  });

  it("handles DSKY T4RUPT relay display, KEYRUPT1 V37E 66E, 3-digit OPR ERR guard, and PRO", () => {
    const rom = buildLuminaryRom();
    const cpu = new AgcCpu();
    cpu.loadRom(rom);
    cpu.memory.erasable[FSW_ERASABLE.PROG_ID] = toAgc15(63);
    cpu.memory.erasable[FSW_ERASABLE.DSKY_VERB] = toAgc15(6);
    cpu.memory.erasable[FSW_ERASABLE.DSKY_NOUN] = toAgc15(68);
    cpu.memory.erasable[FSW_ERASABLE.DISP_VERB] = toAgc15(6);
    cpu.memory.erasable[FSW_ERASABLE.DISP_NOUN] = toAgc15(68);

    // Run 250 ms so GOJAM + T4RUPT execute
    cpu.advanceMcts(22_000);
    const dskyBefore = cpu.dsky.getState();
    expect(dskyBefore.prog).toBe("63");
    expect(dskyBefore.verb).toBe("06");
    expect(dskyBefore.noun).toBe("68");

    // 3rd digit entry must trigger OPR ERR and keep VERB safely at 2 digits ("12")
    for (const k of ["VERB", "1", "2", "3"] as const) {
      cpu.pressDskyKey(k);
      cpu.advanceMcts(600);
    }
    expect(cpu.dsky.getState().verb).toBe("12");
    expect(cpu.dsky.getState().lamps.oprErr).toBe(true);

    // PRO key on Channel 0o32 clears flashing / OPR ERR cleanly
    cpu.pressDskyKey("PRO");
    cpu.advanceMcts(800);
    cpu.releaseDskyProceed();
    expect(cpu.dsky.getState().lamps.oprErr).toBe(false);

    // Key sequence: V 3 7 E 6 6 E
    const keys = ["VERB", "3", "7", "ENTR", "6", "6", "ENTR"] as const;
    for (const k of keys) {
      cpu.pressDskyKey(k);
      cpu.advanceMcts(600);
    }

    expect(fromAgc15(cpu.memory.erasable[FSW_ERASABLE.PROG_ID])).toBe(66);
    expect(cpu.dsky.getState().prog).toBe("66");
  });

  it("trips genuine BAILOUT 0o1202 alarm on RR SLEW overload, ignores idle ENTR, and clears via KEY_REL/RSET", () => {
    const rom = buildLuminaryRom();
    const cpu = new AgcCpu();
    cpu.loadRom(rom);
    cpu.memory.erasable[FSW_ERASABLE.PROG_ID] = toAgc15(63);
    cpu.memory.erasable[FSW_ERASABLE.DISP_VERB] = toAgc15(6);
    cpu.memory.erasable[FSW_ERASABLE.DISP_NOUN] = toAgc15(68);
    cpu.memory.erasable[FSW_ERASABLE.DSKY_VERB] = toAgc15(6);
    cpu.memory.erasable[FSW_ERASABLE.DSKY_NOUN] = toAgc15(68);

    // Run 100 ms so GOJAM initializes TIME3 and advances it halfway through its 200 ms period
    cpu.advanceMcts(8_533);
    const time3Before = cpu.memory.getHardwareCounters().time3;
    expect(time3Before).toBeGreaterThan(0o37754);

    // Assert RR SLEW active-low bit 6 on Channel 0o30
    const modeDefault = cpu.getChannel(AgcChannelIds.CHAN_MODE_FLAGS);
    cpu.setExternalChannel(AgcChannelIds.CHAN_MODE_FLAGS, modeDefault & ~MODE_FLAG_BITS.RR_SLEW);

    cpu.advanceMcts(5_000);

    // Verify BAILOUT latched 0o1202, incremented restartCount, preserved TIME3 cadence,
    // and lit PROG + RESTART lamps
    expect(cpu.memory.erasable[FSW_ERASABLE.LAST_ALARM]).toBe(0o1202);
    expect(fromAgc15(cpu.memory.erasable[FSW_ERASABLE.RESTART_CNT])).toBeGreaterThanOrEqual(1);
    const time3After = cpu.memory.getHardwareCounters().time3;
    expect(time3After).toBeGreaterThan(time3Before);
    const dskyAlarm = cpu.dsky.getState();
    expect(dskyAlarm.lamps.prog).toBe(true);
    expect(dskyAlarm.lamps.restart).toBe(true);

    // Clear RR SLEW discrete; idle ENTR must NOT clear the active 0o1202 alarm!
    cpu.setExternalChannel(AgcChannelIds.CHAN_MODE_FLAGS, modeDefault);
    cpu.pressDskyKey("ENTR");
    cpu.advanceMcts(800);
    expect(cpu.memory.erasable[FSW_ERASABLE.LAST_ALARM]).toBe(0o1202);

    // KEY_REL clears alarm & lamps cleanly
    cpu.pressDskyKey("KEY_REL");
    cpu.advanceMcts(800);

    expect(cpu.memory.erasable[FSW_ERASABLE.LAST_ALARM]).toBe(0);
    const dskyCleared = cpu.dsky.getState();
    expect(dskyCleared.lamps.prog).toBe(false);
    expect(dskyCleared.lamps.restart).toBe(false);
  });

  it("gates DAPEXEC TIME6 fine pulsing strictly to the tight attitude-hold zone (|e|<=1.8 deg, |w|<=1.5 deg/s)", () => {
    const rom = buildLuminaryRom();
    const cpu = new AgcCpu();
    cpu.loadRom(rom);

    const runDapPass = (
      errDeg: number,
      rateDps: number
    ): { minImp: number; ch5: number; t6En: boolean } => {
      cpu.reset(0o4000);
      cpu.memory.erasable[FSW_ERASABLE.PROG_ID] = toAgc15(64);
      cpu.memory.erasable[FSW_ERASABLE.DAP_INIT_OK] = toAgc15(1);
      // Set Pitch (CDUY): current = 0, cmd = errDeg, prev = -rateDps * 0.1 s -> rate = +rateDps
      cpu.memory.erasable[0o0033] = radToCduWord(0); // CDUY
      cpu.memory.erasable[FSW_ERASABLE.CDUY_CMD] = radToCduWord((errDeg * Math.PI) / 180);
      cpu.memory.erasable[FSW_ERASABLE.CDUY_PREV] = radToCduWord((-rateDps * 0.1 * Math.PI) / 180);
      // PGNS_AUTO mode: active-low discretes unasserted (1), control mode bits 3..2 = 00
      cpu.setExternalChannel(AgcChannelIds.CHAN_MODE_FLAGS, 0o77777 & ~MODE_FLAG_BITS.MODE_MASK);

      const entry = rom.sourceMap.byLabel["DAPEXEC_ENTRY"];
      expect(entry).toBeDefined();
      cpu.memory.fb = (entry >>> 10) << 10;
      cpu.memory.z = 0o2000 | (entry & 0o1777);
      cpu.memory.q = 0o7770;
      for (let i = 0; i < 600; i++) {
        if (cpu.memory.z === 0o7770) break;
        cpu.stepInstruction();
      }
      expect(cpu.memory.z).toBe(0o7770);
      return {
        minImp: fromAgc15(cpu.memory.erasable[FSW_ERASABLE.DAP_MIN_IMP]),
        ch5: cpu.getChannel(AgcChannelIds.CHAN_PYJETS),
        t6En: (cpu.getChannel(AgcChannelIds.CHAN_RADAR_CTRL) & RADAR_CTRL_BITS.TIME6_EN) !== 0,
      };
    };

    // Case 1: Tight hold zone (e = +0.8 deg, w = 0 deg/s) -> jets fire WITH TIME6 25 ms fine pulse!
    const fine = runDapPass(0.8, 0.0);
    expect(fine.ch5).not.toBe(0);
    expect(fine.minImp).toBe(1);
    expect(fine.t6En).toBe(true);

    // Case 2: Switching parabola crossing during fast pitchover slew (e = +15 deg, w = +6 deg/s)
    // Even though |S| is small near the parabola, |e| > 1.8 deg and |w| > 1.5 deg/s -> FULL 100 ms pulse!
    const slew = runDapPass(15.0, 6.0);
    expect(slew.ch5).not.toBe(0);
    expect(slew.minImp).toBe(0);
    expect(slew.t6En).toBe(false);

    // Case 3: Pure high rate near zero error (e = +0.5 deg, w = +3.0 deg/s) -> FULL 100 ms braking pulse!
    const highRate = runDapPass(0.5, 3.0);
    expect(highRate.ch5).not.toBe(0);
    expect(highRate.minImp).toBe(0);
    expect(highRate.t6En).toBe(false);
  });

  it("provides ordered historical Apollo 11 crew tape callouts", () => {
    expect(CREW_TAPE.length).toBeGreaterThanOrEqual(15);
    for (let i = 1; i < CREW_TAPE.length; i++) {
      expect(CREW_TAPE[i].missionTimeSec).toBeGreaterThan(CREW_TAPE[i - 1].missionTimeSec);
    }
    const alarmCall = getActiveCrewCallout(321);
    expect(alarmCall?.text).toContain("1202");
    const landedCall = getActiveCrewCallout(754);
    expect(landedCall?.text).toContain("Eagle has landed");
  });
});
