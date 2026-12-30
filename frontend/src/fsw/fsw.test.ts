import { injectionPadKeys, maneuverPadKeys, platformTorqueKeys, SELECT_P40_KEYS } from "../crew";
import { describe, expect, it } from "vitest";
import { AgcAddr, AgcCpu, fromAgc15, fromAgc15Frac, toAgc15, toAgc15Frac, toAgcDP } from "../agc";
import {
  AGC_FIXED_WORDS,
  AGC_PIPA_PULSE_MPS,
  AgcChannelIds,
  type DskyKey,
  type ManeuverPad,
  type Vec3,
} from "../contracts";
import {
  ASCENT_ERASABLE,
  buildColossusCislunarRom,
  buildLuminaryRom,
  cduWordToRad,
  CISLUNAR_ERASABLE,
  CISLUNAR_IDLE_LOOP_MCT,
  CISLUNAR_SUBPHASE,
  ENGINE_ON_BIT,
  FSW_ERASABLE,
  IDLE_LOOP_MCT,
  LAUNCH_ERASABLE,
  LAUNCH_ONLY_ERASABLE,
  LAUNCH_MODE_BITS,
  launchMpsToAgcVelDP,
  metersToAgcPosDP,
  MODE_FLAG_BITS,
  ORBIT_NAV_ERASABLE,
  RADAR_CTRL_BITS,
  radToCduWord,
} from "./index";

import { INTERPRETER_ERASABLE } from "./interpreterSource";

/** Time between keys (60 ms). A key pressed during an autopilot pass (15 ms) waits for its end. */
const KEY_GAP_MCT = 5_000;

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
    expect(rom.sourceMap.byLabel["BODYAXES"] >>> 10).toBe(0o27);

    // Bank 0o06 must have ample headroom after moving BODYAXES to Bank 0o27
    const bank06Words = Object.keys(rom.sourceMap.byAddress).filter(
      (addr) => Number(addr) >>> 10 === 0o06
    ).length;
    expect(bank06Words).toBeLessThan(Math.floor(1024 * 0.8));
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
      cpu.advanceMcts(KEY_GAP_MCT);
    }
    expect(cpu.dsky.getState().verb).toBe("12");
    expect(cpu.dsky.getState().lamps.oprErr).toBe(true);

    // PRO key on Channel 0o32 clears flashing / OPR ERR cleanly
    cpu.pressDskyKey("PRO");
    cpu.advanceMcts(KEY_GAP_MCT);
    cpu.releaseDskyProceed();
    expect(cpu.dsky.getState().lamps.oprErr).toBe(false);

    // Key sequence: V 3 7 E 6 6 E
    const keys = ["VERB", "3", "7", "ENTR", "6", "6", "ENTR"] as const;
    for (const k of keys) {
      cpu.pressDskyKey(k);
      cpu.advanceMcts(KEY_GAP_MCT);
    }

    expect(fromAgc15(cpu.memory.erasable[FSW_ERASABLE.PROG_ID])).toBe(66);
    expect(cpu.dsky.getState().prog).toBe("66");
  });

  /** Boot into a steady P63 or P64 with the crew's chosen display verb. */
  const bootCpu = (displayVerb: number): AgcCpu => {
    const cpu = new AgcCpu();
    cpu.loadRom(buildLuminaryRom());
    const e = cpu.memory.erasable;
    const [hi, lo] = metersToAgcPosDP(200_000);
    e[FSW_ERASABLE.NAV_RX] = e[FSW_ERASABLE.NAV_DOWNR] = hi;
    e[FSW_ERASABLE.NAV_RX + 1] = e[FSW_ERASABLE.NAV_DOWNR + 1] = lo;
    e[FSW_ERASABLE.PROG_ID] = toAgc15(63);
    e[FSW_ERASABLE.DISP_VERB] = e[FSW_ERASABLE.DSKY_VERB] = toAgc15(displayVerb);
    e[FSW_ERASABLE.DISP_NOUN] = e[FSW_ERASABLE.DSKY_NOUN] = toAgc15(68);
    cpu.advanceMcts(85_333);
    return cpu;
  };

  /** Run `seconds` with the given share of memory cycles stolen; stop at the first alarm. */
  const runWithSteal = (cpu: AgcCpu, share: number, seconds: number): number => {
    for (let t = 0; t < seconds; t += 0.025) {
      cpu.injectCycleSteal(Math.round(2_133 * share));
      cpu.advanceMcts(2_133);
      const alarm = cpu.memory.erasable[FSW_ERASABLE.LAST_ALARM];
      if (alarm !== 0) return alarm;
    }
    return 0;
  };

  it("runs without an alarm until the CPU is actually overloaded", () => {
    const cpu = bootCpu(16);
    expect(runWithSteal(cpu, 0.4, 5)).toBe(0);
    expect(fromAgc15(cpu.memory.erasable[FSW_ERASABLE.RESTART_CNT])).toBe(0);
    expect(fromAgc15(cpu.memory.erasable[FSW_ERASABLE.CORE_SETS])).toBeLessThanOrEqual(3);
  });

  it("runs out of core sets (1202) with a V16 monitor up and VAC areas (1201) without one", () => {
    expect(runWithSteal(bootCpu(16), 0.78, 6)).toBe(0o1202);
    expect(runWithSteal(bootCpu(6), 0.78, 6)).toBe(0o1201);
  });

  it("restarts with jobs flushed and timers running, and keeps the alarm up until KEY REL", () => {
    const cpu = bootCpu(16);
    expect(runWithSteal(cpu, 0.78, 6)).toBe(0o1202);
    const e = cpu.memory.erasable;
    const servicerRuns = e[FSW_ERASABLE.SERV_CNT];

    cpu.advanceMcts(85_333);
    expect(fromAgc15(e[FSW_ERASABLE.RESTART_CNT])).toBe(1);
    expect(e[FSW_ERASABLE.SERV_CNT] - servicerRuns).toBeGreaterThanOrEqual(4);
    expect(fromAgc15(e[FSW_ERASABLE.NAV_CATCHUP])).toBe(0);
    expect(fromAgc15(e[FSW_ERASABLE.CORE_SETS])).toBeLessThanOrEqual(3);
    expect(cpu.dsky.getState().lamps.prog).toBe(true);
    expect(cpu.dsky.getState().lamps.restart).toBe(true);

    // An idle ENTR must not clear the alarm
    cpu.pressDskyKey("ENTR");
    cpu.advanceMcts(800);
    expect(e[FSW_ERASABLE.LAST_ALARM]).toBe(0o1202);

    cpu.pressDskyKey("KEY_REL");
    cpu.advanceMcts(800);
    expect(e[FSW_ERASABLE.LAST_ALARM]).toBe(0);
    expect(cpu.dsky.getState().lamps.prog).toBe(false);
    expect(cpu.dsky.getState().lamps.restart).toBe(false);
  });

  it("spends IDLE_LOOP_MCT per idle pass, which CPU load telemetry relies on", () => {
    const cpu = bootCpu(6);
    const idleCount = () => cpu.memory.erasable[FSW_ERASABLE.IDLE_CNT];
    const passes: number[] = [];
    let last = -1;
    for (let i = 0; i < 8_000; i++) {
      const before = idleCount();
      cpu.stepInstruction();
      if (idleCount() !== before) {
        const now = cpu.getRegisters().cycles;
        if (last >= 0) passes.push(now - last);
        last = now;
      }
    }
    expect(Math.min(...passes)).toBe(IDLE_LOOP_MCT);
  });

  it("keeps 200 ms between navigation passes when one starts late", () => {
    const cpu = new AgcCpu();
    cpu.loadRom(buildLuminaryRom());
    cpu.advanceMcts(22_000);
    const e = cpu.memory.erasable;
    for (const [timer, interrupt, reload] of [
      [AgcAddr.TIME3, "T3RUPT", 16_364],
      [AgcAddr.TIME5, "T5RUPT", 16_374],
    ] as const) {
      const ranOut = 0o40000;
      const lateCounts = 2; // 20 ms
      e[timer] = ranOut + lateCounts;
      cpu.requestInterrupt(interrupt);
      for (let i = 0; i < 200 && e[timer] >= ranOut; i++) cpu.stepInstruction();
      expect(e[timer]).toBe(reload + lateCounts);
    }
  });

  it("recovers cleanly when T3RUPT or T5RUPT starts more than one full period late (no TS overflow wrap/skip)", () => {
    // Luminary: T3RUPT (200 ms, reload 16364) and T5RUPT (100 ms, reload 16374)
    {
      const cpu = new AgcCpu();
      cpu.loadRom(buildLuminaryRom());
      cpu.advanceMcts(22_000);
      const e = cpu.memory.erasable;
      const ranOut = 0o40000;

      // Late T3RUPT (+250 ms > 200 ms): must reload K_T3_INIT (16364) and NOT skip CA VAC_USED
      const servBefore = fromAgc15(e[FSW_ERASABLE.SERV_PEND]);
      e[AgcAddr.TIME3] = ranOut + 25;
      cpu.requestInterrupt("T3RUPT");
      for (let i = 0; i < 200 && e[AgcAddr.TIME3] !== 16_364; i++) cpu.stepInstruction();
      expect(e[AgcAddr.TIME3]).toBe(16_364);
      for (let i = 0; i < 100 && cpu.getRegisters().inrupt; i++) cpu.stepInstruction();
      expect(fromAgc15(e[FSW_ERASABLE.SERV_PEND])).toBe(servBefore + 1);

      // Late T5RUPT (+150 ms > 100 ms): must reload K_T5_INIT (16374) and NOT skip CA ASC_ON
      e[FSW_ERASABLE.PROG_ID] = toAgc15(64);
      e[FSW_ERASABLE.DAP_INIT_OK] = toAgc15(1);
      e[ASCENT_ERASABLE.ASC_ON] = 0;
      e[ASCENT_ERASABLE.T6_SET] = toAgc15(123);
      e[AgcAddr.TIME5] = ranOut + 15;
      cpu.requestInterrupt("T5RUPT");
      for (let i = 0; i < 200 && e[AgcAddr.TIME5] !== 16_374; i++) cpu.stepInstruction();
      expect(e[AgcAddr.TIME5]).toBe(16_374);
      for (let i = 0; i < 2_000 && cpu.getRegisters().inrupt; i++) cpu.stepInstruction();
      // If CA ASC_ON had been skipped with A=+1, T5RUPT would have entered ASCDAP instead of DAPEXEC
      expect(fromAgc15(e[ASCENT_ERASABLE.T6_SET])).toBe(123);
    }

    // Colossus: T3RUPT (100 ms, reload 16374) and T5RUPT (100 ms, reload 16374)
    {
      const cpu = new AgcCpu();
      cpu.loadRom(buildColossusCislunarRom());
      cpu.advanceMcts(22_000);
      const e = cpu.memory.erasable;
      const ranOut = 0o40000;

      const servBefore = fromAgc15(e[CISLUNAR_ERASABLE.SERV_PEND]);
      e[AgcAddr.TIME3] = ranOut + 15;
      cpu.requestInterrupt("T3RUPT");
      for (let i = 0; i < 200 && e[AgcAddr.TIME3] !== 16_374; i++) cpu.stepInstruction();
      expect(e[AgcAddr.TIME3]).toBe(16_374);
      for (let i = 0; i < 100 && cpu.getRegisters().inrupt; i++) cpu.stepInstruction();
      expect(fromAgc15(e[CISLUNAR_ERASABLE.SERV_PEND])).toBe(servBefore + 1);

      e[CISLUNAR_ERASABLE.PROG_ID] = 0;
      e[CISLUNAR_ERASABLE.DAP_INIT_OK] = toAgc15(1);
      e[AgcAddr.TIME5] = ranOut + 15;
      cpu.requestInterrupt("T5RUPT");
      for (let i = 0; i < 200 && e[AgcAddr.TIME5] !== 16_374; i++) cpu.stepInstruction();
      expect(e[AgcAddr.TIME5]).toBe(16_374);
      for (let i = 0; i < 2_000 && cpu.getRegisters().inrupt; i++) cpu.stepInstruction();
      expect(e[AgcAddr.TIME5]).toBeGreaterThanOrEqual(16_374);
    }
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
      for (let i = 0; i < 2_000; i++) {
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

  /** An LGC standing on the Moon in P68, and a way to key it at a person's pace. */
  function onTheMoon(): { cpu: AgcCpu; key: (keys: string) => void } {
    const cpu = new AgcCpu();
    cpu.loadRom(buildLuminaryRom());
    cpu.memory.erasable[FSW_ERASABLE.PROG_ID] = toAgc15(68);
    cpu.setExternalChannel(AgcChannelIds.CHAN_MODE_FLAGS, 0o77777 & ~MODE_FLAG_BITS.CONTACT_LIGHT);
    cpu.advanceMcts(22_000);
    const names: Record<string, DskyKey> = { V: "VERB", N: "NOUN", E: "ENTR" };
    return {
      cpu,
      key: (keys) => {
        for (const k of keys) {
          cpu.pressDskyKey(names[k] ?? (k as DskyKey));
          cpu.advanceMcts(KEY_GAP_MCT);
        }
      },
    };
  }

  it("selects P12 on the surface and keeps the descent engine off", () => {
    const { cpu, key } = onTheMoon();
    key("V37E68EV37E12E");
    cpu.advanceMcts(200_000);
    const { prog, lamps } = cpu.dsky.getState();
    expect(prog).toBe("12");
    expect(lamps.oprErr).toBe(false);
    expect(cpu.getChannel(AgcChannelIds.CHAN_DPS_THROTTLE)).toBe(0);
    expect(cpu.getChannel(AgcChannelIds.CHAN_DSALMOUT) & ENGINE_ON_BIT).toBe(0);
    expect(fromAgc15(cpu.memory.erasable[FSW_ERASABLE.RESTART_CNT])).toBe(0);
  });

  it("gives no two programs the same memory cell", () => {
    const blocks = [ORBIT_NAV_ERASABLE, ASCENT_ERASABLE, INTERPRETER_ERASABLE];
    const cells = blocks.flatMap((block) => Object.values(block) as number[]);
    expect(new Set(cells).size).toBe(cells.length);
    const own = new Set<number>(cells);
    expect(Object.values(FSW_ERASABLE).filter((cell) => own.has(cell))).toEqual([]);
  });

  it("refuses P12 and P00 until the crew has confirmed the landing", () => {
    for (const program of ["12", "00"]) {
      const { cpu, key } = onTheMoon();
      key(`V37E${program}E`);
      expect(cpu.dsky.getState().prog).toBe("68");
      expect(cpu.dsky.getState().lamps.oprErr).toBe(true);
      key(`V37E68EV37E${program}E`);
      expect(cpu.dsky.getState().prog).toBe(program);
    }
  });

  it("gives up a rendezvous program when it has never been told where Columbia is", () => {
    for (const program of ["32", "33", "34", "35", "41"]) {
      const { cpu, key } = onTheMoon();
      key("V37E68EV37E12E");
      cpu.advanceMcts(100_000);
      key(`V37E${program}E`);
      cpu.advanceMcts(2_000_000);
      expect(cpu.dsky.getState().prog).toBe("00");
      const jets =
        cpu.getChannel(AgcChannelIds.CHAN_PYJETS) | cpu.getChannel(AgcChannelIds.CHAN_ROLLJETS);
      expect(jets).toBe(0);
    }
  });

  it("keeps the landing radar's lock through P63", () => {
    // Verify P63 Powered Descent Landing Radar lock preserves RADAR_LOCKF === 0o00003
    //    (no fallthrough double-add into RAD_S4_LOCK and M_TMP8 reloaded before MASK N_BIT0)
    const p63Cpu = bootCpu(6);
    p63Cpu.setExternalChannel(AgcChannelIds.CHAN_RADAR_DATA, 0o77777 & ~0o00003);
    p63Cpu.advanceMcts(40_000);
    expect(p63Cpu.memory.erasable[FSW_ERASABLE.RADAR_LOCKF]).toBe(0o00003);
    expect(p63Cpu.dsky.getState().lamps.alt).toBe(false);
    expect(p63Cpu.dsky.getState().lamps.vel).toBe(false);
  });
});

/** `P11` switched on at the pad. */
function bootP11(rom: ReturnType<typeof buildColossusCislunarRom>): AgcCpu {
  const cpu = new AgcCpu();
  cpu.loadRom(rom);
  const e = cpu.memory.erasable;
  e[LAUNCH_ERASABLE.PROG_ID] = toAgc15(11);
  e[LAUNCH_ERASABLE.SUBPHASE] = toAgc15(CISLUNAR_SUBPHASE.COAST);
  e[LAUNCH_ERASABLE.ACTIVE_STAGE] = toAgc15(1);
  e[LAUNCH_ERASABLE.DISP_VERB] = e[LAUNCH_ERASABLE.DSKY_VERB] = toAgc15(6);
  e[LAUNCH_ERASABLE.DISP_NOUN] = e[LAUNCH_ERASABLE.DSKY_NOUN] = toAgc15(62);
  return cpu;
}

describe("COLOSSUS-249 P11, launch monitor and backup", () => {
  it("keeps its launch cells clear of every cell the later programs use", () => {
    const launchOnly = new Set<number>(Object.values(LAUNCH_ONLY_ERASABLE));
    expect(launchOnly.size).toBe(Object.keys(LAUNCH_ONLY_ERASABLE).length);
    for (const addr of Object.values(CISLUNAR_ERASABLE)) expect(launchOnly.has(addr)).toBe(false);
  });

  it("drives DSKY PROG 11 / V06 N62 and processes live KEYRUPT1 keypad sequences", () => {
    const rom = buildColossusCislunarRom();
    const cpu = bootP11(rom);
    const e = cpu.memory.erasable;
    [e[LAUNCH_ERASABLE.NAV_VX], e[LAUNCH_ERASABLE.NAV_VX + 1]] = launchMpsToAgcVelDP(6_000);
    [e[LAUNCH_ERASABLE.NAV_VY], e[LAUNCH_ERASABLE.NAV_VY + 1]] = launchMpsToAgcVelDP(2_500);

    cpu.advanceMcts(22_000);
    const dsky = cpu.dsky.getState();
    expect(dsky.prog).toBe("11");
    expect(dsky.verb).toBe("06");
    expect(dsky.noun).toBe("62");
    // Speed on both axes together, from the program's own navigation
    expect(Math.abs(Number(dsky.r1.digits) - 6_500)).toBeLessThanOrEqual(4);

    // Verify KEYRUPT1 switches monitor verb V16 N62 E live with zero OPR ERR and continuous refresh
    for (const k of ["VERB", "1", "6", "NOUN", "6", "2", "ENTR"] as const) {
      cpu.pressDskyKey(k);
      cpu.advanceMcts(5_000);
    }
    expect(cpu.dsky.getState().verb).toBe("16");
    expect(cpu.dsky.getState().noun).toBe("62");
    expect(cpu.dsky.getState().lamps.oprErr).toBe(false);
    expect(fromAgc15(e[LAUNCH_ERASABLE.DISP_VERB])).toBe(16);
    expect(fromAgc15(e[LAUNCH_ERASABLE.DISP_NOUN])).toBe(62);

    // Advance 250 ms and verify V16 N62 continues refreshing R1/R2/R3 cleanly with zero restarts
    cpu.advanceMcts(22_000);
    expect(cpu.dsky.getState().verb).toBe("16");
    expect(cpu.dsky.getState().noun).toBe("62");
    expect(cpu.dsky.getState().lamps.oprErr).toBe(false);
    expect(fromAgc15(e[LAUNCH_ERASABLE.RESTART_CNT])).toBe(0);
  });

  it("syncs ACTIVE_STAGE to IU/LVDC stage and SECO-1 hardware discretes on Channel 0o30", () => {
    const rom = buildColossusCislunarRom();
    const cpu = bootP11(rom);
    const e = cpu.memory.erasable;
    e[LAUNCH_ERASABLE.DAP_INIT_OK] = toAgc15(1);

    // Assert HOLD_DOWN_REL + STAGE_S2 active-low -> LGUID advances ACTIVE_STAGE 1 -> 2
    cpu.setExternalChannel(
      AgcChannelIds.CHAN_MODE_FLAGS,
      0o77777 & ~(LAUNCH_MODE_BITS.HOLD_DOWN_REL | LAUNCH_MODE_BITS.STAGE_S2)
    );
    cpu.advanceMcts(22_000);
    expect(fromAgc15(e[LAUNCH_ERASABLE.ACTIVE_STAGE])).toBe(2);

    // Advance past 0.8 s S-IC/S-II coast and assert STAGE_S4B -> ACTIVE_STAGE 2 -> 3
    cpu.setExternalChannel(
      AgcChannelIds.CHAN_MODE_FLAGS,
      0o77777 &
        ~(LAUNCH_MODE_BITS.HOLD_DOWN_REL | LAUNCH_MODE_BITS.STAGE_S2 | LAUNCH_MODE_BITS.STAGE_S4B)
    );
    cpu.advanceMcts(100_000);
    expect(fromAgc15(e[LAUNCH_ERASABLE.ACTIVE_STAGE])).toBe(3);

    // Advance past 1.0 s S-II/S-IVB coast and assert SECO1_CUTOFF -> ACTIVE_STAGE 3 -> 4
    cpu.setExternalChannel(
      AgcChannelIds.CHAN_MODE_FLAGS,
      0o77777 &
        ~(
          LAUNCH_MODE_BITS.HOLD_DOWN_REL |
          LAUNCH_MODE_BITS.STAGE_S2 |
          LAUNCH_MODE_BITS.STAGE_S4B |
          LAUNCH_MODE_BITS.SECO1_CUTOFF
        )
    );
    cpu.advanceMcts(120_000);
    expect(fromAgc15(e[LAUNCH_ERASABLE.ACTIVE_STAGE])).toBe(4);
    expect(fromAgc15(e[LAUNCH_ERASABLE.ENG_IGN_FLG])).toBe(0);
    expect(fromAgc15(e[LAUNCH_ERASABLE.RESTART_CNT])).toBe(0);
  });
});

describe("COLOSSUS-249 TLI, Coast & LOI Block II Flight Software", () => {
  it("assembles cleanly with zero errors, valid vector table, and complete AgcSourceMap", () => {
    const rom = buildColossusCislunarRom();
    expect(rom.name).toBe("COLOSSUS-249");
    expect(rom.version).toBe("1.0.0");
    expect(rom.words.length).toBe(AGC_FIXED_WORDS);
    expect(rom.entryAddress).toBe(0o4000);

    // Verify Block II hardware interrupt vector table at 0o4000..0o4024
    expect(rom.sourceMap.byLabel["GOJAM"]).toBe(0o4000);
    expect(rom.sourceMap.byLabel["VEC_T6"]).toBe(0o4004);
    expect(rom.sourceMap.byLabel["VEC_T5"]).toBe(0o4010);
    expect(rom.sourceMap.byLabel["VEC_T3"]).toBe(0o4014);
    expect(rom.sourceMap.byLabel["VEC_T4"]).toBe(0o4020);
    expect(rom.sourceMap.byLabel["VEC_K1"]).toBe(0o4024);

    // Non-zero fixed rope checksum across banks 2..7
    let checksum = 0;
    for (let addr = 0o4000; addr < 0o20000; addr++) {
      checksum = (checksum + rom.words[addr]) & 0x7fffffff;
    }
    expect(checksum).toBeGreaterThan(0);

    const expectedRoutines = [
      "GOJAM",
      "RUPTVEC",
      "EXEC",
      "DUMMYJOB",
      "BAILOUT",
      "T5RUPT",
      "T3RUPT",
      "T4RUPT",
      "KEYRUPT1",
      "MATHLIB",
      "LNAVINT",
      "LGUID",
      "LDAPDAP",
      "CNAVINT",
      "CGUID",
      "P15TLI",
      "P20TDE",
      "P00COAST",
      "P40EXTDV",
      "CDAP",
      "DSKYMON",
      "KEYPROC",
    ];
    for (const r of expectedRoutines) {
      expect(rom.sourceMap.routines).toContain(r);
    }

    expect(rom.sourceMap.byLabel["CNAVINT_ENTRY"]).toBeDefined();
    expect(rom.sourceMap.byLabel["CGUID_ENTRY"]).toBeDefined();
    expect(rom.sourceMap.byLabel["CDAP_ENTRY"]).toBeDefined();
    expect(rom.sourceMap.byLabel["DSKYMON_ENTRY"]).toBeDefined();
    expect(rom.sourceMap.byLabel["KEYPROC_ENTRY"]).toBeDefined();
  });

  it("executes MATHLIB DP_PULSES_TO_MPS accurately on AgcCpu", () => {
    const rom = buildColossusCislunarRom();
    const cpu = new AgcCpu();
    cpu.loadRom(rom);

    const runSub = (label: string, setup: () => void): number => {
      const addr = rom.sourceMap.byLabel[label];
      expect(addr).toBeDefined();
      const cpuAddr = addr >= 0o4000 && addr < 0o10000 ? addr : 0o2000 | (addr & 0o1777);
      cpu.reset(0o4000);
      setup();
      cpu.memory.z = cpuAddr;
      cpu.memory.q = 0o7770;
      for (let i = 0; i < 200; i++) {
        if (cpu.memory.z === 0o7770) break;
        cpu.stepInstruction();
      }
      expect(cpu.memory.z).toBe(0o7770);
      return cpu.memory.read15(0);
    };

    // 53,994 PIPA pulses = 3 * 16384 + 4842 -> ~3,158 m/s
    const tliMps = fromAgc15(
      runSub("DP_PULSES_TO_MPS", () => {
        cpu.memory.erasable[CISLUNAR_ERASABLE.M_ARG0] = toAgc15(3);
        cpu.memory.erasable[CISLUNAR_ERASABLE.M_ARG1] = toAgc15(4842);
      })
    );
    expect(tliMps).toBeGreaterThanOrEqual(3_156);
    expect(tliMps).toBeLessThanOrEqual(3_160);

    // 14,554 PIPA pulses = 0 * 16384 + 14554 -> ~851 m/s
    const loiMps = fromAgc15(
      runSub("DP_PULSES_TO_MPS", () => {
        cpu.memory.erasable[CISLUNAR_ERASABLE.M_ARG0] = toAgc15(0);
        cpu.memory.erasable[CISLUNAR_ERASABLE.M_ARG1] = toAgc15(14_554);
      })
    );
    expect(loiMps).toBeGreaterThanOrEqual(850);
    expect(loiMps).toBeLessThanOrEqual(852);
  });

  it("drives DSKY PROG 15 / V06 N40, N62, N81 and handles V37E program switches without OPR ERR", () => {
    const rom = buildColossusCislunarRom();
    const cpu = new AgcCpu();
    cpu.loadRom(rom);
    const e = cpu.memory.erasable;
    e[CISLUNAR_ERASABLE.PROG_ID] = toAgc15(15);
    e[CISLUNAR_ERASABLE.DISP_VERB] = e[CISLUNAR_ERASABLE.DSKY_VERB] = toAgc15(6);
    e[CISLUNAR_ERASABLE.DISP_NOUN] = e[CISLUNAR_ERASABLE.DSKY_NOUN] = toAgc15(40);
    e[CISLUNAR_ERASABLE.DSKY_R1] = toAgc15(281);
    e[CISLUNAR_ERASABLE.DSKY_R2] = toAgc15(3159);
    e[CISLUNAR_ERASABLE.DSKY_R3] = toAgc15(0);

    cpu.advanceMcts(22_000);
    const dsky = cpu.dsky.getState();
    expect(dsky.prog).toBe("15");
    expect(dsky.verb).toBe("06");
    expect(dsky.noun).toBe("40");
    expect(dsky.lamps.oprErr).toBe(false);

    // Keys come 60 ms apart: closer together, one can overwrite the last before it is read.
    // Switch monitor to V06 N62 E
    for (const k of ["VERB", "0", "6", "NOUN", "6", "2", "ENTR"] as const) {
      cpu.pressDskyKey(k);
      cpu.advanceMcts(5_000);
    }
    expect(cpu.dsky.getState().verb).toBe("06");
    expect(cpu.dsky.getState().noun).toBe("62");
    expect(cpu.dsky.getState().lamps.oprErr).toBe(false);

    // P40 needs a burn loaded in P30 first
    for (const k of ["VERB", "3", "7", "ENTR", "4", "0", "ENTR"] as const) {
      cpu.pressDskyKey(k);
      cpu.advanceMcts(5_000);
    }
    expect(cpu.dsky.getState().prog).toBe("15");
    expect(cpu.dsky.getState().lamps.oprErr).toBe(true);

    // Switch program via V37 E 30 E -> P30
    for (const k of ["VERB", "3", "7", "ENTR", "3", "0", "ENTR"] as const) {
      cpu.pressDskyKey(k);
      cpu.advanceMcts(5_000);
    }
    expect(cpu.dsky.getState().prog).toBe("30");
    expect(cpu.dsky.getState().lamps.oprErr).toBe(false);

    // Switch program via V37 E 00 E -> P00
    for (const k of ["VERB", "3", "7", "ENTR", "0", "0", "ENTR"] as const) {
      cpu.pressDskyKey(k);
      cpu.advanceMcts(5_000);
    }
    expect(cpu.dsky.getState().prog).toBe("00");
    expect(cpu.dsky.getState().lamps.oprErr).toBe(false);
  });

  it("ends P15 on its own measured velocity, and flies on in P20 only when keyed", () => {
    const rom = buildColossusCislunarRom();
    const cpu = new AgcCpu();
    cpu.loadRom(rom);
    const e = cpu.memory.erasable;
    e[CISLUNAR_ERASABLE.PROG_ID] = toAgc15(15);
    e[CISLUNAR_ERASABLE.SUBPHASE] = toAgc15(CISLUNAR_SUBPHASE.TLI_BURN);
    e[CISLUNAR_ERASABLE.ENG_ID] = toAgc15(1);
    e[CISLUNAR_ERASABLE.ENG_IGN_FLG] = toAgc15(1);
    e[CISLUNAR_ERASABLE.VG_LO] = toAgc15(500); // 29 m/s to go
    e[CISLUNAR_ERASABLE.DAP_INIT_OK] = toAgc15(1);
    cpu.setExternalChannel(AgcChannelIds.CHAN_MODE_FLAGS, 0o77777 & ~0o00014);
    cpu.setExternalChannel(AgcChannelIds.CHAN_RADAR_DATA, 0o77777);

    cpu.advanceMcts(15_000);
    expect(fromAgc15(e[CISLUNAR_ERASABLE.SUBPHASE])).toBe(CISLUNAR_SUBPHASE.TLI_BURN);

    cpu.pulseInputCounter(AgcAddr.PIPAZ, 600);
    cpu.advanceMcts(30_000);
    expect(fromAgc15(e[CISLUNAR_ERASABLE.SUBPHASE])).toBe(CISLUNAR_SUBPHASE.TLI_DONE);
    expect(fromAgc15(e[CISLUNAR_ERASABLE.ENG_IGN_FLG])).toBe(0);
    expect(fromAgc15(e[CISLUNAR_ERASABLE.PROG_ID])).toBe(15);

    for (const k of ["VERB", "3", "7", "ENTR", "2", "0", "ENTR"] as const) {
      cpu.pressDskyKey(k);
      cpu.advanceMcts(5_000);
    }
    expect(cpu.dsky.getState().prog).toBe("20");
    expect(fromAgc15(e[CISLUNAR_ERASABLE.SUBPHASE])).toBe(CISLUNAR_SUBPHASE.TDE);
    expect(fromAgc15(e[CISLUNAR_ERASABLE.RESTART_CNT])).toBe(0);
  });

  it("spends CISLUNAR_IDLE_LOOP_MCT per idle pass for accurate CPU load telemetry", () => {
    const rom = buildColossusCislunarRom();
    const cpu = new AgcCpu();
    cpu.loadRom(rom);
    const e = cpu.memory.erasable;
    e[CISLUNAR_ERASABLE.PROG_ID] = toAgc15(15);
    e[CISLUNAR_ERASABLE.DISP_VERB] = e[CISLUNAR_ERASABLE.DSKY_VERB] = toAgc15(6);
    e[CISLUNAR_ERASABLE.DISP_NOUN] = e[CISLUNAR_ERASABLE.DSKY_NOUN] = toAgc15(40);
    cpu.advanceMcts(5_000);

    const idleCount = () => cpu.memory.erasable[CISLUNAR_ERASABLE.IDLE_CNT];
    const passes: number[] = [];
    let last = -1;
    for (let i = 0; i < 6_000; i++) {
      const before = idleCount();
      cpu.stepInstruction();
      if (idleCount() !== before) {
        const now = cpu.getRegisters().cycles;
        if (last >= 0) passes.push(now - last);
        last = now;
      }
    }
    expect(Math.min(...passes)).toBe(CISLUNAR_IDLE_LOOP_MCT);
  });

  it("keeps 100 ms between the CMC's passes when one starts late", () => {
    const cpu = new AgcCpu();
    cpu.loadRom(buildColossusCislunarRom());
    cpu.advanceMcts(22_000);
    const e = cpu.memory.erasable;
    for (const [timer, interrupt] of [
      [AgcAddr.TIME3, "T3RUPT"],
      [AgcAddr.TIME5, "T5RUPT"],
    ] as const) {
      const ranOut = 0o40000;
      const lateCounts = 2; // 20 ms
      e[timer] = ranOut + lateCounts;
      cpu.requestInterrupt(interrupt);
      for (let i = 0; i < 200 && e[timer] >= ranOut; i++) cpu.stepInstruction();
      expect(e[timer]).toBe(16_374 + lateCounts);
    }
  });

  it("handles exact +/-180 deg MSU overflow (0o40000) in BODYAXES and CDAP without collapsing the error to zero", () => {
    const rom = buildColossusCislunarRom();
    const cpu = new AgcCpu();
    cpu.loadRom(rom);

    const runCdapCase = (setup: () => void): void => {
      cpu.reset(0o4000);
      const e = cpu.memory.erasable;
      e[CISLUNAR_ERASABLE.SUBPHASE] = toAgc15(CISLUNAR_SUBPHASE.TDE); // SM RCS active
      e[CISLUNAR_ERASABLE.ENG_IGN_FLG] = toAgc15(0);
      e[CISLUNAR_ERASABLE.DAP_INIT_OK] = toAgc15(1);
      // PGNS_AUTO mode: active-low discretes unasserted, mode bits 3..2 = 00
      cpu.setExternalChannel(AgcChannelIds.CHAN_MODE_FLAGS, 0o77777 & ~0o00014);
      setup();

      for (const label of ["BODYAXES", "CDAP_ENTRY"]) {
        const entry = rom.sourceMap.byLabel[label];
        expect(entry).toBeDefined();
        cpu.memory.fb = (entry >>> 10) << 10;
        cpu.memory.z = 0o2000 | (entry & 0o1777);
        cpu.memory.q = 0o7770;
        for (let i = 0; i < 1_500 && cpu.memory.z !== 0o7770; i++) cpu.stepInstruction();
        expect(cpu.memory.z).toBe(0o7770);
      }
      expect(cpu.getRegisters().inrupt).toBe(false);
      expect(fromAgc15(e[CISLUNAR_ERASABLE.RESTART_CNT])).toBe(0);
    };

    // Case 1: Exact 180 deg roll error (CDUZ = 0o40000, CDUZ_CMD = 0o00000 -> MSU overflow!)
    runCdapCase(() => {
      const e = cpu.memory.erasable;
      e[0o0034] = 0o40000; // CDUZ = -180 deg
      e[CISLUNAR_ERASABLE.CDUZ_PREV] = 0o00000; // Also tests 180 deg rate MSU overflow!
      e[CISLUNAR_ERASABLE.CDUZ_CMD] = 0o00000;
    });
    expect(Math.abs(fromAgc15(cpu.memory.erasable[CISLUNAR_ERASABLE.DAP_ERR_Z]))).toBe(1_536);
    expect(fromAgc15(cpu.memory.erasable[CISLUNAR_ERASABLE.RCS_R_INT])).not.toBe(0);

    // Case 2: Exact 180 deg pitch-around error (CDUY = 0o10000, CDUY_CMD = 0o50000 -> MSU overflow!)
    runCdapCase(() => {
      const e = cpu.memory.erasable;
      e[0o0033] = 0o10000; // CDUY = +45 deg
      e[CISLUNAR_ERASABLE.CDUY_PREV] = 0o10000;
      e[CISLUNAR_ERASABLE.CDUY_CMD] = 0o50000; // -135 deg (+180 deg flip)
      e[0o0034] = 0o00000;
      e[CISLUNAR_ERASABLE.CDUZ_PREV] = 0o00000;
      e[CISLUNAR_ERASABLE.CDUZ_CMD] = 0o00000;
    });
    expect(Math.abs(fromAgc15(cpu.memory.erasable[CISLUNAR_ERASABLE.DAP_ERR_Y]))).toBe(1_536);
    expect(fromAgc15(cpu.memory.erasable[CISLUNAR_ERASABLE.RCS_P_INT])).not.toBe(0);
  });

  it("supports Stage 5 Return/Entry programs P61/P62/P63/P64/P67/P30 via V37E and live V16 N64/N67 hardware-counter DSKY readouts", () => {
    const rom = buildColossusCislunarRom();
    expect(rom.sourceMap.routines).toContain("P61ENTRY");

    const cpu = new AgcCpu();
    cpu.loadRom(rom);
    const e = cpu.memory.erasable;
    e[CISLUNAR_ERASABLE.PROG_ID] = toAgc15(0);
    e[CISLUNAR_ERASABLE.SUBPHASE] = toAgc15(CISLUNAR_SUBPHASE.LUNAR_ORBIT);
    e[CISLUNAR_ERASABLE.DISP_VERB] = e[CISLUNAR_ERASABLE.DSKY_VERB] = toAgc15(6);
    e[CISLUNAR_ERASABLE.DISP_NOUN] = e[CISLUNAR_ERASABLE.DSKY_NOUN] = toAgc15(62);
    cpu.setExternalChannel(AgcChannelIds.CHAN_MODE_FLAGS, 0o77777 & ~0o00014);
    cpu.setExternalChannel(AgcChannelIds.CHAN_RADAR_DATA, 0o77777);
    cpu.advanceMcts(22_000);

    const pressKeys = (
      keys: readonly ("VERB" | "NOUN" | "ENTR" | "0" | "1" | "2" | "3" | "4" | "6" | "7")[]
    ) => {
      for (const k of keys) {
        cpu.pressDskyKey(k);
        cpu.advanceMcts(2_000);
      }
      cpu.advanceMcts(20_000);
    };

    // Select each Stage 5 entry program via V37E and verify it sticks across T3RUPT + T4RUPT
    const programCases: readonly [
      readonly ("3" | "0" | "6" | "1" | "2" | "4" | "7")[],
      string,
      number,
    ][] = [
      [["3", "0"], "30", CISLUNAR_SUBPHASE.EXT_DV],
      [["6", "1"], "61", CISLUNAR_SUBPHASE.ENTRY_PREP],
      [["6", "2"], "62", CISLUNAR_SUBPHASE.SM_SEP],
      [["6", "3"], "63", CISLUNAR_SUBPHASE.ENTRY_INIT],
      [["6", "4"], "64", CISLUNAR_SUBPHASE.ENTRY_POST05G],
      [["6", "7"], "67", CISLUNAR_SUBPHASE.ENTRY_FINAL],
    ];
    for (const [digits, expectedProg, expectedSubphase] of programCases) {
      pressKeys(["VERB", "3", "7", "ENTR", digits[0], digits[1], "ENTR"]);
      const dsky = cpu.dsky.getState();
      expect(dsky.prog).toBe(expectedProg);
      expect(dsky.lamps.oprErr).toBe(false);
      expect(fromAgc15(e[CISLUNAR_ERASABLE.SUBPHASE])).toBe(expectedSubphase);
      expect(fromAgc15(e[CISLUNAR_ERASABLE.ENG_IGN_FLG])).toBe(0);
    }

    // Entry displays come from the CMC's own navigation, which has no state vector yet. Numbers
    // on the counters that once carried the simulator's answers must not show.
    cpu.setInputCounter(AgcAddr.OPTY, toAgc15(64));
    cpu.setInputCounter(AgcAddr.RADARVEL, toAgc15(9_842));
    cpu.setInputCounter(AgcAddr.INLINK, toAgc15(1_420));
    cpu.setInputCounter(AgcAddr.RNRAD, toAgc15(315));
    const blank = { sign: "+", digits: "00000" };
    for (const noun of ["64", "67"] as const) {
      pressKeys(["VERB", "1", "6", "NOUN", noun[0] as "6", noun[1] as "4" | "7", "ENTR"]);
      const dsky = cpu.dsky.getState();
      expect(dsky.verb).toBe("16");
      expect(dsky.noun).toBe(noun);
      expect([dsky.r1, dsky.r2, dsky.r3]).toEqual([blank, blank, blank]);
      expect(dsky.lamps.oprErr).toBe(false);
    }
    expect(fromAgc15(e[CISLUNAR_ERASABLE.RESTART_CNT])).toBe(0);
  });
});

describe("COLOSSUS keyed burn (V25 loads, P30, P40)", () => {
  const E = CISLUNAR_ERASABLE;
  const TIG_SEC = 96_298;
  const pad: ManeuverPad = {
    kind: "MANEUVER_PAD",
    burn: "MCC2",
    tIgnSec: TIG_SEC,
    deltaVMps: 98.94,
    directionEci: [1, 0, 0],
    burnSec: 50,
    gimbalDeg: [0, 217.35, 359.2],
    onTarget: true,
  };

  /** A CMC coasting in P00 with its clock at `nowSec`. */
  function coasting(nowSec: number) {
    const cpu = new AgcCpu();
    cpu.loadRom(buildColossusCislunarRom());
    const e = cpu.memory.erasable;
    e[E.SUBPHASE] = toAgc15(CISLUNAR_SUBPHASE.COAST);
    e[E.DISP_VERB] = toAgc15(16);
    e[E.DISP_NOUN] = toAgc15(62);
    cpu.runClockOnly(nowSec);
    const seconds = (s: number) => cpu.advanceMcts(Math.round((s * 256_000) / 3));
    const key = (keys: readonly DskyKey[]) => {
      for (const k of keys) {
        cpu.pressDskyKey(k);
        seconds(0.2);
      }
    };
    /** Point the platform where the program wants it. */
    const point = () => {
      cpu.setInputCounter(AgcAddr.CDUX, e[E.CDUX_CMD]);
      cpu.setInputCounter(AgcAddr.CDUY, e[E.CDUY_CMD]);
      cpu.setInputCounter(AgcAddr.CDUZ, e[E.CDUZ_CMD]);
    };
    const word = (a: number) => fromAgc15(e[a]);
    const burning = () => (cpu.getChannel(0o12) & 0o01000) !== 0;
    return { cpu, e, seconds, key, point, word, burning };
  }

  it("turns the keyed PAD into ignition time, attitude and velocity to be gained", () => {
    const c = coasting(TIG_SEC - 200);
    c.key(maneuverPadKeys(pad));
    expect(c.word(E.DSKY_OPRERR)).toBe(0);
    expect(c.word(E.EXT_TIG_HI) * 16_384 + c.word(E.EXT_TIG_LO)).toBe(TIG_SEC * 100);
    const degrees = (a: number) => ((cduWordToRad(c.e[a]) * 180) / Math.PI + 360) % 360;
    expect(degrees(E.EXT_CDUY)).toBeCloseTo(217.35, 1);
    expect(degrees(E.EXT_CDUX)).toBeCloseTo(359.2, 1);
    expect(degrees(E.EXT_CDUZ) % 359.98).toBeCloseTo(0, 1);
    const pulses = c.word(E.EXT_VG_HI) * 16_384 + c.word(E.EXT_VG_LO);
    expect(Math.abs(pulses * 0.0585 - pad.deltaVMps)).toBeLessThan(0.1);
    expect(c.word(E.PROG_ID)).toBe(40);
    expect(c.word(E.SUBPHASE)).toBe(CISLUNAR_SUBPHASE.EXT_SLEW);
  });

  const PULSE_MPS = AGC_PIPA_PULSE_MPS;
  const FOOT = 0.3048;

  it("holds the PAD's velocity to the nearest pulse, at every size", () => {
    const errors: number[] = [];
    for (const deltaVMps of [0.03, 0.1, 0.31, 1, 2.292, 9.7, 42.9, 98.94, 311.1, 880.2, 3_047]) {
      const c = coasting(TIG_SEC - 200);
      c.key(maneuverPadKeys({ ...pad, deltaVMps }));
      const keyed = (Math.round((deltaVMps / FOOT) * 10) / 10) * FOOT;
      const pulses = c.word(E.EXT_VG_HI) * 16_384 + c.word(E.EXT_VG_LO);
      expect(Math.abs(pulses - keyed / PULSE_MPS), `${deltaVMps} m/s`).toBeLessThan(0.52);
      errors.push(pulses - keyed / PULSE_MPS);
    }
    expect(Math.abs(errors.reduce((a, b) => a + b, 0) / errors.length)).toBeLessThan(0.25);
  }, 30_000);

  it("takes a whole injection in P15, to the nearest foot per second", () => {
    for (const deltaVMps of [12.3, 2_000, 3_047.9, 3_049, 3_171.55, 3_999.9]) {
      const c = coasting(9_000);
      c.key(injectionPadKeys({ ...pad, burn: "TLI", tIgnSec: 9_879, deltaVMps }));
      expect(c.word(E.DSKY_OPRERR)).toBe(0);
      expect(c.word(E.PROG_ID)).toBe(15);
      expect(c.word(E.HAVE_TIG) + c.word(E.HAVE_ATT) + c.word(E.HAVE_VG)).toBe(3);
      c.seconds(0.5);
      const target = (c.word(E.VG_HI) * 16_384 + c.word(E.VG_LO)) * PULSE_MPS;
      expect(Math.abs(target - deltaVMps), `${deltaVMps} m/s`).toBeLessThan(0.5 * FOOT + 0.03);
    }
  }, 30_000);

  it("is never given a number its registers cannot hold", () => {
    expect(() => maneuverPadKeys({ ...pad, deltaVMps: 3_171.55 })).toThrow(/five digits/);
    expect(() => injectionPadKeys({ ...pad, deltaVMps: 31_000 })).toThrow(/five digits/);
    expect(() => maneuverPadKeys({ ...pad, deltaVMps: NaN })).toThrow(/five digits/);
  });

  it("ignites on its own clock and cuts off on its own accelerometer count", () => {
    const c = coasting(TIG_SEC - 40);
    c.key(maneuverPadKeys({ ...pad, deltaVMps: 5 }));
    c.point();
    const clock = () => (c.e[AgcAddr.TIME2] * 16_384 + c.e[AgcAddr.TIME1]) / 100;
    while (!c.burning() && clock() < TIG_SEC + 5) c.seconds(0.02);
    expect(clock()).toBeGreaterThanOrEqual(TIG_SEC);
    expect(clock()).toBeLessThan(TIG_SEC + 0.3);
    let pulses = 0;
    while (c.burning() && pulses < 500) {
      c.cpu.pulseInputCounter(AgcAddr.PIPAZ, 2);
      pulses += 2;
      c.seconds(0.1);
    }
    expect(Math.abs(pulses * 0.0585 - 5)).toBeLessThan(0.5);
    expect(c.word(E.SUBPHASE)).toBe(CISLUNAR_SUBPHASE.COAST);
  });

  it("ignites only with every gimbal within 5 degrees of its keyed angle", () => {
    const keyed = coasting(TIG_SEC - 200);
    keyed.key(maneuverPadKeys(pad));
    const loaded = [
      ...[E.EXT_TIG_HI, E.EXT_TIG_LO, E.EXT_CDUX, E.EXT_CDUY, E.EXT_CDUZ, E.EXT_VG_HI, E.EXT_VG_LO],
      ...[E.HAVE_TIG, E.HAVE_ATT, E.HAVE_VG, E.PROG_ID, E.SUBPHASE],
    ];
    /** Hold Columbia this far off from 2 s before ignition until it is 3 s too late. */
    const wait = (offDeg: Vec3) => {
      const c = coasting(TIG_SEC - 2);
      for (const cell of loaded) c.e[cell] = keyed.e[cell];
      offDeg.forEach((deg, i) => {
        const counts = Math.round((deg * 32_768) / 360);
        c.cpu.setInputCounter(AgcAddr.CDUX + i, (c.e[E.EXT_CDUX + i] + counts) & 0o77777);
      });
      for (let i = 0; i < 60 && !c.burning(); i++) c.seconds(0.1);
      return [offDeg, c.burning(), c.e[E.LAST_ALARM]];
    };
    for (const deg of [6, -6, 180]) {
      for (const offDeg of [
        [deg, 0, 0],
        [0, deg, 0],
        [0, 0, deg],
      ] as Vec3[]) {
        expect(wait(offDeg)).toEqual([offDeg, false, 0o1703]);
      }
    }
    for (const deg of [4.5, -4.5]) {
      expect(wait([deg, deg, deg])).toEqual([[deg, deg, deg], true, 0]);
    }
  }, 30_000);

  it("does not ignite without all three loads", () => {
    const c = coasting(TIG_SEC - 40);
    const keys = maneuverPadKeys(pad);
    const attitude = keys.findIndex((k, i) => k === "NOUN" && keys[i + 1] === "2");
    c.key([...keys.slice(0, attitude - 3), ...SELECT_P40_KEYS]);
    c.point();
    c.seconds(45);
    expect(c.burning()).toBe(false);
    expect(c.e[E.LAST_ALARM]).toBe(0o1703);
  });

  /** Wait for ignition, then count pulses at the accelerometer until cutoff (m/s). */
  function flyToCutoff(c: ReturnType<typeof coasting>): number {
    for (let i = 0; !c.burning() && i < 5_000; i++) c.seconds(0.02);
    expect(c.burning()).toBe(true);
    let pulses = 0;
    while (c.burning() && pulses < 500) {
      c.cpu.pulseInputCounter(AgcAddr.PIPAZ, 2);
      pulses += 2;
      c.seconds(0.1);
    }
    return pulses * PULSE_MPS;
  }

  it("goes back to the coast after a burn whose PAD was keyed again during P40", () => {
    const c = coasting(TIG_SEC - 90);
    c.key(maneuverPadKeys({ ...pad, deltaVMps: 9 }));
    expect(c.word(E.SUBPHASE)).toBe(CISLUNAR_SUBPHASE.EXT_SLEW);
    c.key(maneuverPadKeys({ ...pad, deltaVMps: 5 }));
    c.point();
    expect(Math.abs(flyToCutoff(c) - 5)).toBeLessThan(0.5);
    c.seconds(1);
    expect(c.word(E.SUBPHASE)).toBe(CISLUNAR_SUBPHASE.COAST);
    expect(c.word(E.PROG_ID)).toBe(0);
    expect(c.e[E.LAST_ALARM]).toBe(0);

    // And it is ready for another
    const now = (c.e[AgcAddr.TIME2] * 16_384 + c.e[AgcAddr.TIME1]) / 100;
    c.key(maneuverPadKeys({ ...pad, deltaVMps: 3, tIgnSec: Math.ceil(now) + 60 }));
    c.point();
    expect(Math.abs(flyToCutoff(c) - 3)).toBeLessThan(0.5);
    expect(c.word(E.SUBPHASE)).toBe(CISLUNAR_SUBPHASE.COAST);
  }, 30_000);

  it("stops the engine when P30 is opened in the middle of a burn, and can burn again", () => {
    const c = coasting(TIG_SEC - 60);
    c.key(maneuverPadKeys({ ...pad, deltaVMps: 5 }));
    c.point();
    for (let i = 0; !c.burning() && i < 5_000; i++) c.seconds(0.02);
    expect(c.burning()).toBe(true);
    c.key(["VERB", "3", "7", "ENTR", "3", "0", "ENTR"]);
    c.seconds(0.2);
    expect(c.burning()).toBe(false);
    c.key(maneuverPadKeys({ ...pad, deltaVMps: 3, tIgnSec: TIG_SEC + 90 }));
    c.point();
    expect(Math.abs(flyToCutoff(c) - 3)).toBeLessThan(0.5);
    c.seconds(1);
    expect(c.word(E.SUBPHASE)).toBe(CISLUNAR_SUBPHASE.COAST);
  }, 30_000);

  it("refuses an ignition time that has passed", () => {
    const c = coasting(TIG_SEC + 60);
    c.key(maneuverPadKeys(pad));
    c.seconds(1);
    expect(c.burning()).toBe(false);
    expect(c.e[E.LAST_ALARM]).toBe(0o1703);
  });

  it("lights OPR ERR for a digit keyed before its sign", () => {
    const c = coasting(1_000);
    c.key(["VERB", "2", "5", "NOUN", "3", "3", "ENTR", "7"]);
    expect(c.word(E.DSKY_OPRERR)).toBe(1);
  });

  it("torques each platform axis by the keyed angle at the gyro rate", () => {
    const c = coasting(1_000);
    c.key(platformTorqueKeys([-1.25, 0, 3.006]));
    const turnedDeg = [0, 0, 0];
    let lastPulseSec = 0;
    for (let t = 0; t < 15; t += 0.025) {
      const pulses = c.word(AgcAddr.GYROCMD);
      if (pulses > 0) {
        const ch14 = c.cpu.getChannel(0o14);
        expect(ch14 & 0o1000).not.toBe(0);
        turnedDeg[((ch14 >> 6) & 3) - 1] += ((ch14 & 0o400 ? -1 : 1) * pulses * 360) / 2 ** 21;
        c.cpu.setInputCounter(AgcAddr.GYROCMD, 0);
        lastPulseSec = t;
      }
      c.seconds(0.025);
    }
    // One axis is already under way while the crew's last key is still settling.
    expect(turnedDeg[0]).toBeCloseTo(-1.25, 2);
    expect(turnedDeg[1]).toBe(0);
    expect(turnedDeg[2]).toBeCloseTo(3.006, 2);
    expect(lastPulseSec).toBeGreaterThan(7);
    expect(lastPulseSec).toBeLessThan(9);
    expect(c.word(E.GY_STEP)).toBe(0);
  });

  it("refuses a negative ignition time", () => {
    const c = coasting(1_000);
    const load = ["PLUS", "0", "0", "0", "0", "1", "ENTR"] as const;
    c.key(["VERB", "2", "5", "NOUN", "3", "3", "ENTR", "MINUS", ...load.slice(1), ...load]);
    c.key(load);
    expect(c.word(E.DSKY_OPRERR)).toBe(1);
    expect(c.word(E.HAVE_TIG)).toBe(0);
  });
});

describe("LUMINARY keyed burn (V25 loads, P30, P40)", () => {
  const E = FSW_ERASABLE;
  const TIG_SEC = 365_823;
  const pad: ManeuverPad = {
    kind: "MANEUVER_PAD",
    burn: "DOI",
    tIgnSec: TIG_SEC,
    deltaVMps: 21.8,
    directionEci: [1, 0, 0],
    burnSec: 21,
    gimbalDeg: [354, 70.5, 0],
    onTarget: true,
  };

  /** An LGC idling in lunar orbit with its clock at `nowSec`. */
  function orbiting(nowSec: number) {
    const cpu = new AgcCpu();
    cpu.loadRom(buildLuminaryRom());
    cpu.runClockOnly(nowSec);
    cpu.advanceMcts(2_000);
    const e = cpu.memory.erasable;
    const seconds = (s: number) => cpu.advanceMcts(Math.round((s * 256_000) / 3));
    const key = (keys: readonly DskyKey[]) => {
      for (const k of keys) {
        cpu.pressDskyKey(k);
        seconds(0.2);
      }
    };
    const point = () => {
      cpu.setInputCounter(AgcAddr.CDUX, e[E.CDUX_CMD]);
      cpu.setInputCounter(AgcAddr.CDUY, e[E.CDUY_CMD]);
      cpu.setInputCounter(AgcAddr.CDUZ, e[E.CDUZ_CMD]);
    };
    const word = (a: number) => fromAgc15(e[a]);
    const throttle = () => cpu.getChannel(0o14);
    const burning = () => (throttle() & 0o10000) !== 0;
    return { cpu, e, seconds, key, point, word, throttle, burning };
  }

  it("ignites at the keyed time and cuts off on its own accelerometer count", () => {
    const c = orbiting(TIG_SEC - 60);
    c.key(maneuverPadKeys(pad));
    expect(c.word(E.PROG_ID)).toBe(40);
    expect(c.word(E.DSKY_OPRERR)).toBe(0);
    c.point();
    while (
      c.cpu.memory.erasable[AgcAddr.TIME2] * 16_384 + c.e[AgcAddr.TIME1] <
      TIG_SEC * 100 - 50
    ) {
      expect(c.burning()).toBe(false);
      c.seconds(0.2);
    }
    c.seconds(1);
    expect(c.burning()).toBe(true);
    expect((c.throttle() & 0o7777) / 4095).toBeCloseTo(0.4, 2);

    let pulses = 0;
    while (c.burning() && pulses < 1_000) {
      c.cpu.setInputCounter(AgcAddr.PIPAZ, toAgc15(4));
      pulses += 4;
      c.seconds(0.2);
    }
    expect(Math.abs(pulses * AGC_PIPA_PULSE_MPS - pad.deltaVMps)).toBeLessThan(0.6);
    expect(c.word(E.PROG_ID)).toBe(0);
  });

  it("goes back to P00 after a burn whose PAD was keyed again during P40", () => {
    const c = orbiting(TIG_SEC - 90);
    c.key(maneuverPadKeys({ ...pad, deltaVMps: 30 }));
    expect(c.word(E.PROG_ID)).toBe(40);
    c.key(maneuverPadKeys(pad));
    c.point();
    for (let i = 0; !c.burning() && i < 1_000; i++) c.seconds(0.1);
    expect(c.burning()).toBe(true);
    c.key(["VERB", "3", "7", "ENTR", "3", "0", "ENTR"]);
    expect(c.word(E.DSKY_OPRERR)).toBe(1);
    let pulses = 0;
    while (c.burning() && pulses < 1_000) {
      c.cpu.setInputCounter(AgcAddr.PIPAZ, toAgc15(4));
      pulses += 4;
      c.seconds(0.2);
    }
    expect(Math.abs(pulses * AGC_PIPA_PULSE_MPS - pad.deltaVMps)).toBeLessThan(0.6);
    expect(c.word(E.PROG_ID)).toBe(0);
    c.key(["VERB", "3", "7", "ENTR", "3", "0", "ENTR"]);
    expect(c.word(E.DSKY_OPRERR)).toBe(0);
    expect(c.word(E.PROG_ID)).toBe(30);
  });

  it("never mistakes the low clock word turning over for the ignition time", () => {
    const turnover = 163.84;
    /** P40 selected with all data aboard, `offsetSec` after the ignition time. */
    const inP40 = (offsetSec: number) => {
      const c = orbiting(TIG_SEC + offsetSec);
      [c.e[E.EXT_TIG_HI], c.e[E.EXT_TIG_LO]] = toAgcDP(TIG_SEC * 100);
      c.e[E.EXT_VG_LO] = toAgc15(370);
      for (const flag of [E.HAVE_TIG, E.HAVE_ATT, E.HAVE_VG]) c.e[flag] = toAgc15(1);
      c.e[E.PROG_ID] = toAgc15(40);
      return c;
    };
    // The countdown is sampled every 0.2 s: slide the clock through every hundredth of that.
    for (let i = 0; i < 20; i++) {
      const early = inP40(-turnover - 0.5 + i / 100);
      const late = inP40(turnover - 0.5 + i / 100);
      for (const c of [early, late]) {
        c.seconds(1);
        expect(c.burning()).toBe(false);
      }
      expect(early.word(E.PROG_ID)).toBe(40);
      expect(late.e[E.LAST_ALARM]).toBe(0o1703);
    }
  }, 30_000);

  it("refuses P40 without the data, or after the ignition time", () => {
    const without = orbiting(TIG_SEC - 60);
    without.key(["VERB", "3", "7", "ENTR", "3", "0", "ENTR", ...SELECT_P40_KEYS]);
    without.seconds(1);
    expect(without.e[E.LAST_ALARM]).toBe(0o1703);
    const late = orbiting(TIG_SEC + 60);
    late.key(maneuverPadKeys(pad));
    late.seconds(1);
    expect(late.e[E.LAST_ALARM]).toBe(0o1703);
    expect(without.burning() || late.burning()).toBe(false);
  });

  it("takes no burn data and no landing program while idling in orbit", () => {
    for (const keys of [
      ["VERB", "2", "5", "NOUN", "3", "3", "ENTR"],
      ["VERB", "3", "7", "ENTR", "6", "3", "ENTR"],
      SELECT_P40_KEYS,
    ] as const) {
      const c = orbiting(1_000);
      c.key(keys);
      expect(c.word(E.DSKY_OPRERR)).toBe(1);
      expect(c.word(E.PROG_ID)).toBe(0);
    }
  });
});
