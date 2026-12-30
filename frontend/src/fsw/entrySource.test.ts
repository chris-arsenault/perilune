import { describe, expect, it } from "vitest";
import { AgcAddr, AgcCpu, fromAgc15, fromAgcDP, toAgc15, toAgcDP } from "../agc";
import { AgcChannelIds, EARTH_RADIUS } from "../contracts";
import { ENTRY_BANKS, ENTRY_ERASABLE } from "./entrySource";
import { ENTRY_COS_BANK, ENTRY_REFERENCE_ROWS } from "./entryReferenceTable";
import { encodeStateUplink, UPLINK_STATE_WORDS } from "./stateUplink";
import {
  buildColossusCislunarRom,
  CISLUNAR_ERASABLE,
  CISLUNAR_MODE_BITS,
  CISLUNAR_SUBPHASE,
} from "./colossusCislunarSource";
import { returnCheckpoint } from "../mission-control";
import { buildEntryReference } from "../physics";

describe("Colossus entry programs", () => {
  it("carries the reference trajectory that the capsule model gives", () => {
    const { positionM, velocityMps } = returnCheckpoint("ENTRY_INTERFACE");
    const { cosBank, nodes } = buildEntryReference({ positionM, velocityMps });
    expect(ENTRY_COS_BANK).toBeCloseTo(cosBank, 3);
    expect(ENTRY_REFERENCE_ROWS).toHaveLength(nodes.length);
    nodes.forEach((node, i) => {
      const row = Object.values(node);
      ENTRY_REFERENCE_ROWS[i].forEach((stored, column) => {
        const closeness = Math.abs(stored - row[column]) / Math.max(1, Math.abs(row[column]));
        expect(closeness, `row ${i}, column ${column}`).toBeLessThan(0.02);
      });
    });
  });

  it("keeps to its own erasable memory and fixed banks", () => {
    const taken = new Set<number>(Object.values(CISLUNAR_ERASABLE));
    for (const [name, address] of Object.entries(ENTRY_ERASABLE)) {
      expect(taken.has(address), name).toBe(false);
      expect(address).toBeGreaterThanOrEqual(0o1000);
      expect(address).toBeLessThan(0o1400);
    }
    const { byLabel } = buildColossusCislunarRom().sourceMap;
    for (const [label, bank] of Object.entries(ENTRY_BANKS)) {
      expect(byLabel[label] >>> 10, label).toBe(bank);
    }
  });

  it("keeps its shared routines in the free end of bank 02", () => {
    // Launch programs have bank 03 from 0o6200 and banks 0o20 to 0o23.
    const { sourceMap } = buildColossusCislunarRom();
    for (const label of ["ENTRYJOB_ENTRY", "ISR_UP", "EQ_MUL", "EQ_SQR", "EQ_PWR"]) {
      expect(sourceMap.byLabel[label], label).toBeGreaterThanOrEqual(0o5000);
      expect(sourceMap.byLabel[label], label).toBeLessThan(0o6000);
    }
  });

  it("sends a state vector as triply coded characters", () => {
    const unit = [0, 0, 1] as const;
    const words = encodeStateUplink({
      kind: "CMC_STATE_UPLINK",
      timeSec: 700_000,
      positionM: [6_500_000, -1, 0],
      velocityMps: [-11_000, 0, 5],
      landingPointUnit: unit,
      poleUnit: unit,
    });
    expect(words).toHaveLength(4 + UPLINK_STATE_WORDS * 6 + 4);
    for (const word of words) {
      const code = word & 0o37;
      expect(word >>> 10).toBe(code);
      expect((word >>> 5) & 0o37).toBe(~code & 0o37);
    }
  });

  const runColossusRoutine = (cpu: AgcCpu, label: string, maxSteps = 5_000): number => {
    const rom = buildColossusCislunarRom();
    const entry = rom.sourceMap.byLabel[label];
    expect(entry, label).toBeDefined();
    cpu.memory.fb = (entry >>> 10) << 10;
    cpu.memory.z = entry >= 0o4000 && entry < 0o10000 ? entry : 0o2000 | (entry & 0o1777);
    cpu.memory.q = 0o7770;
    let steps = 0;
    for (; steps < maxSteps && cpu.memory.z !== 0o7770; steps++) cpu.stepInstruction();
    expect(cpu.memory.z, `${label} did not return`).toBe(0o7770);
    return steps;
  };

  const putDP = (e: Uint16Array, addr: number, value: number, scale: number): void => {
    const [hi, lo] = toAgcDP(Math.round((value / 2 ** scale) * 2 ** 28));
    e[addr] = hi;
    e[addr + 1] = lo;
  };

  const getDP = (e: Uint16Array, addr: number, scale: number): number =>
    (fromAgcDP(e[addr], e[addr + 1]) / 2 ** 28) * 2 ** scale;

  it("treats P65 (ENTRY_LOFT) as entry passive mode in CDAP without running SM RCS or clobbering state", () => {
    const rom = buildColossusCislunarRom();
    const cpu = new AgcCpu();
    cpu.loadRom(rom);
    const e = cpu.memory.erasable;

    for (const modeBits of [0, 1 << CISLUNAR_MODE_BITS.MODE_SHIFT]) {
      cpu.reset(0o4000);
      // PGNS_AUTO (mode 0) or ATT_HOLD (mode 1), CM separated (active-low bit 0 = 0)
      const ch30 =
        (0o77777 & ~CISLUNAR_MODE_BITS.MODE_MASK & ~CISLUNAR_MODE_BITS.CM_SM_SEPARATED) | modeBits;
      cpu.setExternalChannel(AgcChannelIds.CHAN_MODE_FLAGS, ch30);
      e[CISLUNAR_ERASABLE.SUBPHASE] = toAgc15(CISLUNAR_SUBPHASE.ENTRY_LOFT);
      e[CISLUNAR_ERASABLE.DAP_INIT_OK] = toAgc15(1);
      e[ENTRY_ERASABLE.EN_SEP] = toAgc15(1);
      e[CISLUNAR_ERASABLE.DAP_ERR_X] = toAgc15(800);
      e[CISLUNAR_ERASABLE.DAP_ERR_Y] = toAgc15(-900);
      e[CISLUNAR_ERASABLE.DAP_ERR_Z] = toAgc15(700);
      e[CISLUNAR_ERASABLE.DAP_RATE_X] = toAgc15(20);
      e[CISLUNAR_ERASABLE.DAP_RATE_Y] = toAgc15(-20);
      e[CISLUNAR_ERASABLE.DAP_RATE_Z] = toAgc15(15);
      e[CISLUNAR_ERASABLE.CDUX_CMD] = toAgc15(1234);
      e[CISLUNAR_ERASABLE.GIMB_P_ACC] = toAgc15(77);
      e[CISLUNAR_ERASABLE.GIMB_Y_ACC] = toAgc15(-55);
      // Deflect RHC during ATT_HOLD to ensure CD_HOLD_LATER does not misroute P65 to CD_CREW
      e[AgcAddr.P_RHC] = toAgc15(500);
      e[AgcAddr.Q_RHC] = toAgc15(-500);
      e[AgcAddr.R_RHC] = toAgc15(500);

      runColossusRoutine(cpu, "CDAP_ENTRY");

      expect(fromAgc15(e[CISLUNAR_ERASABLE.RCS_P_INT])).toBe(0);
      expect(fromAgc15(e[CISLUNAR_ERASABLE.RCS_Y_INT])).toBe(0);
      expect(fromAgc15(e[CISLUNAR_ERASABLE.RCS_R_INT])).toBe(0);
      expect(fromAgc15(e[CISLUNAR_ERASABLE.DAP_FIRE_X])).toBe(0);
      expect(fromAgc15(e[CISLUNAR_ERASABLE.DAP_FIRE_Y])).toBe(0);
      expect(fromAgc15(e[CISLUNAR_ERASABLE.DAP_FIRE_Z])).toBe(0);
      expect(fromAgc15(e[CISLUNAR_ERASABLE.CDUX_CMD])).toBe(1234);
      expect(fromAgc15(e[CISLUNAR_ERASABLE.GIMB_P_ACC])).toBe(77);
      expect(fromAgc15(e[CISLUNAR_ERASABLE.GIMB_Y_ACC])).toBe(-55);
    }
  });

  it("clamps EN_NAV5 interpolation fraction before EQ_DIV at Entry Interface and below table speeds", () => {
    const rom = buildColossusCislunarRom();
    const cpu = new AgcCpu();
    cpu.loadRom(rom);
    const e = cpu.memory.erasable;
    const topRow = ENTRY_REFERENCE_ROWS[0];
    const bottomRow = ENTRY_REFERENCE_ROWS[ENTRY_REFERENCE_ROWS.length - 1];

    // Above top speed (Entry Interface 11,002 m/s and 12,500 m/s): must clamp to top row without DV overflow
    for (const speedMps of [11_002, 12_500]) {
      cpu.reset(0o4000);
      putDP(e, ENTRY_ERASABLE.EN_SPD, speedMps, 14);
      runColossusRoutine(cpu, "EN_NAV5");
      expect(getDP(e, ENTRY_ERASABLE.EN_FRAC, 2)).toBeCloseTo(1.0, 5);
      expect(getDP(e, ENTRY_ERASABLE.EN_XR, 24)).toBeCloseTo(topRow[3], -1);
      expect(getDP(e, ENTRY_ERASABLE.EN_XD, 8)).toBeCloseTo(topRow[1], 2);
    }

    // Below bottom speed (100 m/s and 0 m/s): must clamp to bottom row without DV overflow
    for (const speedMps of [100, 0]) {
      cpu.reset(0o4000);
      putDP(e, ENTRY_ERASABLE.EN_SPD, speedMps, 14);
      runColossusRoutine(cpu, "EN_NAV5");
      expect(getDP(e, ENTRY_ERASABLE.EN_FRAC, 2)).toBeCloseTo(0.0, 5);
      expect(getDP(e, ENTRY_ERASABLE.EN_XR, 24)).toBeCloseTo(bottomRow[3], -1);
      expect(getDP(e, ENTRY_ERASABLE.EN_XD, 8)).toBeCloseTo(bottomRow[1], 2);
    }
  });

  it("guards EN_NAV3 drag division when speed or dt is near zero (splashdown)", () => {
    const rom = buildColossusCislunarRom();
    const cpu = new AgcCpu();
    cpu.loadRom(rom);
    const e = cpu.memory.erasable;

    const runNav3 = (vx: number, dt: number, dx: number): { speed: number; drag: number } => {
      cpu.reset(0o4000);
      // Pole along +Z, R along +Z -> wind = POLE x R = 0 so W = V exactly
      putDP(e, ENTRY_ERASABLE.UL_PZ, 1, 1);
      putDP(e, ENTRY_ERASABLE.EN_RZ, EARTH_RADIUS, 24);
      putDP(e, ENTRY_ERASABLE.EN_UZ, 1, 1);
      putDP(e, ENTRY_ERASABLE.EN_VX, vx, 14);
      putDP(e, ENTRY_ERASABLE.EN_DT, dt, 3);
      putDP(e, ENTRY_ERASABLE.EN_DX, dx, 10);
      putDP(e, ENTRY_ERASABLE.EN_DRAG, 42, 8); // Sentinel that must be zeroed when guarded
      runColossusRoutine(cpu, "EN_NAV3");
      return {
        speed: getDP(e, ENTRY_ERASABLE.EN_SPD, 14),
        drag: getDP(e, ENTRY_ERASABLE.EN_DRAG, 8),
      };
    };

    // Splashdown (speed = 0), tiny residual speed (0.2 m/s), and zero dt must cleanly yield drag = 0
    expect(runNav3(0, 1.0, -9.8)).toEqual({ speed: 0, drag: 0 });
    expect(runNav3(0.2, 1.0, -9.8).drag).toBe(0);
    expect(runNav3(500, 0, -9.8).drag).toBe(0);

    // Normal entry speed must still compute accurate drag: -(dx * vx) / (vx * dt) = 20 m/s^2
    const active = runNav3(5_000, 1.0, -20);
    expect(active.speed).toBeCloseTo(5_000, 0);
    expect(active.drag).toBeCloseTo(20, 1);
  });

  it("gates ED_ENTRY behind EN_SEP before running trig and DCM math", () => {
    const rom = buildColossusCislunarRom();
    const cpu = new AgcCpu();
    cpu.loadRom(rom);
    const e = cpu.memory.erasable;

    cpu.reset(0o4000);
    e[ENTRY_ERASABLE.EN_SEP] = 0;
    e[AgcAddr.CDUX] = 4_000;
    e[AgcAddr.CDUY] = 6_000;
    e[AgcAddr.CDUZ] = 2_000;
    e[ENTRY_ERASABLE.ED_BXX] = toAgc15(1234);
    const gatedSteps = runColossusRoutine(cpu, "ED_ENTRY");
    expect(gatedSteps).toBeLessThan(15);
    expect(fromAgc15(e[ENTRY_ERASABLE.ED_BXX])).toBe(1234);

    // Once separated, ED_ENTRY runs full trig/DCM and updates ED_BXX
    e[ENTRY_ERASABLE.EN_SEP] = toAgc15(1);
    const activeSteps = runColossusRoutine(cpu, "ED_ENTRY");
    expect(activeSteps).toBeGreaterThan(200);
    expect(fromAgc15(e[ENTRY_ERASABLE.ED_BXX])).not.toBe(1234);
  });
});
