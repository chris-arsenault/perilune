import { describe, expect, it } from "vitest";
import { AgcAddr, AgcCpu, fromAgc15, toAgc15 } from "../agc";
import type { Quat, Vec3 } from "../contracts";
import { cduAnglesToQuat, quatConj, quatMul } from "../physics";
import { buildLuminaryRom, FSW_ERASABLE, radToCduWord } from "./index";

const DEG = Math.PI / 180;
const LSB_PER_RAD = 32_768 / (2 * Math.PI);

/** Repeatable numbers in -1..1. */
function randoms(seed: number): () => number {
  let s = seed;
  return () => {
    s = (s * 16_807) % 2_147_483_647;
    return (2 * s) / 2_147_483_647 - 1;
  };
}

/** The turn from one attitude to another about the body axes, in CDU units, for small turns. */
function bodyTurn(from: Quat, to: Quat): Vec3 {
  const [w, x, y, z] = quatMul(quatConj(from), to);
  const k = 2 * Math.sign(w) * LSB_PER_RAD;
  return [x * k, y * k, z * k];
}

describe("the LGC autopilot's errors and rates are about the ship's own axes", () => {
  const rom = buildLuminaryRom();
  const cpu = new AgcCpu();
  cpu.loadRom(rom);
  const entry = rom.sourceMap.byLabel["BODYAXES"];

  function run(program: number, now: Vec3, before: Vec3, wanted: Vec3) {
    cpu.reset(0o4000);
    const e = cpu.memory.erasable;
    e[FSW_ERASABLE.PROG_ID] = toAgc15(program);
    for (let i = 0; i < 3; i++) {
      e[AgcAddr.CDUX + i] = radToCduWord(now[i]);
      e[FSW_ERASABLE.CDUX_PREV + i] = radToCduWord(before[i]);
      e[FSW_ERASABLE.CDUX_CMD + i] = radToCduWord(wanted[i]);
    }
    cpu.memory.fb = (entry >>> 10) << 10;
    cpu.memory.z = 0o2000 | (entry & 0o1777);
    cpu.memory.q = 0o7770;
    for (let i = 0; i < 1000 && cpu.memory.z !== 0o7770; i++) cpu.stepInstruction();
    expect(cpu.memory.z).toBe(0o7770);
    const read = (addr: number): Vec3 => [
      fromAgc15(e[addr]),
      fromAgc15(e[addr + 1]),
      fromAgc15(e[addr + 2]),
    ];
    return {
      error: read(FSW_ERASABLE.DAP_ERR_X),
      rate: read(FSW_ERASABLE.DAP_RATE_X),
      left: fromAgc15(e[FSW_ERASABLE.ATT_OFF]),
    };
  }

  it("agrees with the geometry at any gimbal angles", () => {
    const next = randoms(11);
    for (let n = 0; n < 300; n++) {
      const now: Vec3 = [next() * 180 * DEG, next() * 180 * DEG, next() * 85 * DEG];
      const near = (deg: number): Vec3 => [
        now[0] + next() * deg * DEG,
        now[1] + next() * deg * DEG,
        now[2] + next() * deg * DEG,
      ];
      const before = near(0.5);
      const wanted = near(1.5);
      const at = cduAnglesToQuat(now);
      const { error, rate } = run(40, now, before, wanted);
      const trueError = bodyTurn(at, cduAnglesToQuat(wanted));
      const trueRate = bodyTurn(cduAnglesToQuat(before), at);
      for (let i = 0; i < 3; i++) {
        // Rounding of the angles, and what a turn of 1.5 degrees curves by
        expect(Math.abs(error[i] - trueError[i])).toBeLessThan(8);
        expect(Math.abs(rate[i] - trueRate[i])).toBeLessThan(4);
      }
    }
  });

  it("cuts the error of a long turn before powered flight only, and still knows what is left", () => {
    const wanted: Vec3 = [0, 90 * DEG, 0];
    const orbit = run(40, [0, 0, 0], [0, 0, 0], wanted);
    expect(orbit.error[1]).toBeLessThan(250);
    expect(orbit.left).toBe(8192);
    expect(run(64, [0, 0, 0], [0, 0, 0], wanted).error[1]).toBeGreaterThan(4000);
  });

  it("takes a gimbal exactly 180 degrees off as the largest error, not as none", () => {
    for (const axis of [0, 1, 2]) {
      for (const from of [0, -180, 45]) {
        const only = (deg: number): Vec3 => [
          axis === 0 ? deg * DEG : 0,
          axis === 1 ? deg * DEG : 0,
          axis === 2 ? deg * DEG : 0,
        ];
        const now = only(from);
        const wanted = only(from + 180);
        const slow = run(40, now, now, wanted);
        expect(slow.left, `gimbal ${axis} from ${from}`).toBe(16_383);
        expect(Math.hypot(...slow.error), `gimbal ${axis} from ${from}`).toBeGreaterThan(198 - 5);
        expect(Math.hypot(...run(64, now, now, wanted).error)).toBeGreaterThan(4_090);
      }
    }
  });
});
