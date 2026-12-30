import { describe, expect, it } from "vitest";
import { AgcAddr, AgcCpu, fromAgc15 } from "../agc";
import type { AgcRomImage, DskyKey, ManeuverPad, Vec3 } from "../contracts";
import { ignitionTimeKeys, maneuverPadKeys, platformTorqueKeys } from "../crew";
import { buildColossusCislunarRom, CISLUNAR_ERASABLE } from "./colossusCislunarSource";
import { buildLuminaryRom, cduWordToRad, FSW_ERASABLE } from "./luminarySource";

const NOW_SEC = 1_000;
const PAD: ManeuverPad = {
  kind: "MANEUVER_PAD",
  burn: "MCC5",
  tIgnSec: 5_000,
  deltaVMps: 21.8,
  directionEci: [1, 0, 0],
  burnSec: 21,
  gimbalDeg: [354, 70.5, 12],
  onTarget: true,
};
const keysOf = (text: string) => text.split(" ") as DskyKey[];
const P30_KEYS = keysOf("VERB 3 7 ENTR 3 0 ENTR");
const OPEN_ATTITUDE_KEYS = keysOf("VERB 2 5 NOUN 2 2 ENTR");

const COMPUTERS = [
  { name: "CMC", rom: buildColossusCislunarRom, E: CISLUNAR_ERASABLE },
  { name: "LGC", rom: buildLuminaryRom, E: FSW_ERASABLE },
] as const;
type Computer = (typeof COMPUTERS)[number];

/** A coasting computer with a keyboard. */
function computer(rom: () => AgcRomImage) {
  const cpu = new AgcCpu();
  cpu.loadRom(rom());
  cpu.runClockOnly(NOW_SEC);
  cpu.advanceMcts(2_000);
  const e = cpu.memory.erasable;
  const seconds = (s: number) => cpu.advanceMcts(Math.round((s * 256_000) / 3));
  const key = (keys: readonly DskyKey[]) => {
    for (const k of keys) {
      cpu.pressDskyKey(k);
      seconds(0.025);
      if (k === "PRO") cpu.releaseDskyProceed();
      seconds(0.025);
    }
  };
  /** The display, once it has caught up. */
  const dsky = () => {
    seconds(0.25);
    return cpu.snapshot().dsky;
  };
  return { cpu, e, seconds, key, dsky, word: (a: number) => fromAgc15(e[a]) };
}

const tigCs = ({ word }: ReturnType<typeof computer>, { E }: Computer) =>
  word(E.EXT_TIG_HI) * 16_384 + word(E.EXT_TIG_LO);
const anglesDeg = ({ e }: ReturnType<typeof computer>, { E }: Computer) =>
  [E.EXT_CDUX, E.EXT_CDUY, E.EXT_CDUZ].map((a) =>
    Math.round((((cduWordToRad(e[a]) * 180) / Math.PI + 360) % 360) * 10)
  );

describe.each(COMPUTERS)("$name: a PAD entry broken off", (which) => {
  const { rom, E } = which;
  const pad = maneuverPadKeys(PAD);
  /** After the first `n` keys of the PAD, do `then` and tell which `n` go wrong. */
  const wrongAfter = (
    wrong: (c: ReturnType<typeof computer>) => boolean,
    then: readonly DskyKey[]
  ): number[] =>
    [...pad.keys(), pad.length].filter((n) => {
      const c = computer(rom);
      c.key(pad.slice(0, n));
      c.key(then);
      return wrong(c);
    });

  it("takes the next program change, wherever it was broken off", () => {
    expect(
      wrongAfter(
        (c) => c.word(E.PROG_ID) !== 0 || c.dsky().lamps.oprErr,
        [...keysOf("VERB 3 7 ENTR 0 0 ENTR")]
      )
    ).toEqual([]);
  }, 120_000);

  it("takes the next load, wherever it was broken off", () => {
    const tIgnSec = 7_322.5;
    expect(
      wrongAfter(
        (c) => tigCs(c, which) !== tIgnSec * 100 || !c.e[E.HAVE_TIG] || c.e[E.KEY_MODE] !== 0,
        ignitionTimeKeys(tIgnSec)
      )
    ).toEqual([]);
  }, 120_000);

  it("takes the next V42, wherever it was broken off", () => {
    const wrong = (c: ReturnType<typeof computer>) => {
      if (which.name === "CMC") {
        // Nothing about Y, so it is on its way about Z, with X still to come
        c.seconds(0.2);
        const { GY_STEP, GTZ_LO, GYX_HI, GYX_LO } = CISLUNAR_ERASABLE;
        const x = c.word(GYX_HI) * 16_384 + c.word(GYX_LO);
        return (
          c.word(GY_STEP) !== 2 || Math.abs(c.word(GTZ_LO) - 11_651) > 2 || Math.abs(x - 17_476) > 2
        );
      }
      // The LGC has no V42: it is one more display, which must come up
      return c.dsky().verb !== "42" || c.word(E.KEY_MODE) !== 0;
    };
    const keys = which.name === "CMC" ? platformTorqueKeys([3, 0, -2]) : keysOf("VERB 4 2 ENTR");
    expect(wrongAfter(wrong, keys)).toEqual([]);
  }, 120_000);

  it.each(["VERB", "NOUN", "KEY_REL", "PRO"] as const)(
    "%s ends a load at any point, and its noun is not taken",
    (ender) => {
      const values = keysOf("PLUS 1 2 0 0 0 ENTR PLUS 0 3 4 5 6 ENTR PLUS 0 0 1 0 0");
      for (let n = 0; n <= values.length; n++) {
        const c = computer(rom);
        c.key([...P30_KEYS, ...OPEN_ATTITUDE_KEYS, ...values.slice(0, n), ender]);
        expect([n, c.word(E.HAVE_ATT), c.dsky().verbNounFlash]).toEqual([n, 0, false]);
        expect([n, c.dsky().lamps.oprErr]).toEqual([n, false]);
        expect([n, c.word(E.DSKY_R1H), c.word(E.DSKY_R2H), c.word(E.DSKY_R3H)]).toEqual([
          ...[n, 0, 0, 0],
        ]);
        // What is left of the data goes nowhere
        c.key([...values.slice(n), "ENTR"]);
        expect([n, c.word(E.HAVE_ATT)]).toEqual([n, 0]);
        expect([n, ...anglesDeg(c, which)]).toEqual([n, 0, 0, 0]);
        c.key(ignitionTimeKeys(PAD.tIgnSec));
        expect([n, tigCs(c, which)]).toEqual([n, PAD.tIgnSec * 100]);
      }
    },
    120_000
  );

  it("starts the load over when NOUN is pressed: VERB 25 is still up", () => {
    const c = computer(rom);
    c.key([...P30_KEYS, ...OPEN_ATTITUDE_KEYS, ...keysOf("PLUS 1 2 NOUN 2 2 ENTR")]);
    c.key(keysOf("PLUS 0 1 0 0 0 ENTR PLUS 0 2 0 0 0 ENTR PLUS 0 3 0 0 0 ENTR"));
    expect(c.word(E.HAVE_ATT)).toBe(1);
    expect(anglesDeg(c, which).sort((a, b) => a - b)).toEqual([100, 200, 300]);
  });

  it("KEY REL gives the display back to what was watched", () => {
    const c = computer(rom);
    c.key([...keysOf("VERB 1 6 NOUN 4 0 ENTR"), ...P30_KEYS, ...OPEN_ATTITUDE_KEYS]);
    expect(c.dsky().verb).toBe("25");
    c.key(keysOf("PLUS 1 KEY_REL"));
    expect([c.dsky().verb, c.dsky().noun]).toEqual(["16", "40"]);
  });

  it("CLR, RSET and an ENTR too early leave the load open", () => {
    const c = computer(rom);
    c.key([...P30_KEYS, ...OPEN_ATTITUDE_KEYS]);
    c.key(keysOf("ENTR"));
    expect([c.dsky().lamps.oprErr, c.word(E.LD_IDX)]).toEqual([true, 0]);
    c.key(keysOf("RSET"));
    expect([c.dsky().lamps.oprErr, c.dsky().verb]).toEqual([false, "25"]);
    c.key(keysOf("PLUS 0 9 9 ENTR"));
    expect([c.dsky().lamps.oprErr, c.word(E.LD_IDX)]).toEqual([true, 0]);
    c.key(keysOf("CLR PLUS 0 1 RSET 0 0 0 ENTR"));
    expect([c.dsky().lamps.oprErr, c.word(E.LD_IDX)]).toEqual([false, 1]);
    c.key(keysOf("PLUS 0 2 0 0 0 ENTR PLUS 0 3 0 0 0 ENTR"));
    expect(c.word(E.HAVE_ATT)).toBe(1);
    expect(anglesDeg(c, which).sort((a, b) => a - b)).toEqual([100, 200, 300]);
  });

  it.each(["KEY_REL", "RSET"] as const)("%s puts out an alarm that came up in a load", (k) => {
    const c = computer(rom);
    c.key([...P30_KEYS, ...OPEN_ATTITUDE_KEYS, ...keysOf("PLUS 1 2")]);
    c.e[E.LAST_ALARM] = 0o1703;
    c.key([k]);
    expect([c.e[E.LAST_ALARM], c.word(E.KEY_MODE)]).toEqual([0, 0]);
  });
});

it("V16 N93 shows the platform angles loaded, then how far V42 has turned it", () => {
  const E = CISLUNAR_ERASABLE;
  const c = computer(buildColossusCislunarRom);
  const drained = (s: number) => {
    for (let t = 0; t < s; t += 0.025) {
      c.cpu.setInputCounter(AgcAddr.GYROCMD, 0);
      c.seconds(0.025);
    }
  };
  const shown = () => ([E.DSKY_R1, E.DSKY_R2, E.DSKY_R3] as const).map((a) => c.word(a) / 100);
  c.key(keysOf("VERB 1 6 NOUN 9 3 ENTR"));
  expect(shown().map(Math.abs)).toEqual([0, 0, 0]);
  const load = platformTorqueKeys([-52.347, 1.1, 3.006]);
  c.key(load.slice(0, -4));
  drained(1);
  [-52.35, 1.1, 3.01].forEach((deg, i) =>
    expect(Math.abs(shown()[i] - deg)).toBeLessThanOrEqual(0.02)
  );
  c.key(load.slice(-4));
  drained(5);
  expect(Math.abs(shown()[0])).toBe(0); // X comes last
  drained(15);
  const [x, y, z] = shown();
  expect(x).toBeLessThan(-3);
  expect(x).toBeGreaterThan(-9);
  expect(Math.abs(y - 1.1)).toBeLessThanOrEqual(0.02);
  expect(Math.abs(z - 3.006)).toBeLessThanOrEqual(0.02);
  drained(90);
  expect(Math.abs(shown()[0] + 52.347)).toBeLessThanOrEqual(0.02);
  // The next load has its own signs, and shows in place of the last turn
  c.key(platformTorqueKeys([1, -1, 0]).slice(0, -4));
  drained(1);
  expect(Math.abs(shown()[0] - 1)).toBeLessThanOrEqual(0.02);
  expect(Math.abs(shown()[1] + 1)).toBeLessThanOrEqual(0.02);
  expect(Math.abs(shown()[2])).toBe(0);
  c.key(keysOf("VERB 4 2 ENTR"));
  drained(10);
  expect(Math.abs(shown()[0] - 1)).toBeLessThanOrEqual(0.02);
  expect(Math.abs(shown()[1] + 1)).toBeLessThanOrEqual(0.02);
  // A V42 with nothing loaded turns nothing
  c.key(keysOf("VERB 4 2 ENTR"));
  drained(1);
  expect(c.word(E.GY_STEP)).toBe(0);
  expect(shown().map(Math.abs)).toEqual([0, 0, 0]);
}, 30_000);

it("V16 N93 keeps the signs of a turn whatever is loaded during it or after it", () => {
  const E = CISLUNAR_ERASABLE;
  const c = computer(buildColossusCislunarRom);
  const drained = (s: number) => {
    for (let t = 0; t < s; t += 0.025) {
      c.cpu.setInputCounter(AgcAddr.GYROCMD, 0);
      c.seconds(0.025);
    }
  };
  const load = (deg: Vec3) => c.key(platformTorqueKeys(deg).slice(0, -4));
  const expectShown = (deg: readonly number[]) =>
    ([E.DSKY_R1, E.DSKY_R2, E.DSKY_R3] as const).forEach((a, i) =>
      expect(Math.abs(c.word(a) / 100 - deg[i])).toBeLessThanOrEqual(0.02)
    );
  c.key(keysOf("VERB 1 6 NOUN 9 3 ENTR"));
  c.key(platformTorqueKeys([-2, -1, 1.5]));
  drained(20);
  expectShown([-2, -1, 1.5]);
  load([0, 0, 0]);
  drained(1);
  expectShown([-2, -1, 1.5]);

  // While X, the last axis, is turning
  c.key(platformTorqueKeys([-30, -1, 1.5]));
  while (c.word(E.GY_STEP) !== 3) drained(0.1);
  load([5, 4, -3]);
  drained(1);
  expect(c.word(E.GY_STEP)).toBe(3);
  expect(c.word(E.DSKY_R1)).toBeLessThan(0);
  expect(Math.abs(c.word(E.DSKY_R2) / 100 + 1)).toBeLessThanOrEqual(0.02);
  expect(Math.abs(c.word(E.DSKY_R3) / 100 - 1.5)).toBeLessThanOrEqual(0.02);
}, 30_000);
