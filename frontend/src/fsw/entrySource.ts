/**
 * Entry programs of the command module computer: `P61` to `P67`.
 *
 * - Bank 30: 10 Hz bookkeeping and average-G integration in platform axes.
 * - Bank 31: speed, altitude rate, drag, range to go and crossrange from that navigation.
 * - Bank 32: the bank command, and the attitude that puts the lift vector there.
 * - Bank 33: the reference trajectory table and its interpolation.
 * - Bank 34: the entry autopilot, from the gimbal angles to the twelve command module jets.
 * - Bank 35: the uplink receiver (`UPRUPT`).
 * - Bank 36: loading the state vector, and gravity with the Earth's oblateness.
 *
 * The CMC learns its position from one uplinked state vector and from then on only from the
 * accelerometer pulses and its clock. One second of work is cut into ten slices so that no servicer
 * pass overruns its 0.1 s. After the pull-out the bank angle comes from comparing the range to go
 * with the range the reference trajectory would still cover, as Apollo's `P67` did. `P65` flies the
 * loft with that same law. There is no `P66`: drag never falls low enough on the planned entry to need
 * a ballistic phase.
 */

import {
  EARTH_J2,
  EARTH_MU,
  EARTH_OMEGA,
  EARTH_RADIUS,
  AGC_PIPA_PULSE_MPS,
  CM_REENTRY_SPEC,
  STANDARD_G0,
} from "../contracts";
import {
  EQUATION_CELLS,
  EquationBank,
  at,
  cell,
  cross,
  dot,
  minus,
  num,
  over,
  root,
  sum,
  times,
  vector,
  type Expr,
  type Vec,
} from "./dpEquations";
import { ENTRY_COS_BANK, ENTRY_REFERENCE_ROWS } from "./entryReferenceTable";
import { UPLINK_STATE_WORDS } from "./stateUplink";

const ERASABLE_START = 0o1000;
const ERASABLE_END = 0o1400;

const xyz = (name: string, words: number): [string, number][] =>
  ["X", "Y", "Z"].map((axis) => [`${name}${axis}`, words]);

/** Entry erasable, unswitched bank E2. */
const CELLS: readonly (readonly [string, number])[] = [
  ...EQUATION_CELLS,
  // Uplink receiver
  ["UL_MODE", 1],
  ["UL_ACC", 1],
  ["UL_IDX", 1],
  ["UL_DIG", 1], // Digits so far in this word
  ["UL_READY", 1],
  ["UL_T", 2],
  ...xyz("UL_R", 2),
  ...xyz("UL_V", 2),
  ...xyz("UL_S", 2),
  ...xyz("UL_P", 2),
  // Sequencing
  ["EN_RET", 1],
  ["EN_RETJ", 1],
  ["EN_STATE", 1], // 0 no state vector, 3 just loaded, 1 waiting for its time, 2 navigating
  ["EN_STEP", 1],
  ["EN_SEP", 1], // 1 once the command module flies alone
  ["EN_ALARM", 1], // Passes without a state vector
  ["EN_PHASE", 1], // 0 before 0.05 g, 1 first dive, 2 following the reference
  ["EN_AIM", 1], // 1 once the autopilot has an attitude to hold
  ["EN_SHALLOW", 1],
  ["EN_SIDE", 1], // +1 bank right, -1 bank left
  ["EN_ROW", 1],
  // Navigation
  ["EN_NOW", 2],
  ["EN_LAST", 2],
  ["EN_DT", 2],
  ...xyz("EN_A", 1), // Accelerometer pulses since the last step
  ...xyz("EN_D", 2),
  ...xyz("EN_R", 2),
  ...xyz("EN_V", 2),
  ...xyz("EN_G", 2),
  ...xyz("EN_U", 2),
  ...xyz("EN_T", 2),
  ...xyz("EN_E", 2),
  ...xyz("EN_N", 2),
  ["EN_RR", 2],
  ["EN_RM", 2],
  // Entry quantities
  ...xyz("EN_W", 2),
  ...xyz("EN_C", 2),
  ["EN_SPD", 2],
  ["EN_RDOT", 2],
  ["EN_DRAG", 2],
  ["EN_DOWN", 2],
  ["EN_CROSS", 2],
  ["EN_COSB", 2],
  ["EN_SINB", 2],
  ["EN_T1", 2],
  ["EN_T2", 2],
  ["EN_T3", 2],
  ...xyz("EN_Q", 2),
  // Reference values at the present speed
  ["EN_FRAC", 2],
  ["EN_HI", 2],
  ["EN_LO", 2],
  ["EN_XD", 2],
  ["EN_XH", 2],
  ["EN_XR", 2],
  ["EN_X1", 2],
  ["EN_X2", 2],
  ["EN_X3", 2],
  // Displays
  ["EN_SHOWG", 1],
  ["EN_SHOWV", 1],
  ["EN_SHOWR", 1],
  ["EN_SHOWH", 1],
  ["EN_SHOWK", 1],
  // Autopilot
  ...xyz("ED_Z", 1), // Wanted body Z and X axes
  ...xyz("ED_X", 1),
  ...xyz("ED_BX", 1), // Body axes in platform axes, now and one pass ago
  ...xyz("ED_BY", 1),
  ...xyz("ED_BZ", 1),
  ...xyz("ED_PX", 1),
  ...xyz("ED_PY", 1),
  ...xyz("ED_PZ", 1),
  ...xyz("ED_S", 1),
  ...xyz("ED_C", 1),
  ["ED_ACC", 2],
  ["ED_PHI", 1],
  ["ED_RATE", 1],
  ["ED_RZ", 1],
  ["ED_LIM", 1],
  ["ED_BAND", 1],
  ["ED_OUT", 1],
  ["ED_TMP", 1],
  ["ED_RET", 1],
  ["ED_RETS", 1],
];

/** Address of every entry cell. */
export const ENTRY_ERASABLE: Readonly<Record<string, number>> = (() => {
  const map: Record<string, number> = {};
  let next = ERASABLE_START;
  for (const [name, words] of CELLS) {
    map[name] = next;
    next += words;
  }
  if (next > ERASABLE_END) throw new Error(`Entry erasable overflows E2 by ${next - ERASABLE_END}`);
  return map;
})();

/** Subphase codes the entry programs step through on their own. */
const SUBPHASE = { P61: 10, P62: 11, P63: 12, P64: 13, P67: 14, P65: 18 } as const;

const R = vector("EN_R", 24);
const V = vector("EN_V", 14);
const G = vector("EN_G", 5);
const U = vector("EN_U", 1);
const T = vector("EN_T", 1);
const D = vector("EN_D", 10);
const POLE = vector("UL_P", 1);
const W = vector("EN_W", 14); // Earth-relative velocity
const C = vector("EN_C", 1); // Unit vector to the right of the track
const Q = vector("EN_Q", 15);
const NOW = cell("EN_NOW", 28);
const DT = cell("EN_DT", 3);
const SPEED = cell("EN_SPD", 14);
const RDOT = cell("EN_RDOT", 14);
const DRAG = cell("EN_DRAG", 8);
const DOWN = cell("EN_DOWN", 24);
const CROSS = cell("EN_CROSS", 24);
const COS_BANK = cell("EN_COSB", 1);
const SIN_BANK = cell("EN_SINB", 1);

/** Half of a cell, by reading it one power of two smaller. */
const half = (e: Expr): Expr => ({ ...e, scale: e.scale - 1 });
const vec = (f: (i: 0 | 1 | 2) => Expr): Vec => [f(0), f(1), f(2)];

function slice(bank: EquationBank, name: string, write: (bank: EquationBank) => void): void {
  bank.raw(`${name}:\n        QXCH    EN_RET`);
  write(bank);
  bank.raw(`${name}X:\n        QXCH    EN_RET\n        RETURN`);
}

// ---------------------------------------------------------------------------
// Bank 30: navigation
// ---------------------------------------------------------------------------

const DT_LIMIT_CS = 500;

function gravity(bank: EquationBank): void {
  const rr = cell("EN_RR", 48);
  const rm = cell("EN_RM", 24);
  const g = cell("EN_T1", 5);
  const k = cell("EN_T2", -8);
  const s = cell("EN_T3", 1);
  const polar = cell("EN_HI", 5);
  bank
    .set(rr, dot(48, R, R))
    .set(rm, root(rr))
    .setVector(
      U,
      vec((i) => over(R[i], rm, 1))
    )
    .set(g, over(num(EARTH_MU), rr, 5))
    .set(k, over(num(1.5 * EARTH_J2 * EARTH_RADIUS ** 2), rr, -8))
    .set(s, dot(1, U, POLE))
    .set(polar, times(times(g, k), times(s, num(2))))
    .set(g, times(g, sum(1, num(1), times(k, sum(3, num(1), minus(times(num(5), times(s, s))))))))
    .setVector(
      G,
      vec((i) => minus(sum(5, times(g, U[i]), times(polar, POLE[i]))))
    );
}

function gravityBank(): string {
  const bank = new EquationBank("NG");
  slice(bank, "EN_NAV1", () => gravity(bank));
  slice(bank, "EN_INIT", () => {
    const start = vector("UL_S", 1);
    const along = cell("EN_T1", 1);
    bank
      .set(cell("EN_LAST", 28), cell("UL_T", 28))
      .setVector(R, vector("UL_R", 24))
      .setVector(V, vector("UL_V", 14))
      .setVector(T, start)
      .setVector(vector("EN_E", 1), cross(1, POLE, start))
      .set(along, dot(1, POLE, start))
      .setVector(
        vector("EN_N", 1),
        vec((i) => sum(1, start[i], minus(times(along, POLE[i]))))
      );
    bank.raw(`        CA      NG_THREE
        TS      EN_STATE
        CA      NG_ONE
        TS      EN_SIDE
        CA      ZERO
        TS      EN_PHASE
        CA      SUBPHASE                # A new vector in P67 must not restart the sequence
        AD      NG_MP67
        BZF     NG_FOLLOW
        TCF     EN_INITX
NG_FOLLOW:
        CA      NG_TWO
        TS      EN_PHASE`);
  });

  return `        BANK    36
        SETLOC  2000
${bank.raw("NG_ONE:         DEC     1\nNG_TWO:         DEC     2\nNG_THREE:       DEC     3\nNG_MP67:        DEC     -14").source()}`;
}

function navigationBank(): string {
  const bank = new EquationBank("NA");
  bank.raw(`# ---- 10 Hz: count pulses, notice separation, ask for a missing state vector ----
        ROUTINE P61ENTRYJOB
EN_HEAD:
        QXCH    EN_RET
        CA      M_PX
        ADS     EN_AX
        CA      M_PY
        ADS     EN_AY
        CA      M_PZ
        ADS     EN_AZ
        CA      EN_SEP
        BZF     EH_CHKSEP
        TCF     EH_DATA
EH_CHKSEP:
        CA      SENS_CH30
        MASK    EH_ONE
        BZF     EH_SEP
        TCF     EH_DATA
EH_SEP:
        CA      EH_ONE                  # The command module is on its own: P63
        TS      EN_SEP
        CA      EH_P63
        TS      SUBPHASE
        CA      ZERO
        TS      PHASE_TICKS
EH_DATA:
        CA      SUBPHASE                # P61, P62 and P63 need a state vector
        AD      EH_MP61
        BZF     EH_NEED
        AD      EH_MONE
        BZF     EH_ATT
        AD      EH_MONE
        BZF     EH_NEED
        TCF     EH_MODE
EH_ATT:
        CA      EXT_CDUX                # P62: hold the keyed separation attitude
        TS      CDUX_CMD
        CA      EXT_CDUY
        TS      CDUY_CMD
        CA      EXT_CDUZ
        TS      CDUZ_CMD
EH_NEED:
        CA      EN_STATE
        BZF     EH_NONE
        TCF     EH_MODE
EH_NONE:
        CA      UL_READY
        BZF     EH_ALARM
        TCF     EH_MODE
EH_ALARM:
        CA      EN_ALARM                # Two seconds' grace, since one may be on its way up now
        AD      EH_MGRACE
        BZF     EH_RAISE
        BZMF    EH_COUNT
        TCF     EH_MODE
EH_RAISE:
        CA      EH_1703
        TS      LAST_ALARM
EH_COUNT:
        INCR    EN_ALARM
EH_MODE:
        CA      EN_STATE
        BZF     EH_LOAD
        AD      EH_MONE
        BZF     EH_WAIT
        AD      EH_MONE
        BZF     EH_NAV
        CA      EH_ONE                  # Just loaded: gravity there, then wait
        TS      EN_STATE
        TS      EN_STEP
        TCF     EN_HEADX
EH_NAV:
        INCR    EN_STEP                 # Navigating: next slice of the second
        CA      EN_STEP
        AD      EH_MTEN
        BZMF    EH_CHKTEN
        CA      ZERO
        TS      EN_STEP
        TCF     EN_HEADX
EH_CHKTEN:
        BZF     EH_WRAP
        TCF     EN_HEADX
EH_WRAP:
        TS      EN_STEP
        TCF     EN_HEADX

EH_LOAD:
        CA      UL_READY
        BZF     EH_IDLE
        CA      EH_LOADSTEP
        TS      EN_STEP
        TCF     EN_HEADX
EH_IDLE:
        CA      EH_NOSTEP
        TS      EN_STEP
        TCF     EN_HEADX

EH_WAIT:
        CA      EH_NOSTEP
        TS      EN_STEP
        DCA     TIME2
        DXCH    EN_NOW`);
  const age = sum(28, NOW, minus(cell("UL_T", 28)));
  bank
    .ifNotPositive(age, "EH_HOLD")
    .ifNotPositive(sum(28, age, num(-DT_LIMIT_CS, 28)), "EH_AGEOK")
    .raw(
      `        CA      ZERO                    # Its time is long past: useless
        TS      EN_STATE
        TS      UL_READY
        TCF     EN_HEADX
EH_AGEOK:`
    )
    .ifNotPositive(sum(28, age, num(-50, 28)), "EN_HEADX").raw(`        CA      EH_TWO
        TS      EN_STATE
        CA      ZERO
        TS      EN_STEP
        TCF     EN_HEADX
EH_HOLD:
        CA      ZERO                    # Pulses before the vector's time are already in it
        TS      EN_AX
        TS      EN_AY
        TS      EN_AZ
EN_HEADX:
        QXCH    EN_RET
        RETURN
EH_ONE:         DEC     1
EH_TWO:         DEC     2
EH_MONE:        DEC     -1
EH_MTEN:        DEC     -10
EH_MGRACE:      DEC     -20
EH_LOADSTEP:    DEC     10
EH_NOSTEP:      DEC     9
EH_P63:         DEC     ${SUBPHASE.P63}
EH_MP61:        DEC     ${-SUBPHASE.P61}
EH_1703:        OCT     01703
`);

  slice(bank, "EN_NAV0", () => {
    bank.raw("        DCA     TIME2\n        DXCH    EN_NOW");
    bank.set(DT, times(at(sum(28, NOW, minus(cell("EN_LAST", 28))), 9), num(0.01)));
    bank.set(cell("EN_LAST", 28), NOW);
    for (const axis of ["X", "Y", "Z"]) {
      bank.raw(`        CA      ZERO
        XCH     EN_A${axis}
        TS      EN_D${axis}
        CA      ZERO
        TS      EN_D${axis} + 1`);
      bank.set(
        cell(`EN_D${axis}`, 10),
        times(cell(`EN_D${axis}`, 14), num(AGC_PIPA_PULSE_MPS, -4))
      );
    }
    for (const i of [0, 1, 2] as const) {
      const gained = cell("EN_T1", 14);
      bank
        .set(gained, times(half(G[i]), DT))
        .set(R[i], sum(24, R[i], times(sum(14, V[i], half(D[i]), gained), DT)))
        .set(V[i], sum(14, V[i], D[i], gained));
    }
  });

  slice(bank, "EN_NAV2", () => {
    const a = cell("EN_T1", -2); // Angle the Earth has turned since the vector's time
    const sine = cell("EN_T2", -2);
    const versine = cell("EN_T3", -4);
    const start = vector("UL_S", 1);
    const east = vector("EN_E", 1);
    const out = vector("EN_N", 1);
    bank
      .setVector(
        V,
        vec((i) => sum(14, V[i], times(half(G[i]), DT)))
      )
      .set(a, times(at(sum(28, NOW, minus(cell("UL_T", 28))), 18), num(EARTH_OMEGA * 0.01)))
      .set(versine, times(a, a))
      .set(sine, sum(-2, a, minus(times(a, times(versine, num(1 / 6))))))
      .set(
        versine,
        sum(-4, times(versine, num(0.5)), minus(times(times(versine, versine), num(1 / 24))))
      )
      .setVector(
        T,
        vec((i) => sum(1, start[i], times(sine, east[i]), minus(times(versine, out[i]))))
      );
  });
  return `        BANK    30
        SETLOC  2000
${bank.source()}`;
}

// ---------------------------------------------------------------------------
// Bank 31: entry quantities
// ---------------------------------------------------------------------------

function quantitiesBank(): string {
  const bank = new EquationBank("NB");
  slice(bank, "EN_NAV3", () => {
    const wind = cross(25, POLE, R);
    const denom = cell("EN_T1", 17);
    bank
      .setVector(
        W,
        vec((i) => sum(14, V[i], minus(times(wind[i], num(EARTH_OMEGA)))))
      )
      .set(SPEED, root(dot(28, W, W)))
      .set(RDOT, dot(14, W, U))
      .set(DRAG, num(0, 8))
      .set(denom, times(SPEED, DT))
      .ifNotPositive(sum(17, denom, num(-1)), "EN_NAV3X") // Guard near-zero SPEED or DT (splashdown)
      .set(DRAG, over(minus(dot(24, D, W)), denom, 8));
  });
  slice(bank, "EN_NAV4", () => {
    const level = cell("EN_T1", 14);
    const x = cell("EN_T2", 1);
    const xx = cell("EN_T3", 1);
    const radius = cell("EN_HI", 24);
    // Angle whose sine is x, over x
    const series = [1, 1 / 6, 3 / 40, 15 / 336, 35 / 1152, 63 / 2816, 231 / 13_312].map((k) =>
      num(k, 1)
    );
    const arc = series.reduceRight((rest, k) => sum(1, k, times(xx, rest)));
    bank
      .setVector(Q, cross(15, W, U))
      .set(level, root(dot(28, Q, Q)))
      .ifNotPositive(sum(14, level, num(-5)), "EN_NAV4X")
      .setVector(
        C,
        vec((i) => over(Q[i], level, 1))
      )
      .set(CROSS, times(dot(1, T, C), num(EARTH_RADIUS)))
      .set(x, dot(1, T, cross(1, U, C)))
      .set(radius, num(EARTH_RADIUS))
      .ifNotPositive(sum(1, x, num(-0.4)), "NB_NEAR")
      // Far round the Earth: twice the arc of half the angle, which the series can take
      .set(xx, dot(1, T, U))
      .set(x, root(sum(2, num(0.5), minus(half(xx)))))
      .set(radius, num(2 * EARTH_RADIUS))
      .raw("NB_NEAR:")
      .set(xx, times(x, x))
      .set(DOWN, times(times(x, arc), radius));
  });
  slice(bank, "EN_NAV8", () => {
    const show = (name: string, expr: Expr) => bank.single(expr, 14).raw(`        TS      ${name}`);
    show("EN_SHOWG", times(DRAG, num(10 / STANDARD_G0)));
    show("EN_SHOWV", SPEED);
    show("EN_SHOWR", times(DOWN, num(0.001)));
    const altitude = cell("EN_T1", 24);
    const highestShownM = 163_800 * 10;
    bank.set(altitude, sum(24, cell("EN_RM", 24), num(-EARTH_RADIUS)));
    show("EN_SHOWK", times(altitude, num(0.001)));
    bank
      .ifNotPositive(sum(24, altitude, num(-highestShownM)), "NB_LOW") // N67 stops at five digits
      .set(altitude, num(highestShownM))
      .raw("NB_LOW:");
    show("EN_SHOWH", times(altitude, num(0.01)));
    bank.raw(`        CA      EN_SHOWR
        BZMF    NB_ABS
        TCF     EN_NAV8X
NB_ABS:
        CS      EN_SHOWR
        TS      EN_SHOWR`);
  });
  return `        BANK    31
        SETLOC  2000
${bank.source()}`;
}

// ---------------------------------------------------------------------------
// Bank 32: bank command and attitude
// ---------------------------------------------------------------------------

const TRIM_ALPHA_RAD = (CM_REENTRY_SPEC.trimAngleOfAttackDeg * Math.PI) / 180;
const ENTRY_LAW = {
  drag05gMps2: 0.05 * STANDARD_G0,
  /** Below this flight-path angle at 0.05 g the entry is too shallow for lift up. */
  shallowSine: Math.sin((4.4 * Math.PI) / 180),
  shallowEndsMps2: 1.5 * STANDARD_G0,
  pullOutRateMps: -213,
  /** P65 becomes P67 when the capsule sinks again below this speed. */
  loftSpeedMps: 6_200,
  gain: 6,
  /** Above this load lift is always up; from half of it on, as soon as the sink rate needs it. */
  gLimitMps2: 8 * STANDARD_G0,
  /** What the load limiter expects of the air and of the capsule. */
  scaleHeightM: 8_687,
  liftToDrag: 0.3,
  crossMinM: 1_500,
  crossPerSpeedSq: 12_000 / 7_800 ** 2,
} as const;

/** Set by the table bank. */
const REF = {
  drag: cell("EN_XD", 8),
  rdot: cell("EN_XH", 14),
  range: cell("EN_XR", 24),
  perDrag: cell("EN_X1", 15),
  perRdot: cell("EN_X2", 14),
  perLift: cell("EN_X3", 23),
} as const;

function commandBank(): string {
  const bank = new EquationBank("NC");
  const flat = (value: number, target: Expr) => bank.set(target, num(value, 1));
  slice(bank, "EN_NAV6", () => {
    const L = ENTRY_LAW;
    const error = cell("EN_T1", 27);
    const limit = cell("EN_T2", 24);
    const sided = cell("EN_T3", 24);
    const perSpeed = cell("EN_T1", 16);
    const margin = cell("EN_T2", 24);
    bank.raw(`        CA      EN_PHASE
        BZF     NC_PRE
        AD      NC_MONE
        BZF     NC_DIVE
        TCF     NC_TRACK
NC_PRE:`);
    flat(1, COS_BANK);
    bank
      .ifNotPositive(sum(8, DRAG, num(-L.drag05gMps2)), "NC_SIDE")
      .raw(
        `        CA      NC_ONE                  # 0.05 g
        TS      EN_PHASE
        CA      NC_P64
        TS      SUBPHASE
        CA      ZERO
        TS      PHASE_TICKS
        TS      EN_SHALLOW`
      )
      .ifNotPositive(sum(14, RDOT, times(SPEED, num(L.shallowSine))), "NC_DIVE")
      .raw("        CA      NC_ONE\n        TS      EN_SHALLOW\nNC_DIVE:")
      .ifNotPositive(sum(14, RDOT, num(-L.pullOutRateMps)), "NC_DIVE2")
      .raw(
        `        CA      NC_TWO                  # Pulled out: follow the reference
        TS      EN_PHASE
        CA      NC_P65
        TS      SUBPHASE
        CA      ZERO
        TS      PHASE_TICKS
        TCF     NC_TRACK
NC_DIVE2:`
      )
      .ifNotPositive(sum(8, DRAG, num(-L.shallowEndsMps2)), "NC_DIVE3")
      .raw("        CA      ZERO\n        TS      EN_SHALLOW\nNC_DIVE3:");
    flat(1, COS_BANK);
    bank.raw("        CA      EN_SHALLOW\n        BZF     NC_SIDE");
    flat(-1, COS_BANK);
    bank.raw(`        TCF     NC_SIDE

NC_TRACK:
        CA      SUBPHASE
        AD      NC_MP65
        BZF     NC_LOFT
        TCF     NC_LAW
NC_LOFT:`);
    bank
      .ifNotPositive(sum(14, num(L.loftSpeedMps), minus(SPEED)), "NC_LAW")
      .ifNotPositive(minus(RDOT), "NC_LAW").raw(`        CA      NC_P67
        TS      SUBPHASE
        CA      ZERO
        TS      PHASE_TICKS
NC_LAW:`);
    bank.set(
      error,
      times(
        sum(
          24,
          DOWN,
          minus(REF.range),
          minus(times(REF.perDrag, sum(8, DRAG, minus(REF.drag)))),
          minus(times(REF.perRdot, sum(14, RDOT, minus(REF.rdot))))
        ),
        num(L.gain, 3)
      )
    );
    flat(1, COS_BANK);
    const full = times(REF.perLift, num(1.75));
    bank.ifNotPositive(sum(27, full, minus(error)), "NC_LIMIT");
    flat(-1, COS_BANK);
    bank
      .ifNotPositive(sum(27, full, error), "NC_LIMIT")
      .set(cell("EN_T2", 2), sum(2, num(ENTRY_COS_BANK), over(error, REF.perLift, 2)));
    flat(1, COS_BANK);
    bank.ifNotPositive(sum(2, num(1), minus(cell("EN_T2", 2))), "NC_LIMIT");
    flat(-1, COS_BANK);
    bank
      .ifNotPositive(sum(2, num(1), cell("EN_T2", 2)), "NC_LIMIT")
      .set(COS_BANK, cell("EN_T2", 2))
      .raw("NC_LIMIT:")
      .ifNotPositive(sum(8, DRAG, num(-L.gLimitMps2 / 2)), "NC_SIDE")
      .ifNotPositive(sum(8, num(L.gLimitMps2), minus(DRAG)), "NC_LIFT")
      // Lift up from here can stop this sink rate before the load limit
      .set(perSpeed, over(num(2 * L.scaleHeightM * L.gLimitMps2), SPEED, 16))
      .set(
        margin,
        times(
          times(num(2 * L.scaleHeightM), sum(8, num(L.gLimitMps2), minus(DRAG))),
          sum(
            1,
            num(L.liftToDrag - STANDARD_G0 / L.gLimitMps2),
            times(
              times(SPEED, SPEED),
              num((STANDARD_G0 / L.gLimitMps2) * (EARTH_RADIUS / EARTH_MU))
            )
          )
        )
      )
      .ifNotPositive(minus(RDOT), "NC_SIDE")
      .ifNotPositive(
        sum(32, times(RDOT, RDOT), minus(times(perSpeed, perSpeed)), minus(margin)),
        "NC_SIDE"
      )
      .raw("NC_LIFT:");
    flat(1, COS_BANK);
    // Bank to the other side once the crossrange on the wrong side passes a limit
    bank
      .raw("NC_SIDE:")
      .set(sided, CROSS)
      .raw("        CA      EN_SIDE\n        BZMF    NC_NEG\n        TCF     NC_SIDE2\nNC_NEG:")
      .set(sided, minus(CROSS))
      .raw("NC_SIDE2:")
      .set(limit, sum(24, num(L.crossMinM), times(times(SPEED, SPEED), num(L.crossPerSpeedSq))))
      .ifNotPositive(minus(sum(24, sided, limit)), "EN_NAV6X").raw(`        CS      EN_SIDE
        TS      EN_SIDE`);
  });

  slice(bank, "EN_NAV7", () => {
    const along = Q.map((e) => ({ ...e, scale: 1 })) as unknown as Vec;
    const lift = cell("EN_T1", 1);
    bank
      .ifNotPositive(sum(14, SPEED, num(-20)), "EN_NAV7X")
      .set(SIN_BANK, root(sum(2, num(1), minus(times(COS_BANK, COS_BANK)))))
      .raw("        CA      EN_SIDE\n        BZMF    NC_LEFT\n        TCF     NC_AIM\nNC_LEFT:")
      .set(SIN_BANK, minus(SIN_BANK))
      .raw("NC_AIM:")
      .setVector(
        along,
        vec((i) => over(W[i], SPEED, 1))
      );
    const up = cross(1, C, along);
    // Just under one, so that the single-precision words the autopilot uses cannot overflow
    const nearOne = 0.9995;
    const sine = num(nearOne * Math.sin(TRIM_ALPHA_RAD));
    const cosine = num(nearOne * Math.cos(TRIM_ALPHA_RAD));
    (["X", "Y", "Z"] as const).forEach((axis, i) => {
      bank
        .set(lift, sum(1, times(up[i], COS_BANK), times(C[i], SIN_BANK)))
        .single(sum(0, times(lift, sine), minus(times(along[i], cosine))), 0)
        .raw(`        TS      ED_Z${axis}`)
        .single(sum(0, times(lift, cosine), times(along[i], sine)), 0)
        .raw(`        TS      ED_X${axis}`);
    });
    bank.raw("        CA      NC_ONE\n        TS      EN_AIM");
  });
  return `        BANK    32
        SETLOC  2000
${bank
  .raw(
    `NC_ONE:         DEC     1
NC_TWO:         DEC     2
NC_MONE:        DEC     -1
NC_P64:         DEC     ${SUBPHASE.P64}
NC_P65:         DEC     ${SUBPHASE.P65}
NC_MP65:        DEC     ${-SUBPHASE.P65}
NC_P67:         DEC     ${SUBPHASE.P67}`
  )
  .source()}`;
}

// ---------------------------------------------------------------------------
// Bank 33: reference trajectory
// ---------------------------------------------------------------------------

function referenceBank(): string {
  const bank = new EquationBank("ND");
  const columns = [SPEED, REF.drag, REF.rdot, REF.range, REF.perDrag, REF.perRdot, REF.perLift];
  const words = 2 * columns.length;
  const fetch = (column: number, scale: number) => {
    const from = (row: number, target: string) => `        EXTEND
        INDEX   EN_ROW
        DCA     ND_TABLE + ${(row * words + 2 * column).toString(8)}
        DXCH    ${target}`;
    bank.raw(`${from(0, "EN_HI")}\n${from(1, "EN_LO")}`);
    return [cell("EN_HI", scale), cell("EN_LO", scale)] as const;
  };
  slice(bank, "EN_NAV5", () => {
    bank.raw("        CA      ZERO\n        TS      EN_ROW\nND_FIND:");
    const [above, below] = fetch(0, 14);
    bank
      .ifNotPositive(sum(14, below, minus(SPEED)), "ND_FOUND") // The row spans the present speed
      .raw(
        `        CA      EN_ROW
        AD      ND_MLAST
        BZF     ND_FOUND
        CA      EN_ROW
        AD      ND_WORDS
        TS      EN_ROW
        TCF     ND_FIND
ND_FOUND:`
      )
      .set(cell("EN_FRAC", 2), num(1, 2))
      .ifNotPositive(sum(14, above, minus(SPEED)), "ND_COLS") // SPEED >= above -> clamp before dividing
      .set(cell("EN_FRAC", 2), num(0, 2))
      .ifNotPositive(sum(14, SPEED, minus(below)), "ND_COLS") // SPEED <= below -> clamp before dividing
      .set(cell("EN_FRAC", 2), over(sum(14, SPEED, minus(below)), sum(14, above, minus(below)), 2))
      .raw("ND_COLS:");
    columns.slice(1).forEach((target, i) => {
      const [hi, lo] = fetch(i + 1, target.scale);
      bank.set(
        target,
        sum(target.scale, lo, times(cell("EN_FRAC", 2), sum(target.scale, hi, minus(lo))))
      );
    });
  });
  const table = ENTRY_REFERENCE_ROWS.flatMap((row) =>
    row.map((value, i) => `        2DEC    ${Math.round(value * 2 ** (28 - columns[i].scale))}`)
  );
  return `        BANK    33
        SETLOC  2000
${bank
  .raw(
    `ND_WORDS:       DEC     ${words}
ND_MLAST:       DEC     ${-words * (ENTRY_REFERENCE_ROWS.length - 2)}
ND_TABLE:
${table.join("\n")}`
  )
  .source()}`;
}

// ---------------------------------------------------------------------------
// Bank 34: autopilot, single precision
// ---------------------------------------------------------------------------

/** Rates are carried as sixteen times the angle turned per 0.1 s pass, in radians. */
const rateWord = (degPerSec: number) =>
  Math.round(((degPerSec * Math.PI) / 180) * 0.1 * 16 * 16_384);
const angleWord = (deg: number) => Math.round(((deg * Math.PI) / 180) * 16_384);

const axesOf = (name: string): [string, string, string] => [`${name}X`, `${name}Y`, `${name}Z`];

/** `ED_ACC` = a . b, and its high word in A. */
const dotSource = (a: string, b: string): string => {
  const [ax, ay, az] = axesOf(a);
  const [bx, by, bz] = axesOf(b);
  return `        CA      ${ax}
        MP      ${bx}
        DXCH    ED_ACC
        CA      ${ay}
        MP      ${by}
        DAS     ED_ACC
        CA      ${az}
        MP      ${bz}
        DAS     ED_ACC
        CA      ED_ACC`;
};

const rateSource = (now: string, before: string): string =>
  `${dotSource(now, before)}\n        TC      ED_SCALE`;

function autopilotBank(): string {
  const sines = ["X", "Y", "Z"]
    .map(
      (axis) => `        CA      CDU${axis}
        TC      ED_SINE
        TS      ED_S${axis}
        CA      CDU${axis}
        TC      ED_COSINE
        TS      ED_C${axis}`
    )
    .join("\n");
  const keep = ["BX", "BY", "BZ"]
    .flatMap((v) => axesOf(v))
    .map((c) => `        CA      ED_${c}\n        TS      ED_P${c.slice(1)}`)
    .join("\n");
  const attitudeError = (
    a: string,
    b: string,
    facing: [string, string],
    sign: "CA" | "CS"
  ) => `${dotSource(a, b)}
        ${sign}      ED_ACC
        TS      ED_PHI
${dotSource(...facing)}
        TC      ED_FACING`;
  const limits = (lim: string, band: string) => `        CA      ${lim}
        TS      ED_LIM
        CA      ${band}
        TS      ED_BAND`;

  return `        BANK    34
        SETLOC  2000

# ---- Entry autopilot: every 0.1 s, from the gimbal angles to the jet channels ----
        ROUTINE ENTRYDAP
ED_ENTRY:
        QXCH    ED_RET
        CA      EN_SEP                  # The service module's autopilot has the vehicle until then
        BZF     ED_DONE
${keep}
${sines}
        CA      ED_CX                   # Body Z axis in platform axes
        MP      ED_SY
        TS      ED_BZX
        CS      ED_SX
        TS      ED_BZY
        CA      ED_CX
        MP      ED_CY
        TS      ED_BZZ
        CA      ED_SX                   # Body X = sin r U + cos r W
        MP      ED_SY
        TS      ED_TMP
        MP      ED_SZ
        TS      ED_BXX
        CA      ED_CZ
        MP      ED_CY
        ADS     ED_BXX
        CA      ED_TMP                  # Body Y = cos r U - sin r W
        MP      ED_CZ
        TS      ED_BYX
        CS      ED_SZ
        MP      ED_CY
        ADS     ED_BYX
        CA      ED_CX
        MP      ED_SZ
        TS      ED_BXY
        CA      ED_CX
        MP      ED_CZ
        TS      ED_BYY
        CA      ED_SX
        MP      ED_CY
        TS      ED_TMP
        MP      ED_SZ
        TS      ED_BXZ
        CS      ED_CZ
        MP      ED_SY
        ADS     ED_BXZ
        CA      ED_TMP
        MP      ED_CZ
        TS      ED_BYZ
        CA      ED_SZ
        MP      ED_SY
        ADS     ED_BYZ

        CA      ZERO
        TS      ED_OUT
        CA      SENS_CH30
        MASK    ED_MODE
        AD      ED_MMODE
        BZF     ED_MANUAL

        # Roll about body Z
${rateSource("ED_BX", "ED_PY")}
        TS      ED_RATE
        TS      ED_RZ
        CA      ZERO
        TS      ED_PHI
        CA      EN_AIM
        BZF     ED_ROLLGO
        CA      EN_PHASE
        BZF     ED_ROLLPRE
        TCF     ED_ROLLPHI
ED_ROLLPRE:
${dotSource("ED_Z", "ED_BZ")}
        AD      ED_M70                  # Point the heat shield first, then roll
        BZMF    ED_ROLLGO
ED_ROLLPHI:
${attitudeError("ED_X", "ED_BY", ["ED_X", "ED_BX"], "CA")}
ED_ROLLGO:
${limits("ED_ROLLLIM", "ED_FINE")}
        CA      EN_PHASE
        BZF     ED_ROLLSLOW
        TCF     ED_ROLLFLY
ED_ROLLSLOW:
        CA      ED_SLOWLIM
        TS      ED_LIM
ED_ROLLFLY:
        TC      ED_LAW
        INDEX   A
        CA      ED_JETS
        WRITE   CHAN_ROLLJETS

        CA      EN_PHASE
        BZF     ED_FREE

        # In the air the capsule trims itself: only damp pitch and yaw
${limits("ED_SLOWLIM", "ED_COARSE")}
        CA      ZERO
        TS      ED_PHI
${rateSource("ED_BZ", "ED_PX")}
        TS      ED_RATE
        TC      ED_LAW
        INDEX   A
        CA      ED_JETS
        TS      ED_OUT
${rateSource("ED_BY", "ED_PZ")}
        TS      ED_RATE
        CA      ED_RZ                   # Roll about the velocity turns yaw too
        MP      ED_TANALPHA
        ADS     ED_RATE
        TCF     ED_YAW

ED_FREE:
${limits("ED_SLOWLIM", "ED_FINE")}
        CA      ZERO
        TS      ED_PHI
        CA      EN_AIM
        BZF     ED_PITCHGO
${attitudeError("ED_Z", "ED_BX", ["ED_Z", "ED_BZ"], "CA")}
ED_PITCHGO:
${rateSource("ED_BZ", "ED_PX")}
        TS      ED_RATE
        TC      ED_LAW
        INDEX   A
        CA      ED_JETS
        TS      ED_OUT
        CA      ZERO
        TS      ED_PHI
        CA      EN_AIM
        BZF     ED_YAWGO
${attitudeError("ED_Z", "ED_BY", ["ED_Z", "ED_BZ"], "CS")}
ED_YAWGO:
${rateSource("ED_BY", "ED_PZ")}
        TS      ED_RATE
ED_YAW:
        TC      ED_LAW
        INDEX   A
        CA      ED_JETSY
        ADS     ED_OUT
        CA      ED_OUT
        WRITE   CHAN_PYJETS
ED_DONE:
        QXCH    ED_RET
        RETURN

# ---- Hand controller ----
ED_MANUAL:
        CA      P_RHC
        TC      ED_STICK
        INDEX   A
        CA      ED_JETS
        WRITE   CHAN_ROLLJETS
        CA      Q_RHC
        TC      ED_STICK
        INDEX   A
        CA      ED_JETS
        TS      ED_OUT
        CA      R_RHC
        TC      ED_STICK
        INDEX   A
        CA      ED_JETSY
        ADS     ED_OUT
        CA      ED_OUT
        WRITE   CHAN_PYJETS
        TCF     ED_DONE

ED_STICK:
        QXCH    ED_RETS
        TS      ED_TMP
        CA      ED_STICKBAND
        TS      ED_BAND
        TCF     ED_LEVEL

# ---- Jets for ED_PHI and ED_RATE: A = 0..4 for two minus, one minus, none, one plus, two plus ----
ED_LAW:
        QXCH    ED_RETS
        CA      ED_PHI
        BZMF    ED_LAWNEG
        AD      ED_MDEAD                # Count the error from the edge of the deadband
        BZMF    ED_LAWZERO
        TCF     ED_LAWGO
ED_LAWNEG:
        AD      ED_DEAD
        BZMF    ED_LAWGO
ED_LAWZERO:
        CA      ZERO
ED_LAWGO:
        TS      ED_PHI
        CA      ED_PHI
        MP      ED_GAIN
        TS      ED_TMP
        SU      ED_LIM
        BZMF    ED_LAW1
        CA      ED_LIM
        TS      ED_TMP
ED_LAW1:
        CA      ED_TMP
        AD      ED_LIM
        BZMF    ED_LAW2
        TCF     ED_LAW3
ED_LAW2:
        CS      ED_LIM
        TS      ED_TMP
ED_LAW3:
        CA      ED_TMP
        SU      ED_RATE
        TS      ED_TMP
        TCF     ED_LEVEL
        CA      ED_RATE                 # Overflowed: far beyond two jets either way
        BZMF    ED_LAW4
        CS      ED_BIG
        TS      ED_TMP
        TCF     ED_LEVEL
ED_LAW4:
        CA      ED_BIG
        TS      ED_TMP
ED_LEVEL:
        CA      ED_TMP
        BZMF    ED_LEVNEG
        SU      ED_BAND
        BZMF    ED_LEV2
        SU      ED_BAND
        BZMF    ED_LEV3
        CA      ED_FOUR
        TCF     ED_LEVX
ED_LEV3:
        CA      ED_THREE
        TCF     ED_LEVX
ED_LEV2:
        CA      ED_TWO
        TCF     ED_LEVX
ED_LEVNEG:
        CS      ED_TMP
        SU      ED_BAND
        BZMF    ED_LEV2
        SU      ED_BAND
        BZMF    ED_LEV1
        CA      ZERO
        TCF     ED_LEVX
ED_LEV1:
        CA      ED_ONE
ED_LEVX:
        QXCH    ED_RETS
        RETURN

# ---- ED_PHI is the sine of the error; past a right angle (A <= 0) use full size ----
ED_FACING:
        BZMF    ED_BEHIND
        RETURN
ED_BEHIND:
        CA      ED_PHI
        BZMF    ED_BEHINDM
        CA      ED_BIG
        TS      ED_PHI
        RETURN
ED_BEHINDM:
        CS      ED_BIG
        TS      ED_PHI
        RETURN

# ---- A = sixteen times ED_ACC, limited ----
ED_SCALE:
        CA      ED_ACC
        AD      ED_MSIXTEENTH
        BZMF    ED_SC1
        CA      ED_BIG
        RETURN
ED_SC1:
        CA      ED_ACC
        AD      ED_SIXTEENTH
        BZMF    ED_SC2
        DCA     ED_ACC
        DAS     ED_ACC
        DCA     ED_ACC
        DAS     ED_ACC
        DCA     ED_ACC
        DAS     ED_ACC
        DCA     ED_ACC
        DAS     ED_ACC
        CA      ED_ACC
        RETURN
ED_SC2:
        CS      ED_BIG
        RETURN

# ---- Sine and cosine of a gimbal angle word in A ----
ED_COSINE:
        MSU     ZERO
        TS      ED_TMP
        TCF     ED_COS1
        CA      ED_BIG                  # Exactly half a turn
        TS      ED_TMP
ED_COS1:
        CA      ED_TMP
        BZMF    ED_COS2
        COM
        TS      ED_TMP
ED_COS2:
        CA      ED_HALF                 # cos x = sin(90 deg - |x|)
        ADS     ED_TMP
        TCF     ED_POLY
ED_SINE:
        MSU     ZERO
        TS      ED_TMP
        TCF     ED_SIN1
        CA      ED_BIG
        TS      ED_TMP
ED_SIN1:
        CA      ED_TMP
        AD      ED_MHALF
        BZMF    ED_SIN2
        CS      ED_TMP
        AD      ED_BIG
        TS      ED_TMP
        TCF     ED_POLY
ED_SIN2:
        CA      ED_TMP
        AD      ED_HALF
        BZMF    ED_SIN3
        TCF     ED_POLY
ED_SIN3:
        CS      ED_TMP
        AD      ED_MBIG
        TS      ED_TMP
ED_POLY:
        CA      ED_TMP
        DOUBLE
        TS      ED_TMP
        TCF     ED_POLY1
        CA      ED_BIG
        TS      ED_TMP
ED_POLY1:
        CA      ED_TMP
        MP      ED_TMP
        TS      ED_ACC
        MP      ED_C7
        AD      ED_C5
        MP      ED_ACC
        AD      ED_C3
        MP      ED_ACC
        AD      ED_C1
        MP      ED_TMP
        DOUBLE
        TS      ED_ACC
        TCF     ED_POLY2
        CA      ED_TMP                  # Reached one: keep the largest value of its sign
        BZMF    ED_POLY3
        CA      ED_BIG
        RETURN
ED_POLY3:
        CS      ED_BIG
        RETURN
ED_POLY2:
        CA      ED_ACC
        RETURN

ED_ONE:         DEC     1
ED_TWO:         DEC     2
ED_THREE:       DEC     3
ED_FOUR:        DEC     4
ED_BIG:         DEC     16383
ED_HALF:        DEC     8192
ED_MHALF:       DEC     -8192
ED_MBIG:        DEC     -16383
ED_SIXTEENTH:   DEC     1023
ED_MSIXTEENTH:  DEC     -1023
ED_C1:          DEC     12868           # sin(90 deg y) / 2, y up to 1
ED_C3:          DEC     -5292
ED_C5:          DEC     653
ED_C7:          DEC     -38
ED_MODE:        OCT     00014
ED_MMODE:       OCT     77763
ED_M70:         DEC     ${-Math.round(0.7 * 16_384)}
ED_GAIN:        DEC     ${Math.round(0.8 * 16_384)}           # Turn at half the error each second
ED_DEAD:        DEC     ${angleWord(2)}
ED_MDEAD:       DEC     ${-angleWord(2)}
ED_FINE:        DEC     ${rateWord(0.75)}
ED_COARSE:      DEC     ${rateWord(2)}
ED_SLOWLIM:     DEC     ${rateWord(4)}
ED_ROLLLIM:     DEC     ${rateWord(20)}
ED_TANALPHA:    DEC     ${Math.round(Math.tan(TRIM_ALPHA_RAD) * 16_384)}
ED_STICKBAND:   DEC     300
ED_JETS:        OCT     00014
                OCT     00004
                OCT     00000
                OCT     00001
                OCT     00003
ED_JETSY:       OCT     00300
                OCT     00100
                OCT     00000
                OCT     00020
                OCT     00060
`;
}

// ---------------------------------------------------------------------------
// Bank 35: uplink
// ---------------------------------------------------------------------------

/**
 * `V71E`, then the state vector as octal words each closed by `ENTR`, then `V33E`. Each character
 * arrives as its key code, the complement of it and the code again, as Apollo's uplink did. A
 * character whose copies disagree spoils the whole load, and so does a word without five digits.
 */
const UPLINK_SOURCE = `        BANK    35
        SETLOC  2000
        ROUTINE UPLINK
UPLINK_ENTRY:
        QXCH    I_RET0
        CA      INLINK
        MASK    UP_LO5
        TS      I_TMP0
        CS      I_TMP0                  # What the other ten bits must be
        MASK    UP_LO5
        TS      I_TMP1
        CA      I_TMP0
        MASK    UP_LO4
        MP      UP_32
        CA      L
        ADS     I_TMP1
        CA      INLINK
        MASK    UP_LO14
        MP      UP_SHR5
        SU      I_TMP1
        BZF     UP_GOOD
        CA      UP_SPOILT
        TS      UL_IDX
        TCF     UP_DONE
UP_GOOD:
        CA      I_TMP0
        AD      UP_MVERB
        BZF     UP_VERB
        CA      I_TMP0
        AD      UP_MENTR
        BZF     UP_ENTR
        CA      UL_MODE
        BZF     UP_DONE
        CA      UL_ACC                  # An octal digit; zero is key code 20
        MASK    UP_LO12
        TS      CYL                     # Each store turns the word left by one bit
        CA      CYL
        TS      CYL
        CA      CYL
        TS      CYL
        CA      CYL
        TS      UL_ACC
        CA      I_TMP0
        MASK    UP_LO3
        ADS     UL_ACC
        INCR    UL_DIG
        TCF     UP_DONE
UP_VERB:
        CA      UP_ONE
        TS      UL_MODE
        CA      ZERO
        TS      UL_ACC
        TCF     UP_DONE
UP_ENTR:
        CA      UL_MODE
        BZF     UP_DONE
        AD      UP_MONE
        BZF     UP_ENTVERB
        CA      UL_DIG
        AD      UP_MFIVE
        BZF     UP_FIVE
        TCF     UP_FULL
UP_FIVE:
        TS      UL_DIG
        CA      UL_IDX
        AD      UP_MCOUNT
        BZMF    UP_ROOM
        TCF     UP_FULL
UP_ROOM:
        BZF     UP_FULL
        CA      UL_ACC
        INDEX   UL_IDX
        TS      UL_T
        INCR    UL_IDX
        CA      ZERO
        TS      UL_ACC
        TCF     UP_DONE
UP_FULL:
        CA      UP_SPOILT
        TS      UL_IDX
        TCF     UP_DONE
UP_ENTVERB:
        CA      UL_ACC
        AD      UP_MV71
        BZF     UP_V71
        CA      UL_ACC
        AD      UP_MV33
        BZF     UP_V33
UP_IDLE:
        CA      ZERO
        TS      UL_MODE
        TS      UL_IDX                  # The next V33 needs words of its own
        TCF     UP_DONE
UP_V71:
        CA      UP_TWO
        TS      UL_MODE
        CA      ZERO
        TS      UL_ACC
        TS      UL_DIG
        TS      UL_IDX
        TS      UL_READY
        TS      EN_STATE
        TCF     UP_DONE
UP_V33:
        CA      UL_IDX
        AD      UP_MCOUNT
        BZF     UP_COMMIT
        CA      UP_1703
        TS      LAST_ALARM              # Words missing or spoilt
        TCF     UP_IDLE
UP_COMMIT:
        CA      UP_ONE
        TS      UL_READY
        TCF     UP_IDLE
UP_DONE:
        QXCH    I_RET0
        RETURN
UP_ONE:         DEC     1
UP_TWO:         DEC     2
UP_MONE:        DEC     -1
UP_MFIVE:       DEC     -5
UP_32:          DEC     32
UP_SPOILT:      DEC     1000
UP_MCOUNT:      DEC     ${-UPLINK_STATE_WORDS}
UP_LO3:         OCT     00007
UP_LO4:         OCT     00017
UP_LO5:         OCT     00037
UP_LO12:        OCT     07777
UP_LO14:        OCT     37777
UP_SHR5:        DEC     512
UP_MVERB:       OCT     77756           # -21 octal
UP_MENTR:       OCT     77743           # -34 octal
UP_MV71:        OCT     77706           # -71 octal
UP_MV33:        OCT     77744           # -33 octal
UP_1703:        OCT     01703
`;

/** Fixed-fixed part: runs the banks above from the servicer and from `UPRUPT`. */
export const ENTRY_DISPATCH_SOURCE = `
# ---- Entry job: bookkeeping, autopilot, then this pass's slice of navigation and guidance ----
        ROUTINE ENTRYJOB
ENTRYJOB_ENTRY:
        QXCH    EN_RETJ
        CA      EJ_BANKA
        TS      FB
        TC      EN_HEAD
        CA      EN_SEP                  # Skip Bank 34 autopilot completely before CM/SM separation
        BZF     EJ_NAV
        CA      EJ_BANKE
        TS      FB
        TC      ED_ENTRY
EJ_NAV:
        INDEX   EN_STEP
        CA      EJ_BANKS
        TS      FB
        TC      EJ_SLICE
        QXCH    EN_RETJ
        RETURN
EJ_SLICE:
        INDEX   EN_STEP
        TCF     EJ_TABLE
EJ_TABLE:
        TCF     EN_NAV0
        TCF     EN_NAV1
        TCF     EN_NAV2
        TCF     EN_NAV3
        TCF     EN_NAV4
        TCF     EN_NAV5
        TCF     EN_NAV6
        TCF     EN_NAV7
        TCF     EN_NAV8
        RETURN                          # 9: nothing to do
        TCF     EN_INIT
EJ_BANKS:
EJ_BANKA:       BBCON   30
                BBCON   36
                BBCON   30
                BBCON   31
                BBCON   31
                BBCON   33
                BBCON   32
                BBCON   32
                BBCON   31
                BBCON   31
                BBCON   36
EJ_BANKE:       BBCON   34

        ROUTINE UPRUPT
ISR_UP:
        XCH     ARUPT
        LXCH    LRUPT
        QXCH    QRUPT
        CA      EJ_BANKF
        TS      FB
        TC      UPLINK_ENTRY
        QXCH    QRUPT
        LXCH    LRUPT
        XCH     ARUPT
        RESUME
EJ_BANKF:       BBCON   35
`;

export const ENTRY_EQUATES = Object.entries(ENTRY_ERASABLE)
  .map(([name, address]) => `${name.padEnd(16)}EQUALS  0o${address.toString(8)}`)
  .join("\n");

/** The seven entry banks. */
export const ENTRY_BANKS_SOURCE = [
  navigationBank(),
  quantitiesBank(),
  commandBank(),
  referenceBank(),
  autopilotBank(),
  UPLINK_SOURCE,
  gravityBank(),
].join("\n");

/** Fixed bank of one entry point in each: the high banks, clear of the other programs. */
export const ENTRY_BANKS = {
  EN_HEAD: 0o30,
  EN_NAV3: 0o31,
  EN_NAV6: 0o32,
  EN_NAV5: 0o33,
  ED_ENTRY: 0o34,
  UPLINK_ENTRY: 0o35,
  EN_NAV1: 0o36,
} as const;
