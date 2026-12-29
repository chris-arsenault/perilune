/**
 * Block II assembly for Eagle's navigation before powered descent (banks 12 and 13 of LUMINARY):
 *
 * - `UPPROC` takes Mission Control's digital uplink one key code at a time from `INLINK`
 *   (`UPRUPT`), as program P27 did: `V71E`, a block number, octal words, then `V33E`.
 * - `ORBNAV` flies the uplinked state vector forward under lunar gravity on platform axes.
 * - P63 before ignition: predicts the state at the keyed time, has the guidance work out the
 *   attitude there, turns the ship, then changes to landing-site axes and average-G navigation.
 */

import { toAgc15, toAgcDP } from "../agc";
import { MOON_J2, MOON_MU, MOON_OMEGA, MOON_RADIUS, TRANQUILITY_LAT_DEG } from "../contracts";

/** Fixed-point scales of the orbital state, as bits per unit in the low word. */
export const ORBIT_NAV_SCALES = {
  /** Position: `2^21 m` full scale. */
  POS_LO_PER_M: 128,
  /** Velocity: `2^11 m/s` full scale. */
  VEL_LO_PER_MPS: 131_072,
} as const;

/** Words in each uplinked block, in the order they are sent. */
export const UPLINK_BLOCKS = {
  /** Time tag (DP, cs), position (3 DP), velocity (3 DP), on platform axes. */
  STATE_VECTOR: { id: 1, words: 14 },
  /** Platform alignment time (DP, cs), landing site (3 DP) on platform axes, LM mass (kg). */
  LANDING_SITE: { id: 2, words: 9 },
  /** Columbia's state vector for rendezvous, laid out like the first block. */
  COLUMBIA_STATE: { id: 3, words: 14 },
} as const;

/** Stages of P63 before ignition, in `P63_PH`. 0 once the engine is lit, or outside P63. */
export const P63_STAGE = {
  SELECTED: 1,
  PREDICTING: 2,
  WAITING: 3,
  AVERAGE_G: 4,
} as const;

/** P63 will not start with less than this to go: the ship needs time to turn (s). */
export const P63_MIN_LEAD_SEC = 45;
/** Average-G navigation starts this long before ignition (s). */
export const AVERAGE_G_LEAD_SEC = 10;

/** Erasable cells, above the ones that powered descent uses. */
export const ORBIT_NAV_ERASABLE = {
  // Orbital state on platform axes (DP) and its time tag. The next 20 words are saved as one block.
  OS_RX: 0o0400,
  OS_RY: 0o0402,
  OS_RZ: 0o0404,
  OS_VX: 0o0406,
  OS_VY: 0o0410,
  OS_VZ: 0o0412,
  OS_GX: 0o0414, // Gravity at that position, scaled for the half-step kick
  OS_GY: 0o0416,
  OS_GZ: 0o0420,
  OS_T: 0o0422,
  OB_SAVE: 0o0424, // The same block, put aside while P63 looks ahead (20 words)
  OB_ON: 0o0450,

  // Landing-site block, in uplink order
  LS_T: 0o0451, // When the platform's axes matched the landing site's (DP, cs)
  LS_X: 0o0453,
  LS_Y: 0o0455,
  LS_Z: 0o0457,
  LS_MASS: 0o0461,

  HAVE_SV: 0o0462,
  HAVE_LS: 0o0463,
  P63_PH: 0o0464,
  PLAT_DRIFT: 0o0465, // Turn of the landing site since alignment (CDU units about north)
  ORB_GUID: 0o0466, // 1 asks EXEC to run guidance on the predicted state

  // Scratch, main thread only
  DM_A: 0o0467,
  DM_B: 0o0471,
  DM_R: 0o0473,
  DM_T: 0o0475,
  ON_NOW: 0o0476,
  ON_TGT: 0o0500,
  ON_TD: 0o0502,
  ON_LEFT: 0o0504,
  ON_CNT: 0o0505,
  ON_H: 0o0506,
  ON_HK: 0o0507,
  ON_HD: 0o0511,
  ON_W: 0o0513,
  ON_P: 0o0515,
  ON_PHI: 0o0517,
  ON_X: 0o0521,
  ON_Y: 0o0523,
  ON_Z: 0o0525,
  ON_VX: 0o0527,
  ON_VY: 0o0531,
  ON_VZ: 0o0533,
  ON_RET0: 0o0535,
  ON_RET1: 0o0536,
  ON_RET2: 0o0537,
  ON_RET3: 0o0540,
  ON_RET4: 0o0541,
  TGO_CS: 0o0567, // Time to ignition (cs), saturated at 163 s
  P63_ALT: 0o0570, // Height at the predicted ignition (128 m)
  QUIT_RQ: 0o0571, // The crew asked to leave P63 for P00
  LANDED_OK: 0o0572, // The crew keyed V37E68E: the ship is on the surface

  // Uplink (UPRUPT)
  UP_ST: 0o0542, // Where in the message the next key belongs
  UP_ACC: 0o0543,
  UP_CNT: 0o0544,
  UP_IDX: 0o0545,
  UP_LEFT: 0o0546,
  UP_BLK: 0o0547,
  UP_RDY: 0o0550, // Block waiting to be taken over by ORBNAV
  UP_BUF: 0o0551, // 14 words
} as const;

const DP_ONE = 2 ** 28;

function dpWords(value: number): string {
  const [hi, lo] = toAgcDP(Math.round(value));
  const oct = (w: number) => w.toString(8).padStart(5, "0");
  return `OCT     ${oct(hi)}\n        OCT     ${oct(lo)}`;
}

const dpFraction = (value: number): string => dpWords(value * DP_ONE);

// ---- Gravity: a = -r G(r^2), with G a quartic in w = 16 (r^2 / 2^42 - S0) ----
const R_FULL_M = 2 ** 21;
const GRAVITY_ALT_MIN_M = 5_000;
const GRAVITY_ALT_MAX_M = 125_000;
const GRAVITY_DEGREE = 4;

const radiusSquared = (altM: number): number => ((MOON_RADIUS + altM) / R_FULL_M) ** 2;
const GRAVITY_S0 = (radiusSquared(GRAVITY_ALT_MIN_M) + radiusSquared(GRAVITY_ALT_MAX_M)) / 2;

/** `a / r`, scaled so that times the position fraction it gives 256 x the kick in `2^11 m/s`. */
function gravityOverRadius(w: number): number {
  const r = R_FULL_M * Math.sqrt(GRAVITY_S0 + w / 16);
  const perSec2 = (MOON_MU / r ** 3) * (1 + 1.5 * MOON_J2 * (MOON_RADIUS / r) ** 2);
  return perSec2 * (R_FULL_M / 2 ** 11) * 2.048 * 256;
}

/** Power-series coefficients of the polynomial through the Chebyshev points. */
function gravityCoefficients(): number[] {
  const halfRange = 16 * (radiusSquared(GRAVITY_ALT_MAX_M) - GRAVITY_S0);
  const n = GRAVITY_DEGREE + 1;
  const nodes = Array.from(
    { length: n },
    (_, k) => halfRange * Math.cos((Math.PI * (k + 0.5)) / n)
  );
  const divided = nodes.map(gravityOverRadius);
  for (let order = 1; order < n; order++) {
    for (let k = n - 1; k >= order; k--) {
      divided[k] = (divided[k] - divided[k - 1]) / (nodes[k] - nodes[k - order]);
    }
  }
  let poly = [divided[n - 1]];
  for (let k = n - 2; k >= 0; k--) {
    const next = [divided[k], ...poly];
    poly.forEach((c, i) => {
      next[i] -= c * nodes[k];
    });
    poly = next;
  }
  return poly;
}

const GRAVITY_C = gravityCoefficients();

const LAT_RAD = (TRANQUILITY_LAT_DEG * Math.PI) / 180;
const OMEGA_NORTH = MOON_OMEGA * Math.cos(LAT_RAD);
const OMEGA_UP_RATIO = Math.tan(LAT_RAD);

const AXES = ["X", "Y", "Z"] as const;

/** Move a double word through A and L. */
const copyDp = (from: string, to: string): string =>
  `        DCA     ${from}\n        DXCH    ${to}\n`;

/** `DM_R = a x b`, both double precision. */
const multiply = (a: string, b: string): string =>
  `${copyDp(a, "DM_A")}${copyDp(b, "DM_B")}        TC      DMP\n`;

const addTo = (cell: string): string => `        DCA     DM_R\n        DAS     ${cell}\n`;
const subtractFrom = (cell: string): string => `        DCS     DM_R\n        DAS     ${cell}\n`;
const doubleCell = (cell: string, times: number): string =>
  `        DCA     ${cell}\n        DAS     ${cell}\n`.repeat(times);

export const orbitNavErasableEquates = (): string =>
  Object.entries(ORBIT_NAV_ERASABLE)
    .map(([name, addr]) => `${name.padEnd(14, " ")} EQUALS  0o${addr.toString(8).padStart(4, "0")}`)
    .join("\n");

export const ORBIT_NAV_SOURCE = `
# ==============================================================================
# BANK 12 (SWITCHED 0o2000..0o3777): ORBITAL NAVIGATION, P63 BEFORE IGNITION
# ==============================================================================
        BANK    12
        SETLOC  2000

        ROUTINE ORBNAV
# ---- Every 200 ms in P00, P30, P40 and in P63 until average-G, main thread ----
ORBNAV_ENTRY:
        QXCH    ON_RET0
        # The clock ticked as this job was scheduled, so it is exact here
        DCA     TIME2
        DXCH    ON_NOW
        CA      ZERO
        TS      ORB_GUID

        # Take over a block that the uplink has finished
        CA      UP_RDY
        BZF     ON_HAVE
        AD      QM_ONE
        BZF     ON_TAKE_SV
        CA      Q_NINE
        TS      ON_CNT
ON_LS_LP:
        CA      ON_CNT
        AD      QM_ONE
        TS      ON_CNT
        INDEX   ON_CNT
        CA      UP_BUF
        INDEX   ON_CNT
        TS      LS_T
        CA      ON_CNT
        BZF     ON_LS_DONE
        TCF     ON_LS_LP
ON_LS_DONE:
        CA      LS_MASS
        TS      MASS_EST
        CA      Q_ONE
        TS      HAVE_LS
        CA      ZERO
        TS      UP_RDY
        TCF     ON_HAVE
ON_TAKE_SV:
        CA      Q_TWELVE
        TS      ON_CNT
ON_SV_LP:
        CA      ON_CNT
        AD      QM_ONE
        TS      ON_CNT
        INDEX   ON_CNT
        CA      UP_BUF + 2
        INDEX   ON_CNT
        TS      OS_RX
        CA      ON_CNT
        BZF     ON_SV_DONE
        TCF     ON_SV_LP
ON_SV_DONE:
        DCA     UP_BUF
        DXCH    OS_T
        TC      GRAVITY
        CA      ZERO
        TS      OB_ON
        TS      UP_RDY
        CA      Q_ONE
        TS      HAVE_SV

ON_HAVE:
        CA      HAVE_SV
        BZF     ON_DONE
        # Back from looking ahead: carry on from the saved present
        CA      OB_ON
        BZF     ON_PROG
        CA      P63_PH
        AD      QM_TWO
        BZF     ON_PROG
        TC      RESTORE
ON_PROG:
        CA      PROG_ID
        AD      QM_63
        BZF     P63_PRE
        # This navigation does not feel the engine, so a burn makes the state vector useless
        CA      DPS_IGN_FLG
        BZF     ON_COAST
        CA      ZERO
        TS      HAVE_SV
        TCF     ON_DONE
ON_COAST:
        TC      TO_NOW
ON_DONE:
        QXCH    ON_RET0
        RETURN

# ---- P63 from selection to average-G ----
        ROUTINE P63PRE
P63_PRE:
        # Nothing accelerates the ship yet: drop the accelerometer noise and owed cycles
        CA      ZERO
        TS      NAV_CATCHUP
        TS      PIPAX
        TS      PIPAY
        TS      PIPAZ
        READ    CHAN_MODE_FLAGS
        MASK    Q_BIT_STOP
        BZF     P63_QUIT                # ENGINE STOP
        TC      TIME_TO_GO
        CA      P63_PH
        AD      QM_TWO
        BZF     P63_AHEAD
        BZMF    P63_START

        # Stage 3: keep the state current, and start average-G shortly before ignition
        TC      TO_NOW
        CA      ON_CNT
        BZF     P63_LATE                # Not caught up yet
        CA      TGO_CS
        AD      QM_AVG_G
        BZMF    P63_AVG_G
        TCF     P63_SHOW
P63_LATE:
        CA      TGO_CS
        BZMF    P63_REFUSE_T
        TCF     P63_SHOW

P63_START:
        CA      TGO_CS
        AD      QM_MIN_LEAD
        BZMF    P63_REFUSE_T            # No time left to turn the ship
        TC      SAVE
        CA      Q_TWO
        TS      P63_PH

        # Stage 2: run a copy of the state on to one cycle before ignition
P63_AHEAD:
        DCA     EXT_TIG_HI
        DXCH    ON_TGT
        CA      ZERO
        ZL
        DXCH    ON_TD
        CS      Q_20
        TS      ON_TD + 1
        DCA     ON_TD
        DAS     ON_TGT
        TC      ADVANCE
        CA      ON_CNT
        BZF     P63_SHOW
        TC      LAST_STEP
        TC      TO_SITE
        # Refuse a state that powered descent could not start from
        CA      NAV_RX
        AD      QM_X_MIN
        BZMF    P63_REFUSE_G
        CA      P63_ALT
        AD      QM_ALT_MAX
        BZMF    P63_IN_REACH
        TCF     P63_REFUSE_G
P63_IN_REACH:
        CA      Q_THREE
        TS      P63_PH
        CA      Q_ONE
        TS      ORB_GUID                # EXEC runs the guidance once on this state
        TCF     ON_DONE

P63_AVG_G:
        TC      LAST_STEP
        TC      TO_SITE
        CA      Q_FOUR
        TS      P63_PH
        TCF     ON_DONE

P63_REFUSE_G:
        CA      Q_ALM_1410              # Guidance has no answer from here
        TCF     P63_REFUSE
P63_REFUSE_T:
        CA      Q_ALM_1703              # Too close to ignition
P63_REFUSE:
        TS      LAST_ALARM
P63_QUIT:
        CA      ZERO
        TS      P63_PH
        TS      HAVE_TIG
        TS      TGO_WORD
        TS      PROG_ID
        TCF     ON_DONE

P63_SHOW:
        # Time to ignition (s), unless an alarm or a data load has the registers
        CA      LAST_ALARM
        BZF     P63_SHOW_K
        TCF     ON_DONE
P63_SHOW_K:
        CA      KEY_MODE
        AD      QM_FOUR
        BZF     ON_DONE
        CA      TGO_SEC
        TS      DSKY_R1
        CA      ZERO
        TS      DSKY_R2
        TS      DSKY_R3
        TCF     ON_DONE

# ---- Before each average-G navigation cycle once the landing site is aboard ----
        ROUTINE PREGUID
PREGUID_ENTRY:
        QXCH    ON_RET0
        DCA     TIME2
        DXCH    ON_NOW
${copyDp("ON_NOW", "ON_TD")}        TC      SITE_TURN
        CA      P63_PH
        BZF     ON_DONE
        # Waiting for ignition
        READ    CHAN_MODE_FLAGS
        MASK    Q_BIT_STOP
        BZF     P63_QUIT
        TC      TIME_TO_GO
        CA      TGO_CS
        BZMF    PG_AT_TIG
        TCF     ON_DONE
PG_AT_TIG:
        AD      Q_300
        BZMF    P63_REFUSE_T            # 3 s late and still not pointed
        READ    CHAN_MODE_FLAGS         # Only PGNS AUTO turns the ship to where guidance wants
        MASK    Q_MODE_MASK
        BZF     PG_CHK_ROLL
        TCF     ON_DONE
PG_CHK_ROLL:
        CA      DAP_ERR_X
        TC      ON_ABS
        AD      QM_455
        BZMF    PG_CHK_PITCH
        TCF     ON_DONE
PG_CHK_PITCH:
        CA      DAP_ERR_Y
        TC      ON_ABS
        AD      QM_455
        BZMF    PG_IGNITE
        TCF     ON_DONE
PG_IGNITE:
        INHINT                          # Too late to quit from here on
        CA      QUIT_RQ
        BZF     PG_LIGHT
        RELINT
        TCF     ON_DONE
PG_LIGHT:
        CA      ZERO                    # Guidance now commands the engine too
        TS      P63_PH
        RELINT
        TCF     ON_DONE
ON_ABS: BZMF    ON_ABS_NEG
        RETURN
ON_ABS_NEG:
        COM
        RETURN

# ---- TIME_TO_GO: keyed ignition time - now -> TGO_CS (saturated) and TGO_SEC ----
TIME_TO_GO:
        QXCH    ON_RET1
${copyDp("EXT_TIG_HI", "ON_TD")}        DCS     ON_NOW
        DAS     ON_TD
        # Seconds: 163.84 per high word
        CA      ON_TD
        BZMF    TG_SHORT
        AD      QM_99
        BZMF    TG_LONG
        CA      Q_MAX
        TS      TGO_SEC
        TCF     TG_CS
TG_LONG:
        CA      ON_TD
        MP      Q_164
        LXCH    TGO_SEC
        CA      ON_TD
        MP      QM_2621
        ADS     TGO_SEC
        CA      ON_TD + 1
        MP      Q_164
        ADS     TGO_SEC
        TCF     TG_CS
TG_SHORT:
        CA      ON_TD + 1
        BZMF    TG_NONE
        MP      Q_164
        TS      TGO_SEC
        TCF     TG_CS
TG_NONE:
        CA      ZERO
        TS      TGO_SEC
TG_CS:
        TC      SINGLE
        TS      TGO_CS
        QXCH    ON_RET1
        RETURN

# ---- SINGLE: A = ON_TD as one word of centiseconds, saturated at 163 s ----
SINGLE:
        CCS     ON_TD
        TCF     SG_POS                  # A = high word - 1
        TCF     SG_LOW
        TCF     SG_NEG
SG_LOW: CA      ON_TD + 1
        RETURN
SG_POS: BZF     SG_ONE
        CA      Q_MAX
        RETURN
SG_ONE: CA      ON_TD + 1
        BZF     SG_P_SAT
        BZMF    SG_P_ADD
SG_P_SAT:
        CA      Q_MAX
        RETURN
SG_P_ADD:
        AD      Q_8192
        AD      Q_8192
        RETURN
SG_NEG: BZF     SG_M_ONE
        CS      Q_MAX
        RETURN
SG_M_ONE:
        CA      ON_TD + 1
        BZMF    SG_M_SAT
        AD      QM_8192
        AD      QM_8192
        RETURN
SG_M_SAT:
        CS      Q_MAX
        RETURN

# ---- TO_NOW: bring the state up to date in whole steps ----
TO_NOW:
        QXCH    ON_RET2
${copyDp("ON_NOW", "ON_TGT")}        TC      ADVANCE
        QXCH    ON_RET2
        RETURN

# ---- ADVANCE: up to five 4 s steps toward ON_TGT. ON_CNT = 1 once less than a step is left ----
ADVANCE:
        QXCH    ON_RET3
        CA      Q_SIX
        TS      ON_CNT
AD_LOOP:
${copyDp("ON_TGT", "ON_TD")}        DCS     OS_T
        DAS     ON_TD
        TC      SINGLE
        TS      ON_LEFT
        AD      QM_399
        BZMF    AD_CLOSE
        CA      ON_CNT
        AD      QM_ONE
        TS      ON_CNT
        BZF     AD_OUT                  # The rest waits for the next cycle
        CA      Q_400
        TS      ON_H
        TC      STEP
        TCF     AD_LOOP
AD_CLOSE:
        CA      Q_ONE
        TS      ON_CNT
AD_OUT: QXCH    ON_RET3
        RETURN

# ---- LAST_STEP: the remaining part of a step, so the state is exactly at ON_TGT ----
LAST_STEP:
        CA      ON_LEFT
        BZMF    LS_NONE
        TS      ON_H
        TCF     STEP
LS_NONE:
        RETURN

# ---- STEP: half kick, drift, half kick over ON_H centiseconds ----
STEP:
        QXCH    ON_RET1
        CA      ON_H
        MP      Q_2560
        DXCH    ON_HK
        CA      ON_H
        MP      Q_2621
        DXCH    ON_HD
        CA      ON_H
        MP      Q_7210
        TS      DM_T
        CA      ZERO
        LXCH    DM_T
        DAS     ON_HD
${AXES.map(
  (a) =>
    multiply(`OS_G${a}`, "ON_HK") +
    addTo(`OS_V${a}`) +
    multiply(`OS_V${a}`, "ON_HD") +
    addTo(`OS_R${a}`)
).join("")}        CA      ZERO
        TS      ON_TD
        CA      ON_H
        TS      ON_TD + 1
        DCA     ON_TD
        DAS     OS_T
        TC      GRAVITY
${AXES.map((a) => multiply(`OS_G${a}`, "ON_HK") + addTo(`OS_V${a}`)).join("")}        QXCH    ON_RET1
        RETURN

# ---- GRAVITY: OS_G = -OS_R x G(|OS_R|^2) ----
GRAVITY:
        QXCH    ON_RET4
${copyDp("Q_MS0", "ON_W")}${AXES.map((a) => multiply(`OS_R${a}`, `OS_R${a}`) + addTo("ON_W")).join(
  ""
)}${doubleCell("ON_W", 4)}${copyDp(`Q_G${GRAVITY_DEGREE}`, "ON_P")}${Array.from(
  { length: GRAVITY_DEGREE },
  (_, i) =>
    multiply("ON_P", "ON_W") +
    `        DCA     Q_G${GRAVITY_DEGREE - 1 - i}\n        DAS     DM_R\n` +
    copyDp("DM_R", "ON_P")
).join("")}${AXES.map(
  (a) => multiply(`OS_R${a}`, "ON_P") + `        DCS     DM_R\n        DXCH    OS_G${a}\n`
).join(
  ""
)}        # The Moon's flattening also pulls toward its equator, which lies off platform Y by the latitude
        CA      OS_GZ
        MP      QM_LEAN
        AD      OS_GY
        TS      DM_A
        CA      ZERO
        TS      DM_A + 1
${copyDp("Q_POLAR", "DM_B")}        TC      DMP
${addTo("OS_GY")}        QXCH    ON_RET4
        RETURN

# ---- DMP: DM_R = DM_A x DM_B (fractions, double precision) ----
DMP:
        CA      ZERO
        TS      DM_R
        CA      DM_A + 1
        MP      DM_B
        TS      DM_R + 1
        CA      DM_A
        MP      DM_B + 1
        TS      DM_T
        CA      ZERO
        LXCH    DM_T
        DAS     DM_R
        CA      DM_A
        MP      DM_B
        DAS     DM_R
        RETURN

# ---- SAVE / RESTORE: put the orbital state aside while looking ahead ----
SAVE:
        CA      Q_20
        TS      ON_CNT
SV_LOOP:
        CA      ON_CNT
        AD      QM_ONE
        TS      ON_CNT
        INDEX   ON_CNT
        CA      OS_RX
        INDEX   ON_CNT
        TS      OB_SAVE
        CA      ON_CNT
        BZF     SV_DONE
        TCF     SV_LOOP
SV_DONE:
        CA      Q_ONE
        TS      OB_ON
        RETURN
RESTORE:
        CA      Q_20
        TS      ON_CNT
RS_LOOP:
        CA      ON_CNT
        AD      QM_ONE
        TS      ON_CNT
        INDEX   ON_CNT
        CA      OB_SAVE
        INDEX   ON_CNT
        TS      OS_RX
        CA      ON_CNT
        BZF     RS_DONE
        TCF     RS_LOOP
RS_DONE:
        CA      ZERO
        TS      OB_ON
        RETURN

# ---- SITE_TURN: how far the Moon has turned the landing site since alignment, at time ON_TD.
#      ON_PHI = angle / 8 (rad), PLAT_DRIFT = the same in CDU units ----
SITE_TURN:
        QXCH    ON_RET1
        DCS     LS_T
        DAS     ON_TD
${multiply("ON_TD", "Q_PHI")}${copyDp("DM_R", "ON_PHI")}${multiply("ON_PHI", "Q_2_PI")}${doubleCell("DM_R", 2)}        # Round to a whole CDU unit
        CA      DM_R + 1
        DOUBLE
        TS      DM_T                    # Skips on overflow, with A = +1 or -1
        TCF     ST_WHOLE
        ADS     DM_R
ST_WHOLE:
        CA      DM_R
        TS      PLAT_DRIFT
        QXCH    ON_RET1
        RETURN

# ---- TO_SITE: OS state -> NAV_R, NAV_V on axes at the landing site that turn with the Moon ----
TO_SITE:
        QXCH    ON_RET2
${copyDp("OS_T", "ON_TD")}        TC      SITE_TURN
        # Platform X is west, Y south, Z up: turn them to east, north, up
        DCS     OS_RX
        DXCH    ON_X
        DCS     OS_RY
        DXCH    ON_Y
${copyDp("OS_RZ", "ON_Z")}        DCS     OS_VX
        DXCH    ON_VX
        DCS     OS_VY
        DXCH    ON_VY
${copyDp("OS_VZ", "ON_VZ")}        # Three shears turn the vectors about north without changing their length
${["ON_", "ON_V"]
  .map((v) => {
    const shear = multiply("ON_PHI", `${v}Z`) + doubleCell("DM_R", 2) + subtractFrom(`${v}X`);
    const lift = multiply("ON_PHI", `${v}X`) + doubleCell("DM_R", 3) + addTo(`${v}Z`);
    return shear + lift + shear;
  })
  .join("")}        # The Moon's axis leans from north by the site's latitude
        CA      ON_PHI + 1
        MP      Q_LEAN8
        TS      DM_T
        CA      ON_PHI
        MP      Q_LEAN8
        DXCH    DM_R
        CA      ZERO
        LXCH    DM_T
        DAS     DM_R
${copyDp("DM_R", "ON_W")}${multiply("ON_W", "ON_X")}${subtractFrom("ON_Y")}${multiply("ON_W", "ON_VX")}${subtractFrom("ON_VY")}        # Take off the speed of the turning axes
${multiply("ON_Z", "Q_OM_N")}${subtractFrom("ON_VX")}${multiply("ON_X", "Q_OM_N")}${addTo("ON_VZ")}${multiply("ON_X", "Q_OM_U")}${subtractFrom("ON_VY")}        # Measure from the landing site
        DCA     LS_X
        DAS     ON_X
        DCA     LS_Y
        DAS     ON_Y
        DCS     LS_Z
        DAS     ON_Z
        # Height above the site's level: z + x^2 / 2R, in 128 m units
        CA      ON_X
        MP      ON_X
        MP      Q_CURVE
        AD      ON_Z
        TS      P63_ALT
        CA      ON_X
        TC      ON_ABS
        AD      QM_4095
        BZMF    TS_FITS
        TCF     P63_REFUSE_G            # Beyond the range of the landing navigation
TS_FITS:
${doubleCell("ON_X", 2)}${doubleCell("ON_Y", 2)}${doubleCell("ON_Z", 2)}${copyDp("ON_X", "NAV_RX")}${copyDp("ON_Y", "NAV_RY")}${copyDp("ON_Z", "NAV_RZ")}${copyDp("ON_VX", "NAV_VX")}${copyDp("ON_VY", "NAV_VY")}${copyDp("ON_VZ", "NAV_VZ")}        QXCH    ON_RET2
        RETURN

# ---- Bank 12 Constants ----
Q_ONE:          DEC     1
QM_ONE:         DEC     -1
Q_TWO:          DEC     2
QM_TWO:         DEC     -2
Q_THREE:        DEC     3
Q_FOUR:         DEC     4
QM_FOUR:        DEC     -4
Q_SIX:          DEC     6
Q_NINE:         DEC     9
Q_TWELVE:       DEC     12
Q_20:           DEC     20
QM_63:          DEC     -63
QM_99:          DEC     -99
Q_164:          DEC     164             # 1/100 x 16384, and seconds per high word of time
QM_2621:        DEC     -2621           # (163.84 - 164) x 16384
Q_300:          DEC     300
QM_399:         DEC     -399
Q_400:          DEC     400
QM_455:         DEC     -455
Q_2560:         DEC     2560            # 0.01 / 4.096 / 256 x 2^28
Q_2621:         DEC     2621            # 0.01 / 1024 x 2^28 = 2621.44
Q_7210:         DEC     7210            # The 0.44, rounded up
QM_4095:        DEC     -4095
Q_8192:         DEC     8192
QM_8192:        DEC     -8192
Q_MAX:          DEC     16383
QM_AVG_G:       DEC     ${-AVERAGE_G_LEAD_SEC * 100}
QM_MIN_LEAD:    DEC     ${-P63_MIN_LEAD_SEC * 100}
QM_X_MIN:       DEC     ${-Math.round(300_000 / 32)}           # Ignition at least 300 km out
QM_ALT_MAX:     DEC     ${-Math.round(30_000 / 128)}            # and below 30 km
Q_CURVE:        DEC     ${Math.round((R_FULL_M / (2 * MOON_RADIUS)) * 16_384)}
Q_LEAN8:        DEC     ${Math.round(OMEGA_UP_RATIO * 8 * 16_384)}            # tan(latitude) x 8
QM_LEAN:        DEC     ${-Math.round(OMEGA_UP_RATIO * 16_384)}
Q_MODE_MASK:    OCT     14
Q_BIT_STOP:     OCT     00002
Q_ALM_1410:     OCT     01410
Q_ALM_1703:     OCT     01703
Q_PHI:          ${dpFraction((OMEGA_NORTH * 0.01 * DP_ONE) / 8)}
Q_2_PI:         ${dpFraction(2 / Math.PI)}
Q_OM_N:         ${dpFraction(OMEGA_NORTH * 1_024)}
Q_OM_U:         ${dpFraction(OMEGA_NORTH * OMEGA_UP_RATIO * 1_024)}
Q_POLAR:        ${dpFraction(3 * MOON_J2 * (MOON_RADIUS / (MOON_RADIUS + 30_000)) ** 2)}
Q_MS0:          ${dpFraction(-GRAVITY_S0)}
${GRAVITY_C.map((c, i) => `Q_G${i}:           ${dpFraction(c)}`).join("\n")}

# ==============================================================================
# BANK 13 (SWITCHED 0o2000..0o3777): DIGITAL UPLINK
# ==============================================================================
        BANK    13
        SETLOC  2000

# ---- UPPROC: one key code from the uplink (UPRUPT) ----
        ROUTINE UPPROC
UPPROC_ENTRY:
        QXCH    I_RET0
        CA      ZERO
        XCH     INLINK
        TS      I_TMP1
        MASK    U_LO5
        TS      I_TMP0                  # The key code
        # The middle five bits are its complement: (31 - code) x 32
        MP      U_32
        LXCH    I_TMP2
        CA      I_TMP1
        MASK    U_MID5
        AD      I_TMP2
        AD      UM_992
        BZF     UP_CHK_TOP
        TCF     UP_REJECT
UP_CHK_TOP:
        # The top five bits repeat it: five left rotations bring them down
        CA      I_TMP1
        TS      CYL
${"        CA      CYL\n        TS      CYL\n".repeat(4)}        CA      CYL
        MASK    U_LO5
        TS      I_TMP2
        CA      I_TMP0
        SU      I_TMP2
        BZF     UP_GOOD
        TCF     UP_REJECT
UP_GOOD:
        CA      I_TMP0
        AD      UM_KEY_VERB
        BZF     UP_VERB
        CA      I_TMP0
        AD      UM_KEY_ENTR
        BZF     UP_ENTER
        CA      I_TMP0
        AD      UM_KEY_ZERO
        BZF     UP_ZERO
        CA      I_TMP0
        AD      UM_SEVEN
        BZMF    UP_DIGIT
        TCF     UP_REJECT
UP_ZERO:
        CA      ZERO
        TS      I_TMP0
UP_DIGIT:
        CA      UP_ST
        BZF     UP_REJECT
        CA      UP_ACC                  # Shift the word left by one octal digit
        TS      CYL
        CA      CYL
        TS      CYL
        CA      CYL
        TS      CYL
        CA      CYL
        AD      I_TMP0
        TS      UP_ACC
        INCR    UP_CNT
        TCF     UP_DONE

UP_VERB:
        # A verb opens the message, and closes it once the data is in
        CA      UP_ST
        AD      UM_FIVE
        BZF     UP_VERB_END
        CA      U_ONE
        TCF     UP_VERB_ST
UP_VERB_END:
        CA      U_FOUR
UP_VERB_ST:
        TS      UP_ST
        TCF     UP_NEXT

UP_ENTER:
        CA      UP_ST
        AD      UM_ONE
        BZF     UP_V71
        AD      UM_ONE
        BZF     UP_BLOCK
        AD      UM_ONE
        BZF     UP_WORD
        AD      UM_ONE
        BZF     UP_V33
        TCF     UP_REJECT

UP_V71: # Only in P00 with the keyboard free, and with the last block taken
        CA      UP_ACC
        AD      UM_O71
        BZF     UP_V71_OK
        TCF     UP_REJECT
UP_V71_OK:
        CA      PROG_ID
        AD      KEY_MODE
        AD      UP_RDY
        BZF     UP_OPEN
        TCF     UP_REJECT
UP_OPEN:
        CA      U_71
        TS      DSKY_VERB
        CA      U_TWO
        TS      UP_ST
        TCF     UP_NEXT

UP_BLOCK:
        CA      UP_ACC
        TS      UP_BLK
        AD      UM_ONE
        BZF     UP_BLK_SV
        AD      UM_ONE
        BZF     UP_BLK_LS
        AD      UM_ONE
        BZF     UP_BLK_SV
        TCF     UP_REJECT
UP_BLK_SV:
        CA      U_FOURTEEN
        TCF     UP_BLK_ST
UP_BLK_LS:
        CA      U_NINE
UP_BLK_ST:
        TS      UP_LEFT
        CA      ZERO
        TS      UP_IDX
        CA      U_THREE
        TS      UP_ST
        TCF     UP_NEXT

UP_WORD:
        CA      UP_CNT
        AD      UM_FIVE
        BZF     UP_WORD_OK
        TCF     UP_REJECT
UP_WORD_OK:
        CA      UP_ACC
        INDEX   UP_IDX
        TS      UP_BUF
        INCR    UP_IDX
        CA      UP_LEFT
        AD      UM_ONE
        TS      UP_LEFT
        BZF     UP_FULL
        TCF     UP_NEXT
UP_FULL:
        CA      U_FIVE
        TS      UP_ST
        TCF     UP_NEXT

UP_V33:
        CA      UP_ACC
        AD      UM_O33
        BZF     UP_ACCEPT
        TCF     UP_REJECT
UP_ACCEPT:
        CA      UP_BLK
        AD      UM_THREE
        BZF     UP_CM
        CA      UP_BLK
        TS      UP_RDY
        TCF     UP_CLOSE

UP_CM:  # Columbia's state waits in its own buffer for the rendezvous programs
        CA      U_THIRTEEN
UP_CM_LP:
        TS      I_TMP0
        INDEX   I_TMP0
        CA      UP_BUF
        INDEX   I_TMP0
        TS      CM_BUF
        CCS     I_TMP0
        TCF     UP_CM_LP
        CA      U_ONE
        TS      CM_NEW
        TCF     UP_CLOSE

UP_REJECT:
        CA      U_ONE
        TS      DSKY_OPRERR
UP_CLOSE:
        CA      ZERO
        TS      UP_ST
        CA      DISP_VERB
        TS      DSKY_VERB
UP_NEXT:
        CA      ZERO
        TS      UP_ACC
        TS      UP_CNT
UP_DONE:
        QXCH    I_RET0
        RETURN

# ---- Bank 13 Constants ----
U_ONE:          DEC     1
UM_ONE:         DEC     -1
U_TWO:          DEC     2
U_THREE:        DEC     3
U_FOUR:         DEC     4
U_FIVE:         DEC     5
UM_FIVE:        DEC     -5
UM_SEVEN:       DEC     -7
U_NINE:         DEC     9
U_FOURTEEN:     DEC     14
U_THIRTEEN:     DEC     13
UM_THREE:       DEC     -3
U_32:           DEC     32
U_71:           DEC     71
UM_992:         DEC     -992
U_LO5:          OCT     00037
U_MID5:         OCT     01740
UM_O71:         DEC     -57
UM_O33:         DEC     -27
UM_KEY_VERB:    DEC     -17
UM_KEY_ENTR:    DEC     -28
UM_KEY_ZERO:    DEC     -16
`;

/** Key codes the uplink uses, as the DSKY sends them. */
const UPLINK_KEY = { VERB: 0o21, ENTR: 0o34, ZERO: 0o20 } as const;

/** One uplink word: the key code, its complement, and the code again. */
function uplinkWord(keyCode: number): number {
  return (keyCode << 10) | ((~keyCode & 0o37) << 5) | keyCode;
}

/** The key codes that load `words` as block `id`: `V71E`, the block number, the data, `V33E`. */
export function encodeUplink(id: number, words: readonly number[]): number[] {
  const digits = (octal: string) =>
    [...octal].map((d) => (d === "0" ? UPLINK_KEY.ZERO : Number(d)));
  const { VERB, ENTR } = UPLINK_KEY;
  return [
    VERB,
    ...digits("71"),
    ENTR,
    ...digits(id.toString(8)),
    ENTR,
    ...words.flatMap((w) => [...digits(w.toString(8).padStart(5, "0")), ENTR]),
    VERB,
    ...digits("33"),
    ENTR,
  ].map(uplinkWord);
}

const dp = (value: number): [number, number] => toAgcDP(Math.round(value));

/** State-vector block. Position (m) and velocity (m/s) from the Moon's centre on platform axes. */
export function encodeStateVector(
  tSec: number,
  posM: readonly number[],
  velMps: readonly number[]
): number[] {
  return [
    ...dp(tSec * 100),
    ...posM.flatMap((m) => dp(m * ORBIT_NAV_SCALES.POS_LO_PER_M)),
    ...velMps.flatMap((v) => dp(v * ORBIT_NAV_SCALES.VEL_LO_PER_MPS)),
  ];
}

/** Landing-site block. The site is measured from the Moon's centre on platform axes at `tAlignSec`. */
export function encodeLandingSite(
  tAlignSec: number,
  siteM: readonly number[],
  lmMassKg: number
): number[] {
  return [
    ...dp(tAlignSec * 100),
    ...siteM.flatMap((m) => dp(m * ORBIT_NAV_SCALES.POS_LO_PER_M)),
    toAgc15(Math.round(lmMassKg)),
  ];
}
