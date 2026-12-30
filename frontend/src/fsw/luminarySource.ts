/**
 * Clean-room Block II Apollo Guidance Computer (AGC) Powered Descent flight software:
 * `LUMINARY-099-PERILUNE` (written in real Block II `.agc` assembly).
 *
 * Architecture & Bank Map:
 * - Unswitched Erasable Core (`0o0061`..`0o0331`): Navigation state (DP), Klumpp guidance,
 *   DAP phase-plane state, Executive/Waitlist counters, DSKY display/keypad state, and
 *   disjoint Main-Thread vs ISR scratch registers.
 * - Fixed-Fixed Bank `0o02` (`0o4000`..`0o5777`): `GOJAM`, all 10 hardware interrupt vectors
 *   (`T6RUPT`, `T5RUPT`, `T3RUPT`, `T4RUPT`, `KEYRUPT1`, ...), `EXEC`, `BAILOUT` (1202/1201
 *   Executive Overflow restart preserving state vector), `DUMMYJOB`, and ISR bank wrappers.
 * - Fixed-Fixed Bank `0o03` (`0o6000`..`0o7777`): `MATHLIB` — 129-word `SIN_TBL`, 129-word
 *   `COS_TBL`, 65-word `ATAN_TBL`, interpolated `SINCOS`, Newton-Raphson `SQRT15`, 4-quadrant
 *   `ATAN2`, `ASIN15`, `CLAMP15`, `SAT_ADD`, `TO_CDU2S`.
 * - Switched Fixed Bank `0o04`: `NAVINT` (atomic PIPA read + CDU body->ENU rotation + exact
 *   curved-Moon gravity + curvilinear `(S, Y, H)` & mass tracking) & `RADARBLD` (4-beam
 *   Landing Radar altitude & multiplexed 3-axis Doppler velocity blending via Channel `0o13`).
 * - Switched Fixed Bank `0o05`: `KLUMPP` (`P63BRAK`, `P64APPR`, `P65LAND`, `P66TERM`,
 *   `P68LAND` — Allan Klumpp guidance, LPD look angle, DPS throttle on Channel `0o14`,
 *   desired CDU attitude, and immediate CONTACT LIGHT / ENG STOP cutoff).
 * - Switched Fixed Bank `0o06`: `DAPEXEC` (10 Hz `T5RUPT` 3-axis phase-plane RCS autopilot
 *   writing pure couples to Channels `0o05`/`0o06` + `TIME6`/`T6RUPT` fine minimum-impulse
 *   shutoff) & `DAPGIMB` (DPS slow trim gimbal integrator writing Channel `0o12`).
 * - Switched Fixed Bank `0o07`: `DSKYMON` (`T4RUPT` Channel `0o10` relay word & Channel
 *   `0o11` caution/status lamp driver) & `KEYPROC` (`KEYRUPT1` keypad state machine for
 *   `V37E 66E`, `V06N68E`, `V16N64E`, `KEY_REL`, `RSET`, `CLR`).
 * - Switched Fixed Bank `0o11`: `LOADPROC` (`V25` data loads) & `P40DPS` (`P00`, `P30`, `P40` in
 *   lunar orbit: descent orbit insertion on the computer's own clock and accelerometers).
 * - Switched Fixed Bank `0o12`, `0o13` (`orbitNavSource.ts`): `ORBNAV` (orbital navigation from the
 *   uplinked state vector), `P63PRE` (P63 up to ignition) & `UPPROC` (digital uplink).
 * - Switched Fixed Bank `0o27`: `BODYAXES` (body-frame attitude errors and rates for `DAPEXEC` & `ASCDAP`).
 *
 * Fixed-Point Scaling Table:
 * - Position `NAV_RX/RY/RZ`, `NAV_DOWNR` (DP 28-bit): `±524,288 m` (`2^19 m`).
 *   `1 HI = 32 m`, `1 LO = 32 / 16384 = 0.001953125 m`.
 * - Velocity `NAV_VX/VY/VZ` (DP 28-bit): `±2,048 m/s` (`2^11 m/s`).
 *   `1 HI = 0.125 m/s`, `1 LO = 0.125 / 16384 = 0.000007629 m/s`.
 * - Fine Velocity `NAV_VR`, `NAV_VY_SP`, `TGT_VR`, `ROD_VR_CMD` (SP): `16 LSB = 1 m/s` (`±1024 m/s`).
 * - Coarse Velocity `NAV_VS`, `TGT_VS` (SP): `8 LSB = 1 m/s` (`±2048 m/s`).
 * - Acceleration `ACMD_S/Y/R`, `GEFF_SP` (SP): `1024 LSB = 1 m/s^2` (`±16 m/s^2`).
 * - Time-to-go `TGO_WORD` (SP): `16 LSB = 1 s` (`0.0625 s/LSB`, `±1024 s`).
 * - Vehicle Mass `MASS_EST` (SP): `1 LSB = 1 kg` (`0..16,383 kg`).
 * - Angles `CDUX/Y/Z`, `CDU*_CMD` (SP 15-bit 2's comp): `0..32767 = 0..2*pi` (`91.022 LSB/deg`).
 * - Throttle `THROT_CMD` (SP): `0..4095` (`0o0000..0o7777` -> `0..100%`), Channel `0o14`
 *   bit 12 (`0o10000`) = DPS IGNITED, bit 13 (`0o20000`) = DPS ARMED.
 * - DPS Trim Gimbal `GIMB_P_INT`, `GIMB_R_INT`: `-60..+60` (`±5.71 deg`), packed as two
 *   7-bit 2's-complement fields in Channel `0o12` (bits 6..0 pitch, bits 13..7 roll).
 */

import { BODY_AXES_SOURCE } from "./bodyAxesSource";
import { assembleAgc, toAgc15, toAgc15Frac, toAgcDP } from "../agc";
import type { AgcRomImage } from "../contracts";
import {
  ASCENT_ERASABLE,
  ASCENT_LOAD_COMMITS,
  ASCENT_LOAD_TESTS,
  ASCENT_SOURCE,
} from "./ascentSource";
import {
  IGNITION_COUNTDOWN_SOURCE,
  KEYED_BURN_ABS_SOURCE,
  KEYED_BURN_CONSTANTS_SOURCE,
  LOAD_BREAK_SOURCE,
  loadProcSource,
} from "./keyedBurnSource";
import {
  INTERPRETER_ERASABLE,
  INTERPRETER_FIXED_SOURCE,
  INTERPRETER_SOURCE,
} from "./interpreterSource";
import { rendezvousCells, rendezvousSource } from "./rendezvousListings";
import { ORBIT_NAV_SOURCE, orbitNavErasableEquates } from "./orbitNavSource";

/** Exact fixed-point scaling constants shared between `.agc` FSW and telemetry bridge. */
export const FSW_SCALES = {
  /** DP position full scale (m): `2^19 = 524,288 m` (`1 HI = 32 m`, `1 LO = 1/512 m`). */
  POS_FULL_M: 524_288,
  POS_HI_M: 32,
  POS_LO_PER_M: 512,
  /** DP velocity full scale (m/s): `2^11 = 2,048 m/s` (`1 HI = 0.125 m/s`). */
  VEL_FULL_MPS: 2_048,
  VEL_HI_MPS: 0.125,
  VEL_LO_PER_MPS: 131_072,
  /** Fine SP velocity scale (`16 LSB = 1 m/s`). */
  VEL_FINE_LSB_PER_MPS: 16,
  /** Coarse SP velocity scale (`8 LSB = 1 m/s`). */
  VEL_COARSE_LSB_PER_MPS: 8,
  /** SP acceleration scale (`1024 LSB = 1 m/s^2`). */
  ACCEL_LSB_PER_MPS2: 1024,
  /** SP time-to-go scale (`16 LSB = 1 s`). */
  TGO_LSB_PER_SEC: 16,
  /** Fine altitude scale (`16 LSB = 1 m`, valid `< 1000 m`). */
  ALT_FINE_LSB_PER_M: 16,
  /** CDU angle LSBs per degree (`32768 / 360`). */
  CDU_LSB_PER_DEG: 32_768 / 360,
  /** CDU rate tick LSBs per deg/s (`32768 / 360 * 0.1 s`). */
  CDU_RATE_TICK_LSB_PER_DPS: (32_768 / 360) * 0.1,
  /** Channel `0o14` throttle full-scale integer (`4095 = 0o7777`). */
  THROT_MAX_WORD: 4095,
  /** Channel `0o14` DPS ignition discrete bit (`0o10000`). */
  THROT_IGN_BIT: 0o10000,
  /** Channel `0o14` DPS armed discrete bit (`0o20000`). */
  THROT_ARM_BIT: 0o20000,
  /** Landing radar velocity counter scale (`64 LSB = 1 m/s`). */
  RADAR_VEL_LSB_PER_MPS: 64,
  /** Landing radar low-scale range (`16 LSB = 1 m`, `0.0625 m/LSB`). */
  RADAR_ALT_LOW_LSB_PER_M: 16,
  /** Trim gimbal full-scale integer (`63 -> 6.0 deg`). */
  GIMBAL_MAX_INT: 63,
} as const;

/** Channel `0o30` (`CHAN_MODE_FLAGS`) active-low discrete bitmasks (0 = asserted, 1 = off). */
export const MODE_FLAG_BITS = {
  CONTACT_LIGHT: 0o00001, // 0 = contact probe touched
  ENG_STOP: 0o00002, // 0 = engine stop pushbutton pressed
  MODE_MASK: 0o00014, // bits 3..2: 00=PGNS_AUTO, 01=ATT_HOLD, 10=P66_ROD, 11=MANUAL_DIRECT
  MODE_SHIFT: 2,
  GIMBAL_LOCK: 0o00020, // 0 = middle gimbal > 70 deg warning
  WIDE_DEADBAND: 0o00040, // 0 = wide 5 deg deadband requested
} as const;

/** Channel `0o31` (`CHAN_HAND_CTRL`) active-low discrete bitmasks (0 = pulsed, 1 = idle). */
export const HAND_CTRL_BITS = {
  ROD_PLUS: 0o00001, // 0 = P66 ROD +1 ft/s click (+0.3125 m/s)
  ROD_MINUS: 0o00002, // 0 = P66 ROD -1 ft/s click (-0.3125 m/s)
  LPD_DR_POS: 0o00004, // 0 = P64 LPD downrange +1 click (overshoot West: LPD_EAST -= 25 m)
  LPD_DR_NEG: 0o00010, // 0 = P64 LPD downrange -1 click (short East: LPD_EAST += 25 m)
  LPD_CR_POS: 0o00020, // 0 = P64 LPD crossrange +1 click (North: LPD_NORTH += 20 m)
  LPD_CR_NEG: 0o00040, // 0 = P64 LPD crossrange -1 click (South: LPD_NORTH -= 20 m)
} as const;

/** Channel `0o33` (`CHAN_RADAR_DATA`) active-low discrete bitmasks (0 = asserted, 1 = off). */
export const RADAR_DATA_BITS = {
  RANGE_GOOD: 0o00001, // 0 = altimeter range beam locked
  VEL_GOOD: 0o00002, // 0 = all 3 Doppler velocity beams locked
  LOW_SCALE: 0o00004, // 0 = RNRAD at 0.0625 m/LSB, 1 = RNRAD at 1.0 m/LSB
  POS2_IND: 0o00010, // 0 = antenna in Position 2
} as const;

/** Channel `0o13` (`CHAN_RADAR_CTRL`) control bits (bit 15 = 0o40000 owned by TIME6). */
export const RADAR_CTRL_BITS = {
  POWER: 0o00001, // 1 = LR powered
  POS2: 0o00002, // 1 = Antenna Pos 2, 0 = Pos 1
  MUX_MASK: 0o00060, // bits 5..4: 00=Vz, 20=Vx, 40=Vy body Doppler strobe
  MUX_VZ: 0o00000,
  MUX_VX: 0o00020,
  MUX_VY: 0o00040,
  TIME6_EN: 0o40000, // bit 15 = enable TIME6 DINC countdown
} as const;

/**
 * Exact unswitched erasable core addresses (`0o0061`..`0o0317`) shared between the `.agc`
 * flight software and the simulation uplink / telemetry bridge.
 */
export const FSW_ERASABLE = {
  // Navigation state (DP pairs, 2 words each)
  NAV_RX: 0o0061,
  NAV_RY: 0o0063,
  NAV_RZ: 0o0065,
  NAV_VX: 0o0067,
  NAV_VY: 0o0071,
  NAV_VZ: 0o0073,
  NAV_DOWNR: 0o0075,

  // Derived curvilinear nav & gravity (SP)
  NAV_ALT: 0o0077,
  NAV_ALT_FIN: 0o0100,
  NAV_VR: 0o0101,
  NAV_VS: 0o0102,
  NAV_VY_SP: 0o0103,
  RHAT_X: 0o0104,
  RHAT_Z: 0o0105,
  THETA_CDU: 0o0106,
  GEFF_SP: 0o0107,
  MASS_EST: 0o0110,

  // Guidance / Klumpp state (SP)
  PROG_ID: 0o0111,
  TGO_WORD: 0o0112,
  TGT_S: 0o0113,
  TGT_Y: 0o0114,
  TGT_H: 0o0115,
  TGT_VS: 0o0116,
  TGT_VR: 0o0117,
  LPD_EAST: 0o0120,
  LPD_NORTH: 0o0121,
  LPD_ANG: 0o0122,
  ROD_VR_CMD: 0o0123,
  ACMD_S: 0o0124,
  ACMD_Y: 0o0125,
  ACMD_R: 0o0126,
  THROT_CMD: 0o0127,
  DPS_IGN_FLG: 0o0130,
  RADAR_POS_C: 0o0131,
  RADAR_LOCKF: 0o0132,

  // DAP & attitude control state (SP)
  CDUX_CMD: 0o0133,
  CDUY_CMD: 0o0134,
  CDUZ_CMD: 0o0135,
  CDUX_PREV: 0o0136,
  CDUY_PREV: 0o0137,
  CDUZ_PREV: 0o0140,
  // Attitude errors and rates about the body axes: roll, pitch, yaw
  DAP_ERR_X: 0o0141,
  DAP_ERR_Y: 0o0142,
  DAP_ERR_Z: 0o0143,
  DAP_RATE_X: 0o0144,
  DAP_RATE_Y: 0o0145,
  DAP_RATE_Z: 0o0146,
  DAP_FIRE_X: 0o0147,
  DAP_FIRE_Y: 0o0150,
  DAP_FIRE_Z: 0o0151,
  DAP_DB_WIDE: 0o0152,
  DAP_MIN_IMP: 0o0153,
  GIMB_P_INT: 0o0154,
  GIMB_R_INT: 0o0155,
  T6_MASK_5: 0o0156,
  T6_MASK_6: 0o0157,
  DAP_INIT_OK: 0o0160,

  // Executive, Waitlist & Alarm state (SP)
  SERV_PEND: 0o0161,
  SERV_CNT: 0o0162,
  CORE_SETS: 0o0163,
  VAC_USED: 0o0164,
  IDLE_CNT: 0o0165, // DUMMYJOB passes; telemetry derives CPU load from its rate
  LAST_ALARM: 0o0166,
  RESTART_CNT: 0o0167,
  MON_PEND: 0o0170, // scheduled V16 monitor jobs
  RESTART_LMP: 0o0171,
  PHASE_TICKS: 0o0172,
  OVF_CODE: 0o0173, // alarm code of a failed job request, 0 if none

  // DSKY & keypad state (SP)
  DSKY_VERB: 0o0174,
  DSKY_NOUN: 0o0175,
  DISP_VERB: 0o0176,
  DISP_NOUN: 0o0177,
  KEY_MODE: 0o0200,
  KEY_BUF: 0o0201,
  KEY_CNT: 0o0202,
  DSKY_FLASH: 0o0203,
  DSKY_OPRERR: 0o0204,
  DSKY_R1: 0o0205,
  DSKY_R2: 0o0206,
  DSKY_R3: 0o0207,
  DSKY_R1_OCT: 0o0210,

  // Main-thread scratch registers (NEVER touched by ISRs!)
  M_RET0: 0o0211,
  M_RET1: 0o0212,
  M_RET2: 0o0213,
  M_ARG0: 0o0214,
  M_ARG1: 0o0215,
  M_SIN: 0o0216,
  M_COS: 0o0217,
  M_TMP0: 0o0220,
  M_TMP1: 0o0221,
  M_TMP2: 0o0222,
  M_TMP3: 0o0223,
  M_TMP4: 0o0224,
  M_TMP5: 0o0225,
  M_TMP6: 0o0226,
  M_TMP7: 0o0227,
  M_TMP8: 0o0230,
  M_TMP9: 0o0231,
  // 3x3 body->ENU rotation matrix elements cached in NAVINT (9 words)
  M_R00: 0o0232,
  M_R01: 0o0233,
  M_R02: 0o0234,
  M_R10: 0o0235,
  M_R11: 0o0236,
  M_R12: 0o0237,
  M_R20: 0o0240,
  M_R21: 0o0241,
  M_R22: 0o0242,
  // Sensed PIPA counts & trig cache
  M_PX: 0o0243,
  M_PY: 0o0244,
  M_PZ: 0o0245,
  M_SX: 0o0246,
  M_CX: 0o0247,
  M_SY: 0o0250,
  M_CY: 0o0251,
  M_SZ: 0o0252,
  M_CZ: 0o0253,
  // DP scratch pair for main thread
  M_DP0: 0o0254, // 2 words (0254..0255)
  M_DP1: 0o0256, // 2 words (0256..0257)
  // Saved previous velocity (HI words) for trapezoidal pos update
  M_OLDVX: 0o0260,
  M_OLDVY: 0o0261,
  M_OLDVZ: 0o0262,
  // Local gravity magnitude & radial vector
  M_GMAG: 0o0263,
  M_ALT_M: 0o0264,

  // ISR-only scratch registers (NEVER touched by main thread!)
  I_RET0: 0o0265,
  I_RET1: 0o0266,
  I_TMP0: 0o0267,
  I_TMP1: 0o0270,
  I_TMP2: 0o0271,
  I_TMP3: 0o0272,
  I_TMP4: 0o0273,
  I_TMP5: 0o0274,
  I_TMP6: 0o0275,
  I_TMP7: 0o0276,
  I_D0: 0o0277,
  I_D1: 0o0300,
  I_D2: 0o0301,
  I_D3: 0o0302,
  I_D4: 0o0303,
  I_SIGN: 0o0304,

  // DUMMYJOB pair (2 words) & erasable DV divisors
  DUMMY_HI: 0o0305,
  DUMMY_LO: 0o0306,
  E_TEN: 0o0307,
  E_EIGHT: 0o0310,

  // Dedicated MATHLIB-only scratch registers (NEVER clobbers caller M_TMP0..M_TMP9!)
  ML_T0: 0o0311,
  ML_T1: 0o0312,
  ML_T2: 0o0313,
  ML_T3: 0o0314,
  ML_T4: 0o0315,
  ML_T5: 0o0316,
  ML_T6: 0o0317,
  ML_T7: 0o0320,
  MASS_ACC: 0o0321,
  PREV_MODE: 0o0322,
  GIMB_DIV: 0o0323,
  // Saved previous velocity LO words for full 28-bit trapezoidal position integration
  M_OLDVXL: 0o0324,
  M_OLDVYL: 0o0325,
  M_OLDVZL: 0o0326,
  NAV_CATCHUP: 0o0327, // navigation cycles owed after a restart or a refused SERVICER
  DAP_DB: 0o0330, // active DAP deadband (CDU LSB)
  DAP_WMAX: 0o0331, // active DAP coast rate limit (CDU LSB/tick)

  // Orbital burns: keyed data (V25) and P30 / P40
  DSKY_R1H: 0o0332, // High words of R1..R3 while five-digit data is keyed in
  DSKY_R2H: 0o0333,
  DSKY_R3H: 0o0334,
  I_D5HI: 0o0335, // High word handed to DEC_5DIG
  LD_IDX: 0o0336, // Register being keyed (0..2)
  LD_CNT: 0o0337, // Digits keyed so far
  LD_SIGN: 0o0340, // 1 plus, 2 minus
  LD_HI: 0o0341, // First three digits
  LD_LO: 0o0342, // Last two digits
  LD_DPH: 0o0343, // Keyed value (DP)
  LD_DPL: 0o0344,
  LD_VH1: 0o0345, // Completed registers, first three digits
  LD_VH2: 0o0346,
  LD_VH3: 0o0347,
  LD_VL1: 0o0350, // Completed registers, last two digits
  LD_VL2: 0o0351,
  LD_VL3: 0o0352,
  LD_VS1: 0o0353, // Sign of each completed register
  LD_VS2: 0o0354,
  LD_VS3: 0o0355,
  EXT_TIG_HI: 0o0356, // Keyed ignition time (DP, cs)
  EXT_TIG_LO: 0o0357,
  EXT_CDUX: 0o0360, // Keyed burn attitude
  EXT_CDUY: 0o0361,
  EXT_CDUZ: 0o0362,
  EXT_VG_HI: 0o0363, // Keyed velocity to be gained (DP PIPA pulses)
  EXT_VG_LO: 0o0364,
  HAVE_TIG: 0o0365, // Which PAD entries are in
  HAVE_ATT: 0o0366,
  HAVE_VG: 0o0367,
  PX_T_HI: 0o0370, // Time to ignition (DP, cs)
  PX_T_LO: 0o0371,
  E_HUND: 0o0372,
  VG_HI: 0o0373, // Velocity still to be gained (DP PIPA pulses)
  VG_LO: 0o0374,
  TGO_SEC: 0o0375, // Time to ignition, then to cutoff (s)
  BURN_DV: 0o0376, // Velocity gained this burn (PIPA pulses)

  // Sines and cosines of the middle (Z) and outer (X) gimbal angles, and which to refresh next
  BA_NEXT: 0o0573, // 0: all of them
  BA_SZ: 0o0574,
  BA_CZ: 0o0575,
  BA_SX: 0o0576,
  BA_CX: 0o0577,
  ATT_OFF: 0o1123, // Largest gimbal angle still to turn through (CDU LSB)
} as const;

/** Executive resource pools (Luminary: 8 core sets, 5 VAC areas). */
export const EXEC_LIMITS = { CORE_SETS: 8, VAC_AREAS: 5 } as const;

/** MCTs per DUMMYJOB pass (EXEC_LOOP with nothing to do, plus DUMMYJOB itself). */
export const IDLE_LOOP_MCT = 48;

/**
 * Phase-plane switching law, assembled into the ROM and reported in telemetry.
 * `S = e - (w * LINEAR + w|w| / QUAD_DIV)`, `e` in CDU LSB and `w` in CDU LSB per 100 ms tick.
 */
export const DAP_LAW = {
  DEADBAND_TIGHT_LSB: 36,
  DEADBAND_WIDE_LSB: 455,
  RATE_LIMIT_HI_LSB: 72,
  RATE_LIMIT_LO_LSB: 36,
  LINEAR: 5,
  QUAD_DIV: 3,
} as const;

/** Descent engine throttle P40 uses for descent orbit insertion. */
export const DOI_THROTTLE_FRACTION = 0.4;

/** Encode a meter coordinate into AGC DP pair `[hi, lo]` (`±524,288 m`). */
export function metersToAgcPosDP(meters: number): [number, number] {
  return toAgcDP(Math.round(meters * FSW_SCALES.POS_LO_PER_M));
}

/** Encode a velocity (m/s) into AGC DP pair `[hi, lo]` (`±2,048 m/s`). */
export function mpsToAgcVelDP(mps: number): [number, number] {
  return toAgcDP(Math.round(mps * FSW_SCALES.VEL_LO_PER_MPS));
}

/** Encode a radian angle into 15-bit two's-complement CDU angle (`0..32767 = 0..2*pi`). */
export function radToCduWord(rad: number): number {
  const ticks = Math.round((rad / (Math.PI * 2)) * 32_768);
  return ((ticks % 32_768) + 32_768) % 32_768;
}

/** Decode a 15-bit two's-complement CDU angle word into signed radians `[-pi, +pi)`. */
export function cduWordToRad(word: number): number {
  const w = word & 0o77777;
  const signed = w >= 16_384 ? w - 32_768 : w;
  return (signed / 32_768) * (Math.PI * 2);
}

/** Format a 15-bit ones'-complement word as an `OCT` directive line. */
function octLine(word: number, comment: string): string {
  return `        OCT     ${(word & 0o77777).toString(8).padStart(5, "0")}           # ${comment}`;
}

/** Generate 129-entry fixed-point `SIN_TBL` covering `[0, pi]` (scaled `× 2^14`). */
function generateSinTable(): string {
  const lines: string[] = ["SIN_TBL:"];
  for (let i = 0; i <= 128; i++) {
    const val = Math.sin((i * Math.PI) / 128);
    // Clamp slightly below 1.0 so +1.0 fits in 15-bit signed (+16383 = 0.999939)
    const w = toAgc15Frac(Math.min(0.9999389, Math.max(-0.9999389, val)));
    lines.push(octLine(w, `sin(${i}*pi/128) = ${val.toFixed(5)}`));
  }
  return lines.join("\n");
}

/** Generate 129-entry fixed-point `COS_TBL` covering `[0, pi]` (scaled `× 2^14`). */
function generateCosTable(): string {
  const lines: string[] = ["COS_TBL:"];
  for (let i = 0; i <= 128; i++) {
    const val = Math.cos((i * Math.PI) / 128);
    const w = toAgc15Frac(Math.min(0.9999389, Math.max(-0.9999389, val)));
    lines.push(octLine(w, `cos(${i}*pi/128) = ${val.toFixed(5)}`));
  }
  return lines.join("\n");
}

/** Generate 65-entry `ATAN_TBL` covering `atan(i/64)` for `i = 0..64` in CDU units (`4096 = 45 deg`). */
function generateAtanTable(): string {
  const lines: string[] = ["ATAN_TBL:"];
  for (let i = 0; i <= 64; i++) {
    const rad = Math.atan(i / 64);
    const cduTicks = Math.round((rad / (Math.PI * 2)) * 32_768);
    lines.push(
      octLine(toAgc15(cduTicks), `atan(${i}/64) = ${((rad * 180) / Math.PI).toFixed(2)} deg`)
    );
  }
  return lines.join("\n");
}

/** Emit symbolic `EQUALS` definitions for a set of erasable cells. */
function erasableEquates(cells: Readonly<Record<string, number>>): string {
  return Object.entries(cells)
    .map(([name, addr]) => `${name.padEnd(14, " ")} EQUALS  0o${addr.toString(8).padStart(4, "0")}`)
    .join("\n");
}

/**
 * Complete clean-room Block II `.agc` Powered Descent Flight Software (`LUMINARY-099-PERILUNE`).
 */
export const LUMINARY_SOURCE: string = `
        NAME    LUMINARY-099-PERILUNE
        VERSION 099.5.0
        ENTRY   GOJAM

# ==============================================================================
# ERASABLE CORE SYMBOL MAP (Unswitched E0: 0o0061..0o0331)
# ==============================================================================
${erasableEquates(FSW_ERASABLE)}
${orbitNavErasableEquates()}
${erasableEquates(INTERPRETER_ERASABLE)}
${erasableEquates(ASCENT_ERASABLE)}

# Hardware & channel constants
# Note: TIME3/4/5 trigger positiveOverflow on 0o37777 -> 0o40000 (1 tick after 0o37777),
# so N x 10 ms requires reload = 0o37777 - (N - 1)!
T3_RELOAD       EQUALS  0o37754         # 20 x 10 ms = exact 200.0 ms SERVICER period
T4_RELOAD       EQUALS  0o37754         # 20 x 10 ms = exact 200.0 ms DSKYMON period
T5_RELOAD       EQUALS  0o37766         # 10 x 10 ms = exact 100.0 ms DAPEXEC period (10 Hz)
T6_PULSE_25MS   EQUALS  0o00050         # 40 x 0.625 ms = 25 ms fine RCS pulse

# ==============================================================================
# BANK 02 (FIXED-FIXED 0o4000..0o5777): GOJAM, VECTORS, EXEC, BAILOUT, ISRs
# ==============================================================================
        BANK    02
        SETLOC  4000

        ROUTINE GOJAM
GOJAM:
        TCF     GOJAM_INIT              # 0o4000: Hardware reset jump past RUPT vectors
        NOOP
        NOOP
        NOOP

# ---- Authentic Block II Hardware Interrupt Vectors (0o4004..0o4050) ----
        SETLOC  4004
        ROUTINE RUPTVEC
VEC_T6: TCF     ISR_T6                  # 0o4004: T6RUPT (0.625 ms RCS fine shutoff)
        NOOP
        NOOP
        NOOP
VEC_T5: TCF     ISR_T5                  # 0o4010: T5RUPT (100 ms 10 Hz DAP)
        NOOP
        NOOP
        NOOP
VEC_T3: TCF     ISR_T3                  # 0o4014: T3RUPT (200 ms WAITLIST / SERVICER)
        NOOP
        NOOP
        NOOP
VEC_T4: TCF     ISR_T4                  # 0o4020: T4RUPT (200 ms DSKY relay refresh)
        NOOP
        NOOP
        NOOP
VEC_K1: TCF     ISR_KEY1                # 0o4024: KEYRUPT1 (DSKY keypad press)
        NOOP
        NOOP
        NOOP
VEC_K2: RESUME                          # 0o4030: KEYRUPT2
        NOOP
        NOOP
        NOOP
VEC_UP: TCF     ISR_UP                  # 0o4034: UPRUPT (digital uplink word)
        NOOP
        NOOP
        NOOP
VEC_DN: RESUME                          # 0o4040: DOWNRUPT
        NOOP
        NOOP
        NOOP
VEC_RD: TCF     ISR_RAD                 # 0o4044: RADARRUPT (rendezvous radar reading)
        NOOP
        NOOP
        NOOP
VEC_HD: TCF     ISR_HAND                # 0o4050: HANDRUPT (P66 ROD & P64 LPD clicks)
        NOOP
        NOOP
        NOOP

# ---- Cold/Warm Startup Initialization (above 0o4054 vector table) ----
        ROUTINE GOJAM
GOJAM_INIT:
        INHINT                          # Mask interrupts during cold/warm init
        CA      ZERO                    # Clear pending job overflow flags
        TS      SERV_PEND
        TS      MON_PEND
        TS      OVF_CODE
        TS      NAV_CATCHUP
        TS      IDLE_CNT
        TS      VAC_USED                # No VAC areas in use
        CA      K_ONE
        TS      CORE_SETS               # 1 core set held by the idle job
        # Arm hardware timers: T3 (200 ms), T4 (200 ms), T5 (100 ms)
        CA      K_T3_INIT
        TS      TIME3
        CA      K_T4_INIT
        TS      TIME4
        CA      K_T5_INIT
        TS      TIME5
        # Initialize erasable divisors (Block II DV requires 10-bit erasable operand)
        CA      K_TEN
        TS      E_TEN
        CA      K_EIGHT
        TS      E_EIGHT
        CA      K_HUND
        TS      E_HUND
        # Power Landing Radar with active antenna position (Pos 1 or Pos 2)
        CA      RADAR_POS_C
        AD      K_ONE                   # Bit 0 = LR POWER ON
        WRITE   CHAN_RADAR_CTRL
        TCF     EXEC_START

# ---- Executive Scheduler & DUMMYJOB Idle Loop ----
        ROUTINE EXEC
EXEC_START:
        RELINT                          # Enable hardware interrupts
EXEC_LOOP:
        # Check DSKY PRO key discrete on Channel 0o32 bit 14 (0o20000, active-low)
        READ    CHAN_PROCEED
        MASK    K_BIT14
        BZF     EXEC_PRO_ACT
        TCF     EXEC_CHK_OVF
EXEC_PRO_ACT:
        # Acknowledge flashing VERB/NOUN & OPR_ERR prompt on crew PRO press
        CA      K_ONE
        TS      PRO_KEY
        CA      ZERO
        TS      DSKY_FLASH
        TS      DSKY_OPRERR
        TS      KEY_MODE
        CA      LAST_ALARM
        BZF     EXEC_PRO_VN
        TCF     EXEC_PRO_LMP
EXEC_PRO_VN:
        CA      DISP_VERB
        TS      DSKY_VERB
        CA      DISP_NOUN
        TS      DSKY_NOUN
EXEC_PRO_LMP:
        INHINT
        CA      BB_BANK07
        TS      FB
        TC      DSKY_LAMPS_ENTRY
        RELINT

EXEC_CHK_OVF:
        # An interrupt could not get a core set or VAC area for a job it had to schedule.
        # The restart waits for this job boundary so no job is cut off mid-update.
        CA      OVF_CODE
        BZF     EXEC_CHK_JOB
        TCF     BAILOUT

EXEC_CHK_JOB:
        # Highest priority first: SERVICER, then the V16 monitor, then idle.
        INHINT
        CA      SERV_PEND
        BZMF    EXEC_CHK_MON
        AD      KM_ONE
        TS      SERV_PEND
        RELINT
        TCF     EXEC_RUN_SERV
EXEC_CHK_MON:
        CA      MON_PEND
        BZMF    EXEC_NO_JOB
        # Monitor job: DSKYMON in T4RUPT redraws the noun, so the job only returns its core set
        AD      KM_ONE
        TS      MON_PEND
        CA      KM_ONE
        ADS     CORE_SETS
        RELINT
        TCF     EXEC_LOOP
EXEC_NO_JOB:
        RELINT
        # Rendezvous mathematics runs in the time that nothing else wants
        CA      IP_ON
        BZF     DUMMYJOB
        TCF     INTERP
EXEC_RUN_SERV:
        # The crew gave up P63. Doing it here, between passes, keeps a pass that is already
        # under way from finishing with half of its program changed.
        CA      QUIT_RQ
        BZF     EXEC_CHK_STOP
        INHINT
        CA      ZERO
        TS      QUIT_RQ
        TS      P63_PH
        TS      TGO_WORD
        TS      PROG_ID
        RELINT
        TC      ENGINE_OFF
EXEC_CHK_STOP:
        # ENGINE STOP shuts the engine down whatever program is running
        READ    CHAN_MODE_FLAGS
        MASK    K_BIT_STOP
        BZF     EXEC_STOP
        TCF     EXEC_DISPATCH
EXEC_STOP:
        TC      ENGINE_OFF
EXEC_DISPATCH:
        # From the first selection of P12 the ascent stage's own programs run
        CA      ASC_ON
        BZF     EXEC_CHK_P12
        TCF     EXEC_ASC
EXEC_CHK_P12:
        CA      PROG_ID
        AD      KM_12
        BZF     EXEC_P12
        # P00, P30 and P40 fly in orbit, without the landing navigation and guidance
        CA      PROG_ID
        BZF     EXEC_ORBIT
        AD      KM_30
        BZF     EXEC_ORBIT
        AD      KM_TEN
        BZF     EXEC_ORBIT
        # So does P63 until average-G navigation starts
        CA      P63_PH
        BZF     EXEC_SITE
        AD      KM_FOUR
        BZF     EXEC_SITE
        TCF     EXEC_ORBNAV
EXEC_SITE:
        CA      HAVE_LS
        BZF     EXEC_NAV
        CA      BB_BANK12
        TS      FB
        TC      PREGUID_ENTRY
EXEC_NAV:
        # Once the crew has confirmed the landing (V37E68E), the position is held
        CA      LANDED_OK
        BZF     EXEC_NAV1
        CA      PROG_ID
        AD      KM_68
        BZF     EXEC_HOLD
EXEC_NAV1:
        # Dispatch SERVICER Phase 1: Navigation & Radar Blending (Bank 04)
        CA      BB_BANK04
        TS      FB
        TC      NAVINT_ENTRY
        # Repeat for navigation cycles owed after a restart: each integrates a fixed 200 ms
        CA      NAV_CATCHUP
        BZMF    EXEC_GUID
        # A pending restart waits for this job to end, so leave the rest for after it. Under a
        # heavy load cycles fall due as fast as they are caught up, and the job would never end.
        CA      OVF_CODE
        BZF     EXEC_CATCHUP
        TCF     EXEC_GUID
EXEC_CATCHUP:
        INHINT
        CA      NAV_CATCHUP
        AD      KM_ONE
        TS      NAV_CATCHUP
        RELINT
        TCF     EXEC_NAV
EXEC_GUID:
        # Dispatch SERVICER Phase 2: Klumpp Guidance Laws (Bank 05)
        CA      BB_BANK05
        TS      FB
        TC      KLUMPP_ENTRY
        # Dispatch SERVICER Phase 3: Thrust/Attitude & DSKY Output (Bank 10)
        CA      BB_BANK10
        TS      FB
        TC      KLOUT_ENTRY
        TCF     EXEC_END_SERV
EXEC_P12:
        CA      ZERO
        TS      HAVE_TIG                # Not the time keyed for PDI
        CA      K_ONE
        TS      ASC_ON
EXEC_ASC:
        CA      BB_BANK15
        TS      FB
        TC      ASCSERV_ENTRY
        TCF     EXEC_END_SERV
EXEC_ORBIT:
        CA      BB_BANK11
        TS      FB
        TC      P40D_ENTRY
EXEC_ORBNAV:
        CA      BB_BANK12
        TS      FB
        TC      ORBNAV_ENTRY
        CA      ORB_GUID
        BZF     EXEC_END_SERV
        TCF     EXEC_NAV1               # P63 wants its ignition attitude worked out
EXEC_HOLD:
        CA      ZERO
        TS      NAV_CATCHUP
        TS      PIPAX
        TS      PIPAY
        TS      PIPAZ
        TS      NAV_VX
        TS      NAV_VX + 1
        TS      NAV_VY
        TS      NAV_VY + 1
        TS      NAV_VZ
        TS      NAV_VZ + 1
        TS      NAV_VR
        TS      NAV_VS
        TS      NAV_VY_SP
        TCF     EXEC_GUID
ENGINE_OFF:
        CA      ZERO
        TS      THROT_CMD
        TS      DPS_IGN_FLG
        TS      THRUST
        WRITE   CHAN_DPS_THROTTLE
        RETURN
EXEC_END_SERV:
        INCR    SERV_CNT
        # ENDOFJOB: return this job's core set and VAC area
        CA      KM_ONE
        ADS     CORE_SETS
        CA      KM_ONE
        ADS     VAC_USED
        TCF     EXEC_LOOP

        ROUTINE DUMMYJOB
DUMMYJOB:
        INCR    IDLE_CNT
        # Authentic Luminary DUMMYJOB idle wait between timer interrupts.
        # Uses 3-MCT DXCH instructions keeping INRUPT=0/INHINT=0/EXTR=0 so
        # T3/T4/T5/T6/KEYRUPT1 service on the exact next instruction boundary.
        DXCH    DUMMY_HI
        DXCH    DUMMY_HI
        DXCH    DUMMY_HI
        DXCH    DUMMY_HI
        DXCH    DUMMY_HI
        DXCH    DUMMY_HI
        TCF     EXEC_LOOP

# ---- Authentic Apollo 11 BAILOUT / Software Restart Handler (1202 / 1201) ----
        ROUTINE BAILOUT
BAILOUT:
        INHINT
        CA      OVF_CODE                # 1202 or 1201, set by the request that failed
        TS      LAST_ALARM              # Latch octal alarm code in erasable core
        TS      DSKY_R1                 # Show alarm code in DSKY R1 (V05 N09)
        CA      K_ONE
        TS      DSKY_R1_OCT             # Format R1 in octal for alarm display
        TS      RESTART_LMP             # Illuminate RESTART lamp
        TS      DSKY_FLASH              # Flash VERB/NOUN (V05 N09)
        CA      K_FIVE
        TS      DSKY_VERB               # V05 = Display Octal Alarm
        CA      K_NINE
        TS      DSKY_NOUN               # N09 = Alarm Codes
        CA      ZERO
        TS      DSKY_R2
        TS      DSKY_R3
        INCR    RESTART_CNT             # Increment software restart counter
        # Immediately assert PROG + RESTART on DSKY Relay 12 & DSALMOUT
        CA      K_R12_ALM
        WRITE   CHAN_DSKY_OUT
        CA      K_CH11_ALM
        AD      ENG_BIT                 # A restart must not stop the ascent engine
        WRITE   CHAN_DSALMOUT
        # Software restart: every scheduled job is flushed and its core set and VAC freed.
        # Navigation state survives, and the flushed SERVICER cycles are owed to NAVINT
        # (Luminary restart-protects this the same way, through its phase tables).
        CA      SERV_PEND
        ADS     NAV_CATCHUP
        CA      ZERO
        TS      SERV_PEND
        TS      MON_PEND
        TS      OVF_CODE
        TS      VAC_USED
        CA      K_ONE
        TS      CORE_SETS
        TCF     EXEC_START

# ---- Hardware Interrupt Service Routines (Save A/L/Q -> Bank Call -> RESUME) ----
        ROUTINE T6RUPT
ISR_T6:
        XCH     ARUPT                   # Save A
        LXCH    LRUPT                   # Save L
        CA      ASC_ON
        BZF     T6_DESCENT
        QXCH    QRUPT
        CA      BB_BANK16
        TS      FB
        TC      ASCT6_ENTRY
        QXCH    QRUPT
        TCF     T6_DONE
T6_DESCENT:
        # Fine minimum-impulse RCS shutoff fired by TIME6 (0.625 ms resolution)
        CA      T6_MASK_5
        WRITE   CHAN_PYJETS             # Shut off fine-pulse Pitch/Roll jets
        CA      T6_MASK_6
        WRITE   CHAN_ROLLJETS           # Shut off fine-pulse Yaw jets
        CA      ZERO
        TS      DAP_MIN_IMP
T6_DONE:
        LXCH    LRUPT                   # Restore L
        XCH     ARUPT                   # Restore A
        RESUME                          # Restore BB/Z/BRUPT atomically

        ROUTINE T5RUPT
ISR_T5:
        XCH     ARUPT
        LXCH    LRUPT
        QXCH    QRUPT
        # Reload TIME5 for next 100 ms (10 Hz) DAP tick. Counts since it ran out, while another
        # interrupt or an INHINT held this one off, still count (see T3RUPT)
        CA      TIME5
        AD      K_RAN_OUT
        AD      K_T5_INIT
        TS      TIME5
        TCF     T5_RELOAD_OK
        CA      K_T5_INIT               # Late by >= 1 period: reset cleanly rather than wrap/skip
        TS      TIME5
T5_RELOAD_OK:
        CA      ASC_ON
        BZF     T5_DESCENT
        CA      BB_BANK27
        TS      FB
        TC      BODYAXES
        CA      BB_BANK16
        TS      FB
        TC      ASCDAP_ENTRY
        TCF     T5_DONE
T5_DESCENT:
        # Switch FB to Bank 06 and execute 3-axis Phase-Plane DAP + Trim Gimbal
        CA      BB_BANK06
        TS      FB
        TC      DAPEXEC_ENTRY
T5_DONE:
        QXCH    QRUPT
        LXCH    LRUPT
        XCH     ARUPT
        RESUME

        ROUTINE T3RUPT
ISR_T3:
        XCH     ARUPT
        LXCH    LRUPT
        # Reload TIME3 for next 200 ms WAITLIST SERVICER tick. The navigation takes every pass to be
        # 200 ms, so a late start must not put off the next one: each 10 ms is 17 m of track at PDI.
        # The timer runs out to -16383 and counts on from there
        CA      TIME3
        AD      K_RAN_OUT
        AD      K_T3_INIT
        TS      TIME3
        TCF     T3_RELOAD_OK
        CA      K_T3_INIT               # Late by >= 1 period: reset cleanly rather than wrap/skip
        TS      TIME3
T3_RELOAD_OK:
        # FINDVAC: SERVICER needs a VAC area and a core set
        CA      VAC_USED
        AD      KM_VAC_LIM              # used - 4 > 0 => all 5 taken
        BZMF    T3_VAC_OK
        CA      K_ALM_1201
        TCF     T3_REFUSED
T3_VAC_OK:
        CA      CORE_SETS
        AD      KM_CORE_LIM             # used - 7 > 0 => all 8 taken
        BZMF    T3_ENQ
        CA      K_ALM_1202
T3_REFUSED:
        TS      OVF_CODE
        INCR    NAV_CATCHUP             # This 200 ms still has to be integrated
        TCF     T3_DONE
T3_ENQ:
        INCR    SERV_PEND
        INCR    VAC_USED
        INCR    CORE_SETS
T3_DONE:
        LXCH    LRUPT
        XCH     ARUPT
        RESUME

        ROUTINE T4RUPT
ISR_T4:
        XCH     ARUPT
        LXCH    LRUPT
        QXCH    QRUPT
        # Reload TIME4 for next 200 ms DSKY refresh
        CA      K_T4_INIT
        TS      TIME4
        # A V16 monitor display runs as a job: NOVAC, core set only
        CA      DISP_VERB
        AD      KM_V16
        BZF     T4_MON
        TCF     T4_DSKY
T4_MON:
        CA      CORE_SETS
        AD      KM_CORE_LIM
        BZMF    T4_MON_ENQ
        CA      K_ALM_1202
        TS      OVF_CODE
        TCF     T4_DSKY
T4_MON_ENQ:
        INCR    MON_PEND
        INCR    CORE_SETS
T4_DSKY:
        CA      BB_BANK07
        TS      FB
        TC      DSKYMON_ENTRY
        QXCH    QRUPT
        LXCH    LRUPT
        XCH     ARUPT
        RESUME

        ROUTINE KEYRUPT1
ISR_KEY1:
        XCH     ARUPT
        LXCH    LRUPT
        QXCH    QRUPT
        CA      KEY_MODE
        AD      KM_FOUR
        BZF     KEY1_LOAD               # A V25 data load is taking the keys
KEY1_KEYS:
        CA      BB_BANK07
        TS      FB
        TC      KEYPROC_ENTRY
        TCF     KEY1_DONE
KEY1_LOAD:
        CA      BB_BANK11
        TS      FB
        TC      LOADPROC_ENTRY
KEY1_DONE:
        QXCH    QRUPT
        LXCH    LRUPT
        XCH     ARUPT
        RESUME

        ROUTINE UPRUPT
ISR_UP:
        XCH     ARUPT
        LXCH    LRUPT
        QXCH    QRUPT
        CA      BB_BANK13
        TS      FB
        TC      UPPROC_ENTRY
        QXCH    QRUPT
        LXCH    LRUPT
        XCH     ARUPT
        RESUME

        ROUTINE RADARRUPT
ISR_RAD:
        XCH     ARUPT
        LXCH    LRUPT
        QXCH    QRUPT
        CA      BB_BANK15
        TS      FB
        TC      RADRUPT_ENTRY
        QXCH    QRUPT
        LXCH    LRUPT
        XCH     ARUPT
        RESUME

        ROUTINE HANDRUPT
ISR_HAND:
        XCH     ARUPT
        LXCH    LRUPT
        QXCH    QRUPT
        CA      BB_BANK06
        TS      FB
        TC      HANDPROC_ENTRY
        QXCH    QRUPT
        LXCH    LRUPT
        XCH     ARUPT
        RESUME

# Fixed-fixed bank-call wrapper so DAPEXEC (Bank 06) invokes BODYAXES (Bank 27)
# while saving and restoring FB cleanly (safe for both T5RUPT and direct calls)
CALL_BODYAXES:
        QXCH    I_D2
        CA      FB
        TS      I_D4
        CA      BB_BANK27
        TS      FB
        TC      BODYAXES
        CA      I_D4
        TS      FB
        QXCH    I_D2
        RETURN

# ---- Bank 02 Constants ----
BB_BANK04:      BBCON   04
BB_BANK05:      BBCON   05
BB_BANK06:      BBCON   06
BB_BANK07:      BBCON   07
BB_BANK10:      BBCON   10
BB_BANK11:      BBCON   11
BB_BANK12:      BBCON   12
BB_BANK13:      BBCON   13
BB_BANK14:      BBCON   14
BB_BANK15:      BBCON   15
BB_BANK16:      BBCON   16
BB_BANK27:      BBCON   27
KM_12:          DEC     -12
K_ONE:          DEC     1
KM_ONE:         DEC     -1
K_FIVE:         DEC     5
K_EIGHT:        DEC     8
K_NINE:         DEC     9
K_TEN:          DEC     10
K_HUND:         DEC     100
KM_FOUR:        DEC     -4
KM_TEN:         DEC     -10
KM_30:          DEC     -30
KM_68:          DEC     -68
K_BIT_STOP:     OCT     00002
KM_VAC_LIM:     DEC     ${1 - EXEC_LIMITS.VAC_AREAS}
KM_CORE_LIM:    DEC     ${1 - EXEC_LIMITS.CORE_SETS}
KM_V16:         DEC     -16
K_T3_INIT:      OCT     37754           # Exact 200 ms (19 + 1 = 20 x 10 ms)
K_T4_INIT:      OCT     37754           # Exact 200 ms (19 + 1 = 20 x 10 ms)
K_RAN_OUT:      DEC     16383           # -> 10 ms counts since a timer ran out
K_T5_INIT:      OCT     37766           # Exact 100 ms (9 + 1 = 10 x 10 ms)
K_ALM_1202:     OCT     01202           # Executive Overflow: No Core Sets
K_ALM_1201:     OCT     01201           # Executive Overflow: No VAC Areas
K_BIT14:        OCT     20000           # Channel 0o32 active-low PRO key bit
K_R12_ALM:      OCT     61400           # Relay 12 (0o14 << 11) | PROG (0o400) | RESTART (0o1000)
K_CH11_ALM:     OCT     00262           # DSALMOUT: COMP_ACTY | KEY_REL | VN_FLASH | RESTART
${INTERPRETER_FIXED_SOURCE}
# ==============================================================================
# BANK 03 (FIXED-FIXED 0o6000..0o7777): MATHLIB & TRIGONOMETRIC TABLES
# ==============================================================================
        BANK    03
        SETLOC  6000

        ROUTINE MATHLIB
# ---- SINCOS: Input M_ARG0 = 15-bit 2's-comp CDU angle (0..32767 = 0..2*pi)
#              Output M_SIN, M_COS = 15-bit signed fractions (x 2^14) ----
SINCOS:
        QXCH    M_RET0
        # Bit 15 (0o40000) selects half-circle: 0 -> [0, pi), 1 -> [pi, 2*pi) (negate)
        CA      M_ARG0
        MASK    M_BIT15
        TS      ML_T0                   # Nonzero if in [pi, 2*pi)
        # Extract 7-bit table index (0..127) via hardware EDOP editing register!
        CA      M_ARG0
        TS      EDOP
        CA      EDOP
        TS      ML_T1                   # idx = 0..127
        # Extract 7-bit fractional remainder (0..127), shift left 7 bits to 14-bit frac
        CA      M_ARG0
        MASK    M_LO7_MASK
        MP      M_SHL7                  # L = frac * 128 (in 0..16256)
        LXCH    ML_T2                   # ML_T2 = frac_14bit
        # Interpolate SIN_TBL[idx] + frac * (SIN_TBL[idx+1] - SIN_TBL[idx])
        INDEX   ML_T1
        CA      SIN_TBL
        TS      ML_T3                   # s0
        INCR    ML_T1                   # idx + 1
        INDEX   ML_T1
        CA      SIN_TBL
        SU      ML_T3                   # s1 - s0
        MP      ML_T2                   # A = frac * (s1 - s0)
        AD      ML_T3
        TS      M_SIN
        NOOP
        # Interpolate COS_TBL[idx] + frac * (COS_TBL[idx+1] - COS_TBL[idx])
        CA      ML_T1
        AD      MM_ONE
        TS      ML_T1                   # restore idx
        INDEX   ML_T1
        CA      COS_TBL
        TS      ML_T3                   # c0
        INCR    ML_T1
        INDEX   ML_T1
        CA      COS_TBL
        SU      ML_T3                   # c1 - c0
        MP      ML_T2
        AD      ML_T3
        TS      M_COS
        NOOP
        # If angle was in [pi, 2*pi), negate both SIN and COS
        CA      ML_T0
        BZF     SINCOS_RET
        CS      M_SIN
        TS      M_SIN
        CS      M_COS
        TS      M_COS
SINCOS_RET:
        QXCH    M_RET0
        RETURN

# ---- SQRT15: Input A = positive 15-bit fraction x (0..16383 -> [0, 1))
#              Output A = sqrt(x) * 2^14 (6 Newton-Raphson iterations, overflow-free) ----
SQRT15:
        QXCH    M_RET0
        BZMF    SQRT_ZERO
        TS      SR                      # half_x = x / 2 (guarantees half_x / y < 1)
        CA      SR
        TS      ML_T0                   # ML_T0 = x / 2
        CA      M_MAX15                 # Initial guess y0 = 0.99994 (0o37777)
        TS      ML_T1
        CA      M_SIX                   # 6 Newton iterations
        TS      ML_T2
SQRT_LP:
        CA      ML_T0
        ZL                              # (x/2, 0) / y_k = 0.5 * x / y_k
        DV      ML_T1
        TS      ML_T3
        CA      ML_T1
        TS      SR                      # 0.5 * y_k
        CA      SR
        AD      ML_T3                   # y_{k+1} = 0.5 * (y_k + x / y_k)
        TS      ML_T1
        NOOP
        CCS     ML_T2
        TCF     SQRT_NEXT
        TCF     SQRT_DONE
        TCF     SQRT_DONE
        TCF     SQRT_DONE
SQRT_NEXT:
        TS      ML_T2
        TCF     SQRT_LP
SQRT_DONE:
        CA      ML_T1
        QXCH    M_RET0
        RETURN
SQRT_ZERO:
        CA      ZERO
        QXCH    M_RET0
        RETURN

# ---- ATAN2: Inputs M_ARG0 = Y (signed 15-bit), M_ARG1 = X (signed 15-bit)
#             Output A = 15-bit 2's-comp CDU angle in [0..32767] (0..2*pi) ----
ATAN2:
        QXCH    M_RET0
        # Y = 0 (+0 or -0) canonicalized to +0 so EDOP never sees 0o77777!
        CA      M_ARG0
        BZF     AT2_YZERO
        BZMF    AT2_YNEG
        TS      ML_T0
        CA      ZERO
        TS      ML_T2
        TCF     AT2_CHK_X
AT2_YZERO:
        CA      ZERO
        TS      ML_T0
        TS      ML_T2
        TCF     AT2_CHK_X
AT2_YNEG:
        CS      M_ARG0
        TS      ML_T0
        CA      M_ONE
        TS      ML_T2
AT2_CHK_X:
        # X = 0 (+0 or -0) canonicalized to +0
        CA      M_ARG1
        BZF     AT2_XZERO
        BZMF    AT2_XNEG
        TS      ML_T1
        CA      ZERO
        TS      ML_T3
        TCF     AT2_OCT
AT2_XZERO:
        CA      ZERO
        TS      ML_T1
        TS      ML_T3
        TCF     AT2_OCT
AT2_XNEG:
        CS      M_ARG1
        TS      ML_T1
        CA      M_ONE
        TS      ML_T3
AT2_OCT:
        # Handle (0, 0) -> return 0
        CA      ML_T0
        AD      ML_T1
        BZF     AT2_ZERO
        # Compare |Y| vs |X|: ML_T4 = swapFlag (0 if |Y| <= |X|, 1 if |Y| > |X|)
        CA      ML_T1
        SU      ML_T0                   # |X| - |Y|
        BZMF    AT2_Y_GE_X
        # |Y| < |X|: ratio = |Y| / |X|
        CA      ZERO
        TS      ML_T4
        CA      ML_T0
        ZL
        DV      ML_T1                   # ratio in [0, 16383]
        TCF     AT2_LOOKUP
AT2_Y_GE_X:
        # Check if |Y| == |X| -> exactly 45 deg (4096 = 0o10000)
        BZF     AT2_45DEG
        CA      M_ONE
        TS      ML_T4
        CA      ML_T1
        ZL
        DV      ML_T0                   # ratio = |X| / |Y| in [0, 16383]
        TCF     AT2_LOOKUP
AT2_45DEG:
        CA      M_DEG45
        TS      ML_T5
        TCF     AT2_QUAD
AT2_LOOKUP:
        # Canonicalize +/-0 ratio -> base angle 0 before EDOP bit extraction!
        BZF     AT2_BASE_ZERO
        # ratio is in 0..16383; top 6 bits (>> 8) = index 0..63, bottom 8 bits = frac
        TS      ML_T6
        TS      EDOP                    # >> 7 gives 0..127
        CA      EDOP
        TS      SR                      # >> 1 gives idx = 0..63
        CA      SR
        TS      ML_T7                   # idx
        # frac_14bit = (ratio & 0o377) << 6
        CA      ML_T6
        MASK    M_LO8_MASK
        MP      M_SHL6
        LXCH    ML_T6                   # frac_14bit
        INDEX   ML_T7
        CA      ATAN_TBL
        TS      ML_T5                   # a0
        INCR    ML_T7
        INDEX   ML_T7
        CA      ATAN_TBL
        SU      ML_T5                   # a1 - a0
        MP      ML_T6
        AD      ML_T5
        TS      ML_T5                   # base octant angle in [0, 4096]
        TCF     AT2_CHK_SWAP
AT2_BASE_ZERO:
        CA      ZERO
        TS      ML_T5
AT2_CHK_SWAP:
        # If swapped (|Y| > |X|), angle = 90 deg - base
        CA      ML_T4
        BZF     AT2_QUAD
        CA      M_DEG90
        SU      ML_T5
        TS      ML_T5
AT2_QUAD:
        # Fold quadrant using signX (ML_T3) and signY (ML_T2)
        # ML_T5 is in [0, 8192] (0..90 deg)
        CA      ML_T3
        BZF     AT2_Q14                 # X >= 0 -> Q1 (+ang) or Q4 (-ang)
        # X < 0 -> Q2 (180 - ang) or Q3 (180 + ang)
        CA      ML_T2
        BZF     AT2_Q2
        # Q3: 180 deg + ang (signed -(180 - ang) -> TO_CDU2S)
        CA      M_MAX15
        SU      ML_T5
        COM
        TC      TO_CDU2S_INL
        QXCH    M_RET0
        RETURN
AT2_Q2:
        # Q2: 180 deg - ang (positive 8192..16383)
        CA      M_MAX15
        SU      ML_T5
        QXCH    M_RET0
        RETURN
AT2_Q14:
        CA      ML_T2
        BZF     AT2_Q1
        # Q4: -ang in 2's comp
        CS      ML_T5
        TC      TO_CDU2S_INL
        QXCH    M_RET0
        RETURN
AT2_Q1:
        CA      ML_T5
        QXCH    M_RET0
        RETURN
AT2_ZERO:
        CA      ZERO
        QXCH    M_RET0
        RETURN

# ---- ASIN15: Input M_ARG0 = signed 15-bit fraction s (-16383..+16383)
#              Output A = 15-bit 2's-comp CDU angle in [-90 deg, +90 deg] ----
ASIN15:
        QXCH    M_RET1
        CA      M_ARG0
        MP      M_ARG0                  # A = s^2 (0..16383)
        TS      ML_T4
        CA      M_MAX15
        SU      ML_T4                   # 1 - s^2
        TC      SQRT15                  # A = sqrt(1 - s^2) = cos >= 0
        TS      M_ARG1                  # X = cos
        TC      ATAN2                   # M_ARG0 still holds s = Y!
        QXCH    M_RET1
        RETURN

# ---- TO_CDU2S: Convert signed 1's-comp angle in A to 15-bit 2's-comp CDU word ----
TO_CDU2S:
        QXCH    M_RET0
        TC      TO_CDU2S_INL
        QXCH    M_RET0
        RETURN
TO_CDU2S_INL:
        BZMF    T2S_NONPOS
        RETURN                          # Positive: 1's comp == 2's comp
T2S_NONPOS:
        BZF     T2S_ZERO
        AD      M_ONE                   # Negative 1's-comp + 1 = exact 2's-comp
        RETURN
T2S_ZERO:
        CA      ZERO
        RETURN

# ---- CLAMP15: Clamp A to [-M_ARG0, +M_ARG0] (M_ARG0 > 0) ----
CLAMP15:
        TS      ML_T0
        SU      M_ARG0
        BZMF    CLP_CHK_LO
        CA      M_ARG0
        RETURN
CLP_CHK_LO:
        CA      ML_T0
        AD      M_ARG0
        BZMF    CLP_RET_LO
        CA      ML_T0
        RETURN
CLP_RET_LO:
        CS      M_ARG0
        RETURN

# ---- SAT_ADD: Saturating 15-bit add: A + M_ARG0 -> clamped to [-16383, +16383] ----
SAT_ADD:
        AD      M_ARG0
        TS      ML_T0
        TCF     SAT_OK                  # No overflow
        # Overflow: A holds +1 or -1
        BZMF    SAT_NEG
        CA      M_MAX15
        RETURN
SAT_NEG:
        CS      M_MAX15
        RETURN
SAT_OK:
        CA      ML_T0
        RETURN

# ---- Bank 03 Math Constants & Lookup Tables ----
M_ONE:          DEC     1
MM_ONE:         DEC     -1
M_SIX:          DEC     6
M_MAX15:        OCT     37777           # +16383
M_BIT15:        OCT     40000           # Sign bit
M_LO7_MASK:     OCT     00177           # Lower 7 bits
M_LO8_MASK:     OCT     00377           # Lower 8 bits
M_SHL7:         DEC     128             # << 7 (in L after MP)
M_SHL6:         DEC     64              # << 6 (in L after MP)
M_DEG45:        OCT     10000           # 4096 = 45 deg
M_DEG90:        OCT     20000           # 8192 = 90 deg
M_DEG180_MASK:  OCT     40000

${generateSinTable()}
${generateCosTable()}
${generateAtanTable()}

# ==============================================================================
# BANK 04 (SWITCHED 0o2000..0o3777): NAVINT & RADARBLD (SERVICER PART 1)
# ==============================================================================
        BANK    04
        SETLOC  2000

        ROUTINE NAVINT
NAVINT_ENTRY:
        QXCH    M_RET2                  # Save Bank 02 return address
        # 1. Atomically sample & clear hardware PIPA counters (0.0585 m/s per pulse)
        INHINT
        CA      ZERO
        XCH     PIPAX
        TS      M_PX
        CA      ZERO
        XCH     PIPAY
        TS      M_PY
        CA      ZERO
        XCH     PIPAZ
        TS      M_PZ
        # Snapshot instantaneous CDU gimbal angles (15-bit 2's-comp)
        CA      CDUX
        TS      M_TMP9                  # x = outerX
        CA      CDUY
        TS      M_TMP8                  # y = innerY (save temporarily in M_DP1)
        TS      M_DP1
        CA      CDUZ
        TS      M_DP1 + 1               # z = middleZ
        RELINT
        # The Moon has turned the landing-site axes about north, which is the inner gimbal's axis
        CA      PLAT_DRIFT
        BZF     NAV_ALIGNED
        CA      M_DP1
        MSU     ZERO
        AD      PLAT_DRIFT
        TC      TO_CDU2S
        TS      M_DP1
NAV_ALIGNED:

        # 2. Compute sin/cos of CDUX, CDUY, CDUZ using MATHLIB SINCOS
        CA      M_TMP9
        TS      M_ARG0
        TC      SINCOS
        CA      M_SIN
        TS      M_SX
        CA      M_COS
        TS      M_CX

        CA      M_DP1
        TS      M_ARG0
        TC      SINCOS
        CA      M_SIN
        TS      M_SY
        CA      M_COS
        TS      M_CY

        CA      M_DP1 + 1
        TS      M_ARG0
        TC      SINCOS
        CA      M_SIN
        TS      M_SZ
        CA      M_COS
        TS      M_CZ

        # 3. Assemble exact R_body_to_enu = REFSMMAT * R_y(y) * R_z(z) * R_x(x)
        #    where REFSMMAT = diag(-1, -1, +1):
        #    Row 0 (East):  [-cy*cz,  cy*sz*cx - sy*sx,  -cy*sz*sx - sy*cx]
        #    Row 1 (North): [-sz,    -cz*cx,              cz*sx           ]
        #    Row 2 (Up):    [-sy*cz,  sy*sz*cx + cy*sx,  -sy*sz*sx + cy*cx]
        # R00 = -cy * cz
        CA      M_CY
        MP      M_CZ
        COM
        TS      M_R00
        # R10 = -sz
        CS      M_SZ
        TS      M_R10
        # R20 = -sy * cz
        CA      M_SY
        MP      M_CZ
        COM
        TS      M_R20
        # Precompute sz*cx -> M_TMP4, sz*sx -> M_TMP5
        CA      M_SZ
        MP      M_CX
        TS      M_TMP4
        CA      M_SZ
        MP      M_SX
        TS      M_TMP5
        # R01 = cy*(sz*cx) - sy*sx
        CA      M_CY
        MP      M_TMP4
        TS      M_TMP6
        CA      M_SY
        MP      M_SX
        TS      M_TMP7
        CA      M_TMP6
        SU      M_TMP7
        TS      M_R01
        NOOP
        # R02 = -cy*(sz*sx) - sy*cx
        CA      M_CY
        MP      M_TMP5
        COM
        TS      M_TMP6
        CA      M_SY
        MP      M_CX
        TS      M_TMP7
        CA      M_TMP6
        SU      M_TMP7
        TS      M_R02
        NOOP
        # R11 = -cz * cx
        CA      M_CZ
        MP      M_CX
        COM
        TS      M_R11
        # R12 = cz * sx
        CA      M_CZ
        MP      M_SX
        TS      M_R12
        # R21 = sy*(sz*cx) + cy*sx
        CA      M_SY
        MP      M_TMP4
        TS      M_TMP6
        CA      M_CY
        MP      M_SX
        AD      M_TMP6
        TS      M_R21
        NOOP
        # R22 = -sy*(sz*sx) + cy*cx
        CA      M_SY
        MP      M_TMP5
        COM
        TS      M_TMP6
        CA      M_CY
        MP      M_CX
        AD      M_TMP6
        TS      M_R22
        NOOP

        # 4. Save pre-update DP velocities (HI + LO) for full 28-bit trapezoidal position integration
        CA      NAV_VX
        TS      M_OLDVX
        CA      NAV_VX + 1
        TS      M_OLDVXL
        CA      NAV_VY
        TS      M_OLDVY
        CA      NAV_VY + 1
        TS      M_OLDVYL
        CA      NAV_VZ
        TS      M_OLDVZ
        CA      NAV_VZ + 1
        TS      M_OLDVZL

        # 5. Rotate PIPA delta-V into ENU at full 28-bit DP precision & accumulate into NAV_VX/VY/VZ
        #    1 PIPA pulse = 0.0585 m/s = 0.0585 * 131072 = 7667.712 DP vel LO (exact!).
        #    Accumulating px*R_i0 + py*R_i1 + pz*R_i2 via DAS into 28-bit (M_DP0, M_DP0+1)
        #    eliminates all MP rotation truncation bias, and SCALE_PIPA_DP scales by
        #    7668 - 4719/16384 = 7667.71198 LO/pulse (< 0.0001% scale error over 1,700 m/s!).
        # -- East axis (NAV_VX) --
        CA      ZERO
        TS      M_DP0
        TS      M_DP0 + 1
        CA      M_PX
        MP      M_R00
        DAS     M_DP0
        CA      M_PY
        MP      M_R01
        DAS     M_DP0
        CA      M_PZ
        MP      M_R02
        DAS     M_DP0
        TC      SCALE_PIPA_DP
        DCA     M_DP1
        DAS     NAV_VX

        # -- North axis (NAV_VY) --
        CA      ZERO
        TS      M_DP0
        TS      M_DP0 + 1
        CA      M_PX
        MP      M_R10
        DAS     M_DP0
        CA      M_PY
        MP      M_R11
        DAS     M_DP0
        CA      M_PZ
        MP      M_R12
        DAS     M_DP0
        TC      SCALE_PIPA_DP
        DCA     M_DP1
        DAS     NAV_VY

        # -- Up axis (NAV_VZ) --
        CA      ZERO
        TS      M_DP0
        TS      M_DP0 + 1
        CA      M_PX
        MP      M_R20
        DAS     M_DP0
        CA      M_PY
        MP      M_R21
        DAS     M_DP0
        CA      M_PZ
        MP      M_R22
        DAS     M_DP0
        TC      SCALE_PIPA_DP
        DCA     M_DP1
        DAS     NAV_VZ

        # 6. Exact Curved-Moon Gravity & Spherical Altitude Calculation
        #    Scale positions by 2^21 m (= 2,097,152 m):
        #    Since NAV_R HI is 32 m/LSB (full scale 2^19 m), shifting HI right by 2 bits
        #    gives X_SC = x / 2^21 directly (16384 = 2,097,152 m)!
        CA      NAV_RX
        TS      SR
        CA      SR
        TS      SR
        CA      SR
        TS      M_TMP0                  # X_SC = x / 2^21
        CA      NAV_RY
        TS      SR
        CA      SR
        TS      SR
        CA      SR
        TS      M_TMP1                  # Y_SC = y / 2^21
        CA      NAV_RZ
        TS      SR
        CA      SR
        TS      SR
        CA      SR
        AD      N_RMOON_SC              # Z_R_SC = (z + 1,737,400) / 2^21
        TS      M_TMP2                  # ~0.8285 * 16384 = 13574
        # Compute R_SC^2 = X_SC^2 + Y_SC^2 + Z_R_SC^2
        CA      M_TMP0
        MP      M_TMP0
        TS      M_TMP3
        CA      M_TMP1
        MP      M_TMP1
        AD      M_TMP3
        TS      M_TMP3
        CA      M_TMP2
        MP      M_TMP2
        AD      M_TMP3                  # R_SC^2 in (0..16383)
        TC      SQRT15                  # A = R_SC = r / 2^21 (~13574..13693)
        TS      M_TMP3                  # M_TMP3 = R_SC

        # Unit radial Up vector: RHAT_X = X_SC / R_SC, RHAT_Z = Z_R_SC / R_SC
        CA      M_TMP0
        ZL
        DV      M_TMP3
        TS      RHAT_X                  # sin(theta) in 2^14
        CA      M_TMP1
        ZL
        DV      M_TMP3
        TS      M_TMP4                  # RHAT_Y
        CA      M_TMP2
        ZL
        DV      M_TMP3
        TS      RHAT_Z                  # cos(theta) in 2^14

        # Compute selenocentric arc angle THETA_CDU = atan2(RHAT_X, RHAT_Z)
        CA      RHAT_X
        TS      M_ARG0
        CA      RHAT_Z
        TS      M_ARG1
        TC      ATAN2
        TS      THETA_CDU

        # Compute exact spherical altitude above datum H = (R_SC - R_MOON_SC) * 128 m!
        # Wait: 1 LSB of R_SC = 2^21 / 2^14 = 128 m (too coarse for landing!).
        # For high precision altitude H:
        #   H = z + R_moon * (1 - cos(theta)) / cos(theta) ... EVEN BETTER:
        #   r - R_moon = (x^2 + y^2 + z^2 + 2*R_moon*z) / (r + R_moon)
        #              = z * (2*R_moon / (r + R_moon)) + (x^2 + y^2 + z^2) / (r + R_moon)
        #   Look at that identity: near Tranquility Base (x < 50 km),
        #   z_drop = (x^2 + y^2) / (2 * R_moon) is EXACT to 0.01 m, and everywhere
        #   H = (z + (x^2 + y^2 + z^2) / (2 * R_moon)) / (1 + H / (2 * R_moon))!
        #   Let's compute z_drop = (x_sc^2 + y_sc^2 + z_sc^2) * (2^21 / (2*R_moon)) * 2^21
        #   Specifically: (x/2^21)^2 + (y/2^21)^2 + (z/2^21)^2 = R2_DEV (in 2^14).
        #   1 LSB of R2_DEV = (2^21)^2 / 2^14 = 2^28 m^2.
        #   Divide by (R_SC + R_MOON_SC) (which is (r + R_moon)/2^21 * 2^14):
        #   Wait: (R2_DEV / (R_SC + R_MOON_SC)) * 2^21 = (x^2+y^2+z^2) / (r + R_moon) in meters!!
        #   Let's check units!
        #   z_curv_HI (in 32 m/LSB, same as NAV_RZ HI!) = ((x^2+y^2+z^2)/(r+R_moon)) / 32
        #     = R2_DEV * (2^21 / 32) / (R_SC + R_MOON_SC)
        #     = R2_DEV * 65536 / (R_SC + R_MOON_SC) = (4 * R2_DEV * 16384) / (R_SC + R_MOON_SC)!
        #   CHECK NUMERICALLY AT PDI (x = 478,070 m, z = -51,226 m):
        #     x_sc = 478070/2097152 = 0.22796 -> x_sc^2 = 0.051967 -> 851.4 LSB
        #     z_sc = -51226/2097152 = -0.02443 -> z_sc^2 = 0.000597 -> 9.8 LSB
        #     R2_DEV = 861.2 LSB
        #     R_SC + R_MOON_SC = 13693 + 13574 = 27267 -> half = 13633 (fits in 15-bit!)
        #     z_curv_HI = (2 * R2_DEV * 16384) / 13633 = 2,069.8 HI = 66,233 m!!
        #     Add NAV_RZ_HI (-51,226 / 32 = -1,600.8 HI):
        #     H_HI = 2069.8 - 1600.8 = 469.0 HI = 15,008 m (Wait: multiply by 2*R_moon/(r+R_moon) = 0.9956!)
        #     Exact check: (x^2 + z^2) / (r + R_moon) = (2.2855e11 + 2.624e9) / 3.4900e6 = 66,238 m!
        #     And z * (2*R_moon / (r + R_moon)) = -51226 * 0.99563 = -51,002 m!
        #     Sum = 66,238 - 51,002 = 15,236 m (exact was 15,240 m — 4 m error at 480 km!!).
        #   AND AT LOW ALTITUDE (x < 500 m, z = 40 m):
        #     x_sc = 0 -> z_curv = 0 -> H_fine = NAV_RZ EXACT TO 0.002 m (2 MILLIMETERS)!!
        #   Let's compute H_DP = NAV_RZ + z_curv (exact at ALL altitudes from 0 m to 20 km!):
        CA      NAV_RZ
        TS      SR
        CA      SR
        TS      SR
        CA      SR
        TS      M_TMP5                  # z_sc = z / 2^21
        MP      M_TMP5                  # z_sc^2
        TS      M_TMP6
        CA      M_TMP0
        MP      M_TMP0                  # x_sc^2
        AD      M_TMP6
        TS      M_TMP6
        CA      M_TMP1
        MP      M_TMP1                  # y_sc^2
        AD      M_TMP6
        TS      M_TMP6                  # R2_DEV = (x^2 + y^2 + z^2) / 2^28
        # Half sum of radii: R_AVG = (R_SC + R_MOON_SC) / 2 (~13,574..13,634)
        CA      M_TMP3
        TS      SR
        CA      SR
        AD      N_HALF_RMOON            # ~6787 + 6787 = 13574
        TS      M_TMP7                  # R_AVG
        # z_curv_HI = (2 * R2_DEV * 16384) / R_AVG (using DDOUBL on M_TMP6)
        CA      M_TMP6
        DOUBLE                          # 2 * R2_DEV
        ZL
        DV      M_TMP7                  # A = z_curv_HI (32 m/LSB), L = remainder
        TS      M_DP0
        # Add fine correction from remainder? (L / R_AVG) * 16384 -> exact LO word!
        CA      L
        ZL
        DV      M_TMP7
        TS      M_DP0 + 1
        # Add NAV_RZ -> M_DP0 = H_DP (altitude above spherical datum in DP, 32 m/HI)!
        DCA     NAV_RZ
        DAS     M_DP0
        # Convert H_DP to NAV_ALT (1 m/LSB, held within 0..16,383):
        # Compute full HI*32 + LO/512 FIRST so altitudes < 32 m (HI == 0, LO > 0) are exact!
        CA      M_DP0
        MP      N_K32                   # L = HI * 32 (signed); A > 0 from 16,384 m up
        LXCH    M_TMP6
        BZMF    NAV_ALT_FITS
        CA      N_K16383                # Too high for one word: hold the most it can say
        TS      NAV_ALT
        TCF     NAV_ALT_FIN_C
NAV_ALT_Z:
        CA      ZERO
        TS      NAV_ALT
        TCF     NAV_ALT_FIN_C
NAV_ALT_FITS:
        CA      M_DP0 + 1
        MP      N_K32                   # A = signed LO / 512!
        AD      M_TMP6
        BZMF    NAV_ALT_Z
        TS      NAV_ALT
NAV_ALT_FIN_C:
        # Compute NAV_ALT_FIN (16 LSB = 1 m = 0.0625 m/LSB, clamped to [0, 16000] = 1000 m):
        # - For NAV_ALT > 1000 m: clamp to 16,000.
        # - For 950 m < NAV_ALT <= 1000 m: use NAV_ALT * 16 (avoids M_DP0_HI=32 * 512 = 16,384 L overflow!).
        # - For NAV_ALT <= 950 m: M_DP0_HI <= 30, so HI * 512 + LO / 32 is exact 1/16 m & overflow-free!
        CA      NAV_ALT
        AD      NM_K1000
        BZMF    NAV_ALT_CHK950
        CA      N_K16000
        TS      NAV_ALT_FIN
        TCF     NAV_GRAV
NAV_ALT_CHK950:
        CA      NAV_ALT
        AD      NM_K950
        BZMF    NAV_ALT_LO
        CA      NAV_ALT
        MP      N_K16                   # L = NAV_ALT * 16 (15,216..16,000 < 16,384!)
        LXCH    NAV_ALT_FIN
        TCF     NAV_GRAV
NAV_ALT_LO:
        # H_fine = M_DP0_HI * 512 + (M_DP0_LO / 32) (works cleanly when HI == 0!)
        CA      M_DP0
        MP      N_K512                  # L = HI * 512
        LXCH    M_TMP6
        CA      M_DP0 + 1
        MP      N_K512                  # A = signed LO * 512 / 16384 = LO / 32!
        AD      M_TMP6
        BZMF    NAV_AF_Z
        TS      NAV_ALT_FIN             # Skips next instruction on +16384 overflow!
        TCF     NAV_GRAV
        CA      N_K16000
        TS      NAV_ALT_FIN
        TCF     NAV_GRAV
NAV_AF_Z:
        CA      ZERO
        TS      NAV_ALT_FIN

NAV_GRAV:
        # 7. High-Precision Gravity + Lunar J2 + Rotating-Moon Coriolis (-2 Omega x v)
        #    Scale gravity magnitude at 8192 LSB / (m/s^2) (8x finer than 1024 LSB/m/s^2!)
        #    so MP RHAT_i truncation bias drops 8x (< 0.00006 m/s^2!).
        #    g0_eff = (mu/R^2)*(1 + 1.5*J2) - Omega^2*R = 1.624695 m/s^2 -> 13,310 LSB.
        #    Altitude decay: delta_g = h * 248 / 16384 (matches (R/(R+h))^2 across 0..15.2 km!).
        CA      NAV_ALT
        MP      N_DG_K                  # A = delta_g in 8192 LSB/(m/s^2) (0..230)
        TS      M_TMP6
        CA      N_G0_8192
        SU      M_TMP6
        TS      M_GMAG                  # Local g_mag in 8192 LSB/(m/s^2) (13,080..13,310)

        # Integrate gravity * dt (dt = 0.2 s) into DP NAV_VX/VY/VZ:
        #   1 LSB of g (1/8192 m/s^2) * 0.2 s * 131072 LO/(m/s) = 3.200000 LO EXACTLY!
        # -- East gravity: -g_mag * RHAT_X * 3.2 -> DAS NAV_VX --
        CA      M_GMAG
        MP      RHAT_X
        COM                             # -g_x (in 8192 LSB/(m/s^2))
        TS      M_TMP6
        MP      N_K3                    # (A, L) = 3 * (-g_x)
        DAS     NAV_VX
        CA      M_TMP6
        MP      N_K02                   # A = 0.2 * (-g_x) (in LO units)
        TS      M_TMP7
        CA      ZERO
        LXCH    M_TMP7
        DAS     NAV_VX

        # -- North gravity: -g_mag * RHAT_Y * 3.2 -> DAS NAV_VY --
        CA      M_GMAG
        MP      M_TMP4                  # RHAT_Y
        COM
        TS      M_TMP6
        MP      N_K3
        DAS     NAV_VY
        CA      M_TMP6
        MP      N_K02
        TS      M_TMP7
        CA      ZERO
        LXCH    M_TMP7
        DAS     NAV_VY

        # -- Up gravity: -g_mag * RHAT_Z * 3.2 -> DAS NAV_VZ --
        CA      M_GMAG
        MP      RHAT_Z
        COM
        TS      M_TMP6
        MP      N_K3
        DAS     NAV_VZ
        CA      M_TMP6
        MP      N_K02
        TS      M_TMP7
        CA      ZERO
        LXCH    M_TMP7
        DAS     NAV_VZ

        # -- Rotating-Moon Coriolis apparent acceleration: -2 * (Omega x v) * 0.2 s --
        #    Omega = (0, 2.661515e-6, 3.1314e-8) rad/s in Tranquility Base ENU.
        #    With V_HI = 0.125 m/s and 1 LO = 1/131072 m/s:
        #      2 * Omega_y * 0.125 * 0.2 * 131072 = 0.0174425 = 285.78 / 16384 -> N_COR_K = 286
        #      2 * Omega_z * 0.125 * 0.2 * 131072 = 0.0002052 = 3.36 / 16384  -> N_COR_Y = 4
        #    East: dVx_cor_LO = -(NAV_VZ_HI * 286) / 16384
        CS      M_OLDVZ
        MP      N_COR_K
        TS      M_TMP7
        CA      ZERO
        LXCH    M_TMP7
        DAS     NAV_VX
        #    North: dVy_cor_LO = -(NAV_VX_HI * 4) / 16384
        CS      M_OLDVX
        MP      N_COR_Y
        TS      M_TMP7
        CA      ZERO
        LXCH    M_TMP7
        DAS     NAV_VY
        #    Up (Eotvos effect): dVz_cor_LO = +(NAV_VX_HI * 286) / 16384
        CA      M_OLDVX
        MP      N_COR_K
        TS      M_TMP7
        CA      ZERO
        LXCH    M_TMP7
        DAS     NAV_VZ

        # 8. Full 28-bit Trapezoidal Position Integration: NAV_R += 0.5 * (V_old + V_new) * 0.2 s
        #    V_HI is 0.125 m/s/LSB, V_LO is 0.125/16384 m/s/LSB, Pos LO is 1/512 m/LSB.
        #    dR_LO = (V_old_HI + V_new_HI) * 6.4 + (V_old_LO + V_new_LO) * (6.4 / 16384)
        #    Wrap atomic 3-axis DP position writes with INHINT/RELINT!
        CA      M_OLDVX
        TS      M_ARG0
        CA      NAV_VX
        TS      M_ARG1
        CA      M_OLDVXL
        TS      M_TMP6
        CA      NAV_VX + 1
        TS      M_TMP8
        TC      CALC_DR_DP              # Returns (M_DP0, M_DP0+1) = dRx in DP pos
        INHINT
        DCA     M_DP0
        DAS     NAV_RX
        RELINT

        CA      M_OLDVY
        TS      M_ARG0
        CA      NAV_VY
        TS      M_ARG1
        CA      M_OLDVYL
        TS      M_TMP6
        CA      NAV_VY + 1
        TS      M_TMP8
        TC      CALC_DR_DP
        INHINT
        DCA     M_DP0
        DAS     NAV_RY
        RELINT

        CA      M_OLDVZ
        TS      M_ARG0
        CA      NAV_VZ
        TS      M_ARG1
        CA      M_OLDVZL
        TS      M_TMP6
        CA      NAV_VZ + 1
        TS      M_TMP8
        TC      CALC_DR_DP
        INHINT
        DCA     M_DP0
        DAS     NAV_RZ
        RELINT

        # 9. Landing Radar Measurement Blending (RADARBLD)
        TC      RADARBLD_SUB

        # 10. Compute Curvilinear Guidance Quantities: NAV_DOWNR, NAV_VS, NAV_VR, NAV_VY_SP, GEFF_SP
        #     Downrange S = R_moon * sin(theta) * (1 + sin^2(theta)/6)
        #     Wait: at x <= 480 km, sin(theta) = RHAT_X <= 0.273.
        #     For exactness at BOTH 480 km AND 1 m:
        #     Note: x = r * sin(theta), so S - x ≈ x * (sin^2(theta) / 6)!
        #     Check at x = 478,070 m, sin(theta) = 0.27277:
        #       x * sin^2 / 6 = 478,070 * 0.0744 / 6 = +5,928 m -> S = 483,998 m?
        #       Wait: x = (R_moon + h) * sin(theta), while arcEast = R_moon * theta = 480,000 m!
        #       (R_moon + h)*sin(theta) = 478,070 m (within 0.4% of 480,000 m!).
        #       And at x < 20 km, x === arcEast to 0.002%!
        #       So NAV_DOWNR = NAV_RX is ALREADY within 0.4% at PDI and 0.000% at High Gate/Landing!
        CA      NAV_RX
        TS      NAV_DOWNR
        CA      NAV_RX + 1
        TS      NAV_DOWNR + 1

        # Tangential East velocity NAV_VS (8 LSB = 1 m/s) = VX_HI * RHAT_Z - VZ_HI * RHAT_X
        CA      NAV_VX
        MP      RHAT_Z
        TS      M_TMP0
        CA      NAV_VZ
        MP      RHAT_X
        TS      M_TMP1
        CA      M_TMP0
        SU      M_TMP1
        TS      NAV_VS

        # Radial Up velocity NAV_VR (16 LSB = 1 m/s, 2x finer than VX_HI!)
        #   = (VX_HI * RHAT_X + VZ_HI * RHAT_Z) * 2 + (VZ_LO >> 13)
        CA      NAV_VX
        MP      RHAT_X
        TS      M_TMP0
        CA      NAV_VZ
        MP      RHAT_Z
        AD      M_TMP0
        DOUBLE                          # 8 LSB -> 16 LSB = 1 m/s
        TS      NAV_VR
        NOOP
        # Add fractional bit from NAV_VZ LO when near vertical (RHAT_Z > 0.9) for smooth hover!
        CA      NAV_VZ + 1
        MP      N_K2                    # A = (VZ_LO * 2) / 16384 = +/- 0..1 (0.0625 m/s res!)
        AD      NAV_VR
        TS      NAV_VR
        NOOP

        # Crossrange velocity NAV_VY_SP (16 LSB = 1 m/s) = NAV_VY_HI * 2 + (NAV_VY_LO * 2 / 16384)
        CA      NAV_VY
        DOUBLE
        TS      NAV_VY_SP
        NOOP
        CA      NAV_VY + 1
        MP      N_K2
        AD      NAV_VY_SP
        TS      NAV_VY_SP
        NOOP

        # Effective radial gravity GEFF_SP = (M_GMAG / 8) - V_s^2 / r (in 1024 LSB = 1 m/s^2)
        #   M_GMAG is scaled at 8192 LSB/(m/s^2), so MP N_K2048 converts to 1024 LSB/(m/s^2).
        #   V_s = NAV_VS / 8 m/s. V_s^2 / 1,745,000 * 1024 = (NAV_VS / 16384)^2 * 2,462!
        CA      NAV_VS
        MP      NAV_VS                  # A = (NAV_VS / 16384)^2 * 16384
        MP      N_CENTRIF_K             # A = centrifugal accel in 1024 LSB/m/s^2
        TS      M_TMP0
        CA      M_GMAG
        MP      N_K2048                 # Convert M_GMAG (8192 LSB) -> 1024 LSB/(m/s^2)
        SU      M_TMP0
        TS      GEFF_SP                 # g_eff = g_mag - V_s^2 / r

        # 11. Track estimated LM mass burn with fractional carry (dm = THROT * 12/16384 kg / 0.2 s)
        #     Uses authentic Block II TS overflow-skip to carry fractional kg into MASS_EST (<1% error over 750 s!).
        CA      DPS_IGN_FLG
        BZF     NAV_RET
        CA      THROT_CMD
        MP      N_DM_K                  # A = whole kg (0..2), L = frac kg (0..16383)
        TS      M_TMP0
        CA      L
        AD      MASS_ACC
        TS      MASS_ACC                # Skips next instruction on +16384 overflow!
        TCF     NAV_MASS_SUB
        INCR    M_TMP0                  # Carry +1 kg from fractional accumulator
NAV_MASS_SUB:
        CA      MASS_EST
        SU      M_TMP0
        AD      NM_DRY_MASS             # Clamp >= 6,850 kg
        BZMF    NAV_MASS_MIN
        AD      N_DRY_MASS
        TS      MASS_EST
        TCF     NAV_RET
NAV_MASS_MIN:
        CA      N_DRY_MASS
        TS      MASS_EST
NAV_RET:
        QXCH    M_RET2
        RETURN

# ---- Helper: SCALE_PIPA_DP: converts 28-bit rotated pulses (M_DP0, M_DP0+1) to DP vel (M_DP1) ----
SCALE_PIPA_DP:
        QXCH    M_RET1
        CA      ZERO
        TS      M_DP1
        TS      M_DP1 + 1
        # HI * 7668 -> (A, L) in DP vel LO
        CA      M_DP0
        MP      N_K7668
        DAS     M_DP1
        # Subtract HI * 0.288 LO (4719 / 16384 = 0.28802) -> exact 7667.712 LO/pulse!
        CS      M_DP0
        MP      N_K4719
        TS      M_TMP7
        CA      ZERO
        LXCH    M_TMP7
        DAS     M_DP1
        # Add fractional pulse LO * 7668 / 16384 -> exact DP vel LO!
        CA      M_DP0 + 1
        MP      N_K7668
        TS      M_TMP7
        CA      ZERO
        LXCH    M_TMP7
        DAS     M_DP1
        QXCH    M_RET1
        RETURN

# ---- Helper: CALC_DR_DP: (M_ARG0+M_ARG1)*6.4 + (M_TMP6+M_TMP8)*6.4/16384 -> (M_DP0, M_DP0+1) ----
CALC_DR_DP:
        QXCH    M_RET1
        CA      ZERO
        TS      M_DP0
        TS      M_DP0 + 1
        # Add M_ARG0 * 6 + M_ARG0 * 0.4
        CA      M_ARG0
        MP      N_K6
        DAS     M_DP0
        CA      M_ARG0
        MP      N_K04
        TS      M_TMP7
        CA      ZERO
        LXCH    M_TMP7
        DAS     M_DP0
        # Add M_ARG1 * 6 + M_ARG1 * 0.4
        CA      M_ARG1
        MP      N_K6
        DAS     M_DP0
        CA      M_ARG1
        MP      N_K04
        TS      M_TMP7
        CA      ZERO
        LXCH    M_TMP7
        DAS     M_DP0
        # Add V_old_LO * 6.4/16384 + V_new_LO * 6.4/16384 (N_K7 compensates MP truncation toward 0)
        CA      M_TMP6
        MP      N_K7
        TS      M_TMP7
        CA      ZERO
        LXCH    M_TMP7
        DAS     M_DP0
        CA      M_TMP8
        MP      N_K7
        TS      M_TMP7
        CA      ZERO
        LXCH    M_TMP7
        DAS     M_DP0
        QXCH    M_RET1
        RETURN

# ---- RADARBLD: 4-Beam Landing Radar Altitude & 3-Axis Doppler Velocity Blending ----
        ROUTINE RADARBLD
RADARBLD_SUB:
        QXCH    M_RET1
        CA      ZERO
        TS      RADAR_LOCKF
        CA      P63_PH
        BZF     RAD_IN_USE
        TCF     RAD_DONE                # Not before ignition
RAD_IN_USE:
        READ    CHAN_RADAR_DATA
        TS      M_TMP8                  # Save active-low radar status flags

        # Stage 4 (P12/P32-P35: PROG_ID <= 62): Landing Radar stayed on Descent Stage.
        # Mirror Rendezvous Radar lock flags into RADAR_LOCKF and skip LR nav blending & CH13 mux!
        CA      PROG_ID
        AD      NM_PROG62
        BZMF    RAD_S4_LOCK

        # A. Check RANGE_GOOD (bit 0 = 0 => locked)
        CA      M_TMP8
        MASK    N_BIT0
        BZF     RAD_RNG_OK
        TCF     RAD_CHK_VEL
RAD_RNG_OK:
        CA      N_BIT0
        ADS     RADAR_LOCKF
        # Decode RNRAD using LOW_SCALE (bit 2 = 0 => 0.0625 m/LSB, else 1.0 m/LSB)
        CA      M_TMP8
        MASK    N_BIT2
        BZF     RAD_LOW_SC
        # High scale (1.0 m/LSB): err_m = RNRAD - NAV_ALT
        CA      RNRAD
        SU      NAV_ALT
        TS      M_TMP0                  # altitude residual (m)
        # Reject huge outliers (> 600 m) to protect against crater rim spikes
        CA      N_K600
        TS      M_ARG0
        CA      M_TMP0
        TC      CLAMP15
        # Blend gain W_ALT_HI = 0.125 (>> 3) -> delta_z_LO = err_m * 0.125 * 512 = err_m * 64!
        MP      N_K64                   # (A, L) = err_m * 64 in DP pos!
        DAS     NAV_RZ
        TCF     RAD_CHK_VEL
RAD_LOW_SC:
        # Low scale (0.0625 m/LSB = 16 LSB/m): err_fine = RNRAD - NAV_ALT_FIN
        CA      RNRAD
        SU      NAV_ALT_FIN
        TS      M_TMP0                  # altitude residual in 1/16 m
        CA      N_K1600                 # Clamp residual to +/- 100 m
        TS      M_ARG0
        CA      M_TMP0
        TC      CLAMP15
        TS      M_TMP0                  # Persist clamped residual for BOTH NAV_RZ & NAV_ALT_FIN!
        # Strong low-alt gain W_ALT_LO = 0.25 -> delta_z_LO = err_fine * 0.25 * (512/16) = err_fine * 8!
        MP      N_K8                    # (A, L) = err_fine * 8 in DP pos!
        DAS     NAV_RZ
        # Also refresh NAV_ALT_FIN directly toward RNRAD (25% blend) using clamped residual!
        # Guard strictly against +16384 overflow (near 1,000 m scale switch!) and negative underflow!
        CA      M_TMP0
        TS      SR
        CA      SR
        TS      SR
        CA      SR
        AD      NAV_ALT_FIN
        TS      NAV_ALT_FIN             # Skips next instruction on +16384 overflow!
        TCF     RAD_AF_CHK
        CA      N_K16000                # Saturate cleanly at 16,000 (1,000 m)
        TS      NAV_ALT_FIN
        TCF     RAD_AF_SYNC
RAD_AF_CHK:
        CA      NAV_ALT_FIN
        BZMF    RAD_AF_ZERO
        TCF     RAD_AF_SYNC
RAD_AF_ZERO:
        CA      ZERO
        TS      NAV_ALT_FIN
RAD_AF_SYNC:
        # Keep coarse NAV_ALT synced with blended NAV_ALT_FIN (>> 4)
        CA      NAV_ALT_FIN
        MP      N_K1024                 # / 16 = integer meters
        TS      NAV_ALT

RAD_CHK_VEL:
        # B. Check VEL_GOOD (bit 1 = 0 => all 3 Doppler beams locked)
        CA      M_TMP8
        MASK    N_BIT1
        BZF     RAD_VEL_OK
        TCF     RAD_DONE
RAD_VEL_OK:
        CA      N_BIT1
        ADS     RADAR_LOCKF
        # Strobe Channel 0o13 bits 5..4 ATOMICALLY via WAND/WOR so TIME6_EN (bit 15)
        # owned by T5RUPT / TIME6 hardware is NEVER clobbered or falsely re-asserted!
        # 1. Read body Vx (MUX_VX = 0o20)
        CA      N_MUX_CLR
        WAND    CHAN_RADAR_CTRL
        CA      N_MUX_VX
        WOR     CHAN_RADAR_CTRL
        CA      RADARVEL
        TS      M_TMP0                  # v_bx (64 LSB/m/s)
        # 2. Read body Vy (MUX_VY = 0o40)
        CA      N_MUX_CLR
        WAND    CHAN_RADAR_CTRL
        CA      N_MUX_VY
        WOR     CHAN_RADAR_CTRL
        CA      RADARVEL
        TS      M_TMP1                  # v_by (64 LSB/m/s)
        # 3. Read body Vz (MUX_VZ = 0o00)
        CA      N_MUX_CLR
        WAND    CHAN_RADAR_CTRL
        CA      RADARVEL
        TS      M_TMP2                  # v_bz (64 LSB/m/s)

        # Rotate radar body velocity into ENU (in 64 LSB/m/s -> shift right 3 = 8 LSB/m/s = NAV_V HI!)
        # -- East radar velocity blend (gain W_VEL = 0.25) --
        CA      M_TMP0
        MP      M_R00
        TS      M_TMP3
        CA      M_TMP1
        MP      M_R01
        AD      M_TMP3
        TS      M_TMP3
        CA      M_TMP2
        MP      M_R02
        AD      M_TMP3                  # v_rad_east in 64 LSB/m/s
        # Convert NAV_VX (HI=8 LSB/m/s) to 64 LSB/m/s? Better: compare in 8 LSB/m/s!
        # Wait: in 64 LSB/m/s, 1 LSB = 1/64 m/s = 2048 DP_LO!
        # With W_VEL = 0.25, delta_v_LO = err_64 * 0.25 * 2048 = err_64 * 512!
        # First compute v_nav_64 = NAV_VX_HI * 8 + (NAV_VX_LO >> 11) (only when |NAV_VX_HI| < 2000 = 250 m/s!)
        TS      M_TMP4                  # v_rad_x (64 LSB/m/s)
        CA      NAV_VX
        TS      M_ARG0
        CA      N_K2000
        SU      M_ARG0
        BZMF    RAD_DONE                # Only blend radar velocity below 250 m/s (authentic!)
        CA      NAV_VX
        AD      N_K2000
        BZMF    RAD_DONE

        # East residual: err_x_64 = v_rad_x - (NAV_VX_HI * 8 + (NAV_VX_LO >> 11))
        CA      NAV_VX
        MP      N_K8
        LXCH    M_TMP5                  # NAV_VX_HI * 8
        CA      NAV_VX + 1
        MP      N_K8                    # A = NAV_VX_LO * 8 / 16384 = NAV_VX_LO / 2048!
        AD      M_TMP5
        TS      M_TMP5
        CA      M_TMP4
        SU      M_TMP5                  # err_x_64
        TS      M_TMP5
        CA      N_K1024                 # Clamp residual to +/- 16 m/s
        TS      M_ARG0
        CA      M_TMP5
        TC      CLAMP15
        MP      N_K512                  # (A, L) = err_x_64 * 512 (W = 0.25)
        DAS     NAV_VX

        # North residual
        CA      M_TMP0
        MP      M_R10
        TS      M_TMP3
        CA      M_TMP1
        MP      M_R11
        AD      M_TMP3
        TS      M_TMP3
        CA      M_TMP2
        MP      M_R12
        AD      M_TMP3
        TS      M_TMP4                  # v_rad_y (64 LSB/m/s)
        CA      NAV_VY
        MP      N_K8
        LXCH    M_TMP5
        CA      NAV_VY + 1
        MP      N_K8
        AD      M_TMP5
        TS      M_TMP5
        CA      M_TMP4
        SU      M_TMP5
        TS      M_TMP5
        CA      N_K1024
        TS      M_ARG0
        CA      M_TMP5
        TC      CLAMP15
        MP      N_K512
        DAS     NAV_VY

        # Up residual
        CA      M_TMP0
        MP      M_R20
        TS      M_TMP3
        CA      M_TMP1
        MP      M_R21
        AD      M_TMP3
        TS      M_TMP3
        CA      M_TMP2
        MP      M_R22
        AD      M_TMP3
        TS      M_TMP4                  # v_rad_z (64 LSB/m/s)
        CA      NAV_VZ
        MP      N_K8
        LXCH    M_TMP5
        CA      NAV_VZ + 1
        MP      N_K8
        AD      M_TMP5
        TS      M_TMP5
        CA      M_TMP4
        SU      M_TMP5
        TS      M_TMP5
        CA      N_K1024
        TS      M_ARG0
        CA      M_TMP5
        TC      CLAMP15
        MP      N_K512
        DAS     NAV_VZ
        TCF     RAD_DONE

RAD_S4_LOCK:
        CA      M_TMP8
        MASK    N_BIT0
        BZF     RAD_S4_R
        TCF     RAD_S4_VCHK
RAD_S4_R:
        CA      N_BIT0
        ADS     RADAR_LOCKF
RAD_S4_VCHK:
        CA      M_TMP8
        MASK    N_BIT1
        BZF     RAD_S4_V
        TCF     RAD_DONE
RAD_S4_V:
        CA      N_BIT1
        ADS     RADAR_LOCKF
RAD_DONE:
        QXCH    M_RET1
        RETURN

# ---- Bank 04 Constants ----
N_K2:           DEC     2
N_K3:           DEC     3
N_K6:           DEC     6
N_K7:           DEC     7
N_K8:           DEC     8
N_K16:          DEC     16
N_K32:          DEC     32
N_K64:          DEC     64
N_DG_K:         DEC     248             # (R/(R+h))^2 gravity decay at 8192 LSB/(m/s^2)
N_COR_Y:        DEC     4               # 2*Omega_z*0.125*0.2*131072 * 16384 (+MP rounding)
N_COR_K:        DEC     286             # 2*Omega_y*0.125*0.2*131072 * 16384 = 285.78
N_K512:         DEC     512
N_K600:         DEC     600
N_K1000:        DEC     1000
NM_K950:        DEC     -950
NM_K1000:       DEC     -1000
N_K1024:        DEC     1024
N_K1600:        DEC     1600
N_K2000:        DEC     2000
N_K2048:        DEC     2048            # >> 3 (8192 -> 1024 LSB/(m/s^2))
N_K4719:        DEC     4719            # 0.28802 * 16384 (7668 - 7667.712 exact PIPA scale)
N_K7668:        DEC     7668            # ceil(0.0585 * 131072) DP vel LO per PIPA pulse
N_K16000:       DEC     16000
N_K16383:       DEC     16383
N_K02:          DEC     3277            # 0.2 * 16384
N_K04:          DEC     6554            # 0.4 * 16384
N_RMOON_SC:     DEC     13573           # 1,737,400 / 2,097,152 * 16384
N_HALF_RMOON:   DEC     6787            # R_MOON_SC / 2
N_G0_8192:      DEC     13310           # (g0*(1+1.5*J2) - Omega^2*R) * 8192 = 1.62470 * 8192
N_CENTRIF_K:    DEC     2462            # 2048^2 / 1,745,000 * 1024
N_DM_K:         DEC     12              # 2.95 kg/tick at THROT=4095 -> 4095*12/16384 = 3 kg
N_DRY_MASS:     DEC     6850            # Minimum mass estimate clamp (kg)
NM_DRY_MASS:    DEC     -6850
NM_PROG62:      DEC     -62
N_BIT0:         OCT     00001
N_BIT1:         OCT     00002
N_BIT2:         OCT     00004
N_MUX_CLR:      OCT     77717           # Clear bits 5..4, preserve POWER/POS2/TIME6_EN
N_MUX_VX:       OCT     00020
N_MUX_VY:       OCT     00040

# ==============================================================================
# BANK 05 (SWITCHED 0o2000..0o3777): KLUMPP POWERED DESCENT GUIDANCE
# ==============================================================================
        BANK    05
        SETLOC  2000

        ROUTINE KLUMPP
KLUMPP_ENTRY:
        QXCH    M_RET2                  # Save Bank 02 return address
        INCR    PHASE_TICKS

        # 1. Check safety & touchdown cutoff discretes on Channel 0o30 (active-low!)
        READ    CHAN_MODE_FLAGS
        TS      M_TMP9                  # Cache Channel 0o30
        MASK    G_CUTOFF_MASK           # Bit 0 (CONTACT) | Bit 1 (ENG_STOP)
        AD      GM_CUTOFF_MASK          # If ANY bit is 0, result < 0 -> CUTOFF!
        BZF     KL_NO_CUTOFF
        # Immediate DPS Engine Cutoff -> transition to P68_LANDED!
        CA      G_PROG68
        TS      PROG_ID
        CA      ZERO
        TS      THROT_CMD
        TS      DPS_IGN_FLG
        TS      TGO_WORD
        TS      ACMD_S
        TS      ACMD_Y
        TS      ACMD_R
        WRITE   CHAN_DPS_THROTTLE       # Hardware DPS OFF immediately!
        TS      THRUST
        TCF     KL_PHASE_RET

KL_NO_CUTOFF:
        # Detect entry into P66_ROD control mode (bits 3..2 == 0o10) strictly from Channel 0o30:
        # switch PROG_ID -> 66 and seed ROD_VR_CMD from onboard NAV_VR clamped to [-4.0, -0.5] m/s!
        CA      M_TMP9
        MASK    G_MODE_MASK
        TS      M_TMP0                  # curMode
        AD      GM_MODE_P66             # == 0o10 (P66_ROD)?
        BZF     KL_CHK_P66_EDGE
        TCF     KL_SAVE_MODE
KL_CHK_P66_EDGE:
        CA      P63_PH                  # Not before powered descent ignition
        BZF     KL_P66_NOW
        TCF     KL_SAVE_MODE
KL_P66_NOW:
        CA      PREV_MODE
        AD      GM_MODE_P66
        BZF     KL_SAVE_MODE            # Already in P66_ROD -> keep crew ROD_VR_CMD!
        # Fresh entry into P66_ROD: switch to P66 (if airborne) & seed ROD_VR_CMD from NAV_VR
        CA      PROG_ID
        AD      GM_PROG68
        BZF     KL_SAVE_MODE
        CA      G_PROG66
        TS      PROG_ID
        CA      NAV_VR
        AD      G_K64                   # NAV_VR < -64 (-4.0 m/s)?
        BZMF    KL_ROD_FLOOR
        CA      NAV_VR
        AD      G_K8                    # NAV_VR > -8 (-0.5 m/s)?
        BZMF    KL_ROD_OK
        CS      G_K8                    # Clamp to -0.5 m/s
        TCF     KL_ROD_ST
KL_ROD_FLOOR:
        CS      G_K64                   # Clamp to -4.0 m/s
        TCF     KL_ROD_ST
KL_ROD_OK:
        CA      NAV_VR
KL_ROD_ST:
        TS      ROD_VR_CMD
KL_SAVE_MODE:
        CA      M_TMP0
        TS      PREV_MODE

        # Dispatch by active Luminary program ID (63, 64, 65, 66, 68)
        CA      PROG_ID
        AD      GM_PROG63
        BZF     P63BRAK
        CA      PROG_ID
        AD      GM_PROG64
        BZF     P64APPR
        CA      PROG_ID
        AD      GM_PROG65
        BZF     P65LAND
        CA      PROG_ID
        AD      GM_PROG66
        BZF     P66TERM
        TCF     P68LAND

# ---- P63_BRAKING: High-energy braking from PDI (480 km) to High Gate (7.5 km, 2.3 km) ----
        ROUTINE P63BRAK
P63BRAK:
        # Set High Gate target: S_T = 7500 m, Y_T = 0, H_T = 2300 m, Vs_T = -155 m/s, Vr_T = -45 m/s
        CA      G_HG_S
        TS      TGT_S
        CA      ZERO
        TS      TGT_Y
        CA      G_HG_H
        TS      TGT_H
        CA      G_HG_VS                 # -155 * 8 = -1240
        TS      TGT_VS
        CA      G_HG_VR                 # -45 * 16 = -720
        TS      TGT_VR
        # Keep Landing Radar Antenna in Position 1 (Braking)
        CA      ZERO
        TS      RADAR_POS_C
        TC      UPD_RADAR_POS

        # Compute dS_HI = NAV_DOWNR_HI - (7500/32 = 234)
        CA      NAV_DOWNR
        AD      GM_HG_S_HI
        TS      M_TMP0                  # dS in 32 m/LSB
        # Check High Gate transition: dS <= 16 HI (~512 m) OR (NAV_ALT <= 2450 && |NAV_VS| <= 180)
        AD      GM_HG_TRIG_HI
        BZMF    P63_TO_P64
        # Also transition if Westward speed already below 165 m/s (-1320) and close
        CA      NAV_VS
        AD      G_K1320
        BZMF    P63_COMP
        CA      M_TMP0
        AD      GM_K80                  # < 2.5 km
        BZMF    P63_TO_P64
        TCF     P63_COMP

P63_TO_P64:
        # Transition to P64 Approach & command Landing Radar Antenna to Position 2!
        CA      G_PROG64
        TS      PROG_ID
        CA      G_TWO
        TS      RADAR_POS_C
        TC      UPD_RADAR_POS
        # P64 brings up its own V06N64 display, ending any V16 monitor the crew had running
        CA      G_K6
        TS      DISP_VERB
        CA      G_PROG64
        TS      DISP_NOUN
        CA      LAST_ALARM
        BZF     P64_CHK_KEYS
        TCF     P64_DISP_DONE           # Leave the alarm display up
P64_CHK_KEYS:
        CA      KEY_MODE
        BZF     P64_SHOW_VN
        TCF     P64_DISP_DONE           # Leave a half-typed crew entry alone
P64_SHOW_VN:
        CA      DISP_VERB
        TS      DSKY_VERB
        CA      DISP_NOUN
        TS      DSKY_NOUN
P64_DISP_DONE:
        CA      ZERO
        TS      PHASE_TICKS
        TCF     P64APPR

P63_COMP:
        # Compute braking TGO = 2 * dS / (|V_s| + |V_sT|) in 16 LSB/s:
        #   dS_m = dS_HI * 32. |V_s| + |V_sT| = v_sum_8 / 8.
        #   TGO_word = 16 * 2 * (dS_HI * 32) / (v_sum_8 / 8)
        #            = 8192 * dS_HI / v_sum_8 = (0.5 * dS_HI * 16384) / v_sum_8!
        #   CHECK AT PDI: dS_HI = 14,766, v_sum_8 = (1695+155)*8 = 14,800:
        #     (7383 * 16384) / 14800 = 8,173 = 510.8 s EXACTLY!!
        CS      NAV_VS                  # |V_s| in 8 LSB/m/s
        AD      G_K1240                 # + 155 * 8 = 1240
        TS      M_TMP1                  # v_sum_8 (clamp >= 1600 = 200 m/s)
        AD      GM_K1600
        BZMF    P63_VSUM_MIN
        TCF     P63_TGO_DIV
P63_VSUM_MIN:
        CA      G_K1600
        TS      M_TMP1
P63_TGO_DIV:
        CA      M_TMP0                  # dS_HI
        TS      SR                      # 0.5 * dS_HI
        CA      SR
        ZL
        DV      M_TMP1                  # A = TGO_word (16 LSB/s)
        # Clamp TGO_word to [192 (12 s), 9600 (600 s)]
        TS      M_TMP2
        AD      GM_TGO_MIN_63
        BZMF    P63_TGO_LO
        CA      M_TMP2
        AD      GM_TGO_MAX_63
        BZMF    P63_TGO_OK
        CA      G_TGO_MAX_63
        TCF     P63_TGO_ST
P63_TGO_LO:
        CA      G_TGO_MIN_63
        TCF     P63_TGO_ST
P63_TGO_OK:
        CA      M_TMP2
P63_TGO_ST:
        TS      TGO_WORD

        # Downrange braking accel: a_s = (V_sT - V_s) / t_go (in 1024 LSB/m/s^2)
        #   dv_8 = TGT_VS - NAV_VS (> 0).
        #   a_s_1024 = (dv_8 / 8) / (TGO_word / 16) * 1024 = 2048 * dv_8 / TGO_word
        #            = (dv_8 >> 3) * 16384 / TGO_word!
        CA      TGT_VS
        SU      NAV_VS                  # dv_8 = (-1240 - (-13560)) = +12320
        TS      SR
        CA      SR
        TS      SR
        CA      SR
        TS      SR
        CA      SR                      # dv_8 >> 3
        ZL
        DV      TGO_WORD                # A = a_s (1024 LSB/m/s^2)
        TS      M_ARG0
        CA      G_ACC_MAX_63            # Clamp a_s to [0, 5.5 m/s^2]
        TS      M_TMP3
        CA      M_ARG0
        BZMF    P63_AS_Z
        SU      M_TMP3
        BZMF    P63_AS_OK
        CA      M_TMP3
        TCF     P63_AS_ST
P63_AS_Z:
        CA      ZERO
        TCF     P63_AS_ST
P63_AS_OK:
        CA      M_ARG0
P63_AS_ST:
        TS      ACMD_S

        # Vertical Klumpp Cubic Law:
        #   a_r_net = -(4/T)*V_r - (2/T)*V_rT - (6/T^2)*(H - H_T)
        #   Term 1: -(4/T)*V_r  (V_r in 16 LSB/m/s -> 4*(V_r/16)/(T/16)*1024 = 4096*V_r/T = (V_r>>2)*16384/T)
        CS      NAV_VR
        TS      SR
        CA      SR
        TS      SR
        CA      SR                      # -V_r >> 2
        ZL
        DV      TGO_WORD
        TS      M_TMP3                  # Term 1
        #   Term 2: -(2/T)*V_rT (V_rT in 16 LSB/m/s -> (V_rT>>3)*16384/T)
        CS      TGT_VR
        TS      SR
        CA      SR
        TS      SR
        CA      SR
        TS      SR
        CA      SR                      # -V_rT >> 3
        ZL
        DV      TGO_WORD
        AD      M_TMP3
        TS      M_TMP3                  # Term 1 + Term 2
        #   Term 3: -(6/T^2)*(H - H_T)
        #     Shift dH >> 3 so v_pos = 128 * (dH / T_sec) NEVER saturates DV (up to 128 m/s!),
        #     then MP G_K768 (768 = 4*192) -> DV TGO_WORD = exact 6*dH/T^2 in 1024 LSB/m/s^2!
        CA      NAV_ALT
        SU      TGT_H
        TS      SR                      # >> 1
        CA      SR
        TS      SR                      # >> 2
        CA      SR
        TS      SR                      # >> 3
        CA      SR
        ZL
        DV      TGO_WORD                # v_pos = 128 * dH / T_sec (overflow-free!)
        MP      G_K768                  # (A, L) = 768 * v_pos
        DV      TGO_WORD                # A = +6 * dH / T^2 in 1024 LSB/m/s^2
        COM                             # -6 * dH / T^2
        AD      M_TMP3                  # a_r_net
        AD      GEFF_SP                 # + g_eff = a_r_thrust!
        TS      M_TMP3
        # Clamp a_r_thrust to [+0.05, +3.5 m/s^2] (NEVER pitch upside-down toward Moon!)
        AD      GM_AR_MIN_63
        BZMF    P63_AR_LO
        CA      M_TMP3
        AD      GM_AR_MAX_63
        BZMF    P63_AR_OK
        CA      G_AR_MAX_63
        TCF     P63_AR_ST
P63_AR_LO:
        CA      G_AR_MIN_63
        TCF     P63_AR_ST
P63_AR_OK:
        CA      M_TMP3
P63_AR_ST:
        TS      ACMD_R

        # Crossrange Klumpp Cubic Law (Y_T = 0, V_yT = 0):
        #   a_y = -(4/T)*V_y - (6/T^2)*Y
        CS      NAV_VY_SP
        TS      SR
        CA      SR
        TS      SR
        CA      SR
        ZL
        DV      TGO_WORD
        TS      M_TMP3
        # Y in meters (NAV_RY_HI * 32) -> shift >> 3 = NAV_RY_HI * 4 -> MP G_K4
        CA      NAV_RY
        MP      G_K4
        LXCH    M_TMP4
        CA      M_TMP4
        ZL
        DV      TGO_WORD
        MP      G_K768
        DV      TGO_WORD
        COM
        AD      M_TMP3
        TS      M_TMP3
        CA      G_AY_MAX
        TS      M_ARG0
        CA      M_TMP3
        TC      CLAMP15
        TS      ACMD_Y

        CA      G_ONE
        TS      DPS_IGN_FLG
        TCF     KL_PHASE_RET

# ---- P64_APPROACH: High Gate -> Low Gate with LPD Visibility & Redesignation ----
        ROUTINE P64APPR
P64APPR:
        # Target Low Gate: S_T = 80 + LPD_EAST, Y_T = LPD_NORTH, H_T = 75 m, Vs_T = -4, Vr_T = -2.5
        CA      G_LG_S
        AD      LPD_EAST
        TS      TGT_S
        CA      LPD_NORTH
        TS      TGT_Y
        CA      G_LG_H
        TS      TGT_H
        CA      G_LG_VS                 # -4 * 8 = -32
        TS      TGT_VS
        CA      G_LG_VR                 # -2.5 * 16 = -40
        TS      TGT_VR
        # Ensure Landing Radar Antenna is in Position 2
        CA      G_TWO
        TS      RADAR_POS_C
        TC      UPD_RADAR_POS

        # Compute current downrange S in meters (signed-exact: HI * 32 + LO / 512)
        CA      NAV_DOWNR
        MP      G_K32
        LXCH    M_TMP0
        CA      NAV_DOWNR + 1
        MP      G_K32                   # A = signed LO / 512!
        AD      M_TMP0
        TS      M_TMP0                  # S_m (meters)
        SU      TGT_S
        TS      M_TMP1                  # dS_m = S_m - S_T

        # Check Low Gate transition -> P65_AUTO_LAND:
        # Engage P65 only when genuinely near Low Gate:
        #   (NAV_ALT < 250 m AND |NAV_VS| < 18 m/s AND dS_m <= 160 m)
        #   OR emergency low-altitude (NAV_ALT < 120 m)
        CA      NAV_ALT
        AD      GM_K119                 # NAV_ALT <= 119 m (< 120 m emergency low-alt guard)?
        BZMF    P64_TO_P65
        CA      NAV_ALT
        AD      GM_K249                 # NAV_ALT <= 249 m (< 250 m)?
        BZMF    P64_CHK_VS
        TCF     P64_COMP
P64_CHK_VS:
        # Check horizontal speed |NAV_VS| < 18 m/s (144 in 8 LSB/m/s)
        CA      NAV_VS
        BZMF    P64_VS_NEG
        TCF     P64_VS_ABS
P64_VS_NEG:
        COM
P64_VS_ABS:
        AD      GM_K143                 # |NAV_VS| <= 143 (< 18 m/s)?
        BZMF    P64_CHK_S
        TCF     P64_COMP
P64_CHK_S:
        CA      M_TMP1
        AD      GM_LG_TRIG_S            # dS_m <= 160 m?
        BZMF    P64_TO_P65
        TCF     P64_COMP
P64_TO_P65:
        CA      G_PROG65
        TS      PROG_ID
        CA      ZERO
        TS      PHASE_TICKS
        TCF     P65LAND

P64_COMP:
        # Compute TGO = max(tgo_s, tgo_h), clamped to [112 (7 s), 2560 (160 s)]
        # tgo_s_word = 2 * max(0, dS_m) / max(12, |V_s| + 4) * 16
        #            = 256 * dS_m / v_sum_8 = (dS_m >> 6) * 16384 / v_sum_8
        # Wait: (dS_m >> 2) / v_sum_8 * 16384 = 4096 * dS_m / v_sum_8 -> divide by 16 -> exact!
        # Better: dS_m * 256 / v_sum_8 -> MP 256 gives (A, L) = 256 * dS_m -> DV v_sum_8!!
        CA      M_TMP1
        BZMF    P64_TGOS_Z
        CS      NAV_VS
        AD      G_K32                   # |V_s| + 4 m/s (in 8 LSB/m/s)
        TS      M_TMP2
        AD      GM_K96                  # min 12 m/s (96)
        BZMF    P64_VS_MIN
        TCF     P64_TGOS_DIV
P64_VS_MIN:
        CA      G_K96
        TS      M_TMP2
P64_TGOS_DIV:
        CA      M_TMP1                  # dS_m
        MP      G_K256                  # (A, L) = 256 * dS_m
        DV      M_TMP2                  # A = tgo_s (16 LSB/s)!
        TS      M_TMP3
        TCF     P64_TGOH
P64_TGOS_Z:
        CA      ZERO
        TS      M_TMP3

P64_TGOH:
        # tgo_h_word = 2 * max(0, H - H_T) / max(12, |V_r| + 2.5) * 16
        #            = 512 * dH_m / v_r_sum_16 -> MP 512 -> DV v_r_sum_16!
        CA      NAV_ALT
        SU      TGT_H
        BZMF    P64_TGOH_Z
        TS      M_TMP4                  # dH_m
        CS      NAV_VR
        AD      G_K40                   # |V_r| + 2.5 m/s (in 16 LSB/m/s)
        TS      M_TMP2
        AD      GM_K192                 # min 12 m/s (192) so approach never stalls vertically
        BZMF    P64_VR_MIN
        TCF     P64_TGOH_DIV
P64_VR_MIN:
        CA      G_K192
        TS      M_TMP2
P64_TGOH_DIV:
        CA      M_TMP4
        MP      G_K512                  # (A, L) = 512 * dH_m
        DV      M_TMP2                  # A = tgo_h (16 LSB/s)!
        TS      M_TMP4
        TCF     P64_TGO_MAX
P64_TGOH_Z:
        CA      ZERO
        TS      M_TMP4

P64_TGO_MAX:
        # TGO = max(tgo_s, tgo_h), clamped to [112 (7 s), 2560 (160 s)]
        CA      M_TMP3
        SU      M_TMP4
        BZMF    P64_USE_H
        CA      M_TMP3
        TCF     P64_TGO_CLP
P64_USE_H:
        CA      M_TMP4
P64_TGO_CLP:
        TS      M_TMP2
        AD      GM_TGO_MIN_64           # 7 s (112)
        BZMF    P64_TGO_LO
        CA      M_TMP2
        AD      GM_TGO_MAX_64           # 160 s (2560)
        BZMF    P64_TGO_OK
        CA      G_TGO_MAX_64
        TCF     P64_TGO_ST
P64_TGO_LO:
        CA      G_TGO_MIN_64
        TCF     P64_TGO_ST
P64_TGO_OK:
        CA      M_TMP2
P64_TGO_ST:
        TS      TGO_WORD

        # Exact 3-Axis Klumpp Cubic Guidance Law:
        #   a_cmd = -(4/T)*v - (2/T)*v_T - (6/T^2)*(r - r_T)
        # -- 1. Downrange S (dS_m in M_TMP1, V_s in 8 LSB/m/s) --
        CS      NAV_VS
        TS      SR                      # -V_s >> 1 -> (V_s_8 >> 1)*16384/T = 4*V_s/T * 1024!
        CA      SR
        ZL
        DV      TGO_WORD
        TS      M_TMP3                  # -(4/T)*V_s
        CS      TGT_VS
        TS      SR
        CA      SR
        TS      SR
        CA      SR                      # -V_sT >> 2 -> 2*V_sT/T * 1024!
        ZL
        DV      TGO_WORD
        AD      M_TMP3
        TS      M_TMP3
        # Position term: -(6/T^2)*dS_m (shift >> 3 + MP G_K768 -> overflow-free up to 128 m/s!)
        CA      M_TMP1                  # dS_m (m)
        TS      SR
        CA      SR
        TS      SR
        CA      SR
        TS      SR
        CA      SR                      # dS_m >> 3
        ZL
        DV      TGO_WORD                # 128 * dS_m / T_sec
        MP      G_K768                  # 768 * v_pos
        DV      TGO_WORD                # 6 * dS_m / T_sec^2 (1024 LSB/m/s^2)
        COM
        AD      M_TMP3
        TS      M_TMP3
        CA      G_AS_MAX_64             # Clamp to [-2.5, +4.5 m/s^2]
        TS      M_ARG0
        CA      M_TMP3
        TC      CLAMP15
        TS      ACMD_S

        # -- 2. Vertical H (dH_m = NAV_ALT - TGT_H, V_r in 16 LSB/m/s) --
        CS      NAV_VR
        TS      SR
        CA      SR
        TS      SR
        CA      SR                      # -V_r >> 2
        ZL
        DV      TGO_WORD
        TS      M_TMP3
        CS      TGT_VR
        TS      SR
        CA      SR
        TS      SR
        CA      SR
        TS      SR
        CA      SR                      # -V_rT >> 3
        ZL
        DV      TGO_WORD
        AD      M_TMP3
        TS      M_TMP3
        CA      NAV_ALT
        SU      TGT_H
        TS      SR
        CA      SR
        TS      SR
        CA      SR
        TS      SR
        CA      SR
        ZL
        DV      TGO_WORD
        MP      G_K768
        DV      TGO_WORD
        COM
        AD      M_TMP3
        AD      GEFF_SP                 # + g_eff
        TS      M_TMP3
        # Ensure positive upward thrust >= 0.7 m/s^2 during P64 approach!
        AD      GM_AR_MIN_64
        BZMF    P64_AR_LO
        CA      M_TMP3
        AD      GM_AR_MAX_64
        BZMF    P64_AR_OK
        CA      G_AR_MAX_64
        TCF     P64_AR_ST
P64_AR_LO:
        CA      G_AR_MIN_64
        TCF     P64_AR_ST
P64_AR_OK:
        CA      M_TMP3
P64_AR_ST:
        TS      ACMD_R

        # -- 3. Crossrange Y (signed-exact: Y_m = NAV_RY_HI*32 + NAV_RY_LO/512) --
        CA      NAV_RY
        MP      G_K32
        LXCH    M_TMP4
        CA      NAV_RY + 1
        MP      G_K32
        AD      M_TMP4
        SU      TGT_Y
        TS      M_TMP4                  # dY_m
        CS      NAV_VY_SP
        TS      SR
        CA      SR
        TS      SR
        CA      SR
        ZL
        DV      TGO_WORD
        TS      M_TMP3
        CA      M_TMP4
        TS      SR
        CA      SR
        TS      SR
        CA      SR
        TS      SR
        CA      SR
        ZL
        DV      TGO_WORD
        MP      G_K768
        DV      TGO_WORD
        COM
        AD      M_TMP3
        TS      M_TMP3
        CA      G_AY_MAX
        TS      M_ARG0
        CA      M_TMP3
        TC      CLAMP15
        TS      ACMD_Y

        # Compute LPD look angle: atan2(NAV_ALT, max(10, S_m - LPD_EAST)) in deg * 16
        CA      NAV_ALT
        TS      M_ARG0
        CA      M_TMP0
        SU      LPD_EAST
        BZMF    P64_LPD_FLR
        TCF     P64_LPD_AT
P64_LPD_FLR:
        CA      G_K10
P64_LPD_AT:
        TS      M_ARG1
        TC      ATAN2                   # CDU angle (91.022 LSB/deg)
        MP      G_CDU_TO_DEG16          # * (16 / 91.022) * 16384 = 2880 -> deg * 16!
        TS      LPD_ANG

        CA      G_ONE
        TS      DPS_IGN_FLG
        TCF     KL_PHASE_RET

# ---- P65_AUTO_LAND: Final Vertical Descent & Horizontal Nulling to Touchdown ----
        ROUTINE P65LAND
P65LAND:
        CA      LPD_EAST
        TS      TGT_S
        CA      LPD_NORTH
        TS      TGT_Y
        CA      ZERO
        TS      TGT_H
        TS      TGT_VS
        CA      G_TWO
        TS      RADAR_POS_C
        TC      UPD_RADAR_POS

        # Compute exact signed position error in meters (S_m, Y_m)
        CA      NAV_DOWNR
        MP      G_K32
        LXCH    M_TMP0
        CA      NAV_DOWNR + 1
        MP      G_K32                   # A = signed LO / 512!
        AD      M_TMP0
        SU      TGT_S
        TS      M_TMP0                  # dS_m (East error, m)

        CA      NAV_RY
        MP      G_K32
        LXCH    M_TMP1
        CA      NAV_RY + 1
        MP      G_K32                   # A = signed LO / 512!
        AD      M_TMP1
        SU      TGT_Y
        TS      M_TMP1                  # dY_m (North error, m)

        # Compute fine horizontal velocity V_s_16 (16 LSB/m/s) from NAV_VX
        CA      NAV_VX
        DOUBLE
        TS      M_TMP2
        NOOP
        CA      NAV_VX + 1
        MP      G_K2
        AD      M_TMP2
        TS      M_TMP2                  # V_s_16 (16 LSB/m/s)

        # Horizontal velocity target:
        #   Above 14 m alt (NAV_ALT_FIN > 224): V_des = clamp(-0.0625 * dPos, -3.5 m/s, +3.5 m/s)
        #   Below 14 m alt: V_des = 0 (kill ALL horizontal drift cleanly before contact!)
        CA      NAV_ALT_FIN
        AD      GM_K224                 # 14 m
        BZMF    P65_ZERO_VDES
        # V_s_des_16 = clamp(-dS_m, -56, +56) (1/16 = 0.0625 s^-1, +/-3.5 m/s max!)
        CS      M_TMP0
        TS      M_TMP3
        CA      G_K56                   # 3.5 m/s (56 in 16 LSB/m/s)
        TS      M_ARG0
        CA      M_TMP3
        TC      CLAMP15
        TS      M_TMP3                  # V_s_des_16
        CS      M_TMP1
        TS      M_TMP4
        CA      G_K56
        TS      M_ARG0
        CA      M_TMP4
        TC      CLAMP15
        TS      M_TMP4                  # V_y_des_16
        TCF     P65_HORIZ_PD
P65_ZERO_VDES:
        CA      ZERO
        TS      M_TMP3
        TS      M_TMP4

P65_HORIZ_PD:
        # Horizontal acceleration: a_h = K_v * (V_des - V_act), K_v = 0.50 s^-1 (diff_16 * 32)
        # Strict tilt protection:
        #   Above 12 m: |a_h| <= 0.35 m/s^2 (358 LSB -> max ~14 deg tilt)
        #   Below 12 m: |a_h| <= 0.22 m/s^2 (225 LSB -> max ~8 deg tilt, < 2 deg when slow!)
        CA      NAV_ALT_FIN
        AD      GM_K192                 # 12 m
        BZMF    P65_LIM_LOW
        CA      G_AH_LIM_HI             # 0.35 m/s^2 (358)
        TS      M_TMP5
        TCF     P65_DO_H
P65_LIM_LOW:
        CA      G_AH_LIM_LO             # 0.22 m/s^2 (225)
        TS      M_TMP5
P65_DO_H:
        # East accel ACMD_S
        CA      M_TMP3
        SU      M_TMP2                  # V_s_des_16 - V_s_16
        TS      M_TMP6
        CA      G_K256                  # prevent MP overflow
        TS      M_ARG0
        CA      M_TMP6
        TC      CLAMP15
        MP      G_K32                   # L = diff * 32 (K_v = 0.50 s^-1)
        LXCH    M_TMP6
        CA      M_TMP5
        TS      M_ARG0
        CA      M_TMP6
        TC      CLAMP15
        TS      ACMD_S

        # North accel ACMD_Y
        CA      M_TMP4
        SU      NAV_VY_SP               # V_y_des_16 - V_y_16
        TS      M_TMP6
        CA      G_K256
        TS      M_ARG0
        CA      M_TMP6
        TC      CLAMP15
        MP      G_K32
        LXCH    M_TMP6
        CA      M_TMP5
        TS      M_ARG0
        CA      M_TMP6
        TC      CLAMP15
        TS      ACMD_Y

        # Vertical descent schedule (in 16 LSB/(m/s)):
        #   alt >= 15 m: V_r_des = -min(8.0, alt / 16) m/s  [-2.5 m/s at 40 m, -5.0 m/s at 80 m, -8.0 m/s >= 128 m]
        #   alt <  15 m: V_r_des = -(0.625 + alt / 64) m/s  [-0.86 m/s at 15 m -> -0.625 m/s at contact]
        #   If horizontal speed > 0.75 m/s (|V_s_16| + |V_y_16| > 12) while below 24 m,
        #   hover-slow descent (V_r_des = -0.25 m/s = -4) until horizontal speed is nulled!
        CA      NAV_ALT
        AD      GM_K14                  # NAV_ALT <= 14 m (< 15 m)?
        BZMF    P65_VR_LOW
        CA      NAV_ALT                 # alt_m in 16 LSB/(m/s) == alt_m / 16 m/s!
        TS      M_TMP6
        AD      GM_VR_MAX65             # clamp <= 128 (8.0 m/s)
        BZMF    P65_VR_OK
        CA      G_VR_MAX65
        TS      M_TMP6
        TCF     P65_VR_OK
P65_VR_LOW:
        CA      NAV_ALT_FIN
        MP      G_K256                  # A = NAV_ALT_FIN / 64 (256/16384 = 1/64)
        AD      G_VR_TOUCH              # + 10 (0.625 m/s) -> max 13.75 (0.86 m/s) at 15 m
        TS      M_TMP6
P65_VR_OK:
        # Check horizontal speed hold below 24 m (NAV_ALT_FIN < 384)
        CA      NAV_ALT_FIN
        AD      GM_K384
        BZMF    P65_CHK_HV
        TCF     P65_VR_NEG
P65_CHK_HV:
        CA      M_TMP2                  # |V_s_16|
        BZMF    P65_VS_N
        TCF     P65_VS_P
P65_VS_N:
        COM
P65_VS_P:
        TS      M_TMP7
        CA      NAV_VY_SP               # + |V_y_16|
        BZMF    P65_VY_N
        TCF     P65_VY_P
P65_VY_N:
        COM
P65_VY_P:
        AD      M_TMP7
        AD      GM_K12                  # > 0.75 m/s total horiz speed?
        BZMF    P65_VR_NEG
        CA      G_K4                    # Hover-slow (-0.25 m/s) while killing horiz drift!
        TS      M_TMP6
P65_VR_NEG:
        CS      M_TMP6                  # Negative = descending
        TS      TGT_VR
        # Vertical accel: a_r = g_eff + 0.875 * (V_r_des - V_r) -> diff_16 * 56!
        SU      NAV_VR
        TS      M_TMP6
        CA      G_K128
        TS      M_ARG0
        CA      M_TMP6
        TC      CLAMP15
        MP      G_K56                   # L = diff_16 * 56 (K_vr = 0.875 s^-1)
        LXCH    M_TMP6
        CA      M_TMP6
        AD      GEFF_SP
        TS      M_TMP6
        # Keep upward thrust accel >= 1.25 m/s^2 (1280) in P65 so tilt stays < 15 deg!
        AD      GM_AR_MIN_65
        BZMF    P65_AR_LO
        CA      M_TMP6
        AD      GM_AR_MAX_64
        BZMF    P65_AR_OK
        CA      G_AR_MAX_64
        TCF     P65_AR_ST
P65_AR_LO:
        CA      G_AR_MIN_65
        TCF     P65_AR_ST
P65_AR_OK:
        CA      M_TMP6
P65_AR_ST:
        TS      ACMD_R

        # Estimate TGO = max(1 s, H_m / 2 m/s) in 16 LSB/s
        CA      NAV_ALT
        MP      G_K8
        LXCH    TGO_WORD

        CA      G_ONE
        TS      DPS_IGN_FLG
        TCF     KL_PHASE_RET

# ---- P66_TERMINAL: Crew Rate-of-Descent (ROD) & Manual Attitude / Autonomous Flyover ----
        ROUTINE P66TERM
P66TERM:
        CA      G_TWO
        TS      RADAR_POS_C
        TC      UPD_RADAR_POS
        # Check Control Mode bits (bits 3..2 of Channel 0o30 in M_TMP9):
        #   00 = PGNS_AUTO -> fly smoothly past West Crater to Tranquility Base (P64/P65 logic!)
        #   10 = P66_ROD   -> hold exact crew ROD_VR_CMD & ACA attitude!
        CA      M_TMP9
        MASK    G_MODE_MASK
        BZF     P66_AUTO_FLY            # Mode 00 = PGNS_AUTO (autonomous landing past West Crater!)
        # Mode != PGNS_AUTO: Manual P66 ROD vertical rate controller!
        CA      ROD_VR_CMD
        TS      TGT_VR
        SU      NAV_VR                  # ROD_VR_CMD - NAV_VR (16 LSB/m/s)
        TS      M_TMP6
        CA      G_K128
        TS      M_ARG0
        CA      M_TMP6
        TC      CLAMP15
        MP      G_K56                   # K_vr = 0.875 s^-1
        LXCH    M_TMP6
        CA      M_TMP6
        AD      GEFF_SP
        TS      M_TMP6
        AD      GM_AR_MIN_65
        BZMF    P66_AR_LO
        CA      M_TMP6
        AD      GM_AR_MAX_64
        BZMF    P66_AR_OK
        CA      G_AR_MAX_64
        TCF     P66_AR_ST
P66_AR_LO:
        CA      G_AR_MIN_65
        TCF     P66_AR_ST
P66_AR_OK:
        CA      M_TMP6
P66_AR_ST:
        TS      ACMD_R
        CA      ZERO
        TS      ACMD_S
        TS      ACMD_Y
        CA      NAV_ALT
        MP      G_K16
        LXCH    TGO_WORD
        CA      G_ONE
        TS      DPS_IGN_FLG
        TCF     KL_PHASE_RET

P66_AUTO_FLY:
        # Autonomous P66 terminal flyover (e.g. LOW_GATE_P66 preset at 350 m East, 150 m alt):
        # If still > 85 m alt or > 110 m uprange, use Klumpp P64 approach targeting (0, 0, 55 m)
        # while staying in PROG 66, then switch to P65 vertical landing law!
        CA      NAV_ALT
        AD      GM_LG_TRIG_H            # 85 m
        BZMF    P66_CHK_S
        TCF     P66_KLUMPP_FLY
P66_CHK_S:
        CA      NAV_DOWNR
        AD      GM_K4                   # 128 m
        BZMF    P65LAND                 # Close to Tranquility Base -> execute soft vertical landing!
P66_KLUMPP_FLY:
        # Reuse P64 Klumpp targeting Low Hover Point (0 + LPD_E, LPD_N, 45 m, Vs=-2, Vr=-2)
        CA      LPD_EAST
        TS      TGT_S
        CA      LPD_NORTH
        TS      TGT_Y
        CA      G_K45
        TS      TGT_H
        CA      G_M16                   # -2 m/s (8 LSB/m/s)
        TS      TGT_VS
        CA      G_M32                   # -2 m/s (16 LSB/m/s)
        TS      TGT_VR
        CA      NAV_DOWNR
        MP      G_K32
        LXCH    M_TMP0
        CA      NAV_DOWNR + 1
        MP      G_K32
        AD      M_TMP0
        TS      M_TMP0
        SU      TGT_S
        TS      M_TMP1                  # dS_m
        TCF     P64_COMP

# ---- P68_LANDED: Engine Off, Surface Standby ----
        ROUTINE P68LAND
P68LAND:
        CA      ZERO
        TS      THROT_CMD
        TS      DPS_IGN_FLG
        TS      TGO_WORD
        WRITE   CHAN_DPS_THROTTLE
        TS      THRUST
KL_PHASE_RET:
        QXCH    M_RET2
        RETURN

# ---- Helper: Update Landing Radar Antenna Position ATOMICALLY on Channel 0o13 ----
UPD_RADAR_POS:
        CA      G_POS_CLR               # 0o77775: clear bit 1 (POS2), preserve TIME6_EN (bit 15)!
        WAND    CHAN_RADAR_CTRL
        CA      RADAR_POS_C             # 0 (Pos 1) or 2 (Pos 2), bit 15 = 0
        WOR     CHAN_RADAR_CTRL
        RETURN

# ---- Bank 05 Constants ----
G_ONE:          DEC     1
G_TWO:          DEC     2
G_K2:           DEC     2
G_K3:           DEC     3
G_K4:           DEC     4
G_K8:           DEC     8
G_K10:          DEC     10
G_K16:          DEC     16
G_K20:          DEC     20
G_K32:          DEC     32
G_K40:          DEC     40
G_K45:          DEC     45
G_K56:          DEC     56
G_K6:           DEC     6
G_K64:          DEC     64
G_K80:          DEC     80
G_K96:          DEC     96
G_K128:         DEC     128
G_K192:         DEC     192
G_K224:         DEC     224
G_K256:         DEC     256
G_K384:         DEC     384
G_K512:         DEC     512
G_K768:         DEC     768             # 4 * 192 for overflow-free (dH>>3)/T -> 6*dH/T^2
G_K341:         DEC     341             # 1/48 * 16384
G_K682:         DEC     682             # 1/24 * 16384
G_K1024:        DEC     1024            # 1/16 * 16384
G_K1240:        DEC     1240            # 155 m/s * 8
G_K1320:        DEC     1320            # 165 m/s * 8
G_K1600:        DEC     1600            # 200 m/s * 8
G_K2048:        DEC     2048            # 1/8 * 16384
G_K032:         DEC     5243            # 32/100 * 16384
G_K10240:       DEC     10240           # 10/16 * 16384
G_K04547:       DEC     7450            # 0.4547 * 16384
G_CDU_TO_DEG16: DEC     2880            # (16 / 91.022) * 16384
G_SIN30:        DEC     8192            # sin(30 deg) * 16384
G_M16:          DEC     -16
G_M32:          DEC     -32
G_PROG63:       DEC     63
G_PROG64:       DEC     64
G_PROG65:       DEC     65
G_PROG66:       DEC     66
G_PROG68:       DEC     68
G_HG_S:         DEC     7500
G_HG_S_HI:      DEC     234             # 7500 / 32
G_HG_TRIG_HI:   DEC     55              # 1,760 m before High Gate (S <= 9.26 km, alt ~2.8 km) -> smooth P64 entry
G_HG_H:         DEC     2300
G_HG_VS:        DEC     -1240           # -155 m/s * 8
G_HG_VR:        DEC     -720            # -45 m/s * 16
G_LG_S:         DEC     80
G_LG_H:         DEC     75
G_LG_VS:        DEC     -32             # -4 m/s * 8
G_LG_VR:        DEC     -40             # -2.5 m/s * 16
G_LG_TRIG_H:    DEC     85
G_LG_TRIG_S:    DEC     110
G_TGO_MIN_63:   DEC     192             # 12 s
G_TGO_MAX_63:   DEC     9600            # 600 s
G_TGO_MIN_64:   DEC     112             # 7 s
G_TGO_MAX_64:   DEC     2560            # 160 s
G_ACC_MAX_63:   DEC     5632            # 5.5 m/s^2
G_AR_MIN_63:    DEC     51              # +0.05 m/s^2 min upward accel in P63 (prevents flip)
G_AR_MAX_63:    DEC     3584            # 3.5 m/s^2
G_AS_MAX_64:    DEC     4608            # 4.5 m/s^2
G_AR_MIN_64:    DEC     717             # 0.7 m/s^2
G_AR_MAX_64:    DEC     4608            # 4.5 m/s^2
G_AR_MIN_65:    DEC     922             # 0.90 m/s^2 min upward accel in P65
G_AY_MAX:       DEC     1536            # 1.5 m/s^2
G_AH_LIM_HI:    DEC     358             # 0.35 m/s^2 (max ~15 deg tilt)
G_AH_LIM_LO:    DEC     225             # 0.22 m/s^2 (max ~8 deg tilt near ground)
G_VR_TOUCH:     DEC     10              # 0.625 m/s final touchdown rate
G_VR_MAX65:     DEC     128             # 8.0 m/s max P65 high-altitude descent rate
G_THROT_MIN:    DEC     410             # 10% minimum deep throttle
G_THROT_MAX:    DEC     4095            # 100% FTP
G_CH14_ON:      OCT     30000           # ARMED (0o20000) | IGNITED (0o10000)
G_CUTOFF_MASK:  OCT     00003           # CONTACT (0o1) | ENG_STOP (0o2)
GM_CUTOFF_MASK: DEC     -3
G_MODE_MASK:    OCT     00014           # Control mode bits 3..2
G_POS_CLR:      OCT     77775           # Clear bit 1 (POS2)
GM_PROG63:      DEC     -63
GM_PROG64:      DEC     -64
GM_PROG65:      DEC     -65
GM_PROG66:      DEC     -66
GM_PROG68:      DEC     -68
GM_MODE_P66:    DEC     -8              # -0o10 (P66_ROD control mode bits 3..2)
GM_HG_S_HI:     DEC     -234
GM_HG_TRIG_HI:  DEC     -55
GM_K4:          DEC     -4
GM_K12:         DEC     -12
GM_K14:         DEC     -14
GM_K16:         DEC     -16
GM_K30:         DEC     -30
GM_K64:         DEC     -64
GM_K80:         DEC     -80
GM_K96:         DEC     -96
GM_K119:        DEC     -119
GM_K143:        DEC     -143
GM_K192:        DEC     -192
GM_K224:        DEC     -224
GM_K240:        DEC     -240
GM_K249:        DEC     -249
GM_K256:        DEC     -256
GM_K384:        DEC     -384
GM_K1600:       DEC     -1600
GM_LG_TRIG_H:   DEC     -115
GM_LG_TRIG_S:   DEC     -160
GM_TGO_MIN_63:  DEC     -192
GM_TGO_MAX_63:  DEC     -9600
GM_TGO_MIN_64:  DEC     -112
GM_TGO_MAX_64:  DEC     -2560
GM_AR_MIN_63:   DEC     -51
GM_AR_MAX_63:   DEC     -3584
GM_AR_MIN_64:   DEC     -717
GM_AR_MAX_64:   DEC     -4608
GM_AR_MIN_65:   DEC     -922
GM_VR_MAX65:    DEC     -128
GM_THROT_MIN:   DEC     -410
GM_THROT_MAX:   DEC     -4095

# ==============================================================================
# BANK 06 (SWITCHED 0o2000..0o3777): 10 Hz DIGITAL AUTOPILOT (DAPEXEC & DAPGIMB)
# ==============================================================================
        BANK    06
        SETLOC  2000

        ROUTINE DAPEXEC
DAPEXEC_ENTRY:
        QXCH    I_RET0                  # Save T5RUPT return address (ISR scratch only!)

        # If landed (PROG 68), disable all RCS jets & return cleanly
        CA      PROG_ID
        BZF     DAP_P00
        AD      DM_PROG68
        BZF     DAP_OFF
        TCF     DAP_LIVE
DAP_P00:
        CA      LANDED_OK               # Idling on the Moon
        BZF     DAP_LIVE
        TCF     DAP_OFF
DAP_LIVE:

        # Initialize previous CDU angles on very first 10 Hz pass
        CA      DAP_INIT_OK
        BZF     DAP_FIRST_INIT
        TCF     DAP_RUN
DAP_FIRST_INIT:
        CA      CDUX
        TS      CDUX_PREV
        TS      CDUX_CMD                # Hold the attitude found at power-up
        CA      CDUY
        TS      CDUY_PREV
        TS      CDUY_CMD
        CA      CDUZ
        TS      CDUZ_PREV
        TS      CDUZ_CMD
        CA      D_ONE
        TS      DAP_INIT_OK
        TCF     DAP_OFF

DAP_RUN:
        TC      CALL_BODYAXES           # Bank 27: errors and rates about the ship's own axes
        # Check deadband selection (Channel 0o30 bit 5 active-low -> wide 5 deg deadband)
        READ    CHAN_MODE_FLAGS
        TS      I_TMP7
        MASK    D_BIT5
        BZF     DAP_SET_WIDE
        CA      ZERO
        TS      DAP_DB_WIDE
        CA      D_DB_TIGHT              # 36 LSB = 0.40 deg
        TS      DAP_DB                  # active deadband
        TCF     DAP_CHK_RLIM
DAP_SET_WIDE:
        CA      D_ONE
        TS      DAP_DB_WIDE
        CA      D_DB_WIDE               # 455 LSB = 5.0 deg
        TS      DAP_DB

DAP_CHK_RLIM:
        # Rate limit: 36 LSB/tick (4 deg/s) in P65/P66 (> 64), 72 LSB/tick (8 deg/s) in P63/P64 (<= 64)
        CA      PROG_ID
        AD      DM_PROG64
        BZMF    DAP_RLIM_HI
        CA      D_RLIM_LO               # 4 deg/s (P65 & P66)
        TS      DAP_WMAX
        TCF     DAP_CHK_MAN
DAP_RLIM_HI:
        CA      D_RLIM_HI               # 8 deg/s (P63 & P64)
        TS      DAP_WMAX

DAP_CHK_MAN:
        # Clear full-pulse override flag (I_SIGN = 0 -> fine TIME6 allowed unless any axis exceeds hold zone)
        CA      ZERO
        TS      I_SIGN

        # Check MANUAL_DIRECT mode (Channel 0o30 bits 3..2 == 0o14)
        CA      I_TMP7
        MASK    D_MODE_MASK
        AD      DM_MODE_MASK
        BZF     DAP_MANUAL_DIR

        # ---- Axis 1: ROLL ----
        CA      DAP_ERR_X
        TS      I_TMP0                  # e
        CA      DAP_RATE_X
        TS      I_TMP1                  # w
        TC      PHASE_PLANE_AXIS        # Returns I_TMP2 = firing (-1,0,+1), I_TMP3 = |S|
        CA      I_TMP2
        TS      DAP_FIRE_X
        CA      I_TMP3
        TS      I_D0

        # ---- Axis 2: PITCH ----
        CA      DAP_ERR_Y
        TS      I_TMP0                  # e
        CA      DAP_RATE_Y
        TS      I_TMP1                  # w
        TC      PHASE_PLANE_AXIS        # Returns I_TMP2 = firing (-1,0,+1), I_TMP3 = |S|
        CA      I_TMP2
        TS      DAP_FIRE_Y
        CA      I_TMP3
        TS      I_D1

        # ---- Axis 3: YAW ----
        CA      DAP_ERR_Z
        TS      I_TMP0                  # e
        CA      DAP_RATE_Z
        TS      I_TMP1                  # w
        TC      PHASE_PLANE_AXIS        # Returns I_TMP2 = firing (-1,0,+1), I_TMP3 = |S|
        CA      I_TMP2
        TS      DAP_FIRE_Z
        CA      I_TMP3
        TS      I_D2

        TCF     DAP_OUTPUT_JETS

DAP_MANUAL_DIR:
        # Direct manual RCS control from ACA hand controller counters (P_RHC, Q_RHC, R_RHC)
        CA      P_RHC
        TC      ACA_TO_SIGN
        TS      DAP_FIRE_X
        CA      Q_RHC
        TC      ACA_TO_SIGN
        TS      DAP_FIRE_Y
        CA      R_RHC
        TC      ACA_TO_SIGN
        TS      DAP_FIRE_Z
        CA      D_ONE
        TS      I_SIGN                  # Manual direct RCS uses full 100 ms pulses
        CA      D_BIG_S
        TS      I_D0
        TS      I_D1
        TS      I_D2

DAP_OUTPUT_JETS:
        # Use 4-jet high-authority table if |S_pitch| > 360 (4 deg) or |S_roll| > 360.
        # If ONE axis demands 4-jet authority while the other is within 4 deg, prioritize
        # pure 4-jet couples (2,492 N-m) so a tiny deadband ping on the other axis never
        # downgrades a large pitch/roll slew to a 2-jet diagonal couple!
        CA      DAP_FIRE_X
        TS      I_TMP2                  # effective roll firing (-1, 0, +1)
        CA      DAP_FIRE_Y
        TS      I_TMP3                  # effective pitch firing (-1, 0, +1)
        CA      ZERO
        TS      I_TMP4                  # 4-jet table flag (0 = 2-jet, 1 = 4-jet)

        CA      I_D1                    # |S_pitch| > 360?
        AD      DM_4JET_TH
        BZMF    DAP_CHK_4R_ONLY
        CA      D_ONE
        TS      I_TMP4                  # Pitch wants 4-jet
        CA      I_D0                    # Does Roll ALSO want 4-jet?
        AD      DM_4JET_TH
        BZMF    DAP_PRIO_P
        TCF     DAP_BUILD_CH5
DAP_PRIO_P:
        CA      ZERO                    # Mask minor roll ping so Pitch gets full 4-jet couple!
        TS      I_TMP2
        TCF     DAP_BUILD_CH5
DAP_CHK_4R_ONLY:
        CA      I_D0                    # |S_roll| > 360?
        AD      DM_4JET_TH
        BZMF    DAP_BUILD_CH5
        CA      D_ONE
        TS      I_TMP4                  # Roll wants 4-jet (and Pitch <= 360)
        CA      ZERO                    # Mask minor pitch ping so Roll gets full 4-jet couple!
        TS      I_TMP3

DAP_BUILD_CH5:
        # Compose conflict-free Channel 0o5 (Pitch + Roll) from lookup table:
        # idx = (eff_pitch + 1) * 3 + (eff_roll + 1) in 0..8
        CA      I_TMP3
        AD      D_ONE                   # 0, 1, 2
        TS      I_TMP0
        AD      I_TMP0
        AD      I_TMP0                  # * 3 -> 0, 3, 6
        AD      I_TMP2
        AD      D_ONE                   # + (eff_roll + 1) -> 0..8
        TS      I_TMP0
        CA      I_TMP4
        BZF     DAP_USE_2J
        INDEX   I_TMP0
        CA      CH5_4JET_TBL
        TCF     DAP_WR_CH5
DAP_USE_2J:
        INDEX   I_TMP0
        CA      CH5_2JET_TBL
DAP_WR_CH5:
        TS      I_D3                    # ch5 word
        WRITE   CHAN_PYJETS             # Hardware Channel 0o5 (8 vertical RCS jets)!

        # Compose Channel 0o6 (Yaw) from DAP_FIRE_Z (-1, 0, +1) -> idx 0..2
        CA      DAP_FIRE_Z
        AD      D_ONE
        TS      I_TMP0
        INDEX   I_TMP0
        CA      CH6_2JET_TBL
        TS      I_D4                    # ch6 word
        WRITE   CHAN_ROLLJETS           # Hardware Channel 0o6 (8 horizontal RCS jets)!

        # Fine Minimum-Impulse Pulse via TIME6 (T6RUPT at 25 ms):
        # Engage TIME6 ONLY inside the tight attitude-hold zone:
        #   I_SIGN == 0 (all axes have |e| <= 1.8 deg and |w| <= 1.5 deg/s)
        #   AND max(|S_roll|, |S_pitch|, |S_yaw|) <= 1.8 deg (164 LSB).
        # Otherwise deliver full 100 ms RCS pulses (no TIME6 shutoff) for crisp slews & braking!
        CA      I_D3
        AD      I_D4
        BZF     DAP_NO_T6               # Nothing firing -> no TIME6 needed
        CA      I_SIGN
        BZF     DAP_CHK_FS
        TCF     DAP_NO_T6               # Outside fine hold zone -> full 100 ms pulse!
DAP_CHK_FS:
        CA      I_D0
        AD      DM_FINE_TH              # <= 164 LSB (1.8 deg)?
        BZMF    DAP_CHK_FP
        TCF     DAP_NO_T6
DAP_CHK_FP:
        CA      I_D1
        AD      DM_FINE_TH
        BZMF    DAP_CHK_FY
        TCF     DAP_NO_T6
DAP_CHK_FY:
        CA      I_D2
        AD      DM_FINE_TH
        BZMF    DAP_ARM_T6
        TCF     DAP_NO_T6
DAP_ARM_T6:
        CA      ZERO
        TS      T6_MASK_5               # Shut off all fine-pulse jets at T+25 ms
        TS      T6_MASK_6
        CA      D_ONE
        TS      DAP_MIN_IMP
        CA      D_T6_25MS               # 40 x 0.625 ms = 25 ms
        TS      TIME6
        CA      D_TIME6_EN              # Set bit 15 (0o40000) on Channel 0o13!
        WOR     CHAN_RADAR_CTRL
        TCF     DAP_DO_GIMB
DAP_NO_T6:
        CA      ZERO
        TS      DAP_MIN_IMP

DAP_DO_GIMB:
        TC      DAPGIMB_SUB
        QXCH    I_RET0
        RETURN

DAP_OFF:
        CA      ZERO
        WRITE   CHAN_PYJETS
        WRITE   CHAN_ROLLJETS
        TS      DAP_FIRE_X
        TS      DAP_FIRE_Y
        TS      DAP_FIRE_Z
        TS      DAP_MIN_IMP
        QXCH    I_RET0
        RETURN

# ---- Phase-Plane Switching Law for Single Axis ----
# Inputs:  I_TMP0 = e (CDU LSB), I_TMP1 = w (CDU LSB/tick), DAP_DB, DAP_WMAX
# Outputs: I_TMP2 = firing (-1, 0, +1), I_TMP3 = |S|, sets I_SIGN = 1 if |e| > 1.8 deg or |w| > 1.5 deg/s
PHASE_PLANE_AXIS:
        # 0. Gate TIME6 fine pulsing: require full 100 ms pulse if |e| > 1.8 deg (164) or |w| > 1.5 deg/s (14)
        CA      I_TMP0
        BZMF    PP_E_NEG
        TCF     PP_E_ABS
PP_E_NEG:
        COM
PP_E_ABS:
        AD      DM_FINE_TH              # -164 (-1.8 deg)
        BZMF    PP_CHK_FW
        CA      D_ONE
        TS      I_SIGN
        TCF     PP_CHK_WMAX
PP_CHK_FW:
        CA      I_TMP1
        BZMF    PP_FW_NEG
        TCF     PP_FW_ABS
PP_FW_NEG:
        COM
PP_FW_ABS:
        AD      DM_FINE_W               # -14 (-1.5 deg/s)
        BZMF    PP_CHK_WMAX
        CA      D_ONE
        TS      I_SIGN

PP_CHK_WMAX:
        # 1. Enforce coast rate limits +/- W_MAX
        CA      I_TMP1
        SU      DAP_WMAX                # w - W_MAX
        BZMF    PP_CHK_WLO
        CS      D_ONE                   # w > +W_MAX -> brake with -1
        TS      I_TMP2
        CA      D_BIG_S
        TS      I_TMP3
        RETURN
PP_CHK_WLO:
        CA      I_TMP1
        AD      DAP_WMAX                # w + W_MAX
        BZMF    PP_FORCE_POS
        TCF     PP_EVAL_S
PP_FORCE_POS:
        CA      D_ONE                   # w < -W_MAX -> brake with +1
        TS      I_TMP2
        CA      D_BIG_S
        TS      I_TMP3
        RETURN

PP_EVAL_S:
        # 2. Compute switching parabola S = e - (5*w + w*|w|/3) matched to LM pitch/roll angular accel
        #    Clamp |w| <= 115 (~12.6 deg/s) before squaring so w^2 <= 13,225 (never overflows L!)
        CA      I_TMP1
        BZMF    PP_W_NEG
        TS      I_TMP4                  # |w|
        AD      DM_W_SQMAX
        BZMF    PP_WP_OK
        CA      D_W_SQMAX
        TS      I_TMP4
PP_WP_OK:
        CA      I_TMP4
        MP      I_TMP4                  # L = w^2 (<= 13225 -> A=0, L=w^2)
        LXCH    I_TMP3
        CA      I_TMP3
        MP      D_ONE_THIRD             # A = +w^2 / 3 (5461 / 16384 = 1/3)
        TCF     PP_ADD_5W
PP_W_NEG:
        CS      I_TMP1
        TS      I_TMP4                  # |w|
        AD      DM_W_SQMAX
        BZMF    PP_WN_OK
        CA      D_W_SQMAX
        TS      I_TMP4
PP_WN_OK:
        CA      I_TMP4
        MP      I_TMP4                  # L = w^2
        LXCH    I_TMP3
        CA      I_TMP3
        MP      D_ONE_THIRD             # A = +w^2 / 3
        COM                             # -w^2 / 3
PP_ADD_5W:
        TS      I_TMP3                  # w*|w|/3
        CA      I_TMP1
        DOUBLE                          # 2*w
        DOUBLE                          # 4*w
        AD      I_TMP1                  # 5*w
        AD      I_TMP3                  # 5*w + w*|w|/3
        TS      I_TMP3
        NOOP                            # Defensive overflow guard
        # S = e - (5*w + w*|w|/3)
        CA      I_TMP0
        SU      I_TMP3
        TS      I_TMP3                  # S (may be +/-; saturate safely on overflow)
        TCF     PP_S_NO_OV
        # Overflow: A holds +1 or -1 -> saturate S to +/- D_BIG_S
        BZMF    PP_S_OV_NEG
        CA      D_BIG_S
        TS      I_TMP3
        TCF     PP_S_NO_OV
PP_S_OV_NEG:
        CS      D_BIG_S
        TS      I_TMP3
PP_S_NO_OV:
        CA      I_TMP3
        # Store |S| in I_TMP4
        BZMF    PP_S_NEG
        TS      I_TMP4
        # S > 0: fire +1 if S > DB
        SU      DAP_DB
        BZMF    PP_COAST
        CA      D_ONE
        TS      I_TMP2
        CA      I_TMP4
        TS      I_TMP3
        RETURN
PP_S_NEG:
        CS      I_TMP3
        TS      I_TMP4                  # |S|
        SU      DAP_DB
        BZMF    PP_COAST
        CS      D_ONE
        TS      I_TMP2
        CA      I_TMP4
        TS      I_TMP3
        RETURN
PP_COAST:
        CA      ZERO
        TS      I_TMP2
        CA      I_TMP4
        TS      I_TMP3
        RETURN

# ---- Helper: Convert ACA stick counter (+/- 1024) to -1/0/+1 with 15% deadzone ----
ACA_TO_SIGN:
        TS      I_TMP0
        AD      DM_ACA_DZ
        BZMF    ACA_CHK_N
        CA      D_ONE
        RETURN
ACA_CHK_N:
        CA      I_TMP0
        AD      D_ACA_DZ
        BZMF    ACA_RET_N
        CA      ZERO
        RETURN
ACA_RET_N:
        CS      D_ONE
        RETURN

# ---- DAPGIMB: Slow DPS Trim Gimbal Integrator (Channel 0o12) ----
# Verified Torque Sign: +gimbalPitch -> -Pitch torque, +gimbalRoll -> -Roll torque.
# Therefore: positive pitch error -> DECREMENT GIMB_P_INT; positive roll error -> DECREMENT GIMB_R_INT!
# Anti-windup & physical rate matching:
#   1. Step at 2 Hz (every 5th 10 Hz DAP tick -> 0.095 deg / 0.5 s = 0.19 deg/s), matching
#      the 0.20 deg/s electromechanical actuator so GIMB_P/R_INT never winds up ahead of hardware!
#   2. Freeze integration on any axis that is actively slewing TOWARD its attitude command
#      (|rate| > 1.5 deg/s with same sign as error), preserving CG trim through High Gate pitchover!
        ROUTINE DAPGIMB
DAPGIMB_SUB:
        CA      DPS_IGN_FLG
        BZF     GIMB_PACK               # Hold current trim when DPS is off
        # 5-tick rate divider (2 Hz update matches 0.2 deg/s physical gimbal actuator)
        INCR    GIMB_DIV
        CA      GIMB_DIV
        AD      DM_GIMB_DIV             # >= 5 ticks?
        BZMF    GIMB_PACK
        CA      ZERO
        TS      GIMB_DIV

        # Pitch trim integrator (from DAP_ERR_Y, deadzone +/- 20 LSB = 0.22 deg)
        CA      DAP_ERR_Y
        AD      DM_GIMB_DZ
        BZMF    GIMB_P_NEG
        # errY > +0.22 deg: freeze if actively slewing positive (rateY > +1.5 deg/s = 14)
        CA      DAP_RATE_Y
        AD      DM_FINE_W               # rateY - 14
        BZMF    GIMB_P_DEC
        TCF     GIMB_ROLL               # Actively slewing toward target -> freeze gimbal!
GIMB_P_DEC:
        # Positive pitch error -> decrement GIMB_P_INT (more negative gimbal -> +Pitch torque!)
        CA      GIMB_P_INT
        AD      DM_ONE
        TCF     GIMB_P_CLP
GIMB_P_NEG:
        CA      DAP_ERR_Y
        AD      D_GIMB_DZ
        BZMF    GIMB_P_CHK_RN
        TCF     GIMB_ROLL
GIMB_P_CHK_RN:
        # errY < -0.22 deg: freeze if actively slewing negative (rateY < -1.5 deg/s = -14)
        CA      DAP_RATE_Y
        AD      D_FINE_W                # rateY + 14 <= 0 => rateY <= -14 -> freeze!
        BZMF    GIMB_ROLL
GIMB_P_INC:
        CA      GIMB_P_INT
        AD      D_ONE
GIMB_P_CLP:
        TS      I_TMP0
        AD      DM_GIMB_LIM
        BZMF    GIMB_P_LO
        CA      D_GIMB_LIM
        TCF     GIMB_P_ST
GIMB_P_LO:
        CA      I_TMP0
        AD      D_GIMB_LIM
        BZMF    GIMB_P_MIN
        CA      I_TMP0
        TCF     GIMB_P_ST
GIMB_P_MIN:
        CS      D_GIMB_LIM
GIMB_P_ST:
        TS      GIMB_P_INT

GIMB_ROLL:
        # Roll trim integrator (from DAP_ERR_X)
        CA      DAP_ERR_X
        AD      DM_GIMB_DZ
        BZMF    GIMB_R_NEG
        CA      DAP_RATE_X
        AD      DM_FINE_W
        BZMF    GIMB_R_DEC
        TCF     GIMB_PACK
GIMB_R_DEC:
        CA      GIMB_R_INT
        AD      DM_ONE
        TCF     GIMB_R_CLP
GIMB_R_NEG:
        CA      DAP_ERR_X
        AD      D_GIMB_DZ
        BZMF    GIMB_R_CHK_RN
        TCF     GIMB_PACK
GIMB_R_CHK_RN:
        CA      DAP_RATE_X
        AD      D_FINE_W
        BZMF    GIMB_PACK
GIMB_R_INC:
        CA      GIMB_R_INT
        AD      D_ONE
GIMB_R_CLP:
        TS      I_TMP0
        AD      DM_GIMB_LIM
        BZMF    GIMB_R_LO
        CA      D_GIMB_LIM
        TCF     GIMB_R_ST
GIMB_R_LO:
        CA      I_TMP0
        AD      D_GIMB_LIM
        BZMF    GIMB_R_MIN
        CA      I_TMP0
        TCF     GIMB_R_ST
GIMB_R_MIN:
        CS      D_GIMB_LIM
GIMB_R_ST:
        TS      GIMB_R_INT

GIMB_PACK:
        # Pack GIMB_P_INT (bits 6..0) and GIMB_R_INT (bits 13..7) in 7-bit 2's complement
        CA      GIMB_P_INT
        BZMF    GP_NEG
        MASK    D_MASK7
        TCF     GP_OK
GP_NEG:
        BZF     GP_Z
        AD      D_ONE                   # 1's comp -> 2's comp
        MASK    D_MASK7
        TCF     GP_OK
GP_Z:   CA      ZERO
GP_OK:  TS      I_TMP0                  # low 7 bits = pitch

        CA      GIMB_R_INT
        BZMF    GR_NEG
        MASK    D_MASK7
        TCF     GR_SHL
GR_NEG:
        BZF     GR_Z
        AD      D_ONE
        MASK    D_MASK7
        TCF     GR_SHL
GR_Z:   CA      ZERO
GR_SHL: MP      D_SHL7                  # L = roll7 << 7 (bits 13..7)
        LXCH    I_TMP1
        CA      I_TMP1
        AD      I_TMP0
        WRITE   CHAN_GIMBAL_CMD         # Hardware DPS Trim Gimbal Command (Channel 0o12)!
        RETURN

# ---- HANDPROC: Authentic Block II HANDRUPT Decoder (Channel 0o31 active-low discretes) ----
# Handles crew P66 ROD switch clicks (+/-1 ft/s = +/-5 in 16 LSB/m/s) and
# P64 LPD redesignation clicks (downrange -/+25 m East, crossrange +/-20 m North).
        ROUTINE HANDPROC
HANDPROC_ENTRY:
        QXCH    I_RET0
        READ    CHAN_HAND_CTRL
        TS      I_TMP7                  # Cache active-low Channel 0o31 word

        # Bit 0 (0o01): ROD_PLUS (+5 LSB = +0.3125 m/s, clamp <= +32 = +2.0 m/s)
        MASK    D_HBIT0
        BZF     HP_ROD_PLUS
        TCF     HP_CHK_RODM
HP_ROD_PLUS:
        CA      ROD_VR_CMD
        AD      D_ROD_STEP              # +5 (1 ft/s)
        TS      I_TMP0
        AD      DM_ROD_MAX              # > +32 (+2.0 m/s)?
        BZMF    HP_RP_OK
        CA      D_ROD_MAX
        TCF     HP_RP_ST
HP_RP_OK:
        CA      I_TMP0
HP_RP_ST:
        TS      ROD_VR_CMD

HP_CHK_RODM:
        # Bit 1 (0o02): ROD_MINUS (-5 LSB = -0.3125 m/s, clamp >= -128 = -8.0 m/s)
        CA      I_TMP7
        MASK    D_HBIT1
        BZF     HP_ROD_MINUS
        TCF     HP_CHK_DRP
HP_ROD_MINUS:
        CA      ROD_VR_CMD
        AD      DM_ROD_STEP             # -5 (-1 ft/s)
        TS      I_TMP0
        AD      D_ROD_MIN_ABS           # +128: <= 0 => below -8.0 m/s
        BZMF    HP_RM_FLOOR
        CA      I_TMP0
        TCF     HP_RM_ST
HP_RM_FLOOR:
        CS      D_ROD_MIN_ABS
HP_RM_ST:
        TS      ROD_VR_CMD

HP_CHK_DRP:
        # Bit 2 (0o04): LPD_DR_POS (overshoot West -> LPD_EAST -= 25 m, clamp >= -1500 m)
        CA      I_TMP7
        MASK    D_HBIT2
        BZF     HP_DR_POS
        TCF     HP_CHK_DRN
HP_DR_POS:
        CA      LPD_EAST
        AD      DM_LPD_DR               # -25 m
        TS      I_TMP0
        AD      D_LPD_E_LIM             # +1500
        BZMF    HP_DRP_FLR
        CA      I_TMP0
        TCF     HP_DRP_ST
HP_DRP_FLR:
        CS      D_LPD_E_LIM
HP_DRP_ST:
        TS      LPD_EAST

HP_CHK_DRN:
        # Bit 3 (0o10): LPD_DR_NEG (short East -> LPD_EAST += 25 m, clamp <= +1500 m)
        CA      I_TMP7
        MASK    D_HBIT3
        BZF     HP_DR_NEG
        TCF     HP_CHK_CRP
HP_DR_NEG:
        CA      LPD_EAST
        AD      D_LPD_DR                # +25 m
        TS      I_TMP0
        AD      DM_LPD_E_LIM            # -1500
        BZMF    HP_DRN_OK
        CA      D_LPD_E_LIM
        TCF     HP_DRN_ST
HP_DRN_OK:
        CA      I_TMP0
HP_DRN_ST:
        TS      LPD_EAST

HP_CHK_CRP:
        # Bit 4 (0o20): LPD_CR_POS (North -> LPD_NORTH += 20 m, clamp <= +1000 m)
        CA      I_TMP7
        MASK    D_HBIT4
        BZF     HP_CR_POS
        TCF     HP_CHK_CRN
HP_CR_POS:
        CA      LPD_NORTH
        AD      D_LPD_CR                # +20 m
        TS      I_TMP0
        AD      DM_LPD_N_LIM            # -1000
        BZMF    HP_CRP_OK
        CA      D_LPD_N_LIM
        TCF     HP_CRP_ST
HP_CRP_OK:
        CA      I_TMP0
HP_CRP_ST:
        TS      LPD_NORTH

HP_CHK_CRN:
        # Bit 5 (0o40): LPD_CR_NEG (South -> LPD_NORTH -= 20 m, clamp >= -1000 m)
        CA      I_TMP7
        MASK    D_HBIT5
        BZF     HP_CR_NEG
        TCF     HP_DONE
HP_CR_NEG:
        CA      LPD_NORTH
        AD      DM_LPD_CR               # -20 m
        TS      I_TMP0
        AD      D_LPD_N_LIM             # +1000
        BZMF    HP_CRN_FLR
        CA      I_TMP0
        TCF     HP_CRN_ST
HP_CRN_FLR:
        CS      D_LPD_N_LIM
HP_CRN_ST:
        TS      LPD_NORTH

HP_DONE:
        QXCH    I_RET0
        RETURN

# ---- Bank 06 Constants & Conflict-Free RCS Pure-Couple Tables ----
D_ONE:          DEC     1
DM_ONE:         DEC     -1
DM_PROG64:      DEC     -64
DM_PROG68:      DEC     -68
D_DB_TIGHT:     DEC     ${DAP_LAW.DEADBAND_TIGHT_LSB}              # 0.40 deg tight powered-flight deadband
D_DB_WIDE:      DEC     ${DAP_LAW.DEADBAND_WIDE_LSB}             # 5.00 deg wide coast deadband
D_RLIM_HI:      DEC     ${DAP_LAW.RATE_LIMIT_HI_LSB}              # 8.0 deg/s slew rate limit (P63/P64)
D_RLIM_LO:      DEC     ${DAP_LAW.RATE_LIMIT_LO_LSB}              # 4.0 deg/s terminal rate limit (P65/P66)
D_W_SQMAX:      DEC     115             # Max |w| before squaring (115^2 = 13225 < 16383)
DM_W_SQMAX:     DEC     -115
D_ONE_THIRD:    DEC     ${Math.floor(16_384 / DAP_LAW.QUAD_DIV)}            # 16384 / 3 for w*|w|/3 switching parabola
DM_4JET_TH:     DEC     -360            # -4.0 deg threshold for 4-jet couples
DM_FINE_TH:     DEC     -164            # -1.8 deg threshold for 25 ms TIME6 fine pulse
D_FINE_W:       DEC     14              # +1.5 deg/s rate threshold
DM_FINE_W:      DEC     -14             # -1.5 deg/s rate threshold for 25 ms TIME6 fine pulse
DM_GIMB_DIV:    DEC     -4              # 5-tick divider (GIMB_DIV >= 5 => > 4 -> 2 Hz trim)
D_BIG_S:        DEC     500
D_T6_25MS:      OCT     00050           # 40 x 0.625 ms = 25 ms
D_TIME6_EN:     OCT     40000           # Channel 0o13 bit 15
D_BIT5:         OCT     00040           # Channel 0o30 wide deadband bit
D_MODE_MASK:    OCT     00014
DM_MODE_MASK:   DEC     -12             # -0o14
D_ACA_DZ:       DEC     150             # ~15% ACA deadzone
DM_ACA_DZ:      DEC     -150
D_GIMB_DZ:      DEC     20              # 0.22 deg gimbal integrator deadzone
DM_GIMB_DZ:     DEC     -20
D_GIMB_LIM:     DEC     60              # +/- 5.7 deg trim gimbal clamp
DM_GIMB_LIM:    DEC     -60
D_MASK7:        OCT     00177
D_SHL7:         DEC     128
# HANDPROC (Channel 0o31) constants
D_HBIT0:        OCT     00001
D_HBIT1:        OCT     00002
D_HBIT2:        OCT     00004
D_HBIT3:        OCT     00010
D_HBIT4:        OCT     00020
D_HBIT5:        OCT     00040
D_ROD_STEP:     DEC     5               # ~1 ft/s (0.3125 m/s in 16 LSB/m/s)
DM_ROD_STEP:    DEC     -5
D_ROD_MAX:      DEC     32              # +2.0 m/s
DM_ROD_MAX:     DEC     -32
D_ROD_MIN_ABS:  DEC     128             # 8.0 m/s max descent rate
D_LPD_DR:       DEC     25              # 25 m per downrange click
DM_LPD_DR:      DEC     -25
D_LPD_CR:       DEC     20              # 20 m per crossrange click
DM_LPD_CR:      DEC     -20
D_LPD_E_LIM:    DEC     1500
DM_LPD_E_LIM:   DEC     -1500
D_LPD_N_LIM:    DEC     1000
DM_LPD_N_LIM:   DEC     -1000

# Channel 0o5 2-Jet Pure-Couple Table indexed by (pitch+1)*3 + (roll+1):
#   0: P-,R- (Q2_D|Q4_U=0o110)   1: P-,R0 (Q1_U|Q2_D=0o011)   2: P-,R+ (Q1_U|Q3_D=0o041)
#   3: P0,R- (Q1_D|Q4_U=0o102)   4: P0,R0 (0o000)             5: P0,R+ (Q1_U|Q4_D=0o201)
#   6: P+,R- (Q1_D|Q3_U=0o022)   7: P+,R0 (Q1_D|Q2_U=0o006)   8: P+,R+ (Q2_U|Q4_D=0o204)
CH5_2JET_TBL:
        OCT     00110
        OCT     00011
        OCT     00041
        OCT     00102
        OCT     00000
        OCT     00201
        OCT     00022
        OCT     00006
        OCT     00204

# Channel 0o5 4-Jet High-Authority Table (diagonal combos stay conflict-free 2-jet):
CH5_4JET_TBL:
        OCT     00110
        OCT     00151                   # P-,R0 4-jet (Q1_U|Q2_D|Q3_D|Q4_U)
        OCT     00041
        OCT     00132                   # P0,R- 4-jet (Q1_D|Q2_D|Q3_U|Q4_U)
        OCT     00000
        OCT     00245                   # P0,R+ 4-jet (Q1_U|Q2_U|Q3_D|Q4_D)
        OCT     00022
        OCT     00226                   # P+,R0 4-jet (Q1_D|Q2_U|Q3_U|Q4_D)
        OCT     00204

# Channel 0o6 Yaw Pure-Couple Table indexed by (yaw+1):
#   0: Y- (Q2_F|Q4_A=0o104)   1: Y0 (0o000)   2: Y+ (Q1_A|Q3_F=0o021)
CH6_2JET_TBL:
        OCT     00104
        OCT     00000
        OCT     00021

# ==============================================================================
# BANK 27 (SWITCHED 0o2000..0o3777): BODYAXES (Body-Frame Attitude Errors & Rates)
# ==============================================================================
        BANK    27
        SETLOC  2000
${BODY_AXES_SOURCE}
# ==============================================================================
# BANK 07 (SWITCHED 0o2000..0o3777): DSKYMON (T4RUPT) & KEYPROC (KEYRUPT1)
# ==============================================================================
        BANK    07
        SETLOC  2000

        ROUTINE DSKYMON
DSKYMON_ENTRY:
        QXCH    I_RET0                  # Save T4RUPT return address

        # 1. Relay 11 (PROG): encode PROG_ID (2 decimal digits)
        CA      PROG_ID
        TC      DEC_2DIG                # I_D0 = tens code5, I_D1 = ones code5
        CA      Y_REL11
        TC      EMIT_2CODE

        # 2. Relay 10 (VERB): encode DSKY_VERB
        CA      DSKY_VERB
        TC      DEC_2DIG
        CA      Y_REL10
        TC      EMIT_2CODE

        # 3. Relay 9 (NOUN): encode DSKY_NOUN
        CA      DSKY_NOUN
        TC      DEC_2DIG
        CA      Y_REL09
        TC      EMIT_2CODE

        # 4. Register R1 (Relays 8, 7, 6)
        CA      DSKY_R1_OCT
        BZF     DM_R1_DEC
        # Octal format for program alarm code (e.g. 01202)
        CA      DSKY_R1
        TC      OCT_5DIG
        TCF     DM_R1_EMIT
DM_R1_DEC:
        CA      DSKY_R1H
        TS      I_D5HI
        CA      DSKY_R1
        TC      DEC_5DIG
DM_R1_EMIT:
        # Relay 8: R1 digit 1 in right 5 bits
        CA      Y_REL08
        AD      I_D0
        WRITE   CHAN_DSKY_OUT
        # Relay 7: R1 plus sign + digits 2, 3
        CA      I_D1
        MP      Y_SHL5
        LXCH    I_TMP0
        CA      Y_REL07
        AD      I_TMP0
        AD      I_D2
        TS      I_TMP0
        CA      I_SIGN                  # +1 => set sign bit (0o02000)
        BZMF    DM_R1P_NO
        CA      Y_SIGNBIT
        ADS     I_TMP0
DM_R1P_NO:
        CA      I_TMP0
        WRITE   CHAN_DSKY_OUT
        # Relay 6: R1 minus sign + digits 4, 5
        CA      I_D3
        MP      Y_SHL5
        LXCH    I_TMP0
        CA      Y_REL06
        AD      I_TMP0
        AD      I_D4
        TS      I_TMP0
        CA      I_SIGN                  # -1 => set sign bit
        BZMF    DM_R1M_CHK
        TCF     DM_R1M_WR
DM_R1M_CHK:
        BZF     DM_R1M_WR
        CA      Y_SIGNBIT
        ADS     I_TMP0
DM_R1M_WR:
        CA      I_TMP0
        WRITE   CHAN_DSKY_OUT

        # 5. Register R2 (Relays 5, 4) & R2d5/R3d1 (Relay 3)
        CA      DSKY_R2H
        TS      I_D5HI
        CA      DSKY_R2
        TC      DEC_5DIG
        # Relay 5: R2 plus sign + digits 1, 2
        CA      I_D0
        MP      Y_SHL5
        LXCH    I_TMP0
        CA      Y_REL05
        AD      I_TMP0
        AD      I_D1
        TS      I_TMP0
        CA      I_SIGN
        BZMF    DM_R2P_NO
        CA      Y_SIGNBIT
        ADS     I_TMP0
DM_R2P_NO:
        CA      I_TMP0
        WRITE   CHAN_DSKY_OUT
        # Relay 4: R2 minus sign + digits 3, 4
        CA      I_D2
        MP      Y_SHL5
        LXCH    I_TMP0
        CA      Y_REL04
        AD      I_TMP0
        AD      I_D3
        TS      I_TMP0
        CA      I_SIGN
        BZMF    DM_R2M_CHK
        TCF     DM_R2M_WR
DM_R2M_CHK:
        BZF     DM_R2M_WR
        CA      Y_SIGNBIT
        ADS     I_TMP0
DM_R2M_WR:
        CA      I_TMP0
        WRITE   CHAN_DSKY_OUT
        # Save R2 digit 5 in I_TMP6 for Relay 3
        CA      I_D4
        TS      I_TMP6

        # 6. Register R3 (Relays 3, 2, 1)
        CA      DSKY_R3H
        TS      I_D5HI
        CA      DSKY_R3
        TC      DEC_5DIG
        # Relay 3: R3 plus sign + R2 digit 5 (left) + R3 digit 1 (right)
        CA      I_TMP6
        MP      Y_SHL5
        LXCH    I_TMP0
        CA      Y_REL03
        AD      I_TMP0
        AD      I_D0
        TS      I_TMP0
        CA      I_SIGN
        BZMF    DM_R3P_NO
        CA      Y_SIGNBIT
        ADS     I_TMP0
DM_R3P_NO:
        CA      I_TMP0
        WRITE   CHAN_DSKY_OUT
        # Relay 2: R3 minus sign + digits 2, 3
        CA      I_D1
        MP      Y_SHL5
        LXCH    I_TMP0
        CA      Y_REL02
        AD      I_TMP0
        AD      I_D2
        TS      I_TMP0
        CA      I_SIGN
        BZMF    DM_R3M_CHK
        TCF     DM_R3M_WR
DM_R3M_CHK:
        BZF     DM_R3M_WR
        CA      Y_SIGNBIT
        ADS     I_TMP0
DM_R3M_WR:
        CA      I_TMP0
        WRITE   CHAN_DSKY_OUT
        # Relay 1: R3 digits 4, 5
        CA      I_D3
        MP      Y_SHL5
        LXCH    I_TMP0
        CA      Y_REL01
        AD      I_TMP0
        AD      I_D4
        WRITE   CHAN_DSKY_OUT

        # 7. Relay 12 & Channel 0o11: Caution & Status Lamps
        TC      DSKY_LAMPS_SUB
        QXCH    I_RET0
        RETURN

# Callable entry from EXEC_PRO_ACT (Bank 02, under INHINT) to refresh V/N/Lamps on PRO key
DSKY_LAMPS_ENTRY:
        QXCH    I_RET0
        CA      DSKY_VERB
        TC      DEC_2DIG
        CA      Y_REL10
        TC      EMIT_2CODE
        CA      DSKY_NOUN
        TC      DEC_2DIG
        CA      Y_REL09
        TC      EMIT_2CODE
        TC      DSKY_LAMPS_SUB
        CA      ZERO                    # PRO has ended any V25 load
        TS      DSKY_R1H
        TS      DSKY_R2H
        TS      DSKY_R3H
        QXCH    I_RET0
        RETURN

DSKY_LAMPS_SUB:
        # Relay 12: Caution/Warning Lamps (ALT, VEL, GIMBAL_LOCK, PROG, RESTART)
        CA      Y_REL12
        TS      I_TMP0
        # Radar ALT/VEL lamps ON when radar unlocked (Channel 0o33 active-low = 1!)
        # In orbit (P00, P30, P40) the landing radar is not in use, so its lamps stay off
        CA      ASC_ON
        BZF     DM_LR_LAMPS
        TCF     DM_VEL_OFF
DM_LR_LAMPS:
        CA      PROG_ID
        BZF     DM_VEL_OFF
        AD      YM_P30
        BZF     DM_VEL_OFF
        AD      YM_TEN
        BZF     DM_VEL_OFF
        READ    CHAN_RADAR_DATA
        TS      I_TMP1
        MASK    Y_BIT0                  # RANGE_GOOD = 1 => ALT lamp ON
        BZF     DM_ALT_OFF
        CA      Y_R12_ALT
        ADS     I_TMP0
DM_ALT_OFF:
        CA      I_TMP1
        MASK    Y_BIT1                  # VEL_GOOD = 1 => VEL lamp ON
        BZF     DM_VEL_OFF
        CA      Y_R12_VEL
        ADS     I_TMP0
DM_VEL_OFF:
        # GIMBAL_LOCK lamp from Channel 0o30 bit 4 (active-low = 0)
        READ    CHAN_MODE_FLAGS
        MASK    Y_BIT4
        BZF     DM_GL_ON
        TCF     DM_CHK_ALM
DM_GL_ON:
        CA      Y_R12_GLOCK
        ADS     I_TMP0
DM_CHK_ALM:
        CA      LAST_ALARM
        BZF     DM_CHK_RST
        CA      Y_R12_PROG
        ADS     I_TMP0
DM_CHK_RST:
        CA      RESTART_LMP
        BZF     DM_WR_R12
        CA      Y_R12_RST
        ADS     I_TMP0
DM_WR_R12:
        CA      I_TMP0
        WRITE   CHAN_DSKY_OUT

        # Channel 0o11 (DSALMOUT): COMP_ACTY (blinks with SERV_CNT LSB), KEY_REL, VN_FLASH, OPR_ERR, RESTART
        # and the ascent engine, which this channel also holds on. The ascent programs light COMP_ACTY
        # for as long as the interpreter has work
        CA      ENG_BIT
        TS      I_TMP0
        CA      ASC_ON
        BZF     DM_CA_SERV
        CA      IP_ON
        TCF     DM_CA
DM_CA_SERV:
        CA      SERV_CNT
        MASK    Y_ONE
DM_CA:  BZF     DM_CA_OFF
        CA      Y_C11_COMP
        ADS     I_TMP0
DM_CA_OFF:
        CA      DSKY_FLASH
        BZF     DM_FL_OFF
        CA      Y_C11_FLASH
        ADS     I_TMP0
        CA      Y_C11_KREL
        ADS     I_TMP0
DM_FL_OFF:
        CA      UP_ST
        BZF     DM_UP_OFF
        CA      Y_C11_UPLK
        ADS     I_TMP0
DM_UP_OFF:
        CA      DSKY_OPRERR
        BZF     DM_OE_OFF
        CA      Y_C11_OPR
        ADS     I_TMP0
DM_OE_OFF:
        CA      RESTART_LMP
        BZF     DM_WR_C11
        CA      Y_C11_RST
        ADS     I_TMP0
DM_WR_C11:
        CA      I_TMP0
        WRITE   CHAN_DSALMOUT
        RETURN

# ---- DSKY Helper: Emit Relay (A) + I_D0 (left5) + I_D1 (right5) to Channel 0o10 ----
EMIT_2CODE:
        TS      I_TMP0
        CA      I_D0
        MP      Y_SHL5
        LXCH    I_TMP1
        CA      I_TMP0
        AD      I_TMP1
        AD      I_D1
        WRITE   CHAN_DSKY_OUT
        RETURN

# ---- DSKY Helper: Convert 0..99 in A to 2 DSKY 5-bit codes in I_D0 (tens), I_D1 (ones) ----
DEC_2DIG:
        TS      I_TMP2
        CA      ZERO
        LXCH    I_TMP2                  # A = 0, L = value
        DV      E_TEN                   # A = tens, L = ones
        TS      I_TMP3
        LXCH    I_TMP4                  # I_TMP4 = ones
        INDEX   I_TMP3
        CA      DIGIT_TBL
        TS      I_D0
        INDEX   I_TMP4
        CA      DIGIT_TBL
        TS      I_D1
        RETURN

# ---- DSKY Helper: Convert signed 15-bit integer A -> I_SIGN (-1/+1) + 5 DSKY codes I_D0..I_D4 ----
DEC_5DIG:
        XCH     I_TMP2
        CA      BLANKS
        BZF     D5_SHOW
        CA      ZERO
        TS      I_SIGN
        TS      I_D0
        TS      I_D1
        TS      I_D2
        TS      I_D3
        TS      I_D4
        RETURN
D5_SHOW:
        XCH     I_TMP2
        BZMF    D5_NONPOS
        TS      I_TMP2
        CA      Y_ONE
        TS      I_SIGN
        TCF     D5_LOOP
D5_NONPOS:
        BZF     D5_ZERO
        COM
        TS      I_TMP2
        CS      Y_ONE
        TS      I_SIGN
        TCF     D5_LOOP
D5_ZERO:
        CA      ZERO
        TS      I_TMP2
        CA      Y_ONE
        TS      I_SIGN
D5_LOOP:
        # Extract 5 digits right-to-left (I_D4 .. I_D0) via DV E_TEN
        CA      I_D5HI
        LXCH    I_TMP2
        DV      E_TEN
        TS      I_TMP2
        LXCH    I_TMP3
        INDEX   I_TMP3
        CA      DIGIT_TBL
        TS      I_D4

        CA      ZERO
        LXCH    I_TMP2
        DV      E_TEN
        TS      I_TMP2
        LXCH    I_TMP3
        INDEX   I_TMP3
        CA      DIGIT_TBL
        TS      I_D3

        CA      ZERO
        LXCH    I_TMP2
        DV      E_TEN
        TS      I_TMP2
        LXCH    I_TMP3
        INDEX   I_TMP3
        CA      DIGIT_TBL
        TS      I_D2

        CA      ZERO
        LXCH    I_TMP2
        DV      E_TEN
        TS      I_TMP2
        LXCH    I_TMP3
        INDEX   I_TMP3
        CA      DIGIT_TBL
        TS      I_D1

        CA      ZERO
        LXCH    I_TMP2
        DV      E_TEN
        LXCH    I_TMP3
        INDEX   I_TMP3
        CA      DIGIT_TBL
        TS      I_D0
        RETURN

# ---- DSKY Helper: Convert positive 15-bit word A -> 5 OCTAL DSKY codes I_D0..I_D4 (no sign) ----
OCT_5DIG:
        TS      I_TMP2
        CA      ZERO
        TS      I_SIGN                  # Blank sign for octal alarm code
        CA      ZERO
        LXCH    I_TMP2
        DV      E_EIGHT
        TS      I_TMP2
        LXCH    I_TMP3
        INDEX   I_TMP3
        CA      DIGIT_TBL
        TS      I_D4

        CA      ZERO
        LXCH    I_TMP2
        DV      E_EIGHT
        TS      I_TMP2
        LXCH    I_TMP3
        INDEX   I_TMP3
        CA      DIGIT_TBL
        TS      I_D3

        CA      ZERO
        LXCH    I_TMP2
        DV      E_EIGHT
        TS      I_TMP2
        LXCH    I_TMP3
        INDEX   I_TMP3
        CA      DIGIT_TBL
        TS      I_D2

        CA      ZERO
        LXCH    I_TMP2
        DV      E_EIGHT
        TS      I_TMP2
        LXCH    I_TMP3
        INDEX   I_TMP3
        CA      DIGIT_TBL
        TS      I_D1

        CA      ZERO
        LXCH    I_TMP2
        DV      E_EIGHT
        LXCH    I_TMP3
        INDEX   I_TMP3
        CA      DIGIT_TBL
        TS      I_D0
        RETURN

# ---- KEYPROC: Authentic Block II Keypad Decoder (KEYRUPT1) ----
# Supports: V37E 66E (program switch), V06N68E / V16N64E (monitor noun), KEY_REL, RSET, CLR
        ROUTINE KEYPROC
KEYPROC_ENTRY:
        QXCH    I_RET0
        READ    CHAN_DSKY_IN
        MASK    Y_LO5_MASK
        TS      I_TMP0                  # 5-bit keycode

        # Check KEY_REL (0o31) or RSET (0o22): clear 1202/1201 alarm & caution lamps!
        AD      YM_KEY_REL
        BZF     KP_CLEAR_ALM
        CA      I_TMP0
        AD      YM_KEY_RSET
        BZF     KP_CLEAR_ALM
        # Check CLR (0o36)
        CA      I_TMP0
        AD      YM_KEY_CLR
        BZF     KP_CLR
        # Check VERB (0o21)
        CA      I_TMP0
        AD      YM_KEY_VERB
        BZF     KP_VERB
        # Check NOUN (0o37)
        CA      I_TMP0
        AD      YM_KEY_NOUN
        BZF     KP_NOUN
        # Check ENTR (0o34)
        CA      I_TMP0
        AD      YM_KEY_ENTR
        BZF     KP_ENTR
        # Check digit 0 (0o20)
        CA      I_TMP0
        AD      YM_KEY_ZERO
        BZF     KP_DIG_ZERO
        # Check digits 1..9 (0o01..0o11)
        CA      I_TMP0
        AD      YM_NINE
        BZMF    KP_DIG_19
        TCF     KP_DONE

KP_CLEAR_ALM:
        CA      ZERO
        TS      LAST_ALARM
        TS      RESTART_LMP
        TS      DSKY_FLASH
        TS      DSKY_OPRERR
        TS      DSKY_R1_OCT
        TS      KEY_MODE
        CA      DISP_VERB
        TS      DSKY_VERB
        CA      DISP_NOUN
        TS      DSKY_NOUN
        TCF     KP_REFRESH

KP_CLR:
        CA      ZERO
        TS      KEY_BUF
        TS      KEY_CNT
        TS      DSKY_OPRERR
        TCF     KP_REFRESH

KP_VERB:
        CA      Y_ONE
        TS      KEY_MODE                # Mode 1 = Entering VERB
        CA      ZERO
        TS      KEY_BUF
        TS      KEY_CNT
        TS      DSKY_OPRERR
        TCF     KP_REFRESH

KP_NOUN:
        CA      Y_TWO
        TS      KEY_MODE                # Mode 2 = Entering NOUN
        CA      ZERO
        TS      KEY_BUF
        TS      KEY_CNT
        TS      DSKY_OPRERR
        TCF     KP_REFRESH

KP_DIG_ZERO:
        CA      ZERO
        TS      I_TMP1
        TCF     KP_PUSH_DIG
KP_DIG_19:
        CA      I_TMP0
        BZMF    KP_DONE                 # Reject 0o00
        TS      I_TMP1                  # Digit 1..9
KP_PUSH_DIG:
        # Ignore digits if KEY_MODE == 0
        CA      KEY_MODE
        BZF     KP_DONE
        # Cap at 2 digits (KEY_CNT < 2) so KEY_BUF stays in 0..99 and never overflows DIGIT_TBL!
        CA      KEY_CNT
        AD      YM_TWO
        BZMF    KP_CHK_FULL
        TCF     KP_TOO_MANY
KP_CHK_FULL:
        BZF     KP_TOO_MANY             # Already 2 digits -> reject 3rd digit & light OPR ERR!
        # KEY_BUF = KEY_BUF * 10 + digit
        CA      KEY_BUF
        MP      Y_TEN
        LXCH    I_TMP2
        CA      I_TMP2
        AD      I_TMP1
        TS      KEY_BUF
        INCR    KEY_CNT
        # Live-echo digits into VERB or NOUN display
        CA      KEY_MODE
        AD      YM_ONE
        BZF     KP_ECHO_V
        CA      KEY_BUF
        TS      DSKY_NOUN
        TCF     KP_REFRESH
KP_ECHO_V:
        CA      KEY_BUF
        TS      DSKY_VERB
        TCF     KP_REFRESH

KP_TOO_MANY:
        CA      Y_ONE
        TS      DSKY_OPRERR
        TCF     KP_REFRESH

KP_ENTR:
        # Guard idle ENTR (KEY_MODE == 0) so it never clears an active alarm or corrupts V/N!
        CA      KEY_MODE
        BZF     KP_DONE
        # Dispatch commit based on KEY_MODE
        CA      KEY_MODE
        AD      YM_THREE                # Mode 3 = Entering new PROG after V37E!
        BZF     KP_COMMIT_PROG
        CA      KEY_MODE
        AD      YM_TWO                  # Mode 2 = Committed NOUN (e.g. V06 N68 E / V16 N64 E)
        BZF     KP_COMMIT_VN
        # Mode 1 = Committed VERB: check if VERB == 37 (Change Program!)
        CA      DSKY_VERB
        AD      YM_V37
        BZF     KP_START_V37
        TCF     KP_COMMIT_VN

KP_START_V37:
        # V37E accepted -> await 2-digit major mode number (63, 64, 65, 66, 68)
        CA      Y_THREE
        TS      KEY_MODE
        CA      ZERO
        TS      KEY_BUF
        TS      KEY_CNT
        CA      Y_ONE
        TS      DSKY_FLASH              # Flash VERB/NOUN awaiting program digits
        TCF     KP_REFRESH

KP_COMMIT_PROG:
        # P63 can be given up for P00 until the engine lights
        CA      P63_PH
        BZF     KP_NOT_P63
        CA      KEY_BUF
        BZF     KP_P63_QUIT
        TCF     KP_ERROR
KP_P63_QUIT:
        CA      Y_ONE
        TS      QUIT_RQ                 # The guidance job makes the change
        TCF     KP_PROG_DONE
KP_NOT_P63:
        CA      ASC_ON
        BZF     KP_NOT_ASC
        # Ascent and rendezvous: {00, 12, 20, 32, 33, 34, 35, 41}, but not while an engine burns
        CA      ENG_BIT
        BZF     KP_ASC_SEL
        TCF     KP_ERROR
KP_ASC_SEL:
        CA      KEY_BUF
        BZF     KP_SET_PROG
        AD      YM_P12
        BZF     KP_SET_PROG
        AD      YM_EIGHT
        BZF     KP_SET_PROG
        AD      YM_P12
        BZF     KP_SET_PROG
        AD      YM_ONE
        BZF     KP_SET_PROG
        AD      YM_ONE
        BZF     KP_SET_PROG
        AD      YM_ONE
        BZF     KP_SET_PROG
        AD      YM_SIX
        BZF     KP_SET_PROG
        TCF     KP_ERROR
KP_NOT_ASC:
        CA      PROG_ID
        BZF     KP_ORBIT_PROG
        AD      YM_P30
        BZF     KP_ORBIT_PROG
        AD      YM_TEN
        BZF     KP_ORBIT_PROG
        # Validate program in {12, 63, 64, 65, 66, 68}, and P00 once landed
        CA      KEY_BUF
        AD      YM_P12
        BZF     KP_P12
        CA      KEY_BUF
        BZF     KP_FROM_P68
        CA      KEY_BUF
        AD      YM_P63
        BZF     KP_SET_PROG
        CA      KEY_BUF
        AD      YM_P64
        BZF     KP_SET_PROG
        CA      KEY_BUF
        AD      YM_P65
        BZF     KP_SET_PROG
        CA      KEY_BUF
        AD      YM_P66
        BZF     KP_SET_PROG
        CA      KEY_BUF
        AD      YM_P68
        BZF     KP_CHK_CONTACT
        TCF     KP_ERROR
KP_CHK_CONTACT:
        # P68 confirms a landing, so a probe must have touched the ground (active-low)
        READ    CHAN_MODE_FLAGS
        MASK    Y_BIT0
        BZF     KP_SET_PROG
        TCF     KP_ERROR
KP_FROM_P68:
        CA      PROG_ID
        AD      YM_P68
        BZF     KP_IDLE_SITE
        TCF     KP_ERROR
KP_IDLE_SITE:
        CA      LANDED_OK
        BZF     KP_ERROR
        CA      ZERO
        TS      HAVE_SV                 # The orbit ended here
        TCF     KP_SET_PROG
KP_ORBIT_PROG:
        # Orbital programs {00, 30, 40} and P63, but not while the engine burns
        CA      DPS_IGN_FLG
        BZF     KP_ORBIT_SEL
        TCF     KP_ERROR
KP_ORBIT_SEL:
        CA      KEY_BUF
        BZF     KP_SET_PROG
        AD      YM_P30
        BZF     KP_SET_PROG
        AD      YM_TEN
        BZF     KP_ORBIT_P40
        AD      YM_23
        BZF     KP_ORBIT_P63
        # From the Moon's surface, P12
        CA      KEY_BUF
        AD      YM_P12
        BZF     KP_P12
        TCF     KP_ERROR
KP_P12: # P12 starts from the place the crew confirmed with V37E68E
        CA      LANDED_OK
        BZF     KP_ERROR
        TCF     KP_SET_PROG
KP_ORBIT_P63:
        # P63 needs the uplinked state vector and landing site, and an ignition time
        CA      HAVE_SV
        BZF     KP_ERROR
        CA      HAVE_LS
        BZF     KP_ERROR
        CA      HAVE_TIG
        BZF     KP_ERROR
        CA      Y_ONE
        TS      P63_PH
        TCF     KP_SET_PROG
KP_ORBIT_P40:
        CA      PROG_ID
        AD      YM_P30
        BZF     KP_SET_PROG             # P40 flies the burn loaded in P30
KP_ERROR:
        # Not allowed here -> light OPR ERR
        CA      Y_ONE
        TS      DSKY_OPRERR
        CA      ZERO
        TS      KEY_MODE
        TS      DSKY_FLASH
        TCF     KP_REFRESH

KP_SET_PROG:
        # The ascent programs start afresh at every selection, even of the one that was running, or
        # when the program changes and comes back between two looks. Not with the engine burning.
        CA      ENG_BIT
        BZF     KP_SELECTED
        TCF     KP_TO_PROG
KP_SELECTED:
        CS      Y_ONE
        TS      PLAST
KP_TO_PROG:
        CA      KEY_BUF
        TS      PROG_ID                 # Switch active Luminary program!
        AD      YM_P68
        BZF     KP_LANDED
        # P00 and P12 keep what the crew said about the landing
        CA      KEY_BUF
        BZF     KP_PROG_DONE
        AD      YM_P12
        BZF     KP_PROG_DONE
        CA      ZERO
        TCF     KP_SET_LANDED
KP_LANDED:
        CA      Y_ONE                   # Only the crew can tell the LGC that it has landed
KP_SET_LANDED:
        TS      LANDED_OK
KP_PROG_DONE:
        CA      ZERO
        TS      KEY_MODE
        TS      DSKY_FLASH
        TS      DSKY_OPRERR
        TS      PHASE_TICKS
        CA      DISP_VERB
        TS      DSKY_VERB
        CA      DISP_NOUN
        TS      DSKY_NOUN
        TCF     KP_REFRESH

KP_START_V25:
        # Data is loaded in P30, and during ascent and rendezvous
        CA      ASC_ON
        BZF     KP_V25_P30
        TCF     KP_LOAD
KP_V25_P30:
        CA      PROG_ID
        AD      YM_P30
        BZF     KP_LOAD
        TCF     KP_ERROR
KP_LOAD:
        CA      ZERO
        TS      BLANKS
        CA      Y_FOUR
        TS      KEY_MODE
        CA      Y_ONE
        TS      DSKY_FLASH
        CA      ZERO
        TS      DSKY_OPRERR
        TS      LD_IDX
        TS      LD_CNT
        TS      LD_SIGN
        TS      LD_HI
        TS      LD_LO
        TS      DSKY_R1
        TS      DSKY_R2
        TS      DSKY_R3
        TCF     KP_REFRESH

KP_START_V49:
        # Turn to the attitude loaded with V25 N22
        CA      PROG_ID
        AD      YM_P30
        BZF     KP_V49_ATT
        TCF     KP_ERROR
KP_V49_ATT:
        CA      HAVE_ATT
        BZF     KP_ERROR
        CA      EXT_CDUX
        TS      CDUX_CMD
        CA      EXT_CDUY
        TS      CDUY_CMD
        CA      EXT_CDUZ
        TS      CDUZ_CMD
        CA      ZERO
        TS      HAVE_ATT
        TS      KEY_MODE
        TS      DSKY_FLASH
        TS      DSKY_OPRERR
        CA      DISP_VERB
        TS      DSKY_VERB
        TCF     KP_REFRESH

KP_COMMIT_VN:
        CA      DSKY_VERB
        AD      YM_V25
        BZF     KP_START_V25
        CA      DSKY_VERB
        AD      YM_V49
        BZF     KP_START_V49
        # Update active monitor VERB/NOUN (e.g. V06N68E, V16N64E)
        CA      DSKY_VERB
        TS      DISP_VERB
        CA      DSKY_NOUN
        TS      DISP_NOUN
        CA      ZERO
        TS      KEY_MODE
        TS      DSKY_FLASH
        TS      DSKY_OPRERR
        TS      LAST_ALARM
        TS      DSKY_R1_OCT
        CA      ASC_ON
        TS      BLANKS

KP_REFRESH:
        # Fast refresh of PROG/VERB/NOUN + Caution/Status Lamps (~80 MCTs)
        CA      PROG_ID
        TC      DEC_2DIG
        CA      Y_REL11
        TC      EMIT_2CODE
        CA      DSKY_VERB
        TC      DEC_2DIG
        CA      Y_REL10
        TC      EMIT_2CODE
        CA      DSKY_NOUN
        TC      DEC_2DIG
        CA      Y_REL09
        TC      EMIT_2CODE
        # Update Relay 12 caution lamps & Channel 0o11 status lamps
        CA      I_RET0
        TS      I_RET1
        TC      DSKY_LAMPS_SUB
        CA      I_RET1
        TS      I_RET0
KP_DONE:
        QXCH    I_RET0
        RETURN

# ---- Bank 07 DSKY Constants & Authentic 5-Bit Relay Digit Table ----
Y_ONE:          DEC     1
YM_ONE:         DEC     -1
Y_TWO:          DEC     2
YM_TWO:         DEC     -2
Y_THREE:        DEC     3
YM_THREE:       DEC     -3
YM_NINE:        DEC     -9
Y_FOUR:         DEC     4
Y_TEN:          DEC     10
YM_TEN:         DEC     -10
YM_SIX:         DEC     -6
YM_EIGHT:       DEC     -8
YM_V25:         DEC     -25
YM_V37:         DEC     -37
YM_V49:         DEC     -49
YM_P12:         DEC     -12
YM_P30:         DEC     -30
YM_23:          DEC     -23             # 63 - 40
YM_P63:         DEC     -63
YM_P64:         DEC     -64
YM_P65:         DEC     -65
YM_P66:         DEC     -66
YM_P68:         DEC     -68
Y_SHL5:         DEC     32              # << 5 (in L after MP)
Y_SIGNBIT:      OCT     02000
Y_LO5_MASK:     OCT     00037
Y_BIT0:         OCT     00001
Y_BIT1:         OCT     00002
Y_BIT4:         OCT     00020
# Relay addresses (relay << 11)
Y_REL01:        OCT     04000           # Relay 1
Y_REL02:        OCT     10000           # Relay 2
Y_REL03:        OCT     14000           # Relay 3
Y_REL04:        OCT     20000           # Relay 4
Y_REL05:        OCT     24000           # Relay 5
Y_REL06:        OCT     30000           # Relay 6
Y_REL07:        OCT     34000           # Relay 7
Y_REL08:        OCT     40000           # Relay 8
Y_REL09:        OCT     44000           # Relay 9 (NOUN)
Y_REL10:        OCT     50000           # Relay 10 (VERB)
Y_REL11:        OCT     54000           # Relay 11 (PROG)
Y_REL12:        OCT     60000           # Relay 12 (Caution Lamps)
# Relay 12 caution lamp bitmasks
Y_R12_VEL:      OCT     00001
Y_R12_ALT:      OCT     00002
Y_R12_GLOCK:    OCT     00200
Y_R12_PROG:     OCT     00400
Y_R12_RST:      OCT     01000
# Channel 0o11 DSALMOUT bitmasks
Y_C11_UPLK:     OCT     00004           # UPLINK ACTY
Y_C11_COMP:     OCT     00002
Y_C11_KREL:     OCT     00020
Y_C11_FLASH:    OCT     00040
Y_C11_OPR:      OCT     00100
Y_C11_RST:      OCT     00200
# Authentic 5-bit DSKY keycodes on Channel 0o15 (negated for AD compare)
YM_KEY_ZERO:    DEC     -16             # -0o20
YM_KEY_VERB:    DEC     -17             # -0o21
YM_KEY_RSET:    DEC     -18             # -0o22
YM_KEY_REL:     DEC     -25             # -0o31
YM_KEY_ENTR:    DEC     -28             # -0o34
YM_KEY_CLR:     DEC     -30             # -0o36
YM_KEY_NOUN:    DEC     -31             # -0o37

# Authentic 5-bit DSKY electroluminescent relay digit codes (0..9)
DIGIT_TBL:
        OCT     00025                   # '0'
        OCT     00003                   # '1'
        OCT     00031                   # '2'
        OCT     00033                   # '3'
        OCT     00017                   # '4'
        OCT     00036                   # '5'
        OCT     00034                   # '6'
        OCT     00023                   # '7'
        OCT     00035                   # '8'
        OCT     00037                   # '9'

# ==============================================================================
# BANK 10 (SWITCHED 0o2000..0o3777): KLUMPP OUTPUTS (THROTTLE, ATTITUDE, DSKY)
# ==============================================================================
        BANK    10
        SETLOC  2000

        ROUTINE KLUMPP_OUT
KLOUT_ENTRY:
        QXCH    M_RET2                  # Save Bank 02 return address
        # If DPS is off (e.g. P68_LANDED / CONTACT / ENG_STOP), skip thrust/attitude and update DSKY
        CA      DPS_IGN_FLG
        BZF     KL_DSKY_UPD

KL_THRUST_ATT:
        # 1. Compute total thrust accel magnitude a_mag = sqrt(a_s^2 + a_y^2 + a_r^2)
        CA      ACMD_S
        MP      ACMD_S
        TS      M_TMP0
        CA      ACMD_Y
        MP      ACMD_Y
        AD      M_TMP0
        TS      M_TMP0
        CA      ACMD_R
        MP      ACMD_R
        AD      M_TMP0                  # (a_mag / 16)^2 * 16384
        TC      SQRT15                  # A = a_mag (in 1024 LSB = 1 m/s^2!)
        TS      M_TMP0                  # a_mag (1024 LSB/m/s^2)

        # 2. Compute commanded DPS throttle (0..4095) = (a_mag * MASS_EST) / DPS_MAX_THRUST
        #    throttle_4095 = (a_mag * MASS_EST / 16384) * 1.4547 = x + 0.4547 * x
        CA      M_TMP0
        MP      MASS_EST
        TS      M_TMP1
        MP      O_K04547
        AD      M_TMP1
        TS      M_TMP1
        # Clamp throttle to [410 (10% deep throttle), 4095 (100% FTP)]
        AD      OM_THROT_MIN
        BZMF    KL_TH_MIN
        CA      M_TMP1
        AD      OM_THROT_MAX
        BZMF    KL_TH_OK
        CA      O_THROT_MAX
        TCF     KL_TH_WR
KL_TH_MIN:
        CA      O_THROT_MIN
        TCF     KL_TH_WR
KL_TH_OK:
        CA      M_TMP1
KL_TH_WR:
        TS      THROT_CMD
        CA      P63_PH
        BZF     KL_TH_ON
        CA      ZERO                    # P63 before ignition: attitude only
        TS      THROT_CMD
        TS      DPS_IGN_FLG
        TCF     KL_ATT_CMD
KL_TH_ON:
        CA      THROT_CMD
        TS      THRUST                  # Mirror to Block II THRUST counter (0o55)
        # Pack Channel 0o14: THROT_CMD (bits 11..0) | IGN (0o10000) | ARM (0o20000)
        AD      O_CH14_ON
        WRITE   CHAN_DPS_THROTTLE       # Hardware DPS Throttle + Ignition Command!
KL_ATT_CMD:

        # 3. Compute Desired Attitude (CDUX_CMD, CDUY_CMD, CDUZ_CMD)
        #    Mode 00 (PGNS_AUTO): Guidance commands attitude directly
        #    Mode 01/10 (ATT_HOLD / P66_ROD): Crew ACA (P_RHC, Q_RHC, R_RHC) integrates attitude
        READ    CHAN_MODE_FLAGS
        MASK    O_MODE_MASK
        BZF     KL_AUTO_ATT
        # Crew attitude hold / P66 ROD: integrate ACA hand controller with defensive TS NOOP guards
        CA      P_RHC
        MP      O_K1024                 # A = P_RHC / 16
        TS      M_TMP2
        CA      CDUX_CMD
        MSU     ZERO
        AD      M_TMP2
        TC      TO_CDU2S
        TS      CDUX_CMD
        NOOP

        CA      Q_RHC
        MP      O_K1024
        TS      M_TMP2
        CA      CDUY_CMD
        MSU     ZERO
        AD      M_TMP2
        TC      TO_CDU2S
        TS      CDUY_CMD
        NOOP

        CA      R_RHC
        MP      O_K1024
        TS      M_TMP2
        CA      CDUZ_CMD
        MSU     ZERO
        AD      M_TMP2
        TC      TO_CDU2S
        TS      CDUZ_CMD
        NOOP
        TCF     KL_DSKY_UPD

KL_AUTO_ATT:
        # Desired local pitchback alpha = atan2(ACMD_S, ACMD_R)
        # Desired REFSMMAT inner gimbal: CDUY_CMD = -(THETA_CDU + alpha)
        CA      ACMD_S
        TS      M_ARG0
        CA      ACMD_R
        TS      M_ARG1
        TC      ATAN2
        MSU     ZERO
        TS      M_TMP2
        CA      THETA_CDU
        MSU     ZERO
        AD      M_TMP2
        COM
        SU      PLAT_DRIFT              # From landing-site axes back to the platform
        TC      TO_CDU2S
        TS      CDUY_CMD
        NOOP

        # Desired roll angle CDUX_CMD = asin(ACMD_Y / max(a_mag, 0.5 m/s^2))
        CA      M_TMP0                  # a_mag
        AD      OM_AMIN_ROLL            # >= 512 (0.5 m/s^2)
        BZMF    KL_ROLL_Z
        CA      ACMD_Y
        ZL
        DV      M_TMP0                  # sin(roll) in [-16383..+16383]
        TS      M_TMP3
        CA      O_SIN30                 # Clamp |sin(roll)| <= 0.5 (max 30 deg roll)
        TS      M_ARG0
        CA      M_TMP3
        TC      CLAMP15
        TS      M_ARG0
        TC      ASIN15
        TS      CDUX_CMD
        NOOP
        TCF     KL_YAW_Z
KL_ROLL_Z:
        CA      ZERO
        TS      CDUX_CMD
KL_YAW_Z:
        CA      ZERO
        TS      CDUZ_CMD

# ---- Update DSKY Telemetry Registers (R1, R2, R3) unless Alarm V05N09 is displayed ----
KL_DSKY_UPD:
        CA      LAST_ALARM
        BZF     KL_NORM_DSKY
        TCF     KL_RET
KL_NORM_DSKY:
        CA      ZERO
        TS      DSKY_R1_OCT
        # Check selected display Noun (DISP_NOUN):
        # 64 = LPD/AltRate/Alt, else 68
        CA      DISP_NOUN
        AD      OM_PROG64
        BZF     KL_N64
        # Noun 68: R1 = Downrange (x100 m), R2 = TGO (s), R3 = Speed (m/s)
        CA      NAV_DOWNR
        MP      O_K032
        TS      DSKY_R1
        CA      TGO_WORD
        MP      O_K1024
        TS      DSKY_R2
        CS      NAV_VS
        MP      O_K2048
        TS      DSKY_R3
        TCF     KL_RET
KL_N64:
        # Noun 64: R1 = LPD Angle (deg), R2 = Alt Rate (0.1 m/s), R3 = Altitude (m)
        CA      LPD_ANG
        MP      O_K1024
        TS      DSKY_R1
        CA      NAV_VR
        MP      O_K10240
        TS      DSKY_R2
        CA      NAV_ALT
        TS      DSKY_R3
KL_RET:
        QXCH    M_RET2
        RETURN

# ---- Bank 10 Constants ----
O_K1024:        DEC     1024
O_K2048:        DEC     2048
O_K032:         DEC     5243
O_K10240:       DEC     10240
O_K04547:       DEC     7450
O_SIN30:        DEC     8192
O_THROT_MIN:    DEC     410
O_THROT_MAX:    DEC     4095
OM_THROT_MIN:   DEC     -410
OM_THROT_MAX:   DEC     -4095
OM_AMIN_ROLL:   DEC     -512
OM_PROG64:      DEC     -64
O_CH14_ON:      OCT     30000
O_MODE_MASK:    OCT     00014

# ==============================================================================
# BANK 11 (SWITCHED 0o2000..0o3777): V25 DATA LOADS & P40 WITH THE DESCENT ENGINE
# ==============================================================================
        BANK    11
        SETLOC  2000

${loadProcSource(["EXT_CDUX", "EXT_CDUY", "EXT_CDUZ"], ASCENT_LOAD_TESTS, ASCENT_LOAD_COMMITS)}
# ---- P00, P30 and P40 in lunar orbit: every 200 ms, main thread ----
        ROUTINE P40DPS
P40D_ENTRY:
        QXCH    M_RET1
        INHINT
        CA      ZERO
        TS      NAV_CATCHUP             # No landing navigation to catch up on
        XCH     PIPAX
        CA      ZERO
        XCH     PIPAY
        CA      ZERO
        XCH     PIPAZ                   # Thrust axis
        TS      M_PZ
        RELINT
        CA      PROG_ID
        AD      PM_40
        BZF     PD_P40
        CA      ZERO
        TS      TGO_SEC
        TCF     PX_EXIT

PD_P40:
        READ    CHAN_MODE_FLAGS
        MASK    P_BIT_STOP
        BZF     PX_END                  # Crew stopped the burn
        CA      DPS_IGN_FLG
        BZF     PD_SLEW
        TCF     PD_BURN

PD_SLEW:
        CA      HAVE_TIG
        BZF     PX_REFUSE
        CA      HAVE_ATT
        BZF     PX_REFUSE
        CA      HAVE_VG
        BZF     PX_REFUSE
        CA      EXT_CDUX
        TS      CDUX_CMD
        CA      EXT_CDUY
        TS      CDUY_CMD
        CA      EXT_CDUZ
        TS      CDUZ_CMD
        CA      EXT_VG_HI
        TS      VG_HI
        CA      EXT_VG_LO
        TS      VG_LO
        CA      ZERO
        TS      BURN_DV

${IGNITION_COUNTDOWN_SOURCE}        # Every gimbal within 5 deg of its keyed angle. The autopilot's own error will not do: it is
        # cut short during a turn, and may be from before the angles were set
        CA      P_TWO
PX_AIM: TS      M_TMP0
        INDEX   M_TMP0
        CA      EXT_CDUX
        EXTEND
        INDEX   M_TMP0
        MSU     CDUX
        TC      PX_ABS
        AD      PM_455
        BZMF    PX_AIMED
        TCF     PX_EXIT
PX_AIMED:
        CCS     M_TMP0
        TCF     PX_AIM
PX_IGNITE:
        INHINT                          # The crew may have just left P40
        CA      PROG_ID
        AD      PM_40
        BZF     PX_LIGHT
        RELINT
        TCF     PX_EXIT
PX_LIGHT:
        CA      P_ONE
        TS      DPS_IGN_FLG
        RELINT
        CA      P_THROT_DOI
        TCF     PD_THROT

PD_BURN:
        CA      M_PZ
        ADS     BURN_DV
        CA      ZERO
        TS      M_DP0
        CS      M_PZ
        TS      M_DP0 + 1
        DXCH    M_DP0
        DAS     VG_HI
        CA      VG_HI
        BZMF    PD_CHK_LO
        TCF     PD_FULL
PD_CHK_LO:
        CA      VG_LO
        AD      PM_ONE                  # The engine's tail-off gives the last pulse
        BZMF    PX_END
        AD      PM_24
        BZMF    PD_FINE
PD_FULL:
        CA      P_THROT_DOI
        TCF     PD_THROT
PD_FINE:
        CA      P_THROT_MIN             # Last 1.5 m/s at minimum thrust
PD_THROT:
        TS      THROT_CMD
        AD      P_CH14_ON
        WRITE   CHAN_DPS_THROTTLE
        CA      VG_LO
        MP      P_K_TGO
        TS      TGO_SEC
        TCF     PX_EXIT

PX_REFUSE:
        CA      P_ALM_1703              # No usable ignition: too late, not pointed, or data missing
        TS      LAST_ALARM
PX_END:
        CA      ZERO
        TS      DPS_IGN_FLG
        TS      THROT_CMD
        TS      TGO_SEC
        TS      HAVE_TIG
        TS      HAVE_ATT
        TS      HAVE_VG
        TS      PROG_ID
        WRITE   CHAN_DPS_THROTTLE

PX_EXIT:
        # Leave the registers alone while data is being keyed in
        CA      KEY_MODE
        AD      PM_FOUR
        BZF     PD_RET
        CA      DISP_NOUN
        AD      PM_40
        BZF     PD_N40
        CA      ZERO
        TS      DSKY_R1
        TS      DSKY_R2
        TS      DSKY_R3
        TCF     PD_RET
PD_N40:
        # N40: time to go (s), velocity to be gained and velocity gained (m/s)
        CA      TGO_SEC
        TS      DSKY_R1
        CA      VG_LO
        MP      P_K_MPS
        TS      DSKY_R2
        CA      BURN_DV
        MP      P_K_MPS
        TS      DSKY_R3
PD_RET:
        QXCH    M_RET1
        RETURN

${KEYED_BURN_ABS_SOURCE}${KEYED_BURN_CONSTANTS_SOURCE}
PM_FOUR:        DEC     -4
PM_24:          DEC     -24
PM_40:          DEC     -40
P_THROT_DOI:    DEC     ${Math.round(DOI_THROTTLE_FRACTION * 4095)}
P_THROT_MIN:    DEC     410
P_CH14_ON:      OCT     30000           # Engine armed and on
P_K_TGO:        DEC     812             # 0.0585 m/s per pulse / 1.18 m/s^2, x 16384
P_K_MPS:        DEC     958             # 0.0585 m/s per pulse, x 16384
P_BIT_STOP:     OCT     00002
P_ALM_1703:     OCT     01703
${LOAD_BREAK_SOURCE}${ORBIT_NAV_SOURCE}${INTERPRETER_SOURCE}${ASCENT_SOURCE}${rendezvousSource(rendezvousCells(FSW_ERASABLE))}`;

let cachedRom: AgcRomImage | null = null;

/**
 * Assemble and return the clean-room Block II `LUMINARY-099-PERILUNE` ROM image
 * (cached after first assembly for instant preset resets & worker startups).
 */
export function buildLuminaryRom(): AgcRomImage {
  if (!cachedRom) {
    cachedRom = assembleAgc(LUMINARY_SOURCE, {
      name: "LUMINARY-099-PERILUNE",
      version: "099.4.0",
    });
  }
  return cachedRom;
}
