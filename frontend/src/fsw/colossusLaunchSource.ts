/**
 * Clean-room Block II Apollo Guidance Computer (AGC) Saturn V Launch Flight Software:
 * `COLOSSUS-249-PERILUNE` (Program `P11` Earth Orbit Insertion + Closed-Loop Vacuum
 * IGM + 3-Axis TVC Digital Autopilot, written in real Block II `.agc` assembly).
 *
 * Architecture & Bank Map:
 * - Unswitched Erasable Core (`0o0061`..`0o0331`): Launch navigation state (DP),
 *   onboard mission clock & staging sequencer, vacuum IGM state, TVC DAP phase-plane
 *   & integral trim state, Executive/Waitlist counters, DSKY `V06 N62` state, and
 *   disjoint Main-Thread vs ISR scratch registers.
 * - Fixed-Fixed Bank `0o02` (`0o4000`..`0o5777`): `GOJAM`, all 10 hardware interrupt
 *   vectors (`T6RUPT`, `T5RUPT`, `T3RUPT`, `T4RUPT`, `KEYRUPT1`, ...), `EXEC`,
 *   `BAILOUT`, `DUMMYJOB`, and ISR bank wrappers.
 * - Fixed-Fixed Bank `0o03` (`0o6000`..`0o7777`): `MATHLIB` — 129-word `SIN_TBL`,
 *   129-word `COS_TBL`, 65-word `ATAN_TBL`, `SINCOS`, `SQRT15`, `ATAN2`, `ASIN15`,
 *   `CLAMP15`, `SAT_ADD`, `TO_CDU2S`.
 * - Switched Fixed Bank `0o04`: `LNAVINT` (5 Hz `T3RUPT` atomic PIPA read + 72 deg
 *   Launch REFSMMAT CDU body->ref rotation + spherical Earth gravity/J2 + rotating-Earth
 *   Coriolis & centrifugal + exact DP spherical altitude + inertial velocity `Vi/Vr/Vh`).
 * - Switched Fixed Bank `0o05`: `LGUID` (5 Hz Saturn V staging sequencer: liftoff,
 *   roll program, zero-AoA gravity turn through Max-Q, S-IC IECO, S-IC/S-II staging,
 *   interstage/LES jettison, S-II CECO, S-II/S-IVB staging, closed-loop vacuum IGM
 *   targeting 185.2 km circular Earth parking orbit, automatic SECO-1, Channel `0o14`
 *   propulsion/staging output, and DSKY `V06 N62` register refresh).
 * - Switched Fixed Bank `0o06`: `LDAPDAP` (10 Hz `T5RUPT` 3-axis Launch TVC Digital
 *   Autopilot with PD + bounded integral trim trimming out Max-Q aero asymmetry torque,
 *   manual stick override, writing quantized 7-bit pitch & yaw gimbals to Channel `0o12`
 *   and signed roll command to Channel `0o06`).
 * - Switched Fixed Bank `0o07`: `DSKYMON` (5 Hz `T4RUPT` Channel `0o10` relay word &
 *   Channel `0o11` caution/status lamp driver for `PROG 11` / `V06 N62`) & `KEYPROC`
 *   (`KEYRUPT1` live keypad state machine).
 *
 * Strict Hardware Boundary:
 * - Learns about the vehicle ONLY through `PIPAX/Y/Z`, `CDUX/Y/Z`, `P/Q/R_RHC`,
 *   `TIME1..6`, `CHAN_MODE_FLAGS (0o30)`, `CHAN_DSKY_IN (0o15)`, `CHAN_PROCEED (0o32)`.
 * - Commands the vehicle ONLY through `CHAN_GIMBAL_CMD (0o12)`, `CHAN_ROLLJETS (0o06)`,
 *   `CHAN_DPS_THROTTLE (0o14)`, `CHAN_DSKY_OUT (0o10)`, `CHAN_DSALMOUT (0o11)`.
 */

import { assembleAgc, toAgc15, toAgc15Frac, toAgcDP } from "../agc";
import type { AgcRomImage } from "../contracts";

/** Exact fixed-point scaling constants shared between Colossus `.agc` FSW and sim bridge. */
export const LAUNCH_SCALES = {
  /** DP position full scale (m): `2^23 = 8,388,608 m` (`1 HI = 512 m`, `1 LO = 1/32 m`). */
  POS_FULL_M: 8_388_608,
  POS_HI_M: 512,
  POS_LO_PER_M: 32,
  /** DP velocity full scale (m/s): `2^14 = 16,384 m/s` (`1 HI = 1 m/s`, `1 LO = 1/16384 m/s`). */
  VEL_FULL_MPS: 16_384,
  VEL_HI_MPS: 1,
  VEL_LO_PER_MPS: 16_384,
  /** Spherical altitude `NAV_ALT_16` resolution (`1 LSB = 16 m`, range `0..262,128 m`). */
  ALT_LSB_M: 16,
  /** SP acceleration scale (`1024 LSB = 1 m/s^2`, `+/-16 m/s^2`). */
  ACCEL_LSB_PER_MPS2: 1024,
  /** Onboard MET clock ticks per second (`T3RUPT` at 5 Hz = 200 ms). */
  MET_TICKS_PER_SEC: 5,
  /** CDU angle LSBs per degree (`32768 / 360`). */
  CDU_LSB_PER_DEG: 32_768 / 360,
  /** CDU rate tick LSBs per deg/s (`32768 / 360 * 0.1 s`). */
  CDU_RATE_TICK_LSB_PER_DPS: (32_768 / 360) * 0.1,
  /** Channel `0o14` throttle full-scale integer (`255 = 0o377 -> 100%`). */
  THROT_MAX_WORD: 255,
  /** Channel `0o12` 7-bit signed pitch/yaw gimbal full-scale integer (`+/-63`). */
  GIMBAL_MAX_INT: 63,
  /** Channel `0o06` 7-bit signed roll torque full-scale integer (`+/-63`). */
  ROLL_MAX_INT: 63,
} as const;

/** Channel `0o14` (`CHAN_DPS_THROTTLE`) Saturn V propulsion, staging & jettison bit layout. */
export const LAUNCH_ENGINE_BITS = {
  /** Bits 7..0: Throttle command (`0..255 -> 0..100%`). */
  THROT_MASK: 0o00377,
  /** Bit 8: Main engines ignited (`1 = burning`, `0 = cutoff/coast`). */
  IGN_BIT: 0o00400,
  /** Bit 9: Inboard center engine cutoff discrete (S-IC IECO / S-II CECO). */
  CENTER_CUTOFF_BIT: 0o01000,
  /** Bits 11..10: Active stage code (`0=S-IC`, `1=S-II`, `2=S-IVB`, `3=Orbit`). */
  STAGE_MASK: 0o06000,
  STAGE_SHIFT: 10,
  STAGE1_VAL: 0o00000,
  STAGE2_VAL: 0o02000,
  STAGE3_VAL: 0o04000,
  STAGE4_VAL: 0o06000,
  /** Bit 12: Jettison S-IC/S-II interstage skirt. */
  JETT_INTERSTAGE_BIT: 0o10000,
  /** Bit 13: Jettison Launch Escape System (LES) tower. */
  JETT_LES_BIT: 0o20000,
} as const;

/** Channel `0o30` (`CHAN_MODE_FLAGS`) active-low discrete bitmasks (0 = asserted, 1 = off). */
export const LAUNCH_MODE_BITS = {
  ENG_STOP: 0o00002, // 0 = crew engine stop pushbutton pressed
  MODE_MASK: 0o00014, // bits 3..2: 00=PGNS_AUTO, 01=ATT_HOLD, 10=P66_ROD, 11=MANUAL_DIRECT
  MODE_SHIFT: 2,
  GIMBAL_LOCK: 0o00020, // 0 = middle gimbal > 70 deg warning
  HOLD_DOWN_REL: 0o00040, // 0 = LC-39A hold-down clamps released
  TOWER_CLEARED: 0o00100, // 0 = 120 m LUT cleared
  STAGE_S2: 0o00200, // 0 = IU/LVDC discrete: Stage 2 (S-II) active / S-IC separated
  STAGE_S4B: 0o00400, // 0 = IU/LVDC discrete: Stage 3 (S-IVB) active / S-II separated
  SECO1_CUTOFF: 0o01000, // 0 = IU/LVDC discrete: S-IVB SECO-1 cutoff / Earth Parking Orbit
} as const;

/** Executive resource pools for Colossus 249. */
export const LAUNCH_EXEC_LIMITS = { CORE_SETS: 8, VAC_AREAS: 5 } as const;

/** MCTs per DUMMYJOB pass in `COLOSSUS-249-PERILUNE` (matches `EXEC_LOOP` + `DUMMYJOB`). */
export const LAUNCH_IDLE_LOOP_MCT = 45;

/** Launch TVC DAP phase-plane display law constants (read-only telemetry metadata). */
export const LAUNCH_DAP_LAW = {
  DEADBAND_DEG: 0.25,
  RATE_LIMIT_DPS: 6.0,
  SWITCH_LINEAR_SEC: 0.9,
  SWITCH_QUAD_SEC2_PER_DEG: 0.05,
} as const;

/**
 * Exact unswitched erasable core addresses (`0o0061`..`0o0326`) shared between
 * `COLOSSUS-249-PERILUNE` `.agc` flight software and the launch uplink / telemetry bridge.
 */
export const LAUNCH_ERASABLE = {
  // Navigation state in 72 deg Launch REFSMMAT (DP pairs, 2 words each)
  NAV_RX: 0o0061,
  NAV_RY: 0o0063,
  NAV_RZ: 0o0065,
  NAV_VX: 0o0067,
  NAV_VY: 0o0071,
  NAV_VZ: 0o0073,

  // Derived spherical geometry & inertial velocity (SP)
  NAV_ALT_16: 0o0075, // Spherical altitude (16 m/LSB, 0..262,128 m)
  NAV_VI: 0o0076, // Inertial speed magnitude (1 m/s)
  NAV_VR: 0o0077, // Radial altitude rate H_dot (1 m/s)
  NAV_VH: 0o0100, // Local horizontal inertial speed (1 m/s)
  RHAT_X: 0o0101, // sin(phi) * 2^14
  RHAT_Y: 0o0102, // r_y / r * 2^14
  RHAT_Z: 0o0103, // cos(phi) * 2^14
  PHI_CDU: 0o0104, // Earth central downrange arc angle (CDU 2's comp)
  GLOC_1024: 0o0105, // Local spherical gravity (1024 LSB/(m/s^2))
  AT_1024: 0o0106, // Sensed axial thrust acceleration (1024 LSB/(m/s^2))

  // Mission sequencer & guidance state (SP)
  PROG_ID: 0o0107, // 11 = P11 Earth Orbit Insertion
  ACTIVE_STAGE: 0o0110, // 1=S-IC, 2=S-II, 3=S-IVB, 4=EARTH_ORBIT
  MET_TICKS: 0o0111, // Onboard MET in 0.2 s ticks (5 ticks/s)
  STAGE_TICKS: 0o0112, // Ticks elapsed in current stage
  COAST_TICKS: 0o0113, // Staging coast countdown ticks
  TGO_SEC: 0o0114, // Estimated time-to-go to SECO-1 (1 s/LSB)
  ENG_IGN_FLG: 0o0115, // 1 = engines ignited, 0 = cutoff
  CECO_FLG: 0o0116, // 1 = inboard center engine cutoff asserted
  JETT_INT_FLG: 0o0117, // 1 = interstage skirt jettisoned
  JETT_LES_FLG: 0o0120, // 1 = LES tower jettisoned
  THROT_CMD: 0o0121, // Commanded throttle (0..255)
  ACMD_R: 0o0122, // Commanded radial thrust accel (1024 LSB/(m/s^2))
  ACMD_H: 0o0123, // Commanded horizontal thrust accel (1024 LSB/(m/s^2))
  ROLL_DONE: 0o0124, // 1 = roll program finished (CDUZ_CMD == 0)

  // TVC DAP & attitude state (SP)
  CDUX_CMD: 0o0125, // Commanded yaw gimbal (CDU 2's comp)
  CDUY_CMD: 0o0126, // Commanded pitch gimbal (CDU 2's comp)
  CDUZ_CMD: 0o0127, // Commanded roll gimbal (CDU 2's comp)
  CDUX_PREV: 0o0130,
  CDUY_PREV: 0o0131,
  CDUZ_PREV: 0o0132,
  DAP_ERR_X: 0o0133, // Yaw error (CDU LSB)
  DAP_ERR_Y: 0o0134, // Pitch error (CDU LSB)
  DAP_ERR_Z: 0o0135, // Roll error (CDU LSB)
  DAP_RATE_X: 0o0136, // Yaw rate (CDU LSB / 0.1 s)
  DAP_RATE_Y: 0o0137, // Pitch rate (CDU LSB / 0.1 s)
  DAP_RATE_Z: 0o0140, // Roll rate (CDU LSB / 0.1 s)
  DAP_FIRE_X: 0o0141, // Yaw TVC gimbal command (-63..+63)
  DAP_FIRE_Y: 0o0142, // Pitch TVC gimbal command (-63..+63)
  DAP_FIRE_Z: 0o0143, // Roll torque command (-63..+63)
  GIMB_P_ACC: 0o0144, // Pitch integral trim accumulator (scaled x16)
  GIMB_Y_ACC: 0o0145, // Yaw integral trim accumulator (scaled x16)
  GIMB_P_INT: 0o0146, // Pitch gimbal output (-63..+63)
  GIMB_Y_INT: 0o0147, // Yaw gimbal output (-63..+63)
  ROLL_CMD_INT: 0o0150, // Roll command output (-63..+63)
  DAP_INIT_OK: 0o0151,

  // Executive, Waitlist & Alarm state (SP)
  SERV_PEND: 0o0152,
  SERV_CNT: 0o0153,
  CORE_SETS: 0o0154,
  VAC_USED: 0o0155,
  IDLE_CNT: 0o0156,
  LAST_ALARM: 0o0157,
  RESTART_CNT: 0o0160,
  MON_PEND: 0o0161,
  RESTART_LMP: 0o0162,
  OVF_CODE: 0o0163,

  // DSKY & keypad state (SP)
  DSKY_VERB: 0o0164,
  DSKY_NOUN: 0o0165,
  DISP_VERB: 0o0166,
  DISP_NOUN: 0o0167,
  KEY_MODE: 0o0170,
  KEY_BUF: 0o0171,
  KEY_CNT: 0o0172,
  DSKY_FLASH: 0o0173,
  DSKY_OPRERR: 0o0174,
  DSKY_R1: 0o0175,
  DSKY_R2: 0o0176,
  DSKY_R3: 0o0177,
  DSKY_R1_OCT: 0o0200,

  // Main-thread scratch registers (NEVER touched by ISRs!)
  M_RET0: 0o0201,
  M_RET1: 0o0202,
  M_RET2: 0o0203,
  M_ARG0: 0o0204,
  M_ARG1: 0o0205,
  M_SIN: 0o0206,
  M_COS: 0o0207,
  M_TMP0: 0o0210,
  M_TMP1: 0o0211,
  M_TMP2: 0o0212,
  M_TMP3: 0o0213,
  M_TMP4: 0o0214,
  M_TMP5: 0o0215,
  M_TMP6: 0o0216,
  M_TMP7: 0o0217,
  M_TMP8: 0o0220,
  M_TMP9: 0o0221,

  // 3x3 body->REFSMMAT rotation matrix cache
  M_R00: 0o0222,
  M_R01: 0o0223,
  M_R02: 0o0224,
  M_R10: 0o0225,
  M_R11: 0o0226,
  M_R12: 0o0227,
  M_R20: 0o0230,
  M_R21: 0o0231,
  M_R22: 0o0232,

  // Sampled PIPA counts & trig cache
  M_PX: 0o0233,
  M_PY: 0o0234,
  M_PZ: 0o0235,
  M_SX: 0o0236,
  M_CX: 0o0237,
  M_SY: 0o0240,
  M_CY: 0o0241,
  M_SZ: 0o0242,
  M_CZ: 0o0243,

  // DP scratch pairs (2 words each)
  M_DP0: 0o0244, // 0244..0245
  M_DP1: 0o0246, // 0246..0247

  // Previous velocity words for trapezoidal integration
  M_OLDVX: 0o0250,
  M_OLDVY: 0o0251,
  M_OLDVZ: 0o0252,
  M_OLDVXL: 0o0253,
  M_OLDVYL: 0o0254,
  M_OLDVZL: 0o0255,

  // Inertial velocity components (1 m/s)
  M_VIX: 0o0256,
  M_VIY: 0o0257,
  M_VIZ: 0o0260,

  // Dedicated MATHLIB scratch registers
  ML_T0: 0o0261,
  ML_T1: 0o0262,
  ML_T2: 0o0263,
  ML_T3: 0o0264,
  ML_T4: 0o0265,
  ML_T5: 0o0266,
  ML_T6: 0o0267,
  ML_T7: 0o0270,

  // ISR-only scratch registers (NEVER touched by main thread!)
  I_RET0: 0o0271,
  I_RET1: 0o0272,
  I_TMP0: 0o0273,
  I_TMP1: 0o0274,
  I_TMP2: 0o0275,
  I_TMP3: 0o0276,
  I_TMP4: 0o0277,
  I_TMP5: 0o0300,
  I_TMP6: 0o0301,
  I_TMP7: 0o0302,
  I_D0: 0o0303,
  I_D1: 0o0304,
  I_D2: 0o0305,
  I_D3: 0o0306,
  I_D4: 0o0307,
  I_SIGN: 0o0310,

  // DUMMYJOB pair & erasable DV divisors
  DUMMY_HI: 0o0311,
  DUMMY_LO: 0o0312,
  E_TEN: 0o0313,
  E_EIGHT: 0o0314,
  E_HUNDRED: 0o0315,
  E_TEFF: 0o0316,
  E_AT: 0o0317,
  E_DIVTMP: 0o0320,
} as const;

/** Encode a meter coordinate into Colossus launch DP pair `[hi, lo]` (`+/-8,388,608 m`). */
export function launchMetersToAgcPosDP(meters: number): [number, number] {
  return toAgcDP(Math.round(meters * LAUNCH_SCALES.POS_LO_PER_M));
}

/** Encode a velocity (m/s) into Colossus launch DP pair `[hi, lo]` (`+/-16,384 m/s`). */
export function launchMpsToAgcVelDP(mps: number): [number, number] {
  return toAgcDP(Math.round(mps * LAUNCH_SCALES.VEL_LO_PER_MPS));
}

function octLine(word: number, comment: string): string {
  return `        OCT     ${(word & 0o77777).toString(8).padStart(5, "0")}           # ${comment}`;
}

function generateLaunchSinTable(): string {
  const lines: string[] = ["SIN_TBL:"];
  for (let i = 0; i <= 128; i++) {
    const val = Math.sin((i * Math.PI) / 128);
    const w = toAgc15Frac(Math.min(0.9999389, Math.max(-0.9999389, val)));
    lines.push(octLine(w, `sin(${i}*pi/128) = ${val.toFixed(5)}`));
  }
  return lines.join("\n");
}

function generateLaunchCosTable(): string {
  const lines: string[] = ["COS_TBL:"];
  for (let i = 0; i <= 128; i++) {
    const val = Math.cos((i * Math.PI) / 128);
    const w = toAgc15Frac(Math.min(0.9999389, Math.max(-0.9999389, val)));
    lines.push(octLine(w, `cos(${i}*pi/128) = ${val.toFixed(5)}`));
  }
  return lines.join("\n");
}

function generateLaunchAtanTable(): string {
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

function generateLaunchErasableEquates(): string {
  return Object.entries(LAUNCH_ERASABLE)
    .map(([name, addr]) => `${name.padEnd(14, " ")} EQUALS  0o${addr.toString(8).padStart(4, "0")}`)
    .join("\n");
}

/**
 * Complete clean-room Block II `.agc` Saturn V Launch Flight Software (`COLOSSUS-249-PERILUNE`).
 */
export const COLOSSUS_LAUNCH_SOURCE: string = `
        NAME    COLOSSUS-249-PERILUNE
        VERSION 1.0.0
        ENTRY   GOJAM

# ==============================================================================
# ERASABLE CORE SYMBOL MAP (Unswitched E0: 0o0061..0o0320)
# ==============================================================================
${generateLaunchErasableEquates()}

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
VEC_T6: RESUME                          # 0o4004: T6RUPT
        NOOP
        NOOP
        NOOP
VEC_T5: TCF     ISR_T5                  # 0o4010: T5RUPT (100 ms 10 Hz Launch TVC DAP)
        NOOP
        NOOP
        NOOP
VEC_T3: TCF     ISR_T3                  # 0o4014: T3RUPT (200 ms 5 Hz Launch SERVICER)
        NOOP
        NOOP
        NOOP
VEC_T4: TCF     ISR_T4                  # 0o4020: T4RUPT (200 ms 5 Hz DSKY V06 N62)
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
VEC_UP: RESUME                          # 0o4034: UPRUPT
        NOOP
        NOOP
        NOOP
VEC_DN: RESUME                          # 0o4040: DOWNRUPT
        NOOP
        NOOP
        NOOP
VEC_RD: RESUME                          # 0o4044: RADARRUPT
        NOOP
        NOOP
        NOOP
VEC_HD: RESUME                          # 0o4050: HANDRUPT
        NOOP
        NOOP
        NOOP

# ---- Startup Initialization ----
        ROUTINE GOJAM
GOJAM_INIT:
        INHINT
        CA      ZERO
        TS      SERV_PEND
        TS      MON_PEND
        TS      OVF_CODE
        TS      IDLE_CNT
        TS      VAC_USED
        CA      K_ONE
        TS      CORE_SETS
        # Arm hardware timers: TIME3 (200 ms), TIME4 (200 ms), TIME5 (100 ms)
        CA      K_T3_INIT
        TS      TIME3
        CA      K_T4_INIT
        TS      TIME4
        CA      K_T5_INIT
        TS      TIME5
        # Initialize erasable divisors required by Block II DV
        CA      K_TEN
        TS      E_TEN
        CA      K_EIGHT
        TS      E_EIGHT
        CA      K_HUNDRED
        TS      E_HUNDRED
        # Emit initial DSKY PROG 11 / V06 N62 & initial engine command right away
        CA      BB_BANK07
        TS      FB
        TC      DSKYMON_ENTRY
        TCF     EXEC_START

# ---- Executive Scheduler & DUMMYJOB Idle Loop ----
        ROUTINE EXEC
EXEC_START:
        RELINT
EXEC_LOOP:
        # Check DSKY PRO key discrete on Channel 0o32 bit 14 (0o20000, active-low)
        READ    CHAN_PROCEED
        MASK    K_BIT14
        BZF     EXEC_PRO_ACT
        TCF     EXEC_CHK_OVF
EXEC_PRO_ACT:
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
        CA      OVF_CODE
        BZF     EXEC_CHK_JOB
        TCF     BAILOUT

EXEC_CHK_JOB:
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
        AD      KM_ONE
        TS      MON_PEND
        CA      KM_ONE
        ADS     CORE_SETS
        RELINT
        TCF     EXEC_LOOP
EXEC_NO_JOB:
        RELINT
        TCF     DUMMYJOB

EXEC_RUN_SERV:
        # Dispatch SERVICER Part 1: Launch Navigation Integrator (Bank 04)
        CA      BB_BANK04
        TS      FB
        TC      LNAVINT_ENTRY
        # Dispatch SERVICER Part 2: Staging Sequencer & Closed-Loop IGM (Bank 05)
        CA      BB_BANK05
        TS      FB
        TC      LGUID_ENTRY
        INCR    SERV_CNT
        CA      KM_ONE
        ADS     CORE_SETS
        CA      KM_ONE
        ADS     VAC_USED
        TCF     EXEC_LOOP

        ROUTINE DUMMYJOB
DUMMYJOB:
        INCR    IDLE_CNT
        DXCH    DUMMY_HI
        DXCH    DUMMY_HI
        DXCH    DUMMY_HI
        DXCH    DUMMY_HI
        DXCH    DUMMY_HI
        DXCH    DUMMY_HI
        TCF     EXEC_LOOP

# ---- Software Restart / BAILOUT Handler (1202 / 1201) ----
        ROUTINE BAILOUT
BAILOUT:
        INHINT
        CA      OVF_CODE
        TS      LAST_ALARM
        TS      DSKY_R1
        CA      K_ONE
        TS      DSKY_R1_OCT
        TS      RESTART_LMP
        TS      DSKY_FLASH
        CA      K_FIVE
        TS      DSKY_VERB
        CA      K_NINE
        TS      DSKY_NOUN
        CA      ZERO
        TS      DSKY_R2
        TS      DSKY_R3
        INCR    RESTART_CNT
        CA      K_R12_ALM
        WRITE   CHAN_DSKY_OUT
        CA      K_CH11_ALM
        WRITE   CHAN_DSALMOUT
        CA      ZERO
        TS      SERV_PEND
        TS      MON_PEND
        TS      OVF_CODE
        TS      VAC_USED
        CA      K_ONE
        TS      CORE_SETS
        TCF     EXEC_START

# ---- Hardware Interrupt Service Routines ----
        ROUTINE T5RUPT
ISR_T5:
        XCH     ARUPT
        LXCH    LRUPT
        QXCH    QRUPT
        CA      K_T5_INIT
        TS      TIME5
        CA      BB_BANK06
        TS      FB
        TC      LDAPDAP_ENTRY
        QXCH    QRUPT
        LXCH    LRUPT
        XCH     ARUPT
        RESUME

        ROUTINE T3RUPT
ISR_T3:
        XCH     ARUPT
        LXCH    LRUPT
        CA      K_T3_INIT
        TS      TIME3
        CA      VAC_USED
        AD      KM_VAC_LIM
        BZMF    T3_VAC_OK
        CA      K_ALM_1201
        TCF     T3_REFUSED
T3_VAC_OK:
        CA      CORE_SETS
        AD      KM_CORE_LIM
        BZMF    T3_ENQ
        CA      K_ALM_1202
T3_REFUSED:
        TS      OVF_CODE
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
        CA      K_T4_INIT
        TS      TIME4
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
        CA      BB_BANK07
        TS      FB
        TC      KEYPROC_ENTRY
        QXCH    QRUPT
        LXCH    LRUPT
        XCH     ARUPT
        RESUME

# ---- Bank 02 Constants ----
BB_BANK04:      BBCON   04
BB_BANK05:      BBCON   05
BB_BANK06:      BBCON   06
BB_BANK07:      BBCON   07
K_ONE:          DEC     1
KM_ONE:         DEC     -1
K_FIVE:         DEC     5
K_EIGHT:        DEC     8
K_NINE:         DEC     9
K_TEN:          DEC     10
K_HUNDRED:      DEC     100
KM_VAC_LIM:     DEC     ${1 - LAUNCH_EXEC_LIMITS.VAC_AREAS}
KM_CORE_LIM:    DEC     ${1 - LAUNCH_EXEC_LIMITS.CORE_SETS}
KM_V16:         DEC     -16
K_T3_INIT:      OCT     37754           # 20 x 10 ms = 200 ms (5 Hz LSERVICER)
K_T4_INIT:      OCT     37754           # 20 x 10 ms = 200 ms (5 Hz DSKYMON)
K_T5_INIT:      OCT     37766           # 10 x 10 ms = 100 ms (10 Hz LDAPDAP)
K_ALM_1202:     OCT     01202
K_ALM_1201:     OCT     01201
K_BIT14:        OCT     20000
K_R12_ALM:      OCT     61400
K_CH11_ALM:     OCT     00262

# ==============================================================================
# BANK 03 (FIXED-FIXED 0o6000..0o7777): MATHLIB & TRIGONOMETRIC TABLES
# ==============================================================================
        BANK    03
        SETLOC  6000

        ROUTINE MATHLIB
# ---- SINCOS: M_ARG0 = 15-bit 2's-comp CDU angle -> M_SIN, M_COS (x 2^14) ----
SINCOS:
        QXCH    M_RET0
        CA      M_ARG0
        MASK    M_BIT15
        TS      ML_T0
        CA      M_ARG0
        TS      EDOP
        CA      EDOP
        TS      ML_T1
        CA      M_ARG0
        MASK    M_LO7_MASK
        MP      M_SHL7
        LXCH    ML_T2
        INDEX   ML_T1
        CA      SIN_TBL
        TS      ML_T3
        INCR    ML_T1
        INDEX   ML_T1
        CA      SIN_TBL
        SU      ML_T3
        MP      ML_T2
        AD      ML_T3
        TS      M_SIN
        NOOP
        CA      ML_T1
        AD      MM_ONE
        TS      ML_T1
        INDEX   ML_T1
        CA      COS_TBL
        TS      ML_T3
        INCR    ML_T1
        INDEX   ML_T1
        CA      COS_TBL
        SU      ML_T3
        MP      ML_T2
        AD      ML_T3
        TS      M_COS
        NOOP
        CA      ML_T0
        BZF     SINCOS_RET
        CS      M_SIN
        TS      M_SIN
        CS      M_COS
        TS      M_COS
SINCOS_RET:
        QXCH    M_RET0
        RETURN

# ---- SQRT15: Input A = positive 15-bit fraction x -> A = sqrt(x) * 2^14 ----
SQRT15:
        QXCH    M_RET0
        BZMF    SQRT_ZERO
        TS      SR
        CA      SR
        TS      ML_T0
        CA      M_MAX15
        TS      ML_T1
        CA      M_EIGHT
        TS      ML_T2
SQRT_LP:
        CA      ML_T0
        ZL
        DV      ML_T1
        TS      ML_T3
        CA      ML_T1
        TS      SR
        CA      SR
        AD      ML_T3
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

# ---- ATAN2: M_ARG0 = Y, M_ARG1 = X -> A = 15-bit 2's-comp CDU angle ----
ATAN2:
        QXCH    M_RET0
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
        CA      ML_T0
        AD      ML_T1
        BZF     AT2_ZERO
        CA      ML_T1
        SU      ML_T0
        BZMF    AT2_Y_GE_X
        CA      ZERO
        TS      ML_T4
        CA      ML_T0
        ZL
        DV      ML_T1
        TCF     AT2_LOOKUP
AT2_Y_GE_X:
        BZF     AT2_45DEG
        CA      M_ONE
        TS      ML_T4
        CA      ML_T1
        ZL
        DV      ML_T0
        TCF     AT2_LOOKUP
AT2_45DEG:
        CA      M_DEG45
        TS      ML_T5
        TCF     AT2_QUAD
AT2_LOOKUP:
        BZF     AT2_BASE_ZERO
        TS      ML_T6
        TS      EDOP
        CA      EDOP
        TS      SR
        CA      SR
        TS      ML_T7
        CA      ML_T6
        MASK    M_LO8_MASK
        MP      M_SHL6
        LXCH    ML_T6
        INDEX   ML_T7
        CA      ATAN_TBL
        TS      ML_T5
        INCR    ML_T7
        INDEX   ML_T7
        CA      ATAN_TBL
        SU      ML_T5
        MP      ML_T6
        AD      ML_T5
        TS      ML_T5
        TCF     AT2_CHK_SWAP
AT2_BASE_ZERO:
        CA      ZERO
        TS      ML_T5
AT2_CHK_SWAP:
        CA      ML_T4
        BZF     AT2_QUAD
        CA      M_DEG90
        SU      ML_T5
        TS      ML_T5
AT2_QUAD:
        CA      ML_T3
        BZF     AT2_Q14
        CA      ML_T2
        BZF     AT2_Q2
        CA      M_MAX15
        SU      ML_T5
        COM
        TC      TO_CDU2S_INL
        QXCH    M_RET0
        RETURN
AT2_Q2:
        CA      M_MAX15
        SU      ML_T5
        QXCH    M_RET0
        RETURN
AT2_Q14:
        CA      ML_T2
        BZF     AT2_Q1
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

# ---- ASIN15: M_ARG0 = signed frac s -> A = 15-bit 2's-comp CDU angle ----
ASIN15:
        QXCH    M_RET1
        CA      M_ARG0
        MP      M_ARG0
        TS      ML_T4
        CA      M_MAX15
        SU      ML_T4
        TC      SQRT15
        TS      M_ARG1
        TC      ATAN2
        QXCH    M_RET1
        RETURN

# ---- TO_CDU2S: Signed 1's-comp angle in A -> 15-bit 2's-comp CDU word ----
TO_CDU2S:
        QXCH    M_RET0
        TC      TO_CDU2S_INL
        QXCH    M_RET0
        RETURN
TO_CDU2S_INL:
        BZMF    T2S_NONPOS
        RETURN
T2S_NONPOS:
        BZF     T2S_ZERO
        AD      M_ONE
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

# ---- SAT_ADD: Saturating 15-bit add A + M_ARG0 ----
SAT_ADD:
        AD      M_ARG0
        TS      ML_T0
        TCF     SAT_OK
        BZMF    SAT_NEG
        CA      M_MAX15
        RETURN
SAT_NEG:
        CS      M_MAX15
        RETURN
SAT_OK:
        CA      ML_T0
        RETURN

M_ONE:          DEC     1
MM_ONE:         DEC     -1
M_EIGHT:        DEC     8
M_MAX15:        OCT     37777
M_BIT15:        OCT     40000
M_LO7_MASK:     OCT     00177
M_LO8_MASK:     OCT     00377
M_SHL7:         DEC     128
M_SHL6:         DEC     64
M_DEG45:        OCT     10000
M_DEG90:        OCT     20000

${generateLaunchSinTable()}
${generateLaunchCosTable()}
${generateLaunchAtanTable()}

# ==============================================================================
# BANK 04 (SWITCHED 0o2000..0o3777): LNAVINT (5 Hz LAUNCH NAVIGATION INTEGRATOR)
# ==============================================================================
        BANK    04
        SETLOC  2000

        ROUTINE LNAVINT
LNAVINT_ENTRY:
        QXCH    M_RET2                  # Save Bank 02 return address

        # 1. Atomically sample & clear PIPA pulse counters + snapshot CDU gimbal angles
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
        CA      CDUX
        TS      M_TMP9                  # outerX (yaw)
        CA      CDUY
        TS      M_DP1                   # innerY (pitch)
        CA      CDUZ
        TS      M_DP1 + 1               # middleZ (roll)
        RELINT

        # Advance onboard mission & stage elapsed timers (5 Hz = 0.2 s/tick)
        INCR    MET_TICKS
        INCR    STAGE_TICKS

        # Estimate sensed axial thrust acceleration AT_1024 from PIPAZ:
        # 1 PIPA pulse per 0.2 s = 0.0585 / 0.2 = 0.2925 m/s^2 = 299.52 in 1024 LSB/(m/s^2)!
        # Clamp PIPAZ <= 54 (15.8 m/s^2) before * 300 so L never overflows 16,383!
        CA      M_PZ
        BZMF    LN_AT_ZERO
        TS      M_TMP0
        AD      NM_PZ_CAP               # > 54 pulses/tick (> 15.8 m/s^2)?
        BZMF    LN_AT_CALC
        CA      N_AT_MAX                # Cap at 15.8 m/s^2 (16,200)
        TS      AT_1024
        TCF     LN_CHK_PAD
LN_AT_CALC:
        CA      M_TMP0
        MP      N_K300                  # L = M_PZ * 300 (<= 16,200)
        LXCH    AT_1024
        TCF     LN_CHK_PAD
LN_AT_ZERO:
        CA      ZERO
        TS      AT_1024

LN_CHK_PAD:
        # If still clamped on LC-39A pad (HOLD_DOWN_REL bit 5 == 1 active-low), skip
        # integrating pad reaction force so state vector remains exact zero until liftoff!
        READ    CHAN_MODE_FLAGS
        MASK    N_BIT5_HD
        BZF     LN_IN_FLIGHT
        TCF     LN_GEOM_START

LN_IN_FLIGHT:
        # 2. Compute sin/cos of CDUX, CDUY, CDUZ via MATHLIB SINCOS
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

        # 3. Build exact R_body_to_ref = R_y(iy) * R_z(mz) * R_x(ox):
        #    Row 0 (X_ref downrange): [ cy*cz,  -cy*sz*cx + sy*sx,   cy*sz*sx + sy*cx ]
        #    Row 1 (Y_ref port):      [ sz,      cz*cx,             -cz*sx            ]
        #    Row 2 (Z_ref pad Up):    [-sy*cz,   sy*sz*cx + cy*sx,  -sy*sz*sx + cy*cx ]
        CA      M_CY
        MP      M_CZ
        TS      M_R00
        CA      M_SZ
        TS      M_R10
        CA      M_SY
        MP      M_CZ
        COM
        TS      M_R20

        CA      M_SZ
        MP      M_CX
        TS      M_TMP4                  # sz*cx
        CA      M_SZ
        MP      M_SX
        TS      M_TMP5                  # sz*sx

        # R01 = -cy*(sz*cx) + sy*sx
        CA      M_CY
        MP      M_TMP4
        COM
        TS      M_TMP6
        CA      M_SY
        MP      M_SX
        AD      M_TMP6
        TS      M_R01
        NOOP
        # R02 = cy*(sz*sx) + sy*cx
        CA      M_CY
        MP      M_TMP5
        TS      M_TMP6
        CA      M_SY
        MP      M_CX
        AD      M_TMP6
        TS      M_R02
        NOOP
        # R11 = cz*cx, R12 = -cz*sx
        CA      M_CZ
        MP      M_CX
        TS      M_R11
        CA      M_CZ
        MP      M_SX
        COM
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

        # 4. Save pre-update DP velocity for trapezoidal position integration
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

        # 5. Rotate PIPA pulses into Launch REFSMMAT & accumulate into NAV_VX/VY/VZ (1 HI = 1 m/s)
        # -- X_ref (Downrange) --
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
        TC      SCALE_PIPA_L
        DCA     M_DP1
        DAS     NAV_VX

        # -- Y_ref (Port) --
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
        TC      SCALE_PIPA_L
        DCA     M_DP1
        DAS     NAV_VY

        # -- Z_ref (Pad Up) --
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
        TC      SCALE_PIPA_L
        DCA     M_DP1
        DAS     NAV_VZ

LN_GEOM_START:
        # 6. Spherical Earth Radius, Unit Radial Up, Central Arc Angle & Exact Altitude
        #    Position HI is 512 m/LSB (full scale 2^23 m = 8,388,608 m).
        #    R_E_SC = 6,371,008.8 / 512 = 12,443.
        CA      NAV_RX
        TS      M_TMP0                  # x_sc (512 m/LSB)
        CA      NAV_RY
        TS      M_TMP1                  # y_sc (512 m/LSB)
        CA      NAV_RZ
        AD      N_RE_SC
        TS      M_TMP2                  # rz_e_sc = (z + R_E) / 512
        NOOP

        # r_sc = SQRT15(x_sc^2 + y_sc^2 + rz_e_sc^2)
        CA      M_TMP0
        MP      M_TMP0
        TS      M_TMP3
        CA      M_TMP1
        MP      M_TMP1
        AD      M_TMP3
        TS      M_TMP3
        CA      M_TMP2
        MP      M_TMP2
        AD      M_TMP3
        TC      SQRT15
        TS      M_TMP3                  # M_TMP3 = r_sc (~12,443..12,805)

        # Unit radial Up vector: RHAT_X/Y/Z = r_vec / r_sc
        CA      M_TMP0
        ZL
        DV      M_TMP3
        TS      RHAT_X
        CA      M_TMP1
        ZL
        DV      M_TMP3
        TS      RHAT_Y
        CA      M_TMP2
        ZL
        DV      M_TMP3
        TS      RHAT_Z

        # Central downrange arc angle PHI_CDU = ATAN2(RHAT_X, RHAT_Z)
        CA      RHAT_X
        TS      M_ARG0
        CA      RHAT_Z
        TS      M_ARG1
        TC      ATAN2
        TS      PHI_CDU

        # Exact spherical altitude H = (x^2 + y^2 + z^2)/(r + R_E) + z*(2*R_E/(r + R_E))
        # Accumulate R2_DP = x_sc^2 + y_sc^2 + z_sc^2 (28-bit)
        CA      ZERO
        TS      M_DP0
        TS      M_DP0 + 1
        CA      M_TMP0
        MP      M_TMP0
        DAS     M_DP0
        CA      M_TMP1
        MP      M_TMP1
        DAS     M_DP0
        CA      NAV_RZ
        MP      NAV_RZ
        DAS     M_DP0

        # R_AVG = (r_sc + R_E_SC) / 2 (~12,443..12,625)
        CA      M_TMP3
        TS      SR
        CA      SR
        AD      N_HALF_RE
        TS      M_TMP4                  # R_AVG (in erasable for DV!)

        # Term1_64 (in 64 m/LSB DP): (4 * R2_DP) / R_AVG
        DCA     M_DP0
        DDOUBL
        DDOUBL
        DV      M_TMP4                  # A = Term1_64_HI, L = remainder
        TS      M_DP1
        CA      L
        ZL
        DV      M_TMP4
        TS      M_DP1 + 1               # M_DP1 = Term1 in 64 m/LSB DP

        # Term2_64 = z_64_DP - z_64_HI * (R_AVG - R_E_SC) / R_AVG
        # z_64_DP = NAV_RZ * 8 (3x DDOUBL: 512 m / 64 m = 8)
        DCA     NAV_RZ
        DDOUBL
        DDOUBL
        DDOUBL
        DXCH    M_DP0                   # M_DP0 = z_64_DP
        CA      M_TMP4
        AD      NM_RE_SC                # R_AVG - R_E_SC (>= 0)
        BZMF    LN_ALT_SUM
        ZL
        DV      M_TMP4                  # A = (1 - ratio) in 2^14 (~0..0.015)
        MP      M_DP0                   # (A, L) = z_64_HI * (1 - ratio)
        COM
        TS      M_TMP5
        CA      L
        COM
        TS      M_TMP6
        CA      M_TMP5
        LXCH    M_TMP6
        DAS     M_DP0                   # M_DP0 = Term2_64_DP

LN_ALT_SUM:
        # H_64_DP = Term1_64_DP + Term2_64_DP
        DCA     M_DP1
        DAS     M_DP0
        # NAV_ALT_16 = H_64_DP * 4 (16 m/LSB, clamped >= 0)
        DCA     M_DP0
        DDOUBL
        DDOUBL
        BZMF    LN_ALT_ZERO
        TS      NAV_ALT_16
        NOOP
        TCF     LN_GRAV_START
LN_ALT_ZERO:
        CA      ZERO
        TS      NAV_ALT_16

LN_GRAV_START:
        # Compute local gravity GLOC_1024 = G0_EFF * (R_E_SC / r_sc)^2
        CA      N_RE_SC
        SU      M_TMP3
        BZMF    LN_G_RATIO
        CA      N_G0_1024               # r <= R_E -> surface gravity
        TS      GLOC_1024
        TCF     LN_CHK_PAD2
LN_G_RATIO:
        CA      N_RE_SC
        ZL
        DV      M_TMP3                  # ratio = R_E / r
        TS      M_TMP5
        MP      M_TMP5                  # ratio^2
        MP      N_G0_1024
        TS      GLOC_1024

LN_CHK_PAD2:
        # Skip gravity & position integration while clamped on pad
        READ    CHAN_MODE_FLAGS
        MASK    N_BIT5_HD
        BZF     LN_INT_GRAV
        TCF     LN_INERTIAL_VEL

LN_INT_GRAV:
        # 7. Integrate Earth Gravity (-g_local * r_hat * 0.2 s -> 3.2 LO per LSB)
        # -- X_ref --
        CA      GLOC_1024
        MP      RHAT_X
        COM
        TS      M_TMP5
        MP      N_K3
        DAS     NAV_VX
        CA      M_TMP5
        MP      N_K02
        TS      M_TMP6
        CA      ZERO
        LXCH    M_TMP6
        DAS     NAV_VX

        # -- Y_ref --
        CA      GLOC_1024
        MP      RHAT_Y
        COM
        TS      M_TMP5
        MP      N_K3
        DAS     NAV_VY
        CA      M_TMP5
        MP      N_K02
        TS      M_TMP6
        CA      ZERO
        LXCH    M_TMP6
        DAS     NAV_VY

        # -- Z_ref --
        CA      GLOC_1024
        MP      RHAT_Z
        COM
        TS      M_TMP5
        MP      N_K3
        DAS     NAV_VZ
        CA      M_TMP5
        MP      N_K02
        TS      M_TMP6
        CA      ZERO
        LXCH    M_TMP6
        DAS     NAV_VZ

        # 8. Rotating-Earth Coriolis (-2 * Omega x v) & Centrifugal (* 0.2 s into NAV_V LO)
        #    dVx = (+Vy*COR_Z - Vz*COR_Y) - 14
        CA      M_OLDVY
        MP      N_COR_Z
        TS      M_TMP5
        CA      M_OLDVZ
        MP      N_COR_Y
        COM
        AD      M_TMP5
        AD      NM_CENT_X
        TS      M_TMP6
        CA      ZERO
        LXCH    M_TMP6
        DAS     NAV_VX

        #    dVy = (+Vz*COR_X - Vx*COR_Z) - 44
        CA      M_OLDVZ
        MP      N_COR_X
        TS      M_TMP5
        CA      M_OLDVX
        MP      N_COR_Z
        COM
        AD      M_TMP5
        AD      NM_CENT_Y
        TS      M_TMP6
        CA      ZERO
        LXCH    M_TMP6
        DAS     NAV_VY

        #    dVz = (+Vx*COR_Y - Vy*COR_X) + 86 (Eotvos upward effect!)
        CA      M_OLDVX
        MP      N_COR_Y
        TS      M_TMP5
        CA      M_OLDVY
        MP      N_COR_X
        COM
        AD      M_TMP5
        AD      N_CENT_Z
        TS      M_TMP6
        CA      ZERO
        LXCH    M_TMP6
        DAS     NAV_VZ

        # 9. Trapezoidal Position Integration: NAV_R += (V_old + V_new) * 3.2 LO
        # -- NAV_RX --
        CA      M_OLDVX
        TC      ADD_POS_V
        DCA     M_DP1
        DAS     NAV_RX
        CA      NAV_VX
        TC      ADD_POS_V
        DCA     M_DP1
        DAS     NAV_RX
        # -- NAV_RY --
        CA      M_OLDVY
        TC      ADD_POS_V
        DCA     M_DP1
        DAS     NAV_RY
        CA      NAV_VY
        TC      ADD_POS_V
        DCA     M_DP1
        DAS     NAV_RY
        # -- NAV_RZ --
        CA      M_OLDVZ
        TC      ADD_POS_V
        DCA     M_DP1
        DAS     NAV_RZ
        CA      NAV_VZ
        TC      ADD_POS_V
        DCA     M_DP1
        DAS     NAV_RZ

LN_INERTIAL_VEL:
        # 10. Compute Inertial Velocity V_I = V_rel + Omega x r_ref (1 m/s LSB)
        #     (Omega x r)_x = (rz_e * 511 - ry * 293) / 16384
        CA      M_TMP2                  # rz_e_sc
        MP      N_OMY_512
        TS      M_TMP5
        CA      M_TMP1                  # y_sc
        MP      N_OMZ_512
        COM
        AD      M_TMP5
        AD      NAV_VX
        TS      M_VIX
        NOOP

        #     (Omega x r)_y = (rx * 293 - rz_e * 166) / 16384
        CA      M_TMP0                  # x_sc
        MP      N_OMZ_512
        TS      M_TMP5
        CA      M_TMP2                  # rz_e_sc
        MP      N_OMX_512
        COM
        AD      M_TMP5
        AD      NAV_VY
        TS      M_VIY
        NOOP

        #     (Omega x r)_z = (ry * 166 - rx * 511) / 16384
        CA      M_TMP1
        MP      N_OMX_512
        TS      M_TMP5
        CA      M_TMP0
        MP      N_OMY_512
        COM
        AD      M_TMP5
        AD      NAV_VZ
        TS      M_VIZ
        NOOP

        # Radial velocity NAV_VR = V_I . r_hat (1 m/s)
        CA      M_VIX
        MP      RHAT_X
        TS      M_TMP5
        CA      M_VIY
        MP      RHAT_Y
        AD      M_TMP5
        TS      M_TMP5
        CA      M_VIZ
        MP      RHAT_Z
        AD      M_TMP5
        TS      NAV_VR
        NOOP

        # Local downrange horizontal inertial speed NAV_VH = VI_X*RHAT_Z - VI_Z*RHAT_X
        CA      M_VIX
        MP      RHAT_Z
        TS      M_TMP5
        CA      M_VIZ
        MP      RHAT_X
        COM
        AD      M_TMP5
        TS      NAV_VH
        NOOP

        # Total inertial speed magnitude NAV_VI = SQRT15(VIX^2 + VIY^2 + VIZ^2) (1 m/s)
        CA      M_VIX
        MP      M_VIX
        TS      M_TMP5
        CA      M_VIY
        MP      M_VIY
        AD      M_TMP5
        TS      M_TMP5
        CA      M_VIZ
        MP      M_VIZ
        AD      M_TMP5
        TC      SQRT15
        TS      NAV_VI
        NOOP

        QXCH    M_RET2
        RETURN

# ---- Helper: Scale M_DP0 (PIPA pulses) by 958.464 LO/pulse -> M_DP1 (NAV_V DP) ----
SCALE_PIPA_L:
        CA      ZERO
        TS      M_DP1
        TS      M_DP1 + 1
        CA      M_DP0
        MP      N_PIPA_958              # (A, L) = HI * 958
        DAS     M_DP1
        CA      M_DP0
        MP      N_PIPA_FR               # A = HI * 0.464 LO
        TS      M_TMP7
        CA      ZERO
        LXCH    M_TMP7
        DAS     M_DP1
        CA      M_DP0 + 1
        MP      N_PIPA_958              # A = LO * 958 / 16384 LO
        TS      M_TMP7
        CA      ZERO
        LXCH    M_TMP7
        DAS     M_DP1
        RETURN

# ---- Helper: Convert SP velocity A (1 m/s) -> 3.2 * A in DP M_DP1 (for NAV_R) ----
ADD_POS_V:
        TS      M_TMP7
        CA      ZERO
        TS      M_DP1
        TS      M_DP1 + 1
        CA      M_TMP7
        MP      N_K3                    # (A, L) = 3 * V
        DAS     M_DP1
        CA      M_TMP7
        MP      N_K02                   # A = 0.2 * V (LO units)
        TS      M_TMP8
        CA      ZERO
        LXCH    M_TMP8
        DAS     M_DP1
        RETURN

# ---- Bank 04 Constants ----
N_RE_SC:        DEC     12443           # EARTH_RADIUS / 512 = 12,443.38
NM_RE_SC:       DEC     -12443
N_HALF_RE:      DEC     6222            # R_E_SC / 2
N_G0_1024:      DEC     10061           # Effective Earth g0 (with KSC J2) * 1024 = 9.825 m/s^2
N_K3:           DEC     3
N_K02:          DEC     3277            # 0.2 * 16384
N_K300:         DEC     300             # 0.2925 m/s^2 * 1024 = 299.52
NM_PZ_CAP:      DEC     -54
N_AT_MAX:       DEC     16200
N_PIPA_958:     DEC     958             # floor(0.0585 * 16384)
N_PIPA_FR:      DEC     7602            # 0.464 * 16384
N_COR_X:        DEC     2124            # 2 * Omega_x_ref * 0.2 * 16384
N_COR_Y:        DEC     6538            # 2 * Omega_y_ref * 0.2 * 16384
N_COR_Z:        DEC     3749            # 2 * Omega_z_ref * 0.2 * 16384
NM_CENT_X:      DEC     -14             # KSC centrifugal X_ref * 0.2 * 16384
NM_CENT_Y:      DEC     -44             # KSC centrifugal Y_ref * 0.2 * 16384
N_CENT_Z:       DEC     86              # KSC centrifugal Z_ref * 0.2 * 16384
N_OMX_512:      DEC     166             # Omega_x_ref * 512 * 16384
N_OMY_512:      DEC     511             # Omega_y_ref * 512 * 16384
N_OMZ_512:      DEC     293             # Omega_z_ref * 512 * 16384
N_BIT5_HD:      OCT     00040           # CHAN_MODE_FLAGS bit 5 (HOLD_DOWN_REL active-low)

# ==============================================================================
# BANK 05 (SWITCHED 0o2000..0o3777): LGUID (STAGING, PITCH PROGRAM & VACUUM IGM)
# ==============================================================================
        BANK    05
        SETLOC  2000

        ROUTINE LGUID
LGUID_ENTRY:
        QXCH    M_RET2                  # Save Bank 02 return address

        # 0. Check crew ENG_STOP discrete on Channel 0o30 bit 1 (active-low = 0)
        READ    CHAN_MODE_FLAGS
        TS      M_TMP9                  # Cache Channel 0o30 word
        MASK    G_BIT1_STOP
        BZF     LG_CREW_STOP
        TCF     LG_STAGE_SEQ

LG_CREW_STOP:
        CA      ZERO
        TS      ENG_IGN_FLG
        TS      THROT_CMD
        TCF     LG_EMIT_CH14

# ---- 1. Autonomous Saturn V Staging & Jettison Sequencer ----
LG_STAGE_SEQ:
        # Handle interstage staging coast countdown (if > 0, hold engines off)
        CA      COAST_TICKS
        BZMF    LG_STAGE_DISP
        AD      GM_ONE
        TS      COAST_TICKS
        CA      ZERO
        TS      ENG_IGN_FLG
        TS      THROT_CMD
        TCF     LG_EMIT_CH14

LG_STAGE_DISP:
        CA      ACTIVE_STAGE
        AD      GM_ONE
        BZF     LG_STG1_SEQ             # Stage 1 (S-IC)
        AD      GM_ONE
        BZF     LG_STG2_SEQ             # Stage 2 (S-II)
        AD      GM_ONE
        BZF     LG_STG3_SEQ             # Stage 3 (S-IVB)
        # Stage 4 (EARTH_ORBIT): engines off!
        CA      ZERO
        TS      ENG_IGN_FLG
        TS      THROT_CMD
        TS      TGO_SEC
        TCF     LG_EMIT_CH14

# -- Stage 1 (S-IC): Liftoff -> IECO (T+135.2 s) -> S-IC/S-II Sep (T+161.6 s) --
LG_STG1_SEQ:
        CA      G_ONE
        TS      ENG_IGN_FLG
        CA      G_THROT_FULL
        TS      THROT_CMD
        # Check S-IC IECO at MET >= 676 ticks (135.2 s)
        CA      MET_TICKS
        AD      GM_T_IECO
        BZMF    LG_STG1_CHK_SEP
        CA      G_ONE
        TS      CECO_FLG
LG_STG1_CHK_SEP:
        # Check IU/LVDC Stage 2 discrete on Channel 0o30 bit 7 (active-low = 0)
        CA      M_TMP9
        MASK    G_BIT7_S2
        BZF     LG_DO_S1_SEP
        # Stage S-IC -> S-II at MET >= 808 (161.6 s) OR burnout (MET >= 720 & M_PZ < 10)
        CA      MET_TICKS
        AD      GM_T_S1SEP
        BZMF    LG_STG1_BURN
        TCF     LG_DO_S1_SEP
LG_STG1_BURN:
        CA      MET_TICKS
        AD      GM_T_S1MIN
        BZMF    LG_EMIT_CH14
        CA      M_PZ
        AD      GM_PZ_SEP1
        BZMF    LG_DO_S1_SEP
        TCF     LG_EMIT_CH14
LG_DO_S1_SEP:
        CA      G_TWO
        TS      ACTIVE_STAGE
        CA      ZERO
        TS      CECO_FLG
        TS      STAGE_TICKS
        TS      ENG_IGN_FLG
        TS      THROT_CMD
        CA      G_COAST_S1              # 0.8 s (4 ticks) S-IC/S-II separation coast
        TS      COAST_TICKS
        TCF     LG_EMIT_CH14

# -- Stage 2 (S-II): Interstage (191.6 s) -> LES (197.9 s) -> CECO (460.6 s) -> Sep (547.6 s) --
LG_STG2_SEQ:
        CA      G_ONE
        TS      ENG_IGN_FLG
        CA      G_THROT_FULL
        TS      THROT_CMD
        # Interstage skirt jettison at MET >= 958 (191.6 s)
        CA      MET_TICKS
        AD      GM_T_INT
        BZMF    LG_STG2_CHK_LES
        CA      G_ONE
        TS      JETT_INT_FLG
LG_STG2_CHK_LES:
        # LES tower jettison at MET >= 990 (197.9 s)
        CA      MET_TICKS
        AD      GM_T_LES
        BZMF    LG_STG2_CHK_CECO
        CA      G_ONE
        TS      JETT_LES_FLG
LG_STG2_CHK_CECO:
        # S-II Center Engine Cutoff (CECO) at MET >= 2303 (460.6 s)
        CA      MET_TICKS
        AD      GM_T_CECO
        BZMF    LG_STG2_CHK_SEP
        CA      G_ONE
        TS      CECO_FLG
LG_STG2_CHK_SEP:
        # Check IU/LVDC Stage 3 discrete on Channel 0o30 bit 8 (active-low = 0)
        CA      M_TMP9
        MASK    G_BIT8_S4B
        BZF     LG_DO_S2_SEP
        # Stage S-II -> S-IVB at MET >= 2738 (547.6 s) OR S-II burnout (STAGE_TICKS >= 1600 & M_PZ < 8)
        CA      MET_TICKS
        AD      GM_T_S2SEP
        BZMF    LG_STG2_BURN
        TCF     LG_DO_S2_SEP
LG_STG2_BURN:
        CA      STAGE_TICKS
        AD      GM_STG2_MIN
        BZMF    LG_EMIT_CH14
        CA      M_PZ
        AD      GM_PZ_SEP2
        BZMF    LG_DO_S2_SEP
        TCF     LG_EMIT_CH14
LG_DO_S2_SEP:
        CA      G_THREE
        TS      ACTIVE_STAGE
        CA      G_ONE
        TS      JETT_INT_FLG
        TS      JETT_LES_FLG
        CA      ZERO
        TS      CECO_FLG
        TS      STAGE_TICKS
        TS      ENG_IGN_FLG
        TS      THROT_CMD
        CA      G_COAST_S2              # 1.0 s (5 ticks) S-II/S-IVB separation coast
        TS      COAST_TICKS
        TCF     LG_EMIT_CH14

# -- Stage 3 (S-IVB): Closed-Loop Orbital Insertion -> Automatic SECO-1 --
LG_STG3_SEQ:
        CA      G_ONE
        TS      ENG_IGN_FLG
        TS      JETT_INT_FLG
        TS      JETT_LES_FLG
        CA      G_THROT_FULL
        TS      THROT_CMD
        # Check IU/LVDC SECO-1 cutoff discrete on Channel 0o30 bit 9 (active-low = 0)
        CA      M_TMP9
        MASK    G_BIT9_SECO1
        BZF     LG_DO_SECO1
        # Compute target circular speed V_circ(H) = 7798 - (H - 185200) * 0.0006
        # In NAV_ALT_16 (16 m/LSB): dH_16 = NAV_ALT_16 - 11575; correction = dH_16 * 157 / 16384 (~0.0096 m/s per 16 m)
        CA      NAV_ALT_16
        AD      GM_HTGT_16
        MP      G_DVC_K
        COM
        AD      G_VCIRC_NOM             # V_circ_tgt (~7798 m/s at 185.2 km)
        TS      M_TMP0                  # Save target circular speed
        # Trigger SECO-1 once NAV_VH >= V_circ_tgt!
        CA      NAV_VH
        SU      M_TMP0
        BZMF    LG_EMIT_CH14            # Keep burning S-IVB J-2
LG_DO_SECO1:
        # SECO-1 ACHIEVED -> Stage 4 (EARTH_ORBIT)!
        CA      G_FOUR
        TS      ACTIVE_STAGE
        CA      ZERO
        TS      ENG_IGN_FLG
        TS      THROT_CMD
        TS      TGO_SEC

# ---- 2. Pack & Write Hardware Propulsion/Staging Channel 0o14 ----
LG_EMIT_CH14:
        CA      THROT_CMD
        MASK    G_THROT_FULL
        TS      M_TMP1
        CA      ENG_IGN_FLG
        BZF     LG_C14_CECO
        CA      G_BIT_IGN
        ADS     M_TMP1
LG_C14_CECO:
        CA      CECO_FLG
        BZF     LG_C14_STG
        CA      G_BIT_CECO
        ADS     M_TMP1
LG_C14_STG:
        CA      ACTIVE_STAGE
        AD      GM_ONE                  # 0, 1, 2, 3
        MP      G_SHL10                 # L = (stage - 1) << 10 (bits 11..10)
        LXCH    M_TMP2
        CA      M_TMP2
        ADS     M_TMP1
        CA      JETT_INT_FLG
        BZF     LG_C14_LES
        CA      G_BIT_JINT
        ADS     M_TMP1
LG_C14_LES:
        CA      JETT_LES_FLG
        BZF     LG_C14_WR
        CA      G_BIT_JLES
        ADS     M_TMP1
LG_C14_WR:
        CA      M_TMP1
        WRITE   CHAN_DPS_THROTTLE       # Hardware Saturn V Propulsion/Staging Discrete Channel!

# ---- 3. Compute Closed-Loop Guidance Attitude Commands (CDUX/Y/Z_CMD) ----
        # Check ControlMode bits 3..2 in Channel 0o30: 00 = PGNS_AUTO
        CA      M_TMP9
        MASK    G_MODE_MASK
        BZF     LG_AUTO_GUID
        # Non-AUTO (ATT_HOLD / P66_ROD): integrate crew RHC into CDU*_CMD
        CA      P_RHC
        MP      G_K1024                 # P_RHC / 16
        TS      M_TMP2
        CA      CDUZ_CMD
        MSU     ZERO
        AD      M_TMP2
        TC      TO_CDU2S
        TS      CDUZ_CMD
        NOOP
        CA      Q_RHC
        MP      G_K1024
        TS      M_TMP2
        CA      CDUY_CMD
        MSU     ZERO
        AD      M_TMP2
        TC      TO_CDU2S
        TS      CDUY_CMD
        NOOP
        CA      R_RHC
        MP      G_K1024
        TS      M_TMP2
        CA      CDUX_CMD
        MSU     ZERO
        AD      M_TMP2
        TC      TO_CDU2S
        TS      CDUX_CMD
        NOOP
        TCF     LG_DSKY_UPD

LG_AUTO_GUID:
        # -- Roll Program: after T+10.0 s (MET_TICKS >= 50), slew CDUZ_CMD smoothly -> 0 --
        CA      ROLL_DONE
        BZF     LG_CHK_ROLL
        CA      ZERO
        TS      CDUZ_CMD
        TCF     LG_PITCH_DISP
LG_CHK_ROLL:
        CA      MET_TICKS
        AD      GM_T_ROLL               # MET >= 50 (10.0 s)?
        BZMF    LG_PITCH_DISP           # Hold pad roll until T+10 s
        CA      CDUZ_CMD
        MSU     ZERO                    # Signed 1's-comp CDUZ_CMD (starts at -1638 = -18 deg)
        AD      G_ROLL_STEP             # +33 CDU / 0.2 s (+1.8 deg/s)
        BZMF    LG_ROLL_CONT
        # Reached or crossed 0 -> lock at 0 deg (72 deg azimuth aligned!)
        CA      ZERO
        TS      CDUZ_CMD
        CA      G_ONE
        TS      ROLL_DONE
        TCF     LG_PITCH_DISP
LG_ROLL_CONT:
        TC      TO_CDU2S
        TS      CDUZ_CMD
        NOOP

LG_PITCH_DISP:
        # Dispatch guidance mode by active stage
        CA      ACTIVE_STAGE
        AD      GM_ONE
        BZF     LG_STG1_GUID            # Stage 1: Atmospheric Pitch Program & Gravity Turn
        AD      GM_THREE
        BZF     LG_STG4_GUID            # Stage 4: Earth Parking Orbit Local Horizontal Hold
        TCF     LG_VAC_IGM              # Stage 2 & Stage 3: Closed-Loop Vacuum IGM!

# ---- Stage 1 Guidance: Vertical Rise -> Kickover -> Zero-AoA Gravity Turn (Max-Q) ----
LG_STG1_GUID:
        # Estimate rough TGO to SECO (~695 - MET_sec)
        CA      MET_TICKS
        MP      G_K02                   # A = MET_sec
        COM
        AD      G_T_SECO_NOM
        BZMF    LG_S1_TGOZ
        TS      TGO_SEC
        TCF     LG_S1_ATT
LG_S1_TGOZ:
        CA      ZERO
        TS      TGO_SEC
LG_S1_ATT:
        CA      ZERO
        TS      CDUX_CMD                # Zero yaw maneuver in dense atmosphere
        # T < 12.0 s (MET_TICKS < 60): straight vertical climb clearing 120 m LUT
        CA      MET_TICKS
        AD      GM_T_PITCH0
        BZMF    LG_S1_VERT
        # T = 12.0..25.0 s (MET_TICKS 60..125): gentle pitch kickover 0 -> 3.6 deg
        CA      MET_TICKS
        AD      GM_T_KICK_END
        BZMF    LG_S1_KICK
        # T >= 25.0 s: Authentic SA-506 S-IC pitch schedule with Max-Q AoA load-relief limiter!
        # Schedule:
        #   T = 25..135 s (MET 125..675): 3.6 deg + (MET - 125) * 8.4 CDU (~0.46 deg/s -> 54 deg)
        #   T = 135..162 s (MET 675..810): 54 deg + (MET - 675) * 3.5 CDU (~0.19 deg/s -> 59 deg)
        CA      MET_TICKS
        AD      GM_T_IECO
        BZMF    LG_S1_SCHED1
        # Segment 2 (T >= 135.2 s): 4945 + (MET - 676) * 4 CDU
        MP      G_SCH2_SLOPE            # L = (MET - 676) * 4
        LXCH    M_TMP2
        CA      M_TMP2
        AD      G_P_IECO                # + 4945 CDU (54.3 deg)
        TS      M_TMP2
        TCF     LG_S1_AOA_LIM
LG_S1_SCHED1:
        # Segment 1 (T = 25..135.2 s): 325 + (MET - 125) * 8.4 CDU (8 + 0.4)
        CA      MET_TICKS
        AD      GM_T_KICK_END           # dt_ticks in 0..551
        TS      M_TMP4
        MP      G_SCH1_SLOPE            # L = dt * 8
        LXCH    M_TMP2
        CA      M_TMP4
        MP      G_SCH1_FRAC             # A = dt * 0.4
        AD      M_TMP2
        AD      G_P_KICK                # + 325 CDU (3.57 deg)
        TS      M_TMP2

LG_S1_AOA_LIM:
        # Load-relief AoA limiter during high-Q flight (T = 40..120 s, MET 200..600):
        # Clamp commanded pitch within +/- 2.5 deg (+/- 228 CDU) of velocity angle ATAN2(NAV_VX, NAV_VZ)
        CA      MET_TICKS
        AD      GM_T_AOA_ON
        BZMF    LG_S1_CLAMP_P
        CA      MET_TICKS
        AD      GM_T_AOA_OFF
        BZMF    LG_S1_DO_AOA
        TCF     LG_S1_CLAMP_P
LG_S1_DO_AOA:
        CA      NAV_VX
        TS      M_ARG0
        CA      NAV_VZ
        TS      M_ARG1
        TC      ATAN2
        MSU     ZERO
        TS      M_TMP4                  # pitch_vel (signed 1's-comp CDU)
        # diff = clamp(pitch_sched - pitch_vel, -228, +228)
        CA      M_TMP2
        SU      M_TMP4
        TS      M_TMP5
        CA      G_AOA_LIM
        TS      M_ARG0
        CA      M_TMP5
        TC      CLAMP15
        AD      M_TMP4                  # pitch_vel + clamped_diff
        TS      M_TMP2

LG_S1_CLAMP_P:
        # Clamp S-IC pitch to [0, 62 deg] (5643 CDU)
        CA      M_TMP2
        BZMF    LG_S1_VERT
        TS      M_TMP3
        AD      GM_P_MAX_S1
        BZMF    LG_S1_SET_P
        CA      G_P_MAX_S1
        TCF     LG_S1_STORE
LG_S1_SET_P:
        CA      M_TMP3
LG_S1_STORE:
        TC      TO_CDU2S
        TS      CDUY_CMD
        NOOP
        TCF     LG_DSKY_UPD

LG_S1_VERT:
        CA      ZERO
        TS      CDUY_CMD
        TCF     LG_DSKY_UPD

LG_S1_KICK:
        # Gentle pitch kickover from T+12 s to T+25 s: (MET - 60) * 5 CDU (0..325 CDU = 0..3.57 deg)
        CA      MET_TICKS
        AD      GM_T_PITCH0
        MP      G_KICK_SLOPE            # L = (MET - 60) * 5
        LXCH    M_TMP3
        CA      M_TMP3
        TCF     LG_S1_STORE

# ---- Stage 4 Guidance: Local Horizontal Hold in Earth Parking Orbit ----
LG_STG4_GUID:
        CA      ZERO
        TS      CDUX_CMD
        TS      CDUZ_CMD
        CA      PHI_CDU
        MSU     ZERO
        AD      G_DEG90                 # Local horizontal = PHI + 90 deg
        TC      TO_CDU2S
        TS      CDUY_CMD
        NOOP
        TCF     LG_DSKY_UPD

# ---- Stage 2 & Stage 3 Guidance: Closed-Loop Vacuum Iterative Guidance Mode (IGM) ----
LG_VAC_IGM:
        # 1. Estimate remaining delta-V and TGO_SEC = clamp(dV_rem / a_eff, 1, 520)
        CA      G_VCIRC_NOM
        SU      NAV_VH
        BZMF    LG_IGM_DVZ
        TS      M_TMP0                  # dV_rem (m/s)
        TCF     LG_IGM_TGO
LG_IGM_DVZ:
        CA      ZERO
        TS      M_TMP0
LG_IGM_TGO:
        # Use a_eff = 10 m/s^2 in S-II, 7 m/s^2 in S-IVB (both live in erasable for DV)
        CA      ACTIVE_STAGE
        AD      GM_TWO
        BZF     LG_AEFF_S2
        CA      G_AEFF_S3               # 7 m/s^2
        TCF     LG_DIV_TGO
LG_AEFF_S2:
        CA      G_AEFF_S2               # 10 m/s^2
LG_DIV_TGO:
        TS      E_DIVTMP
        CA      ZERO
        LXCH    M_TMP0                  # (0, dV_rem) / a_eff
        DV      E_DIVTMP
        TS      TGO_SEC
        # Clamp effective guidance horizon E_TEFF = clamp(TGO_SEC, 30, 520) s
        AD      GM_TEFF_MIN
        BZMF    LG_TEFF_LO
        CA      TGO_SEC
        AD      GM_TEFF_MAX
        BZMF    LG_TEFF_OK
        CA      G_TEFF_MAX
        TS      E_TEFF
        TCF     LG_IGM_GEFF
LG_TEFF_LO:
        CA      G_TEFF_MIN
        TS      E_TEFF
        TCF     LG_IGM_GEFF
LG_TEFF_OK:
        CA      TGO_SEC
        TS      E_TEFF

LG_IGM_GEFF:
        # 2. Compute net centrifugal-reduced gravity g_eff = GLOC_1024 - (NAV_VH^2 / r)
        #    (NAV_VH^2 / 16384) * 2.5590 in 1024 LSB/(m/s^2)!
        CA      NAV_VH
        BZMF    LG_VH_Z
        MP      NAV_VH                  # A = VH^2 / 16384 (0..3715)
        TS      M_TMP1
        DOUBLE                          # 2 * v2
        TS      M_TMP2
        CA      M_TMP1
        MP      G_K0559                 # 0.5590 * v2
        AD      M_TMP2                  # a_cent_1024
        TS      M_TMP2
        CA      GLOC_1024
        SU      M_TMP2                  # g_eff_1024
        TS      M_TMP3                  # M_TMP3 = g_eff_1024
        TCF     LG_IGM_TERMA
LG_VH_Z:
        CA      GLOC_1024
        TS      M_TMP3

LG_IGM_TERMA:
        # 3. Term A: 6 * (H_tgt - H) / T_eff^2 (in 1024 LSB/(m/s^2))
        #    dH_16 = clamp(11575 - NAV_ALT_16, -8000, +8000)
        CA      G_HTGT_16
        SU      NAV_ALT_16
        TS      M_TMP4
        CA      G_DH_MAX
        TS      M_ARG0
        CA      M_TMP4
        TC      CLAMP15
        # q1 = (dH_16 * 32) / E_TEFF (|A| <= 16 < 30 <= E_TEFF => guaranteed overflow-free!)
        MP      G_K32
        DV      E_TEFF
        TS      M_TMP4                  # q1
        # Clamp |q1| <= 4 * E_TEFF so (q1 * 3072) / E_TEFF never overflows DV!
        CA      E_TEFF
        DOUBLE
        DOUBLE
        TS      M_ARG0
        CA      M_TMP4
        TC      CLAMP15
        MP      G_K3072                 # (A, L) = q1 * 3072
        DV      E_TEFF                  # A = Term A (1024 LSB/(m/s^2))
        TS      M_TMP4                  # M_TMP4 = Term A

        # 4. Term B: -4 * V_r / T_eff = -(V_r * 4096) / E_TEFF
        #    Clamp |V_r| <= 3 * E_TEFF so |V_r / 4| <= 0.75 * E_TEFF < E_TEFF!
        CA      E_TEFF
        DOUBLE
        AD      E_TEFF                  # 3 * E_TEFF
        TS      M_ARG0
        CA      NAV_VR
        TC      CLAMP15
        MP      G_K4096
        DV      E_TEFF
        COM                             # -4 * V_r / E_TEFF
        TS      M_TMP5                  # M_TMP5 = Term B

        # 5. Clamp net radial accel (TermA + TermB) to +/- 6.0 m/s^2 (+/- 6144)
        CA      M_TMP4
        TS      M_ARG0
        CA      M_TMP5
        TC      SAT_ADD
        TS      M_TMP4
        CA      G_AR_NET_MAX
        TS      M_ARG0
        CA      M_TMP4
        TC      CLAMP15
        # Add g_eff -> commanded radial thrust accel ACMD_R
        TS      M_ARG0
        CA      M_TMP3                  # g_eff
        TC      SAT_ADD
        TS      ACMD_R

        # 6. Determine thrust accel magnitude E_AT for sin(gamma) = ACMD_R / E_AT
        #    Use sensed AT_1024 when >= 4.0 m/s^2 (4096), else stage fallback (7 m/s^2)
        CA      AT_1024
        AD      GM_AT_MIN
        BZMF    LG_AT_FALLBACK
        CA      AT_1024
        TS      E_AT
        TCF     LG_IGM_PITCH
LG_AT_FALLBACK:
        CA      G_AT_FALLBACK           # 7.0 m/s^2 (7168)
        TS      E_AT

LG_IGM_PITCH:
        # Clamp |ACMD_R| <= 0.70 * E_AT so sin(gamma) stays in [-0.70, +0.70] (+/-44 deg)
        CA      E_AT
        MP      G_SIN_LIM               # 0.70 * E_AT
        TS      M_ARG0
        CA      ACMD_R
        TC      CLAMP15
        TS      ACMD_R
        # sin(gamma) = ACMD_R / E_AT -> gamma = ASIN15(sin_gamma)
        ZL
        DV      E_AT
        TS      M_ARG0
        TC      ASIN15
        MSU     ZERO                    # Signed 1's-comp gamma_thrust
        COM                             # -gamma_thrust
        AD      G_DEG90                 # pitch_local = 90 deg - gamma_thrust
        TS      M_TMP6
        CA      PHI_CDU
        MSU     ZERO
        AD      M_TMP6                  # CDUY_CMD = PHI_CDU + 90 deg - gamma_thrust
        TC      TO_CDU2S
        TS      CDUY_CMD
        NOOP

        # Approximate horizontal thrust accel ACMD_H = E_AT (for telemetry)
        CA      E_AT
        TS      ACMD_H

        # 7. Gentle Yaw Crossrange Velocity Damping: CDUX_CMD = clamp(NAV_VY * 2, -455, +455) (+/-5 deg)
        CA      NAV_VY
        DOUBLE
        TS      M_TMP6
        NOOP
        CA      G_YAW_MAX
        TS      M_ARG0
        CA      M_TMP6
        TC      CLAMP15
        TC      TO_CDU2S
        TS      CDUX_CMD
        NOOP

# ---- 4. Update DSKY V06 N62 Registers (R1 = Vi m/s, R2 = Hdot m/s, R3 = Alt 0.1 km) ----
LG_DSKY_UPD:
        CA      LAST_ALARM
        BZF     LG_NORM_DSKY
        TCF     LG_RET
LG_NORM_DSKY:
        CA      ZERO
        TS      DSKY_R1_OCT
        CA      NAV_VI
        TS      DSKY_R1                 # R1: Inertial speed Vi (m/s)
        CA      NAV_VR
        TS      DSKY_R2                 # R2: Altitude rate H_dot (m/s)
        # R3: Altitude in 0.1 km = NAV_ALT_16 * 16 / 100 = NAV_ALT_16 * 0.16 (2621 / 16384)
        CA      NAV_ALT_16
        MP      G_ALT_01KM
        TS      DSKY_R3                 # R3: Altitude (0.1 km, e.g., 01852 = 185.2 km)
LG_RET:
        QXCH    M_RET2
        RETURN

# ---- Bank 05 Constants ----
G_ONE:          DEC     1
GM_ONE:         DEC     -1
G_TWO:          DEC     2
GM_TWO:         DEC     -2
G_THREE:        DEC     3
GM_THREE:       DEC     -3
G_FOUR:         DEC     4
G_THROT_FULL:   OCT     00377           # 255 = 100% throttle
G_BIT_IGN:      OCT     00400           # Bit 8: ENG_IGN
G_BIT_CECO:     OCT     01000           # Bit 9: CENTER_CUTOFF
G_BIT_JINT:     OCT     10000           # Bit 12: JETT_INTERSTAGE
G_BIT_JLES:     OCT     20000           # Bit 13: JETT_LES
G_SHL10:        DEC     1024            # << 10 (in L after MP)
G_BIT1_STOP:    OCT     00002           # CHAN_MODE_FLAGS bit 1 (ENG_STOP)
G_MODE_MASK:    OCT     00014           # CHAN_MODE_FLAGS bits 3..2
G_BIT7_S2:      OCT     00200           # CHAN_MODE_FLAGS bit 7 (IU/LVDC STAGE_S2 active-low)
G_BIT8_S4B:     OCT     00400           # CHAN_MODE_FLAGS bit 8 (IU/LVDC STAGE_S4B active-low)
G_BIT9_SECO1:   OCT     01000           # CHAN_MODE_FLAGS bit 9 (IU/LVDC SECO1_CUTOFF active-low)
G_K1024:        DEC     1024
G_K02:          DEC     3277            # 0.2 * 16384
G_T_SECO_NOM:   DEC     695
GM_T_ROLL:      DEC     -50             # T+10.0 s roll program start
G_ROLL_STEP:    DEC     33              # +1.8 deg/s roll ramp (33 CDU / 0.2 s)
GM_T_PITCH0:    DEC     -60             # T+12.0 s pitch kickover start
GM_T_KICK_END:  DEC     -125            # T+25.0 s kickover end -> S-IC pitch schedule
GM_T_AOA_ON:    DEC     -200            # T+40.0 s enable Max-Q AoA load-relief limiter
GM_T_AOA_OFF:   DEC     -600            # T+120.0 s end Max-Q AoA limiter
G_KICK_SLOPE:   DEC     5               # 5 CDU per 0.2 s -> 3.57 deg at T+25 s
G_P_KICK:       DEC     325             # 3.57 deg base pitch at T+25 s
G_SCH1_SLOPE:   DEC     8               # 8.4 CDU/tick (~0.46 deg/s) through T+135 s
G_SCH1_FRAC:    DEC     6554            # 0.4 * 16384
G_P_IECO:       DEC     4945            # 54.3 deg pitch at T+135.2 s IECO
G_SCH2_SLOPE:   DEC     4               # 4 CDU/tick (~0.22 deg/s) T+135..162 s
G_AOA_LIM:      DEC     228             # +/- 2.5 deg Max-Q AoA load-relief band
G_P_MAX_S1:     DEC     5643            # 62 deg max S-IC pitch
GM_P_MAX_S1:    DEC     -5643
GM_T_IECO:      DEC     -676            # T+135.2 s S-IC IECO
GM_T_S1SEP:     DEC     -808            # T+161.6 s S-IC/S-II separation
GM_T_S1MIN:     DEC     -720            # T+144.0 s min time for accel-drop burnout
GM_PZ_SEP1:     DEC     -10             # < 10 pulses/tick (< 3 m/s^2) -> S-IC burnout
G_COAST_S1:     DEC     4               # 0.8 s staging coast
GM_T_INT:       DEC     -958            # T+191.6 s interstage jettison
GM_T_LES:       DEC     -990            # T+197.9 s LES tower jettison
GM_T_CECO:      DEC     -2303           # T+460.6 s S-II CECO
GM_T_S2SEP:     DEC     -2738           # T+547.6 s S-II/S-IVB separation
GM_STG2_MIN:    DEC     -1600           # Min S-II burn ticks before accel-drop staging
GM_PZ_SEP2:     DEC     -8              # < 8 pulses/tick (< 2.3 m/s^2) -> S-II burnout
G_COAST_S2:     DEC     5               # 1.0 s staging coast
G_HTGT_16:      DEC     11575           # 185,200 m / 16 m = 11,575 (100 nmi target orbit)
GM_HTGT_16:     DEC     -11575
G_VCIRC_NOM:    DEC     7798            # Circular orbital speed at 185.2 km (m/s)
G_DVC_K:        DEC     157             # dV_circ/dH * 16 * 16384
G_AEFF_S2:      DEC     10
G_AEFF_S3:      DEC     7
G_TEFF_MIN:     DEC     30
GM_TEFF_MIN:    DEC     -30
G_TEFF_MAX:     DEC     520
GM_TEFF_MAX:    DEC     -520
G_K0559:        DEC     9159            # 0.5590 * 16384
G_DH_MAX:       DEC     8000
G_K32:          DEC     32
G_K3072:        DEC     3072
G_K4096:        DEC     4096
G_AR_NET_MAX:   DEC     6144            # +/- 6.0 m/s^2
GM_AT_MIN:      DEC     -4096           # 4.0 m/s^2 min sensed accel
G_AT_FALLBACK:  DEC     7168            # 7.0 m/s^2 fallback
G_SIN_LIM:      DEC     11469           # 0.70 * 16384 (max +/-44 deg elevation)
G_DEG90:        OCT     20000           # 8192 = 90 deg
G_YAW_MAX:      DEC     455             # +/- 5.0 deg max yaw steering
G_ALT_01KM:     DEC     2621            # 0.16 * 16384

# ==============================================================================
# BANK 06 (SWITCHED 0o2000..0o3777): LDAPDAP (10 Hz LAUNCH TVC DIGITAL AUTOPILOT)
# ==============================================================================
        BANK    06
        SETLOC  2000

        ROUTINE LDAPDAP
LDAPDAP_ENTRY:
        QXCH    I_RET0                  # Save T5RUPT return address (ISR scratch only!)

        # Initialize previous CDU angles on very first 10 Hz tick
        CA      DAP_INIT_OK
        BZF     LD_FIRST_INIT
        TCF     LD_RUN
LD_FIRST_INIT:
        CA      CDUX
        TS      CDUX_PREV
        CA      CDUY
        TS      CDUY_PREV
        CA      CDUZ
        TS      CDUZ_PREV
        CA      L_ONE
        TS      DAP_INIT_OK
        TCF     LD_ZERO_OUT

LD_RUN:
        # 1. Sample 3-axis CDU rates (w = CDU - CDU_PREV) & wrapped errors (e = CDU_CMD - CDU)
        # -- Yaw (CDUX) --
        CA      CDUX
        MSU     CDUX_PREV
        TS      DAP_RATE_X
        CA      CDUX
        TS      CDUX_PREV
        CA      CDUX_CMD
        MSU     CDUX
        TS      DAP_ERR_X

        # -- Pitch (CDUY) --
        CA      CDUY
        MSU     CDUY_PREV
        TS      DAP_RATE_Y
        CA      CDUY
        TS      CDUY_PREV
        CA      CDUY_CMD
        MSU     CDUY
        TS      DAP_ERR_Y

        # -- Roll (CDUZ) --
        CA      CDUZ
        MSU     CDUZ_PREV
        TS      DAP_RATE_Z
        CA      CDUZ
        TS      CDUZ_PREV
        CA      CDUZ_CMD
        MSU     CDUZ
        TS      DAP_ERR_Z

        # 2. Check MANUAL_DIRECT mode (Channel 0o30 bits 3..2 == 0o14)
        READ    CHAN_MODE_FLAGS
        MASK    L_MODE_MASK
        AD      LM_MODE_MASK
        BZF     LD_MANUAL_DIR

        # 3. Pitch TVC Control Law: u_p = e_y / 16 - 1.25 * w_y + integral_trim_p
        #    (Positive gimbalPitch -> +Y pitch torque -> increases CDUY!)
        CA      DAP_ERR_Y
        TC      LD_CLAMP_ERR            # Clamp error to +/- 2048 (+/- 22.5 deg)
        TS      I_TMP0
        # Update pitch integral trim when engines are ignited (trims Max-Q aero asymmetry!)
        CA      ENG_IGN_FLG
        BZF     LD_P_PD
        # Integrate I_TMP0 / 64 into GIMB_P_ACC (clamped +/- 320 -> +/- 20 gimbal units = +/- 1.6 deg)
        CA      I_TMP0
        MP      L_K256                  # I_TMP0 / 64
        AD      GIMB_P_ACC
        TC      LD_CLAMP_ACC
        TS      GIMB_P_ACC
LD_P_PD:
        CA      I_TMP0
        MP      L_K1024                 # P term = e_y / 16
        TS      I_TMP1
        CA      DAP_RATE_Y
        TC      LD_CLAMP_RATE           # Clamp rate to +/- 256
        TS      I_TMP2
        MP      L_K4096                 # 0.25 * w_y
        AD      I_TMP2                  # 1.25 * w_y
        COM
        AD      I_TMP1                  # P - D
        TS      I_TMP1
        CA      GIMB_P_ACC
        MP      L_K1024                 # I term = GIMB_P_ACC / 16
        AD      I_TMP1
        TC      LD_CLAMP_63
        TS      GIMB_P_INT
        TS      DAP_FIRE_Y

        # 4. Yaw TVC Control Law: u_y = e_x / 16 - 1.25 * w_x + integral_trim_y
        #    (Positive gimbalYaw -> +X yaw torque -> increases CDUX!)
        CA      DAP_ERR_X
        TC      LD_CLAMP_ERR
        TS      I_TMP0
        CA      ENG_IGN_FLG
        BZF     LD_Y_PD
        CA      I_TMP0
        MP      L_K256
        AD      GIMB_Y_ACC
        TC      LD_CLAMP_ACC
        TS      GIMB_Y_ACC
LD_Y_PD:
        CA      I_TMP0
        MP      L_K1024                 # e_x / 16
        TS      I_TMP1
        CA      DAP_RATE_X
        TC      LD_CLAMP_RATE
        TS      I_TMP2
        MP      L_K4096                 # 0.25 * w_x
        AD      I_TMP2                  # 1.25 * w_x
        COM
        AD      I_TMP1
        TS      I_TMP1
        CA      GIMB_Y_ACC
        MP      L_K1024
        AD      I_TMP1
        TC      LD_CLAMP_63
        TS      GIMB_Y_INT
        TS      DAP_FIRE_X

        # 5. Roll Control Law: u_r = e_z / 32 - 0.5 * w_z
        #    (Positive rollTorqueCmd -> +Z roll torque -> increases CDUZ!)
        CA      DAP_ERR_Z
        TC      LD_CLAMP_ERR
        MP      L_K512                  # e_z / 32
        TS      I_TMP1
        CA      DAP_RATE_Z
        TC      LD_CLAMP_RATE
        TS      SR                      # 0.5 * w_z
        CS      SR
        AD      I_TMP1
        TC      LD_CLAMP_63
        TS      ROLL_CMD_INT
        TS      DAP_FIRE_Z
        TCF     LD_PACK_OUT

LD_MANUAL_DIR:
        # Direct manual TVC & roll deflection from RHC counters (-1024..+1024 -> -63..+63)
        # with light angular rate damping for crisp human handling
        CA      Q_RHC
        MP      L_K1024                 # Q_RHC / 16 -> -64..+64
        TS      I_TMP1
        CA      DAP_RATE_Y
        TC      LD_CLAMP_RATE
        TS      SR
        CS      SR
        AD      I_TMP1
        TC      LD_CLAMP_63
        TS      GIMB_P_INT
        TS      DAP_FIRE_Y

        CA      R_RHC
        MP      L_K1024
        TS      I_TMP1
        CA      DAP_RATE_X
        TC      LD_CLAMP_RATE
        TS      SR
        CS      SR
        AD      I_TMP1
        TC      LD_CLAMP_63
        TS      GIMB_Y_INT
        TS      DAP_FIRE_X

        CA      P_RHC
        MP      L_K1024
        TS      I_TMP1
        CA      DAP_RATE_Z
        TC      LD_CLAMP_RATE
        TS      SR
        CS      SR
        AD      I_TMP1
        TC      LD_CLAMP_63
        TS      ROLL_CMD_INT
        TS      DAP_FIRE_Z

LD_PACK_OUT:
        # Pack Pitch (bits 6..0) & Yaw (bits 13..7) in 7-bit 2's complement -> CHAN_GIMBAL_CMD (0o12)
        CA      GIMB_P_INT
        TC      LD_TO_7BIT
        TS      I_TMP0
        CA      GIMB_Y_INT
        TC      LD_TO_7BIT
        MP      L_SHL7                  # L = yaw7 << 7
        LXCH    I_TMP1
        CA      I_TMP1
        AD      I_TMP0
        WRITE   CHAN_GIMBAL_CMD         # Hardware TVC Pitch & Yaw Gimbal Channel (0o12)!

        # Pack Roll (bits 6..0) in 7-bit 2's complement -> CHAN_ROLLJETS (0o06)
        CA      ROLL_CMD_INT
        TC      LD_TO_7BIT
        WRITE   CHAN_ROLLJETS           # Hardware Roll Control Channel (0o06)!

        QXCH    I_RET0
        RETURN

LD_ZERO_OUT:
        CA      ZERO
        TS      GIMB_P_INT
        TS      GIMB_Y_INT
        TS      ROLL_CMD_INT
        TS      DAP_FIRE_X
        TS      DAP_FIRE_Y
        TS      DAP_FIRE_Z
        WRITE   CHAN_GIMBAL_CMD
        WRITE   CHAN_ROLLJETS
        QXCH    I_RET0
        RETURN

# ---- ISR-Safe Clamping & 7-Bit Packing Helpers ----
LD_CLAMP_ERR:
        TS      I_TMP5
        AD      LM_ERR_LIM
        BZMF    LCE_CHK_LO
        CA      L_ERR_LIM
        RETURN
LCE_CHK_LO:
        CA      I_TMP5
        AD      L_ERR_LIM
        BZMF    LCE_LO
        CA      I_TMP5
        RETURN
LCE_LO: CS      L_ERR_LIM
        RETURN

LD_CLAMP_RATE:
        TS      I_TMP5
        AD      LM_RATE_LIM
        BZMF    LCR_CHK_LO
        CA      L_RATE_LIM
        RETURN
LCR_CHK_LO:
        CA      I_TMP5
        AD      L_RATE_LIM
        BZMF    LCR_LO
        CA      I_TMP5
        RETURN
LCR_LO: CS      L_RATE_LIM
        RETURN

LD_CLAMP_ACC:
        TS      I_TMP5
        AD      LM_ACC_LIM
        BZMF    LCA_CHK_LO
        CA      L_ACC_LIM
        RETURN
LCA_CHK_LO:
        CA      I_TMP5
        AD      L_ACC_LIM
        BZMF    LCA_LO
        CA      I_TMP5
        RETURN
LCA_LO: CS      L_ACC_LIM
        RETURN

LD_CLAMP_63:
        TS      I_TMP5
        AD      LM_GIMB_63
        BZMF    LC6_CHK_LO
        CA      L_GIMB_63
        RETURN
LC6_CHK_LO:
        CA      I_TMP5
        AD      L_GIMB_63
        BZMF    LC6_LO
        CA      I_TMP5
        RETURN
LC6_LO: CS      L_GIMB_63
        RETURN

LD_TO_7BIT:
        BZMF    L7_NEG
        MASK    L_MASK7
        RETURN
L7_NEG: BZF     L7_ZERO
        AD      L_ONE                   # 1's comp -> 2's comp
        MASK    L_MASK7
        RETURN
L7_ZERO:
        CA      ZERO
        RETURN

L_ONE:          DEC     1
L_MODE_MASK:    OCT     00014
LM_MODE_MASK:   OCT     77763           # -0o14 in 1's comp
L_ERR_LIM:      DEC     2048            # +/- 22.5 deg
LM_ERR_LIM:     DEC     -2048
L_RATE_LIM:     DEC     256             # +/- 28 deg/s
LM_RATE_LIM:    DEC     -256
L_ACC_LIM:      DEC     320             # +/- 20 gimbal units integral trim (~1.6 deg)
LM_ACC_LIM:     DEC     -320
L_GIMB_63:      DEC     63
LM_GIMB_63:     DEC     -63
L_K256:         DEC     256             # / 64
L_K512:         DEC     512             # / 32
L_K1024:        DEC     1024            # / 16
L_K4096:        DEC     4096            # / 4
L_MASK7:        OCT     00177
L_SHL7:         DEC     128

# ==============================================================================
# BANK 07 (SWITCHED 0o2000..0o3777): DSKYMON (T4RUPT) & KEYPROC (KEYRUPT1)
# ==============================================================================
        BANK    07
        SETLOC  2000

        ROUTINE DSKYMON
DSKYMON_ENTRY:
        QXCH    I_RET0

        # 1. PROG (Relay 11)
        CA      PROG_ID
        TC      DEC_2DIG
        CA      Y_REL11
        TC      EMIT_2CODE

        # 2. VERB (Relay 10)
        CA      DSKY_VERB
        TC      DEC_2DIG
        CA      Y_REL10
        TC      EMIT_2CODE

        # 3. NOUN (Relay 09)
        CA      DSKY_NOUN
        TC      DEC_2DIG
        CA      Y_REL09
        TC      EMIT_2CODE

        # 4. Register R1 (Relays 8, 7, 6)
        CA      DSKY_R1_OCT
        BZF     DM_R1_DEC
        CA      DSKY_R1
        TC      OCT_5DIG
        TCF     DM_R1_EMIT
DM_R1_DEC:
        CA      DSKY_R1
        TC      DEC_5DIG
DM_R1_EMIT:
        CA      Y_REL08
        AD      I_D0
        WRITE   CHAN_DSKY_OUT
        CA      I_D1
        MP      Y_SHL5
        LXCH    I_TMP0
        CA      Y_REL07
        AD      I_TMP0
        AD      I_D2
        TS      I_TMP0
        CA      I_SIGN
        BZMF    DM_R1P_NO
        CA      Y_SIGNBIT
        ADS     I_TMP0
DM_R1P_NO:
        CA      I_TMP0
        WRITE   CHAN_DSKY_OUT
        CA      I_D3
        MP      Y_SHL5
        LXCH    I_TMP0
        CA      Y_REL06
        AD      I_TMP0
        AD      I_D4
        TS      I_TMP0
        CA      I_SIGN
        BZMF    DM_R1M_CHK
        TCF     DM_R1M_WR
DM_R1M_CHK:
        BZF     DM_R1M_WR
        CA      Y_SIGNBIT
        ADS     I_TMP0
DM_R1M_WR:
        CA      I_TMP0
        WRITE   CHAN_DSKY_OUT

        # 5. Register R2 (Relays 5, 4, plus D4 carried into Relay 3)
        CA      DSKY_R2
        TC      DEC_5DIG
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
        CA      I_D4
        TS      I_TMP6

        # 6. Register R3 (Relays 3, 2, 1)
        CA      DSKY_R3
        TC      DEC_5DIG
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
        CA      I_D3
        MP      Y_SHL5
        LXCH    I_TMP0
        CA      Y_REL01
        AD      I_TMP0
        AD      I_D4
        WRITE   CHAN_DSKY_OUT

        # 7. Caution & Status Lamps
        TC      DSKY_LAMPS_SUB
        QXCH    I_RET0
        RETURN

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
        QXCH    I_RET0
        RETURN

DSKY_LAMPS_SUB:
        CA      Y_REL12
        TS      I_TMP0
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

        # Channel 0o11 (DSALMOUT): COMP_ACTY, KEY_REL, VN_FLASH, OPR_ERR, RESTART
        CA      ZERO
        TS      I_TMP0
        CA      SERV_CNT
        MASK    Y_ONE
        BZF     DM_CA_OFF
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

DEC_2DIG:
        TS      I_TMP2
        CA      ZERO
        LXCH    I_TMP2
        DV      E_TEN
        TS      I_TMP3
        LXCH    I_TMP4
        INDEX   I_TMP3
        CA      DIGIT_TBL
        TS      I_D0
        INDEX   I_TMP4
        CA      DIGIT_TBL
        TS      I_D1
        RETURN

DEC_5DIG:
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
        CA      ZERO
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
        TS      I_TMP2
        LXCH    I_TMP3
        INDEX   I_TMP3
        CA      DIGIT_TBL
        TS      I_D0
        RETURN

OCT_5DIG:
        TS      I_TMP2
        CA      ZERO
        TS      I_SIGN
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
        TS      I_TMP2
        LXCH    I_TMP3
        INDEX   I_TMP3
        CA      DIGIT_TBL
        TS      I_D0
        RETURN

# ---- KEYPROC: Authentic Block II Keypad Decoder (KEYRUPT1) ----
        ROUTINE KEYPROC
KEYPROC_ENTRY:
        QXCH    I_RET0
        READ    CHAN_DSKY_IN
        MASK    Y_LO5_MASK
        TS      I_TMP0

        AD      YM_KEY_REL
        BZF     KP_CLEAR_ALM
        CA      I_TMP0
        AD      YM_KEY_RSET
        BZF     KP_CLEAR_ALM
        CA      I_TMP0
        AD      YM_KEY_CLR
        BZF     KP_CLR
        CA      I_TMP0
        AD      YM_KEY_VERB
        BZF     KP_VERB
        CA      I_TMP0
        AD      YM_KEY_NOUN
        BZF     KP_NOUN
        CA      I_TMP0
        AD      YM_KEY_ENTR
        BZF     KP_ENTR
        CA      I_TMP0
        AD      YM_KEY_ZERO
        BZF     KP_DIG_ZERO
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
        TS      KEY_MODE
        CA      ZERO
        TS      KEY_BUF
        TS      KEY_CNT
        TS      DSKY_OPRERR
        TCF     KP_REFRESH

KP_NOUN:
        CA      Y_TWO
        TS      KEY_MODE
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
        BZMF    KP_DONE
        TS      I_TMP1
KP_PUSH_DIG:
        CA      KEY_MODE
        BZF     KP_DONE
        CA      KEY_CNT
        AD      YM_TWO
        BZMF    KP_CHK_FULL
        TCF     KP_TOO_MANY
KP_CHK_FULL:
        BZF     KP_TOO_MANY
        CA      KEY_BUF
        MP      Y_TEN
        LXCH    I_TMP2
        CA      I_TMP2
        AD      I_TMP1
        TS      KEY_BUF
        INCR    KEY_CNT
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
        CA      KEY_MODE
        BZF     KP_DONE
        CA      KEY_MODE
        AD      YM_THREE
        BZF     KP_COMMIT_PROG
        CA      KEY_MODE
        AD      YM_TWO
        BZF     KP_COMMIT_VN
        CA      DSKY_VERB
        AD      YM_V37
        BZF     KP_START_V37
        TCF     KP_COMMIT_VN

KP_START_V37:
        CA      Y_THREE
        TS      KEY_MODE
        CA      ZERO
        TS      KEY_BUF
        TS      KEY_CNT
        CA      Y_ONE
        TS      DSKY_FLASH
        TCF     KP_REFRESH

KP_COMMIT_PROG:
        CA      KEY_BUF
        AD      YM_P11
        BZF     KP_SET_PROG
        CA      KEY_BUF
        AD      YM_P15
        BZF     KP_SET_PROG
        CA      Y_ONE
        TS      DSKY_OPRERR
        CA      ZERO
        TS      KEY_MODE
        TS      DSKY_FLASH
        TCF     KP_REFRESH

KP_SET_PROG:
        CA      KEY_BUF
        TS      PROG_ID
        CA      ZERO
        TS      KEY_MODE
        TS      DSKY_FLASH
        TS      DSKY_OPRERR
        CA      DISP_VERB
        TS      DSKY_VERB
        CA      DISP_NOUN
        TS      DSKY_NOUN
        TCF     KP_REFRESH

KP_COMMIT_VN:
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

KP_REFRESH:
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
        CA      I_RET0
        TS      I_RET1
        TC      DSKY_LAMPS_SUB
        CA      I_RET1
        TS      I_RET0
KP_DONE:
        QXCH    I_RET0
        RETURN

Y_ONE:          DEC     1
YM_ONE:         DEC     -1
Y_TWO:          DEC     2
YM_TWO:         DEC     -2
Y_THREE:        DEC     3
YM_THREE:       DEC     -3
YM_NINE:        DEC     -9
Y_TEN:          DEC     10
YM_V37:         DEC     -37
YM_P11:         DEC     -11
YM_P15:         DEC     -15
Y_SHL5:         DEC     32
Y_SIGNBIT:      OCT     02000
Y_LO5_MASK:     OCT     00037
Y_BIT4:         OCT     00020
Y_REL01:        OCT     04000
Y_REL02:        OCT     10000
Y_REL03:        OCT     14000
Y_REL04:        OCT     20000
Y_REL05:        OCT     24000
Y_REL06:        OCT     30000
Y_REL07:        OCT     34000
Y_REL08:        OCT     40000
Y_REL09:        OCT     44000
Y_REL10:        OCT     50000
Y_REL11:        OCT     54000
Y_REL12:        OCT     60000
Y_R12_GLOCK:    OCT     00200
Y_R12_PROG:     OCT     00400
Y_R12_RST:      OCT     01000
Y_C11_COMP:     OCT     00002
Y_C11_KREL:     OCT     00020
Y_C11_FLASH:    OCT     00040
Y_C11_OPR:      OCT     00100
Y_C11_RST:      OCT     00200
YM_KEY_ZERO:    DEC     -16
YM_KEY_VERB:    DEC     -17
YM_KEY_RSET:    DEC     -18
YM_KEY_REL:     DEC     -25
YM_KEY_ENTR:    DEC     -28
YM_KEY_CLR:     DEC     -30
YM_KEY_NOUN:    DEC     -31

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
`;

let cachedColossusRom: AgcRomImage | null = null;

/**
 * Assemble and return the clean-room Block II `COLOSSUS-249-PERILUNE` Launch ROM image
 * (cached after first assembly for instant preset resets & worker startups).
 */
export function buildColossusLaunchRom(): AgcRomImage {
  if (!cachedColossusRom) {
    cachedColossusRom = assembleAgc(COLOSSUS_LAUNCH_SOURCE, {
      name: "COLOSSUS-249-PERILUNE",
      version: "1.0.0",
    });
  }
  return cachedColossusRom;
}
