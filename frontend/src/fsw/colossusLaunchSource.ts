/**
 * Saturn V launch programs of the Command Module Computer's ROM (`COLOSSUS-249`): `P11` Earth
 * Orbit Insertion Monitor, with the guidance and TVC autopilot that can fly the booster as a
 * backup to the LVDC. Written in real Block II `.agc` assembly.
 *
 * This is a module of the ROM, not a ROM: `colossusCislunarSource.ts` holds the executive,
 * interrupts, display and keyboard routines, and the programs from injection on, and assembles
 * both together. The executive runs these routines while `P11` is selected.
 *
 * Bank map:
 * - Fixed-fixed bank `0o03` from `0o6200`: `MATHLIB` trigonometry (`SINCOS`, `SQRT15`, `ATAN2`,
 *   `ASIN15`, `CLAMP15`, `SAT_ADD`, `TO_CDU2S`) and its tables.
 * - Switched bank `0o20`: `LNAVINT`, 5 Hz inertial navigation from the PIPAs and CDUs.
 * - Switched bank `0o21`: `LGUID`, 5 Hz staging sequencer, S-IC pitch program and vacuum
 *   guidance, Channel `0o14` output and the `N62` display.
 * - Switched bank `0o22`: `LDAPDAP`, 10 Hz launch TVC autopilot.
 * - Erasable `0o0600`..`0o0717`.
 *
 * Navigation runs on the platform's axes: X along the flight azimuth, Y to port, Z up at the pad,
 * all fixed in space from the moment of launch.
 */

import { toAgc15, toAgc15Frac, toAgcDP } from "../agc";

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

/** Launch TVC DAP phase-plane display law constants (read-only telemetry metadata). */
export const LAUNCH_DAP_LAW = {
  DEADBAND_DEG: 0.25,
  RATE_LIMIT_DPS: 6.0,
  SWITCH_LINEAR_SEC: 0.9,
  SWITCH_QUAD_SEC2_PER_DEG: 0.05,
} as const;

/** Erasable cells only the launch programs use. The rest are shared with the whole ROM. */
export const LAUNCH_ONLY_ERASABLE = {
  NAV_RX: 0o0600, // Position on platform axes, from the pad at launch (DP, 512 m/HI)
  NAV_RY: 0o0602,
  NAV_RZ: 0o0604,
  NAV_VX: 0o0606, // Inertial velocity on platform axes (DP, 1 m/s/HI)
  NAV_VY: 0o0610,
  NAV_VZ: 0o0612,
  NAV_ALT_16: 0o0614, // Spherical altitude (16 m/LSB)
  NAV_VI: 0o0615, // Inertial speed (1 m/s)
  NAV_VR: 0o0616, // Altitude rate (1 m/s)
  NAV_VH: 0o0617, // Horizontal inertial speed (1 m/s)
  RHAT_X: 0o0620, // Unit vector up here (x 2^14)
  RHAT_Y: 0o0621,
  RHAT_Z: 0o0622,
  PHI_CDU: 0o0623, // Arc flown from the pad (CDU 2's comp)
  GLOC_1024: 0o0624, // Local gravity (1024 LSB/(m/s^2))
  AT_1024: 0o0625, // Sensed axial acceleration (1024 LSB/(m/s^2))
  ACTIVE_STAGE: 0o0626, // 1=S-IC, 2=S-II, 3=S-IVB, 4=parking orbit
  MET_TICKS: 0o0627, // Time since launch (0.2 s)
  STAGE_TICKS: 0o0630, // Time in this stage (0.2 s)
  COAST_TICKS: 0o0631, // Staging coast left (0.2 s)
  LV_IGN_FLG: 0o0632, // 1 = booster engines commanded on
  CECO_FLG: 0o0633,
  JETT_INT_FLG: 0o0634,
  JETT_LES_FLG: 0o0635,
  THROT_CMD: 0o0636,
  ACMD_R: 0o0637, // Commanded radial acceleration (1024 LSB/(m/s^2))
  ACMD_H: 0o0640, // Commanded horizontal acceleration
  ROLL_DONE: 0o0641, // 1 = roll program finished
  ROLL_CMD_INT: 0o0642, // Roll command (-63..+63)
  PAD_VX: 0o0643, // Pad's velocity with the turning Earth, on platform axes (1 m/s): launch data
  PAD_VY: 0o0644,
  LIFTOFF: 0o0645, // 1 = hold-down released, for the rest of the flight
  LV_SKIP: 0o0646, // Every other 10 Hz SERVICER pass runs the launch programs
  M_RET2: 0o0647, // Scratch from here on, main thread only
  M_SIN: 0o0650,
  M_COS: 0o0651,
  M_TMP4: 0o0652,
  M_TMP5: 0o0653,
  M_TMP6: 0o0654,
  M_TMP7: 0o0655,
  M_TMP8: 0o0656,
  M_TMP9: 0o0657,
  M_R00: 0o0660,
  M_R01: 0o0661,
  M_R02: 0o0662,
  M_R10: 0o0663,
  M_R11: 0o0664,
  M_R12: 0o0665,
  M_R20: 0o0666,
  M_R21: 0o0667,
  M_R22: 0o0670,
  M_SX: 0o0671,
  M_CX: 0o0672,
  M_SY: 0o0673,
  M_CY: 0o0674,
  M_SZ: 0o0675,
  M_CZ: 0o0676,
  M_DP0: 0o0677,
  M_DP1: 0o0701,
  M_OLDVX: 0o0703,
  M_OLDVY: 0o0704,
  M_OLDVZ: 0o0705,
  ML_T0: 0o0706,
  ML_T1: 0o0707,
  ML_T2: 0o0710,
  ML_T3: 0o0711,
  ML_T4: 0o0712,
  ML_T5: 0o0713,
  ML_T6: 0o0714,
  ML_T7: 0o0715,
  E_TEFF: 0o0716,
  E_AT: 0o0717,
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
  return Object.entries(LAUNCH_ONLY_ERASABLE)
    .map(([name, addr]) => `${name.padEnd(14, " ")} EQUALS  0o${addr.toString(8).padStart(4, "0")}`)
    .join("\n");
}

/** Launch programs, assembled after the rest of the ROM. */
export const COLOSSUS_LAUNCH_SOURCE: string = `
${generateLaunchErasableEquates()}

# ==============================================================================
# BANK 03 (FIXED-FIXED), CONTINUED: TRIGONOMETRY
# ==============================================================================
        BANK    03
        SETLOC  6200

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
# BANK 20 (SWITCHED 0o2000..0o3777): LNAVINT (5 Hz LAUNCH NAVIGATION INTEGRATOR)
# ==============================================================================
        BANK    20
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
        TS      M_TMP9                  # Yaw
        CA      CDUY
        TS      M_DP1                   # Pitch
        CA      CDUZ
        TS      M_DP1 + 1               # Roll
        RELINT

        # Advance onboard mission & stage elapsed timers (5 Hz = 0.2 s/tick)
        INCR    MET_TICKS
        INCR    STAGE_TICKS

        # Remember liftoff for the rest of the flight
        READ    CHAN_MODE_FLAGS
        MASK    N_BIT5_HD
        BZF     LN_LIFTOFF
        TCF     LN_AXIAL
LN_LIFTOFF:
        CA      N_ONE
        TS      LIFTOFF
LN_AXIAL:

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
        # Save the velocity for trapezoidal position integration
        CA      NAV_VX
        TS      M_OLDVX
        CA      NAV_VY
        TS      M_OLDVY
        CA      NAV_VZ
        TS      M_OLDVZ
        # Held down, the vehicle turns with the Earth: what the PIPAs feel is the pad
        CA      LIFTOFF
        BZF     LN_ON_PAD
        TCF     LN_IN_FLIGHT
LN_ON_PAD:
        TS      MET_TICKS
        TS      STAGE_TICKS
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

        # 3. Body to platform = R_y(pitch) * R_x(yaw) * R_z(roll):
        #    X (downrange): [  cp*cz + sp*sx*sz,  -cp*sz + sp*sx*cz,  sp*cx ]
        #    Y (port):      [  cx*sz,              cx*cz,            -sx    ]
        #    Z (up at pad): [ -sp*cz + cp*sx*sz,   sp*sz + cp*sx*cz,  cp*cx ]
        CA      M_SX
        MP      M_SZ
        TS      M_TMP4                  # sx*sz
        CA      M_SX
        MP      M_CZ
        TS      M_TMP5                  # sx*cz
        # R00, R01, R02
        CA      M_CY
        MP      M_CZ
        TS      M_TMP6
        CA      M_SY
        MP      M_TMP4
        AD      M_TMP6
        TS      M_R00
        NOOP
        CA      M_CY
        MP      M_SZ
        COM
        TS      M_TMP6
        CA      M_SY
        MP      M_TMP5
        AD      M_TMP6
        TS      M_R01
        NOOP
        CA      M_SY
        MP      M_CX
        TS      M_R02
        # R10, R11, R12
        CA      M_CX
        MP      M_SZ
        TS      M_R10
        CA      M_CX
        MP      M_CZ
        TS      M_R11
        CS      M_SX
        TS      M_R12
        # R20, R21, R22
        CA      M_SY
        MP      M_CZ
        COM
        TS      M_TMP6
        CA      M_CY
        MP      M_TMP4
        AD      M_TMP6
        TS      M_R20
        NOOP
        CA      M_SY
        MP      M_SZ
        TS      M_TMP6
        CA      M_CY
        MP      M_TMP5
        AD      M_TMP6
        TS      M_R21
        NOOP
        CA      M_CY
        MP      M_CX
        TS      M_R22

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
        # Held down, the pad carries the vehicle along: no gravity, and the pad's own velocity
        CA      LIFTOFF
        BZF     LN_INT_POS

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

LN_INT_POS:
        # 8. Trapezoidal Position Integration: NAV_R += (V_old + V_new) * 3.2 LO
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

        # 9. Speeds along and across the local vertical
        # Radial speed NAV_VR = V . up (1 m/s)
        CA      NAV_VX
        MP      RHAT_X
        TS      M_TMP5
        CA      NAV_VY
        MP      RHAT_Y
        AD      M_TMP5
        TS      M_TMP5
        CA      NAV_VZ
        MP      RHAT_Z
        AD      M_TMP5
        TS      NAV_VR
        NOOP

        # Horizontal speed NAV_VH = VX*RHAT_Z - VZ*RHAT_X
        CA      NAV_VX
        MP      RHAT_Z
        TS      M_TMP5
        CA      NAV_VZ
        MP      RHAT_X
        COM
        AD      M_TMP5
        TS      NAV_VH
        NOOP

        # Speed NAV_VI = SQRT15(VX^2 + VY^2 + VZ^2) (1 m/s)
        CA      NAV_VX
        MP      NAV_VX
        TS      M_TMP5
        CA      NAV_VY
        MP      NAV_VY
        AD      M_TMP5
        TS      M_TMP5
        CA      NAV_VZ
        MP      NAV_VZ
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

# ---- Bank 20 constants ----
N_RE_SC:        DEC     12443           # EARTH_RADIUS / 512 = 12,443.38
NM_RE_SC:       DEC     -12443
N_HALF_RE:      DEC     6222            # R_E_SC / 2
N_G0_1024:      DEC     10061           # Effective Earth g0 (with KSC J2) * 1024 = 9.825 m/s^2
N_ONE:          DEC     1
N_K3:           DEC     3
N_K02:          DEC     3277            # 0.2 * 16384
N_K300:         DEC     300             # 0.2925 m/s^2 * 1024 = 299.52
NM_PZ_CAP:      DEC     -54
N_AT_MAX:       DEC     16200
N_PIPA_958:     DEC     958             # floor(0.0585 * 16384)
N_PIPA_FR:      DEC     7602            # 0.464 * 16384
N_BIT5_HD:      OCT     00040           # CHAN_MODE_FLAGS bit 5 (HOLD_DOWN_REL active-low)

# ==============================================================================
# BANK 21 (SWITCHED 0o2000..0o3777): LGUID (STAGING, PITCH PROGRAM & VACUUM IGM)
# ==============================================================================
        BANK    21
        SETLOC  2000

        ROUTINE LGUID
LGUID_ENTRY:
        QXCH    M_RET2                  # Save Bank 02 return address

        # 0. Check crew ENG_STOP discrete on Channel 0o30 bit 1 (active-low = 0)
        READ    CHAN_MODE_FLAGS
        TS      M_TMP9                  # Cache Channel 0o30 word
        MASK    LV_BIT1_STOP
        BZF     LG_CREW_STOP
        TCF     LG_STAGE_SEQ

LG_CREW_STOP:
        CA      ZERO
        TS      LV_IGN_FLG
        TS      THROT_CMD
        TCF     LG_EMIT_CH14

# ---- 1. Autonomous Saturn V Staging & Jettison Sequencer ----
LG_STAGE_SEQ:
        # Handle interstage staging coast countdown (if > 0, hold engines off)
        CA      COAST_TICKS
        BZMF    LG_STAGE_DISP
        AD      LVM_ONE
        TS      COAST_TICKS
        CA      ZERO
        TS      LV_IGN_FLG
        TS      THROT_CMD
        TCF     LG_EMIT_CH14

LG_STAGE_DISP:
        CA      ACTIVE_STAGE
        AD      LVM_ONE
        BZF     LG_STG1_SEQ             # Stage 1 (S-IC)
        AD      LVM_ONE
        BZF     LG_STG2_SEQ             # Stage 2 (S-II)
        AD      LVM_ONE
        BZF     LG_STG3_SEQ             # Stage 3 (S-IVB)
        # Stage 4 (EARTH_ORBIT): engines off!
        CA      ZERO
        TS      LV_IGN_FLG
        TS      THROT_CMD
        TS      TGO_SEC
        TCF     LG_EMIT_CH14

# -- Stage 1 (S-IC): Liftoff -> IECO (T+135.2 s) -> S-IC/S-II Sep (T+161.6 s) --
LG_STG1_SEQ:
        # On the pad, wait for the clock to reach liftoff time
        CA      LIFTOFF
        BZF     LG_CHK_CLOCK
        TCF     LG_STG1_ON
LG_CHK_CLOCK:
        CA      TIME1
        BZMF    LG_CREW_STOP
LG_STG1_ON:
        CA      LV_ONE
        TS      LV_IGN_FLG
        CA      LV_THROT_FULL
        TS      THROT_CMD
        # Check S-IC IECO at MET >= 676 ticks (135.2 s)
        CA      MET_TICKS
        AD      LVM_T_IECO
        BZMF    LG_STG1_CHK_SEP
        CA      LV_ONE
        TS      CECO_FLG
LG_STG1_CHK_SEP:
        # Check IU/LVDC Stage 2 discrete on Channel 0o30 bit 7 (active-low = 0)
        CA      M_TMP9
        MASK    LV_BIT7_S2
        BZF     LG_DO_S1_SEP
        # Stage S-IC -> S-II at MET >= 808 (161.6 s) OR burnout (MET >= 720 & M_PZ < 10)
        CA      MET_TICKS
        AD      LVM_T_S1SEP
        BZMF    LG_STG1_BURN
        TCF     LG_DO_S1_SEP
LG_STG1_BURN:
        CA      MET_TICKS
        AD      LVM_T_S1MIN
        BZMF    LG_EMIT_CH14
        CA      M_PZ
        AD      LVM_PZ_SEP1
        BZMF    LG_DO_S1_SEP
        TCF     LG_EMIT_CH14
LG_DO_S1_SEP:
        CA      LV_TWO
        TS      ACTIVE_STAGE
        CA      ZERO
        TS      CECO_FLG
        TS      STAGE_TICKS
        TS      LV_IGN_FLG
        TS      THROT_CMD
        CA      LV_COAST_S1              # 0.8 s (4 ticks) S-IC/S-II separation coast
        TS      COAST_TICKS
        TCF     LG_EMIT_CH14

# -- Stage 2 (S-II): Interstage (191.6 s) -> LES (197.9 s) -> CECO (460.6 s) -> Sep (547.6 s) --
LG_STG2_SEQ:
        CA      LV_ONE
        TS      LV_IGN_FLG
        CA      LV_THROT_FULL
        TS      THROT_CMD
        # Interstage skirt jettison at MET >= 958 (191.6 s)
        CA      MET_TICKS
        AD      LVM_T_INT
        BZMF    LG_STG2_CHK_LES
        CA      LV_ONE
        TS      JETT_INT_FLG
LG_STG2_CHK_LES:
        # LES tower jettison at MET >= 990 (197.9 s)
        CA      MET_TICKS
        AD      LVM_T_LES
        BZMF    LG_STG2_CHK_CECO
        CA      LV_ONE
        TS      JETT_LES_FLG
LG_STG2_CHK_CECO:
        # S-II Center Engine Cutoff (CECO) at MET >= 2303 (460.6 s)
        CA      MET_TICKS
        AD      LVM_T_CECO
        BZMF    LG_STG2_CHK_SEP
        CA      LV_ONE
        TS      CECO_FLG
LG_STG2_CHK_SEP:
        # Check IU/LVDC Stage 3 discrete on Channel 0o30 bit 8 (active-low = 0)
        CA      M_TMP9
        MASK    LV_BIT8_S4B
        BZF     LG_DO_S2_SEP
        # Stage S-II -> S-IVB at MET >= 2738 (547.6 s) OR S-II burnout (STAGE_TICKS >= 1600 & M_PZ < 8)
        CA      MET_TICKS
        AD      LVM_T_S2SEP
        BZMF    LG_STG2_BURN
        TCF     LG_DO_S2_SEP
LG_STG2_BURN:
        CA      STAGE_TICKS
        AD      LVM_STG2_MIN
        BZMF    LG_EMIT_CH14
        CA      M_PZ
        AD      LVM_PZ_SEP2
        BZMF    LG_DO_S2_SEP
        TCF     LG_EMIT_CH14
LG_DO_S2_SEP:
        CA      LV_THREE
        TS      ACTIVE_STAGE
        CA      LV_ONE
        TS      JETT_INT_FLG
        TS      JETT_LES_FLG
        CA      ZERO
        TS      CECO_FLG
        TS      STAGE_TICKS
        TS      LV_IGN_FLG
        TS      THROT_CMD
        CA      LV_COAST_S2              # 1.0 s (5 ticks) S-II/S-IVB separation coast
        TS      COAST_TICKS
        TCF     LG_EMIT_CH14

# -- Stage 3 (S-IVB): Closed-Loop Orbital Insertion -> Automatic SECO-1 --
LG_STG3_SEQ:
        CA      LV_ONE
        TS      LV_IGN_FLG
        TS      JETT_INT_FLG
        TS      JETT_LES_FLG
        CA      LV_THROT_FULL
        TS      THROT_CMD
        # Check IU/LVDC SECO-1 cutoff discrete on Channel 0o30 bit 9 (active-low = 0)
        CA      M_TMP9
        MASK    LV_BIT9_SECO1
        BZF     LG_DO_SECO1
        # Compute target circular speed V_circ(H) = 7798 - (H - 185200) * 0.0006
        # In NAV_ALT_16 (16 m/LSB): dH_16 = NAV_ALT_16 - 11575; correction = dH_16 * 157 / 16384 (~0.0096 m/s per 16 m)
        CA      NAV_ALT_16
        AD      LVM_HTGT_16
        MP      LV_DVC_K
        COM
        AD      LV_VCIRC_NOM             # V_circ_tgt (~7798 m/s at 185.2 km)
        TS      M_TMP0                  # Save target circular speed
        # Trigger SECO-1 once NAV_VH >= V_circ_tgt!
        CA      NAV_VH
        SU      M_TMP0
        BZMF    LG_EMIT_CH14            # Keep burning S-IVB J-2
LG_DO_SECO1:
        # SECO-1 ACHIEVED -> Stage 4 (EARTH_ORBIT)!
        CA      LV_FOUR
        TS      ACTIVE_STAGE
        CA      ZERO
        TS      LV_IGN_FLG
        TS      THROT_CMD
        TS      TGO_SEC

# ---- 2. Pack & Write Hardware Propulsion/Staging Channel 0o14 ----
LG_EMIT_CH14:
        CA      THROT_CMD
        MASK    LV_THROT_FULL
        TS      M_TMP1
        CA      LV_IGN_FLG
        BZF     LG_C14_CECO
        CA      LV_BIT_IGN
        ADS     M_TMP1
LG_C14_CECO:
        CA      CECO_FLG
        BZF     LG_C14_STG
        CA      LV_BIT_CECO
        ADS     M_TMP1
LG_C14_STG:
        CA      ACTIVE_STAGE
        AD      LVM_ONE                  # 0, 1, 2, 3
        MP      LV_SHL10                 # L = (stage - 1) << 10 (bits 11..10)
        LXCH    M_TMP2
        CA      M_TMP2
        ADS     M_TMP1
        CA      JETT_INT_FLG
        BZF     LG_C14_LES
        CA      LV_BIT_JINT
        ADS     M_TMP1
LG_C14_LES:
        CA      JETT_LES_FLG
        BZF     LG_C14_WR
        CA      LV_BIT_JLES
        ADS     M_TMP1
LG_C14_WR:
        CA      M_TMP1
        WRITE   CHAN_DPS_THROTTLE       # Hardware Saturn V Propulsion/Staging Discrete Channel!

# ---- 3. Compute Closed-Loop Guidance Attitude Commands (CDUX/Y/Z_CMD) ----
        # Check ControlMode bits 3..2 in Channel 0o30: 00 = PGNS_AUTO
        CA      M_TMP9
        MASK    LV_MODE_MASK
        BZF     LG_AUTO_GUID
        # Non-AUTO (ATT_HOLD / P66_ROD): integrate crew RHC into CDU*_CMD
        CA      P_RHC
        MP      LV_K1024                 # P_RHC / 16
        TS      M_TMP2
        CA      CDUZ_CMD
        MSU     ZERO
        AD      M_TMP2
        TC      TO_CDU2S
        TS      CDUZ_CMD
        NOOP
        CA      Q_RHC
        MP      LV_K1024
        TS      M_TMP2
        CA      CDUY_CMD
        MSU     ZERO
        AD      M_TMP2
        TC      TO_CDU2S
        TS      CDUY_CMD
        NOOP
        CA      R_RHC
        MP      LV_K1024
        TS      M_TMP2
        CA      CDUX_CMD
        MSU     ZERO
        AD      M_TMP2
        TC      TO_CDU2S
        TS      CDUX_CMD
        NOOP
        TCF     LG_DSKY_UPD

LG_AUTO_GUID:
        # Until liftoff, hold whatever roll the vehicle stands at on the pad
        CA      LIFTOFF
        BZF     LG_PAD_ROLL
        TCF     LG_ROLL_PROG
LG_PAD_ROLL:
        CA      CDUZ
        TS      CDUZ_CMD
LG_ROLL_PROG:
        # -- Roll Program: after T+10.0 s (MET_TICKS >= 50), slew CDUZ_CMD smoothly -> 0 --
        CA      ROLL_DONE
        BZF     LG_CHK_ROLL
        CA      ZERO
        TS      CDUZ_CMD
        TCF     LG_PITCH_DISP
LG_CHK_ROLL:
        CA      MET_TICKS
        AD      LVM_T_ROLL               # MET >= 50 (10.0 s)?
        BZMF    LG_PITCH_DISP           # Hold pad roll until T+10 s
        CA      CDUZ_CMD
        MSU     ZERO                    # Signed 1's-comp CDUZ_CMD (about -18 deg at the pad)
        AD      LV_ROLL_STEP             # +33 CDU / 0.2 s (+1.8 deg/s)
        BZMF    LG_ROLL_CONT
        # Reached or crossed 0 -> lock at 0 deg (on the flight azimuth)
        CA      ZERO
        TS      CDUZ_CMD
        CA      LV_ONE
        TS      ROLL_DONE
        TCF     LG_PITCH_DISP
LG_ROLL_CONT:
        TC      TO_CDU2S
        TS      CDUZ_CMD
        NOOP

LG_PITCH_DISP:
        # Dispatch guidance mode by active stage
        CA      ACTIVE_STAGE
        AD      LVM_ONE
        BZF     LG_STG1_GUID            # Stage 1: Atmospheric Pitch Program & Gravity Turn
        AD      LVM_THREE
        BZF     LG_STG4_GUID            # Stage 4: Earth Parking Orbit Local Horizontal Hold
        TCF     LG_VAC_IGM              # Stage 2 & Stage 3: Closed-Loop Vacuum IGM!

# ---- Stage 1 Guidance: Vertical Rise -> Kickover -> Zero-AoA Gravity Turn (Max-Q) ----
LG_STG1_GUID:
        # Estimate rough TGO to SECO (~695 - MET_sec)
        CA      MET_TICKS
        MP      LV_K02                   # A = MET_sec
        COM
        AD      LV_T_SECO_NOM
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
        AD      LVM_T_PITCH0
        BZMF    LG_S1_VERT
        # T = 12.0..25.0 s (MET_TICKS 60..125): gentle pitch kickover 0 -> 3.6 deg
        CA      MET_TICKS
        AD      LVM_T_KICK_END
        BZMF    LG_S1_KICK
        # T >= 25.0 s: Authentic SA-506 S-IC pitch schedule with Max-Q AoA load-relief limiter!
        # Schedule:
        #   T = 25..135 s (MET 125..675): 3.6 deg + (MET - 125) * 8.4 CDU (~0.46 deg/s -> 54 deg)
        #   T = 135..162 s (MET 675..810): 54 deg + (MET - 675) * 3.5 CDU (~0.19 deg/s -> 59 deg)
        CA      MET_TICKS
        AD      LVM_T_IECO
        BZMF    LG_S1_SCHED1
        # Segment 2 (T >= 135.2 s): 4945 + (MET - 676) * 4 CDU
        MP      LV_SCH2_SLOPE            # L = (MET - 676) * 4
        LXCH    M_TMP2
        CA      M_TMP2
        AD      LV_P_IECO                # + 4945 CDU (54.3 deg)
        TS      M_TMP2
        TCF     LG_S1_AOA_LIM
LG_S1_SCHED1:
        # Segment 1 (T = 25..135.2 s): 325 + (MET - 125) * 8.4 CDU (8 + 0.4)
        CA      MET_TICKS
        AD      LVM_T_KICK_END           # dt_ticks in 0..551
        TS      M_TMP4
        MP      LV_SCH1_SLOPE            # L = dt * 8
        LXCH    M_TMP2
        CA      M_TMP4
        MP      LV_SCH1_FRAC             # A = dt * 0.4
        AD      M_TMP2
        AD      LV_P_KICK                # + 325 CDU (3.57 deg)
        TS      M_TMP2

LG_S1_AOA_LIM:
        # Load-relief AoA limiter during high-Q flight (T = 40..120 s, MET 200..600):
        # Clamp commanded pitch within +/- 2.5 deg (+/- 228 CDU) of velocity angle ATAN2(NAV_VX, NAV_VZ)
        CA      MET_TICKS
        AD      LVM_T_AOA_ON
        BZMF    LG_S1_CLAMP_P
        CA      MET_TICKS
        AD      LVM_T_AOA_OFF
        BZMF    LG_S1_DO_AOA
        TCF     LG_S1_CLAMP_P
LG_S1_DO_AOA:
        # The air moves with the Earth, so take the pad's velocity off
        CA      NAV_VX
        SU      PAD_VX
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
        CA      LV_AOA_LIM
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
        AD      LVM_P_MAX_S1
        BZMF    LG_S1_SET_P
        CA      LV_P_MAX_S1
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
        AD      LVM_T_PITCH0
        MP      LV_KICK_SLOPE            # L = (MET - 60) * 5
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
        AD      LV_DEG90                 # Local horizontal = PHI + 90 deg
        TC      TO_CDU2S
        TS      CDUY_CMD
        NOOP
        TCF     LG_DSKY_UPD

# ---- Stage 2 & Stage 3 Guidance: Closed-Loop Vacuum Iterative Guidance Mode (IGM) ----
LG_VAC_IGM:
        # 1. Estimate remaining delta-V and TGO_SEC = clamp(dV_rem / a_eff, 1, 520)
        CA      LV_VCIRC_NOM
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
        AD      LVM_TWO
        BZF     LG_AEFF_S2
        CA      LV_AEFF_S3               # 7 m/s^2
        TCF     LG_DIV_TGO
LG_AEFF_S2:
        CA      LV_AEFF_S2               # 10 m/s^2
LG_DIV_TGO:
        TS      E_DIVTMP
        CA      ZERO
        LXCH    M_TMP0                  # (0, dV_rem) / a_eff
        DV      E_DIVTMP
        TS      TGO_SEC
        # Clamp effective guidance horizon E_TEFF = clamp(TGO_SEC, 30, 520) s
        AD      LVM_TEFF_MIN
        BZMF    LG_TEFF_LO
        CA      TGO_SEC
        AD      LVM_TEFF_MAX
        BZMF    LG_TEFF_OK
        CA      LV_TEFF_MAX
        TS      E_TEFF
        TCF     LG_IGM_GEFF
LG_TEFF_LO:
        CA      LV_TEFF_MIN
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
        MP      LV_K0559                 # 0.5590 * v2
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
        CA      LV_HTGT_16
        SU      NAV_ALT_16
        TS      M_TMP4
        CA      LV_DH_MAX
        TS      M_ARG0
        CA      M_TMP4
        TC      CLAMP15
        # q1 = (dH_16 * 32) / E_TEFF (|A| <= 16 < 30 <= E_TEFF => guaranteed overflow-free!)
        MP      LV_K32
        DV      E_TEFF
        TS      M_TMP4                  # q1
        # Clamp |q1| <= 4 * E_TEFF so (q1 * 3072) / E_TEFF never overflows DV!
        CA      E_TEFF
        DOUBLE
        DOUBLE
        TS      M_ARG0
        CA      M_TMP4
        TC      CLAMP15
        MP      LV_K3072                 # (A, L) = q1 * 3072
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
        MP      LV_K4096
        DV      E_TEFF
        COM                             # -4 * V_r / E_TEFF
        TS      M_TMP5                  # M_TMP5 = Term B

        # 5. Clamp net radial accel (TermA + TermB) to +/- 6.0 m/s^2 (+/- 6144)
        CA      M_TMP4
        TS      M_ARG0
        CA      M_TMP5
        TC      SAT_ADD
        TS      M_TMP4
        CA      LV_AR_NET_MAX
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
        AD      LVM_AT_MIN
        BZMF    LG_AT_FALLBACK
        CA      AT_1024
        TS      E_AT
        TCF     LG_IGM_PITCH
LG_AT_FALLBACK:
        CA      LV_AT_FALLBACK           # 7.0 m/s^2 (7168)
        TS      E_AT

LG_IGM_PITCH:
        # Clamp |ACMD_R| <= 0.70 * E_AT so sin(gamma) stays in [-0.70, +0.70] (+/-44 deg)
        CA      E_AT
        MP      LV_SIN_LIM               # 0.70 * E_AT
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
        AD      LV_DEG90                 # pitch_local = 90 deg - gamma_thrust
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
        CA      LV_YAW_MAX
        TS      M_ARG0
        CA      M_TMP6
        TC      CLAMP15
        TC      TO_CDU2S
        TS      CDUX_CMD
        NOOP

# ---- 4. Update DSKY V06 N62 Registers (R1 = Vi m/s, R2 = Hdot m/s, R3 = Alt 0.1 km) ----
LG_DSKY_UPD:
        CA      KEY_MODE
        AD      LVM_FOUR
        BZF     LG_RET                  # Leave the registers to the crew during a V25 load
        CA      DISP_NOUN
        AD      LVM_N62
        BZF     LG_CHK_ALM
        TCF     LG_RET
LG_CHK_ALM:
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
        MP      LV_ALT_01KM
        TS      DSKY_R3                 # R3: Altitude (0.1 km, e.g., 01852 = 185.2 km)
LG_RET:
        QXCH    M_RET2
        RETURN

# ---- Bank 21 constants ----
LV_ONE:          DEC     1
LVM_ONE:         DEC     -1
LV_TWO:          DEC     2
LVM_TWO:         DEC     -2
LV_THREE:        DEC     3
LVM_THREE:       DEC     -3
LV_FOUR:         DEC     4
LV_THROT_FULL:   OCT     00377           # 255 = 100% throttle
LV_BIT_IGN:      OCT     00400           # Bit 8: ENG_IGN
LV_BIT_CECO:     OCT     01000           # Bit 9: CENTER_CUTOFF
LV_BIT_JINT:     OCT     10000           # Bit 12: JETT_INTERSTAGE
LV_BIT_JLES:     OCT     20000           # Bit 13: JETT_LES
LV_SHL10:        DEC     1024            # << 10 (in L after MP)
LVM_FOUR:       DEC     -4
LVM_N62:        DEC     -62
LV_BIT1_STOP:    OCT     00002           # CHAN_MODE_FLAGS bit 1 (ENG_STOP)
LV_MODE_MASK:    OCT     00014           # CHAN_MODE_FLAGS bits 3..2
LV_BIT7_S2:      OCT     00200           # CHAN_MODE_FLAGS bit 7 (IU/LVDC STAGE_S2 active-low)
LV_BIT8_S4B:     OCT     00400           # CHAN_MODE_FLAGS bit 8 (IU/LVDC STAGE_S4B active-low)
LV_BIT9_SECO1:   OCT     01000           # CHAN_MODE_FLAGS bit 9 (IU/LVDC SECO1_CUTOFF active-low)
LV_K1024:        DEC     1024
LV_K02:          DEC     3277            # 0.2 * 16384
LV_T_SECO_NOM:   DEC     695
LVM_T_ROLL:      DEC     -50             # T+10.0 s roll program start
LV_ROLL_STEP:    DEC     33              # +1.8 deg/s roll ramp (33 CDU / 0.2 s)
LVM_T_PITCH0:    DEC     -60             # T+12.0 s pitch kickover start
LVM_T_KICK_END:  DEC     -125            # T+25.0 s kickover end -> S-IC pitch schedule
LVM_T_AOA_ON:    DEC     -200            # T+40.0 s enable Max-Q AoA load-relief limiter
LVM_T_AOA_OFF:   DEC     -600            # T+120.0 s end Max-Q AoA limiter
LV_KICK_SLOPE:   DEC     5               # 5 CDU per 0.2 s -> 3.57 deg at T+25 s
LV_P_KICK:       DEC     325             # 3.57 deg base pitch at T+25 s
LV_SCH1_SLOPE:   DEC     8               # 8.4 CDU/tick (~0.46 deg/s) through T+135 s
LV_SCH1_FRAC:    DEC     6554            # 0.4 * 16384
LV_P_IECO:       DEC     4945            # 54.3 deg pitch at T+135.2 s IECO
LV_SCH2_SLOPE:   DEC     4               # 4 CDU/tick (~0.22 deg/s) T+135..162 s
LV_AOA_LIM:      DEC     228             # +/- 2.5 deg Max-Q AoA load-relief band
LV_P_MAX_S1:     DEC     5643            # 62 deg max S-IC pitch
LVM_P_MAX_S1:    DEC     -5643
LVM_T_IECO:      DEC     -676            # T+135.2 s S-IC IECO
LVM_T_S1SEP:     DEC     -808            # T+161.6 s S-IC/S-II separation
LVM_T_S1MIN:     DEC     -720            # T+144.0 s min time for accel-drop burnout
LVM_PZ_SEP1:     DEC     -10             # < 10 pulses/tick (< 3 m/s^2) -> S-IC burnout
LV_COAST_S1:     DEC     4               # 0.8 s staging coast
LVM_T_INT:       DEC     -958            # T+191.6 s interstage jettison
LVM_T_LES:       DEC     -990            # T+197.9 s LES tower jettison
LVM_T_CECO:      DEC     -2303           # T+460.6 s S-II CECO
LVM_T_S2SEP:     DEC     -2738           # T+547.6 s S-II/S-IVB separation
LVM_STG2_MIN:    DEC     -1600           # Min S-II burn ticks before accel-drop staging
LVM_PZ_SEP2:     DEC     -8              # < 8 pulses/tick (< 2.3 m/s^2) -> S-II burnout
LV_COAST_S2:     DEC     5               # 1.0 s staging coast
LV_HTGT_16:      DEC     11575           # 185,200 m / 16 m = 11,575 (100 nmi target orbit)
LVM_HTGT_16:     DEC     -11575
LV_VCIRC_NOM:    DEC     7798            # Circular orbital speed at 185.2 km (m/s)
LV_DVC_K:        DEC     157             # dV_circ/dH * 16 * 16384
LV_AEFF_S2:      DEC     10
LV_AEFF_S3:      DEC     7
LV_TEFF_MIN:     DEC     30
LVM_TEFF_MIN:    DEC     -30
LV_TEFF_MAX:     DEC     520
LVM_TEFF_MAX:    DEC     -520
LV_K0559:        DEC     9159            # 0.5590 * 16384
LV_DH_MAX:       DEC     8000
LV_K32:          DEC     32
LV_K3072:        DEC     3072
LV_K4096:        DEC     4096
LV_AR_NET_MAX:   DEC     6144            # +/- 6.0 m/s^2
LVM_AT_MIN:      DEC     -4096           # 4.0 m/s^2 min sensed accel
LV_AT_FALLBACK:  DEC     7168            # 7.0 m/s^2 fallback
LV_SIN_LIM:      DEC     11469           # 0.70 * 16384 (max +/-44 deg elevation)
LV_DEG90:        OCT     20000           # 8192 = 90 deg
LV_YAW_MAX:      DEC     455             # +/- 5.0 deg max yaw steering
LV_ALT_01KM:     DEC     2621            # 0.16 * 16384

# ==============================================================================
# BANK 22 (SWITCHED 0o2000..0o3777): LDAPDAP (10 Hz LAUNCH TVC DIGITAL AUTOPILOT)
# ==============================================================================
        BANK    22
        SETLOC  2000

        ROUTINE LDAPDAP
LDAPDAP_ENTRY:
        QXCH    I_RET0                  # Save T5RUPT return address (ISR scratch only!)

        # Initialize previous CDU angles on very first 10 Hz tick
        CA      ACTIVE_STAGE
        AD      LM_FOUR
        BZF     LT_ZERO_OUT             # In orbit the booster is the instrument unit's
        CA      DAP_INIT_OK
        BZF     LT_FIRST_INIT
        TCF     LT_RUN
LT_FIRST_INIT:
        CA      CDUX
        TS      CDUX_PREV
        CA      CDUY
        TS      CDUY_PREV
        CA      CDUZ
        TS      CDUZ_PREV
        CA      L_ONE
        TS      DAP_INIT_OK
        TCF     LT_ZERO_OUT

LT_RUN:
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
        BZF     LT_MANUAL_DIR

        # 3. Pitch TVC Control Law: u_p = e_y / 16 - 1.25 * w_y + integral_trim_p
        #    (Positive gimbalPitch -> +Y pitch torque -> increases CDUY!)
        CA      DAP_ERR_Y
        TC      LT_CLAMP_ERR            # Clamp error to +/- 2048 (+/- 22.5 deg)
        TS      I_TMP0
        # Update pitch integral trim when engines are ignited (trims Max-Q aero asymmetry!)
        CA      LV_IGN_FLG
        BZF     LT_P_PD
        # Integrate I_TMP0 / 64 into GIMB_P_ACC (clamped +/- 320 -> +/- 20 gimbal units = +/- 1.6 deg)
        CA      I_TMP0
        MP      L_K256                  # I_TMP0 / 64
        AD      GIMB_P_ACC
        TC      LT_CLAMP_ACC
        TS      GIMB_P_ACC
LT_P_PD:
        CA      I_TMP0
        MP      L_K1024                 # P term = e_y / 16
        TS      I_TMP1
        CA      DAP_RATE_Y
        TC      LT_CLAMP_RATE           # Clamp rate to +/- 256
        TS      I_TMP2
        MP      L_K4096                 # 0.25 * w_y
        AD      I_TMP2                  # 1.25 * w_y
        COM
        AD      I_TMP1                  # P - D
        TS      I_TMP1
        CA      GIMB_P_ACC
        MP      L_K1024                 # I term = GIMB_P_ACC / 16
        AD      I_TMP1
        TC      LT_CLAMP_63
        TS      GIMB_P_INT
        TS      DAP_FIRE_Y

        # 4. Yaw TVC Control Law: u_y = e_x / 16 - 1.25 * w_x + integral_trim_y
        #    (Positive gimbalYaw -> +X yaw torque -> increases CDUX!)
        CA      DAP_ERR_X
        TC      LT_CLAMP_ERR
        TS      I_TMP0
        CA      LV_IGN_FLG
        BZF     LT_Y_PD
        CA      I_TMP0
        MP      L_K256
        AD      GIMB_Y_ACC
        TC      LT_CLAMP_ACC
        TS      GIMB_Y_ACC
LT_Y_PD:
        CA      I_TMP0
        MP      L_K1024                 # e_x / 16
        TS      I_TMP1
        CA      DAP_RATE_X
        TC      LT_CLAMP_RATE
        TS      I_TMP2
        MP      L_K4096                 # 0.25 * w_x
        AD      I_TMP2                  # 1.25 * w_x
        COM
        AD      I_TMP1
        TS      I_TMP1
        CA      GIMB_Y_ACC
        MP      L_K1024
        AD      I_TMP1
        TC      LT_CLAMP_63
        TS      GIMB_Y_INT
        TS      DAP_FIRE_X

        # 5. Roll Control Law: u_r = e_z / 32 - 0.5 * w_z
        #    (Positive rollTorqueCmd -> +Z roll torque -> increases CDUZ!)
        CA      DAP_ERR_Z
        TC      LT_CLAMP_ERR
        MP      L_K512                  # e_z / 32
        TS      I_TMP1
        CA      DAP_RATE_Z
        TC      LT_CLAMP_RATE
        TS      SR                      # 0.5 * w_z
        CS      SR
        AD      I_TMP1
        TC      LT_CLAMP_63
        TS      ROLL_CMD_INT
        TS      DAP_FIRE_Z
        TCF     LT_PACK_OUT

LT_MANUAL_DIR:
        # Direct manual TVC & roll deflection from RHC counters (-1024..+1024 -> -63..+63)
        # with light angular rate damping for crisp human handling
        CA      Q_RHC
        MP      L_K1024                 # Q_RHC / 16 -> -64..+64
        TS      I_TMP1
        CA      DAP_RATE_Y
        TC      LT_CLAMP_RATE
        TS      SR
        CS      SR
        AD      I_TMP1
        TC      LT_CLAMP_63
        TS      GIMB_P_INT
        TS      DAP_FIRE_Y

        CA      R_RHC
        MP      L_K1024
        TS      I_TMP1
        CA      DAP_RATE_X
        TC      LT_CLAMP_RATE
        TS      SR
        CS      SR
        AD      I_TMP1
        TC      LT_CLAMP_63
        TS      GIMB_Y_INT
        TS      DAP_FIRE_X

        CA      P_RHC
        MP      L_K1024
        TS      I_TMP1
        CA      DAP_RATE_Z
        TC      LT_CLAMP_RATE
        TS      SR
        CS      SR
        AD      I_TMP1
        TC      LT_CLAMP_63
        TS      ROLL_CMD_INT
        TS      DAP_FIRE_Z

LT_PACK_OUT:
        # Pack Pitch (bits 6..0) & Yaw (bits 13..7) in 7-bit 2's complement -> CHAN_GIMBAL_CMD (0o12)
        CA      GIMB_P_INT
        TC      LT_TO_7BIT
        TS      I_TMP0
        CA      GIMB_Y_INT
        TC      LT_TO_7BIT
        MP      L_SHL7                  # L = yaw7 << 7
        LXCH    I_TMP1
        CA      I_TMP1
        AD      I_TMP0
        WRITE   CHAN_GIMBAL_CMD         # Hardware TVC Pitch & Yaw Gimbal Channel (0o12)!

        # Pack Roll (bits 6..0) in 7-bit 2's complement -> CHAN_ROLLJETS (0o06)
        CA      ROLL_CMD_INT
        TC      LT_TO_7BIT
        WRITE   CHAN_ROLLJETS           # Hardware Roll Control Channel (0o06)!

        QXCH    I_RET0
        RETURN

LT_ZERO_OUT:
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
LT_CLAMP_ERR:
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

LT_CLAMP_RATE:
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

LT_CLAMP_ACC:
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

LT_CLAMP_63:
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

LT_TO_7BIT:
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
LM_FOUR:        DEC     -4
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
`;
