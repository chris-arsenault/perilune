/**
 * Clean-room Block II flight software of Apollo 11's Command Module Computer: `COLOSSUS-249`,
 * written in real Block II `.agc` assembly. One ROM serves the whole flight. It is assembled
 * from five source modules:
 *
 * - this file: executive, interrupts, display and keyboard, `P00`, the autopilot, platform
 *   torquing, `P30`/`P40` burns keyed in by the crew, and the entry programs' displays;
 * - `colossusLaunchSource.ts`: `P11` and its navigation, guidance and TVC autopilot;
 * - `colossusInjectionSource.ts`: `P15` translunar injection and `P20` docking;
 * - `keyedBurnSource.ts`: data loads and the ignition countdown, shared with Luminary;
 * - `entrySource.ts`: `P61`..`P67`, the entry autopilot and the state-vector uplink (banks
 *   `0o30`..`0o36`, erasable from `0o1000`).
 *
 * Bank map:
 * - Unswitched erasable `0o0061`..`0o0323`, plus `P11`'s own cells from `0o0600`.
 * - Fixed-fixed bank `0o02`: `GOJAM`, interrupt vectors, `EXEC`, `DUMMYJOB`, `BAILOUT`, ISRs.
 * - Fixed-fixed bank `0o03`: `MATHLIB`; from `0o6200`, `P11`'s trigonometry.
 * - Bank `0o04`: `CNAVINT`, 10 Hz PIPA read, velocity-to-be-gained and input channels.
 * - Bank `0o05`: `CGUID`, 10 Hz `P00` and entry program states, and the display registers.
 * - Bank `0o06`: `CDAP`, 10 Hz autopilot: engine gimbals and the service module's jets.
 * - Bank `0o07`: `DSKYMON` (5 Hz display) and `KEYPROC` (key presses).
 * - Bank `0o10`: `V25` data loads, `V42` gyro torquing, `P40`.
 * - Banks `0o20`..`0o22`: `P11`. Bank `0o23`: `P15` and `P20`.
 *
 * Strict hardware boundary: it learns about the vehicle only through counters (PIPAs, CDUs, hand
 * controller, clock) and input channels (`0o15`, `0o30`..`0o33`), and commands it only through
 * output channels (`0o05`, `0o06`, `0o10`..`0o14`).
 */

import { assembleAgc, toAgcDP } from "../agc";
import { AGC_PIPA_PULSE_MPS, type AgcRomImage } from "../contracts";
import { COLOSSUS_INJECTION_SOURCE } from "./colossusInjectionSource";
import { COLOSSUS_LAUNCH_SOURCE, LAUNCH_ONLY_ERASABLE } from "./colossusLaunchSource";
import { CMC_BODY_AXES_SOURCE } from "./bodyAxesSource";
import { EQUATION_ROUTINES_SOURCE } from "./dpEquations";
import { ENTRY_BANKS_SOURCE, ENTRY_DISPATCH_SOURCE, ENTRY_EQUATES } from "./entrySource";
import {
  CMC_POINTING_SOURCE,
  IGNITION_COUNTDOWN_SOURCE,
  KEYED_BURN_ABS_SOURCE,
  KEYED_BURN_CONSTANTS_SOURCE,
  LOAD_BREAK_SOURCE,
  loadProcSource,
} from "./keyedBurnSource";

/** Exact fixed-point scaling constants shared between Colossus Cislunar FSW and sim bridge. */
export const CISLUNAR_SCALES = {
  /** Onboard guidance/SERVICER tick rate (`T3RUPT` at 10 Hz = 100 ms). */
  GUID_TICKS_PER_SEC: 10,
  /** IMU PIPA velocity quantum (m / s per pulse). */
  PIPA_PULSE_MPS: AGC_PIPA_PULSE_MPS,
  /** CDU angle LSBs per degree (`32768 / 360`). */
  CDU_LSB_PER_DEG: 32_768 / 360,
  /** CDU rate tick LSBs per deg/s (`32768 / 360 * 0.1 s`). */
  CDU_RATE_TICK_LSB_PER_DPS: (32_768 / 360) * 0.1,
  /** Channel `0o12`/`0o13` 7-bit signed pitch/yaw gimbal full-scale integer (`+/-63`). */
  GIMBAL_MAX_INT: 63,
  /** Channel `0o05`/`0o06` 7-bit signed SM RCS torque/translation full-scale integer (`+/-63`). */
  RCS_MAX_INT: 63,
  /** Channel `0o13` 7-bit unsigned J-2 thrust setting (`127 = 100%`). */
  THROT_MAX_INT: 127,
} as const;

/** Channel `0o12` (`CHAN_GIMBAL_CMD`) main engine select, ignition, PTC, and pitch TVC bit layout. */
export const CISLUNAR_CH12_BITS = {
  /** Bits 6..0: 7-bit signed 2's-comp pitch TVC gimbal command (`-63..+63`). */
  GIMB_PITCH_MASK: 0o00177,
  /** Bits 8..7: Active main engine select (`0=NONE`, `1=J2_TLI`, `2=SPS`). */
  ENG_SEL_MASK: 0o00600,
  ENG_SEL_SHIFT: 7,
  ENG_NONE: 0o00000,
  ENG_J2: 0o00200,
  ENG_SPS: 0o00400,
  /** Bit 9: Main engine ignited (`1 = burning`, `0 = cutoff`). */
  ENG_IGN_BIT: 0o01000,
  /** Bit 10: Passive Thermal Control (PTC) barbecue roll active indicator. */
  PTC_ACTIVE_BIT: 0o02000,
} as const;

/** Channel `0o13` (`CHAN_RADAR_CTRL`) yaw TVC gimbal & 7-bit J-2 thrust bit layout. */
export const CISLUNAR_CH13_BITS = {
  /** Bits 6..0: 7-bit signed 2's-comp yaw TVC gimbal command (`-63..+63`). */
  GIMB_YAW_MASK: 0o00177,
  /** Bits 13..7: 7-bit unsigned J-2 thrust setting (`0..127 -> 0..1`). */
  THROT_MASK: 0o37600,
  THROT_SHIFT: 7,
} as const;

/** Channel `0o14` (`CHAN_DPS_THROTTLE`): sideways jets, PTC and platform gyro bits. */
export const CISLUNAR_CH14_BITS = {
  /** Bit 3: PTC roll enable discrete during coast. */
  PTC_ROLL_BIT: 0o00010,
  /** Bits 7..6: platform axis to torque (`1 = X`, `2 = Y`, `3 = Z`). */
  GYRO_AXIS_MASK: 0o00300,
  GYRO_AXIS_SHIFT: 6,
  /** Bit 8: torque in the negative sense. */
  GYRO_MINUS_BIT: 0o00400,
  /** Bit 9: send the pulses in `GYROCMD` to the platform gyros. */
  GYRO_ENABLE_BIT: 0o01000,
  /** Bits 13..10: jets pushing the spacecraft along +X, -X, +Y, -Y. */
  TRANS_PLUS_X_BIT: 0o02000,
  TRANS_MINUS_X_BIT: 0o04000,
  TRANS_PLUS_Y_BIT: 0o10000,
  TRANS_MINUS_Y_BIT: 0o20000,
} as const;

/** Channel `0o31` (`CHAN_HAND_CTRL`): the crew's translation controller, active-low. */
export const CISLUNAR_THC_BITS = {
  PLUS_X: 0o00100,
  MINUS_X: 0o00200,
  PLUS_Y: 0o00400,
  MINUS_Y: 0o01000,
  PLUS_Z: 0o02000,
  MINUS_Z: 0o04000,
} as const;

/** Channel `0o30` (`CHAN_MODE_FLAGS`) active-low discrete input bitmasks (`0 = asserted`, `1 = off`). */
export const CISLUNAR_MODE_BITS = {
  /** Bit 0: Command module separated from the service module (`0 = separated`). */
  CM_SM_SEPARATED: 0o00001,
  /** Bit 1: Crew ENGINE STOP discrete (`0 = stop`). */
  ENG_STOP: 0o00002,
  /** Bits 3..2: 2-bit control mode (`0=PGNS_AUTO, 1=ATT_HOLD, 2=P66_ROD, 3=MANUAL_DIRECT`). */
  MODE_MASK: 0o00014,
  MODE_SHIFT: 2,
  /** Bit 4: IMU middle gimbal > 70 deg warning (`0 = warning`). */
  GIMBAL_LOCK: 0o00020,
  /** Bit 8: Far-side Earth LOS occlusion behind Moon (`0 = LOS`). */
  LOS_BEHIND_MOON: 0o00400,
} as const;

/** Channel `0o33` (`CHAN_RADAR_DATA`) secondary active-low vehicle status discretes (`0 = asserted`). */
export const CISLUNAR_STATUS_BITS = {
  /** Bit 0: Main engine thrust > 1 kN (`0 = burning`). */
  ENG_BURNING: 0o00001,
  /** Bit 1: S-IVB propellant low/depleted (`0 = low`). */
  S4B_PROP_LOW: 0o00002,
  /** Bit 2: SPS propellant low/depleted (`0 = low`). */
  SPS_PROP_LOW: 0o00004,
} as const;

/** Onboard Cislunar flight subphase state machine codes stored in `SUBPHASE`. */
export const CISLUNAR_SUBPHASE = {
  /** P15: counting down to the keyed ignition. */
  TLI_PRE: 0,
  TLI_BURN: 1,
  /** P20: the crew flies transposition and docking. */
  TDE: 2,
  /** P15: burn over. */
  TLI_DONE: 3,
  COAST: 6,
  LUNAR_ORBIT: 9,
  ENTRY_PREP: 10,
  SM_SEP: 11,
  ENTRY_INIT: 12,
  ENTRY_POST05G: 13,
  ENTRY_FINAL: 14,
  /** P30: external delta-V data being keyed in. */
  EXT_DV: 15,
  /** P40 for a keyed burn: hold the keyed attitude and count down on the CMC clock. */
  EXT_SLEW: 16,
  /** P40 for a keyed burn: SPS thrusting until the keyed velocity is gained. */
  EXT_BURN: 17,
  /** P65: the loft after the first pull-out. */
  ENTRY_LOFT: 18,
} as const;

/** Executive resource pools for Colossus 249 Cislunar. */
export const CISLUNAR_EXEC_LIMITS = { CORE_SETS: 8, VAC_AREAS: 5 } as const;

/** MCTs per DUMMYJOB pass in `COLOSSUS-249` (matches `EXEC_LOOP` + `DUMMYJOB`). */
export const CISLUNAR_IDLE_LOOP_MCT = 45;

/** Cislunar DAP phase-plane display law constants (read-only telemetry metadata). */
export const CISLUNAR_DAP_LAW = {
  DEADBAND_DEG: 0.35,
  RATE_LIMIT_DPS: 3.0,
  SWITCH_LINEAR_SEC: 1.2,
  SWITCH_QUAD_SEC2_PER_DEG: 0.15,
} as const;

/**
 * Exact unswitched erasable core addresses (`0o0061`..`0o0323`) shared between
 * `COLOSSUS-249` `.agc` flight software and the cislunar uplink / telemetry bridge.
 */
export const CISLUNAR_ERASABLE = {
  // Flight program & sequencer state (SP)
  PROG_ID: 0o0061, // 15=TLI, 20=TD&E, 0=Coast/Lunar Orbit, 40=SPS burn
  SUBPHASE: 0o0062, // CISLUNAR_SUBPHASE (0..9)
  PHASE_TICKS: 0o0063, // 10 Hz ticks elapsed in current subphase (0..16383)
  TGO_SEC: 0o0064, // Estimated TGO / TIG countdown (s) for DSKY N40 R1
  ENG_ID: 0o0065, // 0=NONE, 1=J2_TLI, 2=SPS
  ENG_IGN_FLG: 0o0066, // 1=ignited, 0=cutoff
  ENG_THROT: 0o0067, // 0..127 J-2 thrust setting; the SPS has none
  PTC_FLG: 0o0070, // 1=PTC barbecue roll active in coast
  PYRO_CH14: 0o0071, // Latched Channel 0o14 pyro/docking discrete word
  TRANS_CMD: 0o0072, // Commanded axial SM RCS translation (-63..+63)

  // PIPA velocity-to-be-gained (VG) & accumulated delta-V (canonical DP pulse counts, 0.0585 m/s/LSB)
  VG_HI: 0o0073, // Active burn VG remaining high word (x 16384 pulses)
  VG_LO: 0o0074, // Active burn VG remaining low word (0..16383 pulses)
  DV_HI: 0o0075, // Active burn accumulated PIPA delta-V high word
  DV_LO: 0o0076, // Active burn accumulated PIPA delta-V low word
  VG_MPS: 0o0077, // Scalar VG remaining (1 m/s LSB) for DSKY N40 R2 / N81 R1
  DV_MPS: 0o0100, // Scalar accumulated delta-V (1 m/s LSB) for DSKY N40 R3 / N81 R2

  // P40's cutoff timer, and the thrust it is set from
  PX_CUT: 0o0101, // 1 = TIME3 set to stop the engine, 2 = it has
  PX_REARM: 0o0102, // What puts TIME3 back on its 100 ms cycle after that
  PX_SUM: 0o0105, // PIPA pulses gained over the last PX_N passes
  PX_N: 0o0106,
  HOLD_ON: 0o0107, // The DAP is holding the attitude the crew left

  LAST_PIPAZ: 0o0110, // Most recent 10 Hz PIPA Z pulse delta (for TGO estimation)

  // Sampled hardware sensor mirrors (SP)
  SENS_OPTX: 0o0111, // Velocity-vector pitch bearing (CDU 2's comp)
  SENS_OPTY: 0o0112, // Docking optical range (0.1 m/LSB)
  SENS_ALT_KM: 0o0113, // Dominant-body altitude (1 km/LSB)
  SENS_VEL_MPS: 0o0114, // Dominant-body speed (1 m/s/LSB)
  SENS_MOON_100K: 0o0115, // Moon range (100 km/LSB)
  SENS_TLOI_SEC: 0o0116, // Countdown to LOI-1 ignition (s, 0..16383)
  SENS_CH30: 0o0117, // Latest Channel 0o30 discrete word
  SENS_CH33: 0o0120, // Latest Channel 0o33 discrete word

  // 3-Axis Attitude & TVC/RCS DAP State (SP)
  CDUX_CMD: 0o0121, // Commanded yaw gimbal (CDU 2's comp)
  CDUY_CMD: 0o0122, // Commanded pitch gimbal (CDU 2's comp)
  CDUZ_CMD: 0o0123, // Commanded roll gimbal (CDU 2's comp)
  CDUX_PREV: 0o0124,
  CDUY_PREV: 0o0125,
  CDUZ_PREV: 0o0126,
  DAP_ERR_X: 0o0127, // Yaw error (CDU LSB)
  DAP_ERR_Y: 0o0130, // Pitch error (CDU LSB)
  DAP_ERR_Z: 0o0131, // Roll error (CDU LSB)
  DAP_RATE_X: 0o0132, // Yaw rate (CDU LSB / 0.1 s)
  DAP_RATE_Y: 0o0133, // Pitch rate (CDU LSB / 0.1 s)
  DAP_RATE_Z: 0o0134, // Roll rate (CDU LSB / 0.1 s)
  DAP_FIRE_X: 0o0135, // Yaw actuator command (-63..+63)
  DAP_FIRE_Y: 0o0136, // Pitch actuator command (-63..+63)
  DAP_FIRE_Z: 0o0137, // Roll actuator command (-63..+63)
  GIMB_P_ACC: 0o0140, // Pitch TVC integral trim accumulator (x16)
  GIMB_Y_ACC: 0o0141, // Yaw TVC integral trim accumulator (x16)
  GIMB_P_INT: 0o0142, // Pitch TVC gimbal output (-63..+63)
  GIMB_Y_INT: 0o0143, // Yaw TVC gimbal output (-63..+63)
  RCS_P_INT: 0o0144, // SM RCS pitch torque output (-63..+63)
  RCS_Y_INT: 0o0145, // SM RCS yaw torque output (-63..+63)
  RCS_R_INT: 0o0146, // SM RCS roll torque output (-63..+63)
  DAP_INIT_OK: 0o0147,

  // Executive, Waitlist & Alarm state (SP)
  SERV_PEND: 0o0150,
  SERV_CNT: 0o0151,
  CORE_SETS: 0o0152,
  VAC_USED: 0o0153,
  IDLE_CNT: 0o0154,
  LAST_ALARM: 0o0155,
  RESTART_CNT: 0o0156,
  MON_PEND: 0o0157,
  RESTART_LMP: 0o0160,
  OVF_CODE: 0o0161,

  // DSKY & keypad state (SP)
  DSKY_VERB: 0o0162,
  DSKY_NOUN: 0o0163,
  DISP_VERB: 0o0164,
  DISP_NOUN: 0o0165,
  KEY_MODE: 0o0166,
  KEY_BUF: 0o0167,
  KEY_CNT: 0o0170,
  DSKY_FLASH: 0o0171,
  DSKY_OPRERR: 0o0172,
  DSKY_R1: 0o0173,
  DSKY_R2: 0o0174,
  DSKY_R3: 0o0175,
  DSKY_R1_OCT: 0o0176,

  // Main-thread scratch registers (NEVER touched by ISRs!)
  M_RET0: 0o0177,
  M_RET1: 0o0200,
  M_ARG0: 0o0201,
  M_ARG1: 0o0202,
  M_TMP0: 0o0203,
  M_TMP1: 0o0204,
  M_TMP2: 0o0205,
  M_TMP3: 0o0206,
  M_PX: 0o0207,
  M_PY: 0o0210,
  M_PZ: 0o0211,

  // ISR-only scratch registers (NEVER touched by main thread!)
  I_RET0: 0o0212,
  I_RET1: 0o0213,
  I_TMP0: 0o0214,
  I_TMP1: 0o0215,
  I_TMP2: 0o0216,
  I_TMP3: 0o0217,
  I_TMP4: 0o0220,
  I_TMP5: 0o0221,
  I_TMP6: 0o0222,
  I_D0: 0o0223,
  I_D1: 0o0224,
  I_D2: 0o0225,
  I_D3: 0o0226,
  I_D4: 0o0227,
  I_SIGN: 0o0230,

  // DUMMYJOB pair & erasable DV divisors
  DUMMY_HI: 0o0231,
  DUMMY_LO: 0o0232,
  E_TEN: 0o0233,
  E_EIGHT: 0o0234,
  E_DIVTMP: 0o0235,

  // Keyed data loads (V25) and the external delta-V burn (P30 / P40)
  DSKY_R1H: 0o0236, // High words of R1..R3 while five-digit data is keyed in
  DSKY_R2H: 0o0237,
  DSKY_R3H: 0o0240,
  I_D5HI: 0o0241, // High word handed to DEC_5DIG
  LD_IDX: 0o0242, // Register being keyed (0..2)
  LD_CNT: 0o0243, // Digits keyed so far
  LD_SIGN: 0o0244, // 1 once the sign key is pressed
  LD_HI: 0o0245, // First three digits
  LD_LO: 0o0246, // Last two digits
  LD_DPH: 0o0247, // Keyed value (DP)
  LD_DPL: 0o0250,
  LD_VH1: 0o0251, // Completed registers, first three digits
  LD_VH2: 0o0252,
  LD_VH3: 0o0253,
  LD_VL1: 0o0254, // Completed registers, last two digits
  LD_VL2: 0o0255,
  LD_VL3: 0o0256,
  EXT_TIG_HI: 0o0257, // Keyed ignition time (DP, cs)
  EXT_TIG_LO: 0o0260,
  EXT_CDUX: 0o0261, // Keyed burn attitude (CDU 2's comp)
  EXT_CDUY: 0o0262,
  EXT_CDUZ: 0o0263,
  EXT_VG_HI: 0o0264, // Keyed velocity to be gained (DP PIPA pulses)
  EXT_VG_LO: 0o0265,
  HAVE_TIG: 0o0266, // Which PAD entries are in
  HAVE_ATT: 0o0267,
  HAVE_VG: 0o0270,
  EXT_RET: 0o0271, // Subphase to go back to after the burn
  PX_T_HI: 0o0272, // Time to ignition (DP, cs)
  PX_T_LO: 0o0273,
  E_HUND: 0o0274,

  // Platform alignment by gyro torquing (V25 N93, V42)
  LD_VS1: 0o0275, // Sign of each completed register (1 plus, 2 minus)
  LD_VS2: 0o0276,
  LD_VS3: 0o0277,
  GY_REQ: 0o0300, // V42: start torquing the platform
  GY_STEP: 0o0301, // Axis being torqued (0 none, 1 Y, 2 Z, 3 X)
  GY_HI: 0o0302, // Pulses left on this axis (DP)
  GY_LO: 0o0303,
  GY_SEL: 0o0304, // Channel 0o14 gyro bits for this axis
  GYX_HI: 0o0305, // Keyed torquing angles (DP pulses) and their sign bits
  GYX_LO: 0o0306,
  GYY_HI: 0o0307,
  GYY_LO: 0o0310,
  GYZ_HI: 0o0311,
  GYZ_LO: 0o0312,
  GYX_SGN: 0o0313,
  GYY_SGN: 0o0314,
  GYZ_SGN: 0o0315,
  GTX_HI: 0o0316, // Angle each axis was last torqued through (DP pulses), for N93
  GTX_LO: 0o0317,
  GTY_HI: 0o0320,
  GTY_LO: 0o0321,
  GTZ_HI: 0o0322,
  GTZ_LO: 0o0323,
  GTY_SEL: 0o0324, // GY_SEL of the last turn about Y and Z, for the sign. GY_SEL itself keeps X's
  GTZ_SEL: 0o0325,

  // Sticks steering a burn: attitude offset built up from each axis (CDU counts)
  STK_X: 0o0330,
  STK_Y: 0o0331,
  STK_Z: 0o0332,

  // Sines and cosines of the middle (X) and outer (Z) gimbal angles, and which to refresh next
  BA_NEXT: 0o0333, // 0: all of them
  BA_SZ: 0o0334,
  BA_CZ: 0o0335,
  BA_SX: 0o0336,
  BA_CX: 0o0337,
  ATT_OFF: 0o0340, // Largest gimbal angle still to turn through (CDU LSB)
} as const;

/** Every erasable cell `P11` uses: its own, and those it shares with the rest of the ROM. */
export const LAUNCH_ERASABLE = { ...CISLUNAR_ERASABLE, ...LAUNCH_ONLY_ERASABLE } as const;

/** Encode delta-V (m/s) into canonical positive AGC DP PIPA pulse count `[hi, lo]`. */
export function cislunarMpsToPipaPulsesDP(mps: number): [number, number] {
  const pulses = Math.max(0, Math.round(mps / CISLUNAR_SCALES.PIPA_PULSE_MPS));
  return toAgcDP(pulses);
}

/** Decode AGC DP PIPA pulse count `(hi, lo)` into delta-V (m/s). */
export function cislunarPipaPulsesDPToMps(hi: number, lo: number): number {
  const totalPulses = Math.max(0, hi * 16_384 + lo);
  return totalPulses * CISLUNAR_SCALES.PIPA_PULSE_MPS;
}

function generateCislunarErasableEquates(): string {
  return Object.entries(CISLUNAR_ERASABLE)
    .map(([name, addr]) => `${name.padEnd(16, " ")}EQUALS  0o${addr.toString(8).padStart(4, "0")}`)
    .join("\n");
}

/**
 * How much earlier P40 stops the SPS than its pulse count says (cs). Without it the cutoff is 20 to
 * 28 ms late on average: a count of whole pulses is half a pulse behind, and the count and the
 * engine command each cross the hardware interface at its next 25 ms pass. The SPS model has no
 * tail-off, so nothing is allowed for that.
 */
const SPS_CUTOFF_LEAD_CS = 2;

/** `V25 N93`: platform torquing angles, a load only the CMC takes. */
const CMC_NOUN_TESTS = `        CA      DSKY_NOUN
        AD      PM_N93
        BZF     LC_GYRO
        CA      DSKY_NOUN
        AD      PM_N95
        BZF     LC_VG_FPS
`;

const CMC_NOUN_COMMITS = `# N95: velocity to be gained at injection in whole ft/s (second register) -> pulses (x 5.21026)
LC_VG_FPS:
        CA      LD_VS2
        AD      PM_ONE
        BZF     LV_POS
        TCF     LD_ABANDON              # Injection only adds speed
LV_POS: CA      LD_VH2
        MP      P_521
        DXCH    EXT_VG_HI
        CA      LD_VH2
        MP      P_K0256
        DXCH    LD_DPH
        CA      LD_VL2
        MP      P_K2103
        DAS     LD_DPH
        CA      ZERO
        TS      I_TMP2
        CA      P_8192                  # Half a pulse: round to the nearest
        TS      I_TMP3
        DCA     I_TMP2
        DAS     LD_DPH
        CA      LD_VL2
        MP      P_FIVE
        LXCH    I_TMP2
        CA      LD_DPH
        ADS     I_TMP2
        CA      ZERO
        LXCH    I_TMP2
        DAS     EXT_VG_HI
        CA      P_ONE
        TS      HAVE_VG
        TCF     LD_FINISH

# N93: platform torquing angles about X, Y, Z in 0.001 deg -> gyro pulses (5825.42 per deg)
LC_GYRO:
        CA      LD_VH1
        TS      I_TMP2
        CA      LD_VL1
        TS      I_TMP3
        TC      LD_GYRO
        DXCH    LD_DPH
        DXCH    GYX_HI
        CA      LD_VS1
        TC      LD_GSIGN
        TS      GYX_SGN
        CA      LD_VH2
        TS      I_TMP2
        CA      LD_VL2
        TS      I_TMP3
        TC      LD_GYRO
        DXCH    LD_DPH
        DXCH    GYY_HI
        CA      LD_VS2
        TC      LD_GSIGN
        TS      GYY_SGN
        CA      LD_VH3
        TS      I_TMP2
        CA      LD_VL3
        TS      I_TMP3
        TC      LD_GYRO
        DXCH    LD_DPH
        DXCH    GYZ_HI
        CA      LD_VS3
        TC      LD_GSIGN
        TS      GYZ_SGN
        TCF     LD_FINISH

`;

/** The ROM apart from its launch and injection modules. */
export const COLOSSUS_CISLUNAR_SOURCE: string = `
        NAME    COLOSSUS-249
        VERSION 1.0.0
        ENTRY   GOJAM

# ==============================================================================
# ERASABLE CORE SYMBOL MAP (Unswitched E0)
# ==============================================================================
${generateCislunarErasableEquates()}
${ENTRY_EQUATES}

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
VEC_T5: TCF     ISR_T5                  # 0o4010: T5RUPT (100 ms 10 Hz Cislunar TVC/RCS DAP)
        NOOP
        NOOP
        NOOP
VEC_T3: TCF     ISR_T3                  # 0o4014: T3RUPT (100 ms 10 Hz CNAVINT + CGUID)
        NOOP
        NOOP
        NOOP
VEC_T4: TCF     ISR_T4                  # 0o4020: T4RUPT (200 ms 5 Hz DSKYMON)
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
VEC_UP: TCF     ISR_UP                  # 0o4034: UPRUPT (state-vector uplink)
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
        TS      PX_CUT
        TS      IDLE_CNT
        TS      VAC_USED
        CA      K_ONE
        TS      CORE_SETS
        # Arm staggered hardware timers: TIME3 (50 ms initial -> 100 ms), TIME5 (100 ms), TIME4 (200 ms)
        CA      K_T3_START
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
        CA      K_HUND
        TS      E_HUND
        # Emit initial DSKY display right away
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
        CA      PROG_ID
        AD      KM_P11
        BZF     EXEC_RUN_LV
        # Dispatch SERVICER Part 1: PIPA VG Integrator & Hardware Sensor Reader (Bank 04)
        CA      BB_BANK04
        TS      FB
        TC      CNAVINT_ENTRY
        # Dispatch P40 for a keyed burn (Bank 10)
        CA      BB_BANK10
        TS      FB
        TC      P40X_ENTRY
        # P15 and P20 (Bank 23)
        CA      BB_BANK23
        TS      FB
        TC      INJ_ENTRY
        # Dispatch the entry programs (Banks 30-34)
        TC      ENTRYJOB_ENTRY
        # Dispatch SERVICER Part 2: P00 and entry program states, display registers (Bank 05)
        CA      BB_BANK05
        TS      FB
        TC      CGUID_ENTRY
        # Torque the platform gyros, last so CGUID's channel 0o14 writes are done (Bank 10)
        CA      BB_BANK10
        TS      FB
        TC      GYRO_ENTRY
        TCF     EXEC_SERV_END
EXEC_RUN_LV:
        # P11 navigates and guides on every other pass, 5 Hz (Banks 20 and 21)
        CA      LV_SKIP
        BZF     EXEC_LV_REST
        CA      ZERO
        TS      LV_SKIP
        CA      BB_BANK20
        TS      FB
        TC      LNAVINT_ENTRY
        CA      BB_BANK21
        TS      FB
        TC      LGUID_ENTRY
        TCF     EXEC_SERV_END
EXEC_LV_REST:
        CA      K_ONE
        TS      LV_SKIP
EXEC_SERV_END:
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
        # Counts since the timer ran out, while another interrupt or an INHINT held this one off,
        # still count: a late start must not put off the next pass
        CA      TIME5
        AD      K_RAN_OUT
        AD      K_T5_INIT
        TS      TIME5
        TCF     T5_RELOAD_OK
        CA      K_T5_INIT               # Late by >= 1 period: reset cleanly rather than wrap/skip
        TS      TIME5
T5_RELOAD_OK:
        CA      PROG_ID
        AD      KM_P11
        BZF     T5_LAUNCH
        CA      BB_BANK24
        TS      FB
        TC      BODYAXES
        CA      BB_BANK06
        TS      FB
        TC      CDAP_ENTRY
        TCF     T5_DONE
T5_LAUNCH:
        CA      BB_BANK22
        TS      FB
        TC      LDAPDAP_ENTRY
T5_DONE:
        QXCH    QRUPT
        LXCH    LRUPT
        XCH     ARUPT
        RESUME

        ROUTINE T3RUPT
ISR_T3:
        XCH     ARUPT
        LXCH    LRUPT
        CA      PX_CUT
        AD      KM_ONE
        BZF     T3_CUTOFF
        CA      TIME3                   # As in T5RUPT
        AD      K_RAN_OUT
        AD      K_T3_INIT
        TS      TIME3
        TCF     T3_RELOAD_OK
        CA      K_T3_INIT               # Late by >= 1 period: reset cleanly rather than wrap/skip
        TS      TIME3
T3_RELOAD_OK:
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
        TCF     T3_DONE
T3_CUTOFF:
        CA      TIME3                   # P40's time to go ran out between two passes
        AD      K_RAN_OUT
        AD      PX_REARM
        TS      TIME3
        TCF     T3_CUT_OK
        CA      K_T3_INIT               # Late cutoff: reset cleanly rather than wrap/skip
        TS      TIME3
T3_CUT_OK:
        INCR    PX_CUT
        CA      K_NOT_IGN
        WAND    CHAN_GIMBAL_CMD
        CA      ZERO
        TS      ENG_IGN_FLG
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
        CA      KEY_MODE
        AD      KM_FOUR
        BZF     KEY1_LOAD               # A V25 data load is taking the keys
KEY1_KEYS:
        CA      BB_BANK07
        TS      FB
        TC      KEYPROC_ENTRY
        TCF     KEY1_DONE
KEY1_LOAD:
        CA      BB_BANK10
        TS      FB
        TC      LOADPROC_ENTRY
KEY1_DONE:
        QXCH    QRUPT
        LXCH    LRUPT
        XCH     ARUPT
        RESUME

# ---- Bank 02 Constants ----
BB_BANK04:      BBCON   04
BB_BANK05:      BBCON   05
BB_BANK06:      BBCON   06
BB_BANK07:      BBCON   07
BB_BANK10:      BBCON   10
BB_BANK20:      BBCON   20
BB_BANK21:      BBCON   21
BB_BANK22:      BBCON   22
BB_BANK24:      BBCON   24
BB_BANK23:      BBCON   23
KM_P11:         DEC     -11
K_ONE:          DEC     1
KM_ONE:         DEC     -1
K_FIVE:         DEC     5
K_EIGHT:        DEC     8
K_NINE:         DEC     9
K_TEN:          DEC     10
K_HUND:         DEC     100
KM_FOUR:        DEC     -4
KM_VAC_LIM:     DEC     ${1 - CISLUNAR_EXEC_LIMITS.VAC_AREAS}
KM_CORE_LIM:    DEC     ${1 - CISLUNAR_EXEC_LIMITS.CORE_SETS}
KM_V16:         DEC     -16
K_T3_START:     OCT     37773           # 5 x 10 ms = 50 ms initial stagger
K_RAN_OUT:      DEC     16383           # -> 10 ms counts since a timer ran out
K_T3_INIT:      OCT     37766           # 10 x 10 ms = 100 ms (10 Hz CNAVINT + CGUID)
K_T4_INIT:      OCT     37754           # 20 x 10 ms = 200 ms (5 Hz DSKYMON)
K_T5_INIT:      OCT     37766           # 10 x 10 ms = 100 ms (10 Hz CDAP)
K_ALM_1202:     OCT     01202
K_ALM_1201:     OCT     01201
K_BIT14:        OCT     20000
K_NOT_IGN:      OCT     76777           # Channel 0o12 less the ignition bit
K_R12_ALM:      OCT     61400
K_CH11_ALM:     OCT     00262

# ==============================================================================
# BANK 03 (FIXED-FIXED 0o6000..0o7777): MATHLIB (DP PULSES -> M/S)
# ==============================================================================
        BANK    03
        SETLOC  6000

        ROUTINE MATHLIB
# ---- DP_PULSES_TO_MPS: M_ARG0 = HI, M_ARG1 = LO (canonical >= 0) -> A = m/s ----
# Exact scale: 0.0585 m/s per pulse -> 0.0585 * 16384 = 958.464 ~= 958.5
DP_PULSES_TO_MPS:
        QXCH    M_RET0
        CA      M_ARG0
        BZMF    DPM_HI_ZERO
        MP      M_958                   # L = HI * 958 (max 4*958 = 3832)
        LXCH    M_TMP0
        # Add HI >> 1 for the +0.5 fractional correction
        CA      M_ARG0
        TS      SR
        CA      SR
        ADS     M_TMP0
        TCF     DPM_DO_LO
DPM_HI_ZERO:
        CA      ZERO
        TS      M_TMP0
DPM_DO_LO:
        CA      M_ARG1
        BZMF    DPM_LO_ZERO
        MP      M_958                   # A = floor(LO * 958 / 16384)
        AD      M_TMP0
        QXCH    M_RET0
        RETURN
DPM_LO_ZERO:
        CA      M_TMP0
        QXCH    M_RET0
        RETURN

M_958:          DEC     958
M_BIT15:        OCT     40000

# ==============================================================================
# BANK 02 again, from 0o5000: entry dispatch, UPRUPT and arithmetic any bank can call
# ==============================================================================
        BANK    02
        SETLOC  5000
${ENTRY_DISPATCH_SOURCE}
${EQUATION_ROUTINES_SOURCE}

# ==============================================================================
# BANK 04 (SWITCHED 0o2000..0o3777): CNAVINT (10 Hz PIPA VG & SENSOR READER)
# ==============================================================================
        BANK    04
        SETLOC  2000

        ROUTINE CNAVINT
CNAVINT_ENTRY:
        QXCH    M_RET1

        # 1. Atomically sample & zero hardware PIPA accelerometer pulse counters
        CA      ZERO
        XCH     PIPAX
        TS      M_PX
        CA      ZERO
        XCH     PIPAY
        TS      M_PY
        CA      ZERO
        XCH     PIPAZ
        TS      M_PZ
        TS      LAST_PIPAZ

        # 2. Sample optical / navigation hardware input counters & discrete channels
        CA      OPTX
        TS      SENS_OPTX
        CA      OPTY
        TS      SENS_OPTY
        CA      RNRAD
        TS      SENS_ALT_KM
        CA      RADARVEL
        TS      SENS_VEL_MPS
        CA      INLINK
        TS      SENS_MOON_100K
        CA      ALTM
        TS      SENS_TLOI_SEC
        READ    CHAN_MODE_FLAGS
        TS      SENS_CH30
        READ    CHAN_RADAR_DATA
        TS      SENS_CH33

        # 3. Integrate axial PIPA delta-V during main-engine burns, and once more after a timed cutoff
        CA      ENG_IGN_FLG
        AD      PX_CUT
        BZF     CNAV_CONV_MPS

        CA      M_PZ
        BZMF    CNAV_CONV_MPS           # Ignore non-positive noise pulses during burn

        # 3a. Accumulate DP DV_HI/DV_LO += M_PZ (positive + positive -> always canonical via DAS)
        CA      ZERO
        LXCH    M_PZ
        DAS     DV_HI
        # Restore M_PZ since LXCH cleared it
        CA      LAST_PIPAZ
        TS      M_PZ

        # 3b. Canonical DP subtraction: VG_HI/VG_LO -= M_PZ (clamped cleanly at 0)
        CA      VG_LO
        SU      M_PZ
        BZMF    CNAV_VG_BORROW
        TS      VG_LO
        TCF     CNAV_CONV_MPS
CNAV_VG_BORROW:
        BZF     CNAV_VG_LO_Z
        TS      M_TMP0                  # Negative remainder (-500..-1)
        CA      VG_HI
        BZMF    CNAV_VG_ZERO            # HI <= 0 and LO < 0 -> cutoff!
        AD      CN_M_ONE
        TS      VG_HI
        CA      M_TMP0
        AD      CN_8192
        AD      CN_8192                 # Add 16384 without 15-bit overflow
        TS      VG_LO
        TCF     CNAV_CONV_MPS
CNAV_VG_LO_Z:
        CA      ZERO
        TS      VG_LO
        CA      VG_HI
        BZF     CNAV_VG_ZERO
        TCF     CNAV_CONV_MPS
CNAV_VG_ZERO:
        CA      ZERO
        TS      VG_HI
        TS      VG_LO

CNAV_CONV_MPS:
        # 4. Convert canonical DP VG and DV pulse counts into 1 m/s words for DSKY & guidance
        CA      VG_HI
        TS      M_ARG0
        CA      VG_LO
        TS      M_ARG1
        TC      DP_PULSES_TO_MPS
        TS      VG_MPS

        CA      DV_HI
        TS      M_ARG0
        CA      DV_LO
        TS      M_ARG1
        TC      DP_PULSES_TO_MPS
        TS      DV_MPS

        QXCH    M_RET1
        RETURN

CN_M_ONE:       DEC     -1
CN_8192:        DEC     8192

# ==============================================================================
# BANK 05 (SWITCHED 0o2000..0o3777): CGUID (10 Hz P00, ENTRY STATES & DISPLAY)
# ==============================================================================
        BANK    05
        SETLOC  2000

        ROUTINE CGUID
CGUID_ENTRY:
        QXCH    M_RET1

        # Increment subphase tick timer safely (saturate at 16000)
        CA      PHASE_TICKS
        AD      GM_16000
        BZMF    CG_INC_TICKS
        TCF     CG_CHK_STOP
CG_INC_TICKS:
        INCR    PHASE_TICKS

CG_CHK_STOP:
        # Check manual ENGINE_STOP discrete on Channel 0o30 bit 1 (active-low = 0)
        CA      SENS_CH30
        MASK    G_BIT_STOP
        BZF     CG_ENG_STOP_ACT
        TCF     CG_DISPATCH
CG_ENG_STOP_ACT:
        CA      ZERO
        TS      ENG_IGN_FLG
        TS      ENG_ID
        TS      ENG_THROT
        TS      TRANS_CMD
        INHINT
        WRITE   CHAN_GIMBAL_CMD
        WRITE   CHAN_RADAR_CTRL
        RELINT
        TCF     CG_UPDATE_DSKY

CG_DISPATCH:
        # Dispatch by active SUBPHASE (0..15)
        CA      SUBPHASE
        AD      GM_FIVE                 # 0..3: P15 and P20 run in Bank 23
        AD      GM_ONE
        BZF     SP_COAST                # 6: P00 Translunar Coast & PTC Roll
        AD      GM_ONE
        AD      GM_ONE                  # 7, 8: not used
        AD      GM_ONE
        BZF     SP_LUNAR_ORBIT          # 9: P00 Captured Lunar Orbit
        AD      GM_ONE
        BZF     SP_P61_PREP             # 10: P61 Entry Preparation
        AD      GM_ONE
        BZF     SP_P62_SEP              # 11: P62 CM/SM Separation
        AD      GM_ONE
        BZF     SP_P63_INIT             # 12: P63 Entry Initialization
        AD      GM_ONE
        BZF     SP_P64_GUID             # 13: P64 Post-0.05G Entry Guidance
        AD      GM_ONE
        BZF     SP_P67_FINAL            # 14: P67 Final Phase / Chutes & Splashdown
        AD      GM_ONE
        BZF     SP_P30_EXTDV            # 15: P30 External Delta-V Prep
        AD      GM_ONE
        AD      GM_ONE
        AD      GM_ONE
        BZF     SP_P65_LOFT             # 18: P65 Up-Control
        TCF     CG_UPDATE_DSKY          # 16, 17: P40 for a keyed burn runs in Bank 10

# ------------------------------------------------------------------------------
# SUBPHASE 6 (P00): CMC idling; PTC roll once the crew keys V79
# ------------------------------------------------------------------------------
        ROUTINE P00COAST
SP_COAST:
        CA      ZERO
        TS      PROG_ID
        TS      ENG_IGN_FLG
        TS      ENG_ID
        TS      ENG_THROT
        TS      TRANS_CMD
        TS      TGO_SEC
        CA      PTC_FLG
        BZF     COAST_WR14
        CA      G_CH14_PTC
COAST_WR14:
        TS      PYRO_CH14
        WRITE   CHAN_DPS_THROTTLE
        TCF     CG_UPDATE_DSKY

# ------------------------------------------------------------------------------
# SUBPHASE 9 (P00): Captured Lunar Orbit Coast
# ------------------------------------------------------------------------------
SP_LUNAR_ORBIT:
        CA      ZERO
        TS      PROG_ID
        TS      ENG_IGN_FLG
        TS      ENG_ID
        TS      ENG_THROT
        TS      PTC_FLG
        TS      TRANS_CMD
        TS      TGO_SEC
        TCF     CG_UPDATE_DSKY

# ------------------------------------------------------------------------------
# SUBPHASES 10..15: Apollo 11 Return & Atmospheric Entry (P61/P62/P63/P64/P67/P30)
# ------------------------------------------------------------------------------
        ROUTINE P61ENTRY
SP_P61_PREP:
        CA      G_P61
        TCF     SP_ENTRY_PASSIVE
SP_P62_SEP:
        CA      G_P62
        TCF     SP_ENTRY_PASSIVE
SP_P63_INIT:
        CA      G_P63
        TCF     SP_ENTRY_PASSIVE
SP_P64_GUID:
        CA      G_P64
        TCF     SP_ENTRY_PASSIVE
SP_P65_LOFT:
        CA      G_P65
        TCF     SP_ENTRY_PASSIVE
SP_P67_FINAL:
        CA      G_P67
        TCF     SP_ENTRY_PASSIVE
SP_P30_EXTDV:
        CA      G_P30
SP_ENTRY_PASSIVE:
        TS      PROG_ID
        CA      ZERO
        TS      ENG_IGN_FLG
        TS      ENG_ID
        TS      ENG_THROT
        TS      PTC_FLG
        TS      TRANS_CMD
        CA      SENS_TLOI_SEC
        TS      TGO_SEC
        TCF     CG_UPDATE_DSKY

# ------------------------------------------------------------------------------
# DSKY Live Telemetry Register Formatter (N40, N62, N64, N67, N81)
# ------------------------------------------------------------------------------
CG_UPDATE_DSKY:
        CA      KEY_MODE
        AD      GM_FOUR
        BZF     CG_DSKY_HOLD            # Leave the registers to the crew during a V25 load
        CA      LAST_ALARM
        BZF     CG_DSKY_NORM
CG_DSKY_HOLD:
        QXCH    M_RET1
        RETURN
CG_DSKY_NORM:
        CA      DISP_NOUN
        AD      GM_N62
        BZF     CG_FMT_N62
        CA      DISP_NOUN
        AD      GM_N64
        BZF     CG_FMT_N64
        CA      DISP_NOUN
        AD      GM_N65
        BZF     CG_FMT_N65
        CS      DISP_NOUN
        AD      G_N81
        BZMF    CG_N81_UP
        CA      DISP_NOUN
        AD      GM_N67
        BZF     CG_FMT_N67

        # Default: NOUN 40 (Burn Monitor: R1=TIG/TGO s, R2=VG m/s, R3=dV m/s)
CG_FMT_N40:
        CA      TGO_SEC
        TS      DSKY_R1
        CA      VG_MPS
        TS      DSKY_R2
        CA      DV_MPS
        TS      DSKY_R3
        QXCH    M_RET1
        RETURN

CG_FMT_N62:
        # NOUN 62 (Velocity/Altitude Monitor: R1=Speed m/s, R2=Alt km, R3=Moon Range 100 km)
        CA      EN_SEP
        BZF     CG_N62_SM
        CA      EN_SHOWV                # On its own the capsule has only the CMC's navigation
        TS      DSKY_R1
        CA      EN_SHOWK
        TS      DSKY_R2
        CA      ZERO
        TS      DSKY_R3
        QXCH    M_RET1
        RETURN
CG_N62_SM:
        CA      SENS_VEL_MPS
        TS      DSKY_R1
        CA      SENS_ALT_KM
        TS      DSKY_R2
        CA      SENS_MOON_100K
        TS      DSKY_R3
        QXCH    M_RET1
        RETURN

CG_FMT_N64:
        # NOUN 64 (Entry Monitor from the CMC's navigation: R1=drag G x10, R2=speed m/s, R3=range to go km)
        CA      EN_SHOWG
        TS      DSKY_R1
        CA      EN_SHOWV
        TS      DSKY_R2
        CA      EN_SHOWR
        TS      DSKY_R3
        QXCH    M_RET1
        RETURN

CG_FMT_N65:
        # NOUN 65 (CMC clock: R1=hours, R2=minutes, R3=0.01 s)
        CA      G_6000
        TS      M_TMP2
        DCA     TIME2
        DV      M_TMP2
        TS      M_TMP0
        LXCH    DSKY_R3
        CA      G_60
        TS      M_TMP2
        CA      ZERO
        LXCH    M_TMP0
        DV      M_TMP2
        TS      DSKY_R1
        LXCH    DSKY_R2
        QXCH    M_RET1
        RETURN

CG_FMT_N67:
        # NOUN 67 (Final Phase Monitor from the CMC's navigation: R1=range to go km, R2=altitude 0.1 km, R3=speed m/s)
        CA      EN_SHOWR
        TS      DSKY_R1
        CA      EN_SHOWH
        TS      DSKY_R2
        CA      EN_SHOWV
        TS      DSKY_R3
        QXCH    M_RET1
        RETURN

CG_FMT_N81:
        # NOUN 81 (R1=VG m/s, R2=dV m/s, R3=range counter)
        CA      VG_MPS
        TS      DSKY_R1
        CA      DV_MPS
        TS      DSKY_R2
        CA      SENS_MOON_100K
        TS      DSKY_R3
        QXCH    M_RET1
        RETURN

# ---- Bank 05 Constants ----
GM_ONE:         DEC     -1
GM_FOUR:        DEC     -4
GM_FIVE:        DEC     -5
G_60:           DEC     60
G_6000:         DEC     6000
GM_16000:       DEC     -16000
G_P30:          DEC     30
G_P61:          DEC     61
G_P62:          DEC     62
G_P63:          DEC     63
G_P64:          DEC     64
G_P67:          DEC     67
G_P65:          DEC     65
GM_N62:         DEC     -62
GM_N64:         DEC     -64
GM_N65:         DEC     -65
G_N81:          DEC     81
GM_N67:         DEC     -67
G_BIT_STOP:     OCT     00002
G_CH14_PTC:     OCT     00010           # PTC_ROLL

CG_N81_UP:
        BZF     CG_FMT_N81
        CA      DISP_NOUN
        AD      GM_N93
        BZF     CG_FMT_N93
        TCF     CG_FMT_N40
CG_FMT_N93:
        # NOUN 93 (Platform torquing angles about X, Y, Z, 0.01 deg): the ones loaded, until V42 takes
        # them, and then how far it has turned each axis
        CA      GY_STEP
        BZF     CG_N93_IDLE
        TCF     CG_N93_TURN
CG_N93_IDLE:
        CA      GYX_HI
        BZF     CG_N93_1
        TCF     CG_N93_LOAD
CG_N93_1:
        CA      GYX_LO
        BZF     CG_N93_2
        TCF     CG_N93_LOAD
CG_N93_2:
        CA      GYY_HI
        BZF     CG_N93_3
        TCF     CG_N93_LOAD
CG_N93_3:
        CA      GYY_LO
        BZF     CG_N93_4
        TCF     CG_N93_LOAD
CG_N93_4:
        CA      GYZ_HI
        BZF     CG_N93_5
        TCF     CG_N93_LOAD
CG_N93_5:
        CA      GYZ_LO
        BZF     CG_N93_6
        TCF     CG_N93_LOAD
CG_N93_6:
CG_N93_TURN:
        DCA     GTX_HI
        DXCH    M_TMP0
        CA      GY_SEL
        TS      M_TMP2
        CA      GM_THREE
        TC      CG_TORQUED
        TS      DSKY_R1
        DCA     GTY_HI
        DXCH    M_TMP0
        CA      GTY_SEL
        TS      M_TMP2
        CA      GM_ONE
        TC      CG_TORQUED
        TS      DSKY_R2
        DCA     GTZ_HI
        DXCH    M_TMP0
        CA      GTZ_SEL
        TS      M_TMP2
        CA      GM_TWO
        TC      CG_TORQUED
        TS      DSKY_R3
        QXCH    M_RET1
        RETURN
CG_N93_LOAD:
        DCA     GYX_HI
        DXCH    M_TMP0
        CA      GYX_SGN
        TS      M_TMP2
        TC      CG_SCALE
        TS      DSKY_R1
        DCA     GYY_HI
        DXCH    M_TMP0
        CA      GYY_SGN
        TS      M_TMP2
        TC      CG_SCALE
        TS      DSKY_R2
        DCA     GYZ_HI
        DXCH    M_TMP0
        CA      GYZ_SGN
        TS      M_TMP2
        TC      CG_SCALE
        TS      DSKY_R3
        QXCH    M_RET1
        RETURN

# ---- M_TMP0/1 = pulses for this axis, M_TMP2 = its sign bit, A = -its step -> A = 0.01 deg ----
CG_TORQUED:
        AD      GY_STEP
        BZF     CT_LEFT
        BZMF    CT_BEFORE
        TCF     CG_SCALE
CT_BEFORE:
        CA      GY_STEP
        BZF     CG_SCALE
        CA      ZERO                    # Its turn is still to come
        RETURN
CT_LEFT:
        DCS     GY_HI                   # Take off what is still to come
        DAS     M_TMP0
        CA      GY_SEL
        TS      M_TMP2
CG_SCALE:
        # 0.0171661 per pulse: 281.25 for the high word, and 4500 / 16 / 16384 for the low
        CA      M_TMP1
        MP      G_4500
        TS      M_TMP1
        CA      M_TMP0
        MP      G_FOUR
        CA      M_TMP1
        AD      L
        AD      G_EIGHT
        MP      G_1024
        TS      M_TMP1
        CA      M_TMP0
        MP      G_281
        CA      M_TMP1
        AD      L
        TS      M_TMP1
        CA      M_TMP2
        MASK    G_MINUS
        BZF     CT_PLUS
        CS      M_TMP1
        RETURN
CT_PLUS:
        CA      M_TMP1
        RETURN
GM_TWO:         DEC     -2
GM_THREE:       DEC     -3
GM_N93:         DEC     -93
G_MINUS:        OCT     00400           # The sign bit of a gyro command
G_FOUR:         DEC     4
G_EIGHT:        DEC     8
G_281:          DEC     281
G_1024:         DEC     1024
G_4500:         DEC     4500

# ==============================================================================
# BANK 06 (SWITCHED 0o2000..0o3777): CDAP (10 Hz T5RUPT TVC + 16-JET SM RCS DAP)
# ==============================================================================
        BANK    06
        SETLOC  2000

        ROUTINE CDAP
CDAP_ENTRY:
        QXCH    I_RET0

        # Initialize previous CDU angles on very first 10 Hz tick
        CA      DAP_INIT_OK
        BZF     CD_FIRST_INIT
        TCF     CD_RUN
CD_FIRST_INIT:
        CA      CDUX
        TS      CDUX_PREV
        CA      CDUY
        TS      CDUY_PREV
        CA      CDUZ
        TS      CDUZ_PREV
        CA      D_ONE
        TS      DAP_INIT_OK
        TCF     CD_ZERO_ACT

CD_RUN:
        # 1. Errors and rates about the ship's own axes come from BODYAXES: X yaw, Y pitch, Z roll

        # 2. Check MANUAL_DIRECT mode on Channel 0o30 bits 3..2 (== 3 -> 0o14)
        READ    CHAN_MODE_FLAGS
        MASK    D_MODE_MASK
        AD      DM_MODE_MASK
        BZF     CD_MANUAL

        # P20: the stick commands rates, and the attitude is held with it centred
        CA      SUBPHASE
        AD      DM_SP_TDE
        BZF     CD_CREW

        # Attitude hold does the same in the other programs, between burns
        CA      ENG_IGN_FLG
        BZF     CD_CHK_HOLD
        TCF     CD_NOT_ENTRY
CD_CHK_HOLD:
        TS      STK_X
        TS      STK_Y
        TS      STK_Z
        XCH     HOLD_ON
        TS      I_TMP4                  # 1 = held on the last pass
        READ    CHAN_MODE_FLAGS
        MASK    D_MODE_MASK
        AD      DM_MODE_HOLD
        BZF     CD_HOLD_MODE
        TCF     CD_GUIDED
CD_HOLD_MODE:
        CA      P_RHC
        BZF     CD_STK_Q
        TCF     CD_STK_OUT
CD_STK_Q:
        CA      Q_RHC
        BZF     CD_STK_R
        TCF     CD_STK_OUT
CD_STK_R:
        CA      R_RHC
        BZF     CD_STK_IN
CD_STK_OUT:
        CA      SUBPHASE
        AD      DM_SP_COAST
        BZF     CD_END_PTC
        BZMF    CD_CREW                 # P15: the program steers again once the stick is let go
        TCF     CD_HOLD_LATER
CD_END_PTC:
        CA      ZERO                    # Taking the stick ends the PTC roll
        TS      PTC_FLG
        TCF     CD_LATCH
CD_STK_IN:
        CA      SUBPHASE
        AD      DM_SP_COAST
        BZF     CD_CHK_PTC
        TCF     CD_HOLD_LATER
CD_CHK_PTC:
        CA      PTC_FLG
        BZF     CD_LATCH
        TCF     CD_COAST
CD_HOLD_LATER:
        CA      SUBPHASE
        AD      DM_SP_ORBIT
        BZF     CD_LATCH                # P00 in lunar orbit
        CA      SUBPHASE
        AD      DM_SP_P30
        BZF     CD_LATCH
        BZMF    CD_GUIDED               # P15 with the stick centred, and the entry programs
        AD      DM_TWO                  # 16, 17 (P40) <= 0; 18 (P65 ENTRY_LOFT) > 0
        BZMF    CD_P40_P
        TCF     CD_GUIDED
CD_P40_P:
        CA      P_RHC                   # P40 turning to its burn attitude
        BZF     CD_P40_Q
        TCF     CD_CREW
CD_P40_Q:
        CA      Q_RHC
        BZF     CD_P40_R
        TCF     CD_CREW
CD_P40_R:
        CA      R_RHC
        BZF     CD_GUIDED
        TCF     CD_CREW
CD_LATCH:
        CA      D_ONE
        TS      HOLD_ON
        CA      I_TMP4
        BZF     CD_LATCH_NOW
        TCF     CD_CREW
CD_LATCH_NOW:
        CA      CDUX                    # Hold the attitude it has
        TS      CDUX_CMD
        CA      CDUY
        TS      CDUY_CMD
        CA      CDUZ
        TS      CDUZ_CMD
        TCF     CD_ZERO_ACT
CD_GUIDED:

        # 3. Coast / Lunar Orbit / Entry passive mode (SUBPHASE == 6, 9..15, or 18) -> zero SM/TVC actuators
        CA      SUBPHASE
        AD      DM_SP_P62
        BZF     CD_P62
        CA      SUBPHASE
        AD      DM_SP_COAST
        BZF     CD_COAST
        CA      SUBPHASE
        AD      DM_SP_ORBIT
        BZF     CD_LATCH
        BZMF    CD_NOT_ENTRY
        AD      DM_EXT_OFS
        BZF     CD_NOT_ENTRY            # 16: P40 slewing for a keyed burn
        BZMF    CD_ZERO_ACT             # 10..15: entry programs & P30
        AD      DM_ONE
        BZF     CD_NOT_ENTRY            # 17: P40 burning for a keyed burn
        TCF     CD_ZERO_ACT             # 18 (P65 ENTRY_LOFT): entry passive mode
CD_P62:
        CA      HAVE_ATT                # P62: hold the keyed separation attitude, if there is one
        BZF     CD_ZERO_ACT
CD_NOT_ENTRY:

        # 4. Powered Flight (ENG_IGN_FLG != 0) -> TVC Pitch/Yaw + Roll Hold
        CA      ENG_IGN_FLG
        BZF     CD_RCS_MODE

# ---- Powered TVC Mode (J-2 TLI & AJ10-137 SPS) ----
CD_TVC_MODE:
        # Zero pitch/yaw RCS during powered TVC so SM RCS never fights gimbal
        CA      ZERO
        TS      RCS_P_INT
        TS      RCS_Y_INT

        # -- Pitch TVC: PD + bounded integral trim. The stick (full = 1.1 deg/s) turns the thrust
        #    away from the program's attitude, and it stays where it is left --
        CA      Q_RHC
        MP      D_K160
        TS      I_TMP6
        AD      STK_Y
        TC      CD_CLAMP_ERR
        TS      STK_Y
        CA      DAP_ERR_Y
        TC      CD_CLAMP_ERR
        AD      STK_Y
        TC      CD_CLAMP_ERR
        TS      I_TMP0
        CA      DAP_RATE_Y
        SU      I_TMP6
        TC      CD_CLAMP_RATE
        TS      I_TMP1

        # Integral trim: GIMB_P_ACC += err / 128 (clamped +/-256)
        CA      I_TMP0
        MP      D_K128
        AD      GIMB_P_ACC
        TC      CD_CLAMP_ACC
        TS      GIMB_P_ACC

        # Kp term: err / 16
        CA      I_TMP0
        MP      D_K1024
        TS      I_TMP2
        # Kd term: rate * 2
        CA      I_TMP1
        AD      I_TMP1
        TS      I_TMP3
        # Ki term: acc / 16
        CA      GIMB_P_ACC
        MP      D_K1024
        AD      I_TMP2
        SU      I_TMP3
        TC      CD_CLAMP_63
        TS      GIMB_P_INT
        TS      DAP_FIRE_Y

        # -- Yaw TVC: PD + bounded integral trim --
        CA      R_RHC
        MP      D_K160
        TS      I_TMP6
        AD      STK_X
        TC      CD_CLAMP_ERR
        TS      STK_X
        CA      DAP_ERR_X
        TC      CD_CLAMP_ERR
        AD      STK_X
        TC      CD_CLAMP_ERR
        TS      I_TMP0
        CA      DAP_RATE_X
        SU      I_TMP6
        TC      CD_CLAMP_RATE
        TS      I_TMP1

        CA      I_TMP0
        MP      D_K128
        AD      GIMB_Y_ACC
        TC      CD_CLAMP_ACC
        TS      GIMB_Y_ACC

        CA      I_TMP0
        MP      D_K1024
        TS      I_TMP2
        CA      I_TMP1
        AD      I_TMP1
        TS      I_TMP3
        CA      GIMB_Y_ACC
        MP      D_K1024
        AD      I_TMP2
        SU      I_TMP3
        TC      CD_CLAMP_63
        TS      GIMB_Y_INT
        TS      DAP_FIRE_X

        # -- Roll Hold via SM/APS RCS (with deadband) --
        CA      P_RHC
        MP      D_K160
        TS      I_TMP6
        AD      STK_Z
        TC      CD_CLAMP_ERR
        TS      STK_Z
        CA      DAP_ERR_Z
        TC      CD_CLAMP_ERR
        AD      STK_Z
        TS      I_TMP0
        CA      DAP_RATE_Z
        SU      I_TMP6
        TS      I_TMP1
        TC      CD_ROLL_CTRL
        TS      RCS_R_INT
        TS      DAP_FIRE_Z
        TCF     CD_PACK_OUT

# ---- Unpowered 3-Axis SM RCS Phase-Plane Mode (TLI_PRE, P20 TD&E, P40 slew) ----
CD_RCS_MODE:
        CA      ZERO
        TS      GIMB_P_INT
        TS      GIMB_Y_INT

        # Always compute Roll SM RCS first (unrolls PTC cleanly from any angle!)
        CA      DAP_ERR_Z
        TS      I_TMP0
        CA      DAP_RATE_Z
        TS      I_TMP1
        TC      CD_ROLL_CTRL
        TS      RCS_R_INT
        TS      DAP_FIRE_Z

        # -- Pitch SM RCS (rate-limited PD phase-plane with deadband) --
        CA      DAP_ERR_Y
        TS      I_TMP0
        CA      DAP_RATE_Y
        TS      I_TMP1
        TC      CD_PY_CTRL
        TS      RCS_P_INT
        TS      DAP_FIRE_Y

        # -- Yaw SM RCS (rate-limited PD phase-plane with deadband) --
        CA      DAP_ERR_X
        TS      I_TMP0
        CA      DAP_RATE_X
        TS      I_TMP1
        TC      CD_PY_CTRL
        TS      RCS_Y_INT
        TS      DAP_FIRE_X
        TCF     CD_PACK_OUT

# ---- P20: rate command from the stick, attitude hold when it is centred ----
CD_CREW:
        CA      ZERO
        TS      GIMB_P_INT
        TS      GIMB_Y_INT
        # A turn about one body axis moves every gimbal, so all three angles to hold follow the ship
        CA      P_RHC
        BZF     CD_CR_Q
        TCF     CD_CR_FOLLOW
CD_CR_Q:
        CA      Q_RHC
        BZF     CD_CR_R
        TCF     CD_CR_FOLLOW
CD_CR_R:
        CA      R_RHC
        BZF     CD_CR_ROLL
CD_CR_FOLLOW:
        CA      CDUX
        TS      CDUX_CMD
        CA      CDUY
        TS      CDUY_CMD
        CA      CDUZ
        TS      CDUZ_CMD
        CA      ZERO
        TS      DAP_ERR_X
        TS      DAP_ERR_Y
        TS      DAP_ERR_Z
CD_CR_ROLL:
        # Roll
        CA      DAP_RATE_Z
        TS      I_TMP1
        CA      P_RHC
        BZF     CD_CR_HOLD
        TC      CD_STICK
        TS      RCS_R_INT
        TCF     CD_CR_PITCH
CD_CR_HOLD:
        CA      DAP_ERR_Z
        TS      I_TMP0
        TC      CD_ROLL_CTRL
        TS      RCS_R_INT
CD_CR_PITCH:
        CA      RCS_R_INT
        TS      DAP_FIRE_Z
        CA      DAP_RATE_Y
        TS      I_TMP1
        CA      Q_RHC
        BZF     CD_CP_HOLD
        TC      CD_STICK
        TS      RCS_P_INT
        TCF     CD_CR_YAW
CD_CP_HOLD:
        CA      DAP_ERR_Y
        TS      I_TMP0
        TC      CD_PY_CTRL
        TS      RCS_P_INT
CD_CR_YAW:
        CA      RCS_P_INT
        TS      DAP_FIRE_Y
        CA      DAP_RATE_X
        TS      I_TMP1
        CA      R_RHC
        BZF     CD_CY_HOLD
        TC      CD_STICK
        TS      RCS_Y_INT
        TCF     CD_CR_OUT
CD_CY_HOLD:
        CA      DAP_ERR_X
        TS      I_TMP0
        TC      CD_PY_CTRL
        TS      RCS_Y_INT
CD_CR_OUT:
        CA      RCS_Y_INT
        TS      DAP_FIRE_X
        TCF     CD_PACK_OUT

# ---- Manual Direct RHC Mode (P/Q/R_RHC counters -> TVC / SM RCS) ----
CD_MANUAL:
        CA      ZERO
        TS      HOLD_ON                 # Afterwards hold the attitude the crew leaves it in
        CA      Q_RHC                   # Pitch stick (-1024..+1024)
        MP      D_K1024                 # / 16 -> -64..+64
        TC      CD_CLAMP_63
        TS      I_TMP0
        CA      R_RHC                   # Yaw stick
        MP      D_K1024
        TC      CD_CLAMP_63
        TS      I_TMP1
        CA      P_RHC                   # Roll stick
        MP      D_K1024
        TC      CD_CLAMP_63
        TS      RCS_R_INT
        TS      DAP_FIRE_Z

        CA      ENG_IGN_FLG
        BZF     CD_MAN_RCS
        CA      I_TMP0
        TS      GIMB_P_INT
        TS      DAP_FIRE_Y
        CA      I_TMP1
        TS      GIMB_Y_INT
        TS      DAP_FIRE_X
        CA      ZERO
        TS      RCS_P_INT
        TS      RCS_Y_INT
        TCF     CD_PACK_OUT
CD_MAN_RCS:
        CA      I_TMP0
        TS      RCS_P_INT
        TS      DAP_FIRE_Y
        CA      I_TMP1
        TS      RCS_Y_INT
        TS      DAP_FIRE_X
        CA      ZERO
        TS      GIMB_P_INT
        TS      GIMB_Y_INT
        TCF     CD_PACK_OUT

# P00: hold the attitude, or once asked for, roll at the PTC rate with no other turn
CD_COAST:
        CA      PTC_FLG
        BZF     CD_LATCH
        CA      ZERO
        TS      GIMB_P_INT
        TS      GIMB_Y_INT
        TS      I_TMP0                  # No attitude to hold in pitch and yaw, only their rates
        CA      D_PTC_RATE
        SU      DAP_RATE_Z
        BZMF    CO_FAST
        TCF     CO_FIRE
CO_FAST:
        AD      D_THREE                 # Let a small excess turn on, as one pulse gives more
        BZMF    CO_SLOW
        CA      ZERO
        TCF     CO_ROLL
CO_SLOW:
        CA      D_PTC_RATE
        SU      DAP_RATE_Z
CO_FIRE:
        MP      D_MUL8
        LXCH    I_TMP3
        CA      I_TMP3
        TC      CD_CLAMP_63
CO_ROLL:
        TS      RCS_R_INT
        TS      DAP_FIRE_Z
        CA      DAP_RATE_Y
        TS      I_TMP1
        TC      CD_PY_CTRL
        TS      RCS_P_INT
        TS      DAP_FIRE_Y
        CA      ZERO
        TS      I_TMP0
        CA      DAP_RATE_X
        TS      I_TMP1
        TC      CD_PY_CTRL
        TS      RCS_Y_INT
        TS      DAP_FIRE_X
        TCF     CD_PACK_OUT

CD_ZERO_ACT:
        CA      ZERO
        TS      GIMB_P_INT
        TS      GIMB_Y_INT
        TS      RCS_P_INT
        TS      RCS_Y_INT
        TS      RCS_R_INT
        TS      DAP_FIRE_X
        TS      DAP_FIRE_Y
        TS      DAP_FIRE_Z

# ---- Pack All Hardware Output Channels (CH05, CH06, CH12, CH13) ----
CD_PACK_OUT:
        CA      EN_SEP                  # The entry autopilot owns CH05 and CH06 once separated
        BZF     CD_PACK_SM
        TCF     CD_PACK_SPS
CD_PACK_SM:
        # 1. CH05 (CHAN_PYJETS): Pitch RCS (bits 6..0) | Yaw RCS (bits 13..7)
        CA      RCS_P_INT
        TC      CD_TO_7BIT
        TS      I_TMP0
        CA      RCS_Y_INT
        TC      CD_TO_7BIT
        MP      D_SHL7
        LXCH    I_TMP1
        CA      I_TMP1
        AD      I_TMP0
        WRITE   CHAN_PYJETS

        # 2. CH06 (CHAN_ROLLJETS): Roll RCS (bits 6..0) | Axial Translation (bits 13..7)
        CA      RCS_R_INT
        TC      CD_TO_7BIT
        TS      I_TMP0
        CA      TRANS_CMD
        TC      CD_TO_7BIT
        MP      D_SHL7
        LXCH    I_TMP1
        CA      I_TMP1
        AD      I_TMP0
        WRITE   CHAN_ROLLJETS

CD_PACK_SPS:
        # 3. CH12 (CHAN_GIMBAL_CMD): Pitch TVC (bits 6..0) | ENG_ID (8..7) | IGN (9) | PTC (10)
        CA      GIMB_P_INT
        TC      CD_TO_7BIT
        TS      I_TMP0
        CA      ENG_ID
        MASK    D_MASK2
        MP      D_SHL7
        LXCH    I_TMP1
        CA      I_TMP1
        ADS     I_TMP0
        CA      ENG_IGN_FLG
        BZF     CD_C12_NOIGN
        CA      D_IGN_BIT
        ADS     I_TMP0
CD_C12_NOIGN:
        CA      PTC_FLG
        BZF     CD_C12_WR
        CA      D_PTC_BIT
        ADS     I_TMP0
CD_C12_WR:
        CA      I_TMP0
        WRITE   CHAN_GIMBAL_CMD

        # 4. CH13 (CHAN_RADAR_CTRL): Yaw TVC (bits 6..0) | Throttle (bits 13..7)
        CA      GIMB_Y_INT
        TC      CD_TO_7BIT
        TS      I_TMP0
        CA      ENG_THROT
        MASK    D_MASK7
        MP      D_SHL7
        LXCH    I_TMP1
        CA      I_TMP1
        AD      I_TMP0
        WRITE   CHAN_RADAR_CTRL

        QXCH    I_RET0
        RETURN

# ---- SM RCS Pitch/Yaw Rate-Limited Phase-Plane Control (I_TMP0=err, I_TMP1=rate -> A) ----
CD_PY_CTRL:
        QXCH    I_RET1
        # Clamp rate to +/-256 first so SU I_TMP1 and MP D_MUL8 never overflow
        CA      I_TMP1
        TC      CD_CLAMP_RATE
        TS      I_TMP1
        # Deadband check: |err| <= 32 (~0.35 deg) AND |rate| <= 1 (~0.11 deg/s) -> 0
        CA      I_TMP0
        BZMF    PY_ENEG
        TCF     PY_EABS
PY_ENEG:
        CS      I_TMP0
PY_EABS:
        AD      DM_32
        BZMF    PY_CHK_RDB
        TCF     PY_ACTIVE
PY_CHK_RDB:
        CA      I_TMP1
        BZMF    PY_RNEG
        TCF     PY_RABS
PY_RNEG:
        CS      I_TMP1
PY_RABS:
        AD      DM_ONE
        BZMF    PY_ZERO
PY_ACTIVE:
        # Target rate = clamp(err / 128, -28, +28) (~3.0 deg/s max, zero-overshoot for docked stack)
        CA      I_TMP0
        MP      D_K128
        TC      CD_CLAMP_28
        TS      I_TMP2
        BZF     PY_CREEP
        TCF     PY_RATE_ERR
PY_CREEP:
        # Outside the deadband but under 1.4 deg: still close at one count (0.11 deg/s)
        CA      I_TMP0
        BZMF    PY_CREEP_NEG
        AD      DM_32
        BZMF    PY_RATE_ERR
        CA      D_ONE
        TS      I_TMP2
        TCF     PY_RATE_ERR
PY_CREEP_NEG:
        AD      D_32
        BZMF    PY_CREEP_M1
        TCF     PY_RATE_ERR
PY_CREEP_M1:
        CS      D_ONE
        TS      I_TMP2
PY_RATE_ERR:
        CA      I_TMP2
        SU      I_TMP1                  # rate_err = rate_cmd - rate
        TS      I_TMP2
        # Deadzone on tiny rate error if |err| <= 64 (~0.7 deg) and rate_err == 0
        CA      I_TMP2
        BZF     PY_ZERO
        # Proportional torque command: clamp(rate_err * 8, -63, +63)
        CA      I_TMP2
        MP      D_MUL8
        LXCH    I_TMP3
        CA      I_TMP3
        TC      CD_CLAMP_63
        QXCH    I_RET1
        RETURN
PY_ZERO:
        CA      ZERO
        QXCH    I_RET1
        RETURN

# ---- SM RCS Roll Rate-Limited Phase-Plane Control (I_TMP0=err, I_TMP1=rate -> A) ----
CD_ROLL_CTRL:
        QXCH    I_RET1
        # Clamp rate to +/-256 first so SU I_TMP1 and MP D_MUL8 never overflow
        CA      I_TMP1
        TC      CD_CLAMP_RATE
        TS      I_TMP1
        CA      I_TMP0
        BZMF    RL_ENEG
        TCF     RL_EABS
RL_ENEG:
        CS      I_TMP0
RL_EABS:
        AD      DM_32
        BZMF    RL_CHK_RDB
        TCF     RL_ACTIVE
RL_CHK_RDB:
        CA      I_TMP1
        BZMF    RL_RNEG
        TCF     RL_RABS
RL_RNEG:
        CS      I_TMP1
RL_RABS:
        AD      DM_ONE
        BZMF    RL_ZERO
RL_ACTIVE:
        # Target rate = err / 128 as in pitch and yaw, so that a turn on all axes goes straight, but
        # err / 32 up to 3 counts for the last 4 degrees
        CA      I_TMP0
        MP      D_K128
        TS      I_TMP2
        CCS     I_TMP2
        TCF     RL_FAR
        TCF     RL_NEAR
        TCF     RL_FAR
RL_NEAR:
        CA      I_TMP0
        MP      D_K512
        TC      CD_CLAMP_3
        TCF     RL_TARGET
RL_FAR:
        AD      DM_TWO                  # CCS left |err / 128| - 1
        BZF     RL_FAR_OK
        BZMF    RL_NEAR
RL_FAR_OK:
        CA      I_TMP2
        TC      CD_CLAMP_28
RL_TARGET:
        SU      I_TMP1
        TS      I_TMP2
        # The least one jet pulse turns the light ship is 5 counts of rate: leave less than half alone
        BZMF    RL_RE_NEG
        COM
RL_RE_NEG:
        AD      D_THREE
        BZMF    RL_FIRE
        TCF     RL_ZERO
RL_FIRE:
        CA      I_TMP2
        MP      D_MUL8
        LXCH    I_TMP3
        CA      I_TMP3
        TC      CD_CLAMP_63
        QXCH    I_RET1
        RETURN
RL_ZERO:
        CA      ZERO
        QXCH    I_RET1
        RETURN

# ---- CD_STICK: A = stick (+/-1024 = 1.76 deg/s), I_TMP1 = rate -> A = jet torque ----
CD_STICK:
        MP      D_K256
        SU      I_TMP1
        MP      D_MUL8
        LXCH    I_TMP3
        CA      I_TMP3
        TCF     CD_CLAMP_63

# ---- ISR-Safe Clamping & 7-Bit Packing Helpers ----
CD_CLAMP_ERR:
        TS      I_TMP5
        BZMF    CCE_LO
        AD      DM_ERR_LIM
        BZMF    CCE_RET
        CA      D_ERR_LIM
        RETURN
CCE_LO: CA      I_TMP5
        AD      D_ERR_LIM
        BZMF    CCE_MIN
CCE_RET:
        CA      I_TMP5
        RETURN
CCE_MIN:
        CS      D_ERR_LIM
        RETURN

CD_CLAMP_RATE:
        TS      I_TMP5
        BZMF    CCR_LO
        AD      DM_RATE_LIM
        BZMF    CCR_RET
        CA      D_RATE_LIM
        RETURN
CCR_LO: CA      I_TMP5
        AD      D_RATE_LIM
        BZMF    CCR_MIN
CCR_RET:
        CA      I_TMP5
        RETURN
CCR_MIN:
        CS      D_RATE_LIM
        RETURN

CD_CLAMP_ACC:
        TS      I_TMP5
        AD      DM_ACC_LIM
        BZMF    CCA_LO
        CA      D_ACC_LIM
        RETURN
CCA_LO: CA      I_TMP5
        AD      D_ACC_LIM
        BZMF    CCA_MIN
        CA      I_TMP5
        RETURN
CCA_MIN:
        CS      D_ACC_LIM
        RETURN

CD_CLAMP_28:
        TS      I_TMP5
        AD      DM_28
        BZMF    CC28_LO
        CA      D_28
        RETURN
CC28_LO:
        CA      I_TMP5
        AD      D_28
        BZMF    CC28_MIN
        CA      I_TMP5
        RETURN
CC28_MIN:
        CS      D_28
        RETURN

CD_CLAMP_3:
        TS      I_TMP5
        AD      DM_THREE
        BZMF    CC3_LO
        CA      D_THREE
        RETURN
CC3_LO:
        CA      I_TMP5
        AD      D_THREE
        BZMF    CC3_MIN
        CA      I_TMP5
        RETURN
CC3_MIN:
        CS      D_THREE
        RETURN

CD_CLAMP_63:
        TS      I_TMP5
        AD      DM_63
        BZMF    CC63_LO
        CA      D_63
        RETURN
CC63_LO:
        CA      I_TMP5
        AD      D_63
        BZMF    CC63_MIN
        CA      I_TMP5
        RETURN
CC63_MIN:
        CS      D_63
        RETURN

CD_TO_7BIT:
        BZMF    C7_NEG
        MASK    D_MASK7
        RETURN
C7_NEG: BZF     C7_ZERO
        AD      D_ONE                   # 1's comp -> 2's comp
        MASK    D_MASK7
        RETURN
C7_ZERO:
        CA      ZERO
        RETURN

D_ONE:          DEC     1
DM_ONE:         DEC     -1
D_THREE:        DEC     3
DM_THREE:       DEC     -3
DM_TWO:         DEC     -2
D_28:           DEC     28
DM_28:          DEC     -28
D_32:           DEC     32
DM_32:          DEC     -32
D_63:           DEC     63
DM_63:          DEC     -63
DM_1365:        DEC     -1365           # 15 deg roll gate
D_ERR_LIM:      DEC     2048
DM_ERR_LIM:     DEC     -2048
D_RATE_LIM:     DEC     256
DM_RATE_LIM:    DEC     -256
D_ACC_LIM:      DEC     256
DM_ACC_LIM:     DEC     -256
D_K128:         DEC     128             # / 128
D_K160:         DEC     160
D_K256:         DEC     256             # / 64
D_K512:         DEC     512             # / 32
D_K1024:        DEC     1024            # / 16
D_MUL8:         DEC     8
D_SHL7:         DEC     128
D_MASK2:        OCT     00003
D_MASK7:        OCT     00177
D_MODE_MASK:    OCT     00014
DM_MODE_MASK:   OCT     77763
DM_MODE_HOLD:   DEC     -4              # Mode 1 (attitude hold) in bits 3..2
D_IGN_BIT:      OCT     01000
D_PTC_BIT:      OCT     02000
D_PTC_RATE:     DEC     3               # 0.3 deg/s in CDU counts each 0.1 s
DM_SP_TDE:      DEC     ${-CISLUNAR_SUBPHASE.TDE}
DM_SP_COAST:    DEC     ${-CISLUNAR_SUBPHASE.COAST}
DM_SP_ORBIT:    DEC     ${-CISLUNAR_SUBPHASE.LUNAR_ORBIT}
DM_SP_P30:      DEC     ${-CISLUNAR_SUBPHASE.EXT_DV}
DM_SP_P62:      DEC     ${-CISLUNAR_SUBPHASE.SM_SEP}
DM_EXT_OFS:     DEC     ${CISLUNAR_SUBPHASE.LUNAR_ORBIT - CISLUNAR_SUBPHASE.EXT_SLEW}

# ==============================================================================
# BANK 24 (SWITCHED 0o2000..0o3777): BODYAXES, for CDAP
# ==============================================================================
        BANK    24
        SETLOC  2000
${CMC_BODY_AXES_SOURCE}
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
        CA      DSKY_R1H
        TS      I_D5HI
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
        CA      DSKY_R2H
        TS      I_D5HI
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
        CA      DSKY_R3H
        TS      I_D5HI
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
        CA      ZERO                    # PRO has ended any V25 load
        TS      DSKY_R1H
        TS      DSKY_R2H
        TS      DSKY_R3H
        QXCH    I_RET0
        RETURN

DSKY_LAMPS_SUB:
        CA      Y_REL12
        TS      I_TMP0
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

# ---- KEYPROC: Authentic Block II Cislunar Keypad Decoder (KEYRUPT1) ----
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
        # Valid programs: 00, 15, 20, 30, 40, 61, 62, 63, 64, 67. A new one ends the PTC roll
        CA      ZERO
        TS      PTC_FLG
        CA      KEY_BUF
        BZF     KP_SET_P00
        AD      YM_P15
        BZF     KP_SET_P15
        CA      KEY_BUF
        AD      YM_P20
        BZF     KP_SET_P20
        CA      KEY_BUF
        AD      YM_P30
        BZF     KP_SET_P30
        CA      KEY_BUF
        AD      YM_P40
        BZF     KP_SET_P40
        CA      KEY_BUF
        AD      YM_P61
        BZF     KP_SET_P61
        CA      KEY_BUF
        AD      YM_P62
        BZF     KP_SET_P62
        CA      KEY_BUF
        AD      YM_P63
        BZF     KP_SET_P63
        CA      KEY_BUF
        AD      YM_P64
        BZF     KP_SET_P64
        CA      KEY_BUF
        AD      YM_P67
        BZF     KP_SET_P67
        CA      Y_ONE
        TS      DSKY_OPRERR
        CA      ZERO
        TS      KEY_MODE
        TS      DSKY_FLASH
        TCF     KP_REFRESH

KP_SET_P00:
        CA      ZERO
        TS      PROG_ID
        CA      Y_SP_COAST
        TS      SUBPHASE
        TCF     KP_PROG_OK
KP_SET_P15:
        CA      Y_P15
        TS      PROG_ID
        CA      ZERO
        TS      SUBPHASE
        TCF     KP_PROG_OK
KP_SET_P20:
        CA      Y_P20
        TS      PROG_ID
        CA      Y_SP_TDE
        TS      SUBPHASE
        CA      CDUX                    # Hold the attitude as it is now
        TS      CDUX_CMD
        CA      CDUY
        TS      CDUY_CMD
        CA      CDUZ
        TS      CDUZ_CMD
        TCF     KP_PROG_OK
KP_SET_P30:
        CA      SUBPHASE
        AD      YM_EXTDV
        BZF     KP_P30_SEL
        CA      SUBPHASE
        AD      YM_EXTSLEW
        BZF     KP_P30_SEL              # Back from P40 to key again: it is not a place to resume
        CA      SUBPHASE
        AD      YM_EXTBURN
        BZF     KP_P30_SEL
        CA      SUBPHASE
        TS      EXT_RET                 # Resume here once the burn is over
KP_P30_SEL:
        CA      Y_P30
        TS      PROG_ID
        CA      Y_SP_P30
        TS      SUBPHASE
        TCF     KP_PROG_OK
KP_SET_P40:
        CA      SUBPHASE
        AD      YM_EXTDV
        BZF     KP_P40_EXT              # From P30: fly the keyed burn
        CA      Y_ONE
        TS      DSKY_OPRERR             # P40 has nothing to fly without P30
        CA      ZERO
        TS      KEY_MODE
        TS      DSKY_FLASH
        TCF     KP_REFRESH
KP_P40_EXT:
        CA      Y_P40
        TS      PROG_ID
        CA      Y_SP_EXTSLEW
        TS      SUBPHASE
        TCF     KP_PROG_OK
KP_SET_P61:
        CA      Y_P61
        TS      PROG_ID
        CA      Y_SP_P61
        TS      SUBPHASE
        TCF     KP_PROG_OK
KP_SET_P62:
        CA      Y_P62
        TS      PROG_ID
        CA      Y_SP_P62
        TS      SUBPHASE
        TCF     KP_PROG_OK
KP_SET_P63:
        CA      Y_P63
        TS      PROG_ID
        CA      Y_SP_P63
        TS      SUBPHASE
        TCF     KP_PROG_OK
KP_SET_P64:
        CA      Y_P64
        TS      PROG_ID
        CA      Y_SP_P64
        TS      SUBPHASE
        TCF     KP_PROG_OK
KP_SET_P67:
        CA      Y_P67
        TS      PROG_ID
        CA      Y_SP_P67
        TS      SUBPHASE
KP_PROG_OK:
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
        AD      YM_V25
        BZF     KP_START_V25
        CA      DSKY_VERB
        AD      YM_V42
        BZF     KP_START_V42
        CA      DSKY_VERB
        AD      YM_V79
        BZF     KP_START_V79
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

        TCF     KP_REFRESH

KP_START_V42:
        CA      Y_ONE
        TS      GY_REQ
        TCF     KP_PROG_OK

# V79: start the passive thermal control roll, from P00 only
KP_START_V79:
        CA      SUBPHASE
        AD      YM_SP_COAST
        BZF     KP_V79_OK
        CA      Y_ONE
        TS      DSKY_OPRERR
        CA      ZERO
        TS      KEY_MODE
        TCF     KP_REFRESH
KP_V79_OK:
        CA      Y_ONE
        TS      PTC_FLG
        TCF     KP_PROG_OK

KP_START_V25:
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
YM_V25:         DEC     -25
YM_V42:         DEC     -42
YM_V79:         DEC     -79
YM_SP_COAST:    DEC     ${-CISLUNAR_SUBPHASE.COAST}
Y_FOUR:         DEC     4
YM_EXTDV:       DEC     ${-CISLUNAR_SUBPHASE.EXT_DV}
YM_EXTSLEW:     DEC     ${-CISLUNAR_SUBPHASE.EXT_SLEW}
YM_EXTBURN:     DEC     ${-CISLUNAR_SUBPHASE.EXT_BURN}
Y_SP_EXTSLEW:   DEC     ${CISLUNAR_SUBPHASE.EXT_SLEW}
Y_P15:          DEC     15
YM_P15:         DEC     -15
Y_P20:          DEC     20
YM_P20:         DEC     -20
Y_P30:          DEC     30
YM_P30:         DEC     -30
Y_P40:          DEC     40
YM_P40:         DEC     -40
Y_P61:          DEC     61
YM_P61:         DEC     -61
Y_P62:          DEC     62
YM_P62:         DEC     -62
Y_P63:          DEC     63
YM_P63:         DEC     -63
Y_P64:          DEC     64
YM_P64:         DEC     -64
Y_P67:          DEC     67
YM_P67:         DEC     -67
Y_SP_TDE:       DEC     ${CISLUNAR_SUBPHASE.TDE}
Y_SP_COAST:     DEC     ${CISLUNAR_SUBPHASE.COAST}
Y_SP_P61:       DEC     ${CISLUNAR_SUBPHASE.ENTRY_PREP}
Y_SP_P62:       DEC     ${CISLUNAR_SUBPHASE.SM_SEP}
Y_SP_P63:       DEC     ${CISLUNAR_SUBPHASE.ENTRY_INIT}
Y_SP_P64:       DEC     ${CISLUNAR_SUBPHASE.ENTRY_POST05G}
Y_SP_P67:       DEC     ${CISLUNAR_SUBPHASE.ENTRY_FINAL}
Y_SP_P30:       DEC     ${CISLUNAR_SUBPHASE.EXT_DV}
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

# ==============================================================================
# BANK 10 (SWITCHED 0o2000..0o3777): V25 DATA LOADS & P40 FOR A KEYED BURN
# ==============================================================================
        BANK    10
        SETLOC  2000

${loadProcSource(["EXT_CDUZ", "EXT_CDUY", "EXT_CDUX"], CMC_NOUN_TESTS, CMC_NOUN_COMMITS)}# ---- LD_GYRO: I_TMP2 = angle in 0.1 deg, I_TMP3 = thousandths -> LD_DPH/LD_DPL = pulses ----
LD_GYRO:
        CA      I_TMP2
        MP      P_582
        DXCH    LD_DPH
        CA      I_TMP2
        MP      P_K542
        TS      I_TMP4
        CA      I_TMP3
        MP      P_FIVE
        LXCH    I_TMP5
        CA      I_TMP3
        MP      P_K825
        AD      I_TMP4
        AD      I_TMP5
        TS      I_TMP2
        CA      ZERO
        LXCH    I_TMP2
        DAS     LD_DPH
        RETURN

# ---- LD_GSIGN: A = sign (1 plus, 2 minus) -> A = gyro sign bit ----
LD_GSIGN:
        AD      PM_ONE
        BZF     LG_PLUS
        CA      P_GY_MINUS
        RETURN
LG_PLUS:
        CA      ZERO
        RETURN

# ---- V42: torque the platform to its new alignment, axis by axis (10 Hz, main thread) ----
        ROUTINE GYROTORQ
GYRO_ENTRY:
        QXCH    M_RET1
        CA      GY_REQ
        BZF     GY_RUN
        TS      GY_STEP                 # Also 1
        CA      ZERO
        TS      GY_REQ
        ZL
        DXCH    GYY_HI                  # A second V42 finds nothing to torque
        DXCH    GTY_HI
        DCA     GTY_HI
        DXCH    GY_HI
        CA      GYY_SGN
        AD      P_GY_Y
        TS      GY_SEL
GY_RUN:
        CA      GY_STEP
        BZF     GY_OUT
        CA      GY_HI
        BZMF    GY_LOW
        TCF     GY_FULL
GY_LOW:
        CA      GY_LO
        BZMF    GY_NEXT                 # This axis is done
        AD      PM_320
        BZMF    GY_LAST
GY_FULL:
        CA      P_320                   # 3200 pulses per second
        TS      M_TMP0
        CA      GY_LO
        AD      PM_320
        BZF     GY_LO_ZERO
        BZMF    GY_BORROW
        TS      GY_LO
        TCF     GY_SEND
GY_LO_ZERO:
        CA      ZERO
        TS      GY_LO
        TCF     GY_SEND
GY_BORROW:
        AD      P_8192
        AD      P_8192
        TS      GY_LO
        CA      GY_HI
        AD      PM_ONE
        TS      GY_HI
        TCF     GY_SEND
GY_LAST:
        CA      GY_LO
        TS      M_TMP0
        CA      ZERO
        TS      GY_LO
GY_SEND:
        CA      PYRO_CH14               # Axis and enable first: the counter drains at any moment
        AD      GY_SEL
        WRITE   CHAN_DPS_THROTTLE
        CA      M_TMP0
        TS      GYROCMD
        TCF     GY_OUT

GY_NEXT:
        CCS     GY_STEP                 # The axis done, less one
        INCR    GY_STEP
        BZF     GY_LOAD_Z
        AD      PM_ONE
        BZF     GY_LOAD_X
        NOOP                            # Takes the time that saving a sign takes the others
        CA      ZERO
        TS      GY_STEP
        CA      PYRO_CH14
        WRITE   CHAN_DPS_THROTTLE
        TCF     GY_OUT
GY_LOAD_Z:
        DCA     GYZ_HI
        DXCH    GY_HI                   # Leaves zero: the axis before is done
        DXCH    GYZ_HI
        DXCH    GTZ_HI
        CA      GYZ_SGN
        AD      P_GY_Z
        XCH     GY_SEL
        TS      GTY_SEL
        TCF     GY_OUT
GY_LOAD_X:
        DCA     GYX_HI
        DXCH    GY_HI                   # Leaves zero: the axis before is done
        DXCH    GYX_HI
        DXCH    GTX_HI
        CA      GYX_SGN
        AD      P_GY_X
        XCH     GY_SEL
        TS      GTZ_SEL
GY_OUT:
        QXCH    M_RET1
        RETURN

P_GY_X:         OCT     01100
P_GY_Y:         OCT     01200

# ---- P40 for a keyed burn: 10 Hz, main thread ----
        ROUTINE P40EXTDV
P40X_ENTRY:
        QXCH    M_RET1
        CA      SUBPHASE
        AD      PM_16
        BZF     PX_SLEW
        AD      PM_ONE
        BZF     PX_BURN
        CA      ZERO
        TS      PX_CUT
        QXCH    M_RET1
        RETURN

PX_SLEW:
        CA      ZERO
        TS      ENG_IGN_FLG
        TS      ENG_THROT               # The SPS has none: it is on or off
        TS      PX_CUT
        TS      PX_SUM
        TS      PX_N
        TS      TRANS_CMD
        TS      PTC_FLG
        TS      DV_HI
        TS      DV_LO
        CA      P_TWO
        TS      ENG_ID                  # Pre-select SPS
        CA      PYRO_CH14
        MASK    P_NOT_PTC
        TS      PYRO_CH14
        WRITE   CHAN_DPS_THROTTLE
        CA      SENS_CH30
        MASK    P_BIT_STOP
        BZF     PX_END                  # Crew stopped the burn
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

${IGNITION_COUNTDOWN_SOURCE}${CMC_POINTING_SOURCE}PX_IGNITE:
        CA      ZERO
        TS      GIMB_P_ACC
        TS      GIMB_Y_ACC
        TS      PHASE_TICKS
        CA      P_ONE
        TS      ENG_IGN_FLG
        CA      P_SP_BURN
        TS      SUBPHASE
        CA      P_SPS_ON
        WOR     CHAN_GIMBAL_CMD         # Light it now, not at the DAP's next pass
        TCF     PX_TGO

PX_BURN:
        CA      SENS_CH30
        MASK    P_BIT_STOP
        BZF     PX_END
        CA      SENS_CH33
        MASK    P_BIT_SPSLOW
        BZF     PX_END
        CA      PX_CUT
        BZF     PX_MEASURE
        TCF     PX_END                  # The timer stopped the engine
PX_MEASURE:
        # Pulses gained over the last PX_N passes: what the thrust is doing
        CA      M_PZ
        ADS     PX_SUM
        INCR    PX_N
        CA      VG_HI
        BZMF    PX_CHK_LO
        TCF     PX_WINDOW
PX_CHK_LO:
        CA      VG_LO
        AD      PM_40                   # More than any pass can gain
        BZMF    PX_TIME
        TCF     PX_WINDOW
PX_TIME:
        # Time to go (cs) = pulses to gain x 10 x PX_N / PX_SUM, to the nearest
        CA      PX_SUM
        BZMF    PX_TGO                  # No thrust felt yet
        CA      PX_N
        MP      P_TEN
        LXCH    M_TMP0
        CA      M_TMP0
        MP      VG_LO
        LXCH    M_TMP1
        CA      PX_SUM
        MP      P_8192                  # x 1/2
        ADS     M_TMP1
        CA      ZERO
        LXCH    M_TMP1
        DV      PX_SUM
        AD      PM_LEAD
        TS      M_TMP0
        BZMF    PX_END                  # Nothing left to gain
        # Stop the engine by TIME3 if that comes before the next pass
        INHINT
        CA      TIME3
        AD      M_TMP0
        AD      PM_MAX
        BZMF    PX_ARM
        RELINT
        TCF     PX_WINDOW
PX_ARM:
        CA      TIME3
        AD      M_TMP0
        TS      PX_REARM
        CS      M_TMP0
        AD      P_MAX
        AD      P_ONE
        TS      TIME3
        CA      P_ONE
        TS      PX_CUT
        RELINT
        TCF     PX_TGO
PX_WINDOW:
        # At 16 passes count each for half: the average then follows the falling mass
        CA      PX_N
        AD      PM_15
        BZMF    PX_TGO
        CA      PX_SUM
        MP      P_8192
        TS      PX_SUM
        CA      P_EIGHT
        TS      PX_N
PX_TGO:
        CA      VG_MPS
        MP      P_INV23
        TS      TGO_SEC
        TCF     PX_EXIT

PX_REFUSE:
        CA      P_ALM_1703              # No usable ignition: too late, not pointed, or data missing
        TS      LAST_ALARM
PX_END:
        CA      ZERO
        TS      ENG_IGN_FLG
        TS      ENG_ID
        TS      PX_CUT
        TS      TGO_SEC
        TS      PHASE_TICKS
        TS      GIMB_P_ACC
        TS      GIMB_Y_ACC
        TS      HAVE_TIG
        TS      HAVE_ATT
        TS      HAVE_VG
        TS      PROG_ID
        INHINT
        WRITE   CHAN_GIMBAL_CMD
        WRITE   CHAN_RADAR_CTRL
        RELINT
        CA      EXT_RET
        TS      SUBPHASE
PX_EXIT:
        QXCH    M_RET1
        RETURN

${KEYED_BURN_ABS_SOURCE}${KEYED_BURN_CONSTANTS_SOURCE}PM_16:          DEC     ${-CISLUNAR_SUBPHASE.EXT_SLEW}
P_SP_BURN:      DEC     ${CISLUNAR_SUBPHASE.EXT_BURN}
PM_15:          DEC     -15
PM_40:          DEC     -40
PM_LEAD:        DEC     ${-SPS_CUTOFF_LEAD_CS}
PM_MAX:         DEC     -16383
P_EIGHT:        DEC     8
P_SPS_ON:       OCT     01400           # SPS selected, ignition
PM_N93:         DEC     -93
PM_N95:         DEC     -95
P_521:          DEC     521
P_K0256:        DEC     420             # 0.02564 x 16384
P_K2103:        DEC     3445            # 0.21026 x 16384
P_FIVE:         DEC     5
P_320:          DEC     320
PM_320:         DEC     -320
P_582:          DEC     582
P_K542:         DEC     8883            # 0.542 x 16384
P_K825:         DEC     13524           # 0.82542 x 16384
P_GY_MINUS:     OCT     00400
P_GY_Z:         OCT     01300
P_INV23:        DEC     7123            # (1/2.3) x 16384
P_BIT_STOP:     OCT     00002
P_BIT_SPSLOW:   OCT     00004
P_NOT_PTC:      OCT     77767
P_ALM_1703:     OCT     01703
${LOAD_BREAK_SOURCE}
${ENTRY_BANKS_SOURCE}
`;

let cachedColossusCislunarRom: AgcRomImage | null = null;

/**
 * Assemble and return the clean-room Block II `COLOSSUS-249` ROM image
 * (cached after first assembly for instant preset resets & worker startups).
 */
export function buildColossusCislunarRom(): AgcRomImage {
  if (!cachedColossusCislunarRom) {
    cachedColossusCislunarRom = assembleAgc(
      COLOSSUS_CISLUNAR_SOURCE + COLOSSUS_LAUNCH_SOURCE + COLOSSUS_INJECTION_SOURCE,
      { name: "COLOSSUS-249", version: "1.0.0" }
    );
  }
  return cachedColossusCislunarRom;
}
