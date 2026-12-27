/**
 * Apollo 11 Lunar Module (LM-5 Eagle) Propulsion Systems:
 * 1. Descent Propulsion System (TRW LMDE) with deep throttling, valve/chamber lag,
 *    throttle-dependent vacuum Isp, and rate-limited 2-axis slow trim gimbal.
 * 2. Reaction Control System (16 Marquardt R-4D 445 N thrusters in 4 Ascent Stage quads)
 *    driven directly by Block II AGC output channels `0o5` and `0o6`.
 *
 * AGC Channel Mapping Note (NASA LM Axes vs. Perilune Right-Handed Body Frame):
 * - In NASA's LM-fixed frame, `+X` was the vertical thrust axis (called "Roll"), so
 *   Block II channel `0o5` (`CHAN_PYJETS`) controlled the 8 vertical jets (producing
 *   moments about the two horizontal axes) and channel `0o6` (`CHAN_ROLLJETS`) controlled
 *   the 8 horizontal jets (producing moments about the thrust axis).
 * - In Perilune's right-handed ENU-aligned Body frame (`+X` Forward / Roll, `+Y` Port /
 *   Pitch, `+Z` Up / DPS Thrust / Yaw), those exact physical 16 nozzles map identically:
 *   - Channel `0o5` (bits 0..7): 8 vertical (`+-Z`) jets -> pure Pitch (`+Y`) & Roll (`+X`) couples.
 *   - Channel `0o6` (bits 0..7): 8 horizontal (`+-X`, `+-Y`) jets -> pure Yaw (`+Z`) couples.
 */

import {
  AgcChannelIds,
  DEG_TO_RAD,
  STANDARD_G0,
  type DpsState,
  type RcsJetState,
  type RcsQuadId,
  type Vec3,
} from "../contracts";
import { clamp, vecCross, vecSub } from "./vecMath";

// ---------------------------------------------------------------------------
// Descent Propulsion System (TRW LMDE) constants
// ---------------------------------------------------------------------------

/** Maximum vacuum thrust of the TRW LMDE Descent Engine (N; ~10,125 lbf). */
export const DPS_MAX_THRUST_N = 45_040;

/** Minimum stable deep-throttled fraction when ignited (10% of FTP). */
export const DPS_MIN_THROTTLE = 0.1;

/** First-order valve & combustion chamber thrust response time constant (s). */
export const DPS_THROTTLE_LAG_SEC = 0.12;

/** Vacuum specific impulse at minimum throttle (s). */
export const DPS_ISP_MIN_SEC = 305;

/** Vacuum specific impulse at full throttle position (s). */
export const DPS_ISP_MAX_SEC = 311;

/** Maximum slow trim gimbal deflection in pitch and roll (+-6 deg, rad). */
export const DPS_GIMBAL_MAX_RAD = 6 * DEG_TO_RAD;

/** Electromechanical slow trim gimbal slew rate limit (0.2 deg/s, rad/s). */
export const DPS_GIMBAL_RATE_RAD_PER_SEC = 0.2 * DEG_TO_RAD;

/** DPS gimbal pivot / thrust application point in LM structural body frame (m). */
export const DPS_NOZZLE_PIVOT_BODY_M: Vec3 = [0, 0, -1.65];

// ---------------------------------------------------------------------------
// Reaction Control System (16 x Marquardt R-4D thrusters) constants
// ---------------------------------------------------------------------------

/** Nominal vacuum thrust per LM RCS thruster (N; ~100 lbf). */
export const RCS_JET_THRUST_N = 445;

/** Effective vacuum specific impulse of LM RCS hypergolic thrusters (s). */
export const RCS_ISP_SEC = 290;

/** Propellant mass flow rate per firing RCS thruster (kg / s). */
export const RCS_MASS_FLOW_PER_JET_KG_S = RCS_JET_THRUST_N / (RCS_ISP_SEC * STANDARD_G0);

/** Minimum impulse bit duration tracked for pulsed RCS firings (s; 14 ms). */
export const RCS_MIN_IMPULSE_SEC = 0.014;

/** Radial offset of the 4 RCS quads from the Ascent Stage centerline (m). */
export const RCS_QUAD_RADIUS_M = 1.98;

/** Axial Z mount height of the 4 RCS quads in LM body frame (m). */
export const RCS_QUAD_Z_M = 1.35;

const QUAD_COORD = RCS_QUAD_RADIUS_M * Math.SQRT1_2; // ~1.40007 m

/** Single-bit masks on Block II Channel `0o5` (8 vertical `+-Z` RCS jets). */
export const RCS_CH5_BITS = {
  Q1_U: 1 << 0,
  Q1_D: 1 << 1,
  Q2_U: 1 << 2,
  Q2_D: 1 << 3,
  Q3_U: 1 << 4,
  Q3_D: 1 << 5,
  Q4_U: 1 << 6,
  Q4_D: 1 << 7,
} as const;

/** Single-bit masks on Block II Channel `0o6` (8 horizontal `+-X / +-Y` RCS jets). */
export const RCS_CH6_BITS = {
  Q1_A: 1 << 0,
  Q1_R: 1 << 1,
  Q2_F: 1 << 2,
  Q2_R: 1 << 3,
  Q3_F: 1 << 4,
  Q3_L: 1 << 5,
  Q4_A: 1 << 6,
  Q4_L: 1 << 7,
} as const;

/**
 * Pure zero-net-force rotational couple bitmasks for Block II channels `0o5` and `0o6`
 * in Perilune's right-handed LM body frame (`+X` Roll, `+Y` Pitch, `+Z` Yaw).
 */
export const RCS_COUPLE_MASKS = {
  /** +Pitch (+Y) 4-jet pure couple on channel 0o5. */
  CH5_PITCH_POS_4JET: RCS_CH5_BITS.Q1_D | RCS_CH5_BITS.Q2_U | RCS_CH5_BITS.Q3_U | RCS_CH5_BITS.Q4_D,
  /** -Pitch (-Y) 4-jet pure couple on channel 0o5. */
  CH5_PITCH_NEG_4JET: RCS_CH5_BITS.Q1_U | RCS_CH5_BITS.Q2_D | RCS_CH5_BITS.Q3_D | RCS_CH5_BITS.Q4_U,
  /** +Pitch (+Y) 2-jet Port couple on channel 0o5. */
  CH5_PITCH_POS_2JET: RCS_CH5_BITS.Q1_D | RCS_CH5_BITS.Q2_U,
  /** -Pitch (-Y) 2-jet Port couple on channel 0o5. */
  CH5_PITCH_NEG_2JET: RCS_CH5_BITS.Q1_U | RCS_CH5_BITS.Q2_D,
  /** +Roll (+X) 4-jet pure couple on channel 0o5. */
  CH5_ROLL_POS_4JET: RCS_CH5_BITS.Q1_U | RCS_CH5_BITS.Q2_U | RCS_CH5_BITS.Q3_D | RCS_CH5_BITS.Q4_D,
  /** -Roll (-X) 4-jet pure couple on channel 0o5. */
  CH5_ROLL_NEG_4JET: RCS_CH5_BITS.Q1_D | RCS_CH5_BITS.Q2_D | RCS_CH5_BITS.Q3_U | RCS_CH5_BITS.Q4_U,
  /** +Roll (+X) 2-jet Forward couple on channel 0o5. */
  CH5_ROLL_POS_2JET: RCS_CH5_BITS.Q1_U | RCS_CH5_BITS.Q4_D,
  /** -Roll (-X) 2-jet Forward couple on channel 0o5. */
  CH5_ROLL_NEG_2JET: RCS_CH5_BITS.Q1_D | RCS_CH5_BITS.Q4_U,
  /** +Yaw (+Z) 4-jet pure couple on channel 0o6. */
  CH6_YAW_POS_4JET: RCS_CH6_BITS.Q1_A | RCS_CH6_BITS.Q2_R | RCS_CH6_BITS.Q3_F | RCS_CH6_BITS.Q4_L,
  /** -Yaw (-Z) 4-jet pure couple on channel 0o6. */
  CH6_YAW_NEG_4JET: RCS_CH6_BITS.Q1_R | RCS_CH6_BITS.Q2_F | RCS_CH6_BITS.Q3_L | RCS_CH6_BITS.Q4_A,
  /** +Yaw (+Z) 2-jet fore/aft couple on channel 0o6. */
  CH6_YAW_POS_2JET: RCS_CH6_BITS.Q1_A | RCS_CH6_BITS.Q3_F,
  /** -Yaw (-Z) 2-jet fore/aft couple on channel 0o6. */
  CH6_YAW_NEG_2JET: RCS_CH6_BITS.Q2_F | RCS_CH6_BITS.Q4_A,
} as const;

interface RcsJetBlueprint {
  readonly id: string;
  readonly quad: RcsQuadId;
  readonly positionBodyM: Vec3;
  readonly forceDirBody: Vec3;
  readonly channel: number;
  readonly bitMask: number;
}

const Q1_POS: Vec3 = [QUAD_COORD, QUAD_COORD, RCS_QUAD_Z_M]; // Forward-Port (+X, +Y)
const Q2_POS: Vec3 = [-QUAD_COORD, QUAD_COORD, RCS_QUAD_Z_M]; // Aft-Port (-X, +Y)
const Q3_POS: Vec3 = [-QUAD_COORD, -QUAD_COORD, RCS_QUAD_Z_M]; // Aft-Starboard (-X, -Y)
const Q4_POS: Vec3 = [QUAD_COORD, -QUAD_COORD, RCS_QUAD_Z_M]; // Forward-Starboard (+X, -Y)

/** Complete 16-thruster Grumman LM-5 RCS geometry and Block II AGC channel map. */
const RCS_JET_BLUEPRINTS: readonly RcsJetBlueprint[] = [
  // Channel 0o5: 8 vertical (+-Z) jets
  {
    id: "Q1-U",
    quad: 1,
    positionBodyM: Q1_POS,
    forceDirBody: [0, 0, 1],
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: RCS_CH5_BITS.Q1_U,
  },
  {
    id: "Q1-D",
    quad: 1,
    positionBodyM: Q1_POS,
    forceDirBody: [0, 0, -1],
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: RCS_CH5_BITS.Q1_D,
  },
  {
    id: "Q2-U",
    quad: 2,
    positionBodyM: Q2_POS,
    forceDirBody: [0, 0, 1],
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: RCS_CH5_BITS.Q2_U,
  },
  {
    id: "Q2-D",
    quad: 2,
    positionBodyM: Q2_POS,
    forceDirBody: [0, 0, -1],
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: RCS_CH5_BITS.Q2_D,
  },
  {
    id: "Q3-U",
    quad: 3,
    positionBodyM: Q3_POS,
    forceDirBody: [0, 0, 1],
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: RCS_CH5_BITS.Q3_U,
  },
  {
    id: "Q3-D",
    quad: 3,
    positionBodyM: Q3_POS,
    forceDirBody: [0, 0, -1],
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: RCS_CH5_BITS.Q3_D,
  },
  {
    id: "Q4-U",
    quad: 4,
    positionBodyM: Q4_POS,
    forceDirBody: [0, 0, 1],
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: RCS_CH5_BITS.Q4_U,
  },
  {
    id: "Q4-D",
    quad: 4,
    positionBodyM: Q4_POS,
    forceDirBody: [0, 0, -1],
    channel: AgcChannelIds.CHAN_PYJETS,
    bitMask: RCS_CH5_BITS.Q4_D,
  },

  // Channel 0o6: 8 horizontal (+-X, +-Y) jets
  {
    id: "Q1-A",
    quad: 1,
    positionBodyM: Q1_POS,
    forceDirBody: [-1, 0, 0],
    channel: AgcChannelIds.CHAN_ROLLJETS,
    bitMask: RCS_CH6_BITS.Q1_A,
  },
  {
    id: "Q1-R",
    quad: 1,
    positionBodyM: Q1_POS,
    forceDirBody: [0, -1, 0],
    channel: AgcChannelIds.CHAN_ROLLJETS,
    bitMask: RCS_CH6_BITS.Q1_R,
  },
  {
    id: "Q2-F",
    quad: 2,
    positionBodyM: Q2_POS,
    forceDirBody: [1, 0, 0],
    channel: AgcChannelIds.CHAN_ROLLJETS,
    bitMask: RCS_CH6_BITS.Q2_F,
  },
  {
    id: "Q2-R",
    quad: 2,
    positionBodyM: Q2_POS,
    forceDirBody: [0, -1, 0],
    channel: AgcChannelIds.CHAN_ROLLJETS,
    bitMask: RCS_CH6_BITS.Q2_R,
  },
  {
    id: "Q3-F",
    quad: 3,
    positionBodyM: Q3_POS,
    forceDirBody: [1, 0, 0],
    channel: AgcChannelIds.CHAN_ROLLJETS,
    bitMask: RCS_CH6_BITS.Q3_F,
  },
  {
    id: "Q3-L",
    quad: 3,
    positionBodyM: Q3_POS,
    forceDirBody: [0, 1, 0],
    channel: AgcChannelIds.CHAN_ROLLJETS,
    bitMask: RCS_CH6_BITS.Q3_L,
  },
  {
    id: "Q4-A",
    quad: 4,
    positionBodyM: Q4_POS,
    forceDirBody: [-1, 0, 0],
    channel: AgcChannelIds.CHAN_ROLLJETS,
    bitMask: RCS_CH6_BITS.Q4_A,
  },
  {
    id: "Q4-L",
    quad: 4,
    positionBodyM: Q4_POS,
    forceDirBody: [0, 1, 0],
    channel: AgcChannelIds.CHAN_ROLLJETS,
    bitMask: RCS_CH6_BITS.Q4_L,
  },
];

// ---------------------------------------------------------------------------
// DPS helpers
// ---------------------------------------------------------------------------

/** Create initial unlit DPS state. */
export function createInitialDpsState(ignited = false, throttle = 0): DpsState {
  const t = ignited ? clamp(throttle, 0, 1) : 0;
  const ispSec = DPS_ISP_MIN_SEC + (DPS_ISP_MAX_SEC - DPS_ISP_MIN_SEC) * t;
  const thrustN = DPS_MAX_THRUST_N * t;
  const massFlowKgPerSec = thrustN / (ispSec * STANDARD_G0);
  return {
    armed: true,
    ignited,
    throttleCmd: t,
    throttleActual: t,
    thrustN,
    massFlowKgPerSec,
    ispSec,
    gimbalPitchRad: 0,
    gimbalRollRad: 0,
    gimbalPitchCmdRad: 0,
    gimbalRollCmdRad: 0,
    chamberTempK: ignited ? 2_200 + 850 * t : 290,
    exhaustPlumeFactor: t,
  };
}

/**
 * Compute gimbaled DPS thrust unit vector in LM body frame:
 * `gimbalRollRad` rotates `[0, 0, 1]` about body `+X` (Forward),
 * `gimbalPitchRad` rotates the result about body `+Y` (Port).
 */
export function computeDpsThrustDirBody(gimbalPitchRad: number, gimbalRollRad: number): Vec3 {
  const sp = Math.sin(gimbalPitchRad);
  const cp = Math.cos(gimbalPitchRad);
  const sr = Math.sin(gimbalRollRad);
  const cr = Math.cos(gimbalRollRad);
  return [sp * cr, -sr, cp * cr];
}

/**
 * Compute DPS thrust force (N) and thrust-offset torque `(r_nozzle - r_cg) × F_dps` (N*m)
 * in LM body frame.
 */
export function computeDpsForceAndTorque(
  dps: Pick<DpsState, "thrustN" | "gimbalPitchRad" | "gimbalRollRad">,
  cgBodyM: Vec3
): { forceBodyN: Vec3; torqueBodyNm: Vec3 } {
  if (dps.thrustN <= 0) {
    return { forceBodyN: [0, 0, 0], torqueBodyNm: [0, 0, 0] };
  }
  const dir = computeDpsThrustDirBody(dps.gimbalPitchRad, dps.gimbalRollRad);
  const forceBodyN: Vec3 = [dps.thrustN * dir[0], dps.thrustN * dir[1], dps.thrustN * dir[2]];
  const arm = vecSub(DPS_NOZZLE_PIVOT_BODY_M, cgBodyM);
  const torqueBodyNm = vecCross(arm, forceBodyN);
  return { forceBodyN, torqueBodyNm };
}

/**
 * Advance DPS engine throttle lag, slow trim gimbal actuators (0.2 deg/s, +-6 deg),
 * Isp, thrust, mass flow, and chamber thermal state by `dtSec`.
 */
export function stepDpsEngine(
  prev: DpsState,
  armed: boolean,
  ignited: boolean,
  throttleCmd: number,
  gimbalPitchCmdRad: number,
  gimbalRollCmdRad: number,
  dpsPropellantRemainingKg: number,
  dtSec: number
): DpsState {
  const clampedCmd = clamp(throttleCmd, 0, 1);
  const canFire = armed && ignited && dpsPropellantRemainingKg > 1e-4;

  // Enforce 10% minimum deep-throttle when lit and non-zero throttle commanded
  let targetThrottle = 0;
  if (canFire && clampedCmd > 1e-3) {
    targetThrottle = clampedCmd < DPS_MIN_THROTTLE ? DPS_MIN_THROTTLE : clampedCmd;
  }

  // Exact exponential first-order actuator/chamber lag
  const alpha = dtSec > 0 ? 1 - Math.exp(-dtSec / DPS_THROTTLE_LAG_SEC) : 0;
  let throttleActual = prev.throttleActual + (targetThrottle - prev.throttleActual) * alpha;
  if (!canFire && throttleActual < 1e-4) {
    throttleActual = 0;
  }

  // Slow trim gimbal slew rate limiting (0.2 deg/s) and +-6 deg mechanical stops
  const pitchTarget = clamp(gimbalPitchCmdRad, -DPS_GIMBAL_MAX_RAD, DPS_GIMBAL_MAX_RAD);
  const rollTarget = clamp(gimbalRollCmdRad, -DPS_GIMBAL_MAX_RAD, DPS_GIMBAL_MAX_RAD);
  const maxStep = DPS_GIMBAL_RATE_RAD_PER_SEC * Math.max(dtSec, 0);

  const pitchDelta = clamp(pitchTarget - prev.gimbalPitchRad, -maxStep, maxStep);
  const rollDelta = clamp(rollTarget - prev.gimbalRollRad, -maxStep, maxStep);
  const gimbalPitchRad = clamp(
    prev.gimbalPitchRad + pitchDelta,
    -DPS_GIMBAL_MAX_RAD,
    DPS_GIMBAL_MAX_RAD
  );
  const gimbalRollRad = clamp(
    prev.gimbalRollRad + rollDelta,
    -DPS_GIMBAL_MAX_RAD,
    DPS_GIMBAL_MAX_RAD
  );

  const ispSec = DPS_ISP_MIN_SEC + (DPS_ISP_MAX_SEC - DPS_ISP_MIN_SEC) * throttleActual;
  const thrustN = DPS_MAX_THRUST_N * throttleActual;
  const massFlowKgPerSec = thrustN > 0 ? thrustN / (ispSec * STANDARD_G0) : 0;

  // Chamber thermal model for nozzle glow telemetry
  const targetTempK = thrustN > 0 ? 1_900 + 1_150 * throttleActual : 290;
  const thermalTau = targetTempK > prev.chamberTempK ? 1.4 : 4.5;
  const thermalAlpha = dtSec > 0 ? 1 - Math.exp(-dtSec / thermalTau) : 0;
  const chamberTempK = prev.chamberTempK + (targetTempK - prev.chamberTempK) * thermalAlpha;

  return {
    armed,
    ignited: canFire,
    throttleCmd: clampedCmd,
    throttleActual,
    thrustN,
    massFlowKgPerSec,
    ispSec,
    gimbalPitchRad,
    gimbalRollRad,
    gimbalPitchCmdRad: pitchTarget,
    gimbalRollCmdRad: rollTarget,
    chamberTempK,
    exhaustPlumeFactor: clamp(throttleActual, 0, 1),
  };
}

// ---------------------------------------------------------------------------
// RCS helpers
// ---------------------------------------------------------------------------

/** Create the 16 initial unlit LM RCS thruster states. */
export function createInitialRcsJets(): RcsJetState[] {
  return RCS_JET_BLUEPRINTS.map((bp) => ({
    id: bp.id,
    quad: bp.quad,
    positionBodyM: bp.positionBodyM,
    forceDirBody: bp.forceDirBody,
    thrustN: 0,
    firing: false,
    dutyCycle: 0,
    pulseCount: 0,
    channel: bp.channel,
    bitMask: bp.bitMask,
  }));
}

/**
 * Decode Block II AGC channels `0o5` (vertical jets) and `0o6` (horizontal jets) into a
 * 16-element boolean firing array aligned with `createInitialRcsJets()`.
 */
export function decodeRcsChannelBits(ch5: number, ch6: number): boolean[] {
  const c5 = ch5 & 0o377;
  const c6 = ch6 & 0o377;
  return RCS_JET_BLUEPRINTS.map((bp) => {
    const word = bp.channel === AgcChannelIds.CHAN_PYJETS ? c5 : c6;
    return (word & bp.bitMask) !== 0;
  });
}

/**
 * Compose conflict-free Block II channel `0o5` & `0o6` words from signed rotational
 * commands `pitchSign` (`+Y`), `rollSign` (`+X`), and `yawSign` (`+Z`) in `{-1, 0, +1}`.
 * Uses authentic LM U/V-axis jet selection when both Pitch and Roll fire simultaneously
 * so opposing Up/Down jets on the same quad never conflict.
 */
export function composeRcsChannelWords(
  pitchSign: -1 | 0 | 1,
  rollSign: -1 | 0 | 1,
  yawSign: -1 | 0 | 1,
  fourJetMode = false
): { ch5: number; ch6: number } {
  let ch5 = 0;
  if (pitchSign !== 0 && rollSign !== 0) {
    // Diagonal 2-jet couple producing simultaneous pure Roll + Pitch with zero net Z-force
    if (pitchSign > 0 && rollSign > 0) {
      ch5 = RCS_CH5_BITS.Q2_U | RCS_CH5_BITS.Q4_D;
    } else if (pitchSign > 0 && rollSign < 0) {
      ch5 = RCS_CH5_BITS.Q1_D | RCS_CH5_BITS.Q3_U;
    } else if (pitchSign < 0 && rollSign > 0) {
      ch5 = RCS_CH5_BITS.Q1_U | RCS_CH5_BITS.Q3_D;
    } else {
      ch5 = RCS_CH5_BITS.Q2_D | RCS_CH5_BITS.Q4_U;
    }
  } else if (pitchSign > 0) {
    ch5 = fourJetMode ? RCS_COUPLE_MASKS.CH5_PITCH_POS_4JET : RCS_COUPLE_MASKS.CH5_PITCH_POS_2JET;
  } else if (pitchSign < 0) {
    ch5 = fourJetMode ? RCS_COUPLE_MASKS.CH5_PITCH_NEG_4JET : RCS_COUPLE_MASKS.CH5_PITCH_NEG_2JET;
  } else if (rollSign > 0) {
    ch5 = fourJetMode ? RCS_COUPLE_MASKS.CH5_ROLL_POS_4JET : RCS_COUPLE_MASKS.CH5_ROLL_POS_2JET;
  } else if (rollSign < 0) {
    ch5 = fourJetMode ? RCS_COUPLE_MASKS.CH5_ROLL_NEG_4JET : RCS_COUPLE_MASKS.CH5_ROLL_NEG_2JET;
  }

  let ch6 = 0;
  if (yawSign > 0) {
    ch6 = fourJetMode ? RCS_COUPLE_MASKS.CH6_YAW_POS_4JET : RCS_COUPLE_MASKS.CH6_YAW_POS_2JET;
  } else if (yawSign < 0) {
    ch6 = fourJetMode ? RCS_COUPLE_MASKS.CH6_YAW_NEG_4JET : RCS_COUPLE_MASKS.CH6_YAW_NEG_2JET;
  }

  return { ch5, ch6 };
}

/**
 * Update all 16 RCS jet states from AGC channels `0o5` & `0o6`, tracking pulse counts,
 * smoothed duty cycle, and total RCS propellant mass flow (kg / s).
 *
 * When `minImpulseCreditSec` (length 16) is supplied, each valve opening starts a 14 ms
 * minimum-impulse credit that counts down while firing; continuous multi-substep firing
 * (e.g. 400 Hz near touchdown) burns exact steady-state propellant with zero over-charging,
 * while a premature valve shutoff before 14 ms charges only the remaining min-impulse bit.
 */
export function stepRcsJets(
  prevJets: readonly RcsJetState[],
  ch5: number,
  ch6: number,
  rcsPropellantRemainingKg: number,
  dtSec: number,
  minImpulseCreditSec?: Float64Array
): { jets: RcsJetState[]; totalMassFlowKgPerSec: number } {
  const hasProp = rcsPropellantRemainingKg > 1e-5;
  const firingFlags = decodeRcsChannelBits(ch5, ch6);
  const dutyAlpha = dtSec > 0 ? 1 - Math.exp(-dtSec / 0.35) : 0;

  let activeJetCount = 0;
  let prematureShutoffCreditSec = 0;

  const jets: RcsJetState[] = prevJets.map((prev, i) => {
    const firing = hasProp && firingFlags[i];
    if (firing) activeJetCount++;

    const risingEdge = firing && !prev.firing;
    const fallingEdge = !firing && prev.firing;

    if (minImpulseCreditSec && dtSec > 0) {
      if (risingEdge) {
        minImpulseCreditSec[i] = Math.max(0, RCS_MIN_IMPULSE_SEC - dtSec);
      } else if (firing) {
        minImpulseCreditSec[i] = Math.max(0, minImpulseCreditSec[i] - dtSec);
      } else if (fallingEdge && minImpulseCreditSec[i] > 0) {
        prematureShutoffCreditSec += minImpulseCreditSec[i];
        minImpulseCreditSec[i] = 0;
      }
    }

    const dutyTarget = firing ? 1 : 0;
    const dutyCycle = clamp(prev.dutyCycle + (dutyTarget - prev.dutyCycle) * dutyAlpha, 0, 1);

    return {
      ...prev,
      firing,
      thrustN: firing ? RCS_JET_THRUST_N : 0,
      dutyCycle,
      pulseCount: risingEdge ? prev.pulseCount + 1 : prev.pulseCount,
    };
  });

  let totalMassFlowKgPerSec = activeJetCount * RCS_MASS_FLOW_PER_JET_KG_S;
  if (dtSec > 0 && prematureShutoffCreditSec > 0) {
    totalMassFlowKgPerSec += (prematureShutoffCreditSec * RCS_MASS_FLOW_PER_JET_KG_S) / dtSec;
  }
  return { jets, totalMassFlowKgPerSec };
}

/**
 * Compute net RCS force (N) and torque `sum((r_jet - r_cg) × F_jet)` (N*m) in LM body frame.
 */
export function computeRcsForceAndTorque(
  jets: readonly RcsJetState[],
  cgBodyM: Vec3
): { forceBodyN: Vec3; torqueBodyNm: Vec3 } {
  let fx = 0;
  let fy = 0;
  let fz = 0;
  let tx = 0;
  let ty = 0;
  let tz = 0;

  for (let i = 0; i < jets.length; i++) {
    const jet = jets[i];
    if (!jet.firing || jet.thrustN <= 0) continue;

    const jfx = jet.forceDirBody[0] * jet.thrustN;
    const jfy = jet.forceDirBody[1] * jet.thrustN;
    const jfz = jet.forceDirBody[2] * jet.thrustN;

    fx += jfx;
    fy += jfy;
    fz += jfz;

    const rx = jet.positionBodyM[0] - cgBodyM[0];
    const ry = jet.positionBodyM[1] - cgBodyM[1];
    const rz = jet.positionBodyM[2] - cgBodyM[2];

    tx += ry * jfz - rz * jfy;
    ty += rz * jfx - rx * jfz;
    tz += rx * jfy - ry * jfx;
  }

  return {
    forceBodyN: [fx, fy, fz],
    torqueBodyNm: [tx, ty, tz],
  };
}
