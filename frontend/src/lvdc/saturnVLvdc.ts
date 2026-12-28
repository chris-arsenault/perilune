/**
 * Pure TypeScript IBM Saturn V Launch Vehicle Digital Computer (LVDC) &
 * ST-124M Stabilized Inertial Platform for Apollo 11 Saturn V Ascent and
 * S-IVB Trans-Lunar Injection (TLI).
 *
 * Architecture & Boundaries:
 * - 100% pure float64 TypeScript with zero React, DOM, or physics/AGC imports
 *   (imports ONLY from `../contracts`).
 * - Maintains an independent ST-124M inertial navigation state integrated from
 *   sensed body specific force + spherical Earth gravity (central + J2 + KSC
 *   rotating-frame Coriolis/centrifugal during Launch; ECI central + J2 during TLI).
 * - Launch Guidance (`stepLaunch`):
 *   - Stage 1 (`S-IC`): Hold-down thrust buildup (`T+0..1.5 s`), vertical LUT
 *     clearance, `72 deg` launch azimuth roll program, smooth gravity-turn pitch
 *     schedule with Max-Q AoA load-relief limiter, IECO (`T+135.2 s`), S-IC/S-II sep.
 *   - Stage 2 (`S-II`): Interstage (`+30 s`) & LES (`+36 s`) jettisons, CECO
 *     (`T+460 s`), closed-loop Iterative Guidance Mode (IGM) targeting `185.2 km`
 *     circular Earth Parking Orbit, S-II/S-IVB separation.
 *   - Stage 3 (`S-IVB`): IGM terminal orbital circularization & automatic SECO-1.
 *   - 3-axis TVC autopilot (PD + bounded integral trim) matching `SaturnVPhysicsEngine`
 *     gimbal sign conventions (`+gimbalPitch -> +Y` nose downrange, `+gimbalYaw -> +X`
 *     nose starboard, `+rollTorque -> +Z` CCW).
 * - S-IVB TLI Guidance (`stepTli`):
 *   - Active strictly while `stackConfig === "SIVB_STACK"` (otherwise `DETACHED`).
 *   - Pre-ignition countdown (`TLI_FULL` `0..10 s`, immediate on `TLI_BURN`),
 *     J-2 prograde TVC steering + APS roll damping, ST-124M non-gravitational
 *     delta-V integration (`||a_sensed|| * dt`) decrementing `velocityToGoMps`
 *     to automatic SECO-2 cutoff.
 *
 * Strict SI units throughout (m, kg, s, rad, N, N*m).
 */

import {
  APOLLO11_LAUNCH_AZIMUTH_DEG,
  APOLLO11_PARKING_ORBIT_ALT_M,
  DEG_TO_RAD,
  EARTH_J2,
  EARTH_KSC_FRAME_DESCRIPTOR,
  EARTH_MU,
  EARTH_OMEGA,
  EARTH_RADIUS,
  IDENTITY_QUAT,
  KSC_LC39A_FRAME,
  RAD_TO_DEG,
  SATURN_V_STAGES,
  SIVB_TLI_SPEC,
  ZERO_VEC3,
  localEnuToBodyInertial,
  type CislunarScenarioPreset,
  type CislunarStackConfig,
  type LaunchScenarioPreset,
  type LvdcAuthority,
  type LvdcDiscreteFlags,
  type LvdcMode,
  type LvdcSnapshot,
  type Quat,
  type SaturnVStageIndex,
  type Vec3,
} from "../contracts";

// ---------------------------------------------------------------------------
// Public Sensor & Actuator Contracts
// ---------------------------------------------------------------------------

/** Sensor inputs delivered to the IBM LVDC during Saturn V Launch (`EARTH_KSC_ENU`). */
export interface LvdcLaunchSensors {
  readonly missionTimeSec: number;
  readonly activeStage: SaturnVStageIndex;
  readonly stagePropellantKg: number;
  readonly stagePropellantPct: number;
  readonly attitude: Quat;
  readonly angularVelocityBodyRadPerSec: Vec3;
  readonly sensedSpecificForceBodyMps2: Vec3;
  readonly holdDownReleased: boolean;
  readonly interstageAttached: boolean;
  readonly lesAttached: boolean;
  readonly centerEngineCutoff: boolean;
  readonly engineStopDiscrete: boolean;
}

/** Actuator, TVC gimbal, and Switch Selector discrete commands emitted during Launch. */
export interface LvdcLaunchCommand {
  readonly ignited: boolean;
  readonly throttleCmd: number;
  readonly gimbalPitchRad: number;
  readonly gimbalYawRad: number;
  readonly rcsTorqueCmdBodyNm: Vec3;
  readonly releaseHoldDown: boolean;
  readonly centerEngineCutoff: boolean;
  readonly stageSeparate: boolean;
  readonly jettisonInterstage: boolean;
  readonly jettisonLes: boolean;
}

/** Sensor inputs delivered to the IBM LVDC during S-IVB TLI (`EARTH_INERTIAL`). */
export interface LvdcTliSensors {
  readonly missionTimeSec: number;
  readonly stackConfig: CislunarStackConfig;
  readonly s4bPropellantKg: number;
  readonly attitude: Quat;
  readonly angularVelocityBodyRadPerSec: Vec3;
  readonly sensedSpecificForceBodyMps2: Vec3;
  readonly engineStopDiscrete: boolean;
}

/** J-2 propulsion, TVC gimbal, APS roll, and SECO-2 commands emitted during S-IVB TLI. */
export interface LvdcTliCommand {
  readonly engineId: "NONE" | "J2_TLI";
  readonly ignited: boolean;
  readonly gimbalPitchRad: number;
  readonly gimbalYawRad: number;
  readonly rcsTorqueCmdBodyNm: Vec3;
  readonly seco2Complete: boolean;
}

/** Dynamic TLI targeting parameters computed from the spacecraft's actual achieved EPO orbit. */
export interface LvdcTliTargetOptions {
  /** Required prograde delta-V to be gained by S-IVB J-2 (m / s). */
  readonly targetVgoMps: number;
  /** Target TLI ignition mission time (s). Omit to preserve current burn start time. */
  readonly burnStartTimeSec?: number;
  /** Unit orbital angular momentum normal in ECI (defaults to `[0, 0, 1]`). */
  readonly orbitalNormalEci?: Vec3;
}

// ---------------------------------------------------------------------------
// LVDC Constants & Calibration
// ---------------------------------------------------------------------------

/** Nominal IBM LVDC serial clock instruction rate (~2.048 MHz / 168 ≈ 12,190 cycles/s). */
export const LVDC_CLOCK_CYCLES_PER_SEC = 12_190;

/** Full-scale roll torque reference used to map `rcsTorqueCmdBodyNm[2]` to `[-1, +1]` (N*m). */
export const LVDC_ROLL_TORQUE_FULL_SCALE_NM = 12_000;

/** Nominal S-IVB TLI delta-V target (m / s) matching calibrated Apollo 11 free-return trajectory. */
export const LVDC_DEFAULT_TLI_VGO_MPS = 3_158.63;

/** Pre-ignition TLI countdown duration on `TLI_FULL` preset (s). */
const TLI_PRE_IGNITION_COUNTDOWN_SEC = 10.0;

/** Hold-down thrust buildup window on `LAUNCH_FULL` before LC-39A clamp release (s). */
const LAUNCH_HOLD_DOWN_RELEASE_SEC = 1.5;

/** Authentic SA-506 inboard center-engine cutoff milestones from `SATURN_V_STAGES` (s). */
const S1C_IECO_SEC = SATURN_V_STAGES[0].centerCutoffSec ?? 135.2;
const S2_CECO_SEC = SATURN_V_STAGES[1].centerCutoffSec ?? 460.6;

/** Target Earth Parking Orbit radius (185.2 km circular altitude, m). */
const TARGET_ORBIT_RADIUS_M = EARTH_RADIUS + APOLLO11_PARKING_ORBIT_ALT_M;

/** Target Earth Parking Orbit altitude (km). */
const TARGET_ORBIT_ALT_KM = APOLLO11_PARKING_ORBIT_ALT_M / 1_000;

/** KSC LC-39A nominal 72 deg launch azimuth unit vectors in `EARTH_KSC_ENU`. */
const LAUNCH_AZ_RAD = APOLLO11_LAUNCH_AZIMUTH_DEG * DEG_TO_RAD;
const LAUNCH_DOWNRANGE_ENU: Vec3 = [Math.sin(LAUNCH_AZ_RAD), Math.cos(LAUNCH_AZ_RAD), 0];
const LAUNCH_PORT_ENU: Vec3 = [-Math.cos(LAUNCH_AZ_RAD), Math.sin(LAUNCH_AZ_RAD), 0];

/** KSC LC-39A Earth spin pole & angular velocity vector in `EARTH_KSC_ENU`. */
const KSC_LAT_RAD = KSC_LC39A_FRAME.latDeg * DEG_TO_RAD;
const KSC_POLE_UNIT: Vec3 = [0, Math.cos(KSC_LAT_RAD), Math.sin(KSC_LAT_RAD)];
const KSC_OMEGA_VEC: Vec3 = [0, EARTH_OMEGA * KSC_POLE_UNIT[1], EARTH_OMEGA * KSC_POLE_UNIT[2]];

/** Target roll program completion angle from pad `IDENTITY_QUAT` (90 deg -> 72 deg = +18 deg CCW). */
const LAUNCH_ROLL_TARGET_RAD = (90 - APOLLO11_LAUNCH_AZIMUTH_DEG) * DEG_TO_RAD;

/** Human-readable LVDC major-mode labels for cockpit displays. */
const LVDC_MODE_LABELS: Readonly<Record<LvdcMode, string>> = {
  STANDBY: "STBY",
  PRE_LAUNCH: "PRE-LAUNCH",
  S1C_BOOST: "S-IC BOOST",
  S2_IGM: "S-II IGM",
  S4B_IGM: "S-IVB IGM",
  ORBIT_HOLD: "EPO HOLD",
  TLI_IGM: "TLI IGM",
  DETACHED: "DETACHED",
};

// ---------------------------------------------------------------------------
// Self-Contained Pure-TS Float64 Vector, Quaternion & Gravity Math Helpers
// ---------------------------------------------------------------------------

function finiteOrZero(x: number): number {
  return Number.isFinite(x) ? x : 0;
}

function clamp(x: number, lo: number, hi: number): number {
  if (!Number.isFinite(x)) {
    return 0 >= lo && 0 <= hi ? 0 : lo;
  }
  return x < lo ? lo : x > hi ? hi : x;
}

function sanitizeVec3(v: Vec3): Vec3 {
  return [finiteOrZero(v[0]), finiteOrZero(v[1]), finiteOrZero(v[2])];
}

function sanitizeQuat(q: Quat): Quat {
  const w = finiteOrZero(q[0]);
  const x = finiteOrZero(q[1]);
  const y = finiteOrZero(q[2]);
  const z = finiteOrZero(q[3]);
  const n = Math.hypot(w, x, y, z);
  if (n < 1e-12) return IDENTITY_QUAT;
  const inv = 1 / n;
  return [w * inv, x * inv, y * inv, z * inv];
}

function vecAdd(a: Vec3, b: Vec3): Vec3 {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

function vecAddScaled(a: Vec3, b: Vec3, s: number): Vec3 {
  return [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
}

function vecDot(a: Vec3, b: Vec3): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

function vecCross(a: Vec3, b: Vec3): Vec3 {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

function vecNorm(v: Vec3): number {
  return Math.hypot(v[0], v[1], v[2]);
}

function vecNormalize(v: Vec3, fallback: Vec3): Vec3 {
  const n = vecNorm(v);
  if (!Number.isFinite(n) || n < 1e-12) return fallback;
  const inv = 1 / n;
  return [v[0] * inv, v[1] * inv, v[2] * inv];
}

function quatRotateVec(q: Quat, v: Vec3): Vec3 {
  const [w, qx, qy, qz] = q;
  const [vx, vy, vz] = v;
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  return [
    vx + w * tx + (qy * tz - qz * ty),
    vy + w * ty + (qz * tx - qx * tz),
    vz + w * tz + (qx * ty - qy * tx),
  ];
}

function quatConj(q: Quat): Quat {
  return [q[0], -q[1], -q[2], -q[3]];
}

function quatMul(a: Quat, b: Quat): Quat {
  const [aw, ax, ay, az] = a;
  const [bw, bx, by, bz] = b;
  return [
    aw * bw - ax * bx - ay * by - az * bz,
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
  ];
}

/** Construct a unit quaternion from right-handed body basis columns `(x, y, z)` in world frame. */
function quatFromBasis(bx: Vec3, by: Vec3, bz: Vec3): Quat {
  const m00 = bx[0];
  const m01 = by[0];
  const m02 = bz[0];
  const m10 = bx[1];
  const m11 = by[1];
  const m12 = bz[1];
  const m20 = bx[2];
  const m21 = by[2];
  const m22 = bz[2];

  const trace = m00 + m11 + m22;
  let w: number;
  let x: number;
  let y: number;
  let z: number;

  if (trace > 0) {
    const s = 2 * Math.sqrt(trace + 1);
    w = 0.25 * s;
    x = (m21 - m12) / s;
    y = (m02 - m20) / s;
    z = (m10 - m01) / s;
  } else if (m00 > m11 && m00 > m22) {
    const s = 2 * Math.sqrt(Math.max(1e-12, 1 + m00 - m11 - m22));
    w = (m21 - m12) / s;
    x = 0.25 * s;
    y = (m01 + m10) / s;
    z = (m02 + m20) / s;
  } else if (m11 > m22) {
    const s = 2 * Math.sqrt(Math.max(1e-12, 1 + m11 - m00 - m22));
    w = (m02 - m20) / s;
    x = (m01 + m10) / s;
    y = 0.25 * s;
    z = (m12 + m21) / s;
  } else {
    const s = 2 * Math.sqrt(Math.max(1e-12, 1 + m22 - m00 - m11));
    w = (m10 - m01) / s;
    x = (m02 + m20) / s;
    y = (m12 + m21) / s;
    z = 0.25 * s;
  }
  return sanitizeQuat([w, x, y, z]);
}

/**
 * Compute body-frame attitude error rotation vector `theta_err` (rad) that rotates
 * current body orientation `qCurrent` onto desired orientation `qDesired`.
 */
function computeBodyAttitudeErrorRad(qCurrent: Quat, qDesired: Quat): Vec3 {
  let qErr = quatMul(quatConj(qCurrent), qDesired);
  if (qErr[0] < 0) {
    qErr = [-qErr[0], -qErr[1], -qErr[2], -qErr[3]];
  }
  const vNorm = Math.hypot(qErr[1], qErr[2], qErr[3]);
  if (vNorm < 1e-10) {
    return [2 * qErr[1], 2 * qErr[2], 2 * qErr[3]];
  }
  const angle = 2 * Math.atan2(vNorm, clamp(qErr[0], -1, 1));
  const scale = angle / vNorm;
  return [qErr[1] * scale, qErr[2] * scale, qErr[3] * scale];
}

/** Build a prograde/directed attitude quaternion in ECI matching `CislunarPhysicsEngine`. */
function buildEciAttitude(thrustDirEci: Vec3, refNormalEci: Vec3 = [0, 0, 1]): Quat {
  const bodyZ = vecNormalize(thrustDirEci, [1, 0, 0]);
  const ref = vecNormalize(refNormalEci, [0, 0, 1]);
  const rawX = vecCross(ref, bodyZ);
  const bodyX =
    vecDot(rawX, rawX) > 1e-10
      ? vecNormalize(rawX, [1, 0, 0])
      : vecNormalize(vecCross([0, 1, 0], bodyZ), [1, 0, 0]);
  const bodyY = vecNormalize(vecCross(bodyZ, bodyX), [0, 1, 0]);
  return quatFromBasis(bodyX, bodyY, bodyZ);
}

/** Spherical Earth gravity + J2 + rotating-Earth Coriolis & centrifugal in `EARTH_KSC_ENU`. */
function computeSt124mEarthGravityEnu(posEnu: Vec3, velEnu: Vec3): Vec3 {
  const rx = posEnu[0];
  const ry = posEnu[1];
  const rz = posEnu[2] + EARTH_RADIUS;
  const r2 = rx * rx + ry * ry + rz * rz;
  const r = Math.sqrt(r2);
  if (r < 1e-3) return ZERO_VEC3;

  // Point-mass gravity
  const pmFactor = -EARTH_MU / (r2 * r);
  let ax = rx * pmFactor;
  let ay = ry * pmFactor;
  let az = rz * pmFactor;

  // Zonal J2 oblateness
  const r5 = r2 * r2 * r;
  const zp = rx * KSC_POLE_UNIT[0] + ry * KSC_POLE_UNIT[1] + rz * KSC_POLE_UNIT[2];
  const sinLatSq = (zp * zp) / r2;
  const j2Coeff = -1.5 * EARTH_J2 * ((EARTH_MU * EARTH_RADIUS * EARTH_RADIUS) / r5);
  const radScale = 1 - 5 * sinLatSq;
  const poleScale = 2 * zp;
  ax += j2Coeff * (radScale * rx + poleScale * KSC_POLE_UNIT[0]);
  ay += j2Coeff * (radScale * ry + poleScale * KSC_POLE_UNIT[1]);
  az += j2Coeff * (radScale * rz + poleScale * KSC_POLE_UNIT[2]);

  // Rotating-Earth Coriolis (-2 Omega x v) & centrifugal (-Omega x (Omega x r))
  const rVec: Vec3 = [rx, ry, rz];
  const cor = vecCross(KSC_OMEGA_VEC, velEnu);
  const omCrossR = vecCross(KSC_OMEGA_VEC, rVec);
  const cent = vecCross(KSC_OMEGA_VEC, omCrossR);

  return [ax - 2 * cor[0] - cent[0], ay - 2 * cor[1] - cent[1], az - 2 * cor[2] - cent[2]];
}

/** Spherical Earth gravity + J2 in `EARTH_INERTIAL` (ECI) for ST-124M TLI navigation. */
function computeSt124mEarthGravityEci(posEci: Vec3): Vec3 {
  const rx = posEci[0];
  const ry = posEci[1];
  const rz = posEci[2];
  const r2 = rx * rx + ry * ry + rz * rz;
  const r = Math.sqrt(r2);
  if (r < 1e-3) return ZERO_VEC3;

  const pmFactor = -EARTH_MU / (r2 * r);
  const r5 = r2 * r2 * r;
  const sinLatSq = (rz * rz) / r2;
  const j2Coeff = -1.5 * EARTH_J2 * ((EARTH_MU * EARTH_RADIUS * EARTH_RADIUS) / r5);
  const radScale = 1 - 5 * sinLatSq;

  return [
    rx * pmFactor + j2Coeff * radScale * rx,
    ry * pmFactor + j2Coeff * radScale * ry,
    rz * pmFactor + j2Coeff * (radScale * rz + 2 * rz),
  ];
}

// ---------------------------------------------------------------------------
// SaturnVLvdc Implementation
// ---------------------------------------------------------------------------

/**
 * Pure TypeScript IBM Saturn V Launch Vehicle Digital Computer (LVDC) &
 * ST-124M Inertial Platform flight software.
 */
export class SaturnVLvdc {
  private mode: LvdcMode = "STANDBY";
  private lastAuthority: LvdcAuthority = "LVDC_PRIMARY";
  private activeStage: SaturnVStageIndex = 1;
  private cycleCount = 0;

  // ST-124M independent navigation state
  private navPosEnuM: Vec3 = ZERO_VEC3;
  private navVelEnuMps: Vec3 = ZERO_VEC3;
  private navPosEciM: Vec3 = ZERO_VEC3;
  private navVelEciMps: Vec3 = ZERO_VEC3;
  private navSpeedMps = 0;
  private navAltitudeM = 0;

  // Launch sequencer & staging state
  private launchPreset: LaunchScenarioPreset = "LAUNCH_FULL";
  private stageStartTimeSec = 0;
  private stagingCoastRemainingSec = 0;
  private rollAngleRad = 0;
  private rollProgramComplete = false;
  private igmPitchCmdDeg = 0;
  private igmYawCmdDeg = 0;
  private igmRollCmdDeg = 0;
  private gimbalPitchCmdRad = 0;
  private gimbalYawCmdRad = 0;
  private pitchIntegralRad = 0;
  private yawIntegralRad = 0;
  private velocityToGoMps = 0;
  private timeToCutoffSec = 0;

  // TLI guidance state
  private tliPreset: CislunarScenarioPreset = "TLI_FULL";
  private tliBurnStartTimeSec = TLI_PRE_IGNITION_COUNTDOWN_SEC;
  private tliOrbitalNormalEci: Vec3 = [0, 0, 1];
  private seco2Complete = false;

  // Switch Selector discrete flags
  private discreteFlags: {
    holdDownRelease: boolean;
    centerEngineCutoff: boolean;
    stageSepArm: boolean;
    interstageJettison: boolean;
    lesJettison: boolean;
    engineCutoff: boolean;
  } = {
    holdDownRelease: false,
    centerEngineCutoff: false,
    stageSepArm: false,
    interstageJettison: false,
    lesJettison: false,
    engineCutoff: false,
  };

  /**
   * Initialize the IBM LVDC and ST-124M inertial platform for a Saturn V Launch preset.
   */
  public resetForLaunch(
    preset: LaunchScenarioPreset,
    initPosEnuM: Vec3,
    initVelEnuMps: Vec3,
    initStage: SaturnVStageIndex
  ): void {
    this.launchPreset = preset;
    this.activeStage = initStage;
    this.cycleCount = 0;
    this.lastAuthority = "LVDC_PRIMARY";

    this.navPosEnuM = sanitizeVec3(initPosEnuM);
    this.navVelEnuMps = sanitizeVec3(initVelEnuMps);
    this.navPosEciM = ZERO_VEC3;
    this.navVelEciMps = ZERO_VEC3;
    this.seco2Complete = false;

    const inertial = localEnuToBodyInertial(
      this.navPosEnuM,
      this.navVelEnuMps,
      EARTH_KSC_FRAME_DESCRIPTOR
    );
    this.navAltitudeM = Math.max(0, vecNorm(inertial.rInertialM) - EARTH_RADIUS);
    this.navSpeedMps = vecNorm(inertial.vInertialMps);

    this.stagingCoastRemainingSec = 0;
    this.pitchIntegralRad = 0;
    this.yawIntegralRad = 0;
    this.gimbalPitchCmdRad = 0;
    this.gimbalYawCmdRad = 0;
    this.igmPitchCmdDeg = 0;
    this.igmYawCmdDeg = 0;

    if (preset === "LAUNCH_FULL" && initStage === 1) {
      this.mode = "PRE_LAUNCH";
      this.stageStartTimeSec = 0;
      this.rollAngleRad = 0;
      this.rollProgramComplete = false;
      this.igmRollCmdDeg = 0;
      this.discreteFlags = {
        holdDownRelease: false,
        centerEngineCutoff: false,
        stageSepArm: false,
        interstageJettison: false,
        lesJettison: false,
        engineCutoff: false,
      };
    } else {
      this.mode = this.modeForLaunchStage(initStage);
      this.stageStartTimeSec = initStage === 1 ? 0 : initStage === 2 ? 161.6 : 547.6;
      this.rollAngleRad = LAUNCH_ROLL_TARGET_RAD;
      this.rollProgramComplete = true;
      this.igmRollCmdDeg = LAUNCH_ROLL_TARGET_RAD * RAD_TO_DEG;
      this.discreteFlags = {
        holdDownRelease: true,
        centerEngineCutoff: false,
        stageSepArm: false,
        interstageJettison: initStage >= 3,
        lesJettison: initStage >= 3,
        engineCutoff: initStage === 4,
      };
    }

    const vCircTarget = Math.sqrt(EARTH_MU / TARGET_ORBIT_RADIUS_M);
    this.velocityToGoMps = initStage === 4 ? 0 : Math.max(0, vCircTarget - this.navSpeedMps);
    this.timeToCutoffSec =
      initStage === 4 ? 0 : clamp(this.velocityToGoMps / (initStage === 3 ? 8.5 : 10.5), 0, 720);
  }

  /**
   * Advance IBM LVDC ST-124M navigation, Saturn V staging sequencer, IGM steering,
   * and 3-axis TVC autopilot by `dtSec` during Earth Launch.
   */
  public stepLaunch(
    dtSec: number,
    sensors: LvdcLaunchSensors,
    authority: LvdcAuthority
  ): LvdcLaunchCommand {
    const dt = Number.isFinite(dtSec) && dtSec > 0 ? dtSec : 0;
    this.cycleCount += Math.round(dt * LVDC_CLOCK_CYCLES_PER_SEC);

    // Enforce sticky DETACHED / explicit DETACHED authority: emit quiescent zero commands
    if (this.mode === "DETACHED" || authority === "DETACHED") {
      this.mode = "DETACHED";
      this.lastAuthority = "DETACHED";
      this.gimbalPitchCmdRad = 0;
      this.gimbalYawCmdRad = 0;
      this.pitchIntegralRad = 0;
      this.yawIntegralRad = 0;
      this.discreteFlags.engineCutoff = true;
      return {
        ignited: false,
        throttleCmd: 0,
        gimbalPitchRad: 0,
        gimbalYawRad: 0,
        rcsTorqueCmdBodyNm: ZERO_VEC3,
        releaseHoldDown: this.discreteFlags.holdDownRelease,
        centerEngineCutoff: this.discreteFlags.centerEngineCutoff,
        stageSeparate: false,
        jettisonInterstage: this.discreteFlags.interstageJettison,
        jettisonLes: this.discreteFlags.lesJettison,
      };
    }

    this.lastAuthority = authority;

    const t = finiteOrZero(sensors.missionTimeSec);
    const propKg = Math.max(0, finiteOrZero(sensors.stagePropellantKg));
    const qAtt = sanitizeQuat(sensors.attitude);
    const omega = sanitizeVec3(sensors.angularVelocityBodyRadPerSec);
    const aSensedBody = sanitizeVec3(sensors.sensedSpecificForceBodyMps2);

    // Sync monotonic stage progression if vehicle already staged (e.g., under CMC_BACKUP)
    if (sensors.activeStage > this.activeStage) {
      this.activeStage = sensors.activeStage;
      this.stageStartTimeSec = t;
      this.stagingCoastRemainingSec = 0;
      this.pitchIntegralRad = 0;
      this.yawIntegralRad = 0;
      this.discreteFlags.centerEngineCutoff = false;
    }

    // 1. Update independent ST-124M inertial navigation state (zero truth leakage)
    if (!sensors.holdDownReleased) {
      this.navVelEnuMps = ZERO_VEC3;
    } else if (dt > 0) {
      const aSensedEnu = quatRotateVec(qAtt, aSensedBody);
      const g0 = computeSt124mEarthGravityEnu(this.navPosEnuM, this.navVelEnuMps);
      const a0 = vecAdd(g0, aSensedEnu);
      const pMid = vecAddScaled(this.navPosEnuM, this.navVelEnuMps, 0.5 * dt);
      const vMid = vecAddScaled(this.navVelEnuMps, a0, 0.5 * dt);
      const gMid = computeSt124mEarthGravityEnu(pMid, vMid);
      const aMid = vecAdd(gMid, aSensedEnu);
      const vNext = vecAddScaled(this.navVelEnuMps, aMid, dt);
      const pNext: Vec3 = [
        this.navPosEnuM[0] + 0.5 * (this.navVelEnuMps[0] + vNext[0]) * dt,
        this.navPosEnuM[1] + 0.5 * (this.navVelEnuMps[1] + vNext[1]) * dt,
        this.navPosEnuM[2] + 0.5 * (this.navVelEnuMps[2] + vNext[2]) * dt,
      ];
      this.navPosEnuM = sanitizeVec3(pNext);
      this.navVelEnuMps = sanitizeVec3(vNext);
    }

    // Derive spherical inertial geometry from ST-124M navigation state
    const inertial = localEnuToBodyInertial(
      this.navPosEnuM,
      this.navVelEnuMps,
      EARTH_KSC_FRAME_DESCRIPTOR
    );
    const rVec = inertial.rInertialM;
    const vVec = inertial.vInertialMps;
    const rMag = Math.max(EARTH_RADIUS, vecNorm(rVec));
    const uR = vecNormalize(rVec, [0, 0, 1]);
    const vR = vecDot(vVec, uR);
    const vHVec = vecAddScaled(vVec, uR, -vR);
    const vH = vecNorm(vHVec);

    this.navAltitudeM = Math.max(0, rMag - EARTH_RADIUS);
    this.navSpeedMps = vecNorm(vVec);

    // Local downrange & port unit vectors tangent to the spherical Earth along 72 deg azimuth
    const drProj = vecAddScaled(LAUNCH_DOWNRANGE_ENU, uR, -vecDot(LAUNCH_DOWNRANGE_ENU, uR));
    const uDr = vecNormalize(drProj, LAUNCH_DOWNRANGE_ENU);
    const uPort = vecNormalize(vecCross(uR, uDr), LAUNCH_PORT_ENU);

    // Target circular orbital speed at current spherical radius (J2-adjusted ~185 km EPO)
    const vCircAtR = Math.sqrt(
      (EARTH_MU / rMag) * (1 + 0.5 * EARTH_J2 * (EARTH_RADIUS / rMag) ** 2)
    );
    const vCircTarget = Math.sqrt(
      (EARTH_MU / TARGET_ORBIT_RADIUS_M) *
        (1 + 0.5 * EARTH_J2 * (EARTH_RADIUS / TARGET_ORBIT_RADIUS_M) ** 2)
    );
    this.velocityToGoMps = this.activeStage === 4 ? 0 : Math.max(0, vCircTarget - vH);

    // 2. Immediate engine stop discrete override
    if (sensors.engineStopDiscrete) {
      this.discreteFlags.engineCutoff = true;
      this.gimbalPitchCmdRad = 0;
      this.gimbalYawCmdRad = 0;
      this.pitchIntegralRad = 0;
      this.yawIntegralRad = 0;
      return {
        ignited: false,
        throttleCmd: 0,
        gimbalPitchRad: 0,
        gimbalYawRad: 0,
        rcsTorqueCmdBodyNm: ZERO_VEC3,
        releaseHoldDown: this.discreteFlags.holdDownRelease,
        centerEngineCutoff: this.discreteFlags.centerEngineCutoff,
        stageSeparate: false,
        jettisonInterstage: this.discreteFlags.interstageJettison,
        jettisonLes: this.discreteFlags.lesJettison,
      };
    }

    // 3. Stage Sequencer, Staging Coast & Switch Selector Discretes
    let ignited = false;
    let throttleCmd = 0;
    let stageSeparate = false;

    if (this.stagingCoastRemainingSec > 0) {
      this.stagingCoastRemainingSec = Math.max(0, this.stagingCoastRemainingSec - dt);
      this.discreteFlags.stageSepArm = true;
      this.discreteFlags.engineCutoff = true;
      stageSeparate = sensors.activeStage < this.activeStage;
    } else if (this.activeStage === 1) {
      // Stage 1 (S-IC)
      if (!sensors.holdDownReleased && this.launchPreset === "LAUNCH_FULL") {
        this.mode = "PRE_LAUNCH";
        ignited = true;
        if (t < LAUNCH_HOLD_DOWN_RELEASE_SEC) {
          // Smooth F-1 thrust buildup on LC-39A hold-down arms (below 1.0 TWR until release)
          const frac = clamp(t / LAUNCH_HOLD_DOWN_RELEASE_SEC, 0, 1);
          throttleCmd = 0.25 + 0.55 * frac;
          this.discreteFlags.holdDownRelease = false;
        } else {
          throttleCmd = 1.0;
          this.discreteFlags.holdDownRelease = true;
          this.mode = "S1C_BOOST";
        }
      } else {
        this.mode = "S1C_BOOST";
        this.discreteFlags.holdDownRelease = true;
        ignited = true;
        throttleCmd = 1.0;
      }
      this.discreteFlags.engineCutoff = false;

      // S-IC IECO (Inboard Center Engine Cutoff) at T+135.2 s
      if (t >= S1C_IECO_SEC) {
        this.discreteFlags.centerEngineCutoff = true;
      }

      // Arm stage separation near S-IC burnout
      this.discreteFlags.stageSepArm = propKg <= 80_000 || t >= 156.0;

      // Trigger S-IC / S-II separation at propellant depletion or T >= 161.6 s
      if (sensors.holdDownReleased && ((t >= 140.0 && propKg <= 5_000) || t >= 161.6)) {
        this.activeStage = 2;
        this.mode = "S2_IGM";
        this.stageStartTimeSec = t;
        this.stagingCoastRemainingSec = 0.8;
        this.discreteFlags.centerEngineCutoff = false;
        this.discreteFlags.stageSepArm = true;
        this.discreteFlags.engineCutoff = true;
        this.pitchIntegralRad = 0;
        this.yawIntegralRad = 0;
        ignited = false;
        throttleCmd = 0;
        stageSeparate = true;
      }
    } else if (this.activeStage === 2) {
      // Stage 2 (S-II)
      this.mode = "S2_IGM";
      this.discreteFlags.holdDownRelease = true;
      this.discreteFlags.engineCutoff = false;
      ignited = true;
      throttleCmd = 1.0;

      const stageElapsed = Math.max(0, t - this.stageStartTimeSec);

      // Interstage ring jettison (+30 s after S-II ignition or T >= 191.6 s)
      if (stageElapsed >= 30.0 || t >= 191.6) {
        this.discreteFlags.interstageJettison = true;
      }
      // LES tower jettison (+36 s after S-II ignition or T >= 197.6 s)
      if (stageElapsed >= 36.0 || t >= 197.6) {
        this.discreteFlags.lesJettison = true;
      }
      // S-II Center Engine Cutoff (CECO) at T+460.6 s
      if (t >= S2_CECO_SEC) {
        this.discreteFlags.centerEngineCutoff = true;
      }

      this.discreteFlags.stageSepArm = propKg <= 18_000 || t >= 542.0;

      // Trigger S-II / S-IVB separation at propellant depletion or T >= 547.6 s
      if ((stageElapsed >= 250.0 && propKg <= 2_500) || t >= 547.6) {
        this.activeStage = 3;
        this.mode = "S4B_IGM";
        this.stageStartTimeSec = t;
        this.stagingCoastRemainingSec = 1.0;
        this.discreteFlags.interstageJettison = true;
        this.discreteFlags.lesJettison = true;
        this.discreteFlags.centerEngineCutoff = false;
        this.discreteFlags.stageSepArm = true;
        this.discreteFlags.engineCutoff = true;
        this.pitchIntegralRad = 0;
        this.yawIntegralRad = 0;
        ignited = false;
        throttleCmd = 0;
        stageSeparate = true;
      }
    } else if (this.activeStage === 3) {
      // Stage 3 (S-IVB)
      this.mode = "S4B_IGM";
      this.discreteFlags.holdDownRelease = true;
      this.discreteFlags.interstageJettison = true;
      this.discreteFlags.lesJettison = true;
      this.discreteFlags.centerEngineCutoff = false;
      this.discreteFlags.stageSepArm = false;

      // Automatic SECO-1 circular Earth Parking Orbit cutoff
      if (vH >= vCircAtR || propKg <= 1_000) {
        this.activeStage = 4;
        this.mode = "ORBIT_HOLD";
        this.discreteFlags.engineCutoff = true;
        this.velocityToGoMps = 0;
        this.timeToCutoffSec = 0;
        this.pitchIntegralRad = 0;
        this.yawIntegralRad = 0;
        ignited = false;
        throttleCmd = 0;
        stageSeparate = true;
      } else {
        this.discreteFlags.engineCutoff = false;
        ignited = true;
        throttleCmd = 1.0;
      }
    } else {
      // Stage 4 (Earth Parking Orbit Hold)
      this.mode = "ORBIT_HOLD";
      this.discreteFlags.holdDownRelease = true;
      this.discreteFlags.interstageJettison = true;
      this.discreteFlags.lesJettison = true;
      this.discreteFlags.centerEngineCutoff = false;
      this.discreteFlags.stageSepArm = false;
      this.discreteFlags.engineCutoff = true;
      this.velocityToGoMps = 0;
      this.timeToCutoffSec = 0;
      ignited = false;
      throttleCmd = 0;
    }

    // Keep stageSeparate asserted if physics stage has not yet caught up to LVDC's stage
    if (sensors.activeStage < this.activeStage) {
      stageSeparate = true;
    }

    // 4. Compute Attitude Guidance Quaternion (S-IC Pitch Program vs S-II/S-IVB IGM)
    let qDesired: Quat = IDENTITY_QUAT;
    const aSensedMag = vecNorm(aSensedBody);

    if (this.activeStage === 1) {
      // Estimate TGO to SECO-1 (~695 s nominal)
      this.timeToCutoffSec = Math.max(0, 695 - t);

      // Roll program: T+10..20 s smooth +1.8 deg/s ramp from 0 deg to +18 deg (72 deg azimuth)
      if (!this.rollProgramComplete && sensors.holdDownReleased && t >= 10.0) {
        const rollRateRad = 1.8 * DEG_TO_RAD;
        this.rollAngleRad = Math.min(LAUNCH_ROLL_TARGET_RAD, this.rollAngleRad + rollRateRad * dt);
        if (this.rollAngleRad >= LAUNCH_ROLL_TARGET_RAD - 1e-6) {
          this.rollAngleRad = LAUNCH_ROLL_TARGET_RAD;
          this.rollProgramComplete = true;
        }
      }
      this.igmRollCmdDeg = this.rollAngleRad * RAD_TO_DEG;

      // Pitch schedule (angle from local vertical toward downrange)
      let pitchFromVertDeg = 0;
      if (sensors.holdDownReleased && t >= 13.0) {
        if (t < 26.0) {
          // Gentle post-tower pitch kickover: 0 -> 2.1 deg
          pitchFromVertDeg = ((t - 13.0) / 13.0) * 2.1;
        } else if (t < S1C_IECO_SEC) {
          // Main atmospheric gravity-turn pitch schedule: 2.1 -> 53.0 deg
          pitchFromVertDeg = 2.1 + ((t - 26.0) / (S1C_IECO_SEC - 26.0)) * (53.0 - 2.1);
        } else {
          // Post-IECO pitch schedule: 53.0 -> 59.0 deg
          pitchFromVertDeg = 53.0 + (t - S1C_IECO_SEC) * 0.22;
        }

        // Max-Q AoA load-relief limiter (T = 45..120 s): stay within +/-2.5 deg of velocity vector
        const vSurfMag = vecNorm(this.navVelEnuMps);
        if (t >= 45.0 && t <= 120.0 && vSurfMag > 100) {
          const vUp = vecDot(this.navVelEnuMps, uR);
          const vDown = vecDot(this.navVelEnuMps, uDr);
          const velPitchFromVertDeg = Math.atan2(vDown, Math.max(vUp, 1.0)) * RAD_TO_DEG;
          pitchFromVertDeg = clamp(
            pitchFromVertDeg,
            velPitchFromVertDeg - 2.5,
            velPitchFromVertDeg + 2.5
          );
        }

        pitchFromVertDeg = clamp(pitchFromVertDeg, 0, 62.0);
      }

      this.igmPitchCmdDeg = pitchFromVertDeg;
      this.igmYawCmdDeg = 0;

      // Construct desired body basis for Stage 1 (respecting roll program during vertical climb)
      const pitchRad = pitchFromVertDeg * DEG_TO_RAD;
      const cosP = Math.cos(pitchRad);
      const sinP = Math.sin(pitchRad);
      const zDes = vecNormalize(
        vecAddScaled(vecAddScaled(ZERO_VEC3, uR, cosP), uDr, sinP),
        [0, 0, 1]
      );
      const xNominal = vecNormalize(
        vecAddScaled(vecAddScaled(ZERO_VEC3, uDr, cosP), uR, -sinP),
        uDr
      );
      const yNominal = vecNormalize(vecCross(zDes, xNominal), uPort);

      // Apply remaining roll offset relative to completed 72 deg azimuth frame
      const rollOffset = this.rollAngleRad - LAUNCH_ROLL_TARGET_RAD;
      const cosR = Math.cos(rollOffset);
      const sinR = Math.sin(rollOffset);
      const xDes = vecNormalize(
        vecAddScaled(vecAddScaled(ZERO_VEC3, xNominal, cosR), yNominal, sinR),
        xNominal
      );
      const yDes = vecNormalize(vecCross(zDes, xDes), yNominal);
      qDesired = quatFromBasis(xDes, yDes, zDes);
    } else if (this.activeStage === 2 || this.activeStage === 3) {
      // Closed-Loop Vacuum Iterative Guidance Mode (IGM) targeting 185.2 km circular EPO
      this.rollAngleRad = LAUNCH_ROLL_TARGET_RAD;
      this.rollProgramComplete = true;
      this.igmRollCmdDeg = LAUNCH_ROLL_TARGET_RAD * RAD_TO_DEG;

      const aEst = aSensedMag >= 4.0 ? aSensedMag : this.activeStage === 2 ? 10.5 : 8.5;
      const tgo = clamp(this.velocityToGoMps / Math.max(aEst, 3.0), 1.0, 520.0);
      this.timeToCutoffSec = tgo;

      // Effective IGM time-to-go horizon (floor at 25 s avoids end-of-burn gain blowup)
      const tEff = clamp(tgo, 25.0, 460.0);

      // Effective radial gravity reduced by orbital centrifugal acceleration
      const gLoc = EARTH_MU / (rMag * rMag);
      const gEff = gLoc - (vH * vH) / rMag;

      // Linear-tangent / IGM terminal boundary condition: r -> r_tgt, v_r -> 0
      const dr = TARGET_ORBIT_RADIUS_M - rMag;
      const aRadialNet = clamp((6.0 * dr) / (tEff * tEff) - (4.0 * vR) / tEff, -5.0, 5.0);
      const aRadialCmd = gEff + aRadialNet;

      const sinGamma = clamp(aRadialCmd / Math.max(aEst, 5.0), -0.65, 0.65);
      const gammaRad = Math.asin(sinGamma);
      const pitchFromVertDeg = 90.0 - gammaRad * RAD_TO_DEG;

      // Gentle cross-track velocity damping to hold 72 deg launch azimuth plane (~32.5 deg inc)
      const vCrossSurf = vecDot(this.navVelEnuMps, uPort);
      const yawCmdRad = clamp(0.008 * vCrossSurf, -5.0 * DEG_TO_RAD, 5.0 * DEG_TO_RAD);

      this.igmPitchCmdDeg = pitchFromVertDeg;
      this.igmYawCmdDeg = yawCmdRad * RAD_TO_DEG;

      const cosG = Math.cos(gammaRad);
      const sinG = Math.sin(gammaRad);
      const zInPlane = vecAddScaled(vecAddScaled(ZERO_VEC3, uDr, cosG), uR, sinG);
      // Positive yawCmdRad yaws nose toward -uPort (starboard) to counter +uPort cross-track drift
      const zDes = vecNormalize(vecAddScaled(zInPlane, uPort, -Math.sin(yawCmdRad)), uDr);
      const xDes = vecNormalize(vecCross(uPort, zDes), [-uR[0], -uR[1], -uR[2]]);
      const yDes = vecNormalize(vecCross(zDes, xDes), uPort);
      qDesired = quatFromBasis(xDes, yDes, zDes);
    } else {
      // Stage 4: Local horizontal orbital hold
      this.igmPitchCmdDeg = 90.0;
      this.igmYawCmdDeg = 0;
      this.igmRollCmdDeg = LAUNCH_ROLL_TARGET_RAD * RAD_TO_DEG;
      const zDes = uDr;
      const xDes = vecNormalize(vecCross(uPort, zDes), [-uR[0], -uR[1], -uR[2]]);
      const yDes = vecNormalize(vecCross(zDes, xDes), uPort);
      qDesired = quatFromBasis(xDes, yDes, zDes);
    }

    // 5. 3-Axis TVC & Roll Autopilot
    const errRaw = computeBodyAttitudeErrorRad(qAtt, qDesired);
    const maxErrRad = 25 * DEG_TO_RAD;
    const errX = clamp(errRaw[0], -maxErrRad, maxErrRad);
    const errY = clamp(errRaw[1], -maxErrRad, maxErrRad);
    const errZ = clamp(errRaw[2], -maxErrRad, maxErrRad);

    let gimbalPitchRad = 0;
    let gimbalYawRad = 0;
    let rollNorm = 0;

    if (ignited && throttleCmd > 0 && sensors.holdDownReleased && this.activeStage <= 3) {
      const gimbalMaxRad = SATURN_V_STAGES[this.activeStage - 1].gimbalMaxRad;
      const intLimitRad = Math.min(2.5 * DEG_TO_RAD, 0.5 * gimbalMaxRad);

      // Zero integral trim whenever LVDC is not primary authority (prevents CMC_BACKUP windup)
      if (authority !== "LVDC_PRIMARY") {
        this.pitchIntegralRad = 0;
        this.yawIntegralRad = 0;
      } else {
        // Integral trim cancels transonic aero asymmetry torque & lateral CG offsets
        this.pitchIntegralRad = clamp(
          this.pitchIntegralRad + 0.22 * errY * dt,
          -intLimitRad,
          intLimitRad
        );
        this.yawIntegralRad = clamp(
          this.yawIntegralRad + 0.22 * errX * dt,
          -intLimitRad,
          intLimitRad
        );
      }

      // PD + I TVC control law (+gimbalPitch -> +Y, +gimbalYaw -> +X)
      const kp = 0.8;
      const kd = 1.5;
      gimbalPitchRad = clamp(
        kp * errY - kd * omega[1] + this.pitchIntegralRad,
        -gimbalMaxRad,
        gimbalMaxRad
      );
      gimbalYawRad = clamp(
        kp * errX - kd * omega[0] + this.yawIntegralRad,
        -gimbalMaxRad,
        gimbalMaxRad
      );
      rollNorm = clamp(1.2 * errZ - 1.8 * omega[2], -1, 1);
    } else {
      if (authority !== "LVDC_PRIMARY") {
        this.pitchIntegralRad = 0;
        this.yawIntegralRad = 0;
      }
      if (sensors.holdDownReleased) {
        // Unpowered coast / orbital hold: APS roll damping only
        rollNorm = clamp(0.6 * errZ - 1.5 * omega[2], -1, 1);
      }
    }

    this.gimbalPitchCmdRad = gimbalPitchRad;
    this.gimbalYawCmdRad = gimbalYawRad;

    const rcsTorqueCmdBodyNm: Vec3 = [0, 0, rollNorm * LVDC_ROLL_TORQUE_FULL_SCALE_NM];

    return {
      ignited,
      throttleCmd,
      gimbalPitchRad,
      gimbalYawRad,
      rcsTorqueCmdBodyNm,
      releaseHoldDown: this.discreteFlags.holdDownRelease,
      centerEngineCutoff: this.discreteFlags.centerEngineCutoff,
      stageSeparate,
      jettisonInterstage: this.discreteFlags.interstageJettison,
      jettisonLes: this.discreteFlags.lesJettison,
    };
  }

  /**
   * Initialize the IBM LVDC and ST-124M inertial platform for S-IVB Trans-Lunar Injection (TLI).
   * Supports dynamic TLI window (`burnStartTimeSec`) and 3D inclined orbital plane normal
   * (`orbitalNormalEci`) computed from the spacecraft's actual achieved Earth Parking Orbit.
   */
  public resetForTli(
    preset: CislunarScenarioPreset,
    initPosEciM: Vec3,
    initVelEciMps: Vec3,
    targetVgoMps: number = LVDC_DEFAULT_TLI_VGO_MPS,
    options?: Omit<LvdcTliTargetOptions, "targetVgoMps"> & {
      readonly currentMissionTimeSec?: number;
    }
  ): void {
    this.tliPreset = preset;
    this.activeStage = 3;
    this.cycleCount = 0;

    this.navPosEciM = sanitizeVec3(initPosEciM);
    this.navVelEciMps = sanitizeVec3(initVelEciMps);
    this.navPosEnuM = ZERO_VEC3;
    this.navVelEnuMps = ZERO_VEC3;
    this.navAltitudeM = Math.max(0, vecNorm(this.navPosEciM) - EARTH_RADIUS);
    this.navSpeedMps = vecNorm(this.navVelEciMps);

    this.tliOrbitalNormalEci = options?.orbitalNormalEci
      ? vecNormalize(sanitizeVec3(options.orbitalNormalEci), [0, 0, 1])
      : [0, 0, 1];

    this.pitchIntegralRad = 0;
    this.yawIntegralRad = 0;
    this.gimbalPitchCmdRad = 0;
    this.gimbalYawCmdRad = 0;
    this.igmPitchCmdDeg = 0;
    this.igmYawCmdDeg = 0;
    this.igmRollCmdDeg = 0;

    const safeVgo = Math.max(0, finiteOrZero(targetVgoMps));
    const currentMissionTimeSec =
      options?.currentMissionTimeSec !== undefined
        ? finiteOrZero(options.currentMissionTimeSec)
        : 0;

    if (preset === "TLI_FULL") {
      this.mode = "ORBIT_HOLD";
      this.lastAuthority = "LVDC_PRIMARY";
      this.seco2Complete = false;
      this.tliBurnStartTimeSec =
        options?.burnStartTimeSec !== undefined
          ? finiteOrZero(options.burnStartTimeSec)
          : TLI_PRE_IGNITION_COUNTDOWN_SEC;
      this.velocityToGoMps = safeVgo;
      this.timeToCutoffSec =
        Math.max(0, this.tliBurnStartTimeSec - currentMissionTimeSec) + safeVgo / 11.25;
      this.discreteFlags = {
        holdDownRelease: true,
        centerEngineCutoff: false,
        stageSepArm: false,
        interstageJettison: true,
        lesJettison: true,
        engineCutoff: false,
      };
    } else if (preset === "TLI_BURN") {
      this.mode = "TLI_IGM";
      this.lastAuthority = "LVDC_PRIMARY";
      this.seco2Complete = false;
      this.tliBurnStartTimeSec =
        options?.burnStartTimeSec !== undefined
          ? finiteOrZero(options.burnStartTimeSec)
          : Number.NEGATIVE_INFINITY;
      this.velocityToGoMps = safeVgo;
      this.timeToCutoffSec = safeVgo / 11.25;
      this.discreteFlags = {
        holdDownRelease: true,
        centerEngineCutoff: false,
        stageSepArm: false,
        interstageJettison: true,
        lesJettison: true,
        engineCutoff: false,
      };
    } else {
      // S-IVB already separated in TD&E, Translunar Coast, and LOI presets
      this.mode = "DETACHED";
      this.lastAuthority = "DETACHED";
      this.seco2Complete = true;
      this.tliBurnStartTimeSec = Number.NEGATIVE_INFINITY;
      this.velocityToGoMps = 0;
      this.timeToCutoffSec = 0;
      this.discreteFlags = {
        holdDownRelease: true,
        centerEngineCutoff: false,
        stageSepArm: true,
        interstageJettison: true,
        lesJettison: true,
        engineCutoff: true,
      };
    }
  }

  /**
   * Update dynamic TLI target delta-V, ignition window, and orbital plane normal while
   * preserving the ST-124M inertial platform's independent navigation state (zero truth reset).
   */
  public configureTliTarget(options: LvdcTliTargetOptions): void {
    if (this.mode === "DETACHED") {
      return;
    }
    const safeVgo = Math.max(0, finiteOrZero(options.targetVgoMps));
    this.velocityToGoMps = safeVgo;
    if (options.burnStartTimeSec !== undefined) {
      this.tliBurnStartTimeSec = finiteOrZero(options.burnStartTimeSec);
    }
    if (options.orbitalNormalEci !== undefined) {
      this.tliOrbitalNormalEci = vecNormalize(sanitizeVec3(options.orbitalNormalEci), [0, 0, 1]);
    }
    this.seco2Complete = false;
    this.mode = "ORBIT_HOLD";
    this.discreteFlags.engineCutoff = false;
  }

  /**
   * Advance IBM LVDC ST-124M navigation and S-IVB J-2 TLI guidance by `dtSec`.
   * Automatically transitions to `DETACHED` once `stackConfig !== "SIVB_STACK"`.
   */
  public stepTli(dtSec: number, sensors: LvdcTliSensors, authority: LvdcAuthority): LvdcTliCommand {
    const dt = Number.isFinite(dtSec) && dtSec > 0 ? dtSec : 0;
    this.cycleCount += Math.round(dt * LVDC_CLOCK_CYCLES_PER_SEC);

    // Enforce sticky DETACHED once detached, authority is DETACHED, or CSM separated from S-IVB
    if (
      this.mode === "DETACHED" ||
      authority === "DETACHED" ||
      sensors.stackConfig !== "SIVB_STACK"
    ) {
      this.mode = "DETACHED";
      this.lastAuthority = "DETACHED";
      this.seco2Complete = true;
      this.velocityToGoMps = 0;
      this.timeToCutoffSec = 0;
      this.gimbalPitchCmdRad = 0;
      this.gimbalYawCmdRad = 0;
      this.pitchIntegralRad = 0;
      this.yawIntegralRad = 0;
      this.discreteFlags.engineCutoff = true;
      this.discreteFlags.stageSepArm = true;
      return {
        engineId: "NONE",
        ignited: false,
        gimbalPitchRad: 0,
        gimbalYawRad: 0,
        rcsTorqueCmdBodyNm: ZERO_VEC3,
        seco2Complete: true,
      };
    }

    this.lastAuthority = authority;

    const t = finiteOrZero(sensors.missionTimeSec);
    const s4bPropKg = Math.max(0, finiteOrZero(sensors.s4bPropellantKg));
    const qAtt = sanitizeQuat(sensors.attitude);
    const omega = sanitizeVec3(sensors.angularVelocityBodyRadPerSec);
    const aSensedBody = sanitizeVec3(sensors.sensedSpecificForceBodyMps2);

    // 1. Update independent ST-124M ECI inertial navigation state (substepped on long coast steps)
    if (dt > 0) {
      const aSensedEci = quatRotateVec(qAtt, aSensedBody);
      const substeps = dt <= 0.1 ? 1 : Math.ceil(dt / 0.1);
      const h = dt / substeps;
      for (let s = 0; s < substeps; s++) {
        const g0 = computeSt124mEarthGravityEci(this.navPosEciM);
        const a0 = vecAdd(g0, aSensedEci);
        const pMid = vecAddScaled(
          vecAddScaled(this.navPosEciM, this.navVelEciMps, 0.5 * h),
          a0,
          0.125 * h * h
        );
        const gMid = computeSt124mEarthGravityEci(pMid);
        const aMid = vecAdd(gMid, aSensedEci);
        const vNext = vecAddScaled(this.navVelEciMps, aMid, h);
        const pNext: Vec3 = [
          this.navPosEciM[0] + 0.5 * (this.navVelEciMps[0] + vNext[0]) * h,
          this.navPosEciM[1] + 0.5 * (this.navVelEciMps[1] + vNext[1]) * h,
          this.navPosEciM[2] + 0.5 * (this.navVelEciMps[2] + vNext[2]) * h,
        ];
        this.navPosEciM = sanitizeVec3(pNext);
        this.navVelEciMps = sanitizeVec3(vNext);
      }
    }
    this.navAltitudeM = Math.max(0, vecNorm(this.navPosEciM) - EARTH_RADIUS);
    this.navSpeedMps = vecNorm(this.navVelEciMps);

    // 2. Immediate engine stop discrete override
    if (sensors.engineStopDiscrete) {
      this.discreteFlags.engineCutoff = true;
      this.gimbalPitchCmdRad = 0;
      this.gimbalYawCmdRad = 0;
      this.pitchIntegralRad = 0;
      this.yawIntegralRad = 0;
      return {
        engineId: "NONE",
        ignited: false,
        gimbalPitchRad: 0,
        gimbalYawRad: 0,
        rcsTorqueCmdBodyNm: ZERO_VEC3,
        seco2Complete: this.seco2Complete,
      };
    }

    // 3. Post-SECO-2 idle hold
    if (this.seco2Complete) {
      this.mode = "ORBIT_HOLD";
      this.velocityToGoMps = 0;
      this.timeToCutoffSec = 0;
      this.gimbalPitchCmdRad = 0;
      this.gimbalYawCmdRad = 0;
      this.discreteFlags.engineCutoff = true;
      return {
        engineId: "NONE",
        ignited: false,
        gimbalPitchRad: 0,
        gimbalYawRad: 0,
        rcsTorqueCmdBodyNm: ZERO_VEC3,
        seco2Complete: true,
      };
    }

    // Desired prograde attitude strictly from independent ST-124M ECI velocity
    const progradeDir = vecNormalize(this.navVelEciMps, [0, -1, 0]);
    const qDesired = buildEciAttitude(progradeDir, this.tliOrbitalNormalEci);
    const errRaw = computeBodyAttitudeErrorRad(qAtt, qDesired);
    const maxErrRad = 20 * DEG_TO_RAD;
    const errX = clamp(errRaw[0], -maxErrRad, maxErrRad);
    const errY = clamp(errRaw[1], -maxErrRad, maxErrRad);
    const errZ = clamp(errRaw[2], -maxErrRad, maxErrRad);

    this.igmPitchCmdDeg = Math.atan2(progradeDir[1], progradeDir[0]) * RAD_TO_DEG;
    this.igmYawCmdDeg = 0;
    this.igmRollCmdDeg = 0;

    // 4. Pre-ignition EPO orbit hold / ullage countdown until dynamic `tliBurnStartTimeSec`
    const waitingForIgnition =
      Number.isFinite(this.tliBurnStartTimeSec) &&
      (this.tliPreset === "TLI_FULL" || this.tliBurnStartTimeSec > 0) &&
      t < this.tliBurnStartTimeSec - 1e-6;
    if (waitingForIgnition) {
      this.mode = "ORBIT_HOLD";
      this.gimbalPitchCmdRad = 0;
      this.gimbalYawCmdRad = 0;
      this.discreteFlags.engineCutoff = false;
      this.timeToCutoffSec =
        Math.max(0, this.tliBurnStartTimeSec - t) + this.velocityToGoMps / 11.25;

      // Hold prograde attitude cleanly via S-IVB APS during countdown
      const rcsTorqueCmdBodyNm: Vec3 = [
        clamp(6_000 * errX - 18_000 * omega[0], -10_000, 10_000),
        clamp(6_000 * errY - 18_000 * omega[1], -10_000, 10_000),
        clamp(6_000 * errZ - 18_000 * omega[2], -12_000, 12_000),
      ];
      return {
        engineId: "NONE",
        ignited: false,
        gimbalPitchRad: 0,
        gimbalYawRad: 0,
        rcsTorqueCmdBodyNm,
        seco2Complete: false,
      };
    }

    // 5. Active S-IVB J-2 TLI Burn & ST-124M Sensed Non-Gravitational Delta-V Cutoff
    this.mode = "TLI_IGM";
    const aSensedMag = vecNorm(aSensedBody);

    if (aSensedMag > 0.5 && dt > 0) {
      this.velocityToGoMps = Math.max(0, this.velocityToGoMps - aSensedMag * dt);
    }

    // Cutoff on nearest tick to Vgo = 0 (or S-IVB propellant depletion) -> SECO-2!
    const halfTickDv = aSensedMag > 0.5 ? 0.5 * aSensedMag * dt : 0;
    if (this.velocityToGoMps <= halfTickDv || s4bPropKg <= 10) {
      this.seco2Complete = true;
      this.mode = "ORBIT_HOLD";
      this.velocityToGoMps = 0;
      this.timeToCutoffSec = 0;
      this.gimbalPitchCmdRad = 0;
      this.gimbalYawCmdRad = 0;
      this.pitchIntegralRad = 0;
      this.yawIntegralRad = 0;
      this.discreteFlags.engineCutoff = true;
      return {
        engineId: "NONE",
        ignited: false,
        gimbalPitchRad: 0,
        gimbalYawRad: 0,
        rcsTorqueCmdBodyNm: ZERO_VEC3,
        seco2Complete: true,
      };
    }

    this.discreteFlags.engineCutoff = false;
    this.timeToCutoffSec =
      aSensedMag > 1.0 ? this.velocityToGoMps / aSensedMag : this.velocityToGoMps / 11.25;

    // Prograde J-2 TVC steering (+/-7.0 deg) with integral trim for lateral CG offset
    const gimbalMax = SIVB_TLI_SPEC.gimbalMaxRad;
    const intLim = 2.0 * DEG_TO_RAD;
    if (authority !== "LVDC_PRIMARY") {
      this.pitchIntegralRad = 0;
      this.yawIntegralRad = 0;
    } else {
      this.pitchIntegralRad = clamp(this.pitchIntegralRad + 0.25 * errY * dt, -intLim, intLim);
      this.yawIntegralRad = clamp(this.yawIntegralRad + 0.25 * errX * dt, -intLim, intLim);
    }

    const gimbalPitchRad = clamp(
      1.0 * errY - 2.2 * omega[1] + this.pitchIntegralRad,
      -gimbalMax,
      gimbalMax
    );
    const gimbalYawRad = clamp(
      1.0 * errX - 2.2 * omega[0] + this.yawIntegralRad,
      -gimbalMax,
      gimbalMax
    );

    this.gimbalPitchCmdRad = gimbalPitchRad;
    this.gimbalYawCmdRad = gimbalYawRad;

    // S-IVB APS roll hold & rate damping
    const rollTorqueNm = clamp(8_000 * errZ - 20_000 * omega[2], -18_000, 18_000);

    return {
      engineId: "J2_TLI",
      ignited: true,
      gimbalPitchRad,
      gimbalYawRad,
      rcsTorqueCmdBodyNm: [0, 0, rollTorqueNm],
      seco2Complete: false,
    };
  }

  /**
   * Return an immutable, finite, inspectable telemetry snapshot of the IBM LVDC.
   */
  public getSnapshot(authority?: LvdcAuthority): LvdcSnapshot {
    const resolvedAuthority: LvdcAuthority =
      this.mode === "DETACHED" ? "DETACHED" : (authority ?? this.lastAuthority);

    const flags: LvdcDiscreteFlags = {
      holdDownRelease: this.discreteFlags.holdDownRelease,
      centerEngineCutoff: this.discreteFlags.centerEngineCutoff,
      stageSepArm: this.discreteFlags.stageSepArm,
      interstageJettison: this.discreteFlags.interstageJettison,
      lesJettison: this.discreteFlags.lesJettison,
      engineCutoff: this.discreteFlags.engineCutoff,
    };

    return {
      mode: this.mode,
      authority: resolvedAuthority,
      activeStage: this.activeStage,
      cycleCount: this.cycleCount,
      majorModeLabel: LVDC_MODE_LABELS[this.mode],
      igmPitchCmdDeg: finiteOrZero(this.igmPitchCmdDeg),
      igmYawCmdDeg: finiteOrZero(this.igmYawCmdDeg),
      igmRollCmdDeg: finiteOrZero(this.igmRollCmdDeg),
      gimbalPitchCmdRad: finiteOrZero(this.gimbalPitchCmdRad),
      gimbalYawCmdRad: finiteOrZero(this.gimbalYawCmdRad),
      targetOrbitAltKm: TARGET_ORBIT_ALT_KM,
      velocityToGoMps: Math.max(0, finiteOrZero(this.velocityToGoMps)),
      timeToCutoffSec: Math.max(0, finiteOrZero(this.timeToCutoffSec)),
      navSpeedMps: Math.max(0, finiteOrZero(this.navSpeedMps)),
      navAltitudeM: Math.max(0, finiteOrZero(this.navAltitudeM)),
      discreteFlags: flags,
    };
  }

  private modeForLaunchStage(stage: SaturnVStageIndex): LvdcMode {
    if (stage === 1) return "S1C_BOOST";
    if (stage === 2) return "S2_IGM";
    if (stage === 3) return "S4B_IGM";
    return "ORBIT_HOLD";
  }
}
