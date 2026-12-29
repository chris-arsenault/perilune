/**
 * Pure TypeScript IBM Saturn V Launch Vehicle Digital Computer (LVDC) &
 * ST-124M Stabilized Inertial Platform for Apollo 11 Saturn V Ascent and
 * S-IVB Trans-Lunar Injection (TLI).
 *
 * Boundaries:
 * - Pure float64 TypeScript that imports only `../contracts`.
 * - Attitude, velocity and position come only from ST-124M gimbal angles and accelerometer pulses
 *   (`St124mReading`), integrated in inertial space with the LVDC's own gravity model from the pad
 *   to translunar injection. Rates come from the instrument unit's rate gyros.
 * - The flight azimuth and the parking-orbit plane are launch data loaded before liftoff.
 * - The translunar injection target arrives by command uplink. Without one the S-IVB does not
 *   relight.
 *
 * Launch (`stepLaunch`): hold-down thrust buildup, roll to the flight azimuth, pitch program with a
 * Max-Q angle-of-attack limit, staging and jettisons, then guidance that brings altitude, vertical
 * speed and distance from the target plane to their goals together, and SECO-1 at circular speed.
 *
 * Orbit and injection (`stepOrbit`): attitude hold along the velocity vector on the auxiliary
 * propulsion system, J-2 relight at the uplinked time, and SECO-2 once the accelerometers show the
 * uplinked velocity gain.
 *
 * Strict SI units throughout (m, kg, s, rad, N, N*m).
 */

import {
  DEG_TO_RAD,
  EARTH_J2,
  EARTH_MU,
  EARTH_OMEGA,
  EARTH_RADIUS,
  IDENTITY_QUAT,
  RAD_TO_DEG,
  SATURN_V_STAGES,
  SIVB_TLI_SPEC,
  ZERO_VEC3,
  ST124M_PULSE_MPS,
  type CislunarStackConfig,
  type LaunchTargets,
  type LvdcAuthority,
  type LvdcDiscreteFlags,
  type LvdcMode,
  type LvdcSnapshot,
  type Quat,
  type SaturnVStageIndex,
  type St124mReading,
  type Vec3,
} from "../contracts";

// ---------------------------------------------------------------------------
// Public Sensor & Actuator Contracts
// ---------------------------------------------------------------------------

/** What the LVDC reads during launch: its clock, its platform, and stage discretes. */
export interface LvdcLaunchSensors {
  readonly missionTimeSec: number;
  readonly activeStage: SaturnVStageIndex;
  readonly stagePropellantKg: number;
  readonly stagePropellantPct: number;
  readonly inertial: St124mReading;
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

/** What the LVDC reads from parking orbit on. */
export interface LvdcOrbitSensors {
  readonly missionTimeSec: number;
  readonly stackConfig: CislunarStackConfig;
  readonly s4bPropellantKg: number;
  readonly inertial: St124mReading;
  readonly engineStopDiscrete: boolean;
}

/** J-2 propulsion, TVC gimbal, APS roll, and SECO-2 commands emitted from parking orbit on. */
export interface LvdcOrbitCommand {
  readonly engineId: "NONE" | "J2_TLI";
  readonly ignited: boolean;
  readonly gimbalPitchRad: number;
  readonly gimbalYawRad: number;
  readonly rcsTorqueCmdBodyNm: Vec3;
  readonly seco2Complete: boolean;
}

/** Translunar injection as uplinked: when to relight, and how much velocity to gain. */
export interface LvdcInjectionTarget {
  readonly tIgnSec: number;
  readonly deltaVMps: number;
}

/** A state for the LVDC to start from part-way through a flight, for jump-in checkpoints. */
export interface LvdcCheckpoint {
  readonly missionTimeSec: number;
  /** Stage in flight; 4 is parking orbit. */
  readonly stage: SaturnVStageIndex;
  readonly positionEciM: Vec3;
  readonly velocityEciMps: Vec3;
  readonly injection?: LvdcInjectionTarget;
  /** True once the spacecraft has left the S-IVB. */
  readonly detached?: boolean;
}

// ---------------------------------------------------------------------------
// LVDC Constants & Calibration
// ---------------------------------------------------------------------------

/** Nominal IBM LVDC serial clock instruction rate (~2.048 MHz / 168 ≈ 12,190 cycles/s). */
export const LVDC_CLOCK_CYCLES_PER_SEC = 12_190;

/** Full-scale roll torque reference used to map `rcsTorqueCmdBodyNm[2]` to `[-1, +1]` (N*m). */
export const LVDC_ROLL_TORQUE_FULL_SCALE_NM = 12_000;

/** Hold-down thrust buildup window on `LAUNCH_FULL` before LC-39A clamp release (s). */
const LAUNCH_HOLD_DOWN_RELEASE_SEC = 1.5;

/** Authentic SA-506 inboard center-engine cutoff milestones from `SATURN_V_STAGES` (s). */
const S1C_IECO_SEC = SATURN_V_STAGES[0].centerCutoffSec ?? 135.2;
const S2_CECO_SEC = SATURN_V_STAGES[1].centerCutoffSec ?? 460.6;

const EARTH_SPIN: Vec3 = [0, 0, EARTH_OMEGA];

/** Average J-2 acceleration through the injection burn (m/s^2), for the time-to-cutoff estimate. */
const INJECTION_MEAN_ACCEL_MPS2 = 11.25;
/** How late the J-2 may come up and still fly the injection it was given (s). */
export const INJECTION_LATE_LIMIT_SEC = 5;
/** Time without thrust after which the burn counts as over (s). */
const ENGINE_OUT_SEC = 1;
/**
 * Attitude hold gains about X, Y, Z: torque per radian off, per radian a second, and the most the
 * thrusters give. The loaded stack has 1.3e7 kg*m^2 in pitch and yaw and 5.8e5 in roll, which
 * makes the damping ratio 0.8, and the loop keeps its damping at the 2 s steps of a fast coast.
 */
const APS_HOLD = {
  attitude: [20_000, 20_000, 6_000],
  rate: [810_000, 810_000, 94_000],
  limit: [10_000, 10_000, 12_000],
} as const;
/** Smoothing time of the sensed-acceleration estimate (s). */
const ACCEL_FILTER_SEC = 0.4;
/** Largest yaw taken out of the pitch plane to reach the target orbit plane (rad). */
const MAX_PLANE_YAW_RAD = 12 * DEG_TO_RAD;
/** Longest step of the coasting navigation integrator (s). */
const NAV_STEP_SEC = 2;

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

/** Spherical Earth gravity + J2 in `EARTH_INERTIAL` (ECI). */
function earthGravityEci(posEci: Vec3): Vec3 {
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

/** Unit normal of the orbit with this inclination and ascending node. */
function orbitNormal(inclinationRad: number, ascendingNodeRad: number): Vec3 {
  const s = Math.sin(inclinationRad);
  return [
    s * Math.sin(ascendingNodeRad),
    -s * Math.cos(ascendingNodeRad),
    Math.cos(inclinationRad),
  ];
}

// ---------------------------------------------------------------------------
// SaturnVLvdc Implementation
// ---------------------------------------------------------------------------

/** The Saturn V's guidance computer: navigation, guidance, staging and engine control. */
export class SaturnVLvdc {
  private mode: LvdcMode = "STANDBY";
  private lastAuthority: LvdcAuthority = "LVDC_PRIMARY";
  private activeStage: SaturnVStageIndex = 1;
  private cycleCount = 0;

  // Launch data
  private targets: LaunchTargets;
  /** Platform axes on inertial axes: up at the pad, right of the flight azimuth, along it. */
  private platform: readonly [Vec3, Vec3, Vec3] = [
    [1, 0, 0],
    [0, 1, 0],
    [0, 0, 1],
  ];
  private planeNormal: Vec3 = [0, 0, 1];
  private rollTargetRad = 0;

  // Navigation, from the ST-124M alone
  private navPosM: Vec3 = ZERO_VEC3;
  private navVelMps: Vec3 = ZERO_VEC3;
  private navTimeSec = 0;
  private lastPulses: Vec3 | null = null;
  private thrustAccelMps2 = 0;
  private navSpeedMps = 0;
  private navAltitudeM = 0;

  // Launch sequencer & staging state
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

  // Injection
  private injection: LvdcInjectionTarget | null = null;
  private seco2Complete = false;
  private lastThrustSec: number | null = null;
  /** Attitude held after SECO-2. */
  private holdAttitude: Quat | null = null;

  // Switch Selector discrete flags
  private discreteFlags: { -readonly [K in keyof LvdcDiscreteFlags]: boolean } = {
    holdDownRelease: false,
    centerEngineCutoff: false,
    stageSepArm: false,
    interstageJettison: false,
    lesJettison: false,
    engineCutoff: false,
  };

  constructor(targets: LaunchTargets) {
    this.targets = targets;
    this.resetForLaunch(targets);
  }

  /** Load the launch data and wait on the pad for liftoff. */
  public resetForLaunch(targets: LaunchTargets): void {
    this.loadTargets(targets);
    const [up] = this.platform;
    this.startFrom(1, vecAddScaled(ZERO_VEC3, up, EARTH_RADIUS), 0);
    this.navVelMps = vecCross(EARTH_SPIN, this.navPosM);
    this.updateDerivedNavigation();
    this.mode = "PRE_LAUNCH";
  }

  /**
   * Start part-way through a flight from a given state. Only jump-in checkpoints use this: a
   * flight from the pad keeps its own navigation.
   */
  public loadCheckpoint(targets: LaunchTargets, checkpoint: LvdcCheckpoint): void {
    const { stage, missionTimeSec, positionEciM, velocityEciMps, injection, detached } = checkpoint;
    this.loadTargets(targets);
    this.startFrom(stage, sanitizeVec3(positionEciM), missionTimeSec);
    this.navVelMps = sanitizeVec3(velocityEciMps);
    this.updateDerivedNavigation();
    this.rollAngleRad = this.rollTargetRad;
    this.rollProgramComplete = true;
    this.igmRollCmdDeg = this.rollTargetRad * RAD_TO_DEG;
    this.discreteFlags = {
      holdDownRelease: true,
      centerEngineCutoff: false,
      stageSepArm: false,
      interstageJettison: stage >= 3,
      lesJettison: stage >= 3,
      engineCutoff: stage === 4,
    };
    if (injection) {
      this.injection = injection;
      this.velocityToGoMps = injection.deltaVMps;
    }
    if (detached) {
      this.mode = "DETACHED";
      this.seco2Complete = true;
      this.discreteFlags.stageSepArm = true;
      this.velocityToGoMps = 0;
      this.timeToCutoffSec = 0;
    }
  }

  /**
   * Take a translunar injection target from the command uplink. It is refused, and `false`
   * returned, when it makes no sense: ignition already past, or the burn under way or done.
   */
  public commandInjection(target: LvdcInjectionTarget): boolean {
    const usable =
      this.mode !== "DETACHED" &&
      this.mode !== "TLI_IGM" &&
      !this.seco2Complete &&
      Number.isFinite(target.deltaVMps) &&
      target.deltaVMps > 0 &&
      target.tIgnSec >= this.navTimeSec;
    if (!usable) return false;
    this.injection = target;
    this.lastThrustSec = null;
    this.velocityToGoMps = target.deltaVMps;
    return true;
  }

  /** Attitude (body to inertial) the LVDC is holding in orbit, from its own navigation. */
  public orbitAttitudeCommand(): Quat {
    return (
      this.holdAttitude ??
      buildEciAttitude(
        vecNormalize(this.navVelMps, [0, 1, 0]),
        vecCross(this.navPosM, this.navVelMps)
      )
    );
  }

  /** How fast that attitude turns, on inertial axes (rad/s). */
  private orbitTurnRate(): Vec3 {
    if (this.holdAttitude) return ZERO_VEC3;
    const r2 = vecDot(this.navPosM, this.navPosM);
    return r2 > 0
      ? vecAddScaled(ZERO_VEC3, vecCross(this.navPosM, this.navVelMps), 1 / r2)
      : ZERO_VEC3;
  }

  private loadTargets(targets: LaunchTargets): void {
    this.targets = targets;
    const { flightAzimuthRad: az, padLatitudeRad: lat, padRightAscensionRad: ra } = targets;
    const up: Vec3 = [Math.cos(lat) * Math.cos(ra), Math.cos(lat) * Math.sin(ra), Math.sin(lat)];
    const east: Vec3 = [-Math.sin(ra), Math.cos(ra), 0];
    const north = vecCross(up, east);
    const downrange = vecAddScaled(
      vecAddScaled(ZERO_VEC3, east, Math.sin(az)),
      north,
      Math.cos(az)
    );
    this.platform = [up, vecCross(downrange, up), downrange];
    this.planeNormal = orbitNormal(targets.inclinationRad, targets.ascendingNodeRad);
    // The vehicle stands on the pad facing east.
    this.rollTargetRad = 0.5 * Math.PI - az;
  }

  private startFrom(stage: SaturnVStageIndex, positionEciM: Vec3, missionTimeSec: number): void {
    this.activeStage = stage;
    this.mode = this.modeForLaunchStage(stage);
    this.cycleCount = 0;
    this.lastAuthority = "LVDC_PRIMARY";
    this.navPosM = positionEciM;
    this.navTimeSec = finiteOrZero(missionTimeSec);
    this.lastPulses = null;
    this.thrustAccelMps2 = 0;
    this.stageStartTimeSec =
      stage === 1 ? 0 : stage === 2 ? 161.6 : stage === 3 ? 547.6 : missionTimeSec;
    this.stagingCoastRemainingSec = 0;
    this.pitchIntegralRad = 0;
    this.yawIntegralRad = 0;
    this.gimbalPitchCmdRad = 0;
    this.gimbalYawCmdRad = 0;
    this.igmPitchCmdDeg = 0;
    this.igmYawCmdDeg = 0;
    this.igmRollCmdDeg = 0;
    this.rollAngleRad = 0;
    this.rollProgramComplete = false;
    this.velocityToGoMps = 0;
    this.timeToCutoffSec = 0;
    this.injection = null;
    this.seco2Complete = false;
    this.lastThrustSec = null;
    this.holdAttitude = null;
    this.discreteFlags = {
      holdDownRelease: false,
      centerEngineCutoff: false,
      stageSepArm: false,
      interstageJettison: false,
      lesJettison: false,
      engineCutoff: false,
    };
  }

  private updateDerivedNavigation(): void {
    this.navAltitudeM = Math.max(0, vecNorm(this.navPosM) - EARTH_RADIUS);
    this.navSpeedMps = vecNorm(this.navVelMps);
  }

  /** Attitude (body to inertial) from the platform's gimbal angles. */
  private readAttitude([pitch, yaw, roll]: Vec3): Quat {
    const [up, right, along] = this.platform;
    const onInertial = (x: number, y: number, z: number): Vec3 =>
      vecAddScaled(vecAddScaled(vecAddScaled(ZERO_VEC3, up, x), right, y), along, z);
    const nose = onInertial(
      Math.cos(yaw) * Math.cos(pitch),
      Math.sin(yaw),
      Math.cos(yaw) * Math.sin(pitch)
    );
    const zeroRollX = onInertial(-Math.sin(pitch), 0, Math.cos(pitch));
    const zeroRollY = vecCross(nose, zeroRollX);
    const bodyX = vecAddScaled(
      vecAddScaled(ZERO_VEC3, zeroRollX, Math.cos(roll)),
      zeroRollY,
      Math.sin(roll)
    );
    return quatFromBasis(bodyX, vecCross(nose, bodyX), nose);
  }

  /** Time since navigation was last brought up to date (s). */
  private takeElapsed(nowSec: number): number {
    const elapsed = Math.max(0, nowSec - this.navTimeSec);
    this.navTimeSec = Math.max(nowSec, this.navTimeSec);
    return elapsed;
  }

  /** Velocity gained since the last reading, on inertial axes, from the accelerometer pulses. */
  private readVelocityGain(reading: St124mReading): Vec3 {
    const pulses = sanitizeVec3(reading.velocityPulses);
    const last = this.lastPulses ?? pulses;
    this.lastPulses = pulses;
    return this.platform.reduce<Vec3>(
      (sum, axis, i) => vecAddScaled(sum, axis, (pulses[i] - last[i]) * ST124M_PULSE_MPS),
      ZERO_VEC3
    );
  }

  /** Carry position and velocity forward with the sensed velocity gain and modelled gravity. */
  private navigate(dt: number, gainMps: Vec3): void {
    if (dt <= 0) return;
    const accel = vecAddScaled(ZERO_VEC3, gainMps, 1 / dt);
    const steps = Math.ceil(dt / NAV_STEP_SEC);
    const h = dt / steps;
    const at = (p: Vec3) => vecAdd(earthGravityEci(p), accel);
    for (let i = 0; i < steps; i++) {
      const [p, v] = [this.navPosM, this.navVelMps];
      const a1 = at(p);
      const v2 = vecAddScaled(v, a1, 0.5 * h);
      const a2 = at(vecAddScaled(p, v, 0.5 * h));
      const v3 = vecAddScaled(v, a2, 0.5 * h);
      const a3 = at(vecAddScaled(p, v2, 0.5 * h));
      const v4 = vecAddScaled(v, a3, h);
      const a4 = at(vecAddScaled(p, v3, h));
      const mean = (a: Vec3, b: Vec3, c: Vec3, d: Vec3): Vec3 =>
        vecAddScaled(vecAdd(a, d), vecAdd(b, c), 2);
      this.navPosM = vecAddScaled(p, mean(v, v2, v3, v4), h / 6);
      this.navVelMps = vecAddScaled(v, mean(a1, a2, a3, a4), h / 6);
    }
  }

  /** Smooth the thrust acceleration out of the coarse accelerometer pulses. */
  private filterThrust(dt: number, alongNoseMps: number): void {
    if (dt <= 0) return;
    const blend = Math.min(1, dt / ACCEL_FILTER_SEC);
    this.thrustAccelMps2 += blend * (alongNoseMps / dt - this.thrustAccelMps2);
  }

  /**
   * Advance navigation, the staging sequencer, steering and the three-axis autopilot by `dtSec`
   * during launch.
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
    const qAtt = this.readAttitude(sanitizeVec3(sensors.inertial.gimbalAnglesRad));
    const omega = sanitizeVec3(sensors.inertial.bodyRatesRadPerSec);
    const gain = this.readVelocityGain(sensors.inertial);
    const elapsed = this.takeElapsed(t);

    // Sync monotonic stage progression if vehicle already staged (e.g., under CMC_BACKUP)
    if (sensors.activeStage > this.activeStage) {
      this.activeStage = sensors.activeStage;
      this.stageStartTimeSec = t;
      this.stagingCoastRemainingSec = 0;
      this.pitchIntegralRad = 0;
      this.yawIntegralRad = 0;
      this.discreteFlags.centerEngineCutoff = false;
    }

    // 1. Navigate. Until liftoff the vehicle turns with the Earth on its pad.
    if (sensors.holdDownReleased) {
      this.navigate(elapsed, gain);
      this.filterThrust(elapsed, vecDot(gain, quatRotateVec(qAtt, [0, 0, 1])));
    } else {
      this.navPosM = vecAddScaled(this.navPosM, this.navVelMps, elapsed);
      this.navVelMps = vecCross(EARTH_SPIN, this.navPosM);
    }
    this.updateDerivedNavigation();

    const rVec = this.navPosM;
    const vVec = this.navVelMps;
    const rMag = Math.max(EARTH_RADIUS, vecNorm(rVec));
    const uR = vecNormalize(rVec, [0, 0, 1]);
    const vR = vecDot(vVec, uR);
    const vH = vecNorm(vecAddScaled(vVec, uR, -vR));

    // Horizontal axes along the flight azimuth for the S-IC, and along the target orbit after it
    const launchwise = vecNormalize(
      vecAddScaled(this.platform[2], uR, -vecDot(this.platform[2], uR)),
      this.platform[2]
    );
    const uDr =
      this.activeStage === 1
        ? launchwise
        : vecNormalize(vecCross(this.planeNormal, uR), launchwise);
    const uPort = vecCross(uR, uDr);

    // Target circular orbital speed at current spherical radius (J2-adjusted ~185 km EPO)
    const targetRadiusM = this.targets.orbitRadiusM;
    const vCircAtR = Math.sqrt(
      (EARTH_MU / rMag) * (1 + 0.5 * EARTH_J2 * (EARTH_RADIUS / rMag) ** 2)
    );
    const vCircTarget = Math.sqrt(
      (EARTH_MU / targetRadiusM) * (1 + 0.5 * EARTH_J2 * (EARTH_RADIUS / targetRadiusM) ** 2)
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
      if (!sensors.holdDownReleased) {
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

    if (this.activeStage === 1) {
      // Estimate TGO to SECO-1 (~695 s nominal)
      this.timeToCutoffSec = Math.max(0, 695 - t);

      // Roll program: T+10..20 s smooth +1.8 deg/s ramp to the flight azimuth
      if (!this.rollProgramComplete && sensors.holdDownReleased && t >= 10.0) {
        const rollRateRad = 1.8 * DEG_TO_RAD;
        this.rollAngleRad = Math.min(this.rollTargetRad, this.rollAngleRad + rollRateRad * dt);
        if (this.rollAngleRad >= this.rollTargetRad - 1e-6) {
          this.rollAngleRad = this.rollTargetRad;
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
        const vSurf = vecAddScaled(vVec, vecCross(EARTH_SPIN, rVec), -1);
        if (t >= 45.0 && t <= 120.0 && vecNorm(vSurf) > 100) {
          const vUp = vecDot(vSurf, uR);
          const vDown = vecDot(vSurf, uDr);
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

      // Apply remaining roll offset relative to the flight-azimuth frame
      const rollOffset = this.rollAngleRad - this.rollTargetRad;
      const cosR = Math.cos(rollOffset);
      const sinR = Math.sin(rollOffset);
      const xDes = vecNormalize(
        vecAddScaled(vecAddScaled(ZERO_VEC3, xNominal, cosR), yNominal, sinR),
        xNominal
      );
      const yDes = vecNormalize(vecCross(zDes, xDes), yNominal);
      qDesired = quatFromBasis(xDes, yDes, zDes);
    } else if (this.activeStage === 2 || this.activeStage === 3) {
      // Closed-Loop Vacuum Iterative Guidance Mode (IGM) into the target orbit
      this.rollAngleRad = this.rollTargetRad;
      this.rollProgramComplete = true;
      this.igmRollCmdDeg = this.rollTargetRad * RAD_TO_DEG;

      const aEst =
        this.thrustAccelMps2 >= 4.0 ? this.thrustAccelMps2 : this.activeStage === 2 ? 10.5 : 8.5;
      const tgo = clamp(this.velocityToGoMps / Math.max(aEst, 3.0), 1.0, 520.0);
      this.timeToCutoffSec = tgo;

      // Effective IGM time-to-go horizon (floor at 25 s avoids end-of-burn gain blowup)
      const tEff = clamp(tgo, 25.0, 460.0);

      // Effective radial gravity reduced by orbital centrifugal acceleration
      const gLoc = EARTH_MU / (rMag * rMag);
      const gEff = gLoc - (vH * vH) / rMag;

      // Linear-tangent / IGM terminal boundary condition: r -> r_tgt, v_r -> 0
      const dr = targetRadiusM - rMag;
      const aRadialNet = clamp((6.0 * dr) / (tEff * tEff) - (4.0 * vR) / tEff, -5.0, 5.0);
      const aRadialCmd = gEff + aRadialNet;

      const sinGamma = clamp(aRadialCmd / Math.max(aEst, 5.0), -0.65, 0.65);
      const gammaRad = Math.asin(sinGamma);
      const pitchFromVertDeg = 90.0 - gammaRad * RAD_TO_DEG;

      // The same law across the target plane: distance and speed out of it both go to zero
      const aCross = clamp(
        (-6.0 * vecDot(rVec, this.planeNormal)) / (tEff * tEff) -
          (4.0 * vecDot(vVec, this.planeNormal)) / tEff,
        -5.0,
        5.0
      );
      const yawCmdRad = clamp(-aCross / Math.max(aEst, 5.0), -MAX_PLANE_YAW_RAD, MAX_PLANE_YAW_RAD);

      this.igmPitchCmdDeg = pitchFromVertDeg;
      this.igmYawCmdDeg = yawCmdRad * RAD_TO_DEG;

      const cosG = Math.cos(gammaRad);
      const sinG = Math.sin(gammaRad);
      const zInPlane = vecAddScaled(vecAddScaled(ZERO_VEC3, uDr, cosG), uR, sinG);
      // Positive yaw is to starboard, away from the target plane's normal
      const zDes = vecNormalize(vecAddScaled(zInPlane, uPort, -Math.sin(yawCmdRad)), uDr);
      const xDes = vecNormalize(vecCross(uPort, zDes), [-uR[0], -uR[1], -uR[2]]);
      const yDes = vecNormalize(vecCross(zDes, xDes), uPort);
      qDesired = quatFromBasis(xDes, yDes, zDes);
    } else {
      // Stage 4: Local horizontal orbital hold
      this.igmPitchCmdDeg = 90.0;
      this.igmYawCmdDeg = 0;
      this.igmRollCmdDeg = this.rollTargetRad * RAD_TO_DEG;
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
   * Advance navigation, orbital attitude hold and the injection burn by `dtSec`. The LVDC goes
   * `DETACHED` for good once the spacecraft has left the S-IVB.
   */
  public stepOrbit(
    dtSec: number,
    sensors: LvdcOrbitSensors,
    authority: LvdcAuthority
  ): LvdcOrbitCommand {
    const dt = Number.isFinite(dtSec) && dtSec > 0 ? dtSec : 0;
    this.cycleCount += Math.round(dt * LVDC_CLOCK_CYCLES_PER_SEC);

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
      return this.enginesOff(ZERO_VEC3);
    }

    this.lastAuthority = authority;

    const t = finiteOrZero(sensors.missionTimeSec);
    const s4bPropKg = Math.max(0, finiteOrZero(sensors.s4bPropellantKg));
    const qAtt = this.readAttitude(sanitizeVec3(sensors.inertial.gimbalAnglesRad));
    const omega = sanitizeVec3(sensors.inertial.bodyRatesRadPerSec);
    const gain = this.readVelocityGain(sensors.inertial);
    const alongNoseMps = vecDot(gain, quatRotateVec(qAtt, [0, 0, 1]));
    const elapsed = this.takeElapsed(t);
    this.navigate(elapsed, gain);
    this.filterThrust(elapsed, alongNoseMps);
    this.updateDerivedNavigation();
    this.watchIgnition(t);

    if (sensors.engineStopDiscrete) {
      this.discreteFlags.engineCutoff = true;
      this.gimbalPitchCmdRad = 0;
      this.gimbalYawCmdRad = 0;
      this.pitchIntegralRad = 0;
      this.yawIntegralRad = 0;
      return this.enginesOff(ZERO_VEC3);
    }

    const errRaw = computeBodyAttitudeErrorRad(qAtt, this.orbitAttitudeCommand());
    const maxErrRad = 20 * DEG_TO_RAD;
    const [errX, errY, errZ] = errRaw.map((e) => clamp(e, -maxErrRad, maxErrRad));
    // Auxiliary propulsion system attitude hold, turning with the orbit
    const [turnX, turnY, turnZ] = quatRotateVec(quatConj(qAtt), this.orbitTurnRate());
    const { attitude: k, rate, limit } = APS_HOLD;
    const holdTorque: Vec3 = [
      clamp(k[0] * errX - rate[0] * (omega[0] - turnX), -limit[0], limit[0]),
      clamp(k[1] * errY - rate[1] * (omega[1] - turnY), -limit[1], limit[1]),
      clamp(k[2] * errZ - rate[2] * (omega[2] - turnZ), -limit[2], limit[2]),
    ];

    const [pitchDeg] = sensors.inertial.gimbalAnglesRad.map((a) => a * RAD_TO_DEG);
    this.igmPitchCmdDeg = finiteOrZero(pitchDeg);
    this.igmYawCmdDeg = 0;
    this.igmRollCmdDeg = 0;

    // Nothing to do but hold attitude before the uplinked ignition time, or with no uplink at all
    const target = this.injection;
    if (!target || this.seco2Complete || t < target.tIgnSec - 1e-6) {
      this.mode = "ORBIT_HOLD";
      this.gimbalPitchCmdRad = 0;
      this.gimbalYawCmdRad = 0;
      this.discreteFlags.engineCutoff = true;
      const waiting = target && !this.seco2Complete;
      this.velocityToGoMps = waiting ? target.deltaVMps : 0;
      this.timeToCutoffSec = waiting
        ? target.tIgnSec - t + this.velocityToGoMps / INJECTION_MEAN_ACCEL_MPS2
        : 0;
      return this.enginesOff(holdTorque);
    }

    // Injection burn
    this.mode = "TLI_IGM";
    this.velocityToGoMps = Math.max(0, this.velocityToGoMps - Math.max(0, alongNoseMps));

    // Cut off on the tick nearest to zero velocity to go
    const thrusting = this.thrustAccelMps2 > 0.5;
    const halfTickMps = thrusting ? 0.5 * this.thrustAccelMps2 * dt : 0;
    if (this.velocityToGoMps <= halfTickMps || s4bPropKg <= 10) {
      this.seco2Complete = true;
      this.holdAttitude = qAtt;
      this.mode = "ORBIT_HOLD";
      this.velocityToGoMps = 0;
      this.timeToCutoffSec = 0;
      this.gimbalPitchCmdRad = 0;
      this.gimbalYawCmdRad = 0;
      this.pitchIntegralRad = 0;
      this.yawIntegralRad = 0;
      this.discreteFlags.engineCutoff = true;
      return this.enginesOff(ZERO_VEC3);
    }

    this.discreteFlags.engineCutoff = false;
    this.timeToCutoffSec =
      this.velocityToGoMps /
      (this.thrustAccelMps2 > 1.0 ? this.thrustAccelMps2 : INJECTION_MEAN_ACCEL_MPS2);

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
   * The restart has one short window. An engine that has not come up by its end, or has gone out,
   * stays off: from here on the target no longer fits the orbit.
   */
  private watchIgnition(t: number): void {
    if (!this.injection || this.seco2Complete) return;
    const late = t - this.injection.tIgnSec;
    if (this.thrustAccelMps2 > 0.5 && late > 0) this.lastThrustSec = t;
    if (this.lastThrustSec === null) {
      if (late <= INJECTION_LATE_LIMIT_SEC) return;
      this.injection = null;
      this.velocityToGoMps = 0;
    } else if (t - this.lastThrustSec > ENGINE_OUT_SEC) {
      this.seco2Complete = true;
      this.velocityToGoMps = 0;
    }
  }

  private enginesOff(rcsTorqueCmdBodyNm: Vec3): LvdcOrbitCommand {
    return {
      engineId: "NONE",
      ignited: false,
      gimbalPitchRad: 0,
      gimbalYawRad: 0,
      rcsTorqueCmdBodyNm,
      seco2Complete: this.seco2Complete,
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
      targetOrbitAltKm: (this.targets.orbitRadiusM - EARTH_RADIUS) / 1_000,
      velocityToGoMps: Math.max(0, finiteOrZero(this.velocityToGoMps)),
      timeToCutoffSec: Math.max(0, finiteOrZero(this.timeToCutoffSec)),
      injectionTimeSec:
        this.injection && !this.seco2Complete && this.mode !== "DETACHED"
          ? this.injection.tIgnSec
          : null,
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
