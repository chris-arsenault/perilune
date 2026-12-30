/**
 * Telemetry decoded from Luminary 099 AGC erasable memory. Read-only: nothing here
 * feeds back into the computer or the vehicle.
 */

import { AgcAddr, fromAgc15, fromAgcDP, type AgcCpu } from "../agc";
import {
  AGC_PIPA_PULSE_MPS,
  AgcChannelIds,
  MOON_RADIUS,
  RAD_TO_DEG,
  type AgcRomImage,
  type AgcWaitlistEntry,
  type GuidancePhase,
  type KlumppState,
  type Mat3,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import {
  ASCENT_ERASABLE,
  cduWordToRad,
  decodeFloat,
  DAP_LAW,
  EXEC_LIMITS,
  FSW_ERASABLE,
  FSW_SCALES,
  IDLE_LOOP_MCT,
  ORBIT_NAV_ERASABLE,
  P63_STAGE,
  RADAR_CTRL_BITS,
  RENDEZVOUS_ERASABLE,
} from "../fsw";
import {
  cduAnglesToQuat,
  clamp,
  getLocalUpUnitEnu,
  getSurfaceEnuZ,
  mat3Transpose,
  quatConj,
  quatMul,
  quatRotateVec,
  vecDistance,
  vecScale,
} from "../physics";
import {
  AgcDapRecorder,
  AgcExecutiveMonitor,
  readAgcWaitlist,
  type AgcWaitlistTimerSpec,
} from "./agcDownlinkBase";

const PREDICTED_SAMPLES = 24;

/** `DAP_LAW` converted to degrees and degrees per second. */
const RATE_LSB = FSW_SCALES.CDU_RATE_TICK_LSB_PER_DPS;
const SWITCH_LINEAR_SEC = (DAP_LAW.LINEAR * RATE_LSB) / FSW_SCALES.CDU_LSB_PER_DEG;
const SWITCH_QUAD_SEC2_PER_DEG =
  (RATE_LSB * RATE_LSB) / DAP_LAW.QUAD_DIV / FSW_SCALES.CDU_LSB_PER_DEG;

const LUMINARY_WAITLIST_TIMERS: readonly AgcWaitlistTimerSpec[] = [
  {
    counter: "time6",
    id: "rcs-t6",
    routine: "T6RUPT",
    label: "ISR_T6",
    fallbackAddress: 0o4004,
    priority: 40,
    armedCheck: { channel: AgcChannelIds.CHAN_RADAR_CTRL, mask: RADAR_CTRL_BITS.TIME6_EN },
  },
  {
    counter: "time5",
    id: "dap-t5",
    routine: "DAPEXEC",
    label: "DAPEXEC_ENTRY",
    fallbackAddress: 0o4010,
    priority: 30,
  },
  {
    counter: "time3",
    id: "servicer-t3",
    routine: "SERVICER",
    label: "NAVINT_ENTRY",
    fallbackAddress: 0o4014,
    priority: 20,
  },
  {
    counter: "time4",
    id: "dsky-t4",
    routine: "DSKYMON",
    label: "DSKYMON_ENTRY",
    fallbackAddress: 0o4020,
    priority: 10,
  },
];

/** Map AGC `PROG_ID` integer to `GuidancePhase` enum. */
export function programToPhase(progId: number): GuidancePhase {
  switch (progId) {
    case 0:
    case 30:
      return "LUNAR_ORBIT";
    case 40:
      return "DOI_BURN";
    case 12:
      return "ASCENT_BURN";
    case 20:
    case 41:
      return "ASCENT_ORBIT";
    case 32:
      return "CSI_BURN";
    case 33:
      return "CDH_BURN";
    case 34:
      return "TPI_BURN";
    case 35:
      return "TPF_BRAKING";
    case 63:
      return "P63_BRAKING";
    case 64:
      return "P64_APPROACH";
    case 65:
      return "P65_AUTO_LAND";
    case 66:
      return "P66_TERMINAL";
    case 68:
      return "P68_LANDED";
    case 70:
    case 71:
      return "ABORT";
    default:
      return "P63_BRAKING";
  }
}

/** Map AGC `PROG_ID` integer to valid `KlumppState["program"]` union. */
function clampProgramId(progId: number): KlumppState["program"] {
  if (
    progId === 0 ||
    progId === 30 ||
    progId === 40 ||
    progId === 11 ||
    progId === 12 ||
    progId === 15 ||
    progId === 20 ||
    progId === 41 ||
    progId === 32 ||
    progId === 33 ||
    progId === 34 ||
    progId === 35 ||
    progId === 63 ||
    progId === 64 ||
    progId === 65 ||
    progId === 66 ||
    progId === 68 ||
    progId === 70 ||
    progId === 71
  ) {
    return progId;
  }
  return 63;
}

/** Program, alarm and restart state. */
export function readProgramState(cpu: AgcCpu): {
  progId: number;
  phase: GuidancePhase;
  alarmCode: number | null;
  restartCount: number;
} {
  const e = cpu.memory.erasable;
  const progId = fromAgc15(e[FSW_ERASABLE.PROG_ID]);
  const alarm = e[FSW_ERASABLE.LAST_ALARM] & 0o77777;
  return {
    progId,
    phase: programToPhase(progId),
    alarmCode: alarm !== 0 ? alarm : null,
    restartCount: Math.max(0, fromAgc15(e[FSW_ERASABLE.RESTART_CNT])),
  };
}

/** Luminary 099 executive load & core-set/VAC monitor. */
export class ExecutiveMonitor extends AgcExecutiveMonitor {
  constructor() {
    super({
      idleCntAddr: FSW_ERASABLE.IDLE_CNT,
      coreSetsAddr: FSW_ERASABLE.CORE_SETS,
      vacUsedAddr: FSW_ERASABLE.VAC_USED,
      idleLoopMct: IDLE_LOOP_MCT,
      limits: EXEC_LIMITS,
    });
  }
}

/** Luminary 099 3-axis RCS DAP phase-plane recorder. */
export class DapRecorder extends AgcDapRecorder {
  constructor() {
    super({
      axes: {
        roll: {
          errAddr: FSW_ERASABLE.DAP_ERR_X,
          rateAddr: FSW_ERASABLE.DAP_RATE_X,
          fireAddr: FSW_ERASABLE.DAP_FIRE_X,
        },
        pitch: {
          errAddr: FSW_ERASABLE.DAP_ERR_Y,
          rateAddr: FSW_ERASABLE.DAP_RATE_Y,
          fireAddr: FSW_ERASABLE.DAP_FIRE_Y,
        },
        yaw: {
          errAddr: FSW_ERASABLE.DAP_ERR_Z,
          rateAddr: FSW_ERASABLE.DAP_RATE_Z,
          fireAddr: FSW_ERASABLE.DAP_FIRE_Z,
        },
      },
      cduLsbPerDeg: FSW_SCALES.CDU_LSB_PER_DEG,
      rateLsbPerDps: FSW_SCALES.CDU_RATE_TICK_LSB_PER_DPS,
      firingThreshold: 0,
      switchLinearSec: SWITCH_LINEAR_SEC,
      switchQuadSec2PerDeg: SWITCH_QUAD_SEC2_PER_DEG,
      limits: {
        kind: "dynamic",
        deadbandAddr: FSW_ERASABLE.DAP_DB,
        rateLimitAddr: FSW_ERASABLE.DAP_WMAX,
        wideDeadbandAddr: FSW_ERASABLE.DAP_DB_WIDE,
        minImpulseAddr: FSW_ERASABLE.DAP_MIN_IMP,
      },
    });
  }
}

/** Attitude error on a gimbal axis, wrapped to half a turn (CDU units). */
const gimbalError =
  (command: number, axis: number) =>
  (e: AgcCpu["memory"]["erasable"]): number => {
    const error = (e[command] - e[AgcAddr.CDUX + axis]) & 0o77777;
    return error > 0o37777 ? error - 0o100000 : error;
  };

/** The autopilot of the ascent stage, which works to its own timing and scales. */
export class AscentDapRecorder extends AgcDapRecorder {
  constructor() {
    const axis = (command: number, i: number) => ({
      errAddr: gimbalError(command, i),
      rateAddr: ASCENT_ERASABLE.WHX + i,
      fireAddr: ASCENT_ERASABLE.ONX + i,
    });
    super({
      axes: {
        roll: axis(FSW_ERASABLE.CDUX_CMD, 0),
        pitch: axis(FSW_ERASABLE.CDUY_CMD, 1),
        yaw: axis(FSW_ERASABLE.CDUZ_CMD, 2),
      },
      cduLsbPerDeg: FSW_SCALES.CDU_LSB_PER_DEG,
      // Sixteenths of a CDU unit per 100 ms
      rateLsbPerDps: 1.6 * FSW_SCALES.CDU_LSB_PER_DEG,
      firingThreshold: 0,
      switchLinearSec: SWITCH_LINEAR_SEC,
      switchQuadSec2PerDeg: SWITCH_QUAD_SEC2_PER_DEG,
      limits: {
        kind: "static",
        deadbandDeg: { addr: ASCENT_ERASABLE.DBAND },
        rateLimitDegPerSec: 4,
      },
    });
  }
}

/** Burn data and state vector of the ascent and rendezvous programs. */
export function readRendezvous(cpu: AgcCpu): {
  readonly progId: number;
  readonly ignitionSec: number;
  readonly toGoSec: number;
  readonly toGainMps: number;
  readonly posM: Vec3;
  readonly velMps: Vec3;
} {
  const e = cpu.memory.erasable;
  const float = (addr: number): number => decodeFloat([e[addr], e[addr + 1], e[addr + 2]]);
  const vector = (addr: number): Vec3 => [float(addr), float(addr + 3), float(addr + 6)];
  const { TIG, TGO, VG, DVM, LR, LV } = RENDEZVOUS_ERASABLE;
  const progId = fromAgc15(e[FSW_ERASABLE.PROG_ID]);
  return {
    progId,
    ignitionSec: float(TIG.addr),
    toGoSec: float(TGO.addr),
    toGainMps: progId === 12 ? float(DVM.addr) : Math.hypot(...vector(VG.addr)),
    posM: vector(LR.addr),
    velMps: vector(LV.addr),
  };
}

export function readGuidance(
  cpu: AgcCpu,
  vehicle: VehicleState6Dof,
  boulderField: boolean
): KlumppState {
  const e = cpu.memory.erasable;
  const progId = clampProgramId(fromAgc15(e[FSW_ERASABLE.PROG_ID]));
  const tgoSec = Math.max(0, fromAgc15(e[FSW_ERASABLE.TGO_WORD]) / FSW_SCALES.TGO_LSB_PER_SEC);

  const tgtS = fromAgc15(e[FSW_ERASABLE.TGT_S]);
  const tgtY = fromAgc15(e[FSW_ERASABLE.TGT_Y]);
  const tgtH = fromAgc15(e[FSW_ERASABLE.TGT_H]);
  const tgtZEnu = getSurfaceEnuZ(tgtS, tgtY, false) + tgtH;
  const targetPosEnuM: Vec3 = [tgtS, tgtY, tgtZEnu];

  const tgtVs = fromAgc15(e[FSW_ERASABLE.TGT_VS]) / FSW_SCALES.VEL_COARSE_LSB_PER_MPS;
  const tgtVr = fromAgc15(e[FSW_ERASABLE.TGT_VR]) / FSW_SCALES.VEL_FINE_LSB_PER_MPS;
  const targetVelEnuMps: Vec3 = [tgtVs, 0, tgtVr];

  const aS = fromAgc15(e[FSW_ERASABLE.ACMD_S]) / FSW_SCALES.ACCEL_LSB_PER_MPS2;
  const aY = fromAgc15(e[FSW_ERASABLE.ACMD_Y]) / FSW_SCALES.ACCEL_LSB_PER_MPS2;
  const aR = fromAgc15(e[FSW_ERASABLE.ACMD_R]) / FSW_SCALES.ACCEL_LSB_PER_MPS2;

  const localUp = getLocalUpUnitEnu(vehicle.positionEnuM);
  const localEast: Vec3 = [localUp[2], 0, -localUp[0]];
  const commandedAccelEnuMps2: Vec3 = [
    aS * localEast[0] + aR * localUp[0],
    aY,
    aS * localEast[2] + aR * localUp[2],
  ];
  const m = vehicle.mass.totalMassKg;
  const commandedThrustEnuN: Vec3 = [
    commandedAccelEnuMps2[0] * m,
    commandedAccelEnuMps2[1] * m,
    commandedAccelEnuMps2[2] * m,
  ];

  const cmdOx = cduWordToRad(e[FSW_ERASABLE.CDUX_CMD]);
  const cmdIy = cduWordToRad(e[FSW_ERASABLE.CDUY_CMD]);
  const cmdMz = cduWordToRad(e[FSW_ERASABLE.CDUZ_CMD]);
  const commandedAttitude = cduAnglesToQuat([cmdOx, cmdIy, cmdMz]);

  const commandedThrottle = clamp(
    fromAgc15(e[FSW_ERASABLE.THROT_CMD]) / FSW_SCALES.THROT_MAX_WORD,
    0,
    1
  );

  const lpdEast = fromAgc15(e[FSW_ERASABLE.LPD_EAST]);
  const lpdNorth = fromAgc15(e[FSW_ERASABLE.LPD_NORTH]);
  const lpdTargetEnuM: Vec3 = [lpdEast, lpdNorth, getSurfaceEnuZ(lpdEast, lpdNorth, boulderField)];
  const lpdAngleDeg = clamp(fromAgc15(e[FSW_ERASABLE.LPD_ANG]) / 16, 0, 90);

  const rollErrDeg = fromAgc15(e[FSW_ERASABLE.DAP_ERR_X]) / FSW_SCALES.CDU_LSB_PER_DEG;
  const pitchErrDeg = fromAgc15(e[FSW_ERASABLE.DAP_ERR_Y]) / FSW_SCALES.CDU_LSB_PER_DEG;
  const yawErrDeg = fromAgc15(e[FSW_ERASABLE.DAP_ERR_Z]) / FSW_SCALES.CDU_LSB_PER_DEG;

  return {
    program: progId,
    tgoSec,
    targetPosEnuM,
    targetVelEnuMps,
    commandedAccelEnuMps2,
    commandedThrustEnuN,
    commandedAttitude,
    commandedThrottle,
    lpdAngleDeg,
    lpdTargetEnuM,
    redesignationOffsetEnuM: [lpdEast, lpdNorth],
    attitudeErrorDeg: [rollErrDeg, pitchErrDeg, yawErrDeg],
  };
}

/** Velocity still to be gained and gained so far in the P40 burn, as the LGC counts it (m/s). */
export function readOrbitBurn(cpu: AgcCpu): { vgoMps: number; gainedMps: number } {
  const e = cpu.memory.erasable;
  const vgo = fromAgcDP(e[FSW_ERASABLE.VG_HI], e[FSW_ERASABLE.VG_LO]);
  return {
    vgoMps: Math.max(0, vgo * AGC_PIPA_PULSE_MPS),
    gainedMps: fromAgc15(e[FSW_ERASABLE.BURN_DV]) * AGC_PIPA_PULSE_MPS,
  };
}

/** A burn somebody is working on, as a computer's downlink shows it. */
export interface PendingBurn {
  /** Ignition time, once the computer has the whole PAD (s). */
  readonly tIgnSec: number | null;
  /** P40 has the burn, and leaves by itself if it cannot light it. P30 stays open until closed. */
  readonly armed: boolean;
}

/** The burn in Eagle's P30 or P40, or `null`. */
export function readPendingBurn(cpu: AgcCpu): PendingBurn | null {
  const e = cpu.memory.erasable;
  const progId = fromAgc15(e[FSW_ERASABLE.PROG_ID]);
  if (progId !== 30 && progId !== 40) return null;
  const { HAVE_TIG, HAVE_ATT, HAVE_VG, EXT_TIG_HI, EXT_TIG_LO } = FSW_ERASABLE;
  const complete = e[HAVE_TIG] !== 0 && e[HAVE_ATT] !== 0 && e[HAVE_VG] !== 0;
  return {
    tIgnSec: complete ? fromAgcDP(e[EXT_TIG_HI], e[EXT_TIG_LO]) / 100 : null,
    armed: progId === 40,
  };
}

/** How far the LGC has got towards powered descent. */
export function readDescentPreparation(cpu: AgcCpu): {
  readonly hasStateVector: boolean;
  readonly hasLandingSite: boolean;
  /** P63 is selected and has not lit the engine yet. */
  readonly inP63: boolean;
  /** An ignition time is loaded. The LGC drops it when it gives up P63 itself. */
  readonly hasIgnitionTime: boolean;
  /** Keyed ignition time (s). */
  readonly tIgnSec: number;
  /** Average-G navigation is running and P63 is counting down to ignition. */
  readonly averageG: boolean;
  /** Columbia's state vector has come up. */
  readonly hasColumbiaState: boolean;
  /** In P00 with the keyboard free: otherwise the LGC refuses an uplink. */
  readonly canTakeUplink: boolean;
} {
  const e = cpu.memory.erasable;
  return {
    hasStateVector: e[ORBIT_NAV_ERASABLE.HAVE_SV] !== 0,
    hasLandingSite: e[ORBIT_NAV_ERASABLE.HAVE_LS] !== 0,
    inP63: e[ORBIT_NAV_ERASABLE.P63_PH] !== 0,
    hasIgnitionTime: e[FSW_ERASABLE.HAVE_TIG] !== 0,
    tIgnSec: fromAgcDP(e[FSW_ERASABLE.EXT_TIG_HI], e[FSW_ERASABLE.EXT_TIG_LO]) / 100,
    averageG: e[ORBIT_NAV_ERASABLE.P63_PH] === P63_STAGE.AVERAGE_G,
    // Her position stays in the receiving buffer when the rendezvous programs have copied it
    hasColumbiaState: e.slice(ASCENT_ERASABLE.CM_BUF + 2, ASCENT_ERASABLE.CM_BUF + 8).some(Boolean),
    canTakeUplink: e[FSW_ERASABLE.PROG_ID] === 0 && e[FSW_ERASABLE.KEY_MODE] === 0,
  };
}

/** P00, P30 and P40 in lunar orbit, on inertial axes. `platform` turns those into platform axes. */
export function readOrbitGuidance(
  cpu: AgcCpu,
  vehicle: VehicleState6Dof,
  moonPositionEciM: Vec3,
  moonVelocityEciMps: Vec3,
  platform: Mat3
): KlumppState {
  const e = cpu.memory.erasable;
  const commandedAttitude = cduAnglesToQuat(
    [
      cduWordToRad(e[FSW_ERASABLE.CDUX_CMD]),
      cduWordToRad(e[FSW_ERASABLE.CDUY_CMD]),
      cduWordToRad(e[FSW_ERASABLE.CDUZ_CMD]),
    ],
    mat3Transpose(platform)
  );
  const commandedThrustEnuN = vecScale(
    quatRotateVec(commandedAttitude, [0, 0, 1]),
    vehicle.dps.thrustN
  );
  // The whole turn still to make. The autopilot's own error cells are cut short during a turn.
  const [w, x, y, z] = quatMul(quatConj(vehicle.attitude), commandedAttitude);
  const sine = Math.hypot(x, y, z);
  const degPerSine =
    sine < 1e-9 ? 0 : ((2 * Math.atan2(sine, Math.abs(w)) * Math.sign(w || 1)) / sine) * RAD_TO_DEG;
  return {
    program: clampProgramId(fromAgc15(e[FSW_ERASABLE.PROG_ID])),
    tgoSec: Math.max(0, fromAgc15(e[FSW_ERASABLE.TGO_SEC])),
    targetPosEnuM: moonPositionEciM,
    targetVelEnuMps: moonVelocityEciMps,
    commandedAccelEnuMps2: vecScale(commandedThrustEnuN, 1 / vehicle.mass.totalMassKg),
    commandedThrustEnuN,
    commandedAttitude,
    commandedThrottle: fromAgc15(e[FSW_ERASABLE.THROT_CMD]) / FSW_SCALES.THROT_MAX_WORD,
    lpdAngleDeg: 0,
    lpdTargetEnuM: moonPositionEciM,
    redesignationOffsetEnuM: [0, 0],
    attitudeErrorDeg: [x * degPerSine, y * degPerSine, z * degPerSine],
  };
}

export function readWaitlist(cpu: AgcCpu, rom: AgcRomImage): AgcWaitlistEntry[] {
  return readAgcWaitlist(cpu, rom, LUMINARY_WAITLIST_TIMERS);
}

/** Project forward cubic Klumpp trajectory curve from current vehicle state to active target. */
export function predictTrajectory(vehicle: VehicleState6Dof, klumpp: KlumppState): Vec3[] {
  if (klumpp.program === 68 || klumpp.tgoSec <= 0.5) {
    return [vehicle.positionEnuM];
  }

  const T = Math.max(2, klumpp.tgoSec);
  const p0 = vehicle.positionEnuM;
  const v0 = vehicle.velocityEnuMps;
  const pT = klumpp.targetPosEnuM;
  const vT = klumpp.targetVelEnuMps;

  // Enforce Fritsch-Carlson monotonicity bound on downrange tangent scaling during
  // P63/P64 approach so the predicted Klumpp curve always flows smoothly forward.
  let tx = T;
  const dx = p0[0] - pT[0];
  if ((klumpp.program === 63 || klumpp.program === 64) && dx > 1 && v0[0] < -0.5) {
    const maxTx0 = (2.8 * dx) / Math.max(0.5, -v0[0]);
    const maxTxT = vT[0] < -0.5 ? (2.8 * dx) / Math.max(0.5, -vT[0]) : T;
    tx = Math.max(2, Math.min(T, maxTx0, maxTxT));
  }

  const points: Vec3[] = new Array<Vec3>(PREDICTED_SAMPLES + 1);
  for (let i = 0; i <= PREDICTED_SAMPLES; i++) {
    const s = i / PREDICTED_SAMPLES;
    const s2 = s * s;
    const s3 = s2 * s;
    // Exact cubic Hermite interpolation matching (p0, v0) at s=0 and (pT, vT) at s=1
    const h00 = 2 * s3 - 3 * s2 + 1;
    const h10 = (s3 - 2 * s2 + s) * T;
    const h10x = (s3 - 2 * s2 + s) * tx;
    const h01 = -2 * s3 + 3 * s2;
    const h11 = (s3 - s2) * T;
    const h11x = (s3 - s2) * tx;

    const x = h00 * p0[0] + h10x * v0[0] + h01 * pT[0] + h11x * vT[0];
    const y = h00 * p0[1] + h10 * v0[1] + h01 * pT[1] + h11 * vT[1];
    let z = h00 * p0[2] + h10 * v0[2] + h01 * pT[2] + h11 * vT[2];

    // Keep curved-Moon altitude smoothly above spherical lunar surface
    const surfZ = Math.sqrt(Math.max(1, MOON_RADIUS * MOON_RADIUS - x * x - y * y)) - MOON_RADIUS;
    if (z < surfZ) {
      z = surfZ;
    }
    points[i] = [x, y, z];
  }
  return points;
}

/** Re-base the vehicle's range readouts on the landing point the AGC is steering to. */
export function withTargetRanges(vehicle: VehicleState6Dof, targetEnuM: Vec3): VehicleState6Dof {
  return {
    ...vehicle,
    slantRangeToTargetM: vecDistance(vehicle.positionEnuM, targetEnuM),
    downrangeToTargetM: vehicle.positionEnuM[0] - targetEnuM[0],
    crossrangeToTargetM: vehicle.positionEnuM[1] - targetEnuM[1],
  };
}

/** The AGC's own estimate of where it is, for comparison with physics truth. */
export function readNavigation(cpu: AgcCpu): {
  posEnuM: Vec3;
  velEnuMps: Vec3;
  altitudeM: number;
  program: number;
  tgoSec: number;
  restartCount: number;
  pitchDeg: number;
  pitchCmdDeg: number;
  rodCmdMps: number;
} {
  const e = cpu.memory.erasable;
  const rx =
    fromAgcDP(e[FSW_ERASABLE.NAV_RX], e[FSW_ERASABLE.NAV_RX + 1]) / FSW_SCALES.POS_LO_PER_M;
  const ry =
    fromAgcDP(e[FSW_ERASABLE.NAV_RY], e[FSW_ERASABLE.NAV_RY + 1]) / FSW_SCALES.POS_LO_PER_M;
  const rz =
    fromAgcDP(e[FSW_ERASABLE.NAV_RZ], e[FSW_ERASABLE.NAV_RZ + 1]) / FSW_SCALES.POS_LO_PER_M;
  const vx =
    fromAgcDP(e[FSW_ERASABLE.NAV_VX], e[FSW_ERASABLE.NAV_VX + 1]) / FSW_SCALES.VEL_LO_PER_MPS;
  const vy =
    fromAgcDP(e[FSW_ERASABLE.NAV_VY], e[FSW_ERASABLE.NAV_VY + 1]) / FSW_SCALES.VEL_LO_PER_MPS;
  const vz =
    fromAgcDP(e[FSW_ERASABLE.NAV_VZ], e[FSW_ERASABLE.NAV_VZ + 1]) / FSW_SCALES.VEL_LO_PER_MPS;
  return {
    posEnuM: [rx, ry, rz],
    velEnuMps: [vx, vy, vz],
    altitudeM: fromAgc15(e[FSW_ERASABLE.NAV_ALT]),
    program: fromAgc15(e[FSW_ERASABLE.PROG_ID]),
    tgoSec: fromAgc15(e[FSW_ERASABLE.TGO_WORD]) / FSW_SCALES.TGO_LSB_PER_SEC,
    restartCount: fromAgc15(e[FSW_ERASABLE.RESTART_CNT]),
    pitchDeg: cduWordToRad(e[AgcAddr.CDUY]) * RAD_TO_DEG,
    pitchCmdDeg: cduWordToRad(e[FSW_ERASABLE.CDUY_CMD]) * RAD_TO_DEG,
    rodCmdMps: fromAgc15(e[FSW_ERASABLE.ROD_VR_CMD]) / FSW_SCALES.VEL_FINE_LSB_PER_MPS,
  };
}
