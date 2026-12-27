/**
 * Telemetry decoded from AGC erasable memory. Read-only: nothing here feeds back into the
 * computer or the vehicle.
 */

import { AgcAddr, fromAgc15, fromAgcDP, type AgcCpu } from "../agc";
import {
  AgcChannelIds,
  MOON_RADIUS,
  RAD_TO_DEG,
  type AgcRomImage,
  type AgcWaitlistEntry,
  type DapAxisPhasePlane,
  type DapPhasePlaneState,
  type DapPhasePoint,
  type GuidancePhase,
  type KlumppState,
  type Quat,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import {
  cduWordToRad,
  DAP_LAW,
  EXEC_LIMITS,
  FSW_ERASABLE,
  FSW_SCALES,
  IDLE_LOOP_MCT,
  RADAR_CTRL_BITS,
} from "../fsw";
import {
  clamp,
  getLocalUpUnitEnu,
  getSurfaceEnuZ,
  quatFromBasisEnu,
  vecDistance,
} from "../physics";

const MAX_PHASE_TRAIL = 60;
const PREDICTED_SAMPLES = 24;

/** `DAP_LAW` converted to degrees and degrees per second. */
const RATE_LSB = FSW_SCALES.CDU_RATE_TICK_LSB_PER_DPS;
const SWITCH_LINEAR_SEC = (DAP_LAW.LINEAR * RATE_LSB) / FSW_SCALES.CDU_LSB_PER_DEG;
const SWITCH_QUAD_SEC2_PER_DEG =
  (RATE_LSB * RATE_LSB) / DAP_LAW.QUAD_DIV / FSW_SCALES.CDU_LSB_PER_DEG;

/** Map AGC `PROG_ID` integer to `GuidancePhase` enum. */
export function programToPhase(progId: number): GuidancePhase {
  switch (progId) {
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
    progId === 11 ||
    progId === 15 ||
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

/** Convert REFSMMAT CDU gimbal angles `[outerX, innerY, middleZ]` (rad) to Body->ENU quaternion. */
function cduAnglesToQuatEnu(outerX: number, innerY: number, middleZ: number): Quat {
  const sx = Math.sin(outerX);
  const cx = Math.cos(outerX);
  const sy = Math.sin(innerY);
  const cy = Math.cos(innerY);
  const sz = Math.sin(middleZ);
  const cz = Math.cos(middleZ);

  // R_body_to_enu = diag(-1, -1, +1) * R_y(innerY) * R_z(middleZ) * R_x(outerX)
  const bx: Vec3 = [-cy * cz, -sz, -sy * cz];
  const by: Vec3 = [cy * sz * cx - sy * sx, -cz * cx, sy * sz * cx + cy * sx];
  const bz: Vec3 = [-cy * sz * sx - sy * cx, cz * sx, -sy * sz * sx + cy * cx];
  return quatFromBasisEnu(bx, by, bz);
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

/** Measures CPU load from how often the idle job gets to run. */
export class ExecutiveMonitor {
  private loadPct = 0;
  private lastIdleCount = 0;
  private idlePasses = 0;
  private mcts = 0;

  public reset(cpu: AgcCpu): void {
    this.loadPct = 0;
    this.lastIdleCount = cpu.memory.erasable[FSW_ERASABLE.IDLE_CNT];
    this.idlePasses = 0;
    this.mcts = 0;
  }

  /** Account for `mcts` of machine time, stolen cycles included. Averages over 0.4 s. */
  public record(cpu: AgcCpu, mcts: number): void {
    const count = cpu.memory.erasable[FSW_ERASABLE.IDLE_CNT];
    this.idlePasses += (count - this.lastIdleCount + 16_384) % 16_384;
    this.lastIdleCount = count;
    this.mcts += mcts;
    if (this.mcts >= 34_000) {
      this.loadPct = clamp(100 * (1 - (this.idlePasses * IDLE_LOOP_MCT) / this.mcts), 0, 100);
      this.idlePasses = 0;
      this.mcts = 0;
    }
  }

  public read(cpu: AgcCpu) {
    const e = cpu.memory.erasable;
    return {
      execLoadPct: this.loadPct,
      coreSetsUsed: clamp(fromAgc15(e[FSW_ERASABLE.CORE_SETS]), 0, EXEC_LIMITS.CORE_SETS),
      coreSetsMax: EXEC_LIMITS.CORE_SETS,
      vacUsed: clamp(fromAgc15(e[FSW_ERASABLE.VAC_USED]), 0, EXEC_LIMITS.VAC_AREAS),
      vacMax: EXEC_LIMITS.VAC_AREAS,
    };
  }
}

/** Autopilot phase-plane state with its recent trail. */
export class DapRecorder {
  private pitchTrail: DapPhasePoint[] = [];
  private rollTrail: DapPhasePoint[] = [];
  private yawTrail: DapPhasePoint[] = [];

  public reset(): void {
    this.pitchTrail = [];
    this.rollTrail = [];
    this.yawTrail = [];
  }

  public record(cpu: AgcCpu): void {
    const e = cpu.memory.erasable;
    const pushPoint = (
      trail: DapPhasePoint[],
      errAddr: number,
      rateAddr: number,
      fireAddr: number
    ): void => {
      const errDeg = fromAgc15(e[errAddr]) / FSW_SCALES.CDU_LSB_PER_DEG;
      const rateDps = fromAgc15(e[rateAddr]) / FSW_SCALES.CDU_RATE_TICK_LSB_PER_DPS;
      const fireRaw = fromAgc15(e[fireAddr]);
      const firing: -1 | 0 | 1 = fireRaw > 0 ? 1 : fireRaw < 0 ? -1 : 0;
      trail.push({ angleErrorDeg: errDeg, rateErrorDegPerSec: rateDps, firing });
      if (trail.length > MAX_PHASE_TRAIL) {
        trail.shift();
      }
    };

    pushPoint(
      this.rollTrail,
      FSW_ERASABLE.DAP_ERR_X,
      FSW_ERASABLE.DAP_RATE_X,
      FSW_ERASABLE.DAP_FIRE_X
    );
    pushPoint(
      this.pitchTrail,
      FSW_ERASABLE.DAP_ERR_Y,
      FSW_ERASABLE.DAP_RATE_Y,
      FSW_ERASABLE.DAP_FIRE_Y
    );
    pushPoint(
      this.yawTrail,
      FSW_ERASABLE.DAP_ERR_Z,
      FSW_ERASABLE.DAP_RATE_Z,
      FSW_ERASABLE.DAP_FIRE_Z
    );
  }

  public read(cpu: AgcCpu): DapPhasePlaneState {
    const e = cpu.memory.erasable;
    const wideDeadband = fromAgc15(e[FSW_ERASABLE.DAP_DB_WIDE]) !== 0;
    const minImpulseMode = fromAgc15(e[FSW_ERASABLE.DAP_MIN_IMP]) !== 0;
    const deadbandDeg = fromAgc15(e[FSW_ERASABLE.DAP_DB]) / FSW_SCALES.CDU_LSB_PER_DEG;
    const rateLimitDegPerSec =
      fromAgc15(e[FSW_ERASABLE.DAP_WMAX]) / FSW_SCALES.CDU_RATE_TICK_LSB_PER_DPS;

    const buildAxis = (
      axis: "PITCH" | "ROLL" | "YAW",
      trail: readonly DapPhasePoint[]
    ): DapAxisPhasePlane => {
      const current = trail[trail.length - 1] ?? {
        angleErrorDeg: 0,
        rateErrorDegPerSec: 0,
        firing: 0 as const,
      };
      return {
        axis,
        current,
        trail: [...trail],
        deadbandDeg,
        rateLimitDegPerSec,
        switchLinearSec: SWITCH_LINEAR_SEC,
        switchQuadSec2PerDeg: SWITCH_QUAD_SEC2_PER_DEG,
      };
    };

    return {
      pitch: buildAxis("PITCH", this.pitchTrail),
      roll: buildAxis("ROLL", this.rollTrail),
      yaw: buildAxis("YAW", this.yawTrail),
      wideDeadband,
      minImpulseMode,
    };
  }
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
  const commandedAttitude = cduAnglesToQuatEnu(cmdOx, cmdIy, cmdMz);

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

export function readWaitlist(cpu: AgcCpu, rom: AgcRomImage): AgcWaitlistEntry[] {
  const counters = cpu.memory.getHardwareCounters();
  const t3Rem = Math.max(0, 0o37777 - (counters.time3 & 0o37777));
  const t4Rem = Math.max(0, 0o37777 - (counters.time4 & 0o37777));
  const t5Rem = Math.max(0, 0o37777 - (counters.time5 & 0o37777));
  const t6Armed = (cpu.getChannel(AgcChannelIds.CHAN_RADAR_CTRL) & RADAR_CTRL_BITS.TIME6_EN) !== 0;
  const byLabel = rom.sourceMap.byLabel;

  const entries: AgcWaitlistEntry[] = [
    {
      id: "dap-t5",
      routine: "DAPEXEC",
      address: byLabel["DAPEXEC_ENTRY"] ?? 0o4010,
      ticksRemaining: t5Rem,
      priority: 30,
      active: true,
    },
    {
      id: "servicer-t3",
      routine: "SERVICER",
      address: byLabel["NAVINT_ENTRY"] ?? 0o4014,
      ticksRemaining: t3Rem,
      priority: 20,
      active: true,
    },
    {
      id: "dsky-t4",
      routine: "DSKYMON",
      address: byLabel["DSKYMON_ENTRY"] ?? 0o4020,
      ticksRemaining: t4Rem,
      priority: 10,
      active: true,
    },
  ];

  if (t6Armed) {
    entries.unshift({
      id: "rcs-t6",
      routine: "T6RUPT",
      address: byLabel["ISR_T6"] ?? 0o4004,
      ticksRemaining: Math.max(1, Math.round((counters.time6 & 0o37777) / 16)),
      priority: 40,
      active: true,
    });
  }
  return entries;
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
