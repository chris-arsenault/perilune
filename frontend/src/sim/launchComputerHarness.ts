/**
 * Block II Apollo Guidance Computer harness for the Apollo 11 Saturn V Launch stage
 * (`COLOSSUS-249-PERILUNE` Program `P11` Earth Orbit Insertion + IGM + TVC DAP).
 *
 * Implements `FlightComputerHarness<VehicleState6Dof, SaturnVActuatorCommand, KlumppState>`.
 * Strictly obeys the hardware boundary:
 * - Pre-flight ground uplink writes initial erasable state ONCE at preset load.
 * - Mid-flight, ZERO writes to AGC erasable memory ever occur.
 * - All downlink readers are strictly read-only telemetry decoders.
 */

import { AgcAddr, AgcCpu, fromAgc15, fromAgcDP, toAgc15 } from "../agc";
import {
  AgcChannelIds,
  APOLLO11_LAUNCH_AZIMUTH_DEG,
  APOLLO11_PARKING_ORBIT_ALT_M,
  DEG_TO_RAD,
  EARTH_KSC_FRAME_DESCRIPTOR,
  EARTH_MU,
  EARTH_RADIUS,
  localEnuToBodyInertial,
  RAD_TO_DEG,
  type AgcRomImage,
  type AgcSnapshot,
  type AgcWaitlistEntry,
  type DapAxisPhasePlane,
  type DapPhasePlaneState,
  type DapPhasePoint,
  type DskyKey,
  type FlightComputerId,
  type GuidancePhase,
  type KlumppState,
  type LaunchVehicleTelemetry,
  type Quat,
  type SaturnVStageIndex,
  type SimScenarioPreset,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import {
  buildColossusLaunchRom,
  cduWordToRad,
  LAUNCH_DAP_LAW,
  LAUNCH_ENGINE_BITS,
  LAUNCH_ERASABLE,
  LAUNCH_EXEC_LIMITS,
  LAUNCH_IDLE_LOOP_MCT,
  LAUNCH_SCALES,
  launchMetersToAgcPosDP,
  launchMpsToAgcVelDP,
  radToCduWord,
} from "../fsw";
import {
  clamp,
  getEarthLocalUpUnitEnu,
  quatFromBasisEnu,
  vecDot,
  vecNorm,
  type SaturnVActuatorCommand,
} from "../physics";
import { NEUTRAL_INPUT, type CockpitSwitches } from "./agcInterface";
import type { ComputerProgramState, FlightComputerHarness } from "./computerHarness";
import { LaunchVehicleInterface } from "./launchInterface";

const MAX_PHASE_TRAIL = 60;

const LAUNCH_AZ_RAD = APOLLO11_LAUNCH_AZIMUTH_DEG * DEG_TO_RAD;
const LAUNCH_X_REF_ENU: Vec3 = [Math.sin(LAUNCH_AZ_RAD), Math.cos(LAUNCH_AZ_RAD), 0];
const LAUNCH_Y_REF_ENU: Vec3 = [-Math.cos(LAUNCH_AZ_RAD), Math.sin(LAUNCH_AZ_RAD), 0];

/** Rotate a vector from `EARTH_KSC_ENU` into the 72 deg Launch REFSMMAT frame. */
function enuToLaunchRef(v: Vec3): Vec3 {
  return [vecDot(v, LAUNCH_X_REF_ENU), vecDot(v, LAUNCH_Y_REF_ENU), v[2]];
}

/** Rotate a vector from the 72 deg Launch REFSMMAT frame back into `EARTH_KSC_ENU`. */
function launchRefToEnu(v: Vec3): Vec3 {
  return [
    v[0] * LAUNCH_X_REF_ENU[0] + v[1] * LAUNCH_Y_REF_ENU[0],
    v[0] * LAUNCH_X_REF_ENU[1] + v[1] * LAUNCH_Y_REF_ENU[1],
    v[2],
  ];
}

/** Convert 72 deg Launch REFSMMAT CDU angles `[outerX, innerY, middleZ]` (rad) to Body->ENU quaternion. */
function launchCduToQuatEnu(outerX: number, innerY: number, middleZ: number): Quat {
  const sx = Math.sin(outerX);
  const cx = Math.cos(outerX);
  const sy = Math.sin(innerY);
  const cy = Math.cos(innerY);
  const sz = Math.sin(middleZ);
  const cz = Math.cos(middleZ);

  const bxRef: Vec3 = [cy * cz, sz, -sy * cz];
  const byRef: Vec3 = [-cy * sz * cx + sy * sx, cz * cx, sy * sz * cx + cy * sx];
  const bzRef: Vec3 = [cy * sz * sx + sy * cx, -cz * sx, -sy * sz * sx + cy * cx];

  return quatFromBasisEnu(launchRefToEnu(bxRef), launchRefToEnu(byRef), launchRefToEnu(bzRef));
}

/** Map active Saturn V stage integer (`1..4`) to `GuidancePhase`. */
export function launchStageToPhase(activeStage: number): GuidancePhase {
  switch (activeStage) {
    case 1:
      return "S1C_BOOST";
    case 2:
      return "S2_BOOST";
    case 3:
      return "S4B_BOOST";
    case 4:
      return "EARTH_ORBIT";
    default:
      return "S1C_BOOST";
  }
}

/**
 * Initialize `COLOSSUS-249-PERILUNE` erasable state vector & staging flags ONCE at preset load
 * (authentic pre-flight ground uplink; never called mid-flight).
 */
export function uplinkLaunchInitialState(
  cpu: AgcCpu,
  vehicle: VehicleState6Dof,
  launch: LaunchVehicleTelemetry
): void {
  const e = cpu.memory.erasable;
  const writeDP = (addr: number, pair: [number, number]): void => {
    e[addr] = pair[0];
    e[addr + 1] = pair[1];
  };

  const posRef = enuToLaunchRef(vehicle.positionEnuM);
  const velRef = enuToLaunchRef(vehicle.velocityEnuMps);

  writeDP(LAUNCH_ERASABLE.NAV_RX, launchMetersToAgcPosDP(posRef[0]));
  writeDP(LAUNCH_ERASABLE.NAV_RY, launchMetersToAgcPosDP(posRef[1]));
  writeDP(LAUNCH_ERASABLE.NAV_RZ, launchMetersToAgcPosDP(posRef[2]));
  writeDP(LAUNCH_ERASABLE.NAV_VX, launchMpsToAgcVelDP(velRef[0]));
  writeDP(LAUNCH_ERASABLE.NAV_VY, launchMpsToAgcVelDP(velRef[1]));
  writeDP(LAUNCH_ERASABLE.NAV_VZ, launchMpsToAgcVelDP(velRef[2]));

  const alt16 = Math.round(clamp(vehicle.altitudeM / LAUNCH_SCALES.ALT_LSB_M, 0, 16_383));
  e[LAUNCH_ERASABLE.NAV_ALT_16] = toAgc15(alt16);

  const inertial = localEnuToBodyInertial(
    vehicle.positionEnuM,
    vehicle.velocityEnuMps,
    EARTH_KSC_FRAME_DESCRIPTOR
  );
  const localUp = getEarthLocalUpUnitEnu(vehicle.positionEnuM);
  const viMag = vecNorm(inertial.vInertialMps);
  const vr = vecDot(inertial.vInertialMps, localUp);
  const vh = Math.sqrt(Math.max(0, viMag * viMag - vr * vr));

  e[LAUNCH_ERASABLE.NAV_VI] = toAgc15(Math.round(clamp(viMag, 0, 16_383)));
  e[LAUNCH_ERASABLE.NAV_VR] = toAgc15(Math.round(clamp(vr, -16_383, 16_383)));
  e[LAUNCH_ERASABLE.NAV_VH] = toAgc15(Math.round(clamp(vh, 0, 16_383)));

  const rMag = Math.hypot(posRef[0], posRef[1], posRef[2] + EARTH_RADIUS);
  const rhatX = posRef[0] / rMag;
  const rhatY = posRef[1] / rMag;
  const rhatZ = (posRef[2] + EARTH_RADIUS) / rMag;
  e[LAUNCH_ERASABLE.RHAT_X] = toAgc15(Math.round(clamp(rhatX * 16_384, -16_383, 16_383)));
  e[LAUNCH_ERASABLE.RHAT_Y] = toAgc15(Math.round(clamp(rhatY * 16_384, -16_383, 16_383)));
  e[LAUNCH_ERASABLE.RHAT_Z] = toAgc15(Math.round(clamp(rhatZ * 16_384, -16_383, 16_383)));
  e[LAUNCH_ERASABLE.PHI_CDU] = radToCduWord(Math.atan2(rhatX, rhatZ));

  const gLoc = EARTH_MU / (rMag * rMag);
  e[LAUNCH_ERASABLE.GLOC_1024] = toAgc15(
    Math.round(clamp(gLoc * LAUNCH_SCALES.ACCEL_LSB_PER_MPS2, 0, 16_383))
  );
  const sensedAt = launch.activeStage <= 3 ? Math.max(7.0, launch.axialGLoad * 9.80665) : 0;
  e[LAUNCH_ERASABLE.AT_1024] = toAgc15(
    Math.round(clamp(sensedAt * LAUNCH_SCALES.ACCEL_LSB_PER_MPS2, 0, 16_200))
  );

  // Program P11, V06 N62 display, staging & jettison flags matching preset initial condition
  const activeStage = launch.activeStage;
  const metTicks = Math.round(
    clamp(vehicle.missionTimeSec * LAUNCH_SCALES.MET_TICKS_PER_SEC, 0, 16_000)
  );
  const stageStartSec =
    activeStage === 1 ? 0 : activeStage === 2 ? 162 : activeStage === 3 ? 548 : 700;
  const stageTicks = Math.max(
    0,
    Math.round((vehicle.missionTimeSec - stageStartSec) * LAUNCH_SCALES.MET_TICKS_PER_SEC)
  );

  e[LAUNCH_ERASABLE.PROG_ID] = toAgc15(11);
  e[LAUNCH_ERASABLE.ACTIVE_STAGE] = toAgc15(activeStage);
  e[LAUNCH_ERASABLE.MET_TICKS] = toAgc15(metTicks);
  e[LAUNCH_ERASABLE.STAGE_TICKS] = toAgc15(stageTicks);
  e[LAUNCH_ERASABLE.COAST_TICKS] = toAgc15(0);
  e[LAUNCH_ERASABLE.TGO_SEC] = toAgc15(
    activeStage === 4 ? 0 : Math.round(clamp(695 - vehicle.missionTimeSec, 5, 700))
  );

  const ignited = activeStage <= 3;
  const ceco = launch.centerEngineCutoff;
  const jettInt = !launch.interstageAttached;
  const jettLes = !launch.lesAttached;

  e[LAUNCH_ERASABLE.ENG_IGN_FLG] = toAgc15(ignited ? 1 : 0);
  e[LAUNCH_ERASABLE.CECO_FLG] = toAgc15(ceco ? 1 : 0);
  e[LAUNCH_ERASABLE.JETT_INT_FLG] = toAgc15(jettInt ? 1 : 0);
  e[LAUNCH_ERASABLE.JETT_LES_FLG] = toAgc15(jettLes ? 1 : 0);
  e[LAUNCH_ERASABLE.THROT_CMD] = toAgc15(ignited ? LAUNCH_SCALES.THROT_MAX_WORD : 0);
  e[LAUNCH_ERASABLE.ROLL_DONE] = toAgc15(vehicle.missionTimeSec >= 20 ? 1 : 0);

  // DSKY defaults: PROG 11, VERB 06, NOUN 62 (R1=Vi, R2=Hdot, R3=H in 0.1 km)
  e[LAUNCH_ERASABLE.DISP_VERB] = toAgc15(6);
  e[LAUNCH_ERASABLE.DISP_NOUN] = toAgc15(62);
  e[LAUNCH_ERASABLE.DSKY_VERB] = toAgc15(6);
  e[LAUNCH_ERASABLE.DSKY_NOUN] = toAgc15(62);
  e[LAUNCH_ERASABLE.DSKY_R1] = toAgc15(Math.round(clamp(viMag, 0, 16_383)));
  e[LAUNCH_ERASABLE.DSKY_R2] = toAgc15(Math.round(clamp(vr, -16_383, 16_383)));
  e[LAUNCH_ERASABLE.DSKY_R3] = toAgc15(Math.round(clamp(vehicle.altitudeM / 100, 0, 16_383)));

  // Align initial DAP attitude commands to initial vehicle attitude (zero initial transient)
  const [ox, iy, mz] = vehicle.imu.gimbalAnglesRad;
  const cx = radToCduWord(ox);
  const cy = radToCduWord(iy);
  const cz = radToCduWord(mz);
  e[LAUNCH_ERASABLE.CDUX_CMD] = cx;
  e[LAUNCH_ERASABLE.CDUY_CMD] = cy;
  e[LAUNCH_ERASABLE.CDUZ_CMD] = cz;
  e[LAUNCH_ERASABLE.CDUX_PREV] = cx;
  e[LAUNCH_ERASABLE.CDUY_PREV] = cy;
  e[LAUNCH_ERASABLE.CDUZ_PREV] = cz;
  e[LAUNCH_ERASABLE.DAP_INIT_OK] = toAgc15(1);

  // Pre-seed Channel 0o14 hardware discrete register to match initial stage/ignition state
  let ch14 = ((activeStage - 1) << LAUNCH_ENGINE_BITS.STAGE_SHIFT) & LAUNCH_ENGINE_BITS.STAGE_MASK;
  if (ignited) {
    ch14 |= LAUNCH_ENGINE_BITS.IGN_BIT | LAUNCH_SCALES.THROT_MAX_WORD;
  }
  if (ceco) ch14 |= LAUNCH_ENGINE_BITS.CENTER_CUTOFF_BIT;
  if (jettInt) ch14 |= LAUNCH_ENGINE_BITS.JETT_INTERSTAGE_BIT;
  if (jettLes) ch14 |= LAUNCH_ENGINE_BITS.JETT_LES_BIT;
  cpu.setExternalChannel(AgcChannelIds.CHAN_DPS_THROTTLE, ch14);
}

/** Read-only executive load monitor for Colossus 249. */
class LaunchExecutiveMonitor {
  private loadPct = 0;
  private lastIdleCount = 0;
  private idlePasses = 0;
  private mcts = 0;

  public reset(cpu: AgcCpu): void {
    this.loadPct = 0;
    this.lastIdleCount = cpu.memory.erasable[LAUNCH_ERASABLE.IDLE_CNT];
    this.idlePasses = 0;
    this.mcts = 0;
  }

  public record(cpu: AgcCpu, mcts: number): void {
    const count = cpu.memory.erasable[LAUNCH_ERASABLE.IDLE_CNT];
    this.idlePasses += (count - this.lastIdleCount + 16_384) % 16_384;
    this.lastIdleCount = count;
    this.mcts += mcts;
    if (this.mcts >= 34_000) {
      this.loadPct = clamp(
        100 * (1 - (this.idlePasses * LAUNCH_IDLE_LOOP_MCT) / this.mcts),
        0,
        100
      );
      this.idlePasses = 0;
      this.mcts = 0;
    }
  }

  public read(cpu: AgcCpu) {
    const e = cpu.memory.erasable;
    return {
      execLoadPct: this.loadPct,
      coreSetsUsed: clamp(fromAgc15(e[LAUNCH_ERASABLE.CORE_SETS]), 0, LAUNCH_EXEC_LIMITS.CORE_SETS),
      coreSetsMax: LAUNCH_EXEC_LIMITS.CORE_SETS,
      vacUsed: clamp(fromAgc15(e[LAUNCH_ERASABLE.VAC_USED]), 0, LAUNCH_EXEC_LIMITS.VAC_AREAS),
      vacMax: LAUNCH_EXEC_LIMITS.VAC_AREAS,
    };
  }
}

/** Read-only 3-axis Launch TVC DAP phase-plane recorder. */
class LaunchDapRecorder {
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
      cmdAddr: number
    ): void => {
      const errDeg = fromAgc15(e[errAddr]) / LAUNCH_SCALES.CDU_LSB_PER_DEG;
      const rateDps = fromAgc15(e[rateAddr]) / LAUNCH_SCALES.CDU_RATE_TICK_LSB_PER_DPS;
      const cmdRaw = fromAgc15(e[cmdAddr]);
      const firing: -1 | 0 | 1 = cmdRaw > 2 ? 1 : cmdRaw < -2 ? -1 : 0;
      trail.push({ angleErrorDeg: errDeg, rateErrorDegPerSec: rateDps, firing });
      if (trail.length > MAX_PHASE_TRAIL) {
        trail.shift();
      }
    };

    // Note Launch REFSMMAT axes: CDUY = Pitch, CDUX = Yaw, CDUZ = Roll
    pushPoint(
      this.pitchTrail,
      LAUNCH_ERASABLE.DAP_ERR_Y,
      LAUNCH_ERASABLE.DAP_RATE_Y,
      LAUNCH_ERASABLE.DAP_FIRE_Y
    );
    pushPoint(
      this.yawTrail,
      LAUNCH_ERASABLE.DAP_ERR_X,
      LAUNCH_ERASABLE.DAP_RATE_X,
      LAUNCH_ERASABLE.DAP_FIRE_X
    );
    pushPoint(
      this.rollTrail,
      LAUNCH_ERASABLE.DAP_ERR_Z,
      LAUNCH_ERASABLE.DAP_RATE_Z,
      LAUNCH_ERASABLE.DAP_FIRE_Z
    );
  }

  public read(): DapPhasePlaneState {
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
        deadbandDeg: LAUNCH_DAP_LAW.DEADBAND_DEG,
        rateLimitDegPerSec: LAUNCH_DAP_LAW.RATE_LIMIT_DPS,
        switchLinearSec: LAUNCH_DAP_LAW.SWITCH_LINEAR_SEC,
        switchQuadSec2PerDeg: LAUNCH_DAP_LAW.SWITCH_QUAD_SEC2_PER_DEG,
      };
    };

    return {
      pitch: buildAxis("PITCH", this.pitchTrail),
      roll: buildAxis("ROLL", this.rollTrail),
      yaw: buildAxis("YAW", this.yawTrail),
      wideDeadband: false,
      minImpulseMode: false,
    };
  }
}

/**
 * Block II Command Module Computer (CMC) harness executing clean-room
 * `COLOSSUS-249-PERILUNE` for Apollo 11 Saturn V Launch.
 */
export class LaunchComputerHarness implements FlightComputerHarness<
  VehicleState6Dof,
  SaturnVActuatorCommand,
  KlumppState
> {
  public readonly computerId: FlightComputerId = "CMC_COLOSSUS";
  public readonly rom: AgcRomImage;
  public readonly cpu: AgcCpu;
  public readonly io: LaunchVehicleInterface;

  private readonly dap = new LaunchDapRecorder();
  private readonly executive = new LaunchExecutiveMonitor();
  private latchedRestartCount = 0;

  constructor() {
    this.rom = buildColossusLaunchRom();
    this.cpu = new AgcCpu({ traceCapacity: 128, channelWriteCapacity: 64 });
    this.io = new LaunchVehicleInterface(this.cpu);
  }

  public get switches(): CockpitSwitches {
    return this.io.switches;
  }

  public set switches(next: CockpitSwitches) {
    this.io.switches = next;
  }

  public resetSwitches(controlMode: CockpitSwitches["controlMode"]): void {
    this.io.switches = {
      controlMode,
      input: { ...NEUTRAL_INPUT },
    };
  }

  public resetWithUplink(
    _preset: SimScenarioPreset,
    vehicle: VehicleState6Dof,
    initialDeltaPulses: Vec3 = [0, 0, 0],
    launch?: LaunchVehicleTelemetry
  ): ComputerProgramState {
    this.latchedRestartCount = 0;
    this.cpu.loadRom(this.rom);
    if (launch) {
      uplinkLaunchInitialState(this.cpu, vehicle, launch);
    }
    this.io.pushSensors(vehicle, initialDeltaPulses, launch);
    this.cpu.advanceMcts(1_000); // Execute GOJAM + complete DSKYMON + RELINT into EXEC_START
    this.dap.reset();
    this.executive.reset(this.cpu);
    return this.readProgramState();
  }

  public readActuators(): SaturnVActuatorCommand {
    return this.io.readActuators();
  }

  public pushSensors(
    vehicle: VehicleState6Dof,
    pipaDeltaPulses: Vec3,
    launch?: LaunchVehicleTelemetry
  ): void {
    this.io.pushSensors(vehicle, pipaDeltaPulses, launch);
  }

  public pushDiscretes(vehicle: VehicleState6Dof): void {
    this.io.pushDiscretes(vehicle);
  }

  public injectCycleSteal(mcts: number): void {
    this.cpu.injectCycleSteal(mcts);
  }

  public advanceMcts(mcts: number): { mctsAdvanced: number } {
    return this.cpu.advanceMcts(mcts);
  }

  public stepSingleInstruction(): { mctCost: number } {
    return this.cpu.stepInstruction();
  }

  public pressDskyKey(key: DskyKey): void {
    this.io.pressDskyKey(key);
  }

  public isProgLampLit(): boolean {
    return this.cpu.dsky.getState().lamps.prog;
  }

  public syncDisplayAlarms(): ComputerProgramState {
    const program = this.readProgramState();
    const shown = this.cpu.dsky.getState();
    if (program.alarmCode !== null) {
      if (shown.alarmCode === null || program.restartCount > this.latchedRestartCount) {
        this.cpu.dsky.latchAlarm(program.alarmCode);
      }
    } else if (shown.alarmCode !== null) {
      this.cpu.dsky.clearAlarm();
      this.cpu.dsky.setRestartLamp(false);
    }
    this.latchedRestartCount = program.restartCount;
    return program;
  }

  public recordTelemetry(mctsAdvanced: number): void {
    this.dap.record(this.cpu);
    this.executive.record(this.cpu, mctsAdvanced);
  }

  public readProgramState(): ComputerProgramState {
    const e = this.cpu.memory.erasable;
    const progId = fromAgc15(e[LAUNCH_ERASABLE.PROG_ID]) || 11;
    const activeStage = clamp(fromAgc15(e[LAUNCH_ERASABLE.ACTIVE_STAGE]), 1, 4);
    const alarm = e[LAUNCH_ERASABLE.LAST_ALARM] & 0o77777;
    return {
      progId,
      phase: launchStageToPhase(activeStage),
      alarmCode: alarm !== 0 ? alarm : null,
      restartCount: Math.max(0, fromAgc15(e[LAUNCH_ERASABLE.RESTART_CNT])),
    };
  }

  public readGuidance(vehicle: VehicleState6Dof, _boulderFieldAtLanding: boolean): KlumppState {
    const e = this.cpu.memory.erasable;
    const progRaw = fromAgc15(e[LAUNCH_ERASABLE.PROG_ID]);
    const program: KlumppState["program"] = progRaw === 15 ? 15 : 11;
    const tgoSec = Math.max(0, fromAgc15(e[LAUNCH_ERASABLE.TGO_SEC]));

    const localUp = getEarthLocalUpUnitEnu(vehicle.positionEnuM);
    const dotUpDown = vecDot(LAUNCH_X_REF_ENU, localUp);
    const downRaw: Vec3 = [
      LAUNCH_X_REF_ENU[0] - dotUpDown * localUp[0],
      LAUNCH_X_REF_ENU[1] - dotUpDown * localUp[1],
      LAUNCH_X_REF_ENU[2] - dotUpDown * localUp[2],
    ];
    const downNorm = Math.max(1e-6, vecNorm(downRaw));
    const localDown: Vec3 = [downRaw[0] / downNorm, downRaw[1] / downNorm, downRaw[2] / downNorm];

    const rTarget = EARTH_RADIUS + APOLLO11_PARKING_ORBIT_ALT_M;
    const targetPosEnuM: Vec3 = [
      localUp[0] * rTarget,
      localUp[1] * rTarget,
      localUp[2] * rTarget - EARTH_RADIUS,
    ];
    const vCircTarget = Math.sqrt(EARTH_MU / rTarget);
    const targetVelEnuMps: Vec3 = [
      localDown[0] * vCircTarget,
      localDown[1] * vCircTarget,
      localDown[2] * vCircTarget,
    ];

    const aR = fromAgc15(e[LAUNCH_ERASABLE.ACMD_R]) / LAUNCH_SCALES.ACCEL_LSB_PER_MPS2;
    const aH = fromAgc15(e[LAUNCH_ERASABLE.ACMD_H]) / LAUNCH_SCALES.ACCEL_LSB_PER_MPS2;
    const commandedAccelEnuMps2: Vec3 = [
      aH * localDown[0] + aR * localUp[0],
      aH * localDown[1] + aR * localUp[1],
      aH * localDown[2] + aR * localUp[2],
    ];
    const m = vehicle.mass.totalMassKg;
    const commandedThrustEnuN: Vec3 = [
      commandedAccelEnuMps2[0] * m,
      commandedAccelEnuMps2[1] * m,
      commandedAccelEnuMps2[2] * m,
    ];

    const cmdOx = cduWordToRad(e[LAUNCH_ERASABLE.CDUX_CMD]);
    const cmdIy = cduWordToRad(e[LAUNCH_ERASABLE.CDUY_CMD]);
    const cmdMz = cduWordToRad(e[LAUNCH_ERASABLE.CDUZ_CMD]);
    const commandedAttitude = launchCduToQuatEnu(cmdOx, cmdIy, cmdMz);

    const commandedThrottle = clamp(
      fromAgc15(e[LAUNCH_ERASABLE.THROT_CMD]) / LAUNCH_SCALES.THROT_MAX_WORD,
      0,
      1
    );

    const rollErrDeg = fromAgc15(e[LAUNCH_ERASABLE.DAP_ERR_Z]) / LAUNCH_SCALES.CDU_LSB_PER_DEG;
    const pitchErrDeg = fromAgc15(e[LAUNCH_ERASABLE.DAP_ERR_Y]) / LAUNCH_SCALES.CDU_LSB_PER_DEG;
    const yawErrDeg = fromAgc15(e[LAUNCH_ERASABLE.DAP_ERR_X]) / LAUNCH_SCALES.CDU_LSB_PER_DEG;

    return {
      program,
      tgoSec,
      targetPosEnuM,
      targetVelEnuMps,
      commandedAccelEnuMps2,
      commandedThrustEnuN,
      commandedAttitude,
      commandedThrottle,
      lpdAngleDeg: 0,
      lpdTargetEnuM: targetPosEnuM,
      redesignationOffsetEnuM: [0, 0],
      attitudeErrorDeg: [rollErrDeg, pitchErrDeg, yawErrDeg],
    };
  }

  public readDap(): DapPhasePlaneState {
    return this.dap.read();
  }

  public readWaitlist(): AgcWaitlistEntry[] {
    const counters = this.cpu.memory.getHardwareCounters();
    const t3Rem = Math.max(0, 0o37777 - (counters.time3 & 0o37777));
    const t4Rem = Math.max(0, 0o37777 - (counters.time4 & 0o37777));
    const t5Rem = Math.max(0, 0o37777 - (counters.time5 & 0o37777));
    const byLabel = this.rom.sourceMap.byLabel;

    return [
      {
        id: "ldap-t5",
        routine: "LDAPDAP",
        address: byLabel["LDAPDAP_ENTRY"] ?? 0o4010,
        ticksRemaining: t5Rem,
        priority: 30,
        active: true,
      },
      {
        id: "lservicer-t3",
        routine: "LNAVINT",
        address: byLabel["LNAVINT_ENTRY"] ?? 0o4014,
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
  }

  public readSnapshot(): AgcSnapshot {
    const { alarmCode, restartCount } = this.readProgramState();
    return this.cpu.snapshot({
      waitlist: this.readWaitlist(),
      ...this.executive.read(this.cpu),
      restartCount,
      lastAlarmCode: alarmCode,
      erasableSampleCount: 256,
    });
  }

  /** Read-only diagnostic view of the AGC's onboard launch navigation & sequencer state. */
  public readLaunchNavigation(): {
    posRefM: Vec3;
    velRefMps: Vec3;
    altitudeM: number;
    viMps: number;
    vrMps: number;
    vhMps: number;
    activeStage: SaturnVStageIndex;
    metSec: number;
    pitchDeg: number;
    pitchCmdDeg: number;
    rollDeg: number;
    rollCmdDeg: number;
  } {
    const e = this.cpu.memory.erasable;
    const rx =
      fromAgcDP(e[LAUNCH_ERASABLE.NAV_RX], e[LAUNCH_ERASABLE.NAV_RX + 1]) /
      LAUNCH_SCALES.POS_LO_PER_M;
    const ry =
      fromAgcDP(e[LAUNCH_ERASABLE.NAV_RY], e[LAUNCH_ERASABLE.NAV_RY + 1]) /
      LAUNCH_SCALES.POS_LO_PER_M;
    const rz =
      fromAgcDP(e[LAUNCH_ERASABLE.NAV_RZ], e[LAUNCH_ERASABLE.NAV_RZ + 1]) /
      LAUNCH_SCALES.POS_LO_PER_M;
    const vx =
      fromAgcDP(e[LAUNCH_ERASABLE.NAV_VX], e[LAUNCH_ERASABLE.NAV_VX + 1]) /
      LAUNCH_SCALES.VEL_LO_PER_MPS;
    const vy =
      fromAgcDP(e[LAUNCH_ERASABLE.NAV_VY], e[LAUNCH_ERASABLE.NAV_VY + 1]) /
      LAUNCH_SCALES.VEL_LO_PER_MPS;
    const vz =
      fromAgcDP(e[LAUNCH_ERASABLE.NAV_VZ], e[LAUNCH_ERASABLE.NAV_VZ + 1]) /
      LAUNCH_SCALES.VEL_LO_PER_MPS;
    return {
      posRefM: [rx, ry, rz],
      velRefMps: [vx, vy, vz],
      altitudeM: fromAgc15(e[LAUNCH_ERASABLE.NAV_ALT_16]) * LAUNCH_SCALES.ALT_LSB_M,
      viMps: fromAgc15(e[LAUNCH_ERASABLE.NAV_VI]),
      vrMps: fromAgc15(e[LAUNCH_ERASABLE.NAV_VR]),
      vhMps: fromAgc15(e[LAUNCH_ERASABLE.NAV_VH]),
      activeStage: clamp(fromAgc15(e[LAUNCH_ERASABLE.ACTIVE_STAGE]), 1, 4) as SaturnVStageIndex,
      metSec: fromAgc15(e[LAUNCH_ERASABLE.MET_TICKS]) / LAUNCH_SCALES.MET_TICKS_PER_SEC,
      pitchDeg: cduWordToRad(e[AgcAddr.CDUY]) * RAD_TO_DEG,
      pitchCmdDeg: cduWordToRad(e[LAUNCH_ERASABLE.CDUY_CMD]) * RAD_TO_DEG,
      rollDeg: cduWordToRad(e[AgcAddr.CDUZ]) * RAD_TO_DEG,
      rollCmdDeg: cduWordToRad(e[LAUNCH_ERASABLE.CDUZ_CMD]) * RAD_TO_DEG,
    };
  }
}
