/**
 * Block II Apollo Guidance Computer harness for the Apollo 11 Saturn V Launch stage
 * (`COLOSSUS-249-PERILUNE` Program `P11` Earth Orbit Insertion + IGM + TVC DAP).
 *
 * Extends `BaseAgcHarness<VehicleState6Dof, SaturnVActuatorCommand, KlumppState, LaunchVehicleInterface, LaunchVehicleTelemetry, void>`.
 * Strictly obeys the hardware boundary:
 * - Pre-flight ground uplink writes initial erasable state ONCE at preset load.
 * - Mid-flight, ZERO writes to AGC erasable memory ever occur.
 * - All downlink readers are strictly read-only telemetry decoders.
 */

import { AgcAddr, fromAgc15, fromAgcDP, toAgc15, type AgcCpu } from "../agc";
import {
  AgcChannelIds,
  APOLLO11_PARKING_ORBIT_ALT_M,
  EARTH_KSC_FRAME_DESCRIPTOR,
  EARTH_MU,
  EARTH_RADIUS,
  localEnuToBodyInertial,
  RAD_TO_DEG,
  type AgcWaitlistEntry,
  type FlightComputerId,
  type GuidancePhase,
  type KlumppState,
  type LaunchVehicleTelemetry,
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
  cduAnglesToQuat,
  clamp,
  getEarthLocalUpUnitEnu,
  LAUNCH_REFSMMAT_TRANSPOSE,
  mat3MulVec,
  mat3Transpose,
  vecDot,
  vecNorm,
  type SaturnVActuatorCommand,
} from "../physics";
import {
  AgcDapRecorder,
  AgcExecutiveMonitor,
  readAgcWaitlist,
  type AgcWaitlistTimerSpec,
} from "./agcDownlinkBase";
import { BaseAgcHarness, type ComputerProgramState } from "./computerHarness";
import { LaunchVehicleInterface } from "./launchInterface";

const LAUNCH_REFSMMAT = mat3Transpose(LAUNCH_REFSMMAT_TRANSPOSE);
const LAUNCH_X_REF_ENU: Vec3 = [
  LAUNCH_REFSMMAT_TRANSPOSE[0],
  LAUNCH_REFSMMAT_TRANSPOSE[1],
  LAUNCH_REFSMMAT_TRANSPOSE[2],
];

const COLOSSUS_WAITLIST_TIMERS: readonly AgcWaitlistTimerSpec[] = [
  {
    counter: "time5",
    id: "ldap-t5",
    routine: "LDAPDAP",
    label: "LDAPDAP_ENTRY",
    fallbackAddress: 0o4010,
    priority: 30,
  },
  {
    counter: "time3",
    id: "lservicer-t3",
    routine: "LNAVINT",
    label: "LNAVINT_ENTRY",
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

  const posRef = mat3MulVec(LAUNCH_REFSMMAT_TRANSPOSE, vehicle.positionEnuM);
  const velRef = mat3MulVec(LAUNCH_REFSMMAT_TRANSPOSE, vehicle.velocityEnuMps);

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

/**
 * Block II Command Module Computer (CMC) harness executing clean-room
 * `COLOSSUS-249-PERILUNE` for Apollo 11 Saturn V Launch.
 */
export class LaunchComputerHarness extends BaseAgcHarness<
  VehicleState6Dof,
  SaturnVActuatorCommand,
  KlumppState,
  LaunchVehicleInterface,
  LaunchVehicleTelemetry,
  void
> {
  public readonly computerId: FlightComputerId = "CMC_COLOSSUS";

  constructor() {
    super(
      buildColossusLaunchRom(),
      (cpu) => new LaunchVehicleInterface(cpu),
      new AgcDapRecorder({
        // Launch REFSMMAT axes: CDUY = Pitch, CDUX = Yaw, CDUZ = Roll
        axes: {
          pitch: {
            errAddr: LAUNCH_ERASABLE.DAP_ERR_Y,
            rateAddr: LAUNCH_ERASABLE.DAP_RATE_Y,
            fireAddr: LAUNCH_ERASABLE.DAP_FIRE_Y,
          },
          yaw: {
            errAddr: LAUNCH_ERASABLE.DAP_ERR_X,
            rateAddr: LAUNCH_ERASABLE.DAP_RATE_X,
            fireAddr: LAUNCH_ERASABLE.DAP_FIRE_X,
          },
          roll: {
            errAddr: LAUNCH_ERASABLE.DAP_ERR_Z,
            rateAddr: LAUNCH_ERASABLE.DAP_RATE_Z,
            fireAddr: LAUNCH_ERASABLE.DAP_FIRE_Z,
          },
        },
        cduLsbPerDeg: LAUNCH_SCALES.CDU_LSB_PER_DEG,
        rateLsbPerDps: LAUNCH_SCALES.CDU_RATE_TICK_LSB_PER_DPS,
        firingThreshold: 2,
        switchLinearSec: LAUNCH_DAP_LAW.SWITCH_LINEAR_SEC,
        switchQuadSec2PerDeg: LAUNCH_DAP_LAW.SWITCH_QUAD_SEC2_PER_DEG,
        limits: {
          kind: "static",
          deadbandDeg: LAUNCH_DAP_LAW.DEADBAND_DEG,
          rateLimitDegPerSec: LAUNCH_DAP_LAW.RATE_LIMIT_DPS,
        },
      }),
      new AgcExecutiveMonitor({
        idleCntAddr: LAUNCH_ERASABLE.IDLE_CNT,
        coreSetsAddr: LAUNCH_ERASABLE.CORE_SETS,
        vacUsedAddr: LAUNCH_ERASABLE.VAC_USED,
        idleLoopMct: LAUNCH_IDLE_LOOP_MCT,
        limits: LAUNCH_EXEC_LIMITS,
      })
    );
  }

  public resetWithUplink(
    _preset: SimScenarioPreset,
    vehicle: VehicleState6Dof,
    initialDeltaPulses: Vec3,
    launch: LaunchVehicleTelemetry
  ): ComputerProgramState {
    this.latchedRestartCount = 0;
    this.cpu.loadRom(this.rom);
    uplinkLaunchInitialState(this.cpu, vehicle, launch);
    this.io.pushSensors(vehicle, initialDeltaPulses, launch);
    this.cpu.advanceMcts(1_000); // Execute GOJAM + complete DSKYMON + RELINT into EXEC_START
    this.resetTelemetryMonitors();
    return this.readProgramState();
  }

  public readActuators(): SaturnVActuatorCommand {
    return this.io.readActuators();
  }

  public pushSensors(
    vehicle: VehicleState6Dof,
    pipaDeltaPulses: Vec3,
    launch: LaunchVehicleTelemetry
  ): void {
    this.io.pushSensors(vehicle, pipaDeltaPulses, launch);
  }

  public pushDiscretes(vehicle: VehicleState6Dof): void {
    this.io.pushDiscretes(vehicle);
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

  public readGuidance(vehicle: VehicleState6Dof): KlumppState {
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
    const commandedAttitude = cduAnglesToQuat([cmdOx, cmdIy, cmdMz], LAUNCH_REFSMMAT);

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

  public readWaitlist(): AgcWaitlistEntry[] {
    return readAgcWaitlist(this.cpu, this.rom, COLOSSUS_WAITLIST_TIMERS);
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
