/**
 * The Command Module Computer (`COLOSSUS-249`) during launch: `P11` and its backup guidance.
 *
 * It is the same computer the cislunar leg uses. On the pad the ground loads its launch data
 * once. From there on it navigates by its own platform, and nothing writes its memory.
 * `loadCheckpoint` sets it up part-way through an ascent, for jump-in presets only.
 */

import { AgcAddr, fromAgc15, fromAgcDP, type AgcCpu } from "../agc";
import {
  APOLLO11_PARKING_ORBIT_ALT_M,
  EARTH_MU,
  EARTH_RADIUS,
  RAD_TO_DEG,
  ZERO_VEC3,
  type AgcWaitlistEntry,
  type FlightComputerId,
  type GuidancePhase,
  type KlumppState,
  type LaunchVehicleTelemetry,
  type Mat3,
  type Quat,
  type SaturnVStageIndex,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import {
  buildColossusCislunarRom,
  cduWordToRad,
  CISLUNAR_EXEC_LIMITS,
  CISLUNAR_IDLE_LOOP_MCT,
  LAUNCH_DAP_LAW,
  LAUNCH_ERASABLE,
  LAUNCH_SCALES,
} from "../fsw";
import {
  clamp,
  cmcGimbalAnglesToAttitude,
  eciToKscEnu,
  getEarthLocalUpUnitEnu,
  LAUNCH_REFSMMAT_TRANSPOSE,
  vecDot,
  vecNorm,
  type SaturnVActuatorCommand,
} from "../physics";
import { writeLaunchAscentCheckpointMemory, writeLaunchPadMemory } from "./agcCheckpoint";
import {
  AgcDapRecorder,
  AgcExecutiveMonitor,
  readAgcWaitlist,
  type AgcWaitlistTimerSpec,
} from "./agcDownlinkBase";
import { BaseAgcHarness, type ComputerProgramState } from "./computerHarness";
import { launchPlatform } from "./instrumentUnit";
import { LaunchVehicleInterface } from "./launchInterface";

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

/** An attitude on inertial axes, back on the Cape's axes. */
function eciToKscAttitude(attitudeEci: Quat, { missionTimeSec }: VehicleState6Dof): Quat {
  return eciToKscEnu(ZERO_VEC3, ZERO_VEC3, attitudeEci, missionTimeSec).attitudeEnu;
}

/**
 * The Command Module Computer flying or monitoring the launch. Give it the cislunar leg's
 * processor and platform to fly on with the same computer.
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

  constructor(
    cpu?: AgcCpu,
    private readonly platform: () => Mat3 = launchPlatform
  ) {
    super(
      buildColossusCislunarRom(),
      (own) => new LaunchVehicleInterface(own, platform),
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
        idleLoopMct: CISLUNAR_IDLE_LOOP_MCT,
        limits: CISLUNAR_EXEC_LIMITS,
      }),
      cpu
    );
  }

  /** Switched on at the pad, launch data loaded, its clock counting up to zero at liftoff. */
  public powerUpOnPad(
    vehicle: VehicleState6Dof,
    launch: LaunchVehicleTelemetry
  ): ComputerProgramState {
    this.cpu.loadRom(this.rom);
    writeLaunchPadMemory(this.cpu, vehicle.missionTimeSec);
    return this.start(vehicle, launch);
  }

  /** Jump-in checkpoint during ascent. A flight from the pad never calls this. */
  public loadCheckpoint(
    vehicle: VehicleState6Dof,
    launch: LaunchVehicleTelemetry
  ): ComputerProgramState {
    this.cpu.loadRom(this.rom);
    writeLaunchAscentCheckpointMemory(this.cpu, vehicle, launch);
    this.cpu.runClockOnly(vehicle.missionTimeSec);
    return this.start(vehicle, launch);
  }

  private start(vehicle: VehicleState6Dof, launch: LaunchVehicleTelemetry): ComputerProgramState {
    this.latchedRestartCount = 0;
    this.io.pushSensors(vehicle, ZERO_VEC3, launch);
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

  public pushDiscretes(): void {
    this.io.pushDiscretes();
  }

  public readProgramState(): ComputerProgramState {
    const e = this.cpu.memory.erasable;
    const progId = fromAgc15(e[LAUNCH_ERASABLE.PROG_ID]);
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
    const program = progRaw;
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
    const eci = cmcGimbalAnglesToAttitude([cmdOx, cmdIy, cmdMz], this.platform());
    const commandedAttitude = eciToKscAttitude(eci, vehicle);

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
