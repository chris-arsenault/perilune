/**
 * Hardware I/O wiring between the Block II AGC (`COLOSSUS-249`) and the
 * 6-DOF Apollo 11 Saturn V launch vehicle (`SaturnVPhysicsEngine`).
 *
 * Strict Hardware Boundary:
 * Nothing here reads or writes AGC erasable software memory. The onboard computer
 * learns about the Saturn V ONLY through hardware counters (`PIPAX/Y/Z`, `CDUX/Y/Z`,
 * `P/Q/R_RHC`) and external input channels (`CHAN_MODE_FLAGS 0o30`, `CHAN_DSKY_IN 0o15`,
 * `CHAN_PROCEED 0o32`). The Saturn V obeys ONLY AGC output channels (`CHAN_GIMBAL_CMD 0o12`,
 * `CHAN_DPS_THROTTLE 0o14`, `CHAN_ROLLJETS 0o06`).
 */

import {
  AgcChannelIds,
  SATURN_V_STAGES,
  type LaunchVehicleTelemetry,
  type Mat3,
  type SaturnVStageIndex,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import { LAUNCH_ENGINE_BITS, LAUNCH_MODE_BITS, LAUNCH_SCALES } from "../fsw";
import type { AgcCpu } from "../agc";
import { clamp, computeCislunarCmcGimbalAngles, type SaturnVActuatorCommand } from "../physics";
import { BaseAgcHardwareInterface, decodeSigned7 } from "./agcInterfaceBase";
import { launchStateEci } from "./instrumentUnit";

export class LaunchVehicleInterface extends BaseAgcHardwareInterface {
  private holdDownReleased = false;
  private towerCleared = false;
  private gimbalLockWarning = false;
  private activeStage: SaturnVStageIndex = 1;

  constructor(
    cpu: AgcCpu,
    /** How the command module's platform is aligned (REF -> ECI). */
    private readonly platform: () => Mat3
  ) {
    super(cpu);
  }

  /** Decode Saturn V actuator & staging commands strictly from AGC output channels `0o06`, `0o12`, `0o14`. */
  public readActuators(): SaturnVActuatorCommand {
    const ch6 = this.cpu.getChannel(AgcChannelIds.CHAN_ROLLJETS);
    const ch12 = this.cpu.getChannel(AgcChannelIds.CHAN_GIMBAL_CMD);
    const ch14 = this.cpu.getChannel(AgcChannelIds.CHAN_DPS_THROTTLE);

    const stageCode = (ch14 & LAUNCH_ENGINE_BITS.STAGE_MASK) >>> LAUNCH_ENGINE_BITS.STAGE_SHIFT;
    const commandedStage = clamp(stageCode + 1, 1, 4) as SaturnVStageIndex;

    let enginesIgnited = (ch14 & LAUNCH_ENGINE_BITS.IGN_BIT) !== 0;
    let throttleCmd = (ch14 & LAUNCH_ENGINE_BITS.THROT_MASK) / LAUNCH_SCALES.THROT_MAX_WORD;
    const centerEngineCutoff = (ch14 & LAUNCH_ENGINE_BITS.CENTER_CUTOFF_BIT) !== 0;
    const jettisonInterstage = (ch14 & LAUNCH_ENGINE_BITS.JETT_INTERSTAGE_BIT) !== 0;
    const jettisonLes = (ch14 & LAUNCH_ENGINE_BITS.JETT_LES_BIT) !== 0;

    if (
      this.switches.controlMode === "MANUAL_DIRECT" &&
      this.switches.input.throttleOverride !== null
    ) {
      throttleCmd = clamp(this.switches.input.throttleOverride, 0, 1);
      enginesIgnited = !this.switches.input.engineStop && commandedStage <= 3 && throttleCmd > 0.01;
    }

    const gimbalMaxRad = commandedStage <= 3 ? SATURN_V_STAGES[commandedStage - 1].gimbalMaxRad : 0;
    const pitch7 = decodeSigned7(ch12 & 0x7f);
    const yaw7 = decodeSigned7((ch12 >>> 7) & 0x7f);
    const gimbalPitchRad = clamp(
      (pitch7 / LAUNCH_SCALES.GIMBAL_MAX_INT) * gimbalMaxRad,
      -gimbalMaxRad,
      gimbalMaxRad
    );
    const gimbalYawRad = clamp(
      (yaw7 / LAUNCH_SCALES.GIMBAL_MAX_INT) * gimbalMaxRad,
      -gimbalMaxRad,
      gimbalMaxRad
    );

    const roll7 = decodeSigned7(ch6 & 0x7f);
    const rollTorqueCmd = clamp(roll7 / LAUNCH_SCALES.ROLL_MAX_INT, -1, 1);

    return {
      enginesIgnited,
      throttleCmd,
      centerEngineCutoff,
      commandedStage,
      jettisonInterstage,
      jettisonLes,
      gimbalPitchRad,
      gimbalYawRad,
      rollTorqueCmd,
    };
  }

  /** Push IMU PIPA pulses, the command module platform's CDU angles, and discrete switches to AGC hardware. */
  public pushSensors(
    vehicle: VehicleState6Dof,
    pipaDeltaPulses: Vec3,
    launch?: LaunchVehicleTelemetry
  ): void {
    // 1. PIPA pulses and CDU angles
    const { gimbalAnglesRad, gimbalLockWarning } = computeCislunarCmcGimbalAngles(
      launchStateEci(vehicle).attitudeEci,
      this.platform()
    );
    this.gimbalLockWarning = gimbalLockWarning;
    this.pushImuCounters({ ...vehicle.imu, gimbalAnglesRad }, pipaDeltaPulses);

    // 2. Discrete mode/liftoff/stage flags & RHC counters
    if (launch) {
      this.holdDownReleased = launch.holdDownReleased;
      this.towerCleared = launch.towerCleared;
      this.activeStage = launch.activeStage;
    }
    this.pushDiscretes();
  }

  /** Push active-low discrete flags (`CHAN_MODE_FLAGS 0o30`) and RHC counters (`P/Q/R_RHC`). */
  public pushDiscretes(): void {
    let modeWord = 0o77777; // active-low defaults (all unasserted = 1)

    if (this.switches.input.engineStop) {
      modeWord &= ~LAUNCH_MODE_BITS.ENG_STOP;
    }
    if (this.gimbalLockWarning) {
      modeWord &= ~LAUNCH_MODE_BITS.GIMBAL_LOCK;
    }
    if (this.holdDownReleased) {
      modeWord &= ~LAUNCH_MODE_BITS.HOLD_DOWN_REL;
    }
    if (this.towerCleared) {
      modeWord &= ~LAUNCH_MODE_BITS.TOWER_CLEARED;
    }
    if (this.activeStage >= 2) {
      modeWord &= ~LAUNCH_MODE_BITS.STAGE_S2;
    }
    if (this.activeStage >= 3) {
      modeWord &= ~LAUNCH_MODE_BITS.STAGE_S4B;
    }
    if (this.activeStage >= 4) {
      modeWord &= ~LAUNCH_MODE_BITS.SECO1_CUTOFF;
    }

    const modeCode = this.encodeControlModeBits();
    modeWord = (modeWord & ~LAUNCH_MODE_BITS.MODE_MASK) | (modeCode << LAUNCH_MODE_BITS.MODE_SHIFT);

    this.cpu.setExternalChannel(AgcChannelIds.CHAN_MODE_FLAGS, modeWord);
    this.pushRhcCounters();
  }
}
