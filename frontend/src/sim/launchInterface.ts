/**
 * Hardware I/O wiring between the Block II AGC (`COLOSSUS-249-PERILUNE`) and the
 * 6-DOF Apollo 11 Saturn V launch vehicle (`SaturnVPhysicsEngine`).
 *
 * Strict Hardware Boundary:
 * Nothing here reads or writes AGC erasable software memory. The onboard computer
 * learns about the Saturn V ONLY through hardware counters (`PIPAX/Y/Z`, `CDUX/Y/Z`,
 * `P/Q/R_RHC`) and external input channels (`CHAN_MODE_FLAGS 0o30`, `CHAN_DSKY_IN 0o15`,
 * `CHAN_PROCEED 0o32`). The Saturn V obeys ONLY AGC output channels (`CHAN_GIMBAL_CMD 0o12`,
 * `CHAN_DPS_THROTTLE 0o14`, `CHAN_ROLLJETS 0o06`).
 */

import { AgcAddr, toAgc15, type AgcCpu } from "../agc";
import {
  AgcChannelIds,
  SATURN_V_STAGES,
  type AgcInterruptId,
  type DskyKey,
  type LaunchVehicleTelemetry,
  type SaturnVStageIndex,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import { LAUNCH_ENGINE_BITS, LAUNCH_MODE_BITS, LAUNCH_SCALES, radToCduWord } from "../fsw";
import { clamp, type SaturnVActuatorCommand } from "../physics";
import { NEUTRAL_INPUT, type CockpitSwitches } from "./agcInterface";

/** Decode a 7-bit signed two's-complement integer (`0..127` -> `-64..+63`). */
function decodeSigned7(bits7: number): number {
  const v = bits7 & 0x7f;
  return v >= 64 ? v - 128 : v;
}

export class LaunchVehicleInterface {
  public switches: CockpitSwitches = {
    controlMode: "PGNS_AUTO",
    input: { ...NEUTRAL_INPUT },
  };
  private holdDownReleased = false;
  private towerCleared = false;

  constructor(private readonly cpu: AgcCpu) {}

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

  /** Push IMU PIPA pulses, 72 deg REFSMMAT CDU gimbal angles, and discrete switches to AGC hardware. */
  public pushSensors(
    vehicle: VehicleState6Dof,
    pipaDeltaPulses: Vec3,
    launch?: LaunchVehicleTelemetry
  ): void {
    // 1. Cycle-stealing PIPA pulse increments (0.0585 m/s per pulse in Saturn V body frame)
    this.cpu.pulseInputCounter(AgcAddr.PIPAX, pipaDeltaPulses[0]);
    this.cpu.pulseInputCounter(AgcAddr.PIPAY, pipaDeltaPulses[1]);
    this.cpu.pulseInputCounter(AgcAddr.PIPAZ, pipaDeltaPulses[2]);

    // 2. Quantized 15-bit two's-complement IMU CDU gimbal angles relative to 72 deg Launch REFSMMAT
    const [outerX, innerY, middleZ] = vehicle.imu.gimbalAnglesRad;
    this.cpu.setInputCounter(AgcAddr.CDUX, radToCduWord(outerX));
    this.cpu.setInputCounter(AgcAddr.CDUY, radToCduWord(innerY));
    this.cpu.setInputCounter(AgcAddr.CDUZ, radToCduWord(middleZ));

    // 3. Discrete mode/liftoff flags & RHC counters
    if (launch) {
      this.holdDownReleased = launch.holdDownReleased;
      this.towerCleared = launch.towerCleared;
    }
    this.pushDiscretes(vehicle);
  }

  /** Push active-low discrete flags (`CHAN_MODE_FLAGS 0o30`) and RHC counters (`P/Q/R_RHC`). */
  public pushDiscretes(vehicle: VehicleState6Dof): void {
    let modeWord = 0o77777; // active-low defaults (all unasserted = 1)

    if (this.switches.input.engineStop) {
      modeWord &= ~LAUNCH_MODE_BITS.ENG_STOP;
    }
    if (vehicle.imu.gimbalLockWarning) {
      modeWord &= ~LAUNCH_MODE_BITS.GIMBAL_LOCK;
    }
    if (this.holdDownReleased) {
      modeWord &= ~LAUNCH_MODE_BITS.HOLD_DOWN_REL;
    }
    if (this.towerCleared) {
      modeWord &= ~LAUNCH_MODE_BITS.TOWER_CLEARED;
    }

    const modeCode =
      this.switches.controlMode === "PGNS_AUTO"
        ? 0
        : this.switches.controlMode === "PGNS_ATT_HOLD"
          ? 1
          : this.switches.controlMode === "P66_ROD"
            ? 2
            : 3;
    modeWord = (modeWord & ~LAUNCH_MODE_BITS.MODE_MASK) | (modeCode << LAUNCH_MODE_BITS.MODE_SHIFT);

    this.cpu.setExternalChannel(AgcChannelIds.CHAN_MODE_FLAGS, modeWord);

    this.cpu.setInputCounter(
      AgcAddr.P_RHC,
      toAgc15(Math.round(clamp(this.switches.input.rollRateCmd, -1, 1) * 1024))
    );
    this.cpu.setInputCounter(
      AgcAddr.Q_RHC,
      toAgc15(Math.round(clamp(this.switches.input.pitchRateCmd, -1, 1) * 1024))
    );
    this.cpu.setInputCounter(
      AgcAddr.R_RHC,
      toAgc15(Math.round(clamp(this.switches.input.yawRateCmd, -1, 1) * 1024))
    );
  }

  /** Press a DSKY key and advance CPU instructions until the key interrupt is serviced. */
  public pressDskyKey(key: DskyKey): void {
    this.cpu.pressDskyKey(key);
    if (key === "PRO") {
      for (let i = 0; i < 400; i++) {
        this.cpu.stepInstruction();
      }
      this.cpu.releaseDskyProceed();
    } else {
      this.runUntilServiced("KEYRUPT1", 500);
    }
  }

  private runUntilServiced(interrupt: AgcInterruptId, maxInstructions: number): void {
    for (let i = 0; i < maxInstructions; i++) {
      this.cpu.stepInstruction();
      if (!this.cpu.getPendingInterrupts().includes(interrupt) && !this.cpu.getRegisters().inrupt) {
        break;
      }
    }
  }
}
