/**
 * Hardware I/O wiring between the Block II AGC (`COLOSSUS-249`) and the
 * 6-DOF Apollo 11 Earth–Moon 3-body vehicle (`CislunarPhysicsEngine`).
 *
 * Strict Hardware Boundary:
 * Nothing here reads or writes AGC erasable software memory (`cpu.memory.erasable`).
 * Until atmospheric entry the computer senses its platform (`PIPAX/Y/Z`, `CDUX/Y/Z`), the hand
 * controllers (`P/Q/R_RHC`, channel `0o31`), the keyboard, and the engine and tank discretes on
 * channels `0o30` and `0o33`. Position and velocity are not among its sensors.
 * Every actuator command decodes strictly from AGC output channels (`0o05`, `0o06`,
 * `0o12`, `0o13`, `0o14`).
 */

import { AgcAddr, type AgcCpu, fromAgc15 } from "../agc";
import {
  AgcChannelIds,
  CSM_SPEC,
  SIVB_TLI_SPEC,
  ZERO_VEC3,
  type AgcWord,
  type CislunarEngineId,
  type CislunarStackConfig,
  type CislunarTelemetry,
  type ImuState,
  type Mat3,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import {
  CISLUNAR_CH12_BITS,
  CISLUNAR_CH13_BITS,
  CISLUNAR_CH14_BITS,
  CISLUNAR_MODE_BITS,
  CISLUNAR_SCALES,
  CISLUNAR_STATUS_BITS,
  CISLUNAR_THC_BITS,
} from "../fsw";
import {
  clamp,
  CISLUNAR_CMC_REFSMMAT,
  computeCislunarCmcGimbalAngles,
  GYRO_PULSE_RAD,
  turnPlatform,
  NOMINAL_LOI_BURN_SEC,
  type CislunarActuatorCommand,
  type CmReentryCommand,
} from "../physics";
import { BaseAgcHardwareInterface, decodeSigned7 } from "./agcInterfaceBase";

/** SM RCS physical torque/translation maxima matching `CislunarPhysicsEngine`. */
const SM_RCS_QUAD_RADIUS_M = 1.98;
const SM_RCS_MAX_TORQUE_XY_NM = 2 * CSM_SPEC.smRcsJetThrustN * SM_RCS_QUAD_RADIUS_M;
const SM_RCS_MAX_TORQUE_Z_NM = 4 * CSM_SPEC.smRcsJetThrustN * SM_RCS_QUAD_RADIUS_M;
const SM_RCS_MAX_TRANS_Z_N = 4 * CSM_SPEC.smRcsJetThrustN;
const SM_RCS_MAX_TRANS_XY_N = 2 * CSM_SPEC.smRcsJetThrustN;

/** Compute remaining time until LOI-1 ignition (`timeToPeriluneSec - 0.5 * NOMINAL_LOI_BURN_SEC`), or `null`. */
export function computeTimeToLoiIgnitionSec(cislunar: CislunarTelemetry): number | null {
  if (cislunar.timeToPeriluneSec === null) return null;
  return cislunar.timeToPeriluneSec - 0.5 * NOMINAL_LOI_BURN_SEC;
}

const isSpsLit = (ch12: number): boolean =>
  (ch12 & CISLUNAR_CH12_BITS.ENG_IGN_BIT) !== 0 &&
  (ch12 & CISLUNAR_CH12_BITS.ENG_SEL_MASK) >>> CISLUNAR_CH12_BITS.ENG_SEL_SHIFT === 2;

export class CislunarVehicleInterface extends BaseAgcHardwareInterface {
  private lastCislunar: CislunarTelemetry | null = null;
  private lastStackConfig: CislunarStackConfig = "SIVB_STACK";
  private lastGimbalLockWarning = false;
  private modulesSeparated = false;
  /** How the stable platform is really aligned (REF -> ECI). Only gyro pulses turn it. */
  private platform: Mat3 = CISLUNAR_CMC_REFSMMAT;

  /** Machine cycles the SPS ignition bit was on since the last sensor push, and up to when. */
  private spsOnCycles = 0;
  private spsSeenCycle = 0;
  private sensorCycle = 0;

  constructor(cpu: AgcCpu) {
    super(cpu);
    // The valves answer at once, so a cutoff between two reads has to be timed here
    cpu.onChannelWrite(({ channel, cycle, prevValue }) => {
      if (channel !== AgcChannelIds.CHAN_GIMBAL_CMD) return;
      if (isSpsLit(prevValue)) this.spsOnCycles += cycle - this.spsSeenCycle;
      this.spsSeenCycle = cycle;
    });
  }

  private startSpsTiming(): void {
    this.spsOnCycles = 0;
    this.sensorCycle = this.spsSeenCycle = this.cpu.getCycles();
  }

  /** Part of the time since the last sensor push for which the computer had the SPS on. */
  private spsOnFraction(): number {
    const now = this.cpu.getCycles();
    const lit = isSpsLit(this.cpu.getChannel(AgcChannelIds.CHAN_GIMBAL_CMD));
    if (now <= this.sensorCycle) return Number(lit);
    const on = this.spsOnCycles + (lit ? now - this.spsSeenCycle : 0);
    return clamp(on / (now - this.sensorCycle), 0, 1);
  }

  /** Align the platform before a flight, or for the checkpoint it starts from. */
  public resetPlatform(platform: Mat3 = CISLUNAR_CMC_REFSMMAT): void {
    this.platform = platform;
    this.modulesSeparated = false;
  }

  /** Platform alignment, as downlinked telemetry. */
  public readPlatform(): Mat3 {
    return this.platform;
  }

  /**
   * Drain the gyro pulse counter into the platform, on the axis channel `0o14` selects. Without an
   * axis and the enable bit the hardware leaves the counter alone.
   */
  private driveGyros(): void {
    const pulses = fromAgc15(this.cpu.memory.erasable[AgcAddr.GYROCMD]);
    if (pulses <= 0) return;
    const ch14 = this.cpu.getChannel(AgcChannelIds.CHAN_DPS_THROTTLE);
    const axis = (ch14 & CISLUNAR_CH14_BITS.GYRO_AXIS_MASK) >>> CISLUNAR_CH14_BITS.GYRO_AXIS_SHIFT;
    if ((ch14 & CISLUNAR_CH14_BITS.GYRO_ENABLE_BIT) === 0 || axis === 0) return;
    this.cpu.setInputCounter(AgcAddr.GYROCMD, 0);
    const sign = (ch14 & CISLUNAR_CH14_BITS.GYRO_MINUS_BIT) !== 0 ? -1 : 1;
    this.platform = turnPlatform(
      this.platform,
      (axis - 1) as 0 | 1 | 2,
      sign * pulses * GYRO_PULSE_RAD
    );
  }

  /**
   * Decode Cislunar 6-DOF actuator & pyro commands strictly from AGC output channels
   * `0o05`, `0o06`, `0o12`, `0o13`, and `0o14`.
   */
  public readActuators(): CislunarActuatorCommand {
    const ch5 = this.cpu.getChannel(AgcChannelIds.CHAN_PYJETS);
    const ch6 = this.cpu.getChannel(AgcChannelIds.CHAN_ROLLJETS);
    const ch12 = this.cpu.getChannel(AgcChannelIds.CHAN_GIMBAL_CMD);
    const ch13 = this.cpu.getChannel(AgcChannelIds.CHAN_RADAR_CTRL);
    const ch14 = this.cpu.getChannel(AgcChannelIds.CHAN_DPS_THROTTLE);

    // 1. Engine select, ignition, J-2 thrust setting, and PTC flag from CH12 & CH13
    const engCode = (ch12 & CISLUNAR_CH12_BITS.ENG_SEL_MASK) >>> CISLUNAR_CH12_BITS.ENG_SEL_SHIFT;
    let spsOnFraction = this.spsOnFraction();
    const engineId: CislunarEngineId =
      engCode === 1 ? "J2_TLI" : engCode === 2 || spsOnFraction > 0 ? "SPS" : "NONE";
    let ignited =
      engineId === "SPS"
        ? spsOnFraction > 0
        : (ch12 & CISLUNAR_CH12_BITS.ENG_IGN_BIT) !== 0 && engineId !== "NONE";
    const throtInt = (ch13 & CISLUNAR_CH13_BITS.THROT_MASK) >>> CISLUNAR_CH13_BITS.THROT_SHIFT;
    // The J-2's thrust setting. The SPS is on or off.
    const setting = engineId === "SPS" ? 1 : throtInt / CISLUNAR_SCALES.THROT_MAX_INT;
    let throttleCmd = ignited ? clamp(setting, 0, 1) : 0;
    const ptcRollActive =
      (ch12 & CISLUNAR_CH12_BITS.PTC_ACTIVE_BIT) !== 0 ||
      (ch14 & CISLUNAR_CH14_BITS.PTC_ROLL_BIT) !== 0;

    if (
      this.switches.controlMode === "MANUAL_DIRECT" &&
      this.switches.input.throttleOverride !== null
    ) {
      throttleCmd = clamp(this.switches.input.throttleOverride, 0, 1);
      ignited = !this.switches.input.engineStop && engineId !== "NONE" && throttleCmd > 0.01;
      if (engineId === "SPS") throttleCmd = Number(ignited);
      spsOnFraction = Number(ignited);
    }

    // 2. 2-axis TVC gimbal pitch (CH12 bits 6..0) & yaw (CH13 bits 6..0)
    const gimbalMaxRad =
      engineId === "J2_TLI"
        ? SIVB_TLI_SPEC.gimbalMaxRad
        : engineId === "SPS"
          ? CSM_SPEC.spsGimbalMaxRad
          : 0;
    const gPitch7 = decodeSigned7(ch12 & CISLUNAR_CH12_BITS.GIMB_PITCH_MASK);
    const gYaw7 = decodeSigned7(ch13 & CISLUNAR_CH13_BITS.GIMB_YAW_MASK);
    const gimbalPitchRad = clamp(
      (gPitch7 / CISLUNAR_SCALES.GIMBAL_MAX_INT) * gimbalMaxRad,
      -gimbalMaxRad,
      gimbalMaxRad
    );
    const gimbalYawRad = clamp(
      (gYaw7 / CISLUNAR_SCALES.GIMBAL_MAX_INT) * gimbalMaxRad,
      -gimbalMaxRad,
      gimbalMaxRad
    );

    // 3. 16-jet SM RCS torque (CH05 pitch/yaw, CH06 roll) & axial +Z/-Z translation (CH06 upper)
    const rcsPitch7 = decodeSigned7(ch5 & 0x7f);
    const rcsYaw7 = decodeSigned7((ch5 >>> 7) & 0x7f);
    const rcsRoll7 = decodeSigned7(ch6 & 0x7f);
    const transZ7 = decodeSigned7((ch6 >>> 7) & 0x7f);

    const rcsScale = this.lastStackConfig === "SIVB_STACK" ? 6.0 : 1.0;
    const txNm = (rcsYaw7 / CISLUNAR_SCALES.RCS_MAX_INT) * SM_RCS_MAX_TORQUE_XY_NM * rcsScale;
    const tyNm = (rcsPitch7 / CISLUNAR_SCALES.RCS_MAX_INT) * SM_RCS_MAX_TORQUE_XY_NM * rcsScale;
    const tzNm = (rcsRoll7 / CISLUNAR_SCALES.RCS_MAX_INT) * SM_RCS_MAX_TORQUE_Z_NM * rcsScale;
    const fzN = (transZ7 / CISLUNAR_SCALES.RCS_MAX_INT) * SM_RCS_MAX_TRANS_Z_N;

    // 4. Sideways translation (CH14). Still on the Saturn, the crew's jets are switched off.
    const attached = this.lastStackConfig === "SIVB_STACK";
    const push = (plus: number, minus: number) =>
      SM_RCS_MAX_TRANS_XY_N * (Number((ch14 & plus) !== 0) - Number((ch14 & minus) !== 0));
    const { TRANS_PLUS_X_BIT, TRANS_MINUS_X_BIT, TRANS_PLUS_Y_BIT, TRANS_MINUS_Y_BIT } =
      CISLUNAR_CH14_BITS;
    const translationN: Vec3 = [
      push(TRANS_PLUS_X_BIT, TRANS_MINUS_X_BIT),
      push(TRANS_PLUS_Y_BIT, TRANS_MINUS_Y_BIT),
      fzN,
    ];

    return {
      engineId,
      ignited,
      throttleCmd,
      spsOnFraction,
      gimbalPitchRad,
      gimbalYawRad,
      rcsTorqueCmdBodyNm: [txNm, tyNm, tzNm],
      rcsTranslationCmdBodyN: attached ? ZERO_VEC3 : translationN,
      ptcRollActive,
    };
  }

  /** Push the platform's PIPA pulses and gimbal angles, then the discretes and hand controllers. */
  public pushSensors(
    vehicle: VehicleState6Dof,
    pipaDeltaPulses: Vec3,
    cislunar?: CislunarTelemetry
  ): void {
    this.driveGyros();
    const cmcCdu = computeCislunarCmcGimbalAngles(vehicle.attitude, this.platform);
    this.lastGimbalLockWarning = cmcCdu.gimbalLockWarning;
    this.pushImuCounters({ ...vehicle.imu, ...cmcCdu }, pipaDeltaPulses);
    if (cislunar) {
      this.lastCislunar = cislunar;
      this.lastStackConfig = cislunar.stackConfig;
    }
    this.pushDiscretes();
    this.startSpsTiming();
  }

  /** Push active-low discretes (`CH30`, `CH31`, `CH33`) and RHC counters (`P/Q/R_RHC`). */
  public pushDiscretes(): void {
    let ch30 = 0o77777; // active-low defaults (all unasserted = 1)
    let ch33 = 0o77777;

    if (this.switches.input.engineStop) {
      ch30 &= ~CISLUNAR_MODE_BITS.ENG_STOP;
    }
    if (this.lastGimbalLockWarning) {
      ch30 &= ~CISLUNAR_MODE_BITS.GIMBAL_LOCK;
    }

    if (this.modulesSeparated) {
      ch30 &= ~CISLUNAR_MODE_BITS.CM_SM_SEPARATED;
    }

    const c = this.modulesSeparated ? null : this.lastCislunar;
    if (c) {
      if (c.engineIgnited && c.engineThrustN > 1_000) {
        ch33 &= ~CISLUNAR_STATUS_BITS.ENG_BURNING;
      }
      if (c.s4bPropellantKg < 30) {
        ch33 &= ~CISLUNAR_STATUS_BITS.S4B_PROP_LOW;
      }
      if (c.spsPropellantKg < 500) {
        ch33 &= ~CISLUNAR_STATUS_BITS.SPS_PROP_LOW;
      }
    }

    const modeCode = this.encodeControlModeBits();
    ch30 = (ch30 & ~CISLUNAR_MODE_BITS.MODE_MASK) | (modeCode << CISLUNAR_MODE_BITS.MODE_SHIFT);

    this.cpu.setExternalChannel(AgcChannelIds.CHAN_MODE_FLAGS, ch30);
    this.cpu.setExternalChannel(AgcChannelIds.CHAN_RADAR_DATA, ch33);
    this.pushTranslation();
    this.pushRhcCounters();
  }

  /** The translation controller's contacts, active-low on channel `0o31`. */
  private pushTranslation(): void {
    const [x, y, z] = this.switches.translation;
    let closed = 0;
    if (x > 0) closed |= CISLUNAR_THC_BITS.PLUS_X;
    if (x < 0) closed |= CISLUNAR_THC_BITS.MINUS_X;
    if (y > 0) closed |= CISLUNAR_THC_BITS.PLUS_Y;
    if (y < 0) closed |= CISLUNAR_THC_BITS.MINUS_Y;
    if (z > 0) closed |= CISLUNAR_THC_BITS.PLUS_Z;
    if (z < 0) closed |= CISLUNAR_THC_BITS.MINUS_Z;
    this.cpu.setExternalChannel(AgcChannelIds.CHAN_HAND_CTRL, 0o77777 & ~closed);
  }

  /** The command module's umbilical to the service module is cut, or whole again on a new flight. */
  public setModulesSeparated(separated: boolean): void {
    this.modulesSeparated = separated;
  }

  /**
   * After separation the CMC gets its accelerometers, its gimbal angles and cockpit discretes.
   * No altitude, speed, range or load factor: it has to work those out.
   */
  public pushEntrySensors(imu: ImuState, pipaDeltaPulses: Vec3): void {
    this.driveGyros();
    this.lastGimbalLockWarning = imu.gimbalLockWarning;
    this.pushImuCounters(imu, pipaDeltaPulses);
    this.pushDiscretes();
  }

  /** Jet commands of the entry autopilot: channel `0o06` rolls, channel `0o05` pitches and yaws. */
  public readEntryJets(): Pick<CmReentryCommand, "rollJets" | "pitchYawJets" | "platform"> {
    return {
      rollJets: this.cpu.getChannel(AgcChannelIds.CHAN_ROLLJETS),
      pitchYawJets: this.cpu.getChannel(AgcChannelIds.CHAN_PYJETS),
      platform: this.platform,
    };
  }

  /**
   * Feed the uplink receiver: one character into `INLINK` and one `UPRUPT` at a time.
   * Returns the MCTs that took.
   */
  public uplink(characters: readonly AgcWord[]): number {
    const before = this.cpu.getCycles();
    const range = this.cpu.memory.erasable[AgcAddr.INLINK];
    for (const character of characters) {
      this.cpu.setInputCounter(AgcAddr.INLINK, character);
      this.cpu.requestInterrupt("UPRUPT");
      // Long enough to outlast any other interrupt: a character not yet read would be overwritten
      this.runUntilServiced("UPRUPT", 5_000);
    }
    this.cpu.setInputCounter(AgcAddr.INLINK, range);
    return this.cpu.getCycles() - before;
  }
}
