/**
 * The wiring between the AGC and the vehicle: I/O channels, counter cells and interrupts.
 *
 * Nothing here reads or writes AGC software memory. The computer learns about the vehicle
 * only through these inputs, and the vehicle obeys only these outputs.
 */

import { AgcAddr, toAgc15, type AgcCpu } from "../agc";
import {
  AgcChannelIds,
  DPS_GIMBAL_MAX_RAD,
  type AgcInterruptId,
  type ControlMode,
  type DskyKey,
  type LandingRadarState,
  type ManualControlInput,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import {
  FSW_SCALES,
  HAND_CTRL_BITS,
  MODE_FLAG_BITS,
  RADAR_CTRL_BITS,
  RADAR_DATA_BITS,
  radToCduWord,
} from "../fsw";
import { clamp, type LmActuatorCommand } from "../physics";

/** Cockpit switches and controllers as currently set. */
export interface CockpitSwitches {
  controlMode: ControlMode;
  input: ManualControlInput;
}

export const NEUTRAL_INPUT: ManualControlInput = {
  pitchRateCmd: 0,
  rollRateCmd: 0,
  yawRateCmd: 0,
  throttleOverride: null,
  engineStop: false,
};

/** Decode a 7-bit signed two's-complement integer (`0..127` -> `-64..+63`). */
function decodeSigned7(bits7: number): number {
  const v = bits7 & 0x7f;
  return v >= 64 ? v - 128 : v;
}

export class AgcVehicleInterface {
  public switches: CockpitSwitches = {
    controlMode: "PGNS_AUTO",
    input: { ...NEUTRAL_INPUT },
  };
  private radar: LandingRadarState | null = null;
  private contactLight = false;

  constructor(private readonly cpu: AgcCpu) {
    // Channel 0o13 doubles as the Doppler axis strobe
    cpu.onChannelWrite((evt) => {
      if (evt.channel === AgcChannelIds.CHAN_RADAR_CTRL) {
        this.serviceRadarReadStrobe(evt.value);
      }
    });
  }

  /** Decode actuator commands strictly from Block II AGC output channels `0o5`, `0o6`, `0o12`, `0o13`, `0o14`. */
  public readActuators(): LmActuatorCommand {
    const ch5 = this.cpu.getChannel(AgcChannelIds.CHAN_PYJETS) & 0o377;
    const ch6 = this.cpu.getChannel(AgcChannelIds.CHAN_ROLLJETS) & 0o377;
    const ch12 = this.cpu.getChannel(AgcChannelIds.CHAN_GIMBAL_CMD);
    const ch13 = this.cpu.getChannel(AgcChannelIds.CHAN_RADAR_CTRL);
    const ch14 = this.cpu.getChannel(AgcChannelIds.CHAN_DPS_THROTTLE);

    let dpsArmed =
      (ch14 & FSW_SCALES.THROT_ARM_BIT) !== 0 || (ch14 & FSW_SCALES.THROT_IGN_BIT) !== 0;
    let dpsIgnited = (ch14 & FSW_SCALES.THROT_IGN_BIT) !== 0;
    let dpsThrottleCmd = (ch14 & FSW_SCALES.THROT_MAX_WORD) / FSW_SCALES.THROT_MAX_WORD;

    if (
      this.switches.controlMode === "MANUAL_DIRECT" &&
      this.switches.input.throttleOverride !== null
    ) {
      dpsArmed = !this.switches.input.engineStop;
      dpsThrottleCmd = clamp(this.switches.input.throttleOverride, 0, 1);
      dpsIgnited = dpsArmed && dpsThrottleCmd > 0.01 && !this.contactLight;
    }

    const pitchTrim7 = decodeSigned7(ch12 & 0x7f);
    const rollTrim7 = decodeSigned7((ch12 >>> 7) & 0x7f);
    const gimbalPitchCmdRad = (pitchTrim7 / FSW_SCALES.GIMBAL_MAX_INT) * DPS_GIMBAL_MAX_RAD;
    const gimbalRollCmdRad = (rollTrim7 / FSW_SCALES.GIMBAL_MAX_INT) * DPS_GIMBAL_MAX_RAD;

    const radarPowered = (ch13 & RADAR_CTRL_BITS.POWER) !== 0;
    const radarAntennaPos: 1 | 2 = (ch13 & RADAR_CTRL_BITS.POS2) !== 0 ? 2 : 1;

    return {
      dpsArmed,
      dpsIgnited,
      dpsThrottleCmd,
      gimbalPitchCmdRad,
      gimbalRollCmdRad,
      rcsChannel5: ch5,
      rcsChannel6: ch6,
      radarPowered,
      radarAntennaPos,
    };
  }

  /** Push IMU PIPA pulses, CDU gimbal angles, 4-beam Landing Radar, and discrete switches to AGC hardware. */
  public pushSensors(vehicle: VehicleState6Dof, pipaDeltaPulses: Vec3): void {
    // 1. Cycle-stealing PIPA pulse increments (0.0585 m/s per pulse)
    this.cpu.pulseInputCounter(AgcAddr.PIPAX, pipaDeltaPulses[0]);
    this.cpu.pulseInputCounter(AgcAddr.PIPAY, pipaDeltaPulses[1]);
    this.cpu.pulseInputCounter(AgcAddr.PIPAZ, pipaDeltaPulses[2]);

    // 2. Quantized 15-bit two's-complement IMU CDU gimbal angles
    const [outerX, innerY, middleZ] = vehicle.imu.gimbalAnglesRad;
    this.cpu.setInputCounter(AgcAddr.CDUX, radToCduWord(outerX));
    this.cpu.setInputCounter(AgcAddr.CDUY, radToCduWord(innerY));
    this.cpu.setInputCounter(AgcAddr.CDUZ, radToCduWord(middleZ));

    // 3. 4-Beam Landing Radar altimeter & validity discretes
    const radar = vehicle.radar;
    this.radar = radar;
    let radarDataWord = 0o77777; // active-low defaults (all unasserted = 1)
    if (radar.rangeLock && radar.altitudeM !== null) {
      radarDataWord &= ~RADAR_DATA_BITS.RANGE_GOOD;
      if (radar.altitudeM < 1_000) {
        radarDataWord &= ~RADAR_DATA_BITS.LOW_SCALE;
        this.cpu.setInputCounter(
          AgcAddr.RNRAD,
          toAgc15(
            Math.round(clamp(radar.altitudeM * FSW_SCALES.RADAR_ALT_LOW_LSB_PER_M, 0, 16_383))
          )
        );
      } else {
        this.cpu.setInputCounter(
          AgcAddr.RNRAD,
          toAgc15(Math.round(clamp(radar.altitudeM, 0, 16_383)))
        );
      }
      this.cpu.setInputCounter(AgcAddr.ALTM, this.cpu.memory.getHardwareCounters().radarRng);
    }
    if (radar.velocityLock && radar.velocityBodyMps !== null) {
      radarDataWord &= ~RADAR_DATA_BITS.VEL_GOOD;
      // Default RADARVEL to body Vz (also updated live on Channel 0o13 read strobe!)
      this.cpu.setInputCounter(
        AgcAddr.RADARVEL,
        toAgc15(
          Math.round(
            clamp(radar.velocityBodyMps[2] * FSW_SCALES.RADAR_VEL_LSB_PER_MPS, -16_383, 16_383)
          )
        )
      );
    }
    if (radar.antennaPosition === 2) {
      radarDataWord &= ~RADAR_DATA_BITS.POS2_IND;
    }
    this.cpu.setExternalChannel(AgcChannelIds.CHAN_RADAR_DATA, radarDataWord);

    // 4. Discrete mode flags & ACA hand controller counters
    this.pushDiscretes(vehicle);
  }

  /** Push active-low discrete flags (`CHAN_MODE_FLAGS`) and ACA counters (`P/Q/R_RHC`). */
  public pushDiscretes(vehicle: VehicleState6Dof): void {
    this.contactLight = vehicle.contactLight;
    let modeWord = 0o77777; // active-low flags default to 1 (unasserted)

    if (vehicle.contactLight) {
      modeWord &= ~MODE_FLAG_BITS.CONTACT_LIGHT;
    }
    if (this.switches.input.engineStop) {
      modeWord &= ~MODE_FLAG_BITS.ENG_STOP;
    }
    if (vehicle.imu.gimbalLockWarning) {
      modeWord &= ~MODE_FLAG_BITS.GIMBAL_LOCK;
    }
    if (
      vehicle.touchdownStatus === "LANDED_NOMINAL" ||
      vehicle.touchdownStatus === "LANDED_HARD" ||
      vehicle.touchdownStatus === "CRASHED"
    ) {
      modeWord &= ~MODE_FLAG_BITS.LANDED;
    }

    // Encode 2-bit ControlMode in bits 3..2 (00=PGNS_AUTO, 01=ATT_HOLD, 10=P66_ROD, 11=MANUAL_DIRECT)
    const modeCode =
      this.switches.controlMode === "PGNS_AUTO"
        ? 0
        : this.switches.controlMode === "PGNS_ATT_HOLD"
          ? 1
          : this.switches.controlMode === "P66_ROD"
            ? 2
            : 3;
    modeWord = (modeWord & ~MODE_FLAG_BITS.MODE_MASK) | (modeCode << MODE_FLAG_BITS.MODE_SHIFT);

    this.cpu.setExternalChannel(AgcChannelIds.CHAN_MODE_FLAGS, modeWord);

    // Rotational Hand Controller (ACA) signed deflections in [-1024..+1024]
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

  /** Hardware callback invoked when `.agc` writes `CHAN_RADAR_CTRL` to strobe 3-axis Doppler velocity. */
  private serviceRadarReadStrobe(ch13Word: number): void {
    const radar = this.radar;
    if (!radar || !radar.velocityLock || !radar.velocityBodyMps) {
      return;
    }
    const mux = ch13Word & RADAR_CTRL_BITS.MUX_MASK;
    const axisIdx = mux === RADAR_CTRL_BITS.MUX_VX ? 0 : mux === RADAR_CTRL_BITS.MUX_VY ? 1 : 2;
    const velMps = radar.velocityBodyMps[axisIdx];
    this.cpu.setInputCounter(
      AgcAddr.RADARVEL,
      toAgc15(Math.round(clamp(velMps * FSW_SCALES.RADAR_VEL_LSB_PER_MPS, -16_383, 16_383)))
    );
  }

  /** Press a DSKY key and run the CPU until the key has been taken. */
  public pressDskyKey(key: DskyKey): void {
    this.cpu.pressDskyKey(key);
    if (key === "PRO") {
      // PRO is a level on Channel 0o32, not an interrupt: hold it long enough to be sampled
      for (let i = 0; i < 400; i++) {
        this.cpu.stepInstruction();
      }
      this.cpu.releaseDskyProceed();
    } else {
      this.runUntilServiced("KEYRUPT1", 500);
    }
  }

  /** Click the P64 redesignation controller. */
  public clickLpd(downrangeClicks: number, crossrangeClicks: number): void {
    const { LPD_DR_POS, LPD_DR_NEG, LPD_CR_POS, LPD_CR_NEG } = HAND_CTRL_BITS;
    this.clickHandController(downrangeClicks, 60, LPD_DR_POS, LPD_DR_NEG);
    this.clickHandController(crossrangeClicks, 50, LPD_CR_POS, LPD_CR_NEG);
  }

  /** Click the P66 rate-of-descent switch. */
  public clickRod(clicks: number): void {
    this.clickHandController(clicks, 32, HAND_CTRL_BITS.ROD_PLUS, HAND_CTRL_BITS.ROD_MINUS);
  }

  private clickHandController(
    clicks: number,
    maxClicks: number,
    positiveBit: number,
    negativeBit: number
  ): void {
    const count = Math.min(maxClicks, Math.abs(Math.trunc(clicks)));
    const bit = clicks >= 0 ? positiveBit : negativeBit;
    for (let i = 0; i < count; i++) {
      this.cpu.setExternalChannel(AgcChannelIds.CHAN_HAND_CTRL, 0o77777 & ~bit);
      this.cpu.requestInterrupt("HANDRUPT");
      this.runUntilServiced("HANDRUPT", 300);
      this.cpu.setExternalChannel(AgcChannelIds.CHAN_HAND_CTRL, 0o77777);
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
