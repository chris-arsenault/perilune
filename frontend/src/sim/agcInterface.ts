/**
 * The wiring between the AGC and the vehicle: I/O channels, counter cells and interrupts.
 *
 * Nothing here reads or writes AGC software memory. The computer learns about the vehicle
 * only through these inputs, and the vehicle obeys only these outputs.
 */

import { AgcAddr, toAgc15, type AgcCpu } from "../agc";
import {
  AGC_MCT_SEC,
  AgcChannelIds,
  DPS_GIMBAL_MAX_RAD,
  type ImuState,
  type LandingRadarState,
  type TranslationInput,
  type Vec3,
  type VehicleState6Dof,
} from "../contracts";
import {
  ENGINE_ON_BIT,
  FSW_SCALES,
  HAND_CTRL_BITS,
  MODE_FLAG_BITS,
  RADAR_CTRL_BITS,
  RADAR_DATA_BITS,
  radToCduWord,
  RENDEZVOUS_RADAR_BITS,
  RENDEZVOUS_RADAR_SCALES,
  RR_LOW_SCALE_MAX_M,
  TRANSLATION_BITS,
} from "../fsw";
import { clamp, type LmActuatorCommand, type RendezvousRadarReading } from "../physics";
import {
  BaseAgcHardwareInterface,
  decodeSigned7,
  NEUTRAL_INPUT,
  type CockpitSwitches,
} from "./agcInterfaceBase";

export { NEUTRAL_INPUT, type CockpitSwitches };

/** Time from a read request to the rendezvous radar's answer (s). */
const RR_READ_SEC = 0.08;

/** What the ascent stage's sensors and cabin put on the computer's inputs. */
export interface AscentStageInputs {
  readonly imu: ImuState;
  readonly pipaDeltaPulses: Vec3;
  readonly standingOnMoon: boolean;
  readonly translation: TranslationInput;
  /** The rendezvous radar's present reading, or `null` while it is off or has no lock. */
  readonly radar: RendezvousRadarReading | null;
}

type RadarRead = "RANGE" | "RATE";

export class AgcVehicleInterface extends BaseAgcHardwareInterface {
  private radar: LandingRadarState | null = null;
  private contactLight = false;
  private rendezvousRadar: RendezvousRadarReading | null = null;
  private radarReadBits = 0;
  private radarCdu = { shaft: 0, trunnion: 0 };
  private radarRead: { readonly kind: RadarRead; readonly dueMct: number } | null = null;

  constructor(cpu: AgcCpu) {
    super(cpu);
    // Channel 0o13 doubles as the Doppler axis strobe
    cpu.onChannelWrite((evt) => {
      if (evt.channel === AgcChannelIds.CHAN_RADAR_CTRL) {
        this.serviceRadarReadStrobe(evt.value);
        this.requestRadarRead(evt.value);
      }
    });
  }

  /** A word from the digital uplink arrives in `INLINK` and interrupts the program. */
  public receiveUplinkWord(word: number): void {
    this.cpu.setInputCounter(AgcAddr.INLINK, word);
    this.cpu.requestInterrupt("UPRUPT");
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
    // 1. Cycle-stealing PIPA pulse increments (0.0585 m/s per pulse) & 15-bit IMU CDU gimbal angles
    this.pushImuCounters(vehicle.imu, pipaDeltaPulses);

    // 2. 4-Beam Landing Radar altimeter & validity discretes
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

    // 3. Discrete mode flags & ACA hand controller counters
    this.pushDiscretes(vehicle);
  }

  /** The ascent stage's inertial, radar and cabin inputs. */
  public pushAscentStage(inputs: AscentStageInputs): void {
    const { imu, radar } = inputs;
    this.radar = null;
    this.rendezvousRadar = radar;
    this.pushImuCounters(imu, inputs.pipaDeltaPulses);

    let radarWord = 0o77777;
    if (radar) {
      radarWord &= ~RENDEZVOUS_RADAR_BITS.DATA_GOOD;
      if (radar.rangeM > RR_LOW_SCALE_MAX_M) radarWord &= ~RENDEZVOUS_RADAR_BITS.HIGH_SCALE;
      this.turnRadarCdu("shaft", AgcAddr.OPTY, radToCduWord(radar.shaftRad));
      this.turnRadarCdu("trunnion", AgcAddr.OPTX, radToCduWord(radar.trunnionRad));
    }
    this.cpu.setExternalChannel(AgcChannelIds.CHAN_RADAR_DATA, radarWord);

    let hand = 0o77777;
    (["X", "Y", "Z"] as const).forEach((axis, i) => {
      if (inputs.translation[i] > 0) hand &= ~TRANSLATION_BITS[`PLUS_${axis}`];
      if (inputs.translation[i] < 0) hand &= ~TRANSLATION_BITS[`MINUS_${axis}`];
    });
    this.cpu.setExternalChannel(AgcChannelIds.CHAN_HAND_CTRL, hand);

    this.pushModeFlags({
      contactLight: inputs.standingOnMoon,
      gimbalLock: imu.gimbalLockWarning,
    });
    this.answerRadarRead();
  }

  /** The antenna's coupling data units count its shaft and trunnion angles from zero, in pulses. */
  private turnRadarCdu(axis: "shaft" | "trunnion", counter: number, word: number): void {
    const HALF_TURN = 0o40000;
    const turned = ((word - this.radarCdu[axis] + 3 * HALF_TURN) % (2 * HALF_TURN)) - HALF_TURN;
    this.radarCdu[axis] = word;
    this.cpu.pulseInputCounter(counter, turned);
  }

  /** The computer was switched on: the radar's counters start from zero with it. */
  public zeroRadarCdus(): void {
    this.radarCdu = { shaft: 0, trunnion: 0 };
  }

  /** The ascent engine's valve command and the RCS jets, from channels `0o11`, `0o5` and `0o6`. */
  public readAscentStageOutputs(): {
    readonly engineOn: boolean;
    readonly rcsChannel5: number;
    readonly rcsChannel6: number;
  } {
    return {
      engineOn: (this.cpu.getChannel(AgcChannelIds.CHAN_DSALMOUT) & ENGINE_ON_BIT) !== 0,
      rcsChannel5: this.cpu.getChannel(AgcChannelIds.CHAN_PYJETS) & 0o377,
      rcsChannel6: this.cpu.getChannel(AgcChannelIds.CHAN_ROLLJETS) & 0o377,
    };
  }

  /** The program asks for a reading by raising a bit; the answer comes with `RADARRUPT`. */
  private requestRadarRead(ch13Word: number): void {
    const bits = ch13Word & (RENDEZVOUS_RADAR_BITS.READ_RANGE | RENDEZVOUS_RADAR_BITS.READ_RATE);
    const raised = bits & ~this.radarReadBits;
    this.radarReadBits = bits;
    if (raised === 0) return;
    this.radarRead = {
      kind: raised & RENDEZVOUS_RADAR_BITS.READ_RANGE ? "RANGE" : "RATE",
      dueMct: this.cpu.getCycles() + RR_READ_SEC / AGC_MCT_SEC,
    };
  }

  private answerRadarRead(): void {
    const read = this.radarRead;
    const radar = this.rendezvousRadar;
    if (!read || !radar || this.cpu.getCycles() < read.dueMct) return;
    this.radarRead = null;
    const { RANGE_HIGH_M, RANGE_LOW_M, RATE_MPS, RATE_ZERO } = RENDEZVOUS_RADAR_SCALES;
    const perCount = radar.rangeM > RR_LOW_SCALE_MAX_M ? RANGE_HIGH_M : RANGE_LOW_M;
    const counts =
      read.kind === "RANGE" ? radar.rangeM / perCount : RATE_ZERO - radar.rangeRateMps / RATE_MPS;
    this.cpu.setInputCounter(AgcAddr.RNRAD, clamp(Math.round(counts), 0, 0o77777));
    this.cpu.requestInterrupt("RADARRUPT");
  }

  /** Push active-low discrete flags (`CHAN_MODE_FLAGS`) and ACA counters (`P/Q/R_RHC`). */
  public pushDiscretes(vehicle: VehicleState6Dof): void {
    this.pushModeFlags({
      contactLight: vehicle.contactLight,
      gimbalLock: vehicle.imu.gimbalLockWarning,
    });
  }

  private pushModeFlags(lit: {
    readonly contactLight: boolean;
    readonly gimbalLock: boolean;
  }): void {
    this.contactLight = lit.contactLight;
    let modeWord = 0o77777; // active-low flags default to 1 (unasserted)
    if (lit.contactLight) modeWord &= ~MODE_FLAG_BITS.CONTACT_LIGHT;
    if (this.switches.input.engineStop) modeWord &= ~MODE_FLAG_BITS.ENG_STOP;
    if (lit.gimbalLock) modeWord &= ~MODE_FLAG_BITS.GIMBAL_LOCK;

    const modeCode = this.encodeControlModeBits();
    modeWord = (modeWord & ~MODE_FLAG_BITS.MODE_MASK) | (modeCode << MODE_FLAG_BITS.MODE_SHIFT);

    this.cpu.setExternalChannel(AgcChannelIds.CHAN_MODE_FLAGS, modeWord);
    this.pushRhcCounters();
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
}
